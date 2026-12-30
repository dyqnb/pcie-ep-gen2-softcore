//-----------------------------------------------------------------------------
// pcie_ep_dma.c -- dyq pcie ep device (10ee/1a35:8010) 最小 DMA 驱动
//
// 硬件接口 (BAR1, 4KB):
//   0x00 SRC_LO   主机地址低 32 位 (DMA 读: 主机源; DMA 写: 主机目的)
//   0x04 SRC_HI   保留 (3DW 头, 仅 32 位地址)
//   0x08 LEN      传输字节数
//   0x0C CTRL     bit0=启动(自清) bit1=方向(0=host->FPGA,1=FPGA->host) bit2=完成中断
//   0x10 STATUS   {errcode[15:8], 0, err, done, busy}
//                 errcode: 01=Cpl状态非SC 02=写载荷欠载 03=读完成超时 04=参数非法 05=ByteCount不符
//   0x14 DONE_CNT 完成的 TLP 数
//   0x18 M_AXIS_LAST 最后一个 host->FPGA 数据字 (调试)
//   0x1C M_AXIS_CNT  已接收的数据拍数 (调试)
//
// 用法:
//   insmod pcie_ep_dma.ko
//   dmesg 里会打印自检结果; 也可通过 /dev/pcie_ep_dma ioctl 使用
//
// 自检内容 (真正的 memcpy 验证):
//   1) 驱动在 coherent 缓冲 A 里写连续递增数据 0x10000000+i
//   2) DMA 读: A -> 设备 4KB 回环缓冲 (m_axis 写入)
//   3) DMA 写: 设备回环缓冲 -> 缓冲 B (s_axis 读出)
//   4) memcmp(A, B) 逐字节比对, 打印结果
//   设备侧回环: m_axis -> loop_buf[1024] -> s_axis
//-----------------------------------------------------------------------------
#include <linux/module.h>
#include <linux/pci.h>
#include <linux/interrupt.h>
#include <linux/dma-mapping.h>
#include <linux/fs.h>
#include <linux/cdev.h>
#include <linux/uaccess.h>
#include <linux/delay.h>
#include <linux/version.h>
#include <linux/mutex.h>
#include <linux/jiffies.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/kdev_t.h>
#include <linux/device.h>
#include <linux/atomic.h>

#define DRV_NAME     "pcie_ep_dma"
#define BAR_DMA      1          /* BAR1: DMA 寄存器 */
#define BAR_USER     0          /* BAR0: 用户寄存器 */

/* BAR1 偏移 */
#define R_SRC_LO     0x00
#define R_SRC_HI     0x04
#define R_LEN        0x08
#define R_CTRL       0x0C
#define R_STATUS     0x10
#define R_DONE_CNT   0x14
#define R_AXIS_LAST  0x18
#define R_AXIS_CNT   0x1C
#define R_BDF        0x20    /* RO: 捕获到的本设备 BDF */
#define R_TXCNT      0x24    /* RO: 已发出的 DMA 请求 TLP 数 */
#define R_RXCNT      0x28    /* RO: 已收到的 Cpl/CplD 数 */
#define R_LBSTAT     0x2C    /* RO: {0,lb_cnt,lb_wr,lb_rd} */

/* BAR0 偏移 */
#define R_BAR0_DOORBELL 0x3C   /* word15: 写任意值 -> EP 发一条 MSI */

#define CTRL_START   BIT(0)
#define CTRL_DIR_WR  BIT(1)     /* 1 = FPGA->host */
#define CTRL_IRQ     BIT(2)

#define ST_BUSY      BIT(0)
#define ST_DONE      BIT(1)
#define ST_ERR       BIT(2)

/* STATUS[15:8] 错误码 (与 tl_dma.v 一致) */
#define DMA_ERR_NONE     0x00
#define DMA_ERR_CPL      0x01   /* 完成包 Status != SC (UR/CA/CRS) */
#define DMA_ERR_UDF      0x02   /* 写方向载荷欠载 */
#define DMA_ERR_TMO      0x03   /* MemRd 完成包超时 */
#define DMA_ERR_PARAM    0x04   /* 启动参数非法 */
#define DMA_ERR_BC       0x05   /* 完成包 ByteCount 不符 */

static const char *dma_err_str(u32 st)
{
    switch ((st >> 8) & 0xFF) {
    case DMA_ERR_NONE:  return "none";
    case DMA_ERR_CPL:   return "Cpl status != SC (UR/CA/CRS)";
    case DMA_ERR_UDF:   return "write payload underrun";
    case DMA_ERR_TMO:   return "MemRd completion timeout";
    case DMA_ERR_PARAM: return "invalid start parameters";
    case DMA_ERR_BC:    return "Cpl ByteCount mismatch";
    default:            return "unknown";
    }
}

#define LOOP_MAX     4096            /* 设备侧回环缓冲 4KB */
#define BUF_TOTAL    (LOOP_MAX + 4096)

struct ep_dma {
    struct pci_dev  *pdev;
    void __iomem    *bar0;
    void __iomem    *bar1;
    int              irq;
    void            *buf;        /* 一致映射缓冲 (DMA 用) */
    dma_addr_t       buf_phys;
    struct cdev      cdev;
    dev_t            devno;
    struct class    *cls;
    struct mutex     lock;
};

static struct ep_dma *g_ep;
static atomic_t g_msi_cnt = ATOMIC_INIT(0);   /* 已收到的 MSI 次数 (调试/自检用) */
static int dma_timeout_ms = 1000;
module_param(dma_timeout_ms, int, 0644);
MODULE_PARM_DESC(dma_timeout_ms, "等待 DMA 完成的超时 (ms), 默认 1000");

static int dma_irq_en = 1;
module_param(dma_irq_en, int, 0644);
MODULE_PARM_DESC(dma_irq_en, "1=DMA 完成时置 CTRL.bit2 让 EP 发 MSI (仍然轮询状态), 0=纯轮询");

/* ---------------- 寄存器访问 ---------------- */
static inline void wr(struct ep_dma *e, u32 off, u32 v) { iowrite32(v, e->bar1 + off); }
static inline u32  rd(struct ep_dma *e, u32 off)        { return ioread32(e->bar1 + off); }

/* ---------------- 发起一次传输并等待完成 ---------------- */
static int dma_xfer(struct ep_dma *e, dma_addr_t phys, u32 len, bool to_host)
{
    u32 st;
    unsigned long tmo;

    if (len == 0 || (len & 3) || len > LOOP_MAX)
        return -EINVAL;

    wr(e, R_SRC_LO, lower_32_bits(phys));
    wr(e, R_SRC_HI, 0);                    /* 3DW 头: 只支持 32 位地址 */
    wr(e, R_LEN,    len);

    /* 启动前回读: 确认 BAR1 写落地 (启动后 SRC_LO 会被引擎按完成包推进) */
    udelay(2);
    {
        u32 rs = rd(e, R_SRC_LO), rl = rd(e, R_LEN);
        if (rs != lower_32_bits(phys) || rl != len) {
            dev_err(&e->pdev->dev,
                    "wr check: src=%08x(want %08x) len=%u(want %u) -> BAR1 write LOST\n",
                    rs, lower_32_bits(phys), rl, len);
            return -EIO;
        }
    }

    wr(e, R_CTRL, CTRL_START | (to_host ? CTRL_DIR_WR : 0) |
                  ((dma_irq_en && e->irq >= 0) ? CTRL_IRQ : 0));
    udelay(5);
    {
        u32 rc = rd(e, R_CTRL);
        if (rc & CTRL_START) {
            dev_err(&e->pdev->dev,
                    "wr check: CTRL start bit not cleared (ctrl=%x) -> FSM not started\n", rc);
            return -EIO;
        }
    }

    tmo = jiffies + msecs_to_jiffies(dma_timeout_ms);
    for (;;) {
        st = rd(e, R_STATUS);
        if (st & ST_ERR) {
            dev_err(&e->pdev->dev,
                    "dma err: dir=%d len=%u status=%08x (%s) tx=%u rx=%u bdf=%04x lb=%08x\n",
                    to_host, len, st, dma_err_str(st), rd(e, R_TXCNT), rd(e, R_RXCNT),
                    rd(e, R_BDF), rd(e, R_LBSTAT));
            return -EIO;
        }
        if (!(st & ST_BUSY) && (st & ST_DONE))
            return 0;
        if (time_after(jiffies, tmo)) {
            dev_err(&e->pdev->dev,
                    "xfer timeout: dir=%d len=%u status=%08x tx_req=%u rx_cpl=%u bdf=%04x lb=%08x\n",
                    to_host, len, st, rd(e, R_TXCNT), rd(e, R_RXCNT), rd(e, R_BDF), rd(e, R_LBSTAT));
            return -ETIMEDOUT;
        }
        cpu_relax();
    }
}

static void ep_regmap_dump(struct ep_dma *e)
{
    static const u32 off[4] = { 0x00, 0x04, 0x08, 0x0C };
    u32 i, v, w, mask, bad = 0;

    /* 只回读 0x00..0x0C 这四个可写寄存器; 0x10 起是只读状态/计数, 读出 0 正常。
       CTRL(0x0C) 只实现低 4 位, 高位的写入不会被保留。 */
    for (i = 0; i < 4; i++)
        wr(e, off[i], 0x10000000u + (i << 4));   /* bit0=0, 不会启动 DMA */
    udelay(20);
    for (i = 0; i < 4; i++) {
        w    = 0x10000000u + (i << 4);
        mask = (off[i] == 0x0C) ? 0x0000000Fu : 0xFFFFFFFFu;
        v    = rd(e, off[i]);
        if ((v & mask) != (w & mask)) {
            dev_err(&e->pdev->dev, "regmap[%02x] mismatch: rd=%08x wr=%08x\n",
                    off[i], v, w);
            bad++;
        }
    }
    if (!bad)
        dev_info(&e->pdev->dev, "regmap OK: BAR1 RW 0x00..0x0C 回读一致\n");
}

/* ---------------- 自检: 内存 -> 设备回环缓冲 -> 内存, 然后比对 ---------------- */
#define SELF_N  1024        /* 搬运字节数 (<= 4KB 回环缓冲) */
static int dma_selftest(struct ep_dma *e)
{
    u32 i;
    u8 *a = e->buf;            /* 源: 第一片内存 */
    u8 *b = e->buf + 4096;     /* 目的: 第二片内存 (同一块 coherent 缓冲内) */
    int ret;
    u32 pat;

    if (SELF_N > LOOP_MAX) return -EINVAL;

    /* 1) 在 A 里初始化"连续递增"数据: 每个 32bit 字 = 0x10000000 + i */
    for (i = 0; i < SELF_N; i += 4) {
        pat = 0x10000000u + i;
        memcpy(a + i, &pat, 4);
    }
    memset(b, 0, SELF_N);
    wmb();

    /* 2) DMA 读: 主机内存 A -> 设备回环缓冲 */
    ret = dma_xfer(e, e->buf_phys, SELF_N, false);
    if (ret) { dev_err(&e->pdev->dev, "selftest: DMA 读失败 %d\n", ret); return ret; }

    /* 3) DMA 写: 设备回环缓冲 -> 主机内存 B */
    ret = dma_xfer(e, e->buf_phys + 4096, SELF_N, true);
    if (ret) { dev_err(&e->pdev->dev, "selftest: DMA 写失败 %d\n", ret); return ret; }

    /* 4) 比对 A / B */
    if (memcmp(a, b, SELF_N) != 0) {
        for (i = 0; i < SELF_N; i += 4) {
            u32 va, vb;
            memcpy(&va, a + i, 4); memcpy(&vb, b + i, 4);
            if (va != vb) {
                dev_err(&e->pdev->dev,
                        "selftest 比对失败 @%u: A=%08x B=%08x\n", i, va, vb);
                break;
            }
        }
        return -EIO;
    }
    dev_info(&e->pdev->dev,
             "selftest OK: 内存->设备->内存 搬运 %u 字节, 数据一致 (done_tlp=%u)\n",
             SELF_N, rd(e, R_DONE_CNT));
    return 0;
}

/* ---------------- 字符设备 (供用户态触发) ---------------- */
static int ep_open(struct inode *in, struct file *f)
{
    f->private_data = g_ep;
    return 0;
}

static ssize_t ep_read(struct file *f, char __user *ubuf, size_t len, loff_t *off)
{
    struct ep_dma *e = f->private_data;
    int ret;

    if (len == 0 || len > LOOP_MAX)
        return -EINVAL;
    len &= ~3UL;

    mutex_lock(&e->lock);
    ret = dma_xfer(e, e->buf_phys, len, true);        /* FPGA -> host */
    if (!ret && copy_to_user(ubuf, e->buf, len))
        ret = -EFAULT;
    mutex_unlock(&e->lock);
    return ret ? ret : len;
}

static ssize_t ep_write(struct file *f, const char __user *ubuf, size_t len, loff_t *off)
{
    struct ep_dma *e = f->private_data;
    int ret;

    if (len == 0 || len > LOOP_MAX)
        return -EINVAL;
    len &= ~3UL;

    mutex_lock(&e->lock);
    if (copy_from_user(e->buf, ubuf, len)) { mutex_unlock(&e->lock); return -EFAULT; }
    wmb();
    ret = dma_xfer(e, e->buf_phys, len, false);       /* host -> FPGA */
    mutex_unlock(&e->lock);
    return ret ? ret : len;
}

static const struct file_operations ep_fops = {
    .owner = THIS_MODULE,
    .open  = ep_open,
    .read  = ep_read,
    .write = ep_write,
};

/* ---------------- PCI ---------------- */
static irqreturn_t ep_irq(int irq, void *arg)
{
    struct ep_dma *e = arg;
    u32 st = rd(e, R_STATUS);
    int n = atomic_inc_return(&g_msi_cnt);

    /* MSI 向量由本设备独占: 一律返回 HANDLED。
       若因门铃 MSI 时 STATUS 没有 DONE/ERR 而返回 IRQ_NONE,
       内核会当成 spurious 中断并屏蔽该向量。 */
    dev_info_ratelimited(&e->pdev->dev,
                         "irq: MSI #%d (irq=%d) status=%08x %s\n",
                         n, irq, st,
                         (st & ST_ERR) ? dma_err_str(st) :
                         (st & ST_DONE) ? "dma done" : "doorbell");

    return IRQ_HANDLED;
}

/* ---------------- MSI 自检: 写 BAR0 word15 门铃, 等驱动自己的中断 ---------------- */
static void ep_msi_selftest(struct ep_dma *e)
{
    unsigned long tmo;
    int before;

    if (e->irq < 0) {
        dev_info(&e->pdev->dev, "MSI self-test: 跳过 (当前为轮询模式)\n");
        return;
    }

    before = atomic_read(&g_msi_cnt);

    /* 先读一下 BAR1, 保证前面的配置写已经落地 */
    (void)rd(e, R_STATUS);
    iowrite32(0x1, e->bar0 + R_BAR0_DOORBELL);
    (void)ioread32(e->bar0 + R_BAR0_DOORBELL);      /* flush posted write */

    tmo = jiffies + msecs_to_jiffies(200);
    while (!time_after(jiffies, tmo)) {
        if (atomic_read(&g_msi_cnt) != before) {
            dev_info(&e->pdev->dev,
                     "MSI self-test OK: doorbell -> 收到中断 %d 次 (irq=%d)\n",
                     atomic_read(&g_msi_cnt), e->irq);
            return;
        }
        msleep(1);
    }

    dev_warn(&e->pdev->dev,
             "MSI self-test FAIL: 写了门铃 BAR0[0x3C], 200ms 内没收到中断 "
             "(irq=%d, 检查 MSIEnable/中断路由)\n", e->irq);
}

static int ep_probe(struct pci_dev *pdev, const struct pci_device_id *id)
{
    struct ep_dma *e;
    int ret;

    e = devm_kzalloc(&pdev->dev, sizeof(*e), GFP_KERNEL);
    if (!e)
        return -ENOMEM;
    e->pdev = pdev;
    mutex_init(&e->lock);

    ret = pcim_enable_device(pdev);
    if (ret)
        return ret;

    /* 3DW 头 -> 32 位地址 */
    ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
    if (ret) {
        dev_err(&pdev->dev, "no 32-bit DMA mask\n");
        return ret;
    }

    ret = pcim_iomap_regions(pdev, BIT(BAR_USER) | BIT(BAR_DMA), DRV_NAME);
    if (ret) {
        dev_err(&pdev->dev, "cannot map BARs\n");
        return ret;
    }
    e->bar0 = pcim_iomap_table(pdev)[BAR_USER];
    e->bar1 = pcim_iomap_table(pdev)[BAR_DMA];

    e->buf = dma_alloc_coherent(&pdev->dev, BUF_TOTAL, &e->buf_phys, GFP_KERNEL);
    if (!e->buf)
        return -ENOMEM;
    if (upper_32_bits(e->buf_phys)) {
        dev_err(&pdev->dev, "DMA buffer above 4GB (%llx), 3DW 头不支持\n",
                (u64)e->buf_phys);
        dma_free_coherent(&pdev->dev, BUF_TOTAL, e->buf, e->buf_phys);
        return -ENODEV;
    }

    pci_set_master(pdev);

    ret = pci_alloc_irq_vectors(pdev, 1, 1, PCI_IRQ_MSI);
    if (ret < 0) {
        dev_warn(&pdev->dev, "MSI 不可用 (%d), 用轮询模式\n", ret);
        e->irq = -1;
    } else {
        e->irq = pci_irq_vector(pdev, 0);
        ret = request_irq(e->irq, ep_irq, 0, DRV_NAME, e);
        if (ret) {
            dev_warn(&pdev->dev, "request_irq 失败 (%d), 用轮询\n", ret);
            pci_free_irq_vectors(pdev);
            e->irq = -1;
        }
    }

    /* MSI 目标地址/数据: 本核是 3DW 头, 只能用 32 位地址 */
    if (e->irq >= 0) {
        u32 alo = 0, ahi = 0, dat = 0;

        pci_read_config_dword(pdev, 0x54, &alo);   /* MsgAddrLo */
        pci_read_config_dword(pdev, 0x58, &ahi);   /* MsgAddrHi */
        pci_read_config_dword(pdev, 0x5C, &dat);   /* MsgData   */
        dev_info(&pdev->dev, "MSI: vector irq=%d addr=%08x%08x data=%04x\n",
                 e->irq, ahi, alo, dat & 0xFFFF);
        if (ahi) {
            dev_warn(&pdev->dev,
                     "MSI 地址 >4GB (%08x%08x), 3DW 头不支持 -> 退回轮询\n", ahi, alo);
            free_irq(e->irq, e);
            pci_free_irq_vectors(pdev);
            e->irq = -1;
        }
    }

    /* 字符设备 */
    ret = alloc_chrdev_region(&e->devno, 0, 1, DRV_NAME);
    if (ret)
        goto err_irq;
    cdev_init(&e->cdev, &ep_fops);
    e->cdev.owner = THIS_MODULE;
    ret = cdev_add(&e->cdev, e->devno, 1);
    if (ret)
        goto err_chr;

    /* 创建 /dev/pcie_ep_dma (只注册 cdev 不会自动出现设备节点) */
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 4, 0)
    e->cls = class_create(DRV_NAME);
#else
    e->cls = class_create(THIS_MODULE, DRV_NAME);
#endif
    if (IS_ERR(e->cls)) {
        ret = PTR_ERR(e->cls);
        goto err_cdev;
    }
    if (IS_ERR(device_create(e->cls, NULL, e->devno, NULL, DRV_NAME))) {
        ret = -ENODEV;
        goto err_cls;
    }

    g_ep = e;
    pci_set_drvdata(pdev, e);

    dev_info(&pdev->dev,
             "%s: bar0=%llx bar1=%llx dma_buf=%llx irq=%d dev=/dev/%s(major %u)\n",
             DRV_NAME,
             (u64)pci_resource_start(pdev, BAR_USER),
             (u64)pci_resource_start(pdev, BAR_DMA),
             (u64)e->buf_phys, e->irq, DRV_NAME, MAJOR(e->devno));

    {
        u16 cmd = 0; u32 bar1v = 0;
        pci_read_config_word(pdev, PCI_COMMAND, &cmd);
        pci_read_config_dword(pdev, PCI_BASE_ADDRESS_1, &bar1v);
        u32 ver = 0;
        pci_read_config_dword(pdev, 0x94, &ver);
        dev_info(&pdev->dev, "%s: cfg Command=%04x BAR1=%08x rtl_ver=%08x\n",
                 DRV_NAME, cmd, bar1v, ver);
    }
    dev_info(&pdev->dev, "%s: cfg_bdf=%04x tx_req=%u rx_cpl=%u\n",
             DRV_NAME, rd(e, R_BDF), rd(e, R_TXCNT), rd(e, R_RXCNT));

    ep_regmap_dump(e);      /* BAR1 读写映射检查 */
    dma_selftest(e);        /* 上电自检, 结果看 dmesg */
    ep_msi_selftest(e);     /* 门铃拉中断, 打印 MSI 收到日志 */
    return 0;

err_cls:
    class_destroy(e->cls);
err_cdev:
    cdev_del(&e->cdev);
err_chr:
    unregister_chrdev_region(e->devno, 1);
err_irq:
    if (e->irq >= 0) { free_irq(e->irq, e); pci_free_irq_vectors(pdev); }
    dma_free_coherent(&pdev->dev, BUF_TOTAL, e->buf, e->buf_phys);
    return ret;
}

static void ep_remove(struct pci_dev *pdev)
{
    struct ep_dma *e = pci_get_drvdata(pdev);

    g_ep = NULL;
    device_destroy(e->cls, e->devno);
    class_destroy(e->cls);
    cdev_del(&e->cdev);
    unregister_chrdev_region(e->devno, 1);
    if (e->irq >= 0) { free_irq(e->irq, e); pci_free_irq_vectors(pdev); }
    dma_free_coherent(&pdev->dev, BUF_TOTAL, e->buf, e->buf_phys);
    pci_clear_master(pdev);
}

static const struct pci_device_id ep_ids[] = {
    { PCI_DEVICE(0x1A35, 0x8010) },        /* dyq pcie ep device 8010 */
    { PCI_DEVICE(0x10EE, 0x8010) },        /* 兼容原 Xilinx VID 版本 */
    { 0, }
};
MODULE_DEVICE_TABLE(pci, ep_ids);

static struct pci_driver ep_driver = {
    .name     = DRV_NAME,
    .id_table = ep_ids,
    .probe    = ep_probe,
    .remove   = ep_remove,
};

module_pci_driver(ep_driver);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("dyq");
MODULE_DESCRIPTION("dyq pcie ep device 8010 minimal DMA driver");
