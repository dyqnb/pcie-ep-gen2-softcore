# tl_dma 模块设计（替代 tl_cfg 的顶层封装）

> 目标：用**一个模块** `tl_dma` 取代 `tl_cfg` 在 `pcie_ep_top` 中的位置，
> 内部包办配置空间 / BAR 译码 / DMA 引擎，对外只暴露
> **AXI-Stream 数据流** 与 **BAR0 用户寄存器接口**。

---

## 1. 顶层端口（用户可见部分）

```verilog
module tl_dma #(
    parameter [15:0] VENDOR_ID  = `PCIE_VENDOR_ID,
    parameter [15:0] DEVICE_ID  = `PCIE_DEVICE_ID,
    parameter [31:0] BAR0_MASK  = 32'hFFFF_F000,   // 4KB  用户寄存器窗口
    parameter [31:0] BAR1_MASK  = 32'hFFFF_0000,   // 64KB DMA 缓冲/寄存器窗口
    parameter [15:0] RD_TO      = 16'd40000        // MemRd 完成超时（时钟拍）
)(
    // ---- 时钟/链路 ----
    input  wire        clk, rst_n, link_up, in_recovery,
    input  wire        cur_gen2,

    // ---- 到 DLL (接收) ----
    input  wire        rx_tlp_vld,  [11:0] rx_tlp_seq, [95:0] rx_tlp_hdr, [127:0] rx_tlp_dw,
    input  wire        rx_pl_vld,   [7:0] rx_pl_off, [2:0] rx_pl_cnt,
    input  wire [31:0] rx_pl_data,  rx_pl_last, [7:0] rx_pl_len,
    // ---- 到 DLL (发送) ----
    output wire        ld_vld, [95:0] ld_hdr, [127:0] ld_data, [5:0] ld_ndw, ld_type,
    input  wire        ld_rdy,
    output wire        pl_vld, [7:0] pl_data, input wire pl_rdy,
    input  wire [11:0] cpl_avail, p_avail, np_avail,
    output wire        cpl_drain, post_drain, np_drain,

    // ---- 用户接口 1: BAR0 寄存器窗口 ----
    output wire        bar0_we, [9:0] bar0_addr, [31:0] bar0_wdata,
    input  wire [31:0] bar0_rdata,

    // ---- 用户接口 2: AXI-Stream 数据流 ----
    //   host -> FPGA  (DMA 读, 完成包数据流出)
    output wire        m_axis_tvalid, [31:0] m_axis_tdata, [3:0] m_axis_tkeep,
    output wire        m_axis_tlast,  input wire m_axis_tready,
    //   FPGA -> host  (DMA 写, 用户数据流入)
    input  wire        s_axis_tvalid, [31:0] s_axis_tdata, [3:0] s_axis_tkeep,
    input  wire        s_axis_tlast,  output wire s_axis_tready,

    // ---- 状态 ----
    output wire        dma_busy, dma_done, dma_err
);
```

未使用（保留给调试）：`msi_req` 内部由 DMA 完成事件与用户 doorbell 共同驱动。

---

## 2. `tl_dma` 内部结构

```
                     rx_tlp_*  rx_pl_*
                         │
                 ┌───────▼────────┐
                 │ rx_split       │  Fmt/Type 判 Cpl ?
                 │  (组合分流)     │
                 └──┬──────────┬──┘
              请求   │          │ Cpl/CplD
        ┌───────────▼──┐   ┌───▼─────────────┐
        │ tl_cfg        │   │ cpl_rx           │
        │  配置空间     │   │  Tag 匹配        │
        │  BAR0/BAR1 译码│   │  状态/长度校验    │
        │  CplD 生成    │   │  超时            │
        │  MSI          │   │  → m_axis 流     │
        └──┬────────┬──┘   └───┬──────────────┘
   BAR0 请求│        │Cpl/MSI    │ 完成事件
           ▼        ▼           ▼
      (用户)   ┌──────────────────────┐
               │ tx_arb               │  优先级: CplD > MSI > DMA
               │  → ld_* / pl_*       │
               └───────┬──────────────┘
                       │
             ┌─────────▼─────────┐
             │ dma_engine        │
             │  寄存器组 (BAR1)   │
             │  MemRd / MemWr    │
             │  s_axis / m_axis  │
             └───────────────────┘
```

---

## 3. BAR1 寄存器映射（DMA 控制）

| 偏移 | 名称 | 属性 | 说明 |
|---|---|---|---|
| 0x00 | `SRC_LO` | RW | 主机地址低 32 位（MemRd 时为源；MemWr 时为目的） |
| 0x04 | `SRC_HI` | RW | 高 32 位（3DW 头，当前保留，必须写 0） |
| 0x08 | `LEN` | RW | 传输字节数（≤ 4096，4 字节对齐） |
| 0x0C | `CTRL` | RW | bit0=启动(自清) bit1=方向(0=host→FPGA,1=FPGA→host) bit2=完成中断 |
| 0x10 | `STATUS` | RO | bit0=busy, bit1=done, bit2=err, bit[15:8]=错误码 |
| 0x14 | `DONE_CNT` | RO | 完成的 TLP 数 |
| 0x18 | `M_AXIS_LAST` | RO | 最后收到的数据字（调试） |
| 0x1C | `M_AXIS_CNT` | RO | 已收到的数据拍数（调试） |
| 0x20 | `CFG_BDF` | RO | 捕获到的本设备 BDF（应为 `0100`） |
| 0x24 | `TX_REQ_CNT` | RO | 已发出的 DMA 请求 TLP 数 |
| 0x28 | `RX_CPL_CNT` | RO | 已收到的 Cpl/CplD 数 |

### 3.0 STATUS 错误码

`STATUS = {16'd0, errcode[7:0], 5'd0, err, done, busy}`；`errcode` 只在 `err=1` 时有意义：

| 值 | 含义 |
|---|---|
| `0x01` | 完成包 Status != SC（UR / CA / CRS） |
| `0x02` | 写方向载荷欠载：大包（`D_WR`）用 0 填满当前 TLP 后报错；小包（`D_PRE`）直接中止并报错，避免永久 busy |
| `0x03` | MemRd 完成包超时（`RD_TO` 拍到仍未收到匹配 Cpl） |
| `0x04` | 启动参数非法（len=0 / len 非 4 字节倍数 / len>4096 / 源地址未 4B 对齐 / SRC_HI≠0） |
| `0x05` | 完成包 ByteCount 与本次 MemRd 请求长度不符 |

启动参数校验由硬件兜底：非法参数不会发出任何 TLP，直接置 `err` 并给出 `0x04`。

传输期间（`busy=1`）主机对 BAR1 `SRC_LO/SRC_HI/LEN/CTRL` 的写被硬件丢弃，
避免改到飞行中的传输参数；软件应先轮询 `busy=0` 再重新编程。

> 数据缓冲不映射进 BAR1（避免主机直接读写大块 RAM）；BAR1 只放控制寄存器。
> 传输期间 `SRC_LO` 随 TLP 自动推进：MemWr 每个 TLP 加 128 字节（最后一包可短），
> MemRd 每包加 4/8/12/16 字节（按剩余长度，最后一包可短）；驱动每次启动前重写基地址即可。

### 3.1 顶层回环（demo）

`pcie_ep_top` 把 `tl_dma` 的 `m_axis` 写入 4KB 缓冲 `loop_buf[1024]`，`s_axis` 从该缓冲读出：

```
主机内存 A --DMA读--> m_axis --> loop_buf --> s_axis --DMA写--> 主机内存 B
```

驱动自检：A 填 `0x10000000+i` → DMA 读 → DMA 写 → `memcmp(A,B)`。
因此上层看到的语义就是一次 **内存→设备→内存** 的 memcpy。

---

## 4. 数据流

### 4.1 FPGA → host（DMA 写）

```
用户逻辑 --s_axis--> dma_engine 组 TLP (MemWr, 3DW 头, ≤128B 载荷)
                     → tx_arb → dl_tx (消耗 P 头信用 + ceil(ndw/4) 数据信用) → 链路
每帧一个 TLP，发出后等 ACK（DLL 层负责重传），一直发到 LEN 字节发完
```

`dl_tx` 对 `ld_ndw <= 4` 的小包从 `ld_data` 取载荷（不走 `pl_*` 字节流）。
因此 `tl_dma` 在 `D_PRE` 状态先把 1..4 个 `s_axis` 字预取进 `dma_wdata`，
小包（≤16B）直接以 `ld_data` 发出；>16B 的包仍由 `D_WR` 把 `s_axis` 串行化成
`pl_*` 字节流。这样 4/8/12/16B 写不会再因为 `pl_rdy` 与 `ld_rdy` 互锁而卡死。

### 4.2 host → FPGA（DMA 读）

```
dma_engine 发 MemRd (3DW 头, 无载荷, 消耗 NP 头信用, Tag=0)
   每包读 min(16, 剩余) 字节 → 最后一包可以是 4/8/12/16B, 不越界
   → 主机回 CplD
   → 只接收 Tag==0 且 RequesterID==cfg_bdf 的完成包
   → Status=SC 且 ByteCount==请求字节数才输出 1..4 拍到 m_axis
   → 收到的 Cpl 若 Status 非 SC / ByteCount 不符 / 超时 → 置 err 并给出错误码
达到 LEN 字节 → done
```

完成包只允许一个 outstanding（`rd_os`），`cpl_pend` 未处理完时不再接收新的 Cpl；
`RD_TO` 拍内收不到匹配完成包则报 `0x03`，避免 DMA 永久 busy。

---


### 4.3 RequesterID（设备发起请求的关键）

设备自己发 MemRd/MemWr 时，TLP 头的 Byte4/Byte5 必须填**本设备的 BDF**，
否则主机会当作非法请求，CplD 也无法按 RID 路由回来。

PCIe Spec 2.2.6.2 + Fig 2-16：Type0 配置请求的 **byte8 = Bus Number、
byte9 = Device/Function Number**，Function 必须捕获这两个值并用于自己发起的请求。本设计：

```
bdf_q <= cur_cid;                            // {Bus, Dev[7:3], Fn=000}
MemWr/MemRd 头: byte4 = cfg_bdf[7:0] (Dev/Fn); byte5 = cfg_bdf[15:8] (Bus);
```

`sim/tl_dma` 的 case0 专门验证：注入 CfgRd0(byte8=01, byte9=00) → 检查 `cfg_bdf==0x0100`
→ 后续 MemWr/MemRd 头的 byte5=0x01、byte4=0x00。

## 5. 对下层的最小改动（前置条件）

| 模块 | 改动 | 原因 |
|---|---|---|
| `dl_fc` | 新增 **NP 信用** 跟踪 + `np_avail` 输出；发送侧数据信用按 **4DW 单位** 记账 | MemRd 需要 NP；无载荷 TLP（MemRd/Cpl）不再消耗数据信用。入站侧仍按“每帧 1 个数据信用”返还（本 EP 只接收单 DW 的 BAR/Cfg 写，1DW=1 信用，等价） |
| `dl_tx` | `ld_type` 1bit → **2bit**（Cpl / Posted / NP）；增加 `drain_cred` 精确扣除数据信用 | 三路信用选择；按 `ceil(ndw/4)` 扣数据信用，无需载荷的包为 0 |
| `dl_rx` | 收到 **Cpl 不消耗** P/NP 信用（`rxc_en` 屏蔽） | 否则我们通告的 CREDITS_ALLOCATED 会被错误递减 |
| `tl_cfg` | 暴露 `txreq_*`（把内部 Cpl/MSI 请求交给父模块仲裁）；`ld_*` 改为 sticky 握手 | 现在它独占 `ld_*`；sticky 保证 `ld_vld` 到 `ld_rdy` 之间 `ld_hdr/ld_data` 稳定 |
| `tl_dma` | 小包写预取、读粒度/校验/超时、busy 写保护、参数校验 | 见第 3、4 节；错误码见 3.0 |

---

## 6. 验证计划

| 级别 | 内容 |
|---|---|
| 单元 | `sim/tl_dma` directed TB：MemWr 64B/小包写 4/8/12/16B、MemRd 16B 与 8/12B（非 16 倍数）、Cpl Status 错误、ByteCount 不符、Cpl 超时、Tag/RID 不匹配过滤、非法参数、busy 期间 BAR1 写保护、BDF 锁存、BAR1 寄存器回读 |
| 集成 | `sim/loop_e2e` 顶层回环 memcpy；`sim/dl_test` 全栈 Cpl/MSI 行为 |
| 系统 | `sim/pipe_top` 链路观测；`sim/gt_top +SCENARIO=speed_change` 真 GT |

---

## 7. E68 缺陷修复记录

在 Gen2 DMA 走查中定位并修复了以下问题（均新增了回归用例）：

| # | 缺陷 | 后果 | 修复 |
|---|---|---|---|
| 1 | `dl_tx` 对 `ld_ndw<=4` 从 `ld_data` 取载荷，但 `tl_dma` 小包写从不装载 `ld_data`，且不等 `pl_*` | 4/8/12/16B 写永久卡死（`busy=1`、不完成） | 新增 `D_PRE` 状态，把 1..4 个 `s_axis` 字预取进 `dma_wdata`（= `ld_data`）后再发请求 |
| 2 | `tl_cfg` 的 `ld_vld` 只保持 1 拍，若 `ld_rdy` 被 DMA 请求抢占变低 | CplD/MSI 静默丢失 → 主机 completion timeout | 改为 sticky 握手：`ld_*` 保持到 `ld_vld && ld_rdy` |
| 3 | 读方向固定每包 16B | 长度非 16 倍数时越界读 | 每包读 `min(16, 剩余)`，1..4DW |
| 4 | `m_axis` 固定输出 4 拍 | ByteCount<16 时输出多余/陈旧数据 | 按 CplD ByteCount 输出 1..4 拍，`tlast` 正确 |
| 5 | 完成包不校验 Tag/RequesterID/Status/ByteCount | 垃圾/陈旧 Cpl 被误收；UR 也当成功；部分数据被写出 | 只收匹配 Tag=RID 且 outstanding 的 Cpl；SC 且 BC 相符才输出数据 |
| 6 | 读无完成超时 | 丢 Cpl 后 DMA 永久 busy | `RD_TO` 拍超时报 `0x03`，recovery 期间暂停计数 |
| 7 | 数据信用每个 TLP 都扣 1 | 无载荷 TLP 也扣，信用泄漏最终链路停摆 | `drain_cred = ceil(ndw/4)`，无载荷为 0 |
| 8 | `ld_rdy` 只要求信用非 0 | 128B 包只凭 1 个信用就发出（协议违例） | 要求 `cred >= req_cred` |
| 9 | 启动参数不校验 | 非法 len/地址会发非法 TLP 或锁死 | 硬件校验，报 `0x04` |
| 10 | busy 期间 BAR1 可写 | 主机可改飞行中的 SRC/LEN/CTRL | busy 时丢弃 BAR1 写 |
| 11 | Recovery 期间仍发请求/收数据 | dl_tx 冻结时 TL 侧可能丢拍 | `ld_vld`/`s_axis_tready`/启动/超时都加 `in_recovery` 门控 |

错误码与 `STATUS` 定义见 3.0；驱动 `sw/pcie_ep_dma.c` 已同步按错误码打印原因，寄存器映射未变。
