# pcie_ep_dma — dyq pcie ep device 8010 驱动与上板自检

## 1. 编译

```sh
sudo apt install linux-headers-$(uname -r)
cd sw
make
```

产物：`pcie_ep_dma.ko`

## 2. 加载

```sh
sudo insmod pcie_ep_dma.ko
dmesg | tail -20
```

probe 时会自动做一次 **1KB 内存→设备→内存** 回环比对，并做一次 **MSI 门铃自检**，实测日志：

```
pcie_ep_dma: MSI: vector irq=36 addr=00000000fee00438 data=0000
pcie_ep_dma: irq: MSI #1 (irq=36) status=00000002 dma done
pcie_ep_dma: irq: MSI #2 (irq=36) status=00000002 dma done
pcie_ep_dma: selftest OK: 内存->设备->内存 搬运 1024 字节, 数据一致 (done_tlp=72)
pcie_ep_dma: irq: MSI #3 (irq=36) status=00000002 dma done
pcie_ep_dma: MSI self-test OK: doorbell -> 收到中断 3 次 (irq=36)
```

- `selftest OK`：主机 MemRd → 设备回环缓冲 → 主机 MemWr 的整条 DMA 通路正常。
  `done_tlp` 是累计值，重载驱动不清零；重新烧 bit/重新枚举后从 0 开始。
- `MSI: vector ...`：主机为 MSI 分配的地址/数据（本核 3DW，只支持 32 位地址；
  地址 >4GB 时驱动会自动退回轮询）。
- `irq: MSI #n ...`：驱动中断处理函数真的被调用到了。
- `MSI self-test OK`：驱动写 BAR0 word15 门铃，EP 发 MSI，主机收到并进入本驱动中断。
- 若出现 `MSI self-test FAIL`：中断没送到（检查 MSIEnable、`/proc/interrupts`、
  主机是否禁止 MSI），DMA 仍可用轮询完成。

模块参数：

```sh
sudo insmod pcie_ep_dma.ko dma_irq_en=0   # 关闭 DMA 完成 MSI（纯轮询）
```

若失败，dmesg 会打印：

```
dma err: dir=.. len=.. status=........ (<解码原因>) tx=.. rx=.. bdf=.... lb=........
xfer timeout: dir=.. len=.. status=........ tx_req=.. rx_cpl=.. bdf=.... lb=........
```

`status[15:8]` 错误码含义（驱动已解码成括号里的文字）：

| 码 | 含义 | 优先排查 |
|---|---|---|
| 0x01 | Cpl Status != SC (UR/CA/CRS) | 主机地址/请求合法性 |
| 0x02 | 写方向载荷欠载 (ERR_UDF) | 回环缓冲是否装够（看 `lb` 的 lb_cnt） |
| 0x03 | MemRd 完成包超时 | 链路/信用/RID |
| 0x04 | 启动参数非法 | LEN/SRC 对齐、>4096 |
| 0x05 | Cpl ByteCount 不符 | 主机返回长度异常 |

`lb` = `{1'b0, lb_cnt[10:0], lb_wr[9:0], lb_rd[9:0]}`，即
`lb_cnt = (lb>>20)&0x7FF`。写方向失败时 `lb_cnt=0` 表示回环缓冲被读空（上一段 host→FPGA 没装够）。

- `bdf=0000`：主机没在配置请求里给出总线号
- `tx_req=0`：请求没发出去（信用/链路）
- `tx_req>0, rx_cpl=0`：请求发出但主机未回完成包（RID 或 TLP 被丢弃）

## 3. 用户态测试

```sh
sudo sh test.sh          # 默认 4096 字节
sudo sh test.sh 1024     # 指定长度 (<=4096, 4 字节对齐)
```

输出 `PASS: N 字节 内存->设备->内存 数据一致` 即通过。
脚本在 `dd` 失败时会自动打印方向（`dir=0` 写设备 / `dir=1` 读设备）并附上最近 20 行 dmesg，
直接把错误码和 `lb` 状态带出来，便于定位。

## 4. 寄存器（BAR1，4KB）

| 偏移 | 名称 | 说明 |
|---|---|---|
| 0x00 | SRC_LO | 主机物理地址低 32 位 |
| 0x04 | SRC_HI | 保留（3DW 头，必须 0） |
| 0x08 | LEN | 字节数（≤4096，4 字节对齐） |
| 0x0C | CTRL | bit0 启动(自清)、bit1 方向(0=host→FPGA,1=FPGA→host)、bit2 完成 MSI（驱动默认置 1，仍轮询状态） |
| 0x10 | STATUS | bit0 busy、bit1 done、bit2 err、[15:8] 错误码 |
| 0x14 | DONE_CNT | 完成的 TLP 数 |
| 0x18 | M_AXIS_LAST | 最后收到的数据字（调试） |
| 0x1C | M_AXIS_CNT | 已收到的数据拍数（调试） |
| 0x20 | CFG_BDF | 捕获到的本设备 BDF（应为 0100） |
| 0x24 | TX_REQ_CNT | 已发出的 DMA 请求 TLP 数 |
| 0x28 | RX_CPL_CNT | 已收到的 Cpl/CplD 数 |

## 5. 设备名

`lspci` 显示的名字来自主机 `pci.ids`。RTL 里 VID:DID = `10EE:8010`；
在主机上执行 `doc/add_pci_ids_dyq.sh` 后显示为 `dyq pcie ep device 8010`。

## 6. 上板压测/恢复脚本

`sw/hw_test/` 下有通用脚本（BDF/BAR 可用环境变量覆盖）：

```sh
sudo sh hw_test/stress.sh 400 5        # 5G，400 次 4KB 回环
sudo sh hw_test/recover_test.sh 3 50   # 3 轮拆链/重训/重枚举自恢复
sudo sh hw_test/relink.sh              # 烧写后重新枚举 / 掉链恢复
```

## 7. 卸载

```sh
sudo rmmod pcie_ep_dma
```
