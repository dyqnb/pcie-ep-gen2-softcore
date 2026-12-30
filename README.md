# PCIe Gen2 x1 EP 软核（XC7A35T / Verilog）

> 版本 **v1.6** · 2026-12-10 · 已验证构建 `work_v25i` · RTL_VERSION=0x28
>
> vibecoding 设计的 PCIe Endpoint 软核（LTSSM / DLL / TL 全部 RTL 实现），
> 不使用 Xilinx PCIe 硬核，基于 7 系列 GTP + PIPE 收发；
> 内置 4KB DMA 回环演示、Linux 字符驱动、完整仿真与上板验证工程。
> v1.6 重点解决长期压测掉链：2.5G/5G 各 400 次、5G 5000 次连续回环零失败，
> 掉链后支持软件重新训练自恢复（无需重烧 FPGA）。

---

## 1. 这是什么

一套可在 **Xilinx Artix-7 XC7A35T-FGG484-2** 上直接跑通的 **PCIe Gen1/Gen2 x1 Endpoint 软核**，包含：

- PCIe 物理层适配（GTP + Xilinx PIPE wrapper）
- 链路训练 LTSSM（Detect / Polling / Configuration / L0 / Recovery / Gen2 切速）
- 数据链路层（TLP/DLLP 组帧解帧、8b/10b、加扰/解扰、LCRC、ACK/NAK、重放、流控信用）
- 事务层（Type0 配置空间、BAR0/BAR1、MemRd/MemWr/CplD、MSI）
- 4KB DMA 回环演示（host→FPGA / FPGA→host）
- Linux 字符设备驱动 + 自检 + 用户态测试脚本
- 13 组仿真回归 + 上板实测记录 + 8 探针 ILA 调试

适合：PCIe 协议学习、FPGA 原型验证、教学/课设、二次开发底座。

---

## 2. 已验证结果（v1.6 / work_v25i）

| 项目 | 结果 |
|---|---|
| 综合 / 实现 / 比特流 | **PASS**（Vivado 2019.1，XC7A35T-FGG484-2） |
| 时序 | **WNS +0.016 ns / TNS 0 / WHS +0.048 ns / WPWS +0.970 ns**，全部满足 |
| 资源 | LUT 10215 / 20800（49.1%），FF 11960 / 41600（28.8%），BRAM 23.5 / 50，DSP 0 |
| 链路 | L0，link_up=1，dl_active=1；Gen1/Gen2 均可训练，5G 实测 `5GT/s (ok)` |
| 驱动 probe | `regmap OK`，`rtl_ver=00000028`，`selftest OK`，`MSI self-test OK` |
| 2.5G 压测 | 400 次 4KB DMA+MSI **全 PASS** |
| 5G 压测 | 400 次 + 2000 次 + 5000 次长跑 **全 PASS** |
| 速率切换 | 5G↔2.5G 双向切换（驱动不卸载）各 100 次 **全 PASS** |
| 掉链恢复 | 拆链/重训/重枚举 3 轮，**3/3 自恢复，无需重烧 FPGA** |
| 错误状态 | 压测后 EP/RP `CorrErr- NonFatalErr- FatalErr-` |
| MSI | 每次 4KB 回环 2 次中断，`/proc/interrupts` 持续增长 |

> v1.5 及更早版本在连续压测几十次内会掉链（2.5G i=64、5G i=21/24），
> 且掉链后必须重烧 FPGA。根因（重放定时器、T_DQ_MIN、Detect 接收检测）
> 与修复证据见 `docs/09_版本与修复记录.md`。

---

## 3. 目录结构

```
pcie_ep_gen2_v1.6_20261210/
├─ README.md                 本文件
├─ CHANGELOG.md              版本与修复摘要
├─ src/                      RTL 源码
│  ├─ common/                全局参数、扰码/LFSR 常量
│  ├─ mac/                   LTSSM、帧编解码、TS 生成/检查、MAC 顶层
│  ├─ dl/                    DLL（TLP/DLLP、CRC、ACK/NAK、重放、流控）
│  ├─ tl/                    配置空间、BAR0、DMA 事务层
│  ├─ phy/                   GTP/PIPE 适配 + Xilinx PIPE wrapper 栈
│  └─ top/                   pcie_ep_top 板级顶层
├─ sim/                      13 组 XSim 回归（tb + tcl + run.bat）
├─ proj/                     Vivado 工程生成/构建/烧写/ILA 脚本
├─ constraints/              板级 XDC（引脚、时钟、时序）
├─ sw/                       Linux 驱动、Makefile、test.sh、驱动说明
├─ tools/                    LFSR 并行化生成脚本
├─ bit/                      已验证比特流 + ILA 探针文件
└─ docs/                     详细设计 / Gen2 架构 / 测试 / 使用 / 修复记录
```

---

## 4. 快速开始

### 4.1 环境

- Vivado **2019.1**（工程脚本按该版本编写）
- 板卡：XC7A35T-FGG484-2，PCIe 插槽 100MHz 参考时钟，x1 lane
- 主机：Linux（驱动在 5.x/6.x 内核上验证），需 `linux-headers-$(uname -r)`

### 4.2 生成比特流

```bat
cd proj
set PCIE_WORK=work_v25i
run.bat bit
```

产物：`proj\work_v25i\pcie_ep_a35t.runs\impl_1\pcie_ep_top.bit`

> 也可以直接用 `bit/pcie_ep_top.bit`（就是本构建已验证的比特流）。

### 4.3 烧写

Vivado Hardware Manager 打开 `bit/pcie_ep_top.bit` 下载；或：

```tcl
open_hw
connect_hw_server -url localhost:3121
open_hw_target
current_hw_device [lindex [get_hw_devices] 0]
set_property PROGRAM.FILE {<路径>/pcie_ep_top.bit} [current_hw_device]
program_hw_devices [current_hw_device]
```

`.bit` 掉电即丢；需要上电自启动请烧 SPI Flash（见 `docs/08_软核使用文档.md`）。

> **上电顺序（实测）**：FPGA 为空卡时个别 BIOS 枚举不到设备/启动变慢。
> 推荐先让主机正常进系统，再 JTAG 配置 FPGA，然后做一次 Link Disable/Enable + rescan
> 重新枚举。详见 `docs/08_软核使用文档.md` 8.3。

### 4.4 驱动与测试

```sh
cd sw
make
sudo insmod pcie_ep_dma.ko
dmesg | tail -20                 # 期望 rtl_ver=00000028 / selftest OK / MSI self-test OK
sudo sh test.sh 1024
sudo sh test.sh 4096
```

看到 `PASS: N 字节 内存->设备->内存 数据一致` 即成功（单次上限 4096 字节）。

---

## 5. 关键规格

| 项目 | 参数 |
|---|---|
| 协议 | PCIe Base 2.0，Gen1 2.5GT/s / Gen2 5GT/s |
| Lane | x1 |
| 角色 | Endpoint（Type0 配置空间，单 Function） |
| BAR | BAR0 4KB（用户寄存器）+ BAR1 4KB（DMA 寄存器） |
| 地址 | **3DW 头，仅 32 位地址**（BAR/DMA 地址需 < 4GB） |
| MPS | 128B |
| DMA | 4KB 内部回环缓冲；读方向 16B/TLP，写方向 ≤128B/TLP；单次传输 ≤4KB |
| MSI | 1 vector（MSI Cap @0x50）；已上板验证：`Enable+`，驱动能正常收到中断 |
| 中断 | MSI；BAR0 word15 写任意值触发一次 MSI；驱动 probe 自动自检 |
| DMA 完成中断 | `CTRL.bit2`，驱动默认置 1（`dma_irq_en=0` 关闭），完成判定仍轮询 |
| 掉链恢复 | v1.6 起支持软件重训自恢复（Link Disable/Enable + rescan），无需重烧 |
| 参考时钟 | 100MHz 差分（插槽） |
| 器件 | XC7A35T-FGG484-2 |

---

## 6. 使用边界与已知限制

### 6.1 适用（推荐用途）

- PCIe 协议学习、LTSSM/DLL/TL 源码研究、课堂教学。
- FPGA 原型验证、实验室台架、算法/数据通路的上板联调底座。
- 在**受控环境**下做二次开发（自己替换 BAR0/回环缓冲、扩展 DMA、加用户逻辑）。
- 需要“看得见、改得动”的 PCIe 软核，而不是黑盒 IP 的场景。

### 6.2 不适用（请勿用于）

- **量产产品**、需要 PCI-SIG 一致性/互操作认证的产品。
- 功能安全、医疗、汽车、航空、核电等**高可靠/高安全**场景。
- 长期无人值守、要求 7×24 稳定运行的关键业务。
- 需要 Gen3/Gen4、多 Lane（x2/x4/x8/x16）、>4GB 地址、64 位 BAR 的系统。
- 需要 SR-IOV、AER、ASPM/L1、ARI、MSI-X、多 Function 的系统。
- 不可信多租户/虚拟化直通等对 IOMMU、隔离、QoS 有强要求的场景。
- 直接拿本包去做 PCIe 认证、产品入网、招标应答。

### 6.3 技术限制

- 仅 x1、仅 Gen1/Gen2，不支持 Gen3+。
- 仅 3DW 头 / 32 位地址；不支持 64 位 BAR、>4GB DMA 地址。
- MPS=128B；DMA 读请求粒度 16B（性能优先可改为更大读请求）。
- 单次传输 ≤4KB；更大传输需应用分多次或扩展 DMA/缓冲。
- 单 Function，无 SR-IOV / AER / ASPM 深度支持 / ARI。
- MSI 仅 1 vector；无 MSI-X。
- 4KB 内部回环缓冲、BAR0 均为**演示实现**，产品化请替换为用户逻辑。
- 无 PCIe 热插拔、电源管理、错误上报（AER）等完整企业级特性。

### 6.4 环境与验证边界

- 仅在 **XC7A35T-FGG484-2 + Vivado 2019.1 + 特定 Linux 主机/内核**上实测通过；
  换板卡、换器件速度等级、换主机/BIOS、换内核版本均可能需要重新适配与验证。
- 时序结果（WNS/WHS）只对本次 `work_v25i` 构建、该器件/约束成立；
  改动 RTL、约束、Vivado 版本后必须重新跑实现与时序。
- **上电顺序敏感**：FPGA 未配置时，个别 BIOS 可能枚举不到设备或启动变慢；
  推荐"主机先启动 → JTAG 配置 → 软件重枚举"，或把 bit 固化到 SPI Flash。
- **掉链可能影响主机**：极端情况下链路异常会让主机内核在访问失效设备时卡顿/无响应；
  压测或调试时建议先卸驱动、摘设备，并保留物理重启手段。
- 未做高温/低温、长时间老化、电源波动、EMC/EMI 测试；
  "5000 次/数十分钟"为本次实验室连续压测结果，不等同于 7×24 老化结论。
- 未覆盖所有主机厂商的 PCIe 根复合体；个别 BIOS/RC 可能对软核兼容性不同。

### 6.5 合规与责任边界

- 本包为个人 vibecoding 设计工程，非 Xilinx/PCI-SIG 官方 IP，不提供质量/适销性/特定用途担保。
- `PCIE_VENDOR_ID` 当前为 `10EE`（Xilinx 示例 ID）。**商用/公开销售前请改为自己申请
  的 VID/DID**，并自行承担 PCI-SIG、商标、出口管制等合规责任。
- `src/phy/xpipe/` 为 Xilinx 生成的 PIPE wrapper 源码，受 Xilinx 许可约束；
  使用需自备合法 Vivado 许可，不得单独抽取转售。
- 不包含 FPGA 开发板、Vivado 许可证、PCI-SIG 会员/VID、第三方认证费用。
- 因超出上述边界使用导致的后果，由使用者自行承担。

---

## 7. 文档索引

| 文档 | 内容 |
|---|---|
| `docs/01_方案与可行性分析.md` | 方案选型、可行性、风险 |
| `docs/02_架构设计.md` | 总体架构与模块划分 |
| `docs/03_详细设计.md` | 113KB 详细设计（逐模块/状态机/时序） |
| `docs/04_Gen2架构设计.md` | Gen2 切速与 PIPE 细节 |
| `docs/05_tl_dma模块设计.md` | DMA 事务层设计 |
| `docs/06_PCIe建链全过程教程.md` | 从复位到 L0 的建链过程 |
| `docs/07_测试文档.md` | 仿真回归 + 上板测试 + 结果 |
| `docs/08_软核使用文档.md` | 接口、寄存器、DMA 编程、集成、排错 |
| `docs/09_版本与修复记录.md` | v1.3/v1.6 根因分析与实测证据 |
| `docs/10_MSI上板验证日志.txt` | MSI 中断实测日志（dmesg / /proc/interrupts / lspci） |
| `docs/框图_模块划分.html` | 模块划分框图 |

---

## 8. 许可与交付说明（模板，卖家可按需修改）

- 本包为个人 vibecoding 设计工程，非 Xilinx/PCI-SIG 官方 IP，不提供任何形式的质量担保。
- 交付内容：本目录全部源码、仿真、工程脚本、约束、驱动、已验证比特流、文档。
- 不包含：FPGA 开发板、Vivado 许可证、PCI-SIG 会员/VID。
- 购买者获得**个人学习/原型开发**使用权；未经许可不得二次转售、公开传播或用于量产认证。
- 商用前请自行完成：VID/DID 申请、PCIe 一致性/互操作测试、Xilinx 许可合规、产品认证。

---

## 9. 版本沿革（简表）

| 版本 | RTL | 关键变化 | 能否用于交付 |
|---|---|---|---|
| Gen1 v1.0 | — | 仅 Gen1 2.5GT/s，链路/协议栈基线 | 历史留档 |
| Gen2 v1.0 | — | 首次实测 5GT/s x1 | 历史留档 |
| Gen2 v1.1 | — | 时序/资源优化 | 历史留档 |
| Gen2 v1.2 | — | 新增 BAR1 + DMA + Linux 驱动 | 历史留档 |
| Gen2 v1.3 | 0x21 | 修复重放越窗等；单次 4KB + MSI 通过 | 压测会掉链，不建议 |
| Gen2 v1.5 | 0x21 | **与 v1.3 同一个 bit**，仅修文档 | 不建议（无新功能） |
| **Gen2 v1.6** | **0x28** | 修复压测掉链 + 掉链自恢复 | **推荐交付** |

> 上表是本包与历史版本的简要对比；更完整的版本索引由卖家在 archive 中维护
> （`VERSION_INDEX.md`，含各版 SHA256 与差异说明）。
> 板上一版可用 `setpci -s <BDF> 0x94.l` 确认：`0x28`=v1.6，`0x21`=v1.3/v1.5。

---

*构建标识：`work_v25i` / `pcie_ep_top.bit` / RTL_VERSION=0x28 / 2026-12-10*
