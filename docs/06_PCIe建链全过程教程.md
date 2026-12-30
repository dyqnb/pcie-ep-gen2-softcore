# PCIe 从 GT 到建链全过程详解（xc7a35t / GTPE2 / Gen1·Gen2 x1 EP）

> 本文以本工程（`design_g2/`）的实际实现为准，逐层讲解 **上电 → GT 就绪 → 链路训练 → L0 → DLL 初始化 → 枚举**
> 的完整过程，每一步都对应到具体模块和信号。文中 `文件:行号` 指向当前归档版本源码。

---

## 0. 全局地图

### 0.1 五层分工

```
   主机 CPU
      │  (MMIO / 配置读写)
      ▼
 ┌───────────────────────────────────────────────┐
 │ 5. TL 层  tl_cfg / tl_bar0                    │  配置空间、BAR、MSI、TLP 解析与生成
 ├───────────────────────────────────────────────┤
 │ 4. DLL 层 dl_top / dl_rx / dl_tx / dl_fc      │  帧封装(8B/10B 数据流)、LCRC、ACK/NAK、
 │                                               │  流控信用 FC、重传
 ├───────────────────────────────────────────────┤
 │ 3. MAC 层 ltssm / frame_enc / frame_dec /     │  有序集(TS1/TS2/SKP/EIOS)、扰码/解扰、
 │           ts_gen / ts_chk                     │  链路训练状态机、速率切换
 ├───────────────────────────────────────────────┤
 │ 2. PIPE  x_pipe_wrapper                       │  PIPE 2.0 接口、时钟/复位/切速 FSM、
 │           (clock/reset/rate/sync/user/drp)    │  TX 相位对齐、RX 有效过滤
 ├───────────────────────────────────────────────┤
 │ 1. GTP   GTPE2_CHANNEL (硬核)                 │  8b/10b、并串转换、CDR、comma 对齐、
 │                                               │  弹性缓冲、CPLL
 └───────────────────────────────────────────────┘
      │ 差分对 TXP/TXN、RXP/RXN
      ▼
   金手指 ←→ 主机根端口(Root Port)
```

**关键认知**：
- 第 1 层是**硬核**，我们只配置它，不写逻辑；
- 第 2 层是 Xilinx 原厂 PIPE 栈（本工程移植并小改），负责“把硬核变成一个标准 PIPE 接口”；
- 第 3~5 层是**纯 RTL 软核**，是本工程的主体；
- **建链（Link Training）发生在第 3 层（LTSSM）**，第 4/5 层只有在 L0 之后才开始工作。

### 0.2 模块与文件对照

| 层 | 模块 | 文件 | 一句话职责 |
|---|---|---|---|
| 1 | `GTPE2_CHANNEL` | 硬核 | 串并转换、8b/10b、CDR、弹性缓冲 |
| 1 | `GTPE2_COMMON` | 硬核 | CPLL（本工程用 CPLL，非 QPLL） |
| 2 | `x_gt_common` / `x_gt_wrapper` | `phy/xpipe/x_gt_common.v`, `x_gt_wrapper.v` | 硬核实例化 + PIPE 端口映射 |
| 2 | `x_pipe_clock` | `phy/xpipe/x_pipe_clock.v` | MMCM + PCLK/USRCLK 双档 BUFGCTRL |
| 2 | `x_pipe_reset` | `phy/xpipe/x_pipe_reset.v` | 总复位序列（PCLK 域） |
| 2 | `x_gtp_pipe_reset` | `phy/xpipe/x_gtp_pipe_reset.v` | GT 专用复位序列（CPLL 复位/DRP/GTRESET） |
| 2 | `x_gtp_pipe_rate` | `phy/xpipe/x_gtp_pipe_rate.v` | 速率切换序列（PCLK 切换/DRP/RATE/重同步） |
| 2 | `x_pipe_user` | `phy/xpipe/x_pipe_user.v` | TX 相位对齐、RXVALID/RXSTATUS 过滤、RATE_DONE 展宽 |
| 2 | `gt_glue` | `phy/gt_glue.v` | 板级集成：IBUFDS_GTE2 + 上述栈 + MAC 侧接口 |
| 3 | `ltssm` | `mac/ltssm.v` | **链路训练状态机**（Detect→Polling→Config→L0 + Recovery） |
| 3 | `frame_enc` | `mac/frame_enc.v` | 把“要发什么”变成 4 符号/拍的线上数据 + 扰码 |
| 3 | `frame_dec` | `mac/frame_dec.v` | 从 4 符号/拍里认出有序集/空闲 + 解扰 |
| 3 | `ts_gen` | `mac/ts_gen.v` | TS1/TS2 的 16 个符号逐个生成 |
| 3 | `ts_chk` | `mac/ts_chk.v` | 统计连续 TS，产出给 LTSSM 的事件脉冲 |
| 3 | `pcie_ep_mac` | `mac/pcie_ep_mac.v` | 上述模块的顶层 + `tick125` 计时 + 调试探针 |
| 4 | `dl_top` | `dl/dl_top.v` | FC / ACK-NAK / TLP 三路发送仲裁 |
| 4 | `dl_rx` | `dl/dl_rx.v` | 收帧、LCRC 校验、序号判定、ACK/NAK 调度、DLLP 解析 |
| 4 | `dl_tx` | `dl/dl_tx.v` | TLP 组帧、重放缓冲、CRC 生成 |
| 4 | `dl_fc` | `dl/dl_fc.v` | 流控信用：InitFC1/InitFC2/UpdateFC |
| 5 | `tl_cfg` | `tl/tl_cfg.v` | 配置空间、CfgRd/CfgWr 处理、MSI、UR 判定 |
| 5 | `tl_bar0` | `tl/tl_bar0.v` | BAR0 背后的 4KB 存储/寄存器 |
| — | `pcie_ep_top` | `top/pcie_ep_top.v` | 顶层：PHY + MAC + TL + LED + ILA |

### 0.3 时钟域一览

| 时钟 | 频率（Gen1 / Gen2） | 谁在用 |
|---|---|---|
| `pcie_refclk` | 100 MHz | GTP 参考时钟（IBUFDS_GTE2） |
| `gt_txoutclk` | 100 MHz | TXOUTCLK（参考直出），喂给 MMCM |
| `clk_125mhz` | 125 MHz | MMCM 输出（PCLK Gen1 档） |
| `clk_250mhz` | 250 MHz | MMCM 输出（PCLK Gen2 档） |
| `userclk1` | 62.5 MHz | MMCM 输出（USRCLK Gen1 档） |
| `clk_pclk`（PCLK） | 125 / 250 MHz | PIPE 控制、复位/切速 FSM、DRP |
| `clk_usr`（USRCLK） | 62.5 / 125 MHz | **MAC/DLL/TL 全部逻辑** |
| `gt_rxoutclk` | 125 / 250 MHz | GT 恢复时钟（CDR），只驱动 GT 内部与复位同步 |

**核心关系**：`USRCLK = PCLK / 2`，每拍固定 4 个符号（32 bit 数据 + 4 bit charisk）。
Gen1 档 USRCLK=62.5MHz（16ns/拍），Gen2 档 125MHz（8ns/拍）—— **Gen2 的时序预算 8ns**。

### 0.4 一次配置读的完整路径

```
主机 CPU: mov eax, [f7d00000 + 0x00]
   │  (根端口生成 CfgRd TLP)
   ▼ 串行差分
[GTP RX] → 8b/10b 解码 → 4 符号/拍 @USRCLK
   → frame_dec 解扰、剥掉有序集 → dec_sym_a..d
   → dl_rx 检查 seq/LCRC → rx_tlp_vld + 96bit 头
   → tl_cfg 解析 Fmt/Type/offset → 读配置空间
   → tl_cfg 生成 CplD 头+数据 → dl_tx 组帧(加 seq/LCRC) → dl_top → frame_enc 加扰
   → [GTP TX] 8b/10b 编码 → 串行 → 根端口 → CPU
```

---

## 1. 物理层：GTP 收发器内部发生了什么

### 1.1 GTPE2_CHANNEL 的结构

一个 GTPE2_CHANNEL 分两半：

```
                     ┌───────────── PMA ─────────────┐┌──── PCS ────┐
  TXP/TXN  ◄─ 串行器 ◄─ 并串转换 ◄─────────────── 8b/10b 编码 ◄── TXDATA[39:0]
                                                  (加 K 码)
  RXP/RXN  ─► 均衡器 ─► CDR 恢复时钟 ─► 串并转换 ─► comma 对齐 ─► 8b/10b 解码 ─► RXDATA[39:0]
                              │                        │
                              └── RXOUTCLK             └── RXCHARISK[3:0]
```

- **PMA**：模拟部分——串行化/解串、CDR（时钟数据恢复）、均衡、驱动。
- **PCS**：数字部分——8b/10b 编解码、comma（K28.5）对齐、弹性缓冲、通道绑定。

**为什么要 comma 对齐**：接收端不知道比特边界从哪开始。8b/10b 保证 `K28.5`（COM，10 bit 码 `0011111010`）在比特流里唯一可辨，接收端扫描到它就对齐到符号边界。

### 1.2 参考时钟与 CPLL

- 板卡从金手指取 **100 MHz 差分参考时钟**（`F6/E6`，bank 216 MGTREFCLK0），经 `IBUFDS_GTE2` 进 GTP。
- GTP 内部 **CPLL** 把 100 MHz 倍频到线速率所需频率：
  - Gen1 2.5 GT/s → 2.5 GHz
  - Gen2 5.0 GT/s → 5.0 GHz
- 器件是 `xc7a35tfgg484-2`，DS181 规定 **-2 的 CPLL 范围 3.2–6.6 Gb/s**，5 GT/s 在范围内；
  **-1 的 GTP 上限只有 3.75 Gb/s，不能用**。

### 1.3 发送方向

```
TXDATA[39:0] + TXCHARISK[3:0]   ← 每拍 4 个字节 + 4 个 K 标志（本工程 32bit + 4bit）
      │
      ├─ 8b/10b 编码：每个字节 → 10 bit（D 码或 K 码）
      ├─ 并串转换：40 bit → 4×10 bit 串行流
      └─ 差分驱动 → TXP/TXN
```

`TX_DATA_WIDTH=40` 是“8b/10b 使能时的 40 bit 接口”，对应 **FPGA 侧 32 bit 数据 + 4 bit charisk**
（UG482 Table 3-1）。时钟关系 `TXUSRCLK2 = TXUSRCLK / 2`（UG482 Table 3-3）：
- Gen1：TXUSRCLK=125 MHz → TXUSRCLK2=62.5 MHz（本工程 MAC 就跑在这个时钟）
- Gen2：TXUSRCLK=250 MHz → TXUSRCLK2=125 MHz

### 1.4 接收方向

```
RXP/RXN → 均衡 → CDR(恢复出 250/125MHz 位时钟) → 串并 → comma 对齐 → 8b/10b 解码
        → RXDATA[39:0]/RXCHARISK[3:0] → 弹性缓冲 → RXUSRCLK2 域
```

- **RXOUTCLK**：CDR 恢复出来的时钟，Gen1 125 MHz / Gen2 250 MHz。
- **comma 对齐**：硬核自动找 K28.5 并对齐符号边界（本工程 `ALIGN_COMMA_WORD=1`）。
- **弹性缓冲**：见 1.5。

### 1.5 弹性缓冲与 SKP 有序集

收发两端的时钟来自不同晶振（±300 ppm），长时间跑一定会漂移。PCIe 用 **SKP 有序集**
（`COM SKP SKP SKP`）做时钟补偿：
- 发送端**周期性插入** SKP（本工程 `frame_enc` 每约 1350 个符号插一次）；
- 接收端的弹性缓冲在溢出/将空时**删除或插入** SKP；
- 所以**接收流里的 SKP 数量和对端发出的不一样** → 上层必须把 SKP 当“透明字符”处理。

> 本工程的做法（勘误 E44）：`frame_dec`/`dl_rx` 收到 `K28.0(SKP)` 一律忽略，不参与帧状态。
> 这一点很关键——否则弹性缓冲删掉一个 SKP 就会导致整帧错位。

### 1.6 两个速率档的差异

| | Gen1 | Gen2 |
|---|---|---|
| 线速率 | 2.5 GT/s | 5.0 GT/s |
| 位时钟 | 1.25 GHz | 2.5 GHz |
| CPLL | 2.5 GHz | 5.0 GHz |
| RXOUTCLK | 125 MHz | 250 MHz |
| PCLK | 125 MHz | 250 MHz |
| USRCLK（MAC） | 62.5 MHz | 125 MHz |
| 每拍符号数 | 4 | 4 |
| 8b/10b 编码 | 开 | 开（Gen3 才换 128b/130b） |

---

## 2. 时钟与复位：一切的前提

### 2.1 时钟树

```
100MHz 差分 (F6/E6)
   │ IBUFDS_GTE2
   ▼
GTPE2 refclk ──► CPLL ──► (2.5G/5G 位时钟)
   │
   └─► TXOUTCLK (TXOUTCLKSEL=3: 参考时钟直出, 100MHz)
            │
            ├──► MMCM (x_pipe_clock)
            │       ├─ clk_125mhz  (125 MHz)
            │       ├─ clk_250mhz  (250 MHz)
            │       └─ userclk1    (62.5 MHz)
            │
            ├──► BUFGCTRL pclk_i1   : I0=clk_125mhz, I1=clk_250mhz, S=pclk_sel  → PCLK
            └──► BUFGCTRL usrclk_i  : I0=userclk1,  I1=clk_125mhz, S=pclk_sel  → USRCLK
```

- `pclk_sel=0` → Gen1 档：PCLK 125 MHz，USRCLK 62.5 MHz
- `pclk_sel=1` → Gen2 档：PCLK 250 MHz，USRCLK 125 MHz
- 两个 BUFGCTRL **由同一个 `pclk_sel` 驱动**，保证切换瞬间 PCLK 与 USRCLK 相位关系不丢
  （UG482 要求 TXUSRCLK2 与 TXUSRCLK 正沿对齐）。

> **STA 关键点**（勘误 E59）：这两个 mux 的输出各定义了两个 `generated_clock`
> （Gen1 档/Gen2 档）+ `physically_exclusive`，让工具**两种速率都检查**；
> 交叉组合（PCLK Gen1 × USRCLK Gen2）用 `logically_exclusive` 排除。
> 绝不能对 `pclk_sel` 做 case analysis 固定单档 —— 那会让 125 MHz 的真实要求完全不被检查。

### 2.2 复位序列

复位不是“一根线拉一下”，而是一串有严格先后顺序的步骤（`x_gtp_pipe_reset.v`）：

| 步 | GT reset FSM 状态 | 动作 | 为什么必须在这一步 |
|---|---|---|---|
| 1 | `FSM_CFG_WAIT` | 等配置完成/时钟稳定 | 配置未完成时 DRP 无意义 |
| 2 | `FSM_PLLRESET` | 拉 `CPLLRESET` 一段时间后释放 | CPLL 需要上电复位 |
| 3 | `FSM_DRP_X16_START/DONE` | 通过 DRP 写 GT 参数（16 位地址） | 设置 OUT_DIV 等 |
| 4 | `FSM_PLLLOCK` | 等 `PLL0LOCK` | **PLL 不锁定，后面一切都是空的** |
| 5 | `FSM_GTRESET` | 拉 `GTRESET` | 复位 PCS/PMA 状态机 |
| 6 | `FSM_RXPMARESETDONE_1/2` | 等 RX PMA 复位完成 | RX 通道必须先就绪 |
| 7 | `FSM_DRP_X20_START/DONE` | 20 位地址的 DRP 写 | 第二组参数 |
| 8 | `FSM_MMCM_LOCK` | 等 MMCM 锁定 | PCLK/USRCLK 必须稳定 |
| 9 | `FSM_RESETDONE` | 等 `RESETDONE` | GT 内部复位完成 |
| 10 | `FSM_TXSYNC_START/DONE` | 拉 `TXSYNCTRIG`，等 `TXSYNCDONE` | **TX 相位对齐**：让 PCS 的发送相位与 PMA 对齐 |
| 11 | 完成 | 释放 `pipe_rst_n`、`userrdy` | MAC 开始跑 |

**为什么需要 TX 相位对齐**：PCS 和 PMA 之间是并行总线，复位后相位关系不确定；`TXSYNC`
把 PCS 的弹性缓冲相位对齐到 PMA 的时钟域，否则发出去的符号会错位。

**用户复位**：`pipe_rst_n` 由复位 FSM 的完成信号 + `sys_rst_n` 同步后产生，
是整个 MAC/DLL/TL 的复位。它在 `pcie_ep_top` 里分发给 `u_mac` 和 ILA。

### 2.3 常见坑

| 现象 | 原因 | 排查 |
|---|---|---|
| 卡在 Detect.Active / 收不到 good TS | CPLL 未锁 / 参考时钟没进来 | ILA 看 `gt_reset_fsm`、`mmcm_lock`、`pclk_sel` |
| 起来后立刻掉 | 复位释放太早（MMCM 未锁） | 检查 `FSM_MMCM_LOCK` 是否被跳过 |
| 只有 Gen1 能起，Gen2 起不来 | 参考时钟/器件速度等级/CPLL 范围 | 查 DS181 + `-2` 丝印 |

---

## 3. PIPE 接口：GT 与 MAC 的约定

### 3.1 主要信号

| 信号 | 方向 | 含义 |
|---|---|---|
| `PCLK` | GT→ | PIPE 时钟（125/250 MHz） |
| `TXDATA[31:0]` / `TXCHARISK[3:0]` | MAC→GT | 4 个符号 + K 标志 |
| `TXELECIDLE` | MAC→GT | 1=发送电气空闲（不发任何符号） |
| `TXPOWERDOWN[1:0]` | MAC→GT | P0=正常，P1=接收检测，P2=关闭 |
| `RATE[1:0]` | MAC→GT | 00=2.5G，01=5G |
| `POWERDOWN` / `RATE` 变化由 `x_gtp_pipe_rate` 接管 | | |
| `PHYSTATUS` | GT→MAC | 状态机事件脉冲（复位完成/速率切换完成/接收检测结果） |
| `RXVALID` | GT→MAC | 收到的符号有效 |
| `RXDATA[31:0]` / `RXCHARISK[3:0]` | GT→MAC | 4 个符号 + K 标志 |
| `RXELECIDLE` | GT→MAC | 1=对端在电气空闲 |
| `RXSTATUS[2:0]` | GT→MAC | 编码状态（`011`=收到对端，`000`=无对端，`111`=收到 SKP） |
| `TXDLYALIGN`/`TXSYNCTRIG`/`TXSYNCDONE` | | TX 相位对齐握手 |

### 3.2 为什么 MAC 只能看到 32 bit

本工程把 `TX_DATA_WIDTH`/`RX_DATA_WIDTH` 从原厂的 20 改成 **40**，于是：
- 硬核侧每次传 4 个符号（32 bit 有效数据 + 4 bit charisk）
- `TXUSRCLK2 = TXUSRCLK / 2` → MAC 跑在半速时钟上，但仍每拍 4 符号
- 好处：MAC 内部**始终 4 符号/拍**，Gen1（62.5 MHz）和 Gen2（125 MHz）逻辑完全一样，
  只是时钟变快，时序预算从 16ns 缩到 8ns

### 3.3 x_pipe_user 做的三件事

1. **TX 相位对齐（resetovrd）**：复位后按 PIPE 协议驱动 `powerdown` 序列，等 `TXSYNCDONE`。
2. **RXVALID 过滤**：原厂要求“连续 16 拍有效才放行”。本工程增加**短间隙容限**
   （勘误 E45，真机验证）：已建立后 ≤3 拍的 RXVALID 抖动不重新锁 16 拍 —— 因为弹性缓冲
   删/插 SKP 时 RXVALID 会短暂抖动，否则会误判链路中断。
3. **RATE_DONE 展宽**（勘误 E57）：`x_gtp_pipe_rate` 的 `RATE_DONE` 只有 **1 个 PCLK 周期**
   （250 MHz 下 4ns），而 LTSSM 在 USRCLK（125 MHz，8ns）采样 —— 有 50% 概率漏掉。
   本工程在 PCLK 域把它展宽 31 拍（≈124ns）再进 RX 域。

---

## 4. 符号与有序集：PCIe 的“语言”

### 4.1 8b/10b 与 K 码

- 每个字节编码成 10 bit，保证 **直流平衡**（0/1 个数差不超 1）和**足够跳变**（利于 CDR）。
- 分 **D 码**（数据，`Dxx.y`）和 **K 码**（控制，`Kxx.y`）。
- PCIe 用到的 K 码：

| 符号 | 编码 | 名称 | 用在哪 |
|---|---|---|---|
| `0xBC` | K28.5 | COM | 所有有序集的第 0 个符号；**复位扰码 LFSR** |
| `0x1C` | K28.0 | SKP | 时钟补偿 |
| `0xFB` | K27.7 | STP | TLP 起始 |
| `0x5C` | K28.2 | SDP | DLLP 起始 |
| `0xFD` | K29.7 | END | TLP/DLLP 结束 |
| `0xFE` | K30.7 | EDB | 废弃 TLP |
| `0xF7` | K23.7 | PAD | TS 里表示“未定”的 Link/Lane 号 |
| `0x9C` | K28.3 | IDL | 电气空闲有序集（EIOS）里的空闲符号 |
| `0x3C` | K28.1 | FTS | 快速训练序列 |

### 4.2 TS1/TS2 有序集布局（16 个符号）

`ts_gen.v` 逐符号生成，Spec 2.0 Table 4-2/4-3：

| 序号 | 内容 | K? | 说明 |
|---|---|---|---|
| 0 | `COM` (0xBC) | K | 有序集起始，**解扰 LFSR 复位为 FFFF** |
| 1 | Link Number | D（PAD 时是 K） | 链路号；未定用 `PAD(0xF7)` |
| 2 | Lane Number | D（PAD 时是 K） | 通道号；未定用 `PAD` |
| 3 | N_FTS | D | 需要多少 FTS 才认为链路可用 |
| 4 | **Rate Identifier** | D | 见 4.3 |
| 5 | Training Control | D | 本工程恒 0（不做热复位/禁用/环回协商） |
| 6–15 | TS1 ID = `0x4A` / TS2 ID = `0x45` | D | 类型识别 |

一个 TS 有序集 = 16 个符号 = **4 拍**（每拍 4 符号）。
`frame_enc` 在发完第 16 个符号的拍给出 `ts_sent` 脉冲，`ts_chk` 在收完一个完整 TS 后给出 `ts_done`。

### 4.3 Rate Identifier 逐位

```
bit7  speed_change       1 = 请求/确认切速（Gen2 关键位）
bit6  TS1: Selectable De-emphasis  1 = 支持可选去加重
      TS2: 上游在 TS2 里回显“用哪个去加重”
bit5:3 保留 = 000
bit2  1 = 支持 5.0 GT/s
bit1  1 = 支持 2.5 GT/s
bit0  保留 = 0
```

本工程：
- 常态 `0x06`（支持 2.5G + 5G），与 Xilinx RP 一致；
- 收到对端 `sc=1` 后变 `0x86`（bit7 置位）；
- 真主机常见 `0x0E`（多一个 Gen3 位），我们只关心 bit1/bit2。

### 4.4 其它有序集

| 有序集 | 内容 | 何时发 |
|---|---|---|
| SKP OS | `COM SKP SKP SKP` | 每约 1350 符号（`frame_enc` 的 `skp_cnt`） |
| EIOS | `COM IDL IDL IDL` | 进电气空闲前（Recovery.Speed 第一步） |
| FTS | `COM FTS FTS FTS` | L0 之后、正式数据前（本工程由对端发，我们只放行） |

### 4.5 扰码规则（Spec 4.2.3）

- **LFSR 多项式** `G(X)=X^16+X^5+X^4+X^3+1`，初值 `FFFF`。
- **数据符号**：发送时异或扰码、接收时异或解扰。
- **K 码（含 COM）**：**不异或**，但 **LFSR 照常推进**（这是最容易写错的地方）。
- **COM 符号**：把 LFSR **复位到 FFFF**（且不推进）。
- **SKP 符号**：不异或、**不推进**（因为可能被弹性缓冲删除，必须不影响后续解扰）。

本工程实现（`frame_dec.v` 注释）：解扰是线性运算，所以“推进 8a 步”可以预先算成常量矩阵
（`src/common/mac_lfsr_par.vh`，由 `tools/gen_lfsr_par.py` 生成），一拍内把 4 个符号的
LFSR 值并行算出来，避免 4 级串行推进。

---

## 5. MAC 发送通路：frame_enc

### 5.1 它要处理哪些“模式”

`ltssm` 通过 `enc_mode` 告诉它当前该发什么：

| enc_mode | 含义 | 触发状态 |
|---|---|---|
| `M_EI` | 电气空闲（`TXELECIDLE=1`，不发符号） | Detect.Quiet/Active、Recovery.Speed 的 EI 阶段 |
| `M_TS1_PAD` | TS1(Link=PAD, Lane=PAD) | Polling.Active、Cfg.Linkwidth.Start |
| `M_TS2_PAD` | TS2(PAD, PAD) | Polling.Configuration |
| `M_TS1_LP` | TS1(Link, Lane=PAD) | Cfg.Linkwidth.Accept |
| `M_TS1_L0` | TS1(Link, Lane=0) | Cfg.Lanenum.*、**Recovery.RcvrLock** |
| `M_TS2_L0` | TS2(Link, Lane=0) | Cfg.Complete、Recovery.RcvrCfg |
| `M_IDLE_TRN` | 训练期逻辑空闲（扰码后的 0x00） | Cfg.Idle、Recovery.Idle |
| `M_IDLE` | 正常空闲（0x00），DLL 帧可以插进来 | L0 |
| `M_EIOS` | `COM IDL IDL IDL` | Recovery.Speed 第一步 |

### 5.2 一拍 4 符号的生成流程

```
              ┌─ 选源 ─┐   ┌─ 扰码 ─┐   ┌─ 输出 ─┐
enc_mode/ts ─►│ v0..v3 │──►│ o0..o3 │──►│ tx_data│
dl_data     ─►│ k0..k3 │   │ lfsr   │   │tx_charisk│
              └────────┘   └────────┘   └────────┘
```

关键细节（`frame_enc.v:207-223`）：**顺序扰码**——第 1 个符号用的 LFSR 是第 0 个符号
推进后的值，第 2 个用第 1 个推进后的……所以一拍内是 4 级串行的
`lfsr_adv8(lfsr)` 链（`adv8` 是因为 8b/10b 的一个符号对应 8 个数据位）。

TS 发送时 `ts_idx` 每拍 +4，到 12 时发最后 4 个符号并给出 `ts_sent`。

### 5.3 SKP 插入

```
skp_cnt 每拍 +4（累计已发符号数）
skp_cnt >= 1350 且当前不在 TS 中间、且（M_IDLE 且没有 DLL 帧在发）
  → 插入一拍 SKP OS（COM SKP SKP SKP）
```

SKP 只插在“安全点”（TS 边界或空闲），否则会把有序集/帧切断。

### 5.4 DLL 帧的插入

L0 状态下，`dl_top` 说“有帧要发”（`dl_vld=1`）时，`frame_enc` 每拍把 4 个帧字节
替代空闲符号发出，并在**下一拍**给出 `dl_adv` 脉冲告诉 DLL “这拍已消费”。
`dl_top` 在帧的最后一拍撤销 `dl_vld`，防止多发。

---

## 6. MAC 接收通路：frame_dec + ts_chk

### 6.1 frame_dec 的三拍流水（勘误 E58 重构）

```
拍 k   输入 rx_data/rx_charisk（4 符号）
  │
  ├─ 第 1 拍：分类（每个符号是 COM / SKP / STP / SDP / END / K 其它 / 数据）
  │            → 打一拍寄存器
  ├─ 第 2 拍：有序集状态机（one-hot：NONE/PEND/SKP/EIO/FTS/TS）
  │            单符号转移只有 1 级 LUT，4 符号扫描链 4 级
  │            → 产出 ts_done / skp_os / eios_os / idle_syms / sym_idle / sym_err
  └─ 第 3 拍：解扰（用 LFSR 常量矩阵并行算 4 个符号）
               → dec_sym_a..d / dec_k_a..d（给 DLL）
```

**为什么必须流水**：旧版在一拍内顺序调用 4 次 `do_sym()`（blocking 级联），
125 MHz（8ns）下 12~19 级 LUT 完全不收敛（WNS -4.89ns）。

### 6.2 有序集识别

- 收到 `COM` → 状态机进入 TS 检测，`os_idx` 从 0 开始数符号；
- `os_idx == 4` 时看该符号是 `TS1_ID(0x4A)` 还是 `TS2_ID(0x45)`，决定是 TS1 还是 TS2；
- 一帧 16 个符号收完 → 打一拍 `ts_done` 脉冲，同时把 Link/Lane/N_FTS/RateId 输出给 `ts_chk`。

SKP/EIOS 各自独立识别（`COM` 后跟 `SKP` / `IDL`），给 LTSSM 的 `skp_os`/`eios_os` 用。

### 6.3 ts_chk：把“符号流”变成“事件”

LTSSM 不关心单个符号，只关心“连续收到了几个什么样的 TS”。`ts_chk` 维护一个连续计数器 `c`：

| 事件 | 条件（`ts_chk.v:115-145`） | 给谁用 |
|---|---|---|
| `ev_poll` | `c>=8` 且 TS 的 Link/Lane 都是 PAD 且 ComplianceRx=0 | Polling.Active 出口 |
| `ev_pcfg` | `c>=8` 且是 TS2 且 (PAD,PAD) | Polling.Configuration 出口 |
| `ev_lw1` | `c>=2` 且 TS1 且 Link 非 PAD、Lane=PAD | Cfg.Linkwidth.Start |
| `ev_lw2` | `c>=2` 且 TS1 且 Link 与首轮一致、Lane 非 PAD | Cfg.Linkwidth.Accept |
| `ev_ln` | `c>=2` 且 TS2 且 Link/Lane 都匹配 | Cfg.Lanenum.Wait |
| `ev_cpl8` | `c>=8` 且 TS2 匹配 Link/Lane | Cfg.Complete / RcvrCfg |
| `ev_rec_ts1` | `c>=2` 且 TS1 匹配 Link/Lane | Recovery.Idle 退回 RcvrLock |
| `ev_rec2` | `c>=2` 且 TS1/TS2 匹配 | **L0 收到 TS → 进 Recovery** |
| `ev_rec8` | `c>=8` 且匹配 | Recovery.RcvrLock 出口 |
| `ev_sc8` | `c>=8` 且 RateId bit7=1（任意 Link/Lane） | **Gen2：置 directed_speed_change** |

同时把“当前连续段最后一次 TS 的属性”（`run_sc`/`run_deemph`/`run_ts1`/`peer_rate2`/`peer_nfts`）
寄存一拍，供 LTSSM 在同拍读取。

`chk_clr` 由 LTSSM 在每个状态转移时打一拍，强制把 `c` 清零 —— 保证每个状态的计数独立。

### 6.4 逻辑空闲判定（Cfg.Idle / Recovery.Idle 用）

LTSSM 在 `Cfg.Idle`/`Recovery.Idle` 需要确认“对端已经在发逻辑空闲”，
靠的是 `frame_dec` 输出的：
- `idle_syms[2:0]`：本拍 4 个符号里有几个是空闲符号（0..4）
- `non_idle_sym`：本拍有没有非空闲符号

LTSSM 累计“连续收到 ≥8 个空闲符号”（`rx_idle_ok`），并确认自己已经**发出 ≥16 个空闲符号**
（`tx_idle_cnt`），才进 L0。这就是 Spec 4.2.6.3.6 的 Idle 条件。

---

## 7. LTSSM：建链的主角

### 7.1 状态图

```
                    ┌──────────────┐
       复位 ───────►│ Detect.Quiet │◄──────────── 各种超时/失败
                    └──────┬───────┘
                           │ 对端电气空闲被打破 / 12ms 超时
                           ▼
                    ┌──────────────┐
                    │ Detect.Active│  发 TxDetectRx, 等 PHYSTATUS
                    └──────┬───────┘
              rx_status=011│(检测到对端)     rx_status=000 → 回 Quiet
                           ▼
                    ┌──────────────┐
                    │ Polling.Active│  发 TS1(PAD,PAD)
                    └──────┬───────┘
              收 8 连续 PAD TS│ 且已发 ≥1024 个    24ms 超时 → Detect.Quiet
                           ▼
                    ┌──────────────────┐
                    │Polling.Configuration│ 发 TS2(PAD,PAD)
                    └──────┬───────────┘
              收 8 连续 TS2 │ 且已发 16 个        48ms 超时 → Quiet
                           ▼
                    ┌──────────────────┐
                    │Cfg.Linkwidth.Start│ 发 TS1(Link, PAD)
                    └──────┬───────────┘
                   收 2 TS1(Link,PAD)│
                           ▼
                    ┌──────────────────┐
                    │Cfg.Linkwidth.Accept│ 发 TS1(Link, PAD)
                    └──────┬───────────┘
                   收 2 TS1(Link,Lane)│
                           ▼
                    ┌──────────────────┐
                    │ Cfg.Lanenum.Wait  │ 发 TS1(Link, 0)
                    └──────┬───────────┘
                     收 2 TS2(Link,Lane)
                           ▼
                    ┌──────────────────┐
                    │ Cfg.Complete      │ 发 TS2(Link, 0)
                    └──────┬───────────┘
              收 8 TS2 + 发 16 TS2
                           ▼
                    ┌──────────────────┐
                    │  Cfg.Idle         │ 发 Idle，收 ≥8 idle、发 ≥16 idle
                    └──────┬───────────┘
                           ▼
                    ┌──────────────────┐
                    │       L0          │◄─── Recovery 回来
                    └──────────────────┘
                           │ 收到 2 连续 TS1/TS2 或 PAD TS
                           ▼
                    ┌────────────────────────────────────┐
                    │ Recovery.RcvrLock → RcvrCfg →      │
                    │   ├─ Idle  → L0                    │
                    │   └─ Speed → (变频) → RcvrLock → L0│
                    └────────────────────────────────────┘
```

### 7.2 逐状态说明

#### Detect.Quiet（`ltssm.v:202-211`）

- **做什么**：什么都不发（`powerdown=P0`、`tx_detect_rx=0`），等对端“醒过来”。
- **出口**：`rx_elec_idle` 从 1 变 0（对端开始发符号）**或** 12ms 超时。
- **为什么**：上电后双方都在电气空闲。任何一方开始训练，另一方必须能察觉。

#### Detect.Active（`ltssm.v:215-250`）

- **做什么**：`powerdown=P1` + `tx_detect_rx=1`，请 PHY 做“接收端在位检测”
  （PHY 在 TX 上发一个脉冲，看 RX 是否有能量返回 —— 判断对端是否存在）。
- **关键**：这是 **PIPE 的单脉冲协议** —— `PHYSTATUS` 只给 1 拍，且这一拍 `RXSTATUS` 有效。
  - `RXSTATUS=011` → 检测到对端 → 去 Polling.Active
  - `RXSTATUS=000` → 没检测到 → 回 Quiet 等
- **坑（勘误 E56）**：行为 PHY 模型最初把脉冲做成 1 个 PCLK（250MHz 下 4ns），
  而 MAC 在 USRCLK（125MHz）采样，可能整体漏掉 → Detect 死循环。
  解决办法：模型里把 PHYSTATUS 展宽到 1 个 USRCLK 周期，且 RXSTATUS 同步展宽。

#### Polling.Active（`ltssm.v:253-269`）

- **做什么**：发 **TS1(Link=PAD, Lane=PAD)**，同时统计收到的 PAD TS。
- **出口**：已发 ≥1024 个 TS1（仿真加速时 16）**且** 收到 8 连续 PAD TS（`ev_poll`）。
- **意义**：双方用 PAD/PAD 的 TS1 “打招呼”，确认对方也在训练、且速率一致（都是 2.5G）。

#### Polling.Configuration（`ltssm.v:272-286`）

- **做什么**：发 **TS2(PAD,PAD)**。
- **出口**：收 8 连续 TS2(PAD,PAD)（`ev_pcfg`）且已发 ≥16 个 TS2。
- **意义**：TS1→TS2 的切换是 Spec 规定的“双方都准备好了”的确认。

#### Cfg.Linkwidth.Start（`ltssm.v:289-298`）

- **做什么**：发 **TS1(Link=对端给的链路号, Lane=PAD)**。
- **出口**：收 2 个 TS1 且其 Link 号非 PAD（`ev_lw1`）。
- **意义**：**链路号协商**。上游（根端口）决定 Link Number，下游（我们）记下来。

#### Cfg.Linkwidth.Accept（`ltssm.v:301-310`）

- **做什么**：发 **TS1(Link, Lane=PAD)**。
- **出口**：收 2 个 TS1 且 Link 与刚才一致、Lane 非 PAD（`ev_lw2`）。
- **意义**：确认链路号，下一步开始协商 Lane 号。

#### Cfg.Lanenum.Wait（`ltssm.v:313-322`）

- **做什么**：发 **TS1(Link, Lane=0)**（本工程 x1，固定 lane 0）。
- **出口**：收 2 个 TS2(Link, Lane) 匹配（`ev_ln`）。

#### Cfg.Complete（`ltssm.v:325-345`）

- **做什么**：发 **TS2(Link, Lane=0)**。
- **出口**：收 8 连续匹配 TS2（`ev_cpl8`）且已发 ≥16 个 TS2。
- **意义**：双方对 Link/Lane 号完全一致，训练完成。

#### Cfg.Idle（`ltssm.v:348-380`）

- **做什么**：发**逻辑空闲**（`M_IDLE_TRN`，扰码后的 0x00）。
- **出口**：连续收到 ≥8 个空闲符号 **且** 自己已发 ≥16 个空闲符号。
- **为什么需要这一步**：Spec 要求链路在 L0 前有一段“双方都在发 idle”的确认期，
  确保弹性缓冲稳定、没有残留的 TS。
- **注意**：这里统计的是“符号个数”不是“拍数”（`idle_syms` 可能是 0..4）。

#### L0（`ltssm.v:383-400`）

- **做什么**：`enc_mode=M_IDLE`，DLL 的帧可以插进来发了。
- **出口**：
  - 收到 2 连续匹配 TS1/TS2（`ev_rec2`）→ 进 Recovery（**正常重训/切速**）
  - 收到 PAD TS（`ev_poll`）→ 对端彻底掉回 Polling，我们也回 Polling.Active

### 7.3 超时一览

| 状态 | 超时计数 | Gen2 实际时间 | Gen1 实际时间 | 失败后 |
|---|---|---|---|---|
| Detect.Quiet | 1,500,000 | 12 ms | 48 ms | No |
| Detect.Active | 3,000,000 | 24 ms | 96 ms | 视为对端在位，进 Polling |
| Polling.Active | 3,000,000 | 24 ms | 96 ms | 回 Detect.Quiet |
| Polling.Configuration | 6,000,000 | 48 ms | 192 ms | 回 Detect.Quiet |
| Cfg.* / Idle | 250,000 | 2 ms | 8 ms | 回 Detect.Quiet |
| Recovery.RcvrLock | 250,000 | 2 ms | 8 ms | 5G→Recovery.Speed 降速；2.5G→Detect |

> 计时单位：`tick125`。Gen2 档每拍 1 个 tick（8ns）；Gen1 档每 2 拍 1 个 tick（32ns）。
> 所以同一计数值在 Gen1 档对应 4 倍墙钟时间（偏保守，只会更晚放弃，不影响功能）。

> **上板务必确认 `FAST_SIM=0`**：`ltssm` 的 `FAST_SIM=1` 会把所有超时除以 2000、
> TS 计数减到 16，只用于仿真。`pcie_ep_mac` 的默认值是 **0**（`pcie_ep_mac.v:21`），
> 并通过 `ltssm #(.FAST_SIM(FAST_SIM))` 透传（`pcie_ep_mac.v:99`）；
> 各仿真 TB 自己覆盖成 1。若误用 1 综合，上板会表现为“训练瞬间超时、反复回 Detect”。

### 7.4 ILA 状态编码（UG477）

| 编码 | 状态 | 编码 | 状态 |
|---|---|---|---|
| `0x00` | Detect.Quiet | `0x15` | Configuration.Idle |
| `0x02` | Detect.Active | `0x16` | **L0** |
| `0x04` | Polling.Active | `0x1C` | Recovery.RcvrLock |
| `0x05` | Polling.Configuration | `0x1D` | Recovery.RcvrCfg |
| `0x0B` | Cfg.Linkwidth.Start | `0x1E` | **Recovery.Speed** |
| `0x0D` | Cfg.Linkwidth.Accept | `0x1F` | Recovery.Speed_1（变频中） |
| `0x0F` | Cfg.Lanenum.Wait | `0x20` | Recovery.Idle |
| `0x10` | Cfg.Lanenum.Accept | `0x21` | Hot Reset |
| `0x11` | Cfg.Complete | `0x22` | Disabled |

---

## 8. Recovery 与 Gen2 切速

### 8.1 什么时候进 Recovery

1. **L0 中收到 2 连续匹配 TS1/TS2** → 对端要重训（最常见：切速、错误恢复）
2. **Cfg.Idle / Recovery.Idle 中收到 TS1** → 对端重新开始训练
3. **RcvrLock 超时**（5G 档）→ 自己发起降速
4. （本工程未实现）链路错误导致的自动恢复

### 8.2 Recovery.RcvrLock（`ltssm.v:403-437`）

- **发**：TS1(Link, Lane=0)
- **收**：TS1(Link, Lane=0)
- **Gen2 关键动作**：如果连续 8 个收到的 TS 的 **RateId bit7 = 1**（`ev_sc8`），
  就置 `directed_speed_change = 1`。之后我们发出的 TS1/TS2 的 **bit7 也置 1**，
  告诉对端“我也同意切速”。
- **出口**：收 8 连续匹配 TS 且 `run_sc == directed_sc`
  —— 意思是双方对“要不要切速”达成一致。

> 若对端只是普通重训（`sc=0`），`directed_sc` 保持 0，`run_sc==0` 也满足，照常进 RcvrCfg。

### 8.3 Recovery.RcvrCfg（`ltssm.v:440-500`）

- **发**：TS2(Link, Lane=0)，`RateId` 里 **bit2=1（支持5G）、bit6=去加重选择**
- **收**：TS2
- **两个出口**：
  1. **切速出口**：收 8 连续 **sc=1** 的 TS2 **且** 自己已发 ≥32 个 sc=1 的 TS2
     → 进 Recovery.Speed（`succ_sc=1`，新速率 = 对端 bit2 决定）
  2. **普通出口**：收 8 连续 **sc=0** 的 TS2 **且** 已发 ≥16 个
     → 进 Recovery.Idle（然后回 L0）
- **去加重协商**：在 RcvrLock 出口记录对端 TS1 的 bit6（`sel_deemph`），
  在 TS2 里回显，并驱动 GT 的 `TXDEEMPH`。

> Spec 依据：4.2.6.4.2。32 个 TS2 是“下游端口必须发够”的最小数，
> 保证对端有足够时间收到我们的切速确认。

### 8.4 Recovery.Speed（`ltssm.v:479-552`）

四个子阶段（`rs_phase`）：

| 子阶段 | 动作 | 出口条件 |
|---|---|---|
| `RS_EIOS` | 发 EIOS（`COM IDL IDL IDL`）：当前 **2.5G 发 1 个**，5G 发 2 个 | 计数到 0 |
| `RS_EI` | `enc_mode=M_EI`（TXELECIDLE=1），进电气空闲 | 对端 `rx_elec_idle=1` 或兜底超时 |
| `RS_HOLD` | 保持电气空闲：成功 ≥800ns（本工程 1.6µs@Gen2），失败 ≥6µs | 时间到 |
| `RS_RATE` | 置 `pipe_rate` 请求变频，等 `PHYSTATUS` | PHYSTATUS 脉冲 / 兜底超时 |

**为什么必须进电气空闲**：速率变了以后，原来的 8b/10b 位流对接收端完全无效。
双方必须先停发、把 CDR 释放，再在新速率下重新开始训练。

**为什么要有 800ns**：给对端的 CDR/PLL 时间切换并稳定。

### 8.5 PHY 内部的切速序列（x_gtp_pipe_rate）

MAC 只是把 `pipe_rate` 置成新值，实际动作全部由 `x_gtp_pipe_rate.v` 完成：

| 步 | 状态 | 动作 |
|---|---|---|
| 1 | `FSM_TXDATA_WAIT` | 等 TX 数据通路空闲（没有半截符号） |
| 2 | `FSM_PCLK_SEL` | **切换 `pclk_sel`**：PCLK 125↔250、USRCLK 62.5↔125 |
| 3 | `FSM_DRP_X16_START/DONE` | DRP 写 OUT_DIV 等（16 位地址） |
| 4 | `FSM_RATE_SEL` | 置 GTP 的 `TXRATE`/`RXRATE` 位（切 CPLL 分频） |
| 5 | `FSM_RXPMARESETDONE` | 等 RX PMA 复位完成 |
| 6 | `FSM_DRP_X20_START/DONE` | 第二组 DRP 参数 |
| 7 | `FSM_RATE_DONE` | 产生 **RATE_DONE**（本工程已展宽 31 拍） |
| 8 | `FSM_TXSYNC_START/DONE` | 重新做 TX 相位对齐 |
| 9 | `FSM_DONE` | 拉高 `PHYSTATUS`（经 `x_pipe_user` 的门控输出） |

> **关键**：`pclk_sel` 切换会让 PCLK/USRCLK 频率改变，所以这个 FSM 自己也在 PCLK 域，
> 但时钟变了以后 FSM 还要继续跑 —— 这正是用 BUFGCTRL 无缝切换的原因（切换瞬间不停振）。

### 8.6 失败与降速

- `RS_RATE` 等不到 `PHYSTATUS` → 兜底超时（3.2ms@Gen2）→ 认为失败，回 RcvrLock（`changed_spd=0`）。
- 5G 档在 `RcvrLock` 超时（2ms）→ 自己发起 `Recovery.Speed(succ=0)` 降回 2.5G。
- 2.5G 档在 `RcvrLock` 超时 → 回 Detect（从头训练）。

### 8.7 真机上最容易忽略的一点（勘误 E60）

主机会先读我们的 **Link Status / Link Capabilities** 再决定要不要切速。我们的
`LinkStatus.Slot_Clock_Configuration` 位原本恒 0，主机据此判定“非公共时钟”，
于是 `LnkCtl.CommClk=0` 且**不完成 Gen2 切速**，链路停在 2.5GT/s。
把该位置 1 后 `CommClk` 随之置位，切速一次成功。

---

## 9. 链路建立后：DLL 初始化

### 9.1 link_up 与 in_recovery

```verilog
assign in_recovery = (state==S_RL)||(state==S_RC)||(state==S_RI)||(state==S_RS);
assign link_up     = (state==S_L0) || in_recovery;
```

- `link_up` 在 **L0 和 Recovery 期间都为 1** —— 因为 Recovery 期间 DLL 不能断链
  （Spec 3.2.1），只是暂停发新帧。
- `in_recovery` 用来让 DLL “清在途帧、停发帧，但保留序号和信用”。

### 9.2 流控初始化（dl_fc）

L0 之后，DLL 的第一件事不是传数据，而是**交换信用**（Spec 3.3 两阶段）：

```
阶段 FI1: 轮播 InitFC1-P → InitFC1-NP → InitFC1-Cpl（循环发）
          条件: 收齐对端 P/NP/Cpl 三类 InitFC1 或 InitFC2，且自己三类都发过 → 进 FI2
阶段 FI2: 轮播 InitFC2-P → InitFC2-NP → InitFC2-Cpl
          条件: 收到对端 InitFC2/UpdateFC/TLP，且自己三类都发过 → dl_active=1
```

- `dl_active=1` 表示 **DLL 正式就绪**，此后才能收发 TLP。
- 本工程的 `dl_active` 同时接到 `LinkStatus.DL_Active` 位（勘误 E60）。
- InitFC 帧格式（`dl_fc.v` 注释）：
  ```
  b0 = Type（InitFC1: 40/50/60，InitFC2: C0/D0/E0，UpdateFC: 80/90/A0）
  b1 = {2'b00, HdrFC[7:2]}
  b2 = {HdrFC[1:0], 2'b00, DataFC[11:8]}
  b3 = DataFC[7:0]
  ```
- 之后每约 30µs 补发 UpdateFC 维持信用。

### 9.3 ACK/NAK 与重传

- 每个 TLP 有 12 bit 序号（`dl_tx` 递增，`dl_rx` 校验）。
- 收方校验 LCRC + 序号：
  - 正确且序号连续 → 递交上层 + 回 **ACK(seq)**（表示“到此为止都收到了”）
  - LCRC 错/序号超前 → 回 **NAK(上一个正确序号)**，发方重放
- 本工程的 ACK/NAK 是 8 字节 DLLP（`SDP + 6 字节 + END`），2 拍发完。

---

## 10. TL 层与枚举

### 10.1 配置空间结构

```
0x00  VID/DID = 10EE:8010
0x04  Command/Status
0x08  Class Code = 0x120000 (Processing Accelerator) / RevID
0x10  BAR0 = 4KB 32-bit Non-Prefetchable Memory
0x34  Capabilities Pointer = 0x40
0x40  PM Capability      (next=0x50)
0x50  MSI Capability     (64-bit, next=0x60)
0x60  PCIe Capability v2 (Endpoint)  ← 主机决定 Gen2 的依据都在这里
        0x64 DevCap / 0x68 DevCtl / 0x6A DevSta
        0x6C LinkCap  (MaxSpeed=5GT/s, MaxWidth=x1)
        0x70 LinkCtl  (主机写入 ASPM/CommonClock 等，必须能读回)
        0x72 LinkSta  (Speed / Width / SlotClk / DLActive —— 动态生成)
        0x8C LinkCap2 (Supported Link Speeds = 2.5+5GT/s)
        0x90 LinkCtl2 (Target Link Speed)
        0x92 LinkSta2
```

### 10.2 一次 CfgRd 的处理

```
CfgRd TLP（Fmt=000, Type=00100, 3DW 头 + 1DW 数据）
  → dl_rx：LCRC/序号校验，递交 rx_tlp_vld + 96bit 头
  → tl_cfg：解析 Fmt/Type/Tag/ByteEn/RegNum
  → 读对应配置寄存器（BAR0=0x10 特殊处理 sizing）
  → 生成 CplD（Completion with Data）
  → dl_tx：分配序号、加 LCRC、进重放缓冲 → 发送
```

**BAR sizing**：主机往 BAR 写全 1，我们回写 `wr_data & 0xFFFFF000` → 主机读回
`0xFFFFF000` → 判定大小 4KB。
**未实现 BAR**：BAR1~5 恒 0，主机读回 0 → 判定“未实现” → 不分配地址。

### 10.3 BIOS/内核枚举流程（主机侧视角）

```
1. 扫描总线，对每个可能的设备发 CfgRd(0x00)
2. 读 Capabilities 链表，识别 PCIe 能力
3. 读 LinkCap：看到 5GT/s
4. 若策略允许 → 设置 Target Link Speed=5GT/s → 触发 Recovery 切速
5. 枚举 BAR：写全1读回，分配地址空间
6. 写 Command.MemSpaceEn/BusMasterEn
7. 加载驱动（本演示核没有驱动 → 一直保持 disabled）
```

### 10.4 MSI

- 我们的 MSI 能力是 64-bit，`MSIEnable` 由驱动写。
- `tl_cfg` 收到需要中断的事件（如配置写完成）时，生成一个 **MemWr TLP** 写到
  MSI 地址（`0x54/0x58` 的 MsgAddr）+ 数据（`0x5C` MsgData）。

---

## 11. 冷启动完整时间线（真机实测）

```
t=0        上电 / PERST# 释放
t+~1ms     IBUFDS 稳定，CPLL 复位→锁定，DRP 配置
t+~2ms     GTRESET 完成，MMCM 锁定，TXSYNC 完成
t+~2ms     pipe_rst_n 释放，MAC 开始跑；LTSSM 进 Detect.Quiet
t+~3ms     LTSSM 进 Detect.Active，TxDetectRx，收到 RXSTATUS=011
t+~4ms     Polling.Active：开始发 TS1(PAD,PAD)
t+~5ms     收到 8 连续 PAD TS → Polling.Configuration（TS2 PAD）
t+~6ms     Cfg.Linkwidth.Start：Link 号协商
t+~6.2ms   Cfg.Linkwidth.Accept
t+~6.4ms   Cfg.Lanenum.Wait
t+~6.6ms   Cfg.Complete
t+~6.8ms   Cfg.Idle：双方发 Idle，收 ≥8、发 ≥16
t+~7ms     进 L0 → link_up=1，DLL 开始 InitFC1
t+~7.1ms   收到对端 InitFC1 → InitFC2
t+~7.2ms   dl_active=1（DL_Active 上报置位）
t+~8ms     主机读配置空间成功（VID/DID=10EE:8010）
t+~10ms    主机（视 BIOS 策略）发起 Gen2 切速：
             L0 → RcvrLock（TS1 sc=1 握手）→ RcvrCfg（TS2 32个）
             → Speed（EIOS→EI→800ns→PCLK 切到 250M→RATE→PHYSTATUS）
             → RcvrLock@5G → RcvrCfg → Idle → L0@5G
t+~12ms    lspci 显示 Speed 5GT/s
```

---

## 12. 调试手册

### 12.1 ILA 探针（`pcie_ep_top.v:213-250`）

| 探针 | 宽度 | 内容 |
|---|---|---|
| `probe0` `dbg_ltssm` | 6 | LTSSM 状态（见 7.4 编码表） |
| `probe1` `dbg_link` | 16 | 见下表 |
| `probe2` `dbg_rx` | 36 | `{rx_charisk[3:0], rx_data[31:0]}` |
| `probe3` `dbg_tx` | 36 | `{tx_charisk[3:0], tx_data[31:0]}` |
| `probe4` `dbg_gt` | 24 | `{gt_reset_fsm, rate_fsm, pclk_sel, powerdown, rate, rx_status, ...}` |
| `probe5` `dbg_stat` | 16 | dl_fc 内部状态 + DLLP 计数 |
| `probe6` | 40 | FC 帧数 / 进 L0 次数 / 进 Polling 次数 / TLP 收发计数 |

`dbg_link[15:0]` 逐位：

| 位 | 含义 |
|---|---|
| 15:12 | 收到合法 DLLP 计数低 4 位 |
| 11 | `dl_active` |
| 10 | RX 从未见过 K 码（1=没见过） |
| 9 | RX 从未见过非零数据 |
| 8 | LTSSM == L0 |
| 7 | `link_up` |
| 6 | `rx_elec_idle` |
| 5 | `tx_elec_idle` |
| 4 | `phy_status` |
| 3 | `tx_detect_rx` |
| 2 | `spd_cnt[0]`（进过 Recovery.Speed） |
| 1 | `mmcm_lock` |
| 0 | `cur_gen2`（1=5GT/s） |

### 12.2 每个状态该看到什么

| 状态 | `dbg_tx` 应该是什么 | `dbg_rx` 应该是什么 |
|---|---|---|
| Detect.Quiet | charisk=0（不关心） | 电气空闲 |
| Polling.Active | `BC` 起头的 TS1（COM 在 lane a，每 4 拍一个 TS） | 同样是对端的 TS1 |
| Cfg.* | TS1/TS2 交替，Link/Lane 号逐步确定 | 对端 TS |
| Cfg.Idle / L0 前 | 扰码后的 `00 00 00 00` | 同样 |
| L0 | 大部分是扰码数据，偶尔 `1C`(SKP) 或 STP/SDP | 同 |
| Recovery.Speed | `BC 9C 9C 9C`（EIOS）然后 charisk=0 | 对端 EIOS 后进 EI |

### 12.3 故障树

| 现象 | 可能原因 | 查什么 |
|---|---|---|
| 卡在 Detect.Quiet | 参考时钟没进来 / CPLL 没锁 | `mmcm_lock`、`gt_reset_fsm` |
| 卡在 Detect.Active | PHYSTATUS 脉冲被漏采（E56） | `phy_status` 有没有出现；`rx_status` 值 |
| 卡在 Polling.Active | 对端没发 PAD TS / 我们发的不对 | `dbg_tx` 的 TS 内容；`dbg_rx` 是否收到 TS |
| 卡在 Cfg.Linkwidth | Link 号协商不一致 | 对端 TS 的 Link/Lane 字节 |
| 卡在 Cfg.Idle | idle 判定太严（收到非空闲符号） | `idle_syms`、`non_idle_sym` |
| 到 L0 但 DLLP 不通 | `dl_active` 没起来 / FC 信用错 | `dbg_link[11]`、`dbg_stat` |
| 枚举失败/读配置乱码 | 配置空间字段错位 | `lspci -xxx` 逐字节比对 |
| **Gen2 能力有、但停在 2.5G** | **SlotClk/DLActive 报错，主机不切速**（E60） | `lspci` 的 `SlotClk`/`DLActive`/`CommClk` |
| 切速后链路断 | PHY 变频失败 / PHYSTATUS 漏采 | `dbg_ltssm` 是否到 0x1E/0x1F；`spd_cnt` |

---

## 13. 关键参数速查

| 参数 | 值 | 位置 |
|---|---|---|
| 参考时钟 | 100 MHz | `pcie_ep_a35t.xdc:22` |
| 器件 | xc7a35tfgg484-**2** | `make_proj.tcl:20` |
| 线速率 | 2.5 / 5.0 GT/s | — |
| PCLK | 125 / 250 MHz | `x_pipe_clock.v` |
| USRCLK | 62.5 / 125 MHz | `x_pipe_clock.v:540` |
| 每拍符号数 | 4 | `x_gt_wrapper.v` DATA_WIDTH=40 |
| TS 长度 | 16 符号 = 4 拍 | `ts_gen.v` |
| SKP 周期 | 约 1350 符号 | `frame_enc.v:155` |
| LCRC 多项式 | 0x04C11DB7（位反转 0xEDB88320） | `dl_crc.vh` |
| DLLP CRC16 | 0xD008，seed FFFF | `dl_crc.vh` |
| 重放槽数 | 4 槽 × 9 字（32bit） | `dl_tx.v` |
| BAR0 | 4 KB，32-bit Non-Prefetchable | `tl_cfg.v:27` |
| 超时（Gen2 实际） | Detect 12ms / Polling 24ms / Cfg 48ms / LW 2ms | `ltssm.v:121-127` |
| Recovery.Speed 保持 | ≥800ns（实现 1.6µs@Gen2） | `pcie_ep_params.vh:118` |
| 最大 TLP 载荷 | 128 byte（MPS） | `tl_cfg.v` DevCap |

---

## 14. 一句话总结每层

| 层 | 一句话 |
|---|---|
| GTP | 把比特流变成 4 字节/拍的符号流（含 8b/10b、CDR、弹性缓冲） |
| PIPE 栈 | 把硬核变成标准接口，并管好时钟、复位、切速三件大事 |
| frame_enc/dec | 把“要发什么”翻译成符号、把符号翻译回“收到了什么” |
| ts_chk | 把符号流压缩成“连续收到 N 个某某 TS”的事件 |
| **LTSSM** | **只看事件，决定“下一步发什么、能不能进 L0”** |
| dl_* | 在 L0 之后保证“帧不丢不错”（LCRC/ACK/NAK/重传/信用） |
| tl_* | 把 TLP 翻译成配置空间读写、BAR 访问、MSI |
