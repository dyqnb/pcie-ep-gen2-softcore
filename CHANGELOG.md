# CHANGELOG

## v1.6 — 2026-12-10（构建 work_v25i，RTL_VERSION=0x28）

### 修复（长期压测掉链）

- **dl_tx 重放定时器**：`rp_timer` 改为 ACK 有进展（`ack_prog`）就清零。
  旧逻辑只在 `unack_cnt==0` 清零，连续发送时窗口永不归零，定时器跨正常 ACK
  累积后触发"假重放"→ 连续 8 次失败 → `dl_err` → 掉链。
  实机探针证据：TX 重放 45 / TX TLP 117 / NAK 0 / RX 坏帧 0。
- **T_DQ_MIN**：500µs → 约 18µs（`FAST_SIM ? 20 : 1000`）。旧值使 Detect.Active
  的接收检测错过根端口 TS1 窗口，仿真中 `gt_top speed_change` 出现
  `Detect.Quiet ↔ Detect.Active` 死循环。
- **LTSSM Detect.Active 接收检测**：`rx_status==000` 但对端已在发码流
  （`!rx_elec_idle`）时，直接进 Polling.Active 重新对齐。这是"掉链后必须重烧
  FPGA"的根因；修复后软件重训即可恢复。

### 验证

- 仿真回归全绿（`REGRESSION: PASS`，含 `gt_top` Gen1→Gen2 切速）。
- 2.5G 400 次、5G 400 次 + 2000 次 + 5000 次连续 4KB DMA+MSI 全 PASS。
- 5G↔2.5G 双向切换各 100 次 PASS；5G 空闲 90s 后 50 次 PASS。
- 拆链/重训/重枚举 3 轮，3/3 自恢复，每轮 50 次 PASS，无需重烧。
- `DevSta` 无 CorrErr/NonFatal/Fatal；MSI 中断计数与传输次数一致。

### 构建

- Vivado 2019.1，XC7A35T-FGG484-2：
  WNS +0.016ns / WHS +0.048ns / WPWS +0.970ns；
  LUT 10215 (49.11%)，FF 11960 (28.75%)，BRAM 23.5/50，DSP 0（含 8 探针 ILA）。

### 文档

- `docs/09` 新增 v1.6 完整根因与实测证据；`docs/07` 新增压测/自恢复章节；
  `docs/08` 新增"上电顺序与掉链自恢复"；README 更新实测结果与使用边界。

---

## v1.3 — 2026-12-06（构建 work_v24）

### 修复

- **dl_tx 重放越窗**：重放时用 `rep_left` 锁定未确认窗口，禁止越窗重放到不存在的序号。
  这是 4096B `dir=1` 卡死/链路掉线的根因（慢 ACK 或 NAK 时触发）。
- **dl_tx `unack_cnt` 同拍双赋值**：ACK 递减与加载递增合并为一处统一计算。
- **dl_rx/dl_fc 入站 Data 信用少报**：按 `ceil(ndw/4)` 归还，而不是每包 +1。
- 清除 `dl_tx` 重放启动处 `wk` 的重复赋值。

### 测试

- 新增 `sim/dl_tx_burst`：32 帧快 ACK + 8 帧慢 ACK（>REPLAY_TO），逐帧字节+LCRC。
- `sim/dl_fc_credit` 增加 case6a–6d（入站 Data 信用归还）。
- `sim/loop_e2e` 改为 Tcl 驱动，覆盖 1024B + 4096B。
- `sim/*/run.bat` 统一改用 Vivado 自带 `xtclsh`，修复 LF/中文注释解析问题；
  `run_all.bat` 修复损坏行并纳入新测试。

### 软件

- `sw/test.sh`：失败自动打印方向 + 最近 20 行 dmesg。
- `sw/pcie_ep_dma.c`：日志增强（错误码解码），接口不变。
- 新增 MSI 上板自检：probe 打印 `MSI: vector ...`，门铃（BAR0 0x3C）拉一次中断，
  中断处理函数打印 `irq: MSI #n`，200ms 内收到则 `MSI self-test OK`；
  DMA 完成默认置 `CTRL.bit2`（`dma_irq_en=0` 关闭），完成判定仍为轮询。
  已在 XC7A35T + Ubuntu 6.8 实测 PASS（irq=36，1024/4096 测试中断计数持续增加）。

### 构建/上板

- Vivado 2019.1，XC7A35T-FGG484-2：
  - WNS +0.047ns / WHS +0.058ns / WPWS +0.970ns；
  - LUT 9116 (43.83%)，FF 11673 (28.06%)，BRAM 20/50。
- 上板：`selftest OK`；`test.sh 1024` / `test.sh 4096` 均 **PASS**。

---

## v1.2 — 2026-12-05

- 基线：Gen1/Gen2 x1 EP 软核 + 4KB DMA 回环 + Linux 驱动。
- 已知问题：4096B `dir=1` 可能卡死/掉链路。
