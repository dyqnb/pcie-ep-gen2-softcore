## ============================================================================
## pcie_ep_a35t.xdc -- PCIe 软核 EP 板级约束 (XC7A35T-FGG484-2 NIC 卡, Gen1/Gen2)
## 引脚来源: ref/fpga/xdc/fpga.xdc (XDMA 工程同卡, lane0 -> GTP 通道 3 = X0Y3)
##
## 勘误 E59 (2026-12-05): 旧版 XDC 有两处 `if {...}` 块。XDC 不支持 `if`
## (Vivado 报 CRITICAL WARNING [Designutils 20-1307] 后整块跳过), 导致
## pclk_sel case analysis 与 GT 假路径全都没生效, 且 set_property LOC 用了
## 不带层次分隔符的 `[get_cells -hier gtpe2_channel_i]` 匹配不到点号命名的
## 实例 (DRC UCIO-1)。本版全部改为无条件约束:
##   * GT 定位用完整名字 (generate 层次用点号: pipe_lane[0].gt_wrapper_i)
##   * 双时钟 mux (PCLK / USRCLK) 用 create_generated_clock 各定义两个时钟
##     + physically_exclusive 互斥组 (Xilinx XDMA 原厂同款做法), 两种速率档
##     在一次运行内同时分析, 取更紧者
##   * 两个 mux 由同一 pclk_sel 驱动, 交叉组合不可能出现 -> logically_exclusive
##   * BUFGCTRL 的 S0/S1 选择端 (速率切换时刻的异步选择) 设 false_path
##   * GT 状态输出为异步/跨域, 按原厂清单设 false_path
## ============================================================================

## ---- PCIe 参考时钟 100MHz 差分 (IBUFDS_GTE2, bank 216, MGTREFCLK0) ----
set_property PACKAGE_PIN F6 [get_ports sys_clk_p]
set_property PACKAGE_PIN E6 [get_ports sys_clk_n]
create_clock -period 10.000 -name pcie_refclk [get_ports sys_clk_p]

## ---- 系统复位 / LED ----
set_property PACKAGE_PIN C13 [get_ports sys_rst_n]
set_property IOSTANDARD LVCMOS33 [get_ports sys_rst_n]
set_property PACKAGE_PIN E22 [get_ports led_link]
set_property IOSTANDARD LVCMOS33 [get_ports led_link]
set_property PACKAGE_PIN D22 [get_ports led_active]
set_property IOSTANDARD LVCMOS33 [get_ports led_active]
set_false_path -to [get_ports led_link]
set_false_path -to [get_ports led_active]
set_false_path -from [get_ports sys_rst_n]

## ---- GT 通道: lane0 -> GTPE2_CHANNEL X0Y3 ----
## 板卡原理图 (U5H BANK216) 实测映射:
##   PCIE_TX0_P/N = MGTPTXP3/N3_216 = D7/C7  -> channel 3
##   PCIE_RX0_P/N = MGTPRXP3/N3_216 = D9/C9  -> channel 3
## 注意实例名含 generate 层次 (点号分隔), 与 -hier 的 "/" 风格不同
set_property LOC GTPE2_CHANNEL_X0Y3 [get_cells {u_phy/u_pipe/pipe_lane[0].gt_wrapper_i/gtp_channel.gtpe2_channel_i}]

## ---- GT 输出时钟锚定 ----
## TXOUTCLK = 参考时钟直出 (TXOUTCLKSEL=3) 100MHz, 送 MMCM 生成 PCLK/USRCLK
create_clock -period 10.000 -name gt_txoutclk [get_pins {u_phy/u_pipe/pipe_lane[0].gt_wrapper_i/gtp_channel.gtpe2_channel_i/TXOUTCLK}]
## RXOUTCLK = CDR 恢复时钟 (Gen1 125MHz / Gen2 250MHz), 只驱动 GT 内部与
## x_pipe_clock 的复位同步器; 按最快速率 (4ns) 约束, Gen1 档自然满足
create_clock -period 4.000 -name gt_rxoutclk [get_pins {u_phy/u_pipe/pipe_lane[0].gt_wrapper_i/gtp_channel.gtpe2_channel_i/RXOUTCLK}]

## ============================================================================
## 速率为两档 (pclk_sel 选): PCLK 125/250MHz, USRCLK 62.5/125MHz。
## 两个 BUFGCTRL 的输出各定义两个 generated clock (同一物理节点, -add),
## 并用 physically_exclusive 声明两档互斥 -> 同一路径只在"当前档"下检查,
## 且两档都参与分析 (取更紧者), 不会因为双时钟传播出现假违例。
## ============================================================================
## ---- PCLK mux: clk_pclk = pclk_sel ? clk_250mhz : clk_125mhz ----
create_generated_clock -name clk_pclk_g1 -source [get_pins {u_phy/u_pipe/pipe_clock_int.pipe_clock_i/pclk_i1_bufgctrl.pclk_i1/I0}] -divide_by 1 [get_pins {u_phy/u_pipe/pipe_clock_int.pipe_clock_i/pclk_i1_bufgctrl.pclk_i1/O}]
create_generated_clock -name clk_pclk_g2 -source [get_pins {u_phy/u_pipe/pipe_clock_int.pipe_clock_i/pclk_i1_bufgctrl.pclk_i1/I1}] -divide_by 1 -add -master_clock [get_clocks -of_objects [get_pins {u_phy/u_pipe/pipe_clock_int.pipe_clock_i/pclk_i1_bufgctrl.pclk_i1/I1}]] [get_pins {u_phy/u_pipe/pipe_clock_int.pipe_clock_i/pclk_i1_bufgctrl.pclk_i1/O}]
set_clock_groups -name pclk_mux -physically_exclusive -group clk_pclk_g1 -group clk_pclk_g2

## ---- USRCLK mux: clk_usr = pclk_sel ? clk_125mhz : userclk1(62.5MHz) ----
create_generated_clock -name clk_usr_g1 -source [get_pins {u_phy/u_pipe/pipe_clock_int.pipe_clock_i/usrclk_i_bufgctrl.usrclk_i/I0}] -divide_by 1 [get_pins {u_phy/u_pipe/pipe_clock_int.pipe_clock_i/usrclk_i_bufgctrl.usrclk_i/O}]
create_generated_clock -name clk_usr_g2 -source [get_pins {u_phy/u_pipe/pipe_clock_int.pipe_clock_i/usrclk_i_bufgctrl.usrclk_i/I1}] -divide_by 1 -add -master_clock [get_clocks -of_objects [get_pins {u_phy/u_pipe/pipe_clock_int.pipe_clock_i/usrclk_i_bufgctrl.usrclk_i/I1}]] [get_pins {u_phy/u_pipe/pipe_clock_int.pipe_clock_i/usrclk_i_bufgctrl.usrclk_i/O}]
set_clock_groups -name usrclk_mux -physically_exclusive -group clk_usr_g1 -group clk_usr_g2

## ---- 两个 mux 由同一 pclk_sel 驱动: 交叉组合 (PCLK Gen1 + USRCLK Gen2 等) 不成立 ----
## 合法档只有 {clk_pclk_g1, clk_usr_g1} (2.5GT/s) 与 {clk_pclk_g2, clk_usr_g2} (5GT/s)
set_clock_groups -name pcie_speed_mode -logically_exclusive \
    -group {clk_pclk_g1 clk_usr_g1} -group {clk_pclk_g2 clk_usr_g2}

## ---- BUFGCTRL 的 S0/S1 (速率切换时的异步选择端) ----
## 切换由 x_gtp_pipe_rate FSM 在 PCLK 域产生, 切换瞬间 BUFGCTRL 输出会有
## 毛刺/停振, 属专项时序, 不做常规建立/保持检查 (原厂 XDMA 同样处理)
set_false_path -to [get_pins {u_phy/u_pipe/pipe_clock_int.pipe_clock_i/pclk_i1_bufgctrl.pclk_i1/S0}]
set_false_path -to [get_pins {u_phy/u_pipe/pipe_clock_int.pipe_clock_i/pclk_i1_bufgctrl.pclk_i1/S1}]
set_false_path -to [get_pins {u_phy/u_pipe/pipe_clock_int.pipe_clock_i/usrclk_i_bufgctrl.usrclk_i/S0}]
set_false_path -to [get_pins {u_phy/u_pipe/pipe_clock_int.pipe_clock_i/usrclk_i_bufgctrl.usrclk_i/S1}]

## ---- GT 状态输出: 异步 / 跨域 (wrapper 内 2FF 同步; 原厂 XDMA 同款清单) ----
set_false_path -through [get_pins -filter {REF_PIN_NAME =~ RXELECIDLE} -of_objects [get_cells -hierarchical -filter {PRIMITIVE_TYPE =~ IO.gt.*}]]
set_false_path -through [get_pins -filter {REF_PIN_NAME =~ RXSTATUS*} -of_objects [get_cells -hierarchical -filter {PRIMITIVE_TYPE =~ IO.gt.*}]]
set_false_path -through [get_pins -filter {REF_PIN_NAME =~ RXVALID} -of_objects [get_cells -hierarchical -filter {PRIMITIVE_TYPE =~ IO.gt.*}]]
set_false_path -through [get_pins -filter {REF_PIN_NAME =~ PHYSTATUS} -of_objects [get_cells -hierarchical -filter {PRIMITIVE_TYPE =~ IO.gt.*}]]
set_false_path -through [get_pins -filter {REF_PIN_NAME =~ TXPHINITDONE} -of_objects [get_cells -hierarchical -filter {PRIMITIVE_TYPE =~ IO.gt.*}]]
set_false_path -through [get_pins -filter {REF_PIN_NAME =~ TXPHALIGNDONE} -of_objects [get_cells -hierarchical -filter {PRIMITIVE_TYPE =~ IO.gt.*}]]
set_false_path -through [get_pins -filter {REF_PIN_NAME =~ TXDLYSRESETDONE} -of_objects [get_cells -hierarchical -filter {PRIMITIVE_TYPE =~ IO.gt.*}]]
set_false_path -through [get_pins -filter {REF_PIN_NAME =~ RXDLYSRESETDONE} -of_objects [get_cells -hierarchical -filter {PRIMITIVE_TYPE =~ IO.gt.*}]]
set_false_path -through [get_pins -filter {REF_PIN_NAME =~ RXPHALIGNDONE} -of_objects [get_cells -hierarchical -filter {PRIMITIVE_TYPE =~ IO.gt.*}]]
set_false_path -through [get_pins -filter {REF_PIN_NAME =~ RXCDRLOCK} -of_objects [get_cells -hierarchical -filter {PRIMITIVE_TYPE =~ IO.gt.*}]]
set_false_path -through [get_pins -filter {REF_PIN_NAME =~ PLL0LOCK} -of_objects [get_cells -hierarchical -filter {PRIMITIVE_TYPE =~ IO.gt.*}]]
set_false_path -through [get_pins -filter {REF_PIN_NAME =~ RXPMARESETDONE} -of_objects [get_cells -hierarchical -filter {PRIMITIVE_TYPE =~ IO.gt.*}]]
set_false_path -through [get_pins -filter {REF_PIN_NAME =~ RXSYNCDONE} -of_objects [get_cells -hierarchical -filter {PRIMITIVE_TYPE =~ IO.gt.*}]]
set_false_path -through [get_pins -filter {REF_PIN_NAME =~ TXSYNCDONE} -of_objects [get_cells -hierarchical -filter {PRIMITIVE_TYPE =~ IO.gt.*}]]
set_false_path -through [get_pins -filter {REF_PIN_NAME =~ TXRATEDONE} -of_objects [get_cells -hierarchical -filter {PRIMITIVE_TYPE =~ IO.gt.*}]]
set_false_path -through [get_pins -filter {REF_PIN_NAME =~ RXRATEDONE} -of_objects [get_cells -hierarchical -filter {PRIMITIVE_TYPE =~ IO.gt.*}]]
## 注意: TXDATA/RXDATA (40bit 并行) 在 TXUSRCLK2/RXUSRCLK2 域, 必须正常定时,
## 不可设假路径

## ---- 恢复时钟域: RX 侧 CDR 时钟与 fabric 时钟异步 (RX buffer + 同步器隔离) ----
set_clock_groups -asynchronous -name gt_rx_async -group gt_rxoutclk \
    -group {clk_pclk_g1 clk_pclk_g2 clk_usr_g1 clk_usr_g2}

## ---- 全局配置 ----
set_property CFGBVS VCCO [current_design]
set_property CONFIG_VOLTAGE 3.3 [current_design]
set_property BITSTREAM.CONFIG.SPI_BUSWIDTH 4 [current_design]
