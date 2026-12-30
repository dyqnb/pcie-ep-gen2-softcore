`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// gt_glue.v -- GT 物理层集成 (Gen1/Gen2, 板级)
//
// 组成: IBUFDS_GTE2 (100MHz PCIe 参考时钟) + Xilinx 原厂 7-series PCIe PIPE
//       wrapper 栈 v3.3 (src/phy/xpipe/, 模块前缀 x_) + 最小改动:
//         * GTP lane TX/RX_DATA_WIDTH 20 -> 40: 8B/10B 使能的 4 字节 FPGA 接口,
//           TXUSRCLK2/RXUSRCLK2 = TXUSRCLK/RXUSRCLK/2 (UG482 Table 3-1/3-3)
//         * x_pipe_clock 新增 CLK_USRCLK (PCLK/2 的 BUFGCTRL, 随 pclk_sel 切换)
//         * x_pipe_user 的 RX 域改到 USRCLK, RXVALID 过滤增加短间隙容限 (E45)
//
// MAC 侧接口 = 32-bit PIPE, 时钟 = PIPE_USRCLK:
//   Gen1 (2.5GT/s): PCLK 125MHz, USRCLK 62.5MHz (每拍 4 符号)
//   Gen2 (5.0GT/s): PCLK 250MHz, USRCLK 125MHz (每拍 4 符号)
// 软核 MAC 全部逻辑跑在 USRCLK 单域, 保持 8ns 时序预算 (与 Gen1 版一致)。
//
// 切速 (Recovery.Speed): MAC 置 PIPE_RATE=01, x_gtp_pipe_rate 自动完成
//   PCLK 切换 -> DRP -> TXRATE/RXRATE -> TX 相位对齐, 结束时脉冲 PHYSTATUS。
//
// 已知简化: 极性不反转 (由 MAC 固定 0); 不做 compliance 回显。
//-----------------------------------------------------------------------------
module gt_glue #(
    // 环回自检: 0=正常, 1=近端PCS, 2=近端PMA (串行)
    parameter [2:0] LOOPBACK = 3'b000,
    // 仿真加速: xelab 用 defparam 覆盖 wrapper 参数, 此处仅为默认值
    parameter SIM_SPEEDUP = "FALSE"
) (
    // ---- 板级 ----
    input  wire        refclk_p,            // PCIe 参考时钟 100MHz (F6/E6)
    input  wire        refclk_n,
    input  wire        sys_rst_n,           // 板级复位 (异步入, 内部同步)
    input  wire        pcie_rxp,            // PCIe lane0 串行接收 (GTPE2_CHANNEL_X0Y3)
    input  wire        pcie_rxn,
    output wire        pcie_txp,
    output wire        pcie_txn,
    // ---- MAC 侧 (PIPE 32-bit, USRCLK 域) ----
    output wire        pipe_clk,            // USRCLK: 62.5MHz (Gen1) / 125MHz (Gen2)
    output wire        pipe_rst_n,
    input  wire [31:0] mac_tx_data,
    input  wire [3:0]  mac_tx_charisk,
    input  wire        mac_tx_elec_idle,
    input  wire        mac_tx_compliance,
    input  wire        mac_tx_detect_rx,
    input  wire [1:0]  mac_powerdown,
    input  wire [1:0]  mac_rate,            // PIPE RATE: 00=2.5G, 01=5G
    input  wire        mac_tx_deemph,       // 1 = 发送 -3.5dB (对端 TS1 bit6 选择)
    input  wire        mac_rx_polarity,
    output wire [31:0] mac_rx_data,
    output wire [3:0]  mac_rx_charisk,
    output wire        mac_rx_valid,
    output wire        mac_rx_elec_idle,
    output wire        mac_phy_status,
    output wire [2:0]  mac_rx_status,
    // ---- 状态 (调试/ILA) ----
    output wire        mmcm_lock,
    output wire        pclk_sel,            // PHY 当前速率: 0=Gen1, 1=Gen2
    output wire [4:0]  gt_reset_fsm,
    output wire [4:0]  rate_fsm,
    output wire [2:0]  rxbuf_status
);
    // ---- 参考时钟 ----
    wire refclk_o;
    IBUFDS_GTE2 u_ibufgt (
        .O      (refclk_o),
        .ODIV2  (),
        .CEB    (1'b0),
        .I      (refclk_p),
        .IB     (refclk_n)
    );

    // ---- wrapper 时钟/状态 ----
    wire pclk, usrclk, txoutclk;

    // ---- 复位: USRCLK 域同步链 ----
    // 注意 (Gen1 版综合勘误 E16): 复位不得与 mmcm_lock 组合相与 -- 综合期
    // MMCM/BUFG 为空壳, LOCKED 被绑常量 0 会把整个 MAC 折叠删除。
    // MMCM lock 的等待由 wrapper 复位 FSM 自身负责。
    reg [3:0] rst_sync;
    always @(posedge usrclk or negedge sys_rst_n) begin
        if (!sys_rst_n) rst_sync <= 4'b0000;
        else            rst_sync <= {1'b1, rst_sync[3:1]};
    end
    assign pipe_rst_n = rst_sync[0];

    // ---- Xilinx 原厂 PIPE GT wrapper (x_ 前缀, 见 src/phy/xpipe) ----
    x_pipe_wrapper #(
        .PCIE_SIM_MODE                ("FALSE"),
        .PCIE_SIM_SPEEDUP             (SIM_SPEEDUP),
        .PCIE_SIM_TX_EIDLE_DRIVE_LEVEL("1"),
        .PCIE_GT_DEVICE               ("GTP"),
        .PCIE_USE_MODE                ("1.0"),   // GTP IES/GES use mode
        .PCIE_PLL_SEL                 ("CPLL"),  // GTP: 经 GTPE2_COMMON PLL0 供电 (wrapper 内部处理)
        .PCIE_EXT_CLK                 ("FALSE"), // 使用 wrapper 内部 MMCM
        .PCIE_ASYNC_EN                ("TRUE"),  // 参考时钟异步 (SRIS)
        .PCIE_TXBUF_EN                ("FALSE"), // TX buffer 旁路 + 相位对齐
        .PCIE_RXBUF_EN                ("TRUE"),
        .PCIE_LANE                    (1),
        .PCIE_LINK_SPEED              (2),       // Gen1 + Gen2
        .PCIE_REFCLK_FREQ             (0),       // 100 MHz
        .PCIE_USERCLK1_FREQ           (2),       // 62.5 MHz (CLKOUT2) -> USRCLK 的 Gen1 档
        .PCIE_USERCLK2_FREQ           (2),
        .PCIE_TX_EIDLE_ASSERT_DELAY   (3'd2),
        .PCIE_OOBCLK_MODE             (1)
    ) u_pipe (
        .PIPE_CLK           (refclk_o),
        .PIPE_RESET_N       (sys_rst_n),
        .PIPE_PCLK          (pclk),
        .PIPE_USRCLK        (usrclk),
        // TX
        .PIPE_TXDATA        (mac_tx_data),
        .PIPE_TXDATAK       (mac_tx_charisk),
        .PIPE_TXP           (pcie_txp),
        .PIPE_TXN           (pcie_txn),
        .PIPE_TXDETECTRX    (mac_tx_detect_rx),
        .PIPE_TXELECIDLE    (mac_tx_elec_idle),
        .PIPE_TXCOMPLIANCE  (mac_tx_compliance),
        .PIPE_TXMARGIN      (3'd0),
        .PIPE_TXSWING       (1'b0),
        .PIPE_TXDEEMPH      (mac_tx_deemph),
        // RX
        .PIPE_RXP           (pcie_rxp),
        .PIPE_RXN           (pcie_rxn),
        .PIPE_RXDATA        (mac_rx_data),
        .PIPE_RXDATAK       (mac_rx_charisk),
        .PIPE_RXPOLARITY    (mac_rx_polarity),
        .PIPE_POWERDOWN     (mac_powerdown),
        .PIPE_RATE          (mac_rate),
        .PIPE_RXVALID       (mac_rx_valid),
        .PIPE_PHYSTATUS     (mac_phy_status),
        .PIPE_RXELECIDLE    (mac_rx_elec_idle),
        .PIPE_RXSTATUS      (mac_rx_status),
        // 控制/保留输入
        .PIPE_MMCM_RST_N    (sys_rst_n),
        .PIPE_RXSLIDE       (1'b0),
        .PIPE_TXEQ_CONTROL  (2'b00),
        .PIPE_TXEQ_PRESET   (4'd0),
        .PIPE_TXEQ_PRESET_DEFAULT (4'd0),
        .PIPE_TXEQ_DEEMPH   (6'd0),
        .PIPE_RXEQ_CONTROL  (2'b00),
        .PIPE_RXEQ_PRESET   (3'd0),
        .PIPE_RXEQ_LFFS     (6'd0),
        .PIPE_RXEQ_TXPRESET (4'd0),
        .PIPE_RXEQ_USER_EN  (1'b0),
        .PIPE_RXEQ_USER_TXCOEFF (18'd0),
        .PIPE_RXEQ_USER_MODE(1'b0),
        .PIPE_LOOPBACK      (LOOPBACK),
        .PIPE_TXINHIBIT     (1'b0),
        .PIPE_TXPRBSSEL     (3'd0),
        .PIPE_RXPRBSSEL     (3'd0),
        .PIPE_TXPRBSFORCEERR(1'b0),
        .PIPE_RXPRBSCNTRESET(1'b0),
        .PIPE_JTAG_EN       (1'b0),
        .INT_PCLK_SEL_SLAVE (1'b0),
        .EXT_CH_GT_DRPADDR  (9'd0),
        .EXT_CH_GT_DRPEN    (1'b0),
        .EXT_CH_GT_DRPDI    (16'd0),
        .EXT_CH_GT_DRPWE    (1'b0),
        // 未使用的外部时钟/公共模块端口 (原厂声明但内部不使用)
        .PIPE_PCLK_IN       (1'b0),
        .PIPE_RXUSRCLK_IN   (1'b0),
        .PIPE_RXOUTCLK_IN   (1'b0),
        .PIPE_DCLK_IN       (1'b0),
        .PIPE_USERCLK1_IN   (1'b0),
        .PIPE_USERCLK2_IN   (1'b0),
        .PIPE_OOBCLK_IN     (1'b0),
        .PIPE_MMCM_LOCK_IN  (1'b0),
        .QPLL_DRP_CRSCODE   (12'd0),
        .QPLL_DRP_FSM       (18'd0),
        .QPLL_DRP_DONE      (2'b00),
        .QPLL_DRP_RESET     (2'b00),
        .QPLL_QPLLLOCK      (2'b00),
        .QPLL_QPLLOUTCLK    (2'b00),
        .QPLL_QPLLOUTREFCLK (2'b00),
        // 调试状态
        .PIPE_TXOUTCLK_OUT  (txoutclk),
        .PIPE_PCLK_SEL_OUT  (pclk_sel),
        .PIPE_PCLK_LOCK     (mmcm_lock),
        .PIPE_RXBUFSTATUS   (rxbuf_status),
        .PIPE_RST_FSM       (gt_reset_fsm),
        .PIPE_RATE_FSM      (rate_fsm),
        // 其余输出悬空
        .PIPE_PHYSTATUS_RST (), .PIPE_EYESCANDATAERROR (), .PIPE_CPLL_LOCK (),
        .PIPE_RXPMARESETDONE(), .PIPE_TXPHALIGNDONE  (), .PIPE_TXPHINITDONE (),
        .PIPE_TXDLYSRESETDONE(), .PIPE_RXPHALIGNDONE  (), .PIPE_RXDLYSRESETDONE (),
        .PIPE_RXSYNCDONE    (), .PIPE_RXDISPERR     (), .PIPE_RXNOTINTABLE (),
        .PIPE_RXCOMMADET    (), .PIPE_QPLL_LOCK     (), .PIPE_RXCDRLOCK  (),
        .PIPE_USERCLK1      (), .PIPE_USERCLK2      (), .PIPE_RXUSRCLK   (),
        .PIPE_RXOUTCLK      (), .PIPE_TXSYNC_DONE   (), .PIPE_RXSYNC_DONE(),
        .PIPE_GEN3_RDY      (), .PIPE_RXCHANISALIGNED(), .PIPE_ACTIVE_LANE(),
        .PIPE_TXEQ_FS       (), .PIPE_TXEQ_LF       (), .PIPE_TXEQ_COEFF (),
        .PIPE_TXEQ_DONE     (), .PIPE_RXEQ_NEW_TXCOEFF(), .PIPE_RXEQ_LFFS_SEL(),
        .PIPE_RXEQ_ADAPT_DONE(), .PIPE_RXEQ_DONE    (), .PIPE_RXEQ_FSM    (),
        .PIPE_TXEQ_FSM      (), .PIPE_SYNC_FSM_TX   (), .PIPE_SYNC_FSM_RX (),
        .PIPE_DRP_FSM       (), .PIPE_QDRP_FSM      (), .PIPE_QRST_FSM   (),
        .PIPE_RST_IDLE      (), .PIPE_QRST_IDLE     (), .PIPE_RATE_IDLE  (),
        .PIPE_RXOUTCLK_OUT  (), .PIPE_GEN3_OUT      (), .PIPE_RXPRBSERR  (),
        .PIPE_JTAG_RDY      (), .PIPE_DEBUG_0       (), .PIPE_DEBUG_1    (),
        .PIPE_DEBUG_2       (), .PIPE_DEBUG_3       (), .PIPE_DEBUG_4    (),
        .PIPE_DEBUG_5       (), .PIPE_DEBUG_6       (), .PIPE_DEBUG_7    (),
        .PIPE_DEBUG_8       (), .PIPE_DEBUG_9       (), .PIPE_DEBUG      (),
        .PIPE_DMONITOROUT   (), .EXT_CH_GT_DRPCLK   (), .EXT_CH_GT_DRPDO (),
        .EXT_CH_GT_DRPRDY   (),
        .INT_PCLK_OUT_SLAVE (), .INT_RXUSRCLK_OUT   (), .INT_RXOUTCLK_OUT (),
        .INT_DCLK_OUT       (), .INT_USERCLK1_OUT   (), .INT_USERCLK2_OUT(),
        .INT_OOBCLK_OUT     (), .INT_MMCM_LOCK_OUT  (), .INT_QPLLLOCK_OUT(),
        .INT_QPLLOUTCLK_OUT (), .INT_QPLLOUTREFCLK_OUT(),
        .QPLL_QPLLPD        (), .QPLL_QPLLRESET     (), .QPLL_DRP_CLK    (),
        .QPLL_DRP_RST_N     (), .QPLL_DRP_OVRD      (), .QPLL_DRP_GEN3   (),
        .QPLL_DRP_START     ()
    );

    assign pipe_clk = usrclk;

endmodule
