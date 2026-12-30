//-----------------------------------------------------------------------------
// ep_stub_loopback.v -- 临时环回桩 (仅仿真，仅用于搭建/观察阶段)
//
// 目的：在真实 MAC 写出来之前先把 TB 平台打通并观察 Xilinx RP 模型在
//       PIPE 接口上的实际行为 (扰码形态、SKP 有序集、电气空闲时序等)。
//       端口与 pcie_ep_mac 完全一致，TB 里替换例化即可。
//
// 行为：把收到的符号流原样发回去 (RX -> TX 直通)，电气空闲同样环回。
//-----------------------------------------------------------------------------
`timescale 1ns/1ps

module ep_stub_loopback (
    input  wire        pipe_clk,
    input  wire        pipe_rst_n,

    // PIPE TX (MAC -> PHY)
    output wire [15:0] pipe_tx_data,
    output wire [1:0]  pipe_tx_charisk,
    output wire        pipe_tx_elec_idle,
    output wire        pipe_tx_compliance,
    output wire        pipe_tx_detect_rx,
    output wire [1:0]  pipe_powerdown,

    // PIPE RX (PHY -> MAC)
    input  wire [15:0] pipe_rx_data,
    input  wire [1:0]  pipe_rx_charisk,
    input  wire        pipe_rx_valid,
    input  wire        pipe_rx_elec_idle,
    input  wire [2:0]  pipe_rx_status,
    input  wire        pipe_phy_status,
    output wire        pipe_rx_polarity,

    // 状态
    output wire        link_up,
    output wire [5:0]  ltssm_state
);

    // 电气空闲：复位期间为 1，复位释放后再延迟若干拍变 0 (产生 1->0 跳变，
    // 对端 RP 据此判定"电气空闲被打破"而退出 Detect.Quiet；否则双方互等 12ms)。
    reg        started;
    reg [5:0]  start_cnt;
    always @(posedge pipe_clk or negedge pipe_rst_n) begin
        if (!pipe_rst_n) begin
            started   <= 1'b0;
            start_cnt <= 6'd0;
        end else if (!started) begin
            if (start_cnt == 6'd63) started <= 1'b1;
            else                    start_cnt <= start_cnt + 6'd1;
        end
    end

    assign pipe_tx_data       = pipe_rx_data;
    assign pipe_tx_charisk    = pipe_rx_charisk;
    assign pipe_tx_elec_idle  = ~started;
    assign pipe_tx_compliance = 1'b0;
    assign pipe_tx_detect_rx  = 1'b0;
    assign pipe_powerdown     = 2'b00;
    assign pipe_rx_polarity   = 1'b0;

    assign link_up     = 1'b0;
    assign ltssm_state = 6'h3F;

endmodule
