//-----------------------------------------------------------------------------
// pipe_phy_model.v -- PIPE 仿真用行为 PHY (仅仿真，不可综合)
//
// 作用：把软核 MAC 的 32-bit PIPE (usrclk = pclk/2) 接到 Xilinx RP 模型的
//       16-bit external PIPE 束 (pclk) 上, 并提供真实 PHY 才有的状态信号。
//
// Gen2 变更 (齿轮箱):
//   * TX: MAC 每拍 4 符号 @usrclk -> RP 每拍 2 符号 @pclk (低半字/高半字)。
//     字边界用 usrclk 域翻转标志 tx_flag 在 pclk 域的采样边沿检测 (相位自锁定:
//     MAC 字在 pclk 负沿更新, 边界沿后 8ns 采样必然稳定)。
//   * RX: RP 每拍 2 符号 -> 两拍拼成 4 符号字 @usrclk。
//     相位以 RP 电气空闲为复位基准 (EI 后首符号必为有序集 COM, 即半字 0)。
//   * PHYSTATUS/RXSTATUS 单脉冲宽度扩为 2 个 pclk (= 1 个 usrclk 周期),
//     保证 MAC @usrclk 必然采样到 (原 1 pclk 脉冲会被半速采样漏掉)。
//
// 依据：
//   - RP 侧束位域 : pcie_2_1_rport_7x.v (EXT_PIPE_SIM 分支) 实测
//       [15:0] data  [17:16] charisk  [18] elec_idle  [19] compliance
//       [20] rx_polarity  [22:21] powerdown
//   - Receiver Detect 时序 : UG482 Figure 3-23 (TXDETECTRX -> PHYSTATUS, RXSTATUS=011)
//-----------------------------------------------------------------------------
`timescale 1ns/1ps

module pipe_phy_model #(
    parameter integer DETECT_LATENCY = 32   // TxDetectRx 请求到检测完成的 pclk 拍数
) (
    input  wire        clk,                 // pclk (RP pipe_clk, 125MHz)
    input  wire        usrclk,              // MAC 时钟 = clk/2 (62.5MHz @Gen1)
    input  wire        rst_n,

    // ---- EP (MAC) 侧：32-bit PIPE @usrclk ----
    input  wire [31:0] ep_tx_data,
    input  wire [3:0]  ep_tx_charisk,
    input  wire        ep_tx_elec_idle,
    input  wire        ep_tx_compliance,
    input  wire        ep_tx_detect_rx,
    input  wire [1:0]  ep_powerdown,
    output reg  [31:0] ep_rx_data,
    output reg  [3:0]  ep_rx_charisk,
    output reg         ep_rx_valid,
    output reg         ep_rx_elec_idle,
    output reg  [2:0]  ep_rx_status,
    output reg         ep_phy_status,
    input  wire        ep_rx_polarity,

    // ---- RP 侧：Xilinx external PIPE 束 (lane 0, 16-bit @pclk) ----
    input  wire [24:0] rp_tx0_sigs,     // RP 发出 -> EP 接收
    output wire [24:0] rp_rx0_sigs      // EP 发出 -> RP 接收
);

    localparam [2:0] RS_OK      = 3'b000;
    localparam [2:0] RS_PRESENT = 3'b011;

    // ==================================================================
    // TX 方向 (EP -> RP): 4 符号字 @usrclk -> 低/高两个 16-bit 半字 @pclk
    // ==================================================================
    reg tx_flag = 1'b0;
    always @(posedge usrclk or negedge rst_n) begin
        if (!rst_n) tx_flag <= 1'b0;
        else        tx_flag <= ~tx_flag;      // 每个 MAC 字翻转一次
    end

    reg tx_flag_q = 1'b0, tx_flag_d = 1'b0;
    wire tx_new = tx_flag_q ^ tx_flag_d;    // 1: 本沿是"新字边界"拍 (呈现低半字)
    reg        tx_half = 1'b0;              // 0=低半字槽 1=高半字槽
    reg [15:0] tx_lo_d = 16'h0, tx_hi_d = 16'h0;     // 边界沿锁存的半字
    reg [1:0]  tx_k_lo = 2'b0,  tx_k_hi = 2'b0;
    reg        tx_ei_w = 1'b1;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_flag_q <= 1'b0; tx_flag_d <= 1'b0;
            tx_lo_d <= 16'h0; tx_hi_d <= 16'h0;
            tx_k_lo <= 2'b0; tx_k_hi <= 2'b0;
            tx_half <= 1'b0; tx_ei_w <= 1'b1;
        end else begin
            tx_flag_d <= tx_flag_q;
            tx_flag_q <= tx_flag;
            if (tx_new) begin
                // MAC 字在上一 pclk 负沿更新, 本沿 (8ns 后) 采样稳定
                tx_lo_d <= ep_tx_data[15:0];
                tx_hi_d <= ep_tx_data[31:16];
                tx_k_lo <= ep_tx_charisk[1:0];
                tx_k_hi <= ep_tx_charisk[3:2];
                tx_ei_w <= ep_tx_elec_idle;
                tx_half <= 1'b0;
            end else if (tx_half == 1'b0) begin
                tx_half <= 1'b1;
            end
        end
    end

    wire [15:0] tx_half_out = tx_half ? tx_hi_d : tx_lo_d;
    wire [1:0]  tx_k_out    = tx_half ? tx_k_hi : tx_k_lo;
    assign rp_rx0_sigs = {2'b00, ep_powerdown, ep_rx_polarity,
                          ep_tx_compliance, tx_ei_w, tx_k_out, tx_half_out};

    // ==================================================================
    // RX 方向 (RP -> EP): 两个 16-bit 半字 @pclk -> 4 符号字 @usrclk
    // ==================================================================
    reg        rx_phase = 1'b0;
    reg [18:0] rh0 = 19'h7FFFF, rh1 = 19'h7FFFF;   // {ei, k1k0, data16}
    reg [37:0] rx_word_q = 38'd0;                  // {ei_hi,ei_lo,k_hi,k_lo,d_hi,d_lo}
    reg        rx_ei_w = 1'b1;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_phase <= 1'b0;
            rh0 <= 19'h7FFFF; rh1 <= 19'h7FFFF;
            rx_word_q <= 38'd0;
            rx_ei_w <= 1'b1;
        end else begin
            if (rp_tx0_sigs[18]) rx_phase <= 1'b0;    // EI: 相位复位到半字 0
            else                 rx_phase <= ~rx_phase;
            if (rx_phase == 1'b0) begin
                rh0 <= {rp_tx0_sigs[18], rp_tx0_sigs[17:0]};
            end else begin
                rh1 <= {rp_tx0_sigs[18], rp_tx0_sigs[17:0]};
                // 字拼装完成 (下一 usrclk 采样沿之前寄存, 时序余量 8ns)
                rx_word_q <= {rp_tx0_sigs[18], rh0[18],        // ei_hi, ei_lo
                              rp_tx0_sigs[17:16], rh0[17:16],  // k_hi, k_lo
                              rp_tx0_sigs[15:0], rh0[15:0]};
                rx_ei_w <= rp_tx0_sigs[18] | rh0[18];
            end
        end
    end

    always @(posedge usrclk or negedge rst_n) begin
        if (!rst_n) begin
            ep_rx_data <= 32'h0; ep_rx_charisk <= 4'h0;
            ep_rx_valid <= 1'b0; ep_rx_elec_idle <= 1'b1;
        end else begin
            ep_rx_data    <= rx_word_q[31:0];
            ep_rx_charisk <= rx_word_q[35:32];
            ep_rx_elec_idle <= rx_ei_w;
            ep_rx_valid   <= ~rx_ei_w;          // 非电气空闲即 valid (与 RP 行为一致)
        end
    end

    // ==================================================================
    // Receiver Detect 握手 (PIPE 标准单脉冲, 宽度 2 pclk = 1 usrclk 周期)
    // ==================================================================
    reg        det_d;
    reg [7:0]  det_cnt;
    wire       det_start = ep_tx_detect_rx & ~det_d;
    reg [1:0]  ps_cnt = 2'd0;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            det_d        <= 1'b0;
            det_cnt      <= 8'd0;
            ep_rx_status <= RS_OK;
            ep_phy_status<= 1'b0;
            ps_cnt       <= 2'd0;
        end else begin
            det_d         <= ep_tx_detect_rx;
            ep_rx_status  <= RS_OK;
            ep_phy_status <= 1'b0;
            if (det_start) begin
                det_cnt <= 8'd1;
            end else if (det_cnt != 8'd0) begin
                if (det_cnt == DETECT_LATENCY[7:0]) begin
                    det_cnt       <= 8'd0;
                    ep_rx_status  <= RS_PRESENT;   // 对端(RP)接收端始终在位
                    ep_phy_status <= 1'b1;
                    ps_cnt        <= 2'd1;
                end else begin
                    det_cnt <= det_cnt + 8'd1;
                end
            end
            // PHYSTATUS/RXSTATUS 同步展宽 2 拍 (MAC @usrclk 必采样到,
            // 且采样拍上 RXSTATUS 仍为检测结果 -- 原 1 拍有效会被半速采样漏掉)
            if (ps_cnt != 2'd0) begin
                ep_phy_status <= 1'b1;
                ep_rx_status  <= RS_PRESENT;
                ps_cnt <= ps_cnt + 2'd1;
            end
        end
    end

endmodule
