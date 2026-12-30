`timescale 1ns/1ps

//-----------------------------------------------------------------------------
// frame_enc.v -- 发送组帧引擎 (可综合)
//
// 职责:
//   1. 按 ltssm 给出的发送模式产生符号流 (TS / 逻辑空闲 / 电气空闲 / EIOS)
//   2. SKP 有序集调度: 非 SKP 符号计数 >= 1350 时, 在 TS 边界或空闲中
//      插入 COM+SKP+SKP+SKP (Spec 4.2.7: 间隔 1180~1538 符号; EI 期间不计时)
//   3. 扰码 (Spec 4.2.3 / Appendix C): COM 复位 LFSR, SKP 不推进,
//      K 码与 TS 符号推进不异或, 数据异或+推进
//
// 模式 (mode, 由 ltssm 驱动):
//   M_EI        电气空闲 (Detect.Quiet/Active, Recovery.Speed 的 EI 段)
//   M_EIOS      发送 EIOS (COM IDL IDL IDL, 恰好 1 拍) -- Recovery.Speed 入口
//   M_TS1_PAD   TS1(Link=PAD, Lane=PAD)   -- Polling.Active / Cfg.LW.Start
//   M_TS2_PAD   TS2(Link=PAD, Lane=PAD)   -- Polling.Config
//   M_TS1_LP    TS1(Link, Lane=PAD)       -- Cfg.Linkwidth.Accept
//   M_TS1_L0    TS1(Link, Lane=0)         -- Cfg.Lanenum.Wait/Accept + Recovery.RcvrLock
//   M_TS2_L0    TS2(Link, Lane=0)         -- Cfg.Complete + Recovery.RcvrCfg
//   M_IDLE      逻辑空闲 (扰码 00h) + SKP -- L0
//
// Gen2 变更: 每拍 4 符号 (32-bit PIPE @USRCLK 62.5/125MHz):
//   * TS = 16 符号 = 4 拍 (ts_idx 步进 4); SKP OS / EIOS 均恰好 1 拍
//   * 扰码链每拍顺序处理 4 符号 (lfsr_adv8 串 4 次, 约 12 级 LUT)
//   * RateId 由 ltssm 传入 (TS1/TS2 分开: speed_change / select_deemph 动态)
//
// ts_sent: 每完成一个 TS 序列脉冲一次, 供 ltssm 统计 "已发送 TS 数"
//-----------------------------------------------------------------------------
`include "pcie_ep_params.vh"
module frame_enc #(
    // 1: fabric 扰码 (真实 GT 若关闭硬件扰码); 0: 发送原始数据
    // (RP ext-pipe 模型 RX 无解扰器 -- PIPE 仿真必须用 0, 真实 GTP PCIe 模式
    //  硬件扰码时也应为 0, 扰码由 GT 完成; 本参数仅保留 fabric 扰码的实现)
    parameter TX_SCRAM = 1
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        enc_rst,          // 模式切换时清序号状态 (ltssm 驱动)
    input  wire [3:0]  mode,
    input  wire [7:0]  ts_link,
    input  wire [7:0]  ts_nfts,
    input  wire [7:0]  ts_rate1,         // TS1 RateId: {sc,0,3'b000,adv5G,adv2.5G,0}
    input  wire [7:0]  ts_rate2,         // TS2 RateId: {sc,sel_deemph,3'b000,adv5G,adv2.5G,0}
    output reg  [31:0] tx_data,
    output reg  [3:0]  tx_charisk,
    output reg         tx_elec_idle,
    output reg         tx_compliance,
    output reg         ts_sent,
    output wire        enc_idle_out,    // 当前拍输出 M_IDLE_TRN 逻辑空闲 (非 SKP/非尾拍 TS)
    output wire [13:0] skp_cnt_dbg,
    // DLL 帧通道: DLL 提供 4 符号流 (DLLP 2 拍 / TLP 帧长/4 拍),
    // frame_enc 每消费一拍脉冲 dl_adv, DLL 以 dl_vld 撤销表示帧结束
    input  wire        dl_vld,
    input  wire        dl_tag,          // 节拍奇偶 (握手: 变化才消费)
    input  wire [31:0] dl_data,
    input  wire [3:0]  dl_k,
    output reg         dl_adv
);

    localparam [3:0] M_EI=4'd0, M_TS1_PAD=4'd1, M_TS2_PAD=4'd2, M_TS1_LP=4'd3,
                     M_TS1_L0=4'd4, M_TS2_L0=4'd5, M_IDLE=4'd6, M_IDLE_TRN=4'd7,
                     M_EIOS=4'd8;

    reg  [15:0] lfsr;
    reg  [3:0]  mode_act;      // 正在发送的模式 (TS 边界外锁定, 绝不截断 TS 有序集)
    reg  [4:0]  ts_idx;        // 当前 TS 内符号序号 (4 的倍数, 0..12)
    reg         skp_phase;     // 正在发送 SKP 有序集 (1 拍 4 符号)
    reg  [13:0] skp_cnt;       // 非 SKP 符号计数

    assign skp_cnt_dbg = skp_cnt;

    // ---- TS 边界保护 (E36): 正在发 TS 中途不切换模式, 完整发完 16 符号后再切 ----
    wire        is_ts_act = (mode_act >= M_TS1_PAD) && (mode_act <= M_TS2_L0);
    wire [3:0]  cur_mode  = (is_ts_act && (ts_idx != 5'd0) && (mode != M_EI) && (mode != M_EIOS))
                            ? mode_act : mode;
    wire        is_ts_cur = (cur_mode >= M_TS1_PAD) && (cur_mode <= M_TS2_L0);
    assign      enc_idle_out = (cur_mode == M_IDLE_TRN) && !skp_phase;

    // ---- TS 场选择 (用 cur_mode 保证尾拍完整) ----
    wire       ts1_sel = (cur_mode == M_TS1_PAD) || (cur_mode == M_TS1_LP) || (cur_mode == M_TS1_L0);
    wire [7:0] f_link  = (cur_mode == M_TS1_PAD || cur_mode == M_TS2_PAD) ? `PCIE_PAD : ts_link;
    wire [7:0] f_lane  = (cur_mode == M_TS1_PAD || cur_mode == M_TS2_PAD ||
                         cur_mode == M_TS1_LP)               ? `PCIE_PAD : 8'h00;

    // ---- PCIe 8 步并行 LFSR 推进函数 (Spec Appendix C, 扰码链串 4 次/拍) ----
    function [15:0] lfsr_adv8;
        input [15:0] s;
        begin
            lfsr_adv8 = {
                s[7], s[6], s[5],
                s[4] ^ s[15],
                s[3] ^ s[15] ^ s[14],
                s[2] ^ s[15] ^ s[14] ^ s[13],
                s[1] ^ s[14] ^ s[13] ^ s[12],
                s[0] ^ s[13] ^ s[12] ^ s[11],
                s[15] ^ s[12] ^ s[11] ^ s[10],
                s[14] ^ s[11] ^ s[10] ^ s[9],
                s[13] ^ s[10] ^ s[9] ^ s[8],
                s[12] ^ s[9] ^ s[8],
                s[11] ^ s[8],
                s[10], s[9], s[8]
            };
        end
    endfunction

    wire       tsg0_k,  tsg0_noscr, tsg1_k, tsg1_noscr;
    wire       tsg2_k,  tsg2_noscr, tsg3_k, tsg3_noscr;
    wire [7:0] tsg0_sym, tsg1_sym, tsg2_sym, tsg3_sym;
    ts_gen u_tsg0 (.ts1_sel(ts1_sel), .idx(ts_idx       ), .link(f_link), .lane(f_lane),
                   .nfts(ts_nfts), .rate_ts1(ts_rate1), .rate_ts2(ts_rate2),
                   .sym(tsg0_sym), .k(tsg0_k), .noscr(tsg0_noscr));
    ts_gen u_tsg1 (.ts1_sel(ts1_sel), .idx(ts_idx + 4'd1 ), .link(f_link), .lane(f_lane),
                   .nfts(ts_nfts), .rate_ts1(ts_rate1), .rate_ts2(ts_rate2),
                   .sym(tsg1_sym), .k(tsg1_k), .noscr(tsg1_noscr));
    ts_gen u_tsg2 (.ts1_sel(ts1_sel), .idx(ts_idx + 4'd2 ), .link(f_link), .lane(f_lane),
                   .nfts(ts_nfts), .rate_ts1(ts_rate1), .rate_ts2(ts_rate2),
                   .sym(tsg2_sym), .k(tsg2_k), .noscr(tsg2_noscr));
    ts_gen u_tsg3 (.ts1_sel(ts1_sel), .idx(ts_idx + 4'd3 ), .link(f_link), .lane(f_lane),
                   .nfts(ts_nfts), .rate_ts1(ts_rate1), .rate_ts2(ts_rate2),
                   .sym(tsg3_sym), .k(tsg3_k), .noscr(tsg3_noscr));

    // ---- 发送引擎 (候选计算 + 顺序扰码, 时序块内 blocking 求值) ----
    // 符号动作语义: scr=异或掩码; adv=推进 LFSR; rst=复位 LFSR (优先级最高)
    reg  [15:0] lfsr_c;
    reg  [7:0]  v0, v1, v2, v3;
    reg         k0, k1, k2, k3;
    reg         s0, s1, s2, s3;              // scr 标记
    reg         a0, a1, a2, a3;              // adv 标记
    reg         r0, r1, r2, r3;              // rst 标记
    reg  [7:0]  o0, o1, o2, o3;
    reg  [15:0] m0, m1, m2, m3;
    reg         last_tag;              // 上次消费节拍的 tag (复位 1, 首拍 tag=0)

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            lfsr <= 16'hFFFF; mode_act <= M_EI; ts_idx <= 5'd0; skp_cnt <= 14'd0;
            skp_phase <= 1'b0;
            tx_data <= 32'h0000_0000; tx_charisk <= 4'b0000;
            tx_elec_idle <= 1'b1; tx_compliance <= 1'b0;
            ts_sent <= 1'b0; dl_adv <= 1'b0; last_tag <= 1'b1;
        end else begin
            ts_sent  <= 1'b0;
            dl_adv   <= 1'b0;
            mode_act <= cur_mode;

            // ---- 节拍状态推进 ----
            if (cur_mode == M_EI) begin
                ts_idx <= 5'd0; skp_phase <= 1'b0;
                // 注意: LFSR 不在此复位 -- 自同步扰码相位必须跨状态连续,
                // 复位只由链路上的 COM 符号承担 (Spec 4.2.3)
                skp_cnt <= 14'd0;
            end else if (skp_phase) begin
                skp_phase <= 1'b0;                     // SKP OS = 1 拍
            end else if (skp_cnt >= 14'd1350 &&
                         ((is_ts_cur && ts_idx == 5'd0) ||
                          (cur_mode == M_IDLE && !dl_vld) ||
                          (cur_mode == M_IDLE_TRN))) begin
                skp_phase <= 1'b1;
                skp_cnt   <= 14'd0;
            end else begin
                if (is_ts_cur) begin
                    ts_idx <= (ts_idx >= 5'd12) ? 5'd0 : (ts_idx + 5'd4);
                    if (ts_idx >= 5'd12 && cur_mode == mode) ts_sent <= 1'b1;
                end else begin
                    ts_idx <= 5'd0;
                end
                skp_cnt <= skp_cnt + 14'd4;
            end

            // ---- 符号候选 (blocking) ----
            v0 = 8'h00; v1 = 8'h00; v2 = 8'h00; v3 = 8'h00;
            k0 = 1'b0; k1 = 1'b0; k2 = 1'b0; k3 = 1'b0;
            s0 = 1'b1; s1 = 1'b1; s2 = 1'b1; s3 = 1'b1;
            a0 = 1'b1; a1 = 1'b1; a2 = 1'b1; a3 = 1'b1;
            r0 = 1'b0; r1 = 1'b0; r2 = 1'b0; r3 = 1'b0;
            if (skp_phase) begin
                // COM SKP SKP SKP: COM 复位, SKP 不推进
                v0 = `PCIE_COM; k0 = 1'b1; s0 = 1'b0; a0 = 1'b0; r0 = 1'b1;
                v1 = `PCIE_SKP; k1 = 1'b1; s1 = 1'b0; a1 = 1'b0;
                v2 = `PCIE_SKP; k2 = 1'b1; s2 = 1'b0; a2 = 1'b0;
                v3 = `PCIE_SKP; k3 = 1'b1; s3 = 1'b0; a3 = 1'b0;
            end else if (cur_mode == M_EIOS) begin
                // COM IDL IDL IDL: COM 复位, IDL 推进 (Spec 4.2.3: 非数据 K 码推进不异或)
                v0 = `PCIE_COM; k0 = 1'b1; s0 = 1'b0; a0 = 1'b0; r0 = 1'b1;
                v1 = `PCIE_IDL; k1 = 1'b1; s1 = 1'b0; a1 = 1'b1;
                v2 = `PCIE_IDL; k2 = 1'b1; s2 = 1'b0; a2 = 1'b1;
                v3 = `PCIE_IDL; k3 = 1'b1; s3 = 1'b0; a3 = 1'b1;
            end else if (is_ts_cur) begin
                v0 = tsg0_sym; k0 = tsg0_k; s0 = 1'b0; a0 = 1'b1;
                r0 = tsg0_k & (tsg0_sym == `PCIE_COM);
                v1 = tsg1_sym; k1 = tsg1_k; s1 = 1'b0; a1 = 1'b1;
                r1 = tsg1_k & (tsg1_sym == `PCIE_COM);
                v2 = tsg2_sym; k2 = tsg2_k; s2 = 1'b0; a2 = 1'b1;
                r2 = tsg2_k & (tsg2_sym == `PCIE_COM);
                v3 = tsg3_sym; k3 = tsg3_k; s3 = 1'b0; a3 = 1'b1;
                r3 = tsg3_k & (tsg3_sym == `PCIE_COM);
            end else if (cur_mode == M_IDLE && dl_vld) begin
                // DLL 帧 (DLLP/TLP): K 码不异或, 全部推进 LFSR (Spec 4.2.3)
                v0 = dl_data[ 7: 0]; k0 = dl_k[0]; s0 = !dl_k[0]; a0 = 1'b1;
                v1 = dl_data[15: 8]; k1 = dl_k[1]; s1 = !dl_k[1]; a1 = 1'b1;
                v2 = dl_data[23:16]; k2 = dl_k[2]; s2 = !dl_k[2]; a2 = 1'b1;
                v3 = dl_data[31:24]; k3 = dl_k[3]; s3 = !dl_k[3]; a3 = 1'b1;
            end
            // cur_mode==M_IDLE / M_IDLE_TRN: 保持默认 (扰码 00h)

            // ---- 顺序扰码: 4 符号链 (勘误 E35 语义: 后符号用前符号处理后的 lfsr) ----
            m0 = {lfsr[8],  lfsr[9],  lfsr[10], lfsr[11],
                  lfsr[12], lfsr[13], lfsr[14], lfsr[15]};
            o0 = (s0 && TX_SCRAM) ? (v0 ^ m0) : v0;
            lfsr_c = r0 ? 16'hFFFF : (a0 ? lfsr_adv8(lfsr) : lfsr);
            m1 = {lfsr_c[8],  lfsr_c[9],  lfsr_c[10], lfsr_c[11],
                  lfsr_c[12], lfsr_c[13], lfsr_c[14], lfsr_c[15]};
            o1 = (s1 && TX_SCRAM) ? (v1 ^ m1) : v1;
            lfsr_c = r1 ? 16'hFFFF : (a1 ? lfsr_adv8(lfsr_c) : lfsr_c);
            m2 = {lfsr_c[8],  lfsr_c[9],  lfsr_c[10], lfsr_c[11],
                  lfsr_c[12], lfsr_c[13], lfsr_c[14], lfsr_c[15]};
            o2 = (s2 && TX_SCRAM) ? (v2 ^ m2) : v2;
            lfsr_c = r2 ? 16'hFFFF : (a2 ? lfsr_adv8(lfsr_c) : lfsr_c);
            m3 = {lfsr_c[8],  lfsr_c[9],  lfsr_c[10], lfsr_c[11],
                  lfsr_c[12], lfsr_c[13], lfsr_c[14], lfsr_c[15]};
            o3 = (s3 && TX_SCRAM) ? (v3 ^ m3) : v3;
            lfsr_c = r3 ? 16'hFFFF : (a3 ? lfsr_adv8(lfsr_c) : lfsr_c);

            // ---- DLL 帧消费脉冲 (仅 M_IDLE 允许, M_IDLE_TRN 禁止) ----
            if (cur_mode == M_IDLE && dl_vld && !skp_phase) begin
                dl_adv <= 1'b1;
            end

            // ---- 输出 (线上序 = byte0 先发, byte0 在 [7:0]) ----
            lfsr <= lfsr_c;
            if (cur_mode == M_EI) begin
                tx_data      <= 32'h0000_0000;
                tx_charisk   <= 4'b0000;
                tx_elec_idle <= 1'b1;
            end else begin
                tx_data      <= {o3, o2, o1, o0};
                tx_charisk   <= {k3, k2, k1, k0};
                tx_elec_idle <= 1'b0;
            end
            tx_compliance <= 1'b0;
        end
    end


endmodule
