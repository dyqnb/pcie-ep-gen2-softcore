`timescale 1ns/1ps

//-----------------------------------------------------------------------------
// frame_dec.v -- 接收解帧前端 (可综合, Gen2 4 符号/拍 @USRCLK 62.5/125MHz)
//
// 职责 (P2 范围 = 解扰 + 有序集检测 + TS 字段捕获):
//   1. 解扰 (Spec 4.2.3): COM 复位 LFSR, SKP 不推进, K 码/TS 符号推进不异或,
//      数据异或+推进 (自同步, 与对端发送 LFSR 相位自动对齐)
//   2. 有序集识别: COM 启动 -> SKP/EIOS/FTS/TS 分类 (SKP 有序集后紧跟的 COM
//      必须作为新有序集起点, 不能当作数据处理)
//   3. TS 字段捕获: Link/Lane/N_FTS/RateId/TrainCtrl/ID, ts_done 脉冲输出
//   4. 逻辑空闲判定: 帧外解扰结果非 00h 计为错误 (失步指示)
//
// 实现结构 (勘误 E58 -- 125MHz 时序重构):
//   旧版一拍内串行调用 4 次 do_sym (blocking 级联), 解扰 LFSR 链 / 有序集 FSM /
//   字段捕获互相依赖, 综合 12~19 级 LUT; Gen2 档 (USRCLK 125MHz) 实测 WNS -3.4ns。
//   新版拆成 3 拍流水, 拍内全并行, 所有路径从寄存器出发 (<= ~8 级 LUT):
//     拍0: PIPE 输入寄存 (rx_data_r)
//     拍1: 逐符号类别寄存 (K28.x 识别 + K 码标志 + 原始符号)
//     拍2: 并行处理:
//        - 有序集 FSM: 状态 one-hot, 单符号转移恰为 1 级 LUT, 4 符号扫描链 4 级。
//          对任意符号流 (含一拍内多个 COM) 与旧串行实现逐拍等价。
//        - 解扰: LFSR 推进是 GF(2) 线性 -> "推进 8a 步" 为常量矩阵
//          (mac_lfsr_par.vh)。符号 l 的 LFSR 值 = f(拍首 lfsr, 该符号前的 COM/SKP
//          位置), 一拍只推进一次; COM 复位后的推进值是常量。
//        - 删除旧版 in_dllp 调试 DLLP 捕获 (输出悬空未用) 及 E44 skip 标记:
//          该标记唯一可见效果是 "帧内 SKP 拍" 的 non_idle_sym 由 0 变 1 (K 码在
//          OS_NONE 态本就计 non-idle)。
//        - 有序集内符号改为以 {K1c, k=1} 下传 (旧版为 {00, k=0}, 仅 in_dllp 期间
//          的 SKP 例外): dl_rx 无条件跳过 K1c, 帧内出现有序集不再混入数据字节。
//   旧串行实现保留于 sim/fd_eq/tb/ref/frame_dec_seq.v, 由 tb_fd_eq 随机对拍。
//
// 规则依据: Spec 2.0 4.2.2 / 4.2.3 / 4.2.4 / 4.2.7
//-----------------------------------------------------------------------------
`include "pcie_ep_params.vh"
module frame_dec #(
    parameter RX_DESCRAM = 1          // 0: 对端未扰码, XOR 旁路 (SCRAM_EN=0)
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        rx_valid,
    input  wire [31:0] rx_data,
    input  wire [3:0]  rx_charisk,
    input  wire        rx_elec_idle,

    output reg         ts_done,       // 完成 16 符号 TS 捕获 (1 拍脉冲)
    output reg         ts_is_ts1,
    output reg  [7:0]  ts_link,
    output reg  [7:0]  ts_lane,
    output reg  [7:0]  ts_nfts,
    output reg  [7:0]  ts_rate,
    output reg  [7:0]  ts_tc,
    output reg         skp_os,        // 本拍有符号处于 SKP 有序集态
    output reg         eios_os,       // 本拍识别出 EIOS (COM+IDL)
    output reg         sym_idle,      // 本拍帧外收到逻辑空闲符号 00h
    output reg         sym_err,       // 本拍帧外收到非空闲符号
    output reg  [2:0]  idle_syms,     // 本拍收到的逻辑空闲符号数 (0..4)
    output reg         non_idle_sym,  // 本拍收到非空闲符号 (TS/有序集/帧)
    // 解扰后符号流 (OS_NONE 态符号下传解扰结果; 有序集内符号以 K1c 下传, dl_rx 跳过)
    output reg  [7:0]  dec_sym_a,
    output reg         dec_k_a,
    output reg  [7:0]  dec_sym_b,
    output reg         dec_k_b,
    output reg  [7:0]  dec_sym_c,
    output reg         dec_k_c,
    output reg  [7:0]  dec_sym_d,
    output reg         dec_k_d
);
`include "mac_lfsr_par.vh"

    // ==================================================================
    // 拍0 -> 拍1: PIPE 输入寄存 + 逐符号类别寄存
    // ==================================================================
    reg        rx_valid_r, rx_elec_idle_r;
    reg [31:0] rx_data_r;
    reg [3:0]  rx_charisk_r;
    reg        v1;                    // 拍1 的 4 个符号有效 (rx_valid 且非电气空闲)
    reg [3:0]  c_com, c_skp, c_idl, c_fts;   // 各 lane: K28.5 / K28.0 / K28.3 / K28.1
    reg [3:0]  ks1;                   // 各 lane: K 码标志
    reg [7:0]  s1 [0:3];              // 各 lane: 原始 (未解扰) 符号
    integer    l;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_valid_r <= 1'b0; rx_elec_idle_r <= 1'b1;
            rx_data_r <= 32'd0; rx_charisk_r <= 4'd0;
            v1 <= 1'b0; c_com <= 4'd0; c_skp <= 4'd0; c_idl <= 4'd0; c_fts <= 4'd0;
            ks1 <= 4'd0;
            for (l = 0; l < 4; l = l + 1) s1[l] <= 8'd0;
        end else begin
            rx_valid_r     <= (rx_valid === 1'b1);
            rx_elec_idle_r <= rx_elec_idle;
            rx_data_r      <= rx_data;
            rx_charisk_r   <= rx_charisk;

            v1 <= rx_valid_r & ~rx_elec_idle_r;
            for (l = 0; l < 4; l = l + 1) begin
                ks1[l]   <= rx_charisk_r[l];
                s1[l]    <= rx_data_r[8*l +: 8];
                c_com[l] <= rx_charisk_r[l] & (rx_data_r[8*l +: 8] == `PCIE_COM);
                c_skp[l] <= rx_charisk_r[l] & (rx_data_r[8*l +: 8] == `PCIE_SKP);
                c_idl[l] <= rx_charisk_r[l] & (rx_data_r[8*l +: 8] == `PCIE_IDL);
                c_fts[l] <= rx_charisk_r[l] & (rx_data_r[8*l +: 8] == `PCIE_FTS);
            end
        end
    end

    // ==================================================================
    // 拍2 输入展开 (lane a/b/c/d = 符号流先后顺序)
    // ==================================================================
    wire com_a = c_com[0], com_b = c_com[1], com_c = c_com[2], com_d = c_com[3];
    wire skp_a = c_skp[0], skp_b = c_skp[1], skp_c = c_skp[2], skp_d = c_skp[3];
    wire idl_a = c_idl[0], idl_b = c_idl[1], idl_c = c_idl[2], idl_d = c_idl[3];
    wire fts_a = c_fts[0], fts_b = c_fts[1], fts_c = c_fts[2], fts_d = c_fts[3];
    wire  k_a = ks1[0],      k_b = ks1[1],      k_c = ks1[2],      k_d = ks1[3];
    wire [7:0] s_a = s1[0],  s_b = s1[1],      s_c = s1[2],      s_d = s1[3];
    // 非有序集控制符 (数据 / STP / END 等其它 K 码): PEND 态下归为 TS
    wire oth_a = ~com_a & ~skp_a & ~idl_a & ~fts_a;
    wire oth_b = ~com_b & ~skp_b & ~idl_b & ~fts_b;
    wire oth_c = ~com_c & ~skp_c & ~idl_c & ~fts_c;
    wire oth_d = ~com_d & ~skp_d & ~idl_d & ~fts_d;

    // ==================================================================
    // 有序集 FSM: one-hot 状态 + 4 级扫描链
    //   状态: NONE(帧/空闲符号下传) PEND(COM 后待分类) SKP EIO FTS TS
    //   单符号转移 (cur = 该符号处理前状态):
    //     COM         -> PEND
    //     PEND        -> SKP / EIO / FTS / TS (按符号类别)
    //     SKP/EIO/FTS -> 同类则保持, 否则退出到 NONE (该符号按 NONE 处理)
    //     TS          -> 保持到 os_idx=15 (该符号仍按 TS 处理), 或遇 COM
    //   n?_x = lane x 处理后的次态; lane b/c/d 的 cur 即前一 lane 的次态
    // ==================================================================
    reg st_none, st_pend, st_skp, st_eio, st_fts, st_ts;
    reg [4:0] os_idx;

    // 入口 TS 态在 lane x 处到 os_idx=15 (该符号前无 COM); 每拍至多一个 lane 命中
    wire te_a = st_ts & (os_idx == 5'd15);
    wire te_b = st_ts & (os_idx == 5'd14) & ~com_a;
    wire te_c = st_ts & (os_idx == 5'd13) & ~(com_a | com_b);
    wire te_d = st_ts & (os_idx == 5'd12) & ~(com_a | com_b | com_c);
    wire te_any = te_a | te_b | te_c | te_d;

    wire np_a = com_a;
    wire ns_a = (st_pend | st_skp) & skp_a;
    wire ne_a = (st_pend | st_eio) & idl_a;
    wire nf_a = (st_pend | st_fts) & fts_a;
    wire nt_a = (st_pend & oth_a) | (st_ts & ~com_a & ~te_a);

    wire np_b = com_b;
    wire ns_b = (np_a | ns_a) & skp_b;
    wire ne_b = (np_a | ne_a) & idl_b;
    wire nf_b = (np_a | nf_a) & fts_b;
    wire nt_b = (np_a & oth_b) | (nt_a & ~com_b & ~te_b);

    wire np_c = com_c;
    wire ns_c = (np_b | ns_b) & skp_c;
    wire ne_c = (np_b | ne_b) & idl_c;
    wire nf_c = (np_b | nf_b) & fts_c;
    wire nt_c = (np_b & oth_c) | (nt_b & ~com_c & ~te_c);

    wire np_d = com_d;
    wire ns_d = (np_c | ns_c) & skp_d;
    wire ne_d = (np_c | ne_c) & idl_d;
    wire nf_d = (np_c | nf_c) & fts_d;
    wire nt_d = (np_c & oth_d) | (nt_c & ~com_d & ~te_d);

    // 该符号按 OS_NONE 分支处理 (下传 dl_rx): 次态为 NONE 且当前不是 TS
    //  (TS 在 os_idx=15 后也进 NONE, 但那个符号本身仍按 TS 处理)
    wire in_none_a = ~(np_a | ns_a | ne_a | nf_a | nt_a) & ~st_ts;
    wire in_none_b = ~(np_b | ns_b | ne_b | nf_b | nt_b) & ~nt_a;
    wire in_none_c = ~(np_c | ns_c | ne_c | nf_c | nt_c) & ~nt_b;
    wire in_none_d = ~(np_d | ns_d | ne_d | nf_d | nt_d) & ~nt_c;

    // ==================================================================
    // 解扰: 各 lane 的 LFSR 异或字节
    //   推进符号 = 非 COM 非 SKP。符号前的 LFSR 值:
    //     无 COM 在前: 拍首 lfsr 推进 (8 x 该符号前推进符号数) 步 -> lfsr_xa
    //     有 COM 在前: 复位态 FFFF 推进 (8 x 最近 COM 之后的推进符号数) 步 -> 常量
    // ==================================================================
    reg [15:0] lfsr;
    wire adv_a = ~com_a & ~skp_a, adv_b = ~com_b & ~skp_b,
          adv_c = ~com_c & ~skp_c, adv_d = ~com_d & ~skp_d;
    wire [1:0] ab_c = {1'b0, adv_a} + {1'b0, adv_b};
    wire [1:0] ab_d = {1'b0, adv_a} + {1'b0, adv_b} + {1'b0, adv_c};
    wire [7:0] lx0 = lfsr_x0(lfsr), lx1 = lfsr_x1(lfsr),
            lx2 = lfsr_x2(lfsr), lx3 = lfsr_x3(lfsr);
    wire [7:0] x_a = lx0;
    wire [7:0] x_b = com_a ? LFSR_KX0 : (adv_a ? lx1 : lx0);
    wire [7:0] x_c = (com_a | com_b) ? (com_b ? LFSR_KX0 : (adv_b ? LFSR_KX1 : LFSR_KX0))
                  : (ab_c == 2'd2 ? lx2 : ab_c == 2'd1 ? lx1 : lx0);
    wire [7:0] x_d = (com_a | com_b | com_c)
                  ? (com_c ? LFSR_KX0
                           : com_b ? (adv_c ? LFSR_KX1 : LFSR_KX0)
                                   : ((adv_b & adv_c) ? LFSR_KX2
                                      : (adv_b | adv_c) ? LFSR_KX1 : LFSR_KX0))
                  : (ab_d == 2'd3 ? lx3 : ab_d == 2'd2 ? lx2 : ab_d == 2'd1 ? lx1 : lx0);
    // 解扰结果: K 码不异或 (有序集内符号由 in_none 屏蔽, 不下传)
    wire [7:0] d_a = RX_DESCRAM ? (s_a ^ (k_a ? 8'd0 : x_a)) : s_a;
    wire [7:0] d_b = RX_DESCRAM ? (s_b ^ (k_b ? 8'd0 : x_b)) : s_b;
    wire [7:0] d_c = RX_DESCRAM ? (s_c ^ (k_c ? 8'd0 : x_c)) : s_c;
    wire [7:0] d_d = RX_DESCRAM ? (s_d ^ (k_d ? 8'd0 : x_d)) : s_d;

    // 拍末 LFSR: 有 COM -> 复位态推进 (最后一个 COM 之后的推进符号数);
    //            无 COM -> 整拍推进符号数 0..4
    wire       any_com = com_a | com_b | com_c | com_d;
    // (最后一个 COM 在 lane d 时其后无符号, 推进数 0)
    wire [1:0] adv_cm  = com_d ? 2'd0
                           : com_c ? {1'b0, adv_d}
                           : com_b ? ({1'b0, adv_c} + {1'b0, adv_d})
                           : com_a ? ({1'b0, adv_b} + {1'b0, adv_c} + {1'b0, adv_d}) : 2'd0;
    wire [2:0] adv_all = {2'd0, adv_a} + {2'd0, adv_b} + {2'd0, adv_c} + {2'd0, adv_d};
    reg [15:0] lfsr_n;
    always @(*) begin
        if (any_com) begin
            case (adv_cm)
                2'd0:    lfsr_n = LFSR_K16_0;
                2'd1:    lfsr_n = LFSR_K16_1;
                2'd2:    lfsr_n = LFSR_K16_2;
                default: lfsr_n = LFSR_K16_3;
            endcase
        end else begin
            case (adv_all)
                3'd0:    lfsr_n = lfsr;
                3'd1:    lfsr_n = lfsr_adv1(lfsr);
                3'd2:    lfsr_n = lfsr_adv2(lfsr);
                3'd3:    lfsr_n = lfsr_adv3(lfsr);
                default: lfsr_n = lfsr_adv4(lfsr);
            endcase
        end
    end

    // ==================================================================
    // TS 字段捕获: 各 lane 处于 TS 态时的 os_idx
    //   入口 PEND / 本拍 COM 之后的 TS: idx = 分类符 (序号 1) 之后的符号序号
    //   入口 TS 态延续: idx = os_idx + lane 序号
    // ==================================================================
    wire pend_b2 = st_pend | com_a | com_b;
    wire pend_b3 = st_pend | com_a | com_b | com_c;
    wire [4:0] idx_b = st_pend ? 5'd2 : (os_idx + 5'd1);
    wire [4:0] idx_c = pend_b2 ? ((com_a & ~com_b) ? 5'd2 : 5'd3) : (os_idx + 5'd2);
    wire [4:0] idx_d = pend_b3 ? ((com_b & ~com_c) ? 5'd2 : (com_a & ~com_b & ~com_c) ? 5'd3 : 5'd4)
                               : (os_idx + 5'd3);
    // 各 lane "处于 TS 态且 idx==k" (k=2 Link, 3 N_FTS, 4 RateId, 5 TrainCtrl)
    wire c2_a = st_ts & (os_idx == 5'd2),  c3_a = st_ts & (os_idx == 5'd3),
          c4_a = st_ts & (os_idx == 5'd4),  c5_a = st_ts & (os_idx == 5'd5);
    wire c2_b = nt_a & (idx_b == 5'd2),    c3_b = nt_a & (idx_b == 5'd3),
          c4_b = nt_a & (idx_b == 5'd4),    c5_b = nt_a & (idx_b == 5'd5);
    wire c2_c = nt_b & (idx_c == 5'd2),    c3_c = nt_b & (idx_c == 5'd3),
          c4_c = nt_b & (idx_c == 5'd4),    c5_c = nt_b & (idx_c == 5'd5);
    wire c2_d = nt_c & (idx_d == 5'd2),    c3_d = nt_c & (idx_d == 5'd3),
          c4_d = nt_c & (idx_d == 5'd4),    c5_d = nt_c & (idx_d == 5'd5);

    // ==================================================================
    // 帧外符号分类 / 有序集脉冲
    // ==================================================================
    wire idle_a = in_none_a & ~k_a & (d_a == 8'd0), idle_b = in_none_b & ~k_b & (d_b == 8'd0),
          idle_c = in_none_c & ~k_c & (d_c == 8'd0), idle_d = in_none_d & ~k_d & (d_d == 8'd0);
    wire nid_a = in_none_a & (k_a | (d_a != 8'd0)), nid_b = in_none_b & (k_b | (d_b != 8'd0)),
          nid_c = in_none_c & (k_c | (d_c != 8'd0)), nid_d = in_none_d & (k_d | (d_d != 8'd0));
    // PEND 态分类符 (非 SKP) / TS 态符号 / EIO·FTS 态的同类符号 -> non-idle
    wire os_nid = (st_pend & (idl_a | fts_a | oth_a)) | (st_ts & ~com_a) | (st_eio & idl_a) | (st_fts & fts_a)
                | (np_a & (idl_b | fts_b | oth_b)) | (nt_a & ~com_b) | (ne_a & idl_b) | (nf_a & fts_b)
                | (np_b & (idl_c | fts_c | oth_c)) | (nt_b & ~com_c) | (ne_b & idl_c) | (nf_b & fts_c)
                | (np_c & (idl_d | fts_d | oth_d)) | (nt_c & ~com_d) | (ne_c & idl_d) | (nf_c & fts_d);
    wire eios_hit = (st_pend & idl_a) | (np_a & idl_b) | (np_b & idl_c) | (np_c & idl_d);
    // skp_os 与旧版一致: 仅 "已处于 SKP 态" 的 SKP 符号置位 (分类符本身不计)
    wire skp_hit  = (st_skp & skp_a) | (ns_a & skp_b) | (ns_b & skp_c) | (ns_c & skp_d);
    // os_idx=15 符号的 TS ID (每拍至多一个 lane 命中 te_*)
    wire [7:0] te_sym = te_a ? s_a : te_b ? s_b : te_c ? s_c : s_d;
    wire       te_ok  = te_any & ((te_sym == `PCIE_TS1_ID) | (te_sym == `PCIE_TS2_ID));

    // ==================================================================
    // 拍2 时序
    // ==================================================================
    reg [7:0] f_link, f_lane, f_nfts, f_rate, f_tc, f_id;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st_none <= 1'b1; st_pend <= 1'b0; st_skp <= 1'b0;
            st_eio <= 1'b0; st_fts <= 1'b0; st_ts <= 1'b0;
            os_idx <= 5'd0; lfsr <= 16'hFFFF;
            f_link <= 8'h00; f_lane <= 8'h00; f_nfts <= 8'h00;
            f_rate <= 8'h00; f_tc <= 8'h00; f_id <= 8'h00;
            ts_done <= 1'b0; ts_is_ts1 <= 1'b0;
            ts_link <= 8'h00; ts_lane <= 8'h00; ts_nfts <= 8'h00;
            ts_rate <= 8'h00; ts_tc <= 8'h00;
            skp_os <= 1'b0; eios_os <= 1'b0;
            sym_idle <= 1'b0; sym_err <= 1'b0;
            idle_syms <= 3'd0; non_idle_sym <= 1'b0;
            dec_sym_a <= 8'h00; dec_k_a <= 1'b0;
            dec_sym_b <= 8'h00; dec_k_b <= 1'b0;
            dec_sym_c <= 8'h00; dec_k_c <= 1'b0;
            dec_sym_d <= 8'h00; dec_k_d <= 1'b0;
        end else begin
            ts_done <= 1'b0; skp_os <= 1'b0; eios_os <= 1'b0;
            sym_idle <= 1'b0; sym_err <= 1'b0;
            idle_syms <= 3'd0; non_idle_sym <= 1'b0;

            if (!v1) begin
                // 链路无效: 丢弃进行中的有序集状态 (LFSR 保留, COM 会重新同步)
                st_none <= 1'b1; st_pend <= 1'b0; st_skp <= 1'b0;
                st_eio <= 1'b0; st_fts <= 1'b0; st_ts <= 1'b0;
                dec_sym_a <= 8'h00; dec_k_a <= 1'b0;
                dec_sym_b <= 8'h00; dec_k_b <= 1'b0;
                dec_sym_c <= 8'h00; dec_k_c <= 1'b0;
                dec_sym_d <= 8'h00; dec_k_d <= 1'b0;
            end else begin
                // ---- FSM 次态 (lane d 的次态) 与 os_idx ----
                st_none <= ~(np_d | ns_d | ne_d | nf_d | nt_d);
                st_pend <= np_d; st_skp <= ns_d; st_eio <= ne_d; st_fts <= nf_d; st_ts <= nt_d;
                if (nt_d) os_idx <= np_c ? 5'd2 : (idx_d + 5'd1);

                // ---- LFSR 一拍推进一次 ----
                lfsr <= lfsr_n;

                // ---- TS 字段捕获 (同拍多个 lane 写同一字段时后者优先) ----
                if (st_pend & oth_a) f_link <= s_a;
                if (np_a & oth_b)     f_link <= s_b;
                if (np_b & oth_c)     f_link <= s_c;
                if (np_c & oth_d)     f_link <= s_d;
                if (c2_a) f_lane <= s_a;  if (c2_b) f_lane <= s_b;
                if (c2_c) f_lane <= s_c;  if (c2_d) f_lane <= s_d;
                if (c3_a) f_nfts <= s_a;  if (c3_b) f_nfts <= s_b;
                if (c3_c) f_nfts <= s_c;  if (c3_d) f_nfts <= s_d;
                if (c4_a) f_rate <= s_a;  if (c4_b) f_rate <= s_b;
                if (c4_c) f_rate <= s_c;  if (c4_d) f_rate <= s_d;
                if (c5_a) f_tc   <= s_a;  if (c5_b) f_tc   <= s_b;
                if (c5_c) f_tc   <= s_c;  if (c5_d) f_tc   <= s_d;
                // TS 结束: 取已寄存的 f_* (本 TS 字段)。同拍后续 lane 若有新 TS 的
                // 捕获, 在非阻塞语义下不影响本次输出
                if (te_any) f_id <= te_sym;
                ts_done <= te_ok;
                if (te_ok) begin
                    ts_is_ts1 <= (te_sym == `PCIE_TS1_ID);
                    ts_link <= f_link; ts_lane <= f_lane; ts_nfts <= f_nfts;
                    ts_rate <= f_rate; ts_tc   <= f_tc;
                end

                // ---- 有序集 / 空闲分类脉冲 ----
                eios_os      <= eios_hit;
                skp_os       <= skp_hit;
                non_idle_sym <= os_nid | nid_a | nid_b | nid_c | nid_d;
                sym_idle     <= idle_a | idle_b | idle_c | idle_d;
                sym_err      <= nid_a | nid_b | nid_c | nid_d;
                idle_syms    <= {2'd0, idle_a} + {2'd0, idle_b} + {2'd0, idle_c} + {2'd0, idle_d};

                // ---- 下传 dl_rx ----
                // OS_NONE 态符号: 解扰结果; 有序集内符号 (COM/SKP/IDL/FTS/TS): 以 K1c 下传。
                // dl_rx 在所有状态跳过 K1c, 因而包间 (正常) 与包内 (异常) 的有序集对
                // 帧定界/CRC 完全透明。旧版把这类符号输出为 {00,k=0}, 帧内出现有序集时
                // 会被当作数据字节 0x00 混入帧 (TLP -> LCRC 错 -> NAK)
                dec_sym_a <= in_none_a ? d_a : `PCIE_SKP;  dec_k_a <= in_none_a ? k_a : 1'b1;
                dec_sym_b <= in_none_b ? d_b : `PCIE_SKP;  dec_k_b <= in_none_b ? k_b : 1'b1;
                dec_sym_c <= in_none_c ? d_c : `PCIE_SKP;  dec_k_c <= in_none_c ? k_c : 1'b1;
                dec_sym_d <= in_none_d ? d_d : `PCIE_SKP;  dec_k_d <= in_none_d ? k_d : 1'b1;
            end
        end
    end

endmodule
