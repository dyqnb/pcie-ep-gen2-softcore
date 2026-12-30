`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// tb_fd_eq.v -- frame_dec 新版 (3 拍流水/全并行) vs 旧版 (串行 do_sym x4)
//               随机符号流逐拍对拍
//
// 激励: TB 内置发送侧扰码器模型 (与 DUT 解扰器自同步), 生成
//   合法流  : 逻辑空闲 / TS1·TS2 (含非法 ID) / SKP 有序集 / EIOS / FTS /
//             DLLP (SDP+6B+END) / TLP (STP+N B+END, 帧内可插 SKP OS)
//   对抗流  : 整拍随机符号 (含多个 COM), 孤立 STP/END/EDB, 随机 K 码
//   链路异常: rx_valid 间隙, 电气空闲 (恢复后以 TS 重新对齐)
// 比较: 旧版输出延迟 1 拍 (新版多一级流水) 后与新版逐拍比较全部输出。
//   有意的两处语义差异, TB 按预期规则折算后比较:
//   1) 有序集内符号: 旧版输出 {00,k=0} (in_dllp 期间的 SKP 例外为 {1c,1}),
//      新版统一输出 {1c,k=1}。dec_sym/dec_k 的预期值 = 旧版该符号在 OS_NONE 态
//      下传 ? 旧版原始输出 : {1c,1} (旧版模型加仅仿真的 fwd_dbg 标志)。
//   2) 旧版 E44 skip 标记会把该拍的 idle_syms / non_idle_sym 强制 0; 新版按
//      自然语义计数。这两根信号仅在 skip 拍屏蔽 (ltssm 只在 Cfg.Idle/Recovery.Idle
//      使用它们, 那里无帧)。
//
// plusarg: +N=<拍数>  +RAW=<0..99 对抗流百分比>  +SEED=<整数>
//-----------------------------------------------------------------------------
`include "pcie_ep_params.vh"
`define C_COM  8'hBC
`define C_SKP  8'h1C
`define C_IDL  8'h7C
`define C_FTS  8'h3C
`define C_SDP  8'h5C
`define C_STP  8'hFB
`define C_END  8'hFD
`define C_EDB  8'hFE

module tb_fd_eq;
    reg clk = 1'b0;
    always #4 clk = ~clk;             // 125MHz (Gen2 档 USRCLK)
    reg rst_n = 1'b0;

    reg        rx_valid = 1'b0;
    reg [31:0] rx_data = 32'd0;
    reg [3:0]  rx_charisk = 4'd0;
    reg        rx_elec_idle = 1'b1;

    parameter RX_DESCRAM = 1;

    // ---- 新版 (DUT) ----
    wire        n_ts_done, n_ts_is_ts1, n_skp_os, n_eios_os, n_sym_idle, n_sym_err, n_non_idle_sym;
    wire [7:0]  n_ts_link, n_ts_lane, n_ts_nfts, n_ts_rate, n_ts_tc;
    wire [2:0]  n_idle_syms;
    wire [7:0]  n_da, n_db, n_dc, n_dd;
    wire        n_ka, n_kb, n_kc, n_kd;
    frame_dec #(.RX_DESCRAM(RX_DESCRAM)) u_new (
        .clk(clk), .rst_n(rst_n), .rx_valid(rx_valid), .rx_data(rx_data),
        .rx_charisk(rx_charisk), .rx_elec_idle(rx_elec_idle),
        .ts_done(n_ts_done), .ts_is_ts1(n_ts_is_ts1), .ts_link(n_ts_link),
        .ts_lane(n_ts_lane), .ts_nfts(n_ts_nfts), .ts_rate(n_ts_rate), .ts_tc(n_ts_tc),
        .skp_os(n_skp_os), .eios_os(n_eios_os), .sym_idle(n_sym_idle), .sym_err(n_sym_err),
        .idle_syms(n_idle_syms), .non_idle_sym(n_non_idle_sym),
        .dec_sym_a(n_da), .dec_k_a(n_ka), .dec_sym_b(n_db), .dec_k_b(n_kb),
        .dec_sym_c(n_dc), .dec_k_c(n_kc), .dec_sym_d(n_dd), .dec_k_d(n_kd));

    // ---- 旧版 (金标准) ----
    wire        r_ts_done, r_ts_is_ts1, r_skp_os, r_eios_os, r_sym_idle, r_sym_err, r_non_idle_sym;
    wire [7:0]  r_ts_link, r_ts_lane, r_ts_nfts, r_ts_rate, r_ts_tc;
    wire [2:0]  r_idle_syms;
    wire [7:0]  r_da, r_db, r_dc, r_dd;
    wire        r_ka, r_kb, r_kc, r_kd;
    wire [3:0]  w_fwd;                     // [仅仿真] 旧版各 lane 符号是否在 OS_NONE 态下传
    frame_dec_seq #(.RX_DESCRAM(RX_DESCRAM)) u_ref (
        .clk(clk), .rst_n(rst_n), .rx_valid(rx_valid), .rx_data(rx_data),
        .rx_charisk(rx_charisk), .rx_elec_idle(rx_elec_idle),
        .ts_done(r_ts_done), .ts_is_ts1(r_ts_is_ts1), .ts_link(r_ts_link),
        .ts_lane(r_ts_lane), .ts_nfts(r_ts_nfts), .ts_rate(r_ts_rate), .ts_tc(r_ts_tc),
        .skp_os(r_skp_os), .eios_os(r_eios_os), .sym_idle(r_sym_idle), .sym_err(r_sym_err),
        .idle_syms(r_idle_syms), .non_idle_sym(r_non_idle_sym),
        .dllp_vld(), .dllp_type(), .dllp_data(),
        .fwd_dbg(w_fwd),
        .dec_sym_a(r_da), .dec_k_a(r_ka), .dec_sym_b(r_db), .dec_k_b(r_kb),
        .dec_sym_c(r_dc), .dec_k_c(r_kc), .dec_sym_d(r_dd), .dec_k_d(r_kd));

    // ==================================================================
    // 随机数: rr(hi) -> R = floor(rand / (hi+1)), 非负
    // ==================================================================
    integer seed = 1, R = 0;
    task rr(input integer hi);
        begin
            R = $random(seed);
            if (R < 0) R = -R;
            R = R % (hi + 1);
        end
    endtask

    // ==================================================================
    // 发送侧扰码器模型 (自同步, 与 DUT 解扰器同规则)
    // ==================================================================
    reg [15:0] txl = 16'hFFFF;
    function [15:0] lfsr_step8;
        input [15:0] v;
        integer i;
        reg [15:0] t;
        begin
            t = v;
            for (i = 0; i < 8; i = i + 1)
                t = {t[14:5], t[4] ^ t[15], t[3] ^ t[15], t[2] ^ t[15], t[1], t[0], t[15]};
            lfsr_step8 = t;
        end
    endfunction

    // 符号队列: bit8 = K 码标志
    reg [8:0]  sq [0:4095];
    integer    sqh = 0, sqt = 0;
    task push(input [8:0] s);
        begin sq[sqt] = s; sqt = sqt + 1; end
    endtask
    // 数据符号 (扰码)
    task put_d(input [7:0] d);
        begin
            push({1'b0, RX_DESCRAM ? (d ^ {txl[8], txl[9], txl[10], txl[11], txl[12], txl[13], txl[14], txl[15]}) : d});
            txl = lfsr_step8(txl);
        end
    endtask
    // TS 有序集内符号: 不扰码 (Spec 4.2.3), 但 LFSR 照常推进
    task put_r(input [7:0] d);
        begin
            push({1'b0, d});
            txl = lfsr_step8(txl);
        end
    endtask
    // K 码符号: COM 复位, SKP 不推进, 其余推进
    task put_k(input [7:0] s);
        begin
            push({1'b1, s});
            if (s == `C_COM)       txl = 16'hFFFF;
            else if (s != `C_SKP)  txl = lfsr_step8(txl);
        end
    endtask

    // ==================================================================
    // 激励 token
    // ==================================================================
    integer i, n, m;
    task tok_idle(input integer cnt);
        begin for (i = 0; i < cnt; i = i + 1) put_d(8'h00); end
    endtask
    task tok_ts;
        reg [7:0] id;
        begin
            put_k(`C_COM);
            put_r(8'h00); put_r(8'h00); rr(255); put_r(R[7:0]);
            rr(3); put_r(R[7:0] << 1);                 // RateId
            rr(3); put_r(R[7:0] << 5);                 // Training Control
            rr(9);
            id = (R < 6) ? `PCIE_TS1_ID : (R < 9) ? `PCIE_TS2_ID : 8'hA5;
            for (i = 0; i < 10; i = i + 1) put_r(id);
        end
    endtask
    task tok_skp;
        begin
            put_k(`C_COM);
            rr(7); n = (R < 7) ? 4 : 1;
            for (i = 0; i < n; i = i + 1) put_k(`C_SKP);
        end
    endtask
    task tok_eios;
        begin put_k(`C_COM); put_k(`C_IDL); rr(3); if (R == 0) put_k(`C_IDL); end
    endtask
    task tok_fts;
        begin put_k(`C_COM); rr(3); n = R + 1; for (i = 0; i < n; i = i + 1) put_k(`C_FTS); end
    endtask
    task tok_dllp;
        begin put_k(`C_SDP); for (i = 0; i < 6; i = i + 1) begin rr(255); put_d(R[7:0]); end put_k(`C_END); end
    endtask
    task tok_tlp;
        begin
            put_k(`C_STP); rr(29); n = R + 6;
            for (i = 0; i < n; i = i + 1) begin
                rr(9);                                    // 10% 帧内插 SKP 有序集 (E44 场景)
                if ((R == 0) && (i > 2) && (i < n - 2)) begin
                    put_k(`C_COM); put_k(`C_SKP); put_k(`C_SKP);
                end
                rr(255); put_d(R[7:0]);
            end
            put_k(`C_END);
        end
    endtask
    // 对抗: 一整拍随机符号 (20% K 码, 集中在常见控制符)
    task tok_raw;
        reg [8:0] s;
        begin
            for (i = 0; i < 4; i = i + 1) begin
                rr(4);
                if (R == 0) begin
                    rr(7);
                    case (R)
                        0: s = {1'b1, `C_COM}; 1: s = {1'b1, `C_SKP}; 2: s = {1'b1, `C_IDL};
                        3: s = {1'b1, `C_FTS}; 4: s = {1'b1, `C_STP}; 5: s = {1'b1, `C_END};
                        6: s = {1'b1, `C_EDB}; default: s = {1'b1, `C_SDP};
                    endcase
                end else begin
                    rr(255); s = {1'b0, R[7:0]};
                end
                if (s[8]) put_k(s[7:0]);
                else      put_d(s[7:0]);                  // 随机数据同样按扰码规则发送
            end
        end
    endtask

    integer nmax = 200000, rawp = 30;
    task fill;
        integer left;
        begin
            if (sqt > 3000) begin                          // 队列压缩
                left = sqt - sqh;
                for (i = 0; i < left; i = i + 1) sq[i] = sq[sqh + i];
                sqh = 0; sqt = left;
            end
            while (sqt - sqh < 8) begin
                rr(99);
                if (R < rawp) tok_raw;
                else begin
                    rr(9);
                    case (R)
                        0, 1, 2: tok_ts;
                        3:      tok_skp;
                        4:      begin rr(6); tok_idle(R + 1); end
                        5:      tok_tlp;
                        6:      tok_dllp;
                        7:      begin tok_idle(1); tok_ts; end
                        8:      begin tok_skp; tok_ts; end
                        default: begin tok_eios; tok_idle(2); tok_ts; end
                    endcase
                    rr(24);
                    if (R == 0) tok_fts;
                end
            end
        end
    endtask

    // ==================================================================
    // 主序列: 逐拍驱动
    // ==================================================================
    integer cyc = 0, errs = 0, run_cyc = 0, gap_cnt = 0;
    integer gap_left = 0, ei_left = 0;
    reg [8:0] s0, s1v, s2v, s3v;
    // 覆盖统计
    integer c_ts1 = 0, c_ts2 = 0, c_eios = 0, c_skp = 0, c_idle_beats = 0,
            c_multi_com = 0, c_skip_beats = 0, ncom = 0;

    initial begin
        if ($value$plusargs("N=%d", nmax))    ;
        if ($value$plusargs("RAW=%d", rawp))  ;
        if ($value$plusargs("SEED=%d", seed)) ;
        $display("tb_fd_eq: N=%0d RAW=%0d%% SEED=%0d RX_DESCRAM=%0d", nmax, rawp, seed, RX_DESCRAM);

        repeat (5) @(posedge clk);
        rst_n <= 1'b1;
        rx_elec_idle <= 1'b0;

        for (cyc = 0; cyc < nmax; cyc = cyc + 1) begin
            @(negedge clk);
            if (ei_left > 0) begin
                ei_left = ei_left - 1;
                rx_elec_idle <= 1'b1; rx_valid <= 1'b0; rx_data <= 32'd0; rx_charisk <= 4'd0;
                if (ei_left == 0) begin
                    rx_elec_idle <= 1'b0;
                    sqh = 0; sqt = 0; txl = 16'hFFFF;      // 链路恢复: 扰码器重新对齐
                    tok_ts; tok_ts; tok_idle(3);
                end
            end else if (gap_left > 0) begin
                gap_left = gap_left - 1;
                rx_valid <= 1'b0; rx_data <= 32'd0; rx_charisk <= 4'd0;
            end else begin
                fill;
                s0 = sq[sqh]; s1v = sq[sqh + 1]; s2v = sq[sqh + 2]; s3v = sq[sqh + 3];
                sqh = sqh + 4;
                rx_data    <= {s3v[7:0], s2v[7:0], s1v[7:0], s0[7:0]};
                rx_charisk <= {s3v[8], s2v[8], s1v[8], s0[8]};
                rx_valid   <= 1'b1;
                rr(499);
                if (R == 1) begin ei_left = 2 + (R + cyc) % 3; end
                else begin rr(199); if (R == 0) begin gap_left = (R + cyc) % 3; gap_cnt = gap_cnt + 1; end end
            end
        end
        repeat (8) @(posedge clk);
        $display("tb_fd_eq: beats=%0d errors=%0d gaps=%0d | cov: ts1_done=%0d ts2_done=%0d eios=%0d skp_os=%0d full_idle_beats=%0d multi_com_beats=%0d skip_beats(masked)=%0d",
                 run_cyc, errs, gap_cnt, c_ts1, c_ts2, c_eios, c_skp, c_idle_beats, c_multi_com, c_skip_beats);
        if (errs == 0) $display("SIM_RESULT: PASS tb_fd_eq");
        else           $display("SIM_RESULT: FAIL tb_fd_eq errors=%0d", errs);
        $finish;
    end

    // ==================================================================
    // 逐拍比较
    // ==================================================================
    // 旧版输出延迟 + skip 屏蔽延迟
    reg        d_ts_done, d_ts_is_ts1, d_skp_os, d_eios_os, d_sym_idle, d_sym_err, d_non_idle_sym;
    reg [7:0]  d_ts_link, d_ts_lane, d_ts_nfts, d_ts_rate, d_ts_tc;
    reg [2:0]  d_idle_syms;
    reg [7:0]  d_da, d_db, d_dc, d_dd;
    reg        d_ka, d_kb, d_kc, d_kd;
    reg        sk_m1 = 1'b0;
    reg        old_v1 = 1'b0;              // 旧版上一沿处理的拍有效 (与延迟后的旧输出对齐)
    // 调试: 原始输入拍延迟 (rb1 与被比较的拍对齐) + 两版 LFSR "处理完该拍后" 的值
    reg [35:0] rb0 = 36'd0, rb1 = 36'd0, rb2 = 36'd0, rb3 = 36'd0, rb4 = 36'd0, rb5 = 36'd0;
    reg [15:0] lref_after = 16'hFFFF;      // 旧版处理完该拍后
    reg [15:0] la = 16'hFFFF, lb = 16'hFFFF;   // 旧版: lb = 处理该拍之前
    reg [15:0] lnew_before = 16'hFFFF;     // 新版: 处理该拍之前
    reg [35:0] rva = 36'd0, rvb = 36'd0;   // 该拍/前一拍输入是否有效 (旧版判定)

    task mm(input [127:0] name);
        begin
            errs = errs + 1;
            if (errs <= 12) begin
                $display("[%0t] MISMATCH cyc=%0d %0s", $time, cyc, name);
                $display("   new: tsd=%b t1=%b {%02h,%02h,%02h,%02h,%02h} skp=%b eios=%b idle=%b err=%b nidl=%b isyms=%0d dec=%02h%02h%02h%02h k=%b",
                    n_ts_done, n_ts_is_ts1, n_ts_link, n_ts_lane, n_ts_nfts, n_ts_rate, n_ts_tc,
                    n_skp_os, n_eios_os, n_sym_idle, n_sym_err, n_non_idle_sym, n_idle_syms,
                    n_dd, n_dc, n_db, n_da, {n_kd, n_kc, n_kb, n_ka});
                $display("   ref: tsd=%b t1=%b {%02h,%02h,%02h,%02h,%02h} skp=%b eios=%b idle=%b err=%b nidl=%b isyms=%0d dec=%02h%02h%02h%02h k=%b (skip_mask=%b)",
                    d_ts_done, d_ts_is_ts1, d_ts_link, d_ts_lane, d_ts_nfts, d_ts_rate, d_ts_tc,
                    d_skp_os, d_eios_os, d_sym_idle, d_sym_err, d_non_idle_sym, d_idle_syms,
                    d_dd, d_dc, d_db, d_da, {d_kd, d_kc, d_kb, d_ka}, sk_m1);
                $display("   dbg: beat  (k/sym a..d) = %b/%02h %b/%02h %b/%02h %b/%02h  valid=%b | lfsr before: ref=%04h new=%04h | after: ref=%04h new=%04h",
                    rb2[35], rb2[7:0], rb2[34], rb2[15:8], rb2[33], rb2[23:16], rb2[32], rb2[31:24], rva,
                    lb, lnew_before, lref_after, u_new.lfsr);
                $display("   dbg: beat-1(k/sym a..d) = %b/%02h %b/%02h %b/%02h %b/%02h  valid=%b",
                    rb3[35], rb3[7:0], rb3[34], rb3[15:8], rb3[33], rb3[23:16], rb3[32], rb3[31:24], rvb);
                $display("   dbg: beat-2(k/sym a..d) = %b/%02h %b/%02h %b/%02h %b/%02h",
                    rb4[35], rb4[7:0], rb4[34], rb4[15:8], rb4[33], rb4[23:16], rb4[32], rb4[31:24]);
                $display("   dbg: beat-3(k/sym a..d) = %b/%02h %b/%02h %b/%02h %b/%02h",
                    rb5[35], rb5[7:0], rb5[34], rb5[15:8], rb5[33], rb5[23:16], rb5[32], rb5[31:24]);
            end
        end
    endtask

    always @(posedge clk) begin
        if (rst_n) begin
            d_ts_done <= r_ts_done; d_ts_is_ts1 <= r_ts_is_ts1; d_skp_os <= r_skp_os;
            d_eios_os <= r_eios_os; d_sym_idle <= r_sym_idle; d_sym_err <= r_sym_err;
            d_non_idle_sym <= r_non_idle_sym; d_ts_link <= r_ts_link; d_ts_lane <= r_ts_lane;
            d_ts_nfts <= r_ts_nfts; d_ts_rate <= r_ts_rate; d_ts_tc <= r_ts_tc;
            d_idle_syms <= r_idle_syms;
            // dec 预期值: 链路无效拍为 0 (两版都清零); 有效拍内 OS_NONE 态下传的符号取
            // 旧版原始 (未做 E44 替换的) 输出 (u_ref.d_a/ka_o 为 do_sym 的 out_sym/out_k),
            // 其余 (有序集内) 为 {1c,1}
            d_da <= old_v1 ? (w_fwd[0] ? u_ref.d_a : 8'h1C) : 8'h00;
            d_ka <= old_v1 ? (w_fwd[0] ? u_ref.ka_o : 1'b1) : 1'b0;
            d_db <= old_v1 ? (w_fwd[1] ? u_ref.d_b : 8'h1C) : 8'h00;
            d_kb <= old_v1 ? (w_fwd[1] ? u_ref.kb_o : 1'b1) : 1'b0;
            d_dc <= old_v1 ? (w_fwd[2] ? u_ref.d_c : 8'h1C) : 8'h00;
            d_kc <= old_v1 ? (w_fwd[2] ? u_ref.kc_o : 1'b1) : 1'b0;
            d_dd <= old_v1 ? (w_fwd[3] ? u_ref.d_d : 8'h1C) : 8'h00;
            d_kd <= old_v1 ? (w_fwd[3] ? u_ref.kd_o : 1'b1) : 1'b0;
            // 旧版 skip 标志 (sk_x) 在处理沿由 do_sym 以 blocking 赋值更新, 与该拍
            // 输出同拍可见 -> 延迟 1 拍后与延迟后的旧输出 (即新版输出) 对齐
            sk_m1 <= |{u_ref.sk_a, u_ref.sk_b, u_ref.sk_c, u_ref.sk_d};
            // 旧版本沿处理的拍是否有效 (其输出在下一拍可见, 与 old_v1 对齐)
            old_v1 <= u_ref.rx_valid_r & ~u_ref.rx_elec_idle_r;
            rb0 <= {rx_charisk, rx_data}; rb1 <= rb0; rb2 <= rb1; rb3 <= rb2; rb4 <= rb3; rb5 <= rb4;
            lref_after <= u_ref.lfsr;          // 沿前值 = 旧版处理完上一拍之后
            la <= u_ref.lfsr; lb <= la;        // lb = 旧版处理被比较拍之前的 lfsr
            lnew_before <= u_new.lfsr;         // 沿前值 = 新版处理被比较拍之前的 lfsr
            rva <= old_v1; rvb <= rva;         // rva/rvb: 被比较拍 / 其前一拍 的有效标志

            if (cyc > 6) begin
                run_cyc = run_cyc + 1;
                if (n_ts_done) begin if (n_ts_is_ts1) c_ts1 = c_ts1 + 1; else c_ts2 = c_ts2 + 1; end
                if (n_eios_os) c_eios = c_eios + 1;
                if (n_skp_os)  c_skp = c_skp + 1;
                if (n_idle_syms == 3'd4) c_idle_beats = c_idle_beats + 1;
                if (sk_m1) c_skip_beats = c_skip_beats + 1;

                if ((lb !== lnew_before) && rva) mm("lfsr_before_beat");   // 两版拍前 LFSR 必须一致
                if (n_ts_done   !== d_ts_done)   mm("ts_done");
                if (n_ts_is_ts1 !== d_ts_is_ts1) mm("ts_is_ts1");
                if (n_ts_link   !== d_ts_link)   mm("ts_link");
                if (n_ts_lane   !== d_ts_lane)   mm("ts_lane");
                if (n_ts_nfts   !== d_ts_nfts)   mm("ts_nfts");
                if (n_ts_rate   !== d_ts_rate)   mm("ts_rate");
                if (n_ts_tc     !== d_ts_tc)     mm("ts_tc");
                if (n_skp_os    !== d_skp_os)    mm("skp_os");
                if (n_eios_os   !== d_eios_os)   mm("eios_os");
                if (n_sym_idle  !== d_sym_idle)  mm("sym_idle");
                if (n_sym_err   !== d_sym_err)   mm("sym_err");
                if ({n_dd, n_dc, n_db, n_da} !== {d_dd, d_dc, d_db, d_da}) mm("dec_sym");
                if ({n_kd, n_kc, n_kb, n_ka} !== {d_kd, d_kc, d_kb, d_ka}) mm("dec_k");
                if (!sk_m1) begin
                    if (n_non_idle_sym !== d_non_idle_sym) mm("non_idle_sym");
                    if (n_idle_syms     !== d_idle_syms)   mm("idle_syms");
                end
            end
        end
    end

    // 覆盖: 本拍激励里 >=2 个 COM
    always @(posedge clk) begin
        if (rst_n && rx_valid) begin
            ncom = 0;
            if (rx_charisk[0] && rx_data[7:0]   == `C_COM) ncom = ncom + 1;
            if (rx_charisk[1] && rx_data[15:8]  == `C_COM) ncom = ncom + 1;
            if (rx_charisk[2] && rx_data[23:16] == `C_COM) ncom = ncom + 1;
            if (rx_charisk[3] && rx_data[31:24] == `C_COM) ncom = ncom + 1;
            if (ncom >= 2) c_multi_com = c_multi_com + 1;
        end
    end

endmodule
