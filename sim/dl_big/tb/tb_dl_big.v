`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// tb_dl_big.v -- dl_rx 大载荷定向测试 (勘误 E62)
//
// 目的: 验证
//   1) 帧长上限从 64 放宽到 160 -> 能接收 3DW 头 + 128B 载荷的 MemWr (146 字节帧)
//   2) 新增的载荷字节流 pl_* 与线上帧字节逐个一致 (含 END 拍的 pl_last/pl_len)
//   3) 超过 160 字节的帧仍被判非法 (NAK)
//
// 激励: 直接驱动 dl_rx 的 dec_sym_a..d / dec_k_a..d (模拟 frame_dec 寄存器输出)
// plusargs: +SEED=  (无随机, 仅用于日志)
//-----------------------------------------------------------------------------
module tb_dl_big;
`include "dl_crc.vh"
    reg clk = 1'b0;
    always #4 clk = ~clk;                 // 125MHz

    reg rst_n = 1'b0, link_up = 1'b1, in_recovery = 1'b0;
    reg [7:0] dec_a = 8'h00, dec_b = 8'h00, dec_c = 8'h00, dec_d = 8'h00;
    reg       dk_a = 1'b0, dk_b = 1'b0, dk_c = 1'b0, dk_d = 1'b0;

    wire       dllp_ok;   wire [47:0] dllp_field;
    wire       rxc_en;    wire [1:0]  rxc_ch;  wire rxc_has_data;
    wire       ack_req;
    wire [7:0] ack_sa, ack_sb, ack_sc, ack_sd;
    wire       ack_ka, ack_kb, ack_kc, ack_kd, ack_last, ack_tag;
    wire       rx_tlp_vld; wire [11:0] rx_tlp_seq; wire [95:0] rx_tlp_hdr; wire [127:0] rx_tlp_dw;
    wire       rcvd_ack, rcvd_nak; wire [11:0] rcvd_ackd, rcvd_nakd;
    wire       ack_grant, ack_adv;
    // 新增载荷流
    wire       pl_vld; wire [7:0] pl_off; wire [2:0] pl_cnt; wire [31:0] pl_data;
    wire       pl_last; wire [7:0] pl_len;

    reg        dl_adv = 1'b0;
    wire       dl_vld, dl_tag;
    wire [31:0] dl_data; wire [3:0] dl_k;

    dl_rx u_rx (
        .clk(clk), .rst_n(rst_n), .link_up(link_up), .in_recovery(in_recovery),
        .dec_sym_a(dec_a), .dec_k_a(dk_a), .dec_sym_b(dec_b), .dec_k_b(dk_b),
        .dec_sym_c(dec_c), .dec_k_c(dk_c), .dec_sym_d(dec_d), .dec_k_d(dk_d),
        .dllp_ok(dllp_ok), .dllp_field(dllp_field),
        .rxc_en(rxc_en), .rxc_ch(rxc_ch), .rxc_has_data(rxc_has_data),
        .ack_req(ack_req),
        .ack_grant(ack_grant), .ack_adv(ack_adv),
        .ack_sym_a(ack_sa), .ack_k_a(ack_ka), .ack_sym_b(ack_sb), .ack_k_b(ack_kb),
        .ack_sym_c(ack_sc), .ack_k_c(ack_kc), .ack_sym_d(ack_sd), .ack_k_d(ack_kd),
        .ack_last(ack_last), .ack_tag(ack_tag),
        .rx_tlp_vld(rx_tlp_vld), .rx_tlp_seq(rx_tlp_seq),
        .rx_tlp_hdr(rx_tlp_hdr), .rx_tlp_dw(rx_tlp_dw),
        .pl_vld(pl_vld), .pl_off(pl_off), .pl_cnt(pl_cnt), .pl_data(pl_data),
        .pl_last(pl_last), .pl_len(pl_len),
        .ackd_seq(), .nakd_seq(),
        .rcvd_ack(rcvd_ack), .rcvd_ackd(rcvd_ackd),
        .rcvd_nak(rcvd_nak), .rcvd_nakd(rcvd_nakd),
        .stat_tlp_ok(), .stat_tlp_bad(), .stat_dllp_bad()
    );

    dl_top u_mux (
        .clk(clk), .rst_n(rst_n), .link_up(link_up), .in_recovery(in_recovery),
        .dl_vld(dl_vld), .dl_data(dl_data), .dl_k(dl_k), .dl_tag(dl_tag), .dl_adv(dl_adv),
        .fc_req(1'b0),
        .fc_sym_a(8'h00), .fc_k_a(1'b0), .fc_sym_b(8'h00), .fc_k_b(1'b0),
        .fc_sym_c(8'h00), .fc_k_c(1'b0), .fc_sym_d(8'h00), .fc_k_d(1'b0),
        .fc_last(1'b0), .fc_tag(1'b0), .fc_grant(), .fc_adv(),
        .ack_req(ack_req),
        .ack_sym_a(ack_sa), .ack_k_a(ack_ka), .ack_sym_b(ack_sb), .ack_k_b(ack_kb),
        .ack_sym_c(ack_sc), .ack_k_c(ack_kc), .ack_sym_d(ack_sd), .ack_k_d(ack_kd),
        .ack_last(ack_last), .ack_tag(ack_tag),
        .ack_grant(ack_grant), .ack_adv(ack_adv),
        .tlp_req(1'b0),
        .tlp_sym_a(8'h00), .tlp_k_a(1'b0), .tlp_sym_b(8'h00), .tlp_k_b(1'b0),
        .tlp_sym_c(8'h00), .tlp_k_c(1'b0), .tlp_sym_d(8'h00), .tlp_k_d(1'b0),
        .tlp_last(1'b0), .tlp_tag(1'b0), .tlp_grant(), .tlp_adv()
    );

    // ---- 统计 ----
    integer errors = 0, cyc = 0;
    task err; input [255:0] tag;
        begin
            errors = errors + 1;
            $display("tb_dl_big: ERROR #%0d cyc=%0d t=%0t %0s", errors, cyc, $time, tag);
        end
    endtask

    // ---- 帧工作区 ----
    reg [7:0] fb [0:511];
    integer   fn;                       // 帧字节数 (不含 STP/END)
    reg [31:0] crc;
    integer   i;
    reg [11:0] seq;

    // ---- 载荷流收集 ----
    reg [7:0] rxb [0:255];
    integer   rxn = 0, rx_frames = 0, rx_bad_stream = 0;
    integer   exp_n;                    // 当前期望帧长度
    reg       chk_en = 1'b0;

    always @(posedge clk) begin
        if (pl_vld) begin
            for (i = 0; i < pl_cnt; i = i + 1)
                rxb[pl_off + i] = pl_data[i*8 +: 8];
            rxn = pl_off + pl_cnt;
        end
        if (pl_last) begin
            rx_frames = rx_frames + 1;
            if (chk_en) begin
                if (pl_len != exp_n[7:0]) begin
                    err("pl_len"); $display("   new: %0d  ref: %0d", pl_len, exp_n);
                end
                if (rxn != exp_n) begin
                    err("stream length"); $display("   new: %0d  ref: %0d", rxn, exp_n);
                end else begin
                    for (i = 0; i < exp_n; i = i + 1)
                        if (rxb[i] !== fb[i]) begin
                            err("stream byte");
                            $display("   new: [%0d]=%02x  ref: %02x", i, rxb[i], fb[i]);
                            i = exp_n;
                        end
                end
            end
            rxn = 0;
        end
        // 若上一帧没有 pl_last (被 kill), 清收集
        if (rx_tlp_vld && chk_en && rxn != 0 && !pl_last) ;
    end

    // ---- 符号驱动 ----
    reg [8:0] sq [0:4095];
    integer   sqw = 0, sqr = 0;
    task push; input k; input [7:0] s;
        begin sq[sqw & 4095] = {k, s}; sqw = sqw + 1; end
    endtask
    task push_idle; input integer n; integer t;
        begin for (t = 0; t < n; t = t + 1) push(1'b0, 8'h00); end
    endtask

    // 构造 TLP: nbytes = 序号(2) + 头 + 载荷, 之后接 4 字节 LCRC
    task build; input [11:0] s; input integer nbytes; input [7:0] fmt;
        begin
            fn = nbytes + 4;
            fb[0] = {4'h0, s[11:8]};
            fb[1] = s[7:0];
            fb[2] = fmt;
            fb[3] = 8'h00;
            for (i = 4; i < nbytes; i = i + 1) fb[i] = (i * 37 + 11) & 8'hFF;
            crc = 32'hFFFFFFFF;
            for (i = 0; i < nbytes; i = i + 1) crc = crc32_byte(crc, fb[i]);
            crc = ~crc;
            fb[nbytes]   = crc[7:0];   fb[nbytes+1] = crc[15:8];
            fb[nbytes+2] = crc[23:16]; fb[nbytes+3] = crc[31:24];
            exp_n = fn;
        end
    endtask
    task send;                           // STP + 帧 + END (可选)
        input has_end; integer t;
        begin
            push(1'b1, 8'hFB);
            for (t = 0; t < fn; t = t + 1) push(1'b0, fb[t]);
            if (has_end) push(1'b1, 8'hFD);
        end
    endtask

    integer n_ok = 0, n_bad = 0, n_ack = 0, n_nak = 0;
    reg [95:0]  hdr_q; reg [127:0] dw_q; reg [11:0] seq_q;
    reg         vld_seen;

    initial begin
        $display("tb_dl_big: 大载荷定向测试 (帧长上限 160 / 载荷流 pl_*)");
        rst_n = 0; repeat (5) @(posedge clk); rst_n = 1;
        repeat (30) @(posedge clk);       // 等 dl_rx 冲刷完成
        @(posedge clk);

        // ================= 用例 1: 3DW 头 + 128B 载荷 (146 字节帧) =================
        chk_en = 1; seq = 12'h000; n_ok = 0;
        build(seq, 14 + 128, 8'h40);      // MemWr32, DWord 数 = 128/4 = 32
        vld_seen = 0;
        fork
            send(1'b1);
            begin : wait1
                integer w;
                for (w = 0; w < 400; w = w + 1) begin
                    @(posedge clk);
                    if (rx_tlp_vld) begin vld_seen = 1; hdr_q = rx_tlp_hdr; dw_q = rx_tlp_dw; seq_q = rx_tlp_seq; end
                    if (ack_req) ;
                end
            end
        join
        if (!vld_seen) err("case1 no rx_tlp_vld");
        else begin
            if (seq_q !== seq) begin err("case1 seq"); $display("   new:%03x ref:%03x", seq_q, seq); end
            // 头 = 字节 2..13
            if (hdr_q[7:0] !== fb[2] || hdr_q[95:88] !== fb[13]) err("case1 hdr");
            // 载荷前 16 字节 = 字节 14..29
            for (i = 0; i < 16; i = i + 1)
                if (dw_q[i*8 +: 8] !== fb[14+i]) begin
                    err("case1 dw"); $display("   new[%0d]=%02x ref=%02x", i, dw_q[i*8 +: 8], fb[14+i]); i = 16;
                end
            n_ok = n_ok + 1;
        end
        $display("tb_dl_big: case1 (128B 载荷) %s, 流帧数=%0d", (n_ok == 1) ? "OK" : "FAIL", rx_frames);

        // ================= 用例 2: 4B 载荷 (22 字节帧) =================
        @(posedge clk); @(posedge clk);
        push_idle(4);
        chk_en = 1; seq = 12'h001;
        build(seq, 14 + 4, 8'h40);
        vld_seen = 0;
        fork
            send(1'b1);
            begin : wait2
                integer w;
                for (w = 0; w < 200; w = w + 1) begin
                    @(posedge clk);
                    if (rx_tlp_vld) begin vld_seen = 1; seq_q = rx_tlp_seq; end
                end
            end
        join
        if (!vld_seen) err("case2 no rx_tlp_vld");
        else if (seq_q !== seq) err("case2 seq");
        $display("tb_dl_big: case2 (4B 载荷) %s", vld_seen ? "OK" : "FAIL");

        // ================= 用例 3: 超长帧 (200 字节) 应被判非法 =================
        @(posedge clk); @(posedge clk);
        push_idle(4);
        chk_en = 0;
        build(12'h002, 14 + 182, 8'h40);  // 帧 = 196 字节 > 160
        send(1'b1);
        begin : wait3
            integer w;
            for (w = 0; w < 300; w = w + 1) @(posedge clk);
        end
        $display("tb_dl_big: case3 (196B 超长帧) 已发送 (期望 NAK / 不递交)");

        // ================= 汇总 =================
        if (u_rx.stat_tlp_ok !== 16'd2) begin
            err("stat_tlp_ok"); $display("   new=%0d ref=2", u_rx.stat_tlp_ok);
        end
        if (u_rx.stat_tlp_bad !== 16'd1) begin
            err("stat_tlp_bad"); $display("   new=%0d ref=1", u_rx.stat_tlp_bad);
        end
        $display("tb_dl_big: tlp_ok=%0d tlp_bad=%0d 流帧数=%0d", u_rx.stat_tlp_ok, u_rx.stat_tlp_bad, rx_frames);
        if (errors == 0) $display("SIM_RESULT: PASS");
        else             $display("SIM_RESULT: FAIL errors=%0d", errors);
        $finish;
    end

    always @(posedge clk) cyc = cyc + 1;

    // 判决探针
    integer vc = 0;
    always @(posedge clk) begin
        if (u_rx.chk_pend && vc < 20) begin
            vc = vc + 1;
            $display("tb_dl_big: VERDICT t=%0t seq=%03x ok=%b n=%0d xc=%0d xend=%b",
                     $time, u_rx.chk_seq, u_rx.chk_ok, u_rx.n_end, u_rx.xc, u_rx.x_end);
        end
    end

    // 驱动一拍: 从队列取 4 符号
    always @(posedge clk) begin
        if (!u_rx.en) begin
            {dk_d, dec_d, dk_c, dec_c, dk_b, dec_b, dk_a, dec_a} <= 36'd0;
        end else if ((sqw - sqr) >= 4) begin
            {dk_d, dec_d, dk_c, dec_c, dk_b, dec_b, dk_a, dec_a} <=
                {sq[(sqr+3) & 4095], sq[(sqr+2) & 4095], sq[(sqr+1) & 4095], sq[sqr & 4095]};
            sqr = sqr + 4;
        end else begin
            {dk_d, dec_d, dk_c, dec_c, dk_b, dec_b, dk_a, dec_a} <= 36'd0;
            sqr = sqw;
        end
    end
endmodule
