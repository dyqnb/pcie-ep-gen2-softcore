`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// tb_dl_tx_big.v -- dl_tx 大载荷发送定向测试 (勘误 E63)
//
// 验证:
//   1) ld_ndw 扩到 6bit (0..32) 后, dl_tx 能组出 3DW 头 + 128B 载荷的 MemWr
//      (帧 = 12 + 128 + 4 = 144 字节; 帧内字节数 len_data = 143, total_b = 148)
//   2) E64 契约: ndw>4 时载荷全部由字节流 pl_* 提供 (ld_data 不用)
//   3) 线上符号序列: STP + 帧字节 + LCRC + END, K 码位置正确, LCRC = ~crc32
//   4) 重放: 回一个 NAK 后内容必须逐字节一致
//-----------------------------------------------------------------------------
module tb_dl_tx_big;
`include "dl_crc.vh"
    localparam integer NDW    = 32;        // 载荷 DW 数 (128 字节)
    localparam integer NBYTES = 2 + 12 + NDW*4; // 序号2 + 3DW头12 + 载荷128 = 142

    reg clk = 1'b0;
    always #4 clk = ~clk;                  // 125MHz

    reg rst_n = 1'b0, link_up = 1'b1, in_recovery = 1'b0;
    reg        ld_vld = 1'b0;
    reg [95:0] ld_hdr = 96'd0;
    reg [127:0] ld_data = 128'd0;
    reg [5:0]  ld_ndw = 6'd0;
    reg        ld_type = 1'b1;
    wire       ld_rdy;
    wire       pl_vld;
    wire [7:0] pl_data;
    wire       pl_rdy;
    reg        rcvd_ack = 1'b0, rcvd_nak = 1'b0;
    reg [11:0] rcvd_ackd = 12'd0, rcvd_nakd = 12'd0;
    wire       cpl_drain, post_drain;
    wire       tlp_req, tlp_adv;
    reg        tlp_grant = 1'b1;
    reg        adv_d = 1'b0;
    wire [7:0] sa, sb, sc, sd;
    wire       ka, kb, kc, kd;
    wire       tlp_last, tlp_tag;
    wire [15:0] stat_tx_tlp, stat_tx_replay;
    wire [7:0]  data_l_dbg;

    dl_tx u_tx (
        .clk(clk), .rst_n(rst_n), .link_up(link_up), .in_recovery(in_recovery),
        .ld_vld(ld_vld), .ld_hdr(ld_hdr), .ld_data(ld_data), .ld_ndw(ld_ndw), .ld_type(ld_type),
        .pl_vld(pl_vld), .pl_data(pl_data), .pl_rdy(pl_rdy),
        .ld_rdy(ld_rdy),
        .cpl_avail(12'hFFF), .p_avail(12'hFFF),
        .cpl_drain(cpl_drain), .post_drain(post_drain),
        .rcvd_ack(rcvd_ack), .rcvd_ackd(rcvd_ackd),
        .rcvd_nak(rcvd_nak), .rcvd_nakd(rcvd_nakd),
        .tlp_req(tlp_req), .tlp_grant(tlp_grant), .tlp_adv(tlp_adv),
        .tlp_sym_a(sa), .tlp_k_a(ka), .tlp_sym_b(sb), .tlp_k_b(kb),
        .tlp_sym_c(sc), .tlp_k_c(kc), .tlp_sym_d(sd), .tlp_k_d(kd),
        .tlp_last(tlp_last), .tlp_tag(tlp_tag),
        .stat_tx_tlp(stat_tx_tlp), .stat_tx_replay(stat_tx_replay)
    );

    // 消费脉冲: dl_top 在 tlp_adv 时消费一拍
    always @(posedge clk) adv_d <= tlp_adv;
    assign tlp_adv = tlp_req && tlp_grant && !adv_d;   // 简化: 一直给 grant, 每拍消费

    integer errors = 0;
    task err; input [255:0] tag;
        begin
            errors = errors + 1;
            $display("tb_dl_tx_big: ERROR #%0d t=%0t %0s", errors, $time, tag);
        end
    endtask

    // ---- 期望帧 ----
    reg [7:0] fb [0:255];
    reg  [7:0] pl_idx = 8'd0;            // 下一个待送符号号 j
    reg        pl_en  = 1'b0;            // 本帧是否需要流
    assign pl_vld  = pl_en && (pl_idx <= (15 + NDW*4 - 1));
    assign pl_data = (pl_idx >= 8'd1) ? fb[pl_idx - 8'd1] : 8'h00;
    always @(posedge clk) begin
        if (pl_vld && pl_rdy) pl_idx <= pl_idx + 8'd1;
    end
    integer   fn;                        // 帧字节数 (含 LCRC, 不含 STP/END)
    integer   i;
    reg [31:0] crc;

    // ---- 收集线上帧 ----
    reg [7:0] cap [0:255];
    reg       capk [0:255];
    integer   cn = 0, nframes = 0;
    reg       in_frame = 1'b0;
    reg       cap_on = 1'b0;
    reg       mismatch_seen = 1'b0;

    reg [7:0] psa, psb, psc, psd; reg pka, pkb, pkc, pkd;
    always @(posedge clk) begin
        psa <= sa; psb <= sb; psc <= sc; psd <= sd;
        pka <= ka; pkb <= kb; pkc <= kc; pkd <= kd;
        if (tlp_adv && nframes == 1 && cn < 12)
            $display("tb_dl_tx_big: CAP2 cn=%0d bidx=%0d last=%b rply=%b sym=%02x win1=%08x",
                     cn, u_tx.bidx, tlp_last, u_tx.replaying, psa, u_tx.win[1]);
        if (tlp_adv) begin
            if (!in_frame) begin
                if (psa == 8'hFB && pka) begin    // 等 STP 起帧
                    in_frame = 1; cn = 0;
                end
            end
            if (in_frame) begin
                cap[cn]  = psa; capk[cn] = pka; cn = cn + 1;
                cap[cn]  = psb; capk[cn] = pkb; cn = cn + 1;
                cap[cn]  = psc; capk[cn] = pkc; cn = cn + 1;
                cap[cn]  = psd; capk[cn] = pkd; cn = cn + 1;
                if (tlp_last) begin
                    in_frame = 0;
                    nframes = nframes + 1;
                    if (cn - 2 != fn) begin
                        err("frame length"); $display("   new: %0d  ref: %0d", cn-2, fn);
                    end else begin
                        for (i = 0; i < fn; i = i + 1)
                            if (cap[1+i] !== fb[i]) begin
                                err("frame byte"); $display("   new[%0d]=%02x ref=%02x", i, cap[1+i], fb[i]);
                                i = fn;
                            end
                    end
                    $display("tb_dl_tx_big: 帧 #%0d 长度=%0d 字节", nframes, cn-2);
                    cn = 0;
                end
            end
        end
    end

    // ---- 构造帧 ----
    task build; input [11:0] seq;
        begin
            fn = NBYTES + 4;
            fb[0] = {4'h0, seq[11:8]};
            fb[1] = seq[7:0];
            fb[2] = 8'h40;                       // MemWr 32-bit
            fb[3] = 8'h00;
            for (i = 4; i < NBYTES; i = i + 1) fb[i] = (i*29 + 7) & 8'hFF;
            crc = 32'hFFFFFFFF;
            for (i = 0; i < NBYTES; i = i + 1) crc = crc32_byte(crc, fb[i]);
            crc = ~crc;
            fb[NBYTES]   = crc[7:0];   fb[NBYTES+1] = crc[15:8];
            fb[NBYTES+2] = crc[23:16]; fb[NBYTES+3] = crc[31:24];
        end
    endtask

    // ld_hdr = 帧字节 2..13 (大端打包, 与 tl_cfg 一致)
    task set_hdr;
        begin
            ld_hdr = {fb[13], fb[12], fb[11], fb[10], fb[9], fb[8], fb[7], fb[6],
                      fb[5],  fb[4],  fb[3],  fb[2]};
            // 前 4DW 载荷 = 帧字节 14..29 (Little-Endian)
            for (i = 0; i < 16; i = i + 1) ld_data[i*8 +: 8] = fb[14+i];
        end
    endtask

    integer si;
    task send_frame; input [11:0] seq;
        begin
            build(seq);
            set_hdr;
            ld_ndw  = NDW[5:0];
            ld_type = 1'b1;
            pl_idx  = 8'd15;              // 载荷第 0 字节 (ndw>4 全走流)
            pl_en   = 1'b1;
            @(posedge clk);
            // 等 ld_rdy 再给 ld_vld
            while (!ld_rdy) @(posedge clk);
            ld_vld = 1'b1; @(posedge clk); ld_vld = 1'b0;
            // 载荷流由 pl_idx 计数器自动供给 (见上方 assign)
        end
    endtask

    initial begin
        $display("tb_dl_tx_big: 大载荷发送测试 (3DW 头 + %0d B 载荷, 帧 %0d 字节)", NDW*4, NBYTES+4);
        rst_n = 0; repeat (5) @(posedge clk); rst_n = 1;
        repeat (10) @(posedge clk);

        // ---- 用例 1: 正常发送 ----
        send_frame(12'h000);   // 首帧序号由 dl_tx 的 nxt_seq 决定 (从 0 起)
        // 等发完
        while (nframes == 0) @(posedge clk);
        repeat (4) @(posedge clk);
        $display("tb_dl_tx_big: REPMEM[0..2]=%08x %08x %08x win[0..2]=%08x %08x %08x",
                 u_tx.rep_mem[0], u_tx.rep_mem[1], u_tx.rep_mem[2],
                 u_tx.win[0], u_tx.win[1], u_tx.win[2]);
        if (stat_tx_tlp != 16'd1) begin
            err("stat_tx_tlp"); $display("   new:%0d ref:1", stat_tx_tlp);
        end

        // ---- 用例 2: NAK 重放, 内容必须一致 ----
        @(posedge clk); @(posedge clk);
        rcvd_nak = 1'b1; rcvd_nakd = 12'hFFF;    // NAK(-1) -> 重放 seq=0
        @(posedge clk); rcvd_nak = 1'b0;
        begin : wait_replay
            integer w;
            for (w = 0; w < 4000; w = w + 1) begin
                @(posedge clk);
                if (nframes >= 2) w = 4000;
            end
        end
        if (nframes < 2) err("no replay frame");
        else $display("tb_dl_tx_big: 重放帧已收到 (共 %0d 帧)", nframes);

        // ---- 用例 3: ACK 后释放 ----
        rcvd_ack = 1'b1; rcvd_ackd = 12'h000;
        @(posedge clk); rcvd_ack = 1'b0;
        repeat (20) @(posedge clk);

        $display("tb_dl_tx_big: 发送帧数=%0d 重放次数=%0d", stat_tx_tlp, stat_tx_replay);
        if (errors == 0) $display("SIM_RESULT: PASS");
        else             $display("SIM_RESULT: FAIL errors=%0d", errors);
        $finish;
    end

    // 重放窗口装载探针
    integer wc = 0;
    always @(posedge clk) begin
        if (u_tx.wst == 1'b1 && wc < 14) begin
            wc = wc + 1;
            $display("tb_dl_tx_big: WLD t=%0t warm=%b wk=%0d rm_ra=%0d rm_rd=%08x base=%0d",
                     $time, u_tx.wld_warm, u_tx.wk, u_tx.rm_ra, u_tx.rm_rd, u_tx.wld_base);
        end
    end

    // j=28..33 附近探针
    always @(posedge clk) begin
        if (u_tx.lstate == 2'd1 && u_tx.lb_idx >= 8'd28 && u_tx.lb_idx <= 8'd33)
            $display("tb_dl_tx_big: J31 t=%0t lb=%0d need=%b pvld=%b prdy=%b pdata=%02x bcur=%02x len=%0d",
                     $time, u_tx.lb_idx, u_tx.need_pl, pl_vld, pl_rdy, pl_data, u_tx.b_cur, u_tx.len_data);
    end

    // 周期探针
    integer pc = 0;
    always @(posedge clk) begin
        pc = pc + 1;
        if (pc < 900 && (pc % 20 == 0))
            $display("tb_dl_tx_big: DBG cyc=%0d lstate=%0d lb_idx=%0d stl=%b plr=%b pidx=%0d req=%b adv=%b strm=%b frames=%0d",
                     pc, u_tx.lstate, u_tx.lb_idx, u_tx.pl_stall, pl_rdy, pl_idx, tlp_req, tlp_adv,
                     u_tx.streaming, nframes);
    end

    // 超时保护
    initial begin
        #200000;
        $display("tb_dl_tx_big: TIMEOUT (frames=%0d)", nframes);
        $display("SIM_RESULT: FAIL timeout");
        $finish;
    end

endmodule
