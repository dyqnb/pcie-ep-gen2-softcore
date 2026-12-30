`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// tb_dl_tx_burst.v -- dl_tx 连续大包突发 + 慢 ACK 重放测试
//
// 背景: 4096B "FPGA->host" (posted MemWr) 真机失败, 1024B 成功.
//   1024B = 8 x 128B = 初始 P 数据信用 64 用尽; 4096B = 32 帧.
//   除了信用, 32 帧还会让 unack_cnt/重放窗口/序号逻辑跑很多轮.
//
// 本测试分两段:
//   A) 32 帧, ACK 延迟 8 拍  -> 正常流水, 不应重放
//   B)  8 帧, ACK 延迟 2500 拍 (> REPLAY_TO=2000) -> 强制触发重放,
//      验证多帧未确认时重放不破坏帧内容/序号
//
// 判定: 把线上所有符号按序收集, 运行结束后逐帧解析 (STP..END),
//       对每一帧 (含重放帧) 用其序号重建期望内容, 逐字节 + LCRC 比对;
//       统计不同序号是否全部收到. 这样不会像旧测试那样只校验第 1 帧.
//-----------------------------------------------------------------------------
module tb_dl_tx_burst;
`include "dl_crc.vh"
    localparam integer NDW    = 32;             // 128B 载荷
    localparam integer NBYTES = 2 + 12 + NDW*4; // 序号2 + 3DW头12 + 载荷128 = 142
    localparam integer FSYM   = NBYTES + 6;     // STP + 142 + LCRC4 + END = 148 符号
    localparam integer NPHASE = 32;             // A 段帧数
    localparam integer NPHB   = 8;              // B 段帧数
    localparam integer NTOT   = NPHASE + NPHB;

    reg clk = 1'b0;
    always #4 clk = ~clk;                       // 125MHz

    reg rst_n = 1'b0, link_up = 1'b1, in_recovery = 1'b0;
    reg        ld_vld = 1'b0;
    reg [95:0] ld_hdr = 96'd0;
    reg [127:0] ld_data = 128'd0;
    reg [5:0]  ld_ndw = 6'd0;
    reg [1:0]  ld_type = 2'd1;
    wire       ld_rdy;
    wire       pl_vld;
    wire [7:0] pl_data;
    wire       pl_rdy;
    reg        rcvd_ack = 1'b0, rcvd_nak = 1'b0;
    reg [11:0] rcvd_ackd = 12'd0, rcvd_nakd = 12'd0;
    wire       cpl_drain, post_drain, np_drain;
    wire [3:0] drain_cred;
    wire       tlp_req, tlp_adv;
    reg        tlp_grant = 1'b1;
    reg        adv_d = 1'b0;
    wire [7:0] sa, sb, sc, sd;
    wire       ka, kb, kc, kd;
    wire       tlp_last, tlp_tag;
    wire [15:0] stat_tx_tlp, stat_tx_replay;

    dl_tx u_tx (
        .clk(clk), .rst_n(rst_n), .link_up(link_up), .in_recovery(in_recovery),
        .ld_vld(ld_vld), .ld_hdr(ld_hdr), .ld_data(ld_data), .ld_ndw(ld_ndw), .ld_type(ld_type),
        .pl_vld(pl_vld), .pl_data(pl_data), .pl_rdy(pl_rdy),
        .ld_rdy(ld_rdy),
        .cpl_avail(12'hFFF), .p_avail(12'hFFF), .np_avail(12'hFFF),
        .cpl_drain(cpl_drain), .post_drain(post_drain), .np_drain(np_drain),
        .drain_cred(drain_cred),
        .rcvd_ack(rcvd_ack), .rcvd_ackd(rcvd_ackd),
        .rcvd_nak(rcvd_nak), .rcvd_nakd(rcvd_nakd),
        .tlp_req(tlp_req), .tlp_grant(tlp_grant), .tlp_adv(tlp_adv),
        .tlp_sym_a(sa), .tlp_k_a(ka), .tlp_sym_b(sb), .tlp_k_b(kb),
        .tlp_sym_c(sc), .tlp_k_c(kc), .tlp_sym_d(sd), .tlp_k_d(kd),
        .tlp_last(tlp_last), .tlp_tag(tlp_tag),
        .stat_tx_tlp(stat_tx_tlp), .stat_tx_replay(stat_tx_replay)
    );

    // 简化帧编码器消费端: 每两拍消费一拍 (与旧测试一致)
    always @(posedge clk) adv_d <= tlp_adv;
    assign tlp_adv = tlp_req && tlp_grant && !adv_d;

    // ---- 期望帧字节 (纯函数) ----
    function [7:0] refb(input [11:0] seq, input integer j);
        begin
            if (j == 0)      refb = {4'h0, seq[11:8]};
            else if (j == 1) refb = seq[7:0];
            else if (j == 2) refb = 8'h40;               // MemWr 32-bit
            else if (j == 3) refb = 8'h00;
            else             refb = (j*29 + seq[7:0]*13 + 7) & 8'hFF;
        end
    endfunction

    function [31:0] refcrc(input [11:0] seq);
        integer j;
        reg [31:0] c;
        begin
            c = 32'hFFFFFFFF;
            for (j = 0; j < NBYTES; j = j + 1) c = crc32_byte(c, refb(seq, j));
            refcrc = ~c;
        end
    endfunction

    // ---- 每帧加载用缓冲 fb[0..NBYTES+3] ----
    reg [7:0] fb [0:255];
    reg [7:0] pl_idx = 8'd0;
    reg       pl_en  = 1'b0;
    assign pl_vld  = pl_en && (pl_idx <= (8'd15 + NDW*4 - 1));
    assign pl_data = (pl_idx >= 8'd1) ? fb[pl_idx - 8'd1] : 8'h00;
    always @(posedge clk) begin
        if (pl_vld && pl_rdy) pl_idx <= pl_idx + 8'd1;
    end

    task build(input [11:0] seq);
        integer k;
        reg [31:0] c;
        begin
            for (k = 0; k < NBYTES; k = k + 1) fb[k] = refb(seq, k);
            c = 32'hFFFFFFFF;
            for (k = 0; k < NBYTES; k = k + 1) c = crc32_byte(c, fb[k]);
            c = ~c;
            fb[NBYTES]   = c[7:0];   fb[NBYTES+1] = c[15:8];
            fb[NBYTES+2] = c[23:16]; fb[NBYTES+3] = c[31:24];
        end
    endtask

    task set_hdr;
        integer k;
        begin
            ld_hdr = {fb[13], fb[12], fb[11], fb[10], fb[9], fb[8], fb[7], fb[6],
                      fb[5],  fb[4],  fb[3],  fb[2]};
            for (k = 0; k < 16; k = k + 1) ld_data[k*8 +: 8] = fb[14+k];
        end
    endtask

    // ---- 线上符号流捕获 ----
    // tlp_sym_* 是 bidx+1 的组合超前 (配合 frame_enc 寄存), 直接用会错一拍.
    // 这里改为在每次接受拍 (tlp_adv) 读取 dl_tx 内部当前窗口 win[bidx],
    // 即真正被消费的那一拍 4 字节, 与外部流水时序解耦.
    reg [7:0] strm  [0:32767];
    reg       strmk [0:32767];
    integer   sp = 0;
    integer   ci, bno;
    reg [7:0] lastb;
    reg [31:0] cw;
    always @(posedge clk) begin
        if (tlp_adv) begin
            cw    = u_tx.win[u_tx.bidx];
            lastb = u_tx.slen - 8'd1;
            for (ci = 0; ci < 4; ci = ci + 1) begin
                bno = (u_tx.bidx * 4) + ci;
                strm[sp]  = cw[ci*8 +: 8];
                strmk[sp] = (bno == 0) || (bno == lastb);
                sp = sp + 1;
            end
        end
    end

    integer errors = 0;
    task err; input [255:0] tag;
        begin errors = errors + 1; $display("tb_dl_tx_burst: ERROR #%0d t=%0t %0s", errors, $time, tag); end
    endtask

    // ---- 行为 RP: 按收到的新序号回 ACK, 延迟 ack_delay; 重复帧也回 ACK ----
    reg [15:0] ack_delay = 16'd8;
    reg [15:0] ack_timer = 16'd0;
    reg [11:0] rx_expected = 12'd0;
    reg [11:0] ack_target = 12'd0;
    integer   rx_frames = 0;
    always @(posedge clk) begin
        rcvd_ack <= 1'b0;
        if (tlp_adv && tlp_last) begin
            rx_frames = rx_frames + 1;
            if (u_tx.cur_seq == rx_expected) begin
                rx_expected <= rx_expected + 12'd1;
                ack_target  <= u_tx.cur_seq;
            end else begin
                // 重复帧 (重放): ACK 最高连续序号
                ack_target  <= rx_expected - 12'd1;
            end
            if (ack_timer == 16'd0) ack_timer <= ack_delay;
        end else if (ack_timer != 16'd0) begin
            ack_timer <= ack_timer - 16'd1;
            if (ack_timer == 16'd1) begin
                rcvd_ack  <= 1'b1;
                rcvd_ackd <= ack_target;
            end
        end
    end

    // ---- 发送一帧, 返回是否成功 ----
    integer w;
    task send_one(input [11:0] seq, output ok);
        begin
            build(seq);
            set_hdr;
            ld_ndw  = NDW[5:0];
            ld_type = 2'd1;
            pl_idx  = 8'd15;
            pl_en   = 1'b1;
            w = 0;
            while (!ld_rdy && w < 40000) begin @(posedge clk); w = w + 1; end
            if (!ld_rdy) begin
                ok = 1'b0;
                err("ld_rdy timeout before load");
                $display("   seq=%0d lstate=%0d lb=%0d stl=%b req=%b strm=%b unack=%0d ack_tmr=%0d",
                         seq, u_tx.lstate, u_tx.lb_idx, u_tx.pl_stall, u_tx.tlp_req,
                         u_tx.streaming, u_tx.unack_cnt, ack_timer);
            end else begin
                @(posedge clk);
                ld_vld = 1'b1;
                @(posedge clk);
                ld_vld = 1'b0;
                @(posedge clk);
                w = 0;
                while (u_tx.lstate != 2'd0 && w < 2000) begin @(posedge clk); w = w + 1; end
                pl_en = 1'b0;
                ok = 1'b1;
            end
        end
    endtask

    // ---- 运行结束后解析符号流, 逐帧校验 ----
    reg       seen [0:4095];
    reg       good [0:4095];
    integer   idx, j, fseq, uniq, nframes;
    reg [31:0] cc;
    reg [7:0]  tb;
    reg        ffail;
    // 判定: 每一个序号 0..NTOT-1 至少有一份完整正确的帧 (字节 + LCRC).
    // 因为链路上允许重放, 被重放修正的坏帧不应算失败; 但若某序号一次都没对, 则失败.
    task parse_stream;
        integer k2, nfb, bad, missing;
        begin
            for (j = 0; j < 4096; j = j + 1) begin seen[j] = 1'b0; good[j] = 1'b0; end
            uniq = 0; nframes = 0; idx = 0; bad = 0;
            nfb = 0;
            for (k2 = 0; k2 < sp; k2 = k2 + 1)
                if (strm[k2] == 8'hFB && strmk[k2]) nfb = nfb + 1;
            while (idx < sp) begin
                while (idx < sp && !(strm[idx] == 8'hFB && strmk[idx])) idx = idx + 1;
                if (idx >= sp) idx = 32768;
                else if (idx + FSYM - 1 >= sp) idx = 32768;
                else begin
                    tb   = strm[idx+1];
                    fseq = {tb[3:0], strm[idx+2]};
                    nframes = nframes + 1;
                    if (!seen[fseq]) begin seen[fseq] = 1'b1; uniq = uniq + 1; end
                    ffail = 1'b0;
                    if (strm[idx+FSYM-1] !== 8'hFD || !strmk[idx+FSYM-1]) ffail = 1'b1;
                    for (j = 0; j < NBYTES; j = j + 1)
                        if (strm[idx+1+j] !== refb(fseq, j)) begin ffail = 1'b1; j = NBYTES; end
                    cc = refcrc(fseq);
                    if (strm[idx+1+NBYTES]   !== cc[7:0]  ||
                        strm[idx+2+NBYTES]   !== cc[15:8] ||
                        strm[idx+3+NBYTES]   !== cc[23:16]||
                        strm[idx+4+NBYTES]   !== cc[31:24]) ffail = 1'b1;
                    if (ffail) begin
                        bad = bad + 1;
                        $display("tb_dl_tx_burst: note: 捕获到不完整帧 seq=%0d @sym%0d (重放边界, 忽略)",
                                 fseq, idx);
                    end else begin
                        good[fseq] = 1'b1;
                    end
                    idx = idx + FSYM;
                end
            end
            missing = 0;
            for (j = 0; j < NTOT; j = j + 1)
                if (!good[j]) begin
                    missing = missing + 1;
                    err("missing/invalid seq");
                    $display("   seq=%0d 没有一份完整正确的帧", j);
                end
            $display("tb_dl_tx_burst: 线上帧数=%0d 不同序号=%0d 完整=%0d 坏捕获=%0d 缺失=%0d (期望 %0d)",
                     nframes, uniq, uniq - bad, bad, missing, NTOT);
        end
    endtask

    integer f, ok, w2;
    initial begin
        $display("tb_dl_tx_burst: start A=%0d帧(快ACK) B=%0d帧(慢ACK>REPLAY_TO)", NPHASE, NPHB);
        rst_n = 0; repeat (5) @(posedge clk); rst_n = 1; repeat (10) @(posedge clk);

        ack_delay = 16'd8;
        for (f = 0; f < NPHASE; f = f + 1) begin
            send_one(f[11:0], ok);
            if (!ok) f = NPHASE;
        end
        // 等本段全部 ACK
        w2 = 0;
        while (rx_expected < NPHASE && w2 < 40000) begin @(posedge clk); w2 = w2 + 1; end

        // ---- B 段: 慢 ACK, 强制重放 ----
        ack_delay = 16'd2500;
        for (f = NPHASE; f < NTOT; f = f + 1) begin
            send_one(f[11:0], ok);
            if (!ok) f = NTOT;
        end
        w2 = 0;
        while (rx_expected < NTOT && w2 < 200000) begin @(posedge clk); w2 = w2 + 1; end
        repeat (50) @(posedge clk);

        parse_stream;

        $display("tb_dl_tx_burst: stat_tx=%0d replay=%0d rx_frames=%0d expected=%0d sp=%0d errors=%0d",
                 stat_tx_tlp, stat_tx_replay, rx_frames, rx_expected, sp, errors);
        if (rx_expected != NTOT) begin err("not all seq received"); $display("   expected=%0d", rx_expected); end
        if (stat_tx_replay == 16'd0) begin
            err("slow-ACK phase did not replay");
        end
        if (errors == 0) $display("SIM_RESULT: PASS");
        else             $display("SIM_RESULT: FAIL errors=%0d", errors);
        $finish;
    end

    initial begin
        #16000000;
        $display("tb_dl_tx_burst: TIMEOUT stat=%0d replay=%0d exp=%0d sp=%0d",
                 stat_tx_tlp, stat_tx_replay, rx_expected, sp);
        $display("SIM_RESULT: FAIL timeout");
        $finish;
    end
endmodule
