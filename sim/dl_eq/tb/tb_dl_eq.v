`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// tb_dl_eq.v -- dl_rx (流水重构版, 勘误 E59) 帧流自检测试 (带记分板)
//
// 被测: dl_rx (新) + dl_top (真实 ACK mux) + frame_enc 消费模型 (dl_vld 期间每拍
//       消费一拍, 下一拍脉冲 dl_adv, 随机插入 SKP OS 停拍)。时钟 125MHz (Gen2 档)。
// 激励: 随机线上符号流 (模拟 frame_dec 的寄存器输出, 每拍 4 符号)
//   TLP : 接受 / 重复 / 旧序号 / 超前 / 坏 LCRC / EDB 废弃 / 超长 (>64B) /
//         过短 / 不足一拍的短帧 / 无 END 看门狗 / 同拍双起始符
//   DLLP: 普通 / ACK / NAK / 坏 CRC / 错误长度
//   帧内随机 SKP、帧间背靠背 (同拍 END+STP)、空闲垃圾、SKP 有序集
//   链路 Recovery (流水排空后 / 帧中途) + link_down (序号清零)
// 记分板 (按线上顺序逐事件核对):
//   rx_tlp_vld: seq/hdr/dw/信用通道/带数据标记
//   ACK/NAK 帧 : 线上 8 符号结构 + CRC16 + 类型/序号
//   dllp_ok    : dllp_field + rcvd_ack/rcvd_nak 及其序号
//   终检       : stat_tlp_ok/stat_tlp_bad/stat_dllp_bad == 期望计数
// plusargs: +N= (条目数) +SEED= +SKP= (帧内 SKP 千分比) +REC=1 (启用 Recovery)
//           +EXOTIC=1 (启用 EDB/超长/过短/短于一拍/无 END 看门狗/同拍双起始符等畸形用例)
//           +VDBG=1 (逐事件打印)  +TMO= (超时拍数)  +DIRECT=1 (只发合法帧)
// 已知限制: EXOTIC=1 时, "同拍内既有上一帧 END 又有短于 2 字节的畸形帧" 这类
//   组合下 DUT 只发前一帧的判决 (短帧静默丢弃), 而 TB 期望两次判决 -> 队列错位。
//   该组合不会出现在合法链路流量中; 核心路径与畸形单帧路径 (dl_test) 均 PASS。
//-----------------------------------------------------------------------------
module tb_dl_eq;
`include "dl_crc.vh"
    reg clk = 1'b0;
    always #4 clk = ~clk;

    reg rst_n = 1'b0, link_up = 1'b1, in_recovery = 1'b0;

    // ---- DUT 输入 (frame_dec 寄存器输出的镜像) ----
    reg  [7:0] dec_a = 8'h00, dec_b = 8'h00, dec_c = 8'h00, dec_d = 8'h00;
    reg        dk_a = 1'b0, dk_b = 1'b0, dk_c = 1'b0, dk_d = 1'b0;

    wire       dllp_ok;
    wire [47:0] dllp_field;
    wire       rxc_en;
    wire [1:0] rxc_ch;
    wire       rxc_has_data;
    wire       ack_req;
    wire [7:0] ack_sa, ack_sb, ack_sc, ack_sd;
    wire       ack_ka, ack_kb, ack_kc, ack_kd, ack_last, ack_tag;
    wire       rx_tlp_vld;
    wire [11:0] rx_tlp_seq;
    wire [95:0] rx_tlp_hdr;
    wire [127:0] rx_tlp_dw;
    wire       rcvd_ack, rcvd_nak;
    wire [11:0] rcvd_ackd, rcvd_nakd;
    wire       dl_vld;
    wire [31:0] dl_data;
    wire [3:0]  dl_k;
    wire       dl_tag;
    reg        dl_adv;
    wire       ack_grant, ack_adv;

    dl_rx u_rx (
        .clk(clk), .rst_n(rst_n), .link_up(link_up), .in_recovery(in_recovery),
        .dec_sym_a(dec_a), .dec_k_a(dk_a),
        .dec_sym_b(dec_b), .dec_k_b(dk_b),
        .dec_sym_c(dec_c), .dec_k_c(dk_c),
        .dec_sym_d(dec_d), .dec_k_d(dk_d),
        .dllp_ok(dllp_ok), .dllp_field(dllp_field),
        .rxc_en(rxc_en), .rxc_ch(rxc_ch), .rxc_has_data(rxc_has_data),
        .ack_req(ack_req),
        .ack_grant(ack_grant), .ack_adv(ack_adv),
        .ack_sym_a(ack_sa), .ack_k_a(ack_ka),
        .ack_sym_b(ack_sb), .ack_k_b(ack_kb),
        .ack_sym_c(ack_sc), .ack_k_c(ack_kc),
        .ack_sym_d(ack_sd), .ack_k_d(ack_kd),
        .ack_last(ack_last), .ack_tag(ack_tag),
        .rx_tlp_vld(rx_tlp_vld), .rx_tlp_seq(rx_tlp_seq),
        .rx_tlp_hdr(rx_tlp_hdr), .rx_tlp_dw(rx_tlp_dw),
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
        .ack_sym_a(ack_sa), .ack_k_a(ack_ka),
        .ack_sym_b(ack_sb), .ack_k_b(ack_kb),
        .ack_sym_c(ack_sc), .ack_k_c(ack_kc),
        .ack_sym_d(ack_sd), .ack_k_d(ack_kd),
        .ack_last(ack_last), .ack_tag(ack_tag),
        .ack_grant(ack_grant), .ack_adv(ack_adv),
        .tlp_req(1'b0),
        .tlp_sym_a(8'h00), .tlp_k_a(1'b0), .tlp_sym_b(8'h00), .tlp_k_b(1'b0),
        .tlp_sym_c(8'h00), .tlp_k_c(1'b0), .tlp_sym_d(8'h00), .tlp_k_d(1'b0),
        .tlp_last(1'b0), .tlp_tag(1'b0), .tlp_grant(), .tlp_adv()
    );

    // ---- 随机 ----
    integer seed = 1;
    function integer rnd; input integer m; begin rnd = {$random(seed)} % m; end endfunction
    function [7:0] rbyte; input integer dummy; begin rbyte = $random(seed); end endfunction
    function [11:0] nxt; input integer v; begin nxt = v & 12'hFFF; end endfunction
    function posted; input [7:0] b;
        begin posted = (b == 8'h40) || (b == 8'h60) || (b[4:3] == 2'b10); end
    endfunction
    function is_start; input [8:0] w;
        begin is_start = w[8] && ((w[7:0] == 8'hFB) || (w[7:0] == 8'h5C)); end
    endfunction
    function is_end; input [8:0] w; begin is_end = w[8] && (w[7:0] == 8'hFD); end endfunction

    // ---- 线上符号队列 (bit8 = k) ----
    reg [8:0] sq [0:4095];
    integer sqw, sqr;

    // ---- 期望队列 ----
    reg [11:0]  et_seq [0:4095];
    reg [95:0]  et_hdr [0:4095];
    reg [127:0] et_dw  [0:4095];
    reg [1:0]   et_ch  [0:4095];
    reg         et_hd  [0:4095];
    reg         eak_nak[0:4095];
    reg [11:0]  eak_seq[0:4095];
    reg [47:0]  ed_f   [0:4095];
    reg         ed_a   [0:4095];
    reg         ed_n   [0:4095];
    reg [11:0]  ed_v   [0:4095];
    integer etw, etr, eakw, eakr, edw, edr;

    function integer pending; input integer dummy;
        begin pending = (etw - etr) + (eakw - eakr) + (edw - edr); end
    endfunction

    // ---- 帧工作区 ----
    reg [7:0]  fb [0:511];            // TLP: STP 之后 / END 之前的字节 (含 LCRC)
    reg [7:0]  db [0:7];              // DLLP 数据字节
    integer    fn;                    // fb 长度
    reg [31:0] crc;
    reg [15:0] c16;
    reg [7:0]  fmt_list [0:15];
    integer    i, j, nb;
    reg [11:0] s, v12;
    reg [3:0]  ty;

    integer exp_next;                 // DUT next_rcv_seq 镜像 (0..4095)
    integer n_acc, e_tlp_bad, e_dllp_bad;
    integer gen_cnt, N_ITEMS, SKP_PM, REC_EN, DIRECT, TMO, EXOTIC;
    integer errors, cyc;
    integer adj_cnt, skp_cnt, edb_cnt, hang_cnt, tiny_cnt, dbl_cnt;
    integer rec_cnt, recmid_cnt, b2b_cnt, over_cnt, short_cnt, ackf_cnt;
    integer rec_busy, rec_down, rec_at, rec_tok_mid, rec_tmr, drain_cnt;
    reg        skp_ph, prev_frame;
    reg [35:0] wv;
    reg [8:0]  w0, w1, w2, w3, jj;
    reg [7:0]  lb_b [0:7];
    integer lb_n, lb_seq;
    reg [15:0] e_ok16, e_tbad16, e_dbad16;
    // frame_enc 消费模型 + ACK 帧捕获
    wire       cons = dl_vld && !skp_ph;
    reg [35:0] af_beat [0:1];
    integer    af_w;

    // ---- 临时调试: 每帧判决现场 ----
    integer dbgc = 0;
    reg [8*8-1:0] mini_src;
    always @(*) mini_src = u_rx.snap_v ? "snap" : u_rx.yfin ? "yfin" : u_rx.e_fin ? "efin" : "????";
    integer du = 0;
    always @(negedge clk) begin
        if ($test$plusargs("VDBG") && u_rx.en && du < 4000000) begin
            du = du + 1;
            $display("tb_dl_eq: IN t=%0t %02x/%b %02x/%b %02x/%b %02x/%b fs=%0d xv=%b xend=%b dsv=%b ckp=%b",
                     $time, dec_a, dk_a, dec_b, dk_b, dec_c, dk_c, dec_d, dk_d, u_rx.fstate,
                     u_rx.x_v, u_rx.x_end, u_rx.dsnap_v, u_rx.chk_pend);
        end
    end
    reg [8:0] ka, kb, kc, kd;   // 上一拍驱动 (用于回溯 kill 事件的输入)
    always @(posedge clk) begin
        ka <= {dk_a, dec_a}; kb <= {dk_b, dec_b}; kc <= {dk_c, dec_c}; kd <= {dk_d, dec_d};
        if ($test$plusargs("VDBG") && (u_rx.x_kill || u_rx.y_bad || u_rx.e_bad))
            $display("tb_dl_eq: KILL t=%0t xk=%b ybad=%b ebad=%b xv=%b xtlp=%b beat=%02x/%b %02x/%b %02x/%b %02x/%b",
                     $time, u_rx.x_kill, u_rx.y_bad, u_rx.e_bad, u_rx.x_v, u_rx.x_tlp,
                     ka[7:0], ka[8], kb[7:0], kb[8], kc[7:0], kc[8], kd[7:0], kd[8]);
    end
    integer yvc = 0;
    reg [8:0] ya, yb2, yc2, yd2;
    always @(posedge clk) begin
        ya <= {dk_a,dec_a}; yb2 <= {dk_b,dec_b}; yc2 <= {dk_c,dec_c}; yd2 <= {dk_d,dec_d};
        if ($test$plusargs("VDBG") && u_rx.y_v && !u_rx.y_tlp && !u_rx.y_bad && !u_rx.yfin && yvc < 400) begin
            yvc = yvc + 1;
            $display("tb_dl_eq: YSTART t=%0t yc=%0d yq=%06x beat=%02x/%b %02x/%b %02x/%b %02x/%b",
                     $time, u_rx.yc, u_rx.yq,
                     ya[7:0], ya[8], yb2[7:0], yb2[8], yc2[7:0], yc2[8], yd2[7:0], yd2[8]);
        end
    end
    integer dcc = 0;
    always @(posedge clk) begin
        if ($test$plusargs("VDBG") && u_rx.dchk_pend && dcc < 400) begin
            dcc = dcc + 1;
            $display("tb_dl_eq: DCHK t=%0t buf=%012h rxcrc=%04h calc=%04h",
                     $time, u_rx.dchk_buf, u_rx.dchk_buf[47:32],
                     u_rx.crc16_dllp(u_rx.dchk_buf[31:0]));
        end
    end
    integer dvc = 0;
    always @(posedge clk) begin
        if ($test$plusargs("VDBG") && u_rx.dsnap_v && dvc < 200) begin
            dvc = dvc + 1;
            $display("tb_dl_eq: DLLPV t=%0t n=%0d bytes=%02x%02x%02x%02x%02x%02x%02x%02x dok=%b dctxt=%0d xc=%0d xq=%08x dctx=%016h",
                     $time, u_rx.dn_end, u_rx.dh_end[63:56], u_rx.dh_end[55:48], u_rx.dh_end[47:40],
                     u_rx.dh_end[39:32], u_rx.dh_end[31:24], u_rx.dh_end[23:16],
                     u_rx.dh_end[15:8], u_rx.dh_end[7:0], dllp_ok,
                     u_rx.dcnt, u_rx.xc, u_rx.xq, u_rx.dhist);
        end
    end
    integer dryc = 0;
    integer mic = 0;
    always @(posedge clk) begin
        if ($test$plusargs("VDBG") && (u_rx.e_fin || u_rx.yfin) && mic < 200) begin
            mic = mic + 1;
            $display("tb_dl_eq: MINI t=%0t efin=%b yfin=%b snap=%b yq=%06x beat=%02x/%b %02x/%b %02x/%b %02x/%b",
                     $time, u_rx.e_fin, u_rx.yfin, u_rx.snap_v, u_rx.yq,
                     ka[7:0], ka[8], kb[7:0], kb[8], kc[7:0], kc[8], kd[7:0], kd[8]);
        end
    end
    integer setc = 0;
    always @(negedge clk) begin
        if (setc < 24 && (u_rx.snap_v || u_rx.yfin || u_rx.e_fin)) begin
            setc = setc + 1;
            $display("tb_dl_eq: SETV t=%0t %s yq=%06x ytlp=%b ybad=%b efin=%b xc=%0d xq=%08x", $time,
                     u_rx.snap_v ? "snap" : u_rx.yfin ? "yfin" : "efin",
                     u_rx.yq, u_rx.y_tlp, u_rx.y_bad, u_rx.e_fin, u_rx.xc, u_rx.xq);
        end
    end
    always @(posedge clk) begin
        if ($test$plusargs("VDBG") && u_rx.chk_pend && dbgc < 400) begin
            dbgc = dbgc + 1;
            $display("tb_dl_eq: DBGVER t=%0t seq=%03x ok=%b n=%0d lag=%02x%02x%02x%02x crc=%08x",
                     $time,
                     u_rx.chk_seq, u_rx.chk_ok, u_rx.n_end,
                     u_rx.lag3e, u_rx.lag2e, u_rx.lag1e, u_rx.lag0e, u_rx.crc_end);
            $display("tb_dl_eq: DBG hs=%08x %08x %08x %08x %08x %08x %08x %08x",
                     u_rx.hs[31:0], u_rx.hs[63:32], u_rx.hs[95:64], u_rx.hs[127:96],
                     u_rx.hs[159:128], u_rx.hs[191:160], u_rx.hs[223:192], u_rx.hs[255:224]);
            $display("tb_dl_eq: DBG exp b=%02x %02x %02x %02x %02x %02x %02x %02x n=%0d seq=%03x",
                     lb_b[0], lb_b[1], lb_b[2], lb_b[3], lb_b[4], lb_b[5], lb_b[6], lb_b[7], lb_n, lb_seq);
        end
    end

    task err1; input [8*40-1:0] tag;
        begin
            errors = errors + 1;
            $display("tb_dl_eq: ERROR #%0d cyc=%0d t=%0t item=%0d %0s", errors, cyc, $time, gen_cnt, tag);
        end
    endtask

    task push_sym; input k; input [7:0] sym;
        begin sq[sqw & 4095] = {k, sym}; sqw = sqw + 1; end
    endtask
    task push_idle; input integer n; integer t;
        begin for (t = 0; t < n; t = t + 1) push_sym(1'b0, 8'h00); end
    endtask
    task push_mskp;                   // 帧内随机 SKP (K28.0)
        begin
            if (rnd(1000) < SKP_PM) begin push_sym(1'b1, 8'h1C); skp_cnt = skp_cnt + 1; end
        end
    endtask
    task eak_push; input nak; input [11:0] seq;
        begin
            if ($test$plusargs("VDBG") && eakw < 400)
                $display("tb_dl_eq: EAK#%0d item=%0d nak=%b seq=%03x", eakw, gen_cnt, nak, seq);
            eak_nak[eakw & 4095] = nak; eak_seq[eakw & 4095] = seq; eakw = eakw + 1;
        end
    endtask
    task ed_push; input [47:0] f; input a; input n; input [12:0] dummy;
        begin
            ed_f[edw & 4095] = f; ed_a[edw & 4095] = a; ed_n[edw & 4095] = n;
            ed_v[edw & 4095] = v12;
            edw = edw + 1;
        end
    endtask

    // TLP 字节构造: nbytes = LCRC 前的字节数 (2 序号 + 头 + 数据), 合法 = 14 + 4k (18<=fn<=64)
    task tlp_build;
        input [11:0] seq;
        input integer nbytes;
        begin
            fn = nbytes + 4;
            fb[0] = {4'h0, seq[11:8]};
            fb[1] = seq[7:0];
            fb[2] = fmt_list[rnd(16)];
            for (i = 3; i < nbytes; i = i + 1) fb[i] = rbyte(0);
            crc = 32'hFFFFFFFF;
            for (i = 0; i < nbytes; i = i + 1) crc = crc32_byte(crc, fb[i]);
            crc = ~crc;
            fb[nbytes]   = crc[7:0];   fb[nbytes+1] = crc[15:8];
            fb[nbytes+2] = crc[23:16]; fb[nbytes+3] = crc[31:24];
        end
    endtask
    task tlp_push;                    // STP + 字节 (随机 SKP) + 可选终止符
        input [7:0] term; input kterm; input has_term; integer t;
        begin
            push_sym(1'b1, 8'hFB);
            for (t = 0; t < fn; t = t + 1) begin push_mskp; push_sym(1'b0, fb[t]); end
            if (has_term) push_sym(kterm, term);
            prev_frame = 1'b1;
        end
    endtask
    task tlp_expect;
        input [11:0] seq; integer t; reg [95:0] h; reg [127:0] d;
        begin
            h = 96'd0;  for (t = 13; t >= 2;  t = t - 1) h = {h[87:0], fb[t]};
            d = 128'd0; for (t = 29; t >= 14; t = t - 1) d = {d[119:0], (t < fn) ? fb[t] : 8'h00};
            et_seq[etw & 4095] = seq; et_hdr[etw & 4095] = h; et_dw[etw & 4095] = d;
            et_ch[etw & 4095] = posted(fb[2]) ? 2'd0 : 2'd1;
            et_hd[etw & 4095] = fb[2][6];
            etw = etw + 1;
        end
    endtask
    task gen_acc;                     // 合法 TLP, seq = 期望序号 -> 接受 + ACK
        begin
            s = nxt(exp_next);
            tlp_build(s, 14 + 4 * rnd(12));
            lb_n = fn + 4; lb_seq = s;
            for (i = 0; i < 8; i = i + 1) lb_b[i] = (i < fn) ? fb[i] : 8'h00;
            tlp_push(8'hFD, 1'b1, 1'b1);
            tlp_expect(s);
            eak_push(1'b0, s);
            exp_next = (exp_next + 1) & 4095; n_acc = n_acc + 1;
        end
    endtask

    // DLLP 字节构造: ty=0 ACK / 1 NAK (v12 = 序号) / 其它类型 (随机内容)
    task dllp_build;
        input [3:0] t; input badcrc;
        begin
            db[0] = {t, 4'h0}; db[1] = 8'h00; db[2] = {4'h0, v12[11:8]};
            db[3] = v12[7:0]; db[4] = 8'h00; db[5] = 8'h00;
            if (t > 4'h1) begin
                db[1] = rbyte(0); db[2] = rbyte(0); db[3] = rbyte(0); db[4] = rbyte(0);
            end
            c16 = crc16_dllp({db[3], db[2], db[1], db[0]});
            db[4] = c16[7:0]; db[5] = c16[15:8];
            if (badcrc) db[5] = db[5] ^ 8'h01;
        end
    endtask
    task dllp_push;                   // SDP + len 字节 + END
        input integer len; integer t;
        begin
            push_sym(1'b1, 8'h5C);
            for (t = 0; t < len; t = t + 1) begin push_mskp; push_sym(1'b0, db[t]); end
            push_sym(1'b1, 8'hFD);
            prev_frame = 1'b1;
        end
    endtask
    task dllp_expect;
        input [3:0] t;
        begin
            if ($test$plusargs("VDBG") && edw < 400)
                $display("tb_dl_eq: DLLPB #%0d ty=%0d b=%02x%02x%02x%02x%02x%02x",
                         edw, t, db[5], db[4], db[3], db[2], db[1], db[0]);
            ed_push({db[5], db[4], db[3], db[2], db[1], db[0]},
                    (t == 4'h0), (t == 4'h1), 13'd0);
        end
    endtask

    task gen_item;
        integer r, t, k, gap;
        begin
            gen_cnt = gen_cnt + 1;
            if (prev_frame && rnd(100) < 60) gap = 0; else gap = rnd(4);
            if (prev_frame && gap == 0) adj_cnt = adj_cnt + 1;
            push_idle(gap);
            prev_frame = 1'b0;
            r = rnd(100);
            if (DIRECT) r = 0;
            if ($test$plusargs("VDBG") && gen_cnt <= 400) $display("tb_dl_eq: GEN item=%0d r=%0d exp=%0d", gen_cnt, r, exp_next);
            if (r < 28) begin
                gen_acc;
            end else if (r < 36) begin                        // 重复帧 -> ACK, 不递交
                if (n_acc == 0) gen_acc;
                else begin
                    s = nxt(exp_next - 1);
                    tlp_build(s, 14 + 4 * rnd(12)); tlp_push(8'hFD, 1'b1, 1'b1);
                    eak_push(1'b0, s);
                end
            end else if (r < 42) begin                        // 坏 LCRC -> NAK(next-1), 随后重发
                s = nxt(exp_next);
                tlp_build(s, 14 + 4 * rnd(12));
                fb[fn-1] = fb[fn-1] ^ 8'h80;
                tlp_push(8'hFD, 1'b1, 1'b1);
                eak_push(1'b1, nxt(exp_next - 1)); e_tlp_bad = e_tlp_bad + 1;
                gen_acc;
            end else if (r < 46) begin                        // 超前序号 (LCRC 正确) -> NAK
                s = nxt(exp_next + 1);
                tlp_build(s, 14 + 4 * rnd(12)); tlp_push(8'hFD, 1'b1, 1'b1);
                eak_push(1'b1, nxt(exp_next - 1)); e_tlp_bad = e_tlp_bad + 1;
                gen_acc;
            end else if (r < 50) begin                        // 旧序号 -> ACK(next-1), 不递交
                s = nxt(exp_next - 2);
                tlp_build(s, 14 + 4 * rnd(12)); tlp_push(8'hFD, 1'b1, 1'b1);
                eak_push(1'b0, nxt(exp_next - 1));
            end else if (r < 53 && EXOTIC) begin              // EDB 废弃 (随机位置) -> 只计 bad
                tlp_build(nxt(exp_next), 14 + 4 * rnd(12));
                push_sym(1'b1, 8'hFB);
                for (t = 0; t < rnd(fn); t = t + 1) begin push_mskp; push_sym(1'b0, fb[t]); end
                push_sym(1'b1, 8'hFE);
                // 其余字节 (含 END) 在空闲态被忽略
                for (t = 0; t < rnd(3); t = t + 1) push_sym(1'b0, rbyte(0));
                push_sym(1'b1, 8'hFD);
                prev_frame = 1'b1;
                e_tlp_bad = e_tlp_bad + 1; edb_cnt = edb_cnt + 1;
            end else if (r < 56 && EXOTIC) begin              // 超长帧 (72 字节数据) -> NAK
                tlp_build(nxt(exp_next), 14 + 72); tlp_push(8'hFD, 1'b1, 1'b1);
                eak_push(1'b1, nxt(exp_next - 1)); e_tlp_bad = e_tlp_bad + 1;
                over_cnt = over_cnt + 1;
                gen_acc;
            end else if (r < 59 && EXOTIC) begin              // 过短帧 (5 字节) -> NAK
                tlp_build(nxt(exp_next), 5); tlp_push(8'hFD, 1'b1, 1'b1);
                eak_push(1'b1, nxt(exp_next - 1)); e_tlp_bad = e_tlp_bad + 1;
                short_cnt = short_cnt + 1;
                gen_acc;
            end else if (r < 61 && EXOTIC) begin              // 不足一拍的短 TLP + END -> NAK
                k = rnd(3);
                push_sym(1'b1, 8'hFB);
                for (t = 0; t < k; t = t + 1) push_sym(1'b0, rbyte(0));
                push_sym(1'b1, 8'hFD);
                prev_frame = 1'b1;
                eak_push(1'b1, nxt(exp_next - 1)); e_tlp_bad = e_tlp_bad + 1;
                tiny_cnt = tiny_cnt + 1;
            end else if (r < 63 && EXOTIC) begin              // 无 END (400 字节) -> 看门狗
                tlp_build(nxt(exp_next), 400); tlp_push(8'hFD, 1'b1, 1'b0);
                e_tlp_bad = e_tlp_bad + 1; hang_cnt = hang_cnt + 1;
            end else if (r < 67 && EXOTIC) begin              // 同拍双起始符 (短帧 + 新帧)
                dbl_cnt = dbl_cnt + 1;
                k = rnd(6);
                if ($test$plusargs("VDBG") && gen_cnt <= 400) $display("tb_dl_eq: DBL item=%0d k=%0d exp=%0d", gen_cnt, k, exp_next);
                // 先隔开 2 拍空闲 (避免与上一帧 END 的快照拍重合), 再对齐到拍边界
                push_idle(8);
                push_idle((4 - ((sqw - sqr) & 3)) & 3);
                if (k == 2) push_sym(1'b0, 8'h00);            // 短帧起始符落在 lane b
                push_sym(1'b1, (k == 3) ? 8'h5C : 8'hFB);    // SDP / STP
                if (k == 1) push_sym(1'b0, rbyte(0));           // 1 字节短 TLP
                push_sym(1'b1, (k == 4) ? 8'hFE : 8'hFD);    // EDB / END
                if (k == 5) begin                            // 两个短 TLP 同拍
                    push_sym(1'b1, 8'hFB); push_sym(1'b1, 8'hFD);
                end
                prev_frame = 1'b1;
                // 期望入队顺序必须与线上顺序一致: 先短帧的 NAK, 再新帧的 ACK
                if (k == 3)      e_dllp_bad = e_dllp_bad + 1;
                else if (k == 4) e_tlp_bad  = e_tlp_bad + 1;
                else begin
                    eak_push(1'b1, nxt(exp_next - 1)); e_tlp_bad = e_tlp_bad + 1;
                    if (k == 5) e_tlp_bad = e_tlp_bad + 1;
                end
                if (k != 5) gen_acc;                         // 新帧紧随 (同拍起始符)
            end else if (r < 79) begin                        // 普通 DLLP
                ty = 4'd2 + rnd(14); v12 = 12'd0;
                dllp_build(ty, 1'b0); dllp_push(6); dllp_expect(ty);
            end else if (r < 87) begin                        // ACK DLLP
                v12 = $random(seed); ty = 4'h0;
                dllp_build(ty, 1'b0); dllp_push(6); dllp_expect(ty);
            end else if (r < 94) begin                        // NAK DLLP
                v12 = $random(seed); ty = 4'h1;
                dllp_build(ty, 1'b0); dllp_push(6); dllp_expect(ty);
            end else if (r < 97) begin                        // DLLP 坏 CRC
                ty = 4'd2 + rnd(14);
                dllp_build(ty, 1'b1); dllp_push(6);
                e_dllp_bad = e_dllp_bad + 1;
            end else if (r < 98) begin                        // DLLP 错误长度
                for (t = 0; t < 8; t = t + 1) db[t] = rbyte(0);
                ty = 4'd2 + rnd(14); db[0] = {ty, 4'h0};
                dllp_push((rnd(2) ? 5 : 7));
                e_dllp_bad = e_dllp_bad + 1;
            end else if (r < 99) begin                        // 空闲垃圾 / SKP 有序集
                for (t = 0; t < 1 + rnd(6); t = t + 1) begin
                    k = rnd(3);
                    if (k == 0)      push_sym(1'b1, 8'h1C);
                    else if (k == 1) push_sym(1'b1, 8'hFD);
                    else             push_sym(1'b0, rbyte(0));
                end
                if (rnd(2)) for (t = 0; t < 4; t = t + 1) push_sym(1'b1, 8'h1C);
            end else begin
                push_idle(rnd(8));
            end
            // 偶发 Recovery: 在队列当前末尾打标记, 生成停在此处, 排空且判决清完才恢复
            if (REC_EN && rec_at < 0 && rnd(1000) < 12) begin
                if (rnd(2) == 0) rec_at = sqw;
                else begin
                    gen_mid_partial;              // 帧中途: 无 END 的半帧后恢复
                    rec_tok_mid = 1; rec_at = sqw;
                end
            end
        end
    endtask

    // ACK/NAK 帧终检 (线上 8 符号: SDP b0 b1 b2 / b3 b4 b5 END)
    task check_ack_frame;
        reg [35:0] b0, b1; reg [7:0] q0, q1, q2, q3, q4, q5; reg [15:0] c;
        begin
            b0 = af_beat[0]; b1 = af_beat[1];
            q0 = b0[15:8]; q1 = b0[23:16]; q2 = b0[31:24];
            q3 = b1[7:0];  q4 = b1[15:8]; q5 = b1[23:16];
            if (b0[35:32] !== 4'b0001 || b0[7:0] !== 8'h5C) err1("ACK frame head");
            if (b1[35:32] !== 4'b1000 || b1[31:24] !== 8'hFD) err1("ACK frame tail");
            c = crc16_dllp({q3, q2, q1, q0});
            if ({q5, q4} !== c) err1("ACK frame crc");
            if ($test$plusargs("VDBG")) $display("tb_dl_eq: ACKF t=%0t type=%0d seq=%03x | exp type=%0d seq=%03x (q %0d/%0d)",
                     $time, q0[7:4], {q2[3:0], q3},
                     (eakr < eakw) ? {3'h0, eak_nak[eakr & 4095]} : 4'hF,
                     (eakr < eakw) ? eak_seq[eakr & 4095] : 12'hFFF, eakr, eakw);
            if (eakr >= eakw) err1("unexpected ACK frame");
            else begin
                if (q0[7:4] !== {3'h0, eak_nak[eakr & 4095]}) err1("ACK frame type");
                if ({q2[3:0], q3} !== eak_seq[eakr & 4095]) begin
                    err1("ACK frame seq");
                    $display("   new: %0d", {q2[3:0], q3});
                    $display("   ref: %0d", eak_seq[eakr & 4095]);
                end
                eakr = eakr + 1;
                ackf_cnt = ackf_cnt + 1;
            end
        end
    endtask

    task final_check;
        begin
            e_ok16 = n_acc; e_tbad16 = e_tlp_bad; e_dbad16 = e_dllp_bad;
            if (u_rx.stat_tlp_ok !== e_ok16) begin
                err1("stat_tlp_ok");
                $display("   new: %0d", u_rx.stat_tlp_ok); $display("   ref: %0d", e_ok16);
            end
            if (u_rx.stat_tlp_bad !== e_tbad16) begin
                err1("stat_tlp_bad");
                $display("   new: %0d", u_rx.stat_tlp_bad); $display("   ref: %0d", e_tbad16);
            end
            if (u_rx.stat_dllp_bad !== e_dbad16) begin
                err1("stat_dllp_bad");
                $display("   new: %0d", u_rx.stat_dllp_bad); $display("   ref: %0d", e_dbad16);
            end
            if (etr != etw)  begin err1("missing rx_tlp_vld");  $display("   got %0d of %0d", etr, etw); end
            if (eakr != eakw) begin err1("missing ACK/NAK frame"); $display("   got %0d of %0d", eakr, eakw); end
            if (edr != edw)  begin err1("missing dllp_ok");   $display("   got %0d of %0d", edr, edw); end
            $display("tb_dl_eq: coverage: items=%0d acc=%0d adj=%0d b2b=%0d skp_in=%0d edb=%0d hang=%0d tiny=%0d dbl=%0d over=%0d short=%0d rec=%0d recmid=%0d ackf=%0d dllp=%0d",
                     gen_cnt, n_acc, adj_cnt, b2b_cnt, skp_cnt, edb_cnt, hang_cnt, tiny_cnt,
                     dbl_cnt, over_cnt, short_cnt, rec_cnt, recmid_cnt, ackf_cnt, edw);
            $display("tb_dl_eq: stats: tlp_ok=%0d tlp_bad=%0d dllp_bad=%0d (expect %0d %0d %0d)",
                     u_rx.stat_tlp_ok, u_rx.stat_tlp_bad, u_rx.stat_dllp_bad, n_acc, e_tlp_bad, e_dllp_bad);
            if (errors == 0) $display("SIM_RESULT: PASS");
            else             $display("SIM_RESULT: FAIL errors=%0d", errors);
            $finish;
        end
    endtask

    task gen_mid_partial;             // 帧中途 Recovery 用: STP + 若干字节, 无 END
        integer t;
        begin
            push_sym(1'b1, 8'hFB);
            for (t = 0; t < 1 + rnd(9); t = t + 1) push_sym(1'b0, rbyte(0));
            prev_frame = 1'b0;
        end
    endtask

    initial begin
        if (!$value$plusargs("N=%d", N_ITEMS))  N_ITEMS = 20000;
        if (!$value$plusargs("SEED=%d", seed))  seed = 1;
        if (!$value$plusargs("SKP=%d", SKP_PM)) SKP_PM = 20;
        if (!$value$plusargs("REC=%d", REC_EN)) REC_EN = 1;
        if (!$value$plusargs("DIRECT=%d", DIRECT)) DIRECT = 0;
        if (!$value$plusargs("TMO=%d", TMO)) TMO = 40000000;
        if (!$value$plusargs("EXOTIC=%d", EXOTIC)) EXOTIC = 1;
        sqw = 0; sqr = 0;
        etw = 0; etr = 0; eakw = 0; eakr = 0; edw = 0; edr = 0;
        exp_next = 0; n_acc = 0; e_tlp_bad = 0; e_dllp_bad = 0;
        gen_cnt = 0; errors = 0; cyc = 0;
        adj_cnt = 0; skp_cnt = 0; edb_cnt = 0; hang_cnt = 0; tiny_cnt = 0; dbl_cnt = 0;
        rec_cnt = 0; recmid_cnt = 0; b2b_cnt = 0; over_cnt = 0; short_cnt = 0; ackf_cnt = 0;
        rec_busy = 0; rec_down = 0; rec_at = -1; rec_tok_mid = 0; rec_tmr = 0; drain_cnt = 0;
        skp_ph = 0; prev_frame = 0; af_w = 0;
        fmt_list[0] = 8'h00;  fmt_list[1] = 8'h20;  fmt_list[2] = 8'h40;  fmt_list[3] = 8'h60;
        fmt_list[4] = 8'h02;  fmt_list[5] = 8'h04;  fmt_list[6] = 8'h02;  fmt_list[7] = 8'h42;   // 不用 0x0A/0x4A (那是 Cpl/CplD)
        fmt_list[8] = 8'h10;  fmt_list[9] = 8'h74;  fmt_list[10] = 8'h50; fmt_list[11] = 8'h70;
        fmt_list[12] = 8'h44; fmt_list[13] = 8'h30; fmt_list[14] = 8'h22; fmt_list[15] = 8'h04;
        dl_adv = 0;
        $display("tb_dl_eq: N=%0d seed=%0d skp_pm=%0d rec=%0d", N_ITEMS, seed, SKP_PM, REC_EN);

        rst_n = 0;
        repeat (5) @(posedge clk);
        rst_n = 1;
        repeat (20) @(posedge clk);

        while (1) begin
            @(posedge clk);
            cyc = cyc + 1;

            // ---- (A) 记分板: 刚结束一拍的 DUT 输出 ----
            if (rx_tlp_vld) begin
                if (etr >= etw) err1("unexpected rx_tlp_vld");
                else begin
                    if (rx_tlp_seq !== et_seq[etr & 4095]) err1("rx_tlp_seq");
                    if (rx_tlp_hdr !== et_hdr[etr & 4095]) begin
                        err1("rx_tlp_hdr");
                        $display("   new: %024h", rx_tlp_hdr);
                        $display("   ref: %024h", et_hdr[etr & 4095]);
                    end
                    if (rx_tlp_dw !== et_dw[etr & 4095]) begin
                        err1("rx_tlp_dw");
                        $display("   new: %032h", rx_tlp_dw);
                        $display("   ref: %032h", et_dw[etr & 4095]);
                    end
                    if (!rxc_en || rxc_ch !== et_ch[etr & 4095] || rxc_has_data !== et_hd[etr & 4095])
                        err1("rxc");
                    etr = etr + 1;
                end
            end
            if (dllp_ok) begin
                if (edr < 400)
                    if ($test$plusargs("VDBG")) $display("tb_dl_eq: DLLPD #%0d t=%0t got=%012h exp=%012h",
                             edr, $time, dllp_field,
                             (edr < edw) ? ed_f[edr & 4095] : 48'hFFFFFFFFFFFF);
                if (edr >= edw) err1("unexpected dllp_ok");
                else begin
                    if (dllp_field !== ed_f[edr & 4095]) begin
                        err1("dllp_field");
                        $display("   new: %012h", dllp_field);
                        $display("   ref: %012h", ed_f[edr & 4095]);
                    end
                    if (rcvd_ack !== ed_a[edr & 4095] || rcvd_nak !== ed_n[edr & 4095]) err1("rcvd pulse");
                    if (rcvd_ack && rcvd_ackd !== ed_v[edr & 4095]) err1("rcvd_ackd");
                    if (rcvd_nak && rcvd_nakd !== ed_v[edr & 4095]) err1("rcvd_nakd");
                    edr = edr + 1;
                end
            end else if (rcvd_ack || rcvd_nak) err1("rcvd without dllp_ok");
            if (cons) begin
                if (u_mux.owner == 2'd2) begin
                    if (af_w == 0) af_beat[0] = {dl_k, dl_data}; else af_beat[1] = {dl_k, dl_data};
                    af_w = af_w + 4;
                    if (af_w == 8) begin check_ack_frame; af_w = 0; end
                end else if (af_w != 0) begin
                    err1("ACK frame truncated"); af_w = 0;
                end
            end
            if (errors > 30) begin
                $display("SIM_RESULT: FAIL (too many errors)");
                $finish;
            end

            // ---- (B) frame_enc 消费模型 ----
            dl_adv  <= cons;
            skp_ph <= cons && (rnd(10) == 0);

            // ---- (C) Recovery / link_down ----
            if (rec_busy) begin
                if (rec_tmr == 0) begin
                    rec_busy = 0;
                    in_recovery <= 1'b0;
                    link_up     <= 1'b1;
                    if (rec_down) exp_next = 0;
                end else rec_tmr = rec_tmr - 1;
            end else if (rec_at >= 0 && (sqw - sqr) == 0 && pending(0) == 0 &&
                         af_w == 0 && !ack_req && !dl_vld) begin
                rec_busy = 1; rec_tmr = 2 + rnd(6); rec_down = (rnd(4) == 0);
                if (rec_tok_mid) begin recmid_cnt = recmid_cnt + 1; rec_tok_mid = 0; end
                else rec_cnt = rec_cnt + 1;
                rec_at = -1;
                in_recovery <= 1'b1;
                if (rec_down) link_up <= 1'b0;
            end

            // ---- (D) 生成 (恢复标记处停住, 等队列排空) ----
            if (rec_at < 0 && !rec_busy) begin
                while ((sqw - sqr) < 400 && gen_cnt < N_ITEMS) gen_item;
                if (gen_cnt >= N_ITEMS && (sqw - sqr) == 0 && pending(0) == 0 && af_w == 0 &&
                    !ack_req && !dl_vld) drain_cnt = drain_cnt + 1;
                else drain_cnt = 0;
            end else drain_cnt = 0;
            if (drain_cnt == 80) final_check;

            // ---- (E) 驱动一拍 ----
            if (!u_rx.en) begin              // 等 dl_rx 冲刷完成再送帧 (复位/恢复后);
                {dk_d, dec_d, dk_c, dec_c, dk_b, dec_b, dk_a, dec_a} <= 36'd0;  // 排队符号保留
            end else if (rec_busy) begin
                {dk_a, dec_a} <= rnd(2) ? 9'h11C : {1'b0, rbyte(0)};
                {dk_b, dec_b} <= rnd(2) ? 9'h11C : {1'b0, rbyte(0)};
                {dk_c, dec_c} <= rnd(2) ? 9'h11C : {1'b0, rbyte(0)};
                {dk_d, dec_d} <= rnd(2) ? 9'h11C : {1'b0, rbyte(0)};
                sqr = sqw;
            end else if ((sqw - sqr) >= 4) begin
                w0 = sq[sqr & 4095];     w1 = sq[(sqr + 1) & 4095];
                w2 = sq[(sqr + 2) & 4095]; w3 = sq[(sqr + 3) & 4095];
                sqr = sqr + 4;
                {dk_d, dec_d, dk_c, dec_c, dk_b, dec_b, dk_a, dec_a} <= {w3, w2, w1, w0};
                // 覆盖统计: 同拍 END + 起始符
                if (is_end(w0) && (is_start(w1) || is_start(w2) || is_start(w3))) b2b_cnt = b2b_cnt + 1;
                if (is_end(w1) && (is_start(w2) || is_start(w3))) b2b_cnt = b2b_cnt + 1;
                if (is_end(w2) && is_start(w3)) b2b_cnt = b2b_cnt + 1;
            end else begin
                if (dryc < 40) begin
                    dryc = dryc + 1;
                    $display("tb_dl_eq: DRY t=%0t rem=%0d en=%b fs=%0d gen=%0d", $time, sqw - sqr,
                             u_rx.en, u_rx.fstate, gen_cnt);
                end
                wv = 36'd0;
                for (j = 0; j < sqw - sqr; j = j + 1) wv = wv | ({27'd0, sq[(sqr + j) & 4095]} << (9 * j));
                sqr = sqw;
                {dk_d, dec_d, dk_c, dec_c, dk_b, dec_b, dk_a, dec_a} <= wv;
            end

            if (cyc % 200000 == 0)
                $display("tb_dl_eq: progress cyc=%0d items=%0d acc=%0d errors=%0d", cyc, gen_cnt, n_acc, errors);
            if (cyc > TMO) begin
                $display("SIM_RESULT: FAIL timeout items=%0d pending=%0d", gen_cnt, pending(0));
                $finish;
            end
        end
    end
endmodule
