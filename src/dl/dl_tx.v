`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// dl_tx.v -- 发送子层 (可综合)
//
// 职责:
//   * TL 加载 TLP (3DW 头 + <=4DW 数据), 组装链路帧存入重放缓冲
//     帧格式: FB + {4'b0,seq[11:0]}(2B) + TLP(头+数据) + LCRC32(4B) + END
//     LCRC 覆盖 序号前缀+TLP (增量 CRC32, spec 3.5.2)
//   * 发送流 (4 符号/拍, FB/END 为 K 码; 帧长 20+4n 恒为 4 的倍数)
//   * 重放缓冲 (4 项, 项序号 = seq[1:0]): ACKD 释放, NAK/超时重放
//   * CplD 发送消耗 Cpl 信用, posted (MSI) 消耗 P 信用
//
// 存储实现 (Gen2 版):
//   * rep_mem: **32bit 宽 BRAM** (36 字 × 32bit = 4 帧 × 9 字), 同步写/同步读
//   * 帧窗口 win[0:8]: 每帧 9 个 32bit 字。加载时与 BRAM 同步写入;
//     重放时用 9 拍从 BRAM 重载。流发送从窗口组合读出 (9:1 mux)。
//   * 加载为多周期 (每拍 1 字节推进 CRC -- 保持 Gen1 验证过的浅组合链;
//     每 4 字节聚成 1 个 32bit 字写入 BRAM/窗口)。
// 注: 信用在加载时消耗 (而非首次发送), 重放不重复消耗 (简化, 记入文档)
//-----------------------------------------------------------------------------
module dl_tx #(
    parameter REPLAY_TO  = 16'd2000,   // 重放超时 (拍)
    parameter REPLAY_MAX = 4'd8        // v1.4: 连续重放次数上限 (超过则报 dl_err)
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        link_up,
    input  wire        in_recovery,
    // TL 加载接口
    input  wire        ld_vld,
    input  wire [95:0] ld_hdr,
    input  wire [127:0] ld_data,        // 前 4DW 载荷 (<=4DW 时全部在这里)
    // 载荷字节流 (E63): 帧字节 31 起逐字节提供 (ndw>4 时使用)
    input  wire        pl_vld,
    input  wire [7:0]  pl_data,
    output wire        pl_rdy,
    input  wire [5:0]  ld_ndw,          // 数据 DW 数 0..32 (E63: >4 时载荷走 pl_* 流)
    input  wire [1:0]  ld_type,         // 0=Cpl 1=Posted 2=NP (E64: DMA MemRd 需要 NP)
    output wire        ld_rdy,
    // Cpl/P 信用门控 (dl_fc)
    input  wire [11:0] cpl_avail,
    input  wire [11:0] p_avail,
    input  wire [11:0] np_avail,
    output reg         cpl_drain,
    output reg         post_drain,
    output reg         np_drain,
    output reg  [3:0]  drain_cred,      // 本 TLP 消耗的数据信用数 = ceil(ndw/4), 0=无载荷
    // 收到的 ACK/NAK DLLP (dl_rx 解析, 单拍脉冲 + 值)
    input  wire        rcvd_ack,
    input  wire [11:0] rcvd_ackd,
    input  wire        rcvd_nak,
    input  wire [11:0] rcvd_nakd,
    // 发送通道 (dl_top mux)
    output reg         tlp_req,
    input  wire        tlp_grant,
    input  wire        tlp_adv,
    output wire [7:0]  tlp_sym_a,
    output wire        tlp_k_a,
    output wire [7:0]  tlp_sym_b,
    output wire        tlp_k_b,
    output wire [7:0]  tlp_sym_c,
    output wire        tlp_k_c,
    output wire [7:0]  tlp_sym_d,
    output wire        tlp_k_d,
    output wire        tlp_last,
    output wire        tlp_tag,
    // 统计
    output reg  [15:0] stat_tx_tlp,
    output reg  [15:0] stat_tx_replay,
    // v1.4: 连续重放超限脉冲 (MAC -> LTSSM 触发 Recovery/重训)
    output reg         dl_err,
    // [v1.5.2] ACK 通路调试 (ILA probe5):
    //   [15]=rcvd_ack 脉冲 [14]=本次 ACK 有进展(ack_dist!=0)
    //   [13:12]=unack_cnt  [11:0]=rp_timer
    output wire [15:0] dbg_ack
);
`include "dl_crc.vh"
    localparam [7:0] WORDS_PER_SLOT = 8'd40;   // 每槽 40 字 = 160 字节 (E63: 容纳 128B 载荷)

    // ---- 重放缓冲: 标准 BRAM 模板 (36 字 × 32bit, 同步写 + 同步读) ----
    (* ram_style = "block" *) reg [31:0] rep_mem [0:159];
    reg [7:0]  rm_wa; reg [31:0] rm_wd; reg rm_we;
    reg [7:0]  rm_ra; reg [31:0] rm_rd;

    always @(posedge clk) begin
        if (rm_we) rep_mem[rm_wa] <= rm_wd;
        rm_rd <= rep_mem[rm_ra];
    end

    // ---- 帧窗口 (每帧 9 字): 发送路径从这里组合读, 与 BRAM 延迟解耦 ----
    reg [31:0] win [0:39];

    reg [7:0]  rep_len [0:3];           // 每槽帧字节数 (20 + 4*ndw)
    reg [3:0]  rep_vld;                 // bit[seq[1:0]]
    reg [11:0] nxt_seq;
    reg [11:0] last_ackd;
    reg [1:0]  unack_cnt;
    reg [11:0] nakd_d;
    reg [11:0] rp_start;

    // ---- 加载 FSM (每拍 1 字节单次 CRC32, 消除级联) ----
    localparam [1:0] L_IDLE = 2'd0, L_WR = 2'd1, L_FLUSH = 2'd2;
    reg [1:0]  lstate;
    reg [7:0]  lb_idx;                  // 当前字节号 0..159
    reg [7:0]  b0_q, b1_q, b2_q;        // 字内低 3 字节暂存
    reg [31:0] lc;
    reg [11:0] lseq_l;
    reg [5:0]  ndw_l;
    reg [1:0]  type_l;
    reg [7:0]  len_data;                // 15 + 4*ndw
    reg [7:0]  total_b;                 // 20 + 4*ndw
    reg [5:0]  wbase_l;
    reg [95:0] hdr_l;
    reg [127:0] data_l;

    // ---- 重放窗口装载 FSM ----
    localparam W_IDLE = 1'b0, W_LD = 1'b1;
    reg        wst;
    reg [1:0]  wld_warm;   // E63: 重放窗口预取热身拍 (BRAM 同步读延迟 1 拍, 需 2 拍热身)
    reg [5:0]  wk;
    reg [7:0]  wld_base;

    // ---- 发送/重放流 ----
    reg        streaming;
    reg        replaying;
    reg [1:0]  rep_left;                // 本次重放还剩几帧 (由重放开始时的 unack_cnt 锁定)
    reg [11:0] cur_seq;
    reg [1:0]  cur_idx;
    reg [7:0]  slen;
    reg [5:0]  bidx;
    reg [7:0]  wbase;
    reg [15:0] rp_timer;
    reg [3:0]  rep_fail;                // v1.4: 连续未取得进展的重放次数

    // 组合超前: adv 当拍即呈现下一拍 (与早期 FF 实现语义一致)
    wire [5:0]  bidx_eff = tlp_adv ? (bidx + 6'd1) : bidx;
    wire [31:0] cur_w  = win[bidx_eff];
    wire [7:0]  bpos0  = cur_w[ 7: 0];
    wire [7:0]  bpos1  = cur_w[15: 8];
    wire [7:0]  bpos2  = cur_w[23:16];
    wire [7:0]  bpos3  = cur_w[31:24];
    wire [7:0]  last_byte = slen - 6'd1;
    wire [7:0]  bno0 = {bidx_eff, 2'd0};             // 本拍 4 字节的全局字节号
    wire [7:0]  bno1 = {bidx_eff, 2'd0} + 8'd1;
    wire [7:0]  bno2 = {bidx_eff, 2'd0} + 8'd2;
    wire [7:0]  bno3 = {bidx_eff, 2'd0} + 8'd3;
    wire        kpos0 = (bno0 == 6'd0) || (bno0 == last_byte);
    wire        kpos1 = (bno1 == 6'd0) || (bno1 == last_byte);
    wire        kpos2 = (bno2 == 6'd0) || (bno2 == last_byte);
    wire        kpos3 = (bno3 == 6'd0) || (bno3 == last_byte);
    wire [5:0]  last_beat = (slen >> 2) - 6'd1;

    // ---- 信用/重放判定 ----
    wire rp_busy     = replaying || (wst == W_LD);
    wire frame_busy  = tlp_req || streaming || (lstate != L_IDLE);
    wire [11:0] cred_sel = (ld_type == 2'd2) ? np_avail :
                           (ld_type == 2'd1) ? p_avail  : cpl_avail;
    // 数据信用按 4DW 为单位向上取整 (Spec §2.6.1); 无载荷 TLP 不消耗数据信用
    wire [3:0]  req_cred = (ld_ndw + 6'd3) >> 2;
    // E68: 除"有信用"外还要求信用数足够容纳本 TLP, 否则等 UpdateFC;
    //      Recovery 期间不收新 TLP (否则 TL 会在 dl_tx 冻结时丢拍)
    assign ld_rdy = link_up && !in_recovery && (cred_sel != 12'd0) &&
                    ((cred_sel == 12'hFFF) || (cred_sel >= {8'd0, req_cred})) &&
                    !rp_busy && !frame_busy && (unack_cnt < 2'd2);
    wire load_ok = ld_vld && ld_rdy;
    // 实际发生一次加载 (lstate==L_IDLE 且载荷/窗口均允许); 用于统一 unack_cnt 更新
    wire do_load = (lstate == L_IDLE) && load_ok && !frame_busy;

    wire [11:0] ack_dist = rcvd_ackd - last_ackd;
    wire [1:0]  freed_n  = ack_dist[1:0];
    integer     n;
    wire has_unacked = (unack_cnt != 2'd0);
    wire rp_timeout  = has_unacked && (rp_timer >= REPLAY_TO);
    wire nak_edge    = rcvd_nak && has_unacked;
    // [v1.5.2] ACK 有进展: 收到 ACK 且 ACKD 前移
    wire ack_prog    = rcvd_ack && (ack_dist != 12'd0);
    assign dbg_ack   = {rcvd_ack, ack_prog, unack_cnt, rp_timer};
    // v1.4: 一次重放真正开始 (与下方触发条件一致)
    wire rep_start   = (nak_edge || rp_timeout) && (lstate == L_IDLE) &&
                       (wst == W_IDLE) && !frame_busy;

    // ---- 帧字节访问 (加载 FSM 用) ----
    function [7:0] dbyte;               // 帧内第 j 字节 (j < len_data)
        input [7:0] j;
        begin
            if (j == 6'd0)       dbyte = 8'hFB;
            else if (j == 6'd1)  dbyte = {4'h0, lseq_l[11:8]};
            else if (j == 6'd2)  dbyte = lseq_l[7:0];
            else if (j <= 8'd14) dbyte = hdr_l[(j - 8'd3)*8 +: 8];
            else if (j <  8'd31) dbyte = data_l[(j - 8'd15)*8 +: 8];
            else                 dbyte = 8'h00;    // j>=31 走 pl_* 流, 不经过此函数
        end
    endfunction

    // ---- 载荷流: 标准 valid/ready 握手 (E63) ----
    // 加载 FSM 需要载荷字节时拉高 pl_rdy; 上游 pl_vld 未到则冻结 lb_idx。
    // E64: ndw>4 的 TLP (DMA 大包) 载荷全部走 pl_*, ld_data 不用;
    //      ndw<=4 的 TLP (配置 CplD/MSI) 仍从 ld_data 取 4DW。
    wire       pl_mode = (ndw_l > 6'd4);
    wire       need_pl = (lstate == L_WR) && (lb_idx < len_data) &&
                         ((pl_mode && (lb_idx >= 8'd15)) || (!pl_mode && (lb_idx >= 8'd31)));
    wire       pl_stall = need_pl && !pl_vld;
    // Recovery 期间冻结载荷流, 避免 TL 以为字节已被消费而永久丢数据
    assign     pl_rdy  = need_pl && !in_recovery;

    reg  [7:0]  b_cur;
    reg  [31:0] lc_next;
    wire [31:0] lc_inv = ~lc;           // (表达式位选非法, 先取反到 wire)

    always @(*) begin
        if (need_pl)                         b_cur = pl_data;   // 流字节直接取
        else if (lb_idx < len_data)          b_cur = dbyte(lb_idx);
        else if (lb_idx < len_data + 8'd4)   b_cur = lc_inv[(lb_idx - len_data)*8 +: 8];
        else                                 b_cur = 8'hFD;
        if (lb_idx >= 8'd1 && lb_idx < len_data)
            lc_next = crc32_byte(lc, b_cur);
        else
            lc_next = lc;
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rep_vld <= 4'd0; nxt_seq <= 12'd0; last_ackd <= 12'hFFF;  // -1 mod 4096
            unack_cnt <= 2'd0; nakd_d <= 12'd0;
            streaming <= 1'b0; replaying <= 1'b0; rep_left <= 2'd0;
            cur_seq <= 12'd0; cur_idx <= 2'd0; slen <= 8'd0; bidx <= 6'd0;
            wbase <= 6'd0; rp_timer <= 16'd0;
            rep_fail <= 4'd0; dl_err <= 1'b0;
            rm_we <= 1'b0; rm_wa <= 8'd0; rm_wd <= 32'd0; rm_ra <= 8'd0;
            lstate <= L_IDLE; lb_idx <= 6'd0;
            b0_q <= 8'd0; b1_q <= 8'd0; b2_q <= 8'd0;
            lc <= 32'hFFFFFFFF;
            lseq_l <= 12'd0; ndw_l <= 6'd0; type_l <= 2'd0;
            len_data <= 8'd15; total_b <= 8'd20; wbase_l <= 8'd0;
            hdr_l <= 96'd0; data_l <= 128'd0;
            wst <= W_IDLE; wk <= 6'd0; wld_base <= 8'd0; wld_warm <= 2'd0;
            tlp_req <= 1'b0; cpl_drain <= 1'b0; post_drain <= 1'b0; np_drain <= 1'b0;
            drain_cred <= 4'd0;
            stat_tx_tlp <= 16'd0; stat_tx_replay <= 16'd0;
            for (n = 0; n < 9; n = n + 1) win[n] <= 32'd0;
        end else begin
            cpl_drain  <= 1'b0;
            post_drain <= 1'b0;
            np_drain   <= 1'b0;
            rm_we      <= 1'b0;
            dl_err     <= 1'b0;

            // ---- v1.4: 连续重放计数 (有 ACK 进展/新帧加载则清零) ----
            if (rcvd_ack && (ack_dist != 12'd0)) rep_fail <= 4'd0;
            else if (do_load)                    rep_fail <= 4'd0;
            else if (rep_start) begin
                if (rep_fail >= REPLAY_MAX) begin
                    rep_fail <= 4'd0;
                    dl_err   <= 1'b1;          // 重放多次仍无进展 -> 上报 LTSSM
                end else begin
                    rep_fail <= rep_fail + 4'd1;
                end
            end

            if (!link_up) begin
                rep_vld <= 4'd0; nxt_seq <= 12'd0; last_ackd <= 12'hFFF;
                unack_cnt <= 2'd0; nakd_d <= rcvd_nakd;
                streaming <= 1'b0; replaying <= 1'b0; tlp_req <= 1'b0; rep_left <= 2'd0;
                lstate <= L_IDLE; wst <= W_IDLE; rp_timer <= 16'd0;
                rep_fail <= 4'd0;
            end else if (in_recovery) begin
                // E37: Recovery 暂停发流, 保留重放缓冲与序号 (回 L0 后自动重放未确认帧)
                streaming <= 1'b0; replaying <= 1'b0; tlp_req <= 1'b0; rep_left <= 2'd0;
                wst <= W_IDLE; rp_timer <= 16'd0;
                rep_fail <= 4'd0;
            end else begin
                // ---- ACKD 释放 (ACK DLLP 脉冲驱动) ----
                if (rcvd_ack) begin
                    for (n = 1; n <= 3; n = n + 1) begin
                        if (n[11:0] <= ack_dist)
                            rep_vld[(last_ackd + n[11:0]) & 12'h003] <= 1'b0;
                    end
                    // unack_cnt 的更新放到本 else 分支末尾统一做, 避免与"本拍加载"
                    // 的非阻塞赋值冲突 (同拍 ACK + 加载时旧写法会丢掉 ACK 递减)
                    last_ackd <= rcvd_ackd;
                end

                // ---- 重放触发 (发送通道空闲时) ----
                if ((nak_edge || rp_timeout) && lstate == L_IDLE && wst == W_IDLE &&
                    !frame_busy) begin
                    nakd_d   <= rcvd_nakd;
                    rp_timer <= 16'd0;
                    replaying <= 1'b1;
                    // 锁定本次要重放的帧数 (未确认窗口). 旧代码用 unack_cnt>1 判断
                    // 是否继续, 但重放期间 unack_cnt 不减少 -> 会越过窗口一直重放到
                    // 不存在的序号, 把线上流打乱 (慢 ACK 时必现).
                    rep_left  <= unack_cnt;
                    cur_seq   <= nak_edge ? (rcvd_nakd + 12'd1) : (last_ackd + 12'd1);
                    cur_idx   <= nak_edge ? (rcvd_nakd[1:0] + 2'd1) : (last_ackd[1:0] + 2'd1);
                    rp_start  <= nak_edge ? (rcvd_nakd + 12'd1) : (last_ackd + 12'd1);
                    slen      <= rep_len[nak_edge ? (rcvd_nakd[1:0] + 2'd1)
                                                  : (last_ackd[1:0] + 2'd1)];
                    bidx      <= 6'd0;
                    wbase     <= {2'd0, (nak_edge ? (rcvd_nakd[1:0] + 2'd1)
                                                  : (last_ackd[1:0] + 2'd1))} * WORDS_PER_SLOT;
                    wld_base  <= {2'd0, (nak_edge ? (rcvd_nakd[1:0] + 2'd1)
                                                  : (last_ackd[1:0] + 2'd1))} * WORDS_PER_SLOT;
                    rm_ra     <= {2'd0, (nak_edge ? (rcvd_nakd[1:0] + 2'd1)
                                                  : (last_ackd[1:0] + 2'd1))} * WORDS_PER_SLOT;
                    wst       <= W_LD;
                    wld_warm  <= 2'd0;
                    wk        <= 4'd0;
                    tlp_req   <= 1'b0;
                    stat_tx_replay <= stat_tx_replay + 16'd1;
                end else if (nak_edge || rp_timeout) begin
                    nakd_d   <= rcvd_nakd;
                    rp_timer <= 16'd0;
                end else begin
                    if (rcvd_nak) nakd_d <= rcvd_nakd;
                    // [v1.5.2] ACK 有进展必须清零重放定时器: 连续发送时
                    // unack_cnt 在 1/2 之间摆动、从不回到 0, 旧代码只在
                    // has_unacked==0 时清零, 定时器会跨多次正常 ACK 累积,
                    // 最终产生"到点就重放"的假重放; 连续 8 次假重放 -> dl_err.
                    if (ack_prog)      rp_timer <= 16'd0;
                    else if (has_unacked) rp_timer <= rp_timer + 16'd1;
                    else               rp_timer <= 16'd0;
                end

                // ---- 重放窗口装载: 从 BRAM 逐字读入 win ----
                // E63: BRAM 同步读, 必须先发地址再取数 -> 加 1 拍热身, 否则 win[0] 取到旧地址数据
                if (wst == W_LD) begin
                    if (wld_warm != 2'd2) begin
                        // 热身: C0 发地址 0, C1 发地址 1; C2 起 rm_rd 才对应 word0
                        wld_warm <= wld_warm + 2'd1;
                        rm_ra    <= wld_base + ((wld_warm == 2'd0) ? 8'd0 : 8'd1);
                    end else begin
                    win[wk] <= rm_rd;
                    rm_ra   <= wld_base + {2'd0, wk} + 8'd2;
                    if (wk == WORDS_PER_SLOT - 8'd1) begin
                        wst       <= W_IDLE;
                        streaming <= 1'b1;
                        tlp_req   <= 1'b1;
                    end else begin
                        wk <= wk + 6'd1;
                    end
                    end
                end

                // ---- 加载: 接收 TL 请求, 每拍 1 字节, 每 4 字节写 1 个 32bit 字 ----
                if (lstate == L_IDLE) begin
                    if (load_ok && !frame_busy) begin
                        lseq_l   <= nxt_seq;
                        ndw_l    <= ld_ndw;
                        type_l   <= ld_type;
                        hdr_l    <= ld_hdr;
                        data_l   <= ld_data;
                        len_data <= 8'd15 + {ld_ndw, 2'b00};
                        total_b  <= 8'd20 + {ld_ndw, 2'b00};
                        wbase_l  <= {2'd0, nxt_seq[1:0]} * WORDS_PER_SLOT;
                        lc       <= 32'hFFFFFFFF;
                        lb_idx   <= 8'd0;
                        rep_len[nxt_seq[1:0]] <= 8'd20 + {ld_ndw, 2'b00};
                        rep_vld[nxt_seq[1:0]] <= 1'b1;
                        nxt_seq  <= nxt_seq + 12'd1;
                        // unack_cnt 见分支末尾统一更新
                        if (ld_type == 2'd2)      np_drain   <= 1'b1;
                        else if (ld_type == 2'd1) post_drain <= 1'b1;
                        else                      cpl_drain  <= 1'b1;
                        drain_cred <= req_cred;   // E68: 按 DW 数记账, 0=无数据载荷
                        lstate   <= L_WR;
                    end
                end else if (lstate == L_WR) begin
                    if (pl_stall) begin
                        // 等载荷流字节 (E63): 冻结 lc/lb_idx
                    end else begin
                    lc <= lc_next;
                    case (lb_idx[1:0])
                        2'd0: b0_q <= b_cur;
                        2'd1: b1_q <= b_cur;
                        2'd2: b2_q <= b_cur;
                        default: begin
                            rm_we            <= 1'b1;
                            rm_wa            <= wbase_l + {2'd0, lb_idx[7:2]};
                            rm_wd            <= {b_cur, b2_q, b1_q, b0_q};
                            win[lb_idx[7:2]] <= {b_cur, b2_q, b1_q, b0_q};  // 同步写窗口
                        end
                    endcase
                    if (lb_idx == total_b - 8'd1)
                        lstate <= L_FLUSH;                  // rm_* 为寄存输出, 需 1 拍落盘
                    else
                        lb_idx <= lb_idx + 8'd1;
                    end
                end else if (lstate == L_FLUSH) begin
                    // 窗口已就绪 -> 直接开始发送
                    lstate    <= L_IDLE;
                    cur_seq   <= lseq_l;
                    cur_idx   <= lseq_l[1:0];
                    slen      <= total_b;
                    bidx      <= 6'd0;
                    wbase     <= wbase_l;
                    streaming <= 1'b1;
                    tlp_req   <= 1'b1;
                end

                // ---- 流发送 ----
                if (tlp_req && tlp_grant && tlp_adv) begin
                    if (bidx >= last_beat) begin
                        tlp_req   <= 1'b0;
                        streaming <= 1'b0;
                        if (!replaying) stat_tx_tlp <= stat_tx_tlp + 16'd1;
                        if (replaying && (rep_left > 2'd1)) begin
                            // 继续重放下一个未确认项: 重新装载窗口
                            rep_left <= rep_left - 2'd1;
                            cur_seq  <= cur_seq + 12'd1;
                            cur_idx  <= cur_idx + 2'd1;
                            slen     <= rep_len[cur_idx + 2'd1];
                            bidx     <= 6'd0;
                            wbase    <= {2'd0, (cur_idx + 2'd1)} * WORDS_PER_SLOT;
                            wld_base <= {2'd0, (cur_idx + 2'd1)} * WORDS_PER_SLOT;
                            rm_ra    <= {2'd0, (cur_idx + 2'd1)} * WORDS_PER_SLOT;
                            wst      <= W_LD;
                            wk       <= 4'd0;
                        end else begin
                            replaying <= 1'b0;
                            rep_left  <= 2'd0;
                        end
                    end else begin
                        bidx <= bidx + 6'd1;
                    end
                end

                // ---- 未确认帧计数 (统一更新) ----
                // 同一拍可能既有 ACK 释放又有新帧加载; 旧写法在两处分别做
                // nonblocking 赋值, 后者会覆盖前者, 导致 unack_cnt 多计.
                if (rcvd_ack && do_load) begin
                    if (ack_dist > {10'd0, unack_cnt}) unack_cnt <= 2'd1;   // 清空后 +1
                    else                               unack_cnt <= (unack_cnt - freed_n) + 2'd1;
                end else if (rcvd_ack) begin
                    if (ack_dist > {10'd0, unack_cnt}) unack_cnt <= 2'd0;
                    else                               unack_cnt <= unack_cnt - freed_n;
                end else if (do_load) begin
                    unack_cnt <= unack_cnt + 2'd1;
                end
            end
        end
    end

    // ---- 流符号输出 (组合: 当前拍 4 字节, K 码标记; byte0 在 [7:0] 先发) ----
    assign tlp_sym_a = bpos0;
    assign tlp_sym_b = bpos1;
    assign tlp_sym_c = bpos2;
    assign tlp_sym_d = bpos3;
    assign tlp_k_a   = kpos0;
    assign tlp_k_b   = kpos1;
    assign tlp_k_c   = kpos2;
    assign tlp_k_d   = kpos3;
    assign tlp_last  = (bidx == last_beat);
    assign tlp_tag   = bidx[0];

endmodule
