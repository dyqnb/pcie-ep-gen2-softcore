//-----------------------------------------------------------------------------
// ep_resp_stub.v -- 最小 LTSSM 应答器 (仅仿真，行为级，LTSSM 的雏形)
//
// 按 Spec 2.0 4.2.6 实现 x1 上游端口的训练应答序列：
//   Detect(EI 等待) -> Polling.Active(发 TS1 PAD) -> Polling.Config(发 TS2 PAD)
//   -> Cfg.Linkwidth.Accept(发 TS1 Link,Lane0) -> Cfg.Complete(发 TS2 Link,Lane0)
//   -> Cfg.Idle/L0 (扰码 idle + SKP 调度)
//
// 解扰用独立串行 Galois 实现；TS/管理序列不扰码；idle 数据扰码 (00h)。
// SKP 有序集调度门限 1350 符号 (Spec 4.2.7: 1180~1538)。
//-----------------------------------------------------------------------------
`timescale 1ns/1ps

module ep_resp_stub (
    input  wire        pipe_clk,
    input  wire        pipe_rst_n,

    output reg  [15:0] pipe_tx_data,
    output reg  [1:0]  pipe_tx_charisk,
    output reg         pipe_tx_elec_idle,
    output wire        pipe_tx_compliance,
    output wire        pipe_tx_detect_rx,
    output wire [1:0]  pipe_powerdown,

    input  wire [15:0] pipe_rx_data,
    input  wire [1:0]  pipe_rx_charisk,
    input  wire        pipe_rx_valid,
    input  wire        pipe_rx_elec_idle,
    input  wire [2:0]  pipe_rx_status,
    input  wire        pipe_phy_status,
    output wire        pipe_rx_polarity,

    output wire        link_up,
    output reg  [5:0]  ltssm_state
);

    localparam [7:0] K_COM=8'hBC, K_PAD=8'hF7, K_SKP=8'h1C,
                     TS1_ID=8'h4A, TS2_ID=8'h45;
    localparam [8:0] OS_COM  = 9'h1BC, OS_SKP = 9'h11C;

    // ---- 状态 ----
    localparam [3:0] S_EI=4'd0, S_POLL_T1=4'd1, S_CFG_T2=4'd2,
                     S_CFG_LW1=4'd3, S_CFG_LW2=4'd6, S_CFG_LN=4'd4,
                     S_COMPLETE=4'd5, S_L0=4'd7;
    // 上游 Linkwidth.Start: 先发 TS1(PAD,PAD) (Spec 4.2.6.3.1.2)，
    // Xilinx RP 的 0x26 子状态等的就是它；收满 LW1_TS1S 个后再转 TS1(Link,PAD)
    localparam integer LW1_TS1S = 48;
    reg [3:0] st;

    assign pipe_tx_compliance = 1'b0;
    assign pipe_tx_detect_rx  = 1'b0;
    assign pipe_powerdown     = 2'b00;
    assign pipe_rx_polarity   = 1'b0;
    assign link_up            = (st == S_L0);

    always @(*) begin
        case (st)
            S_POLL_T1 : ltssm_state = 6'h04;
            S_CFG_T2  : ltssm_state = 6'h05;
            S_CFG_LW1 : ltssm_state = 6'h0B;
            S_CFG_LW2 : ltssm_state = 6'h0C;
            S_CFG_LN  : ltssm_state = 6'h0F;
            S_COMPLETE: ltssm_state = 6'h11;
            S_L0      : ltssm_state = 6'h16;
            default   : ltssm_state = 6'h00;
        endcase
    end

    // ==================================================================
    // 发送 LFSR (串行 Galois，8 步/符号)
    // ==================================================================
    reg [15:0] tx_lfsr;
    reg [39:0] tx_skp_cnt;
    reg [7:0]  peer_nfts;          // 对端 N_FTS (Spec 4.2.6.3.5: Complete 阶段记录供 L0s 使用)

    task tx_scr_step;
        integer n;
        reg fb;
        begin
            for (n = 0; n < 8; n = n + 1) begin
                fb = tx_lfsr[15];
                tx_lfsr = {tx_lfsr[14:5], tx_lfsr[4] ^ fb, tx_lfsr[3] ^ fb,
                           tx_lfsr[2] ^ fb, tx_lfsr[1], tx_lfsr[0], fb};
            end
        end
    endtask

    // 入队一个符号 (k=1 则 data 为 K 码值)
    // skp_en: 该符号是否推进 SKP 调度计数 (管理序列不推进)
    reg [8:0] q [0:31];
    integer   q_wr, q_rd;

    task enqueue_sym;
        input [7:0] val;
        input       k;
        input       skp_en;
        input       sym_type;   // 0=数据符号(扰码+推进) 非0=不扰码(K码/TS符号,推进;SKP除外)
        reg  [7:0] out;
        begin
            if ($test$plusargs("QDBG"))
                $display("[%t] RESP enq: val=%02x k=%b type=%b (prev-1 %02x/%b prev-2 %02x/%b)",
                         $time, val, k, sym_type,
                         q[(q_wr+31)&31][7:0], q[(q_wr+31)&31][8],
                         q[(q_wr+30)&31][7:0], q[(q_wr+30)&31][8]);
            if (k && val == K_COM) begin
                tx_lfsr = 16'hFFFF;
                out = val;
            end else if (k && val == K_SKP) begin
                out = val;
            end else if (k || sym_type != 1'b0) begin
                out = val;
                tx_scr_step;
            end else begin
                // 数据符号：与 LFSR 高字节异或后推进
                out = val ^ {tx_lfsr[8], tx_lfsr[9], tx_lfsr[10], tx_lfsr[11],
                             tx_lfsr[12], tx_lfsr[13], tx_lfsr[14], tx_lfsr[15]};
                tx_scr_step;
            end
            q[q_wr] = {k, out};
            q_wr = (q_wr + 1) & 31;
            if (skp_en) tx_skp_cnt = tx_skp_cnt + 1;
        end
    endtask

    task enqueue_ts;
        input [7:0] link;
        input [7:0] lane;
        input [7:0] tsid;
        integer n;
        reg skp_now;
        begin
            // TS 序列前如果到了 SKP 调度点，先插 SKP 有序集
            skp_now = (tx_skp_cnt >= 40'd1350);
            if (skp_now) begin
                enqueue_sym(K_COM, 1'b1, 1'b0, 1'b0);
                enqueue_sym(K_SKP, 1'b1, 1'b0, 1'b0);
                enqueue_sym(K_SKP, 1'b1, 1'b0, 1'b0);
                enqueue_sym(K_SKP, 1'b1, 1'b0, 1'b0);
                tx_skp_cnt = 40'd0;
            end
            $display("[%t] RESP: enqueue TS link=%02x lane=%02x id=%02x (skp_now=%b)", $time, link, lane, tsid, skp_now);
            enqueue_sym(K_COM, 1'b1, 1'b0, 1'b0);
            // PAD(K23.7) 是 K 码，必须置 charisk；数据 Link/Lane 号则为普通 D 码
            enqueue_sym(link,  (link == K_PAD), 1'b0, 1'b1);
            enqueue_sym(lane,  (lane == K_PAD), 1'b0, 1'b1);
            enqueue_sym(peer_nfts, 1'b0, 1'b0, 1'b1);   // N_FTS: 用对端值
            enqueue_sym(8'h02, 1'b0, 1'b0, 1'b1);   // Data Rate: Gen1
            enqueue_sym(8'h00, 1'b0, 1'b0, 1'b1);   // Training Control: 全 0
            for (n = 0; n < 10; n = n + 1)
                enqueue_sym(tsid, 1'b0, 1'b0, 1'b1);
            tx_skp_cnt = tx_skp_cnt + 16;
        end
    endtask

    // ==================================================================
    // 接收解析：解扰 + 有序集识别 + 连续 TS 计数
    // ==================================================================
    reg [15:0] rx_lfsr;
    reg        rx_in_ts;       // COM 之后处于 TS 内 (符号不扰码)
    reg [4:0]  rx_ts_idx;
    reg [7:0]  rx_ts_link, rx_ts_lane, rx_ts_rate, rx_ts_tc, rx_ts_id;
    reg [7:0]  rx_ts_nfts;

    // 连续相同 TS 事件
    reg        ev_ts2_pad8;    // 8 个连续 TS2(PAD,PAD)
    reg        ev_lw_accept;   // 收到 2 个连续 TS1(非PAD Link, PAD Lane)
    reg [7:0]  ev_link;
    reg        ev_lw_accept2;  // 收到 2 个连续 TS1(非PAD Link=ev_link, 任意 Lane)
    reg [7:0]  lw1_cnt;
    reg        ev_ts2_link2;   // 收到 2 个连续 TS2(非PAD Link)
    reg        ev_ts2_match8;  // 收到 8 个连续匹配 TS2 (Complete 阶段)
    reg [7:0]  cpl_ts2_sent;   // Complete 阶段已发送的 TS2 数 (Spec: 首个收到后须发满 16 个)

    reg [7:0]  r_kind_q, r_link_q, r_lane_q, r_tc_q;
    reg [7:0]  r_cnt;

    task rx_sym;
        input [7:0] sym;
        input        k;
        reg   [7:0] d;
        reg         is_com, is_skp;
        begin
            is_com = k && (sym == K_COM);
            is_skp = k && (sym == K_SKP);
            if (is_com) begin
                d = sym; rx_lfsr = 16'hFFFF;
                rx_in_ts = 1'b1; rx_ts_idx = 5'd1;
            end else if (is_skp) begin
                d = sym;
                rx_in_ts = 1'b0;          // SKP 打断 TS 序列
            end else begin
                if (k || rx_in_ts) d = sym;
                else d = sym ^ {rx_lfsr[8], rx_lfsr[9], rx_lfsr[10], rx_lfsr[11],
                                rx_lfsr[12], rx_lfsr[13], rx_lfsr[14], rx_lfsr[15]};
                // LFSR 推进 (除 SKP 外每符号 8 步)
                begin : adv
                    integer n; reg fb;
                    for (n = 0; n < 8; n = n + 1) begin
                        fb = rx_lfsr[15];
                        rx_lfsr = {rx_lfsr[14:5], rx_lfsr[4] ^ fb, rx_lfsr[3] ^ fb,
                                   rx_lfsr[2] ^ fb, rx_lfsr[1], rx_lfsr[0], fb};
                    end
                end
                // ---- TS 字段收集 ----
                if (rx_in_ts) begin
                    case (rx_ts_idx)
                        5'd1: rx_ts_link = d;
                        5'd2: rx_ts_lane = d;
                        5'd3: rx_ts_nfts = d;
                        5'd4: rx_ts_rate = d;
                        5'd5: rx_ts_tc   = d;
                        5'd15: begin
                            rx_ts_id = d;
                            rx_in_ts = 1'b0;
                            ts_done;
                        end
                        default: ;
                    endcase
                    rx_ts_idx = rx_ts_idx + 5'd1;
                end
            end
        end
    endtask

    task ts_done;
        reg [7:0] kind;
        reg       same;
        begin
            if (rx_ts_id == TS1_ID) kind = 8'h11;
            else if (rx_ts_id == TS2_ID) kind = 8'h22;
            else kind = 8'hEE;

            if (kind == 8'hEE) begin
                r_cnt = 8'd0;
            end else begin
                same = (kind == r_kind_q) && (rx_ts_link == r_link_q) &&
                       (rx_ts_lane == r_lane_q) && (rx_ts_tc == r_tc_q);
                if (same) r_cnt = r_cnt + 8'd1;
                else      r_cnt = 8'd1;
                if (r_cnt < 12)
                    $display("[%t] RESP: TS kind=%02h link=%02x lane=%02x rate=%02x tc=%02x cnt=%0d",
                             $time, kind, rx_ts_link, rx_ts_lane, rx_ts_rate, rx_ts_tc, r_cnt);
                if (rx_ts_link == K_PAD && rx_ts_lane == K_PAD)
                    peer_nfts = rx_ts_nfts;
                r_kind_q = kind; r_link_q = rx_ts_link;
                r_lane_q = rx_ts_lane; r_tc_q = rx_ts_tc;

                // ---- 事件判定 ----
                if (kind == 8'h22 && rx_ts_link == K_PAD && rx_ts_lane == K_PAD && r_cnt == 8'd8)
                    ev_ts2_pad8 = 1'b1;
                if (kind == 8'h11 && rx_ts_link != K_PAD && rx_ts_lane == K_PAD && r_cnt >= 8'd2) begin
                    ev_link = rx_ts_link; ev_lw_accept = 1'b1;
                end
                if (kind == 8'h11 && rx_ts_link != K_PAD && rx_ts_link == ev_link &&
                    rx_ts_lane != K_PAD && r_cnt >= 8'd2)
                    ev_lw_accept2 = 1'b1;
                if (kind == 8'h22 && rx_ts_link != K_PAD && r_cnt >= 8'd2)
                    ev_ts2_link2 = 1'b1;
                if (kind == 8'h22 && rx_ts_link != K_PAD && rx_ts_lane != K_PAD && r_cnt >= 8'd8)
                    ev_ts2_match8 = 1'b1;
            end
        end
    endtask

    // ==================================================================
    // 主状态机
    // ==================================================================
    integer n;
    initial begin
        st = S_EI; q_wr = 0; q_rd = 0;
        tx_lfsr = 16'hFFFF; rx_lfsr = 16'hFFFF;
        tx_skp_cnt = 40'd0;
        rx_in_ts = 1'b0; rx_ts_idx = 5'd0;
        r_kind_q = 8'h00; r_link_q = 8'h00; r_lane_q = 8'h00; r_tc_q = 8'h00; r_cnt = 8'd0;
        rx_ts_nfts = 8'h00; peer_nfts = 8'hFF;
        pipe_tx_data = 16'h0000; pipe_tx_charisk = 2'b00; pipe_tx_elec_idle = 1'b1;
        ev_ts2_pad8 = 0; ev_lw_accept = 0; ev_lw_accept2 = 0; ev_ts2_link2 = 0; ev_ts2_match8 = 0; ev_link = 8'h00;
        lw1_cnt = 8'd0; cpl_ts2_sent = 8'd0;
    end

    reg [3:0] st_d = 4'hF;
    reg seen_com;
    initial seen_com = 1'b0;

    always @(posedge pipe_clk or negedge pipe_rst_n) begin
        if (!pipe_rst_n) begin
            st <= S_EI; q_wr = 0; q_rd = 0;
            pipe_tx_elec_idle <= 1'b1;
            pipe_tx_data <= 16'h0000; pipe_tx_charisk <= 2'b00;
            ev_ts2_pad8 = 0; ev_lw_accept = 0; ev_lw_accept2 = 0; ev_ts2_link2 = 0; ev_ts2_match8 = 0;
            seen_com = 1'b0; st_d = 4'hF; lw1_cnt = 8'd0; cpl_ts2_sent = 8'd0;
        end else begin
            ev_ts2_pad8 = 1'b0; ev_lw_accept = 1'b0;
            ev_lw_accept2 = 1'b0; ev_ts2_link2 = 1'b0; ev_ts2_match8 = 1'b0;

            // ---------- 接收解析 ----------
            if (pipe_rx_valid) begin
                rx_sym(pipe_rx_data[7:0],  pipe_rx_charisk[0]);
                rx_sym(pipe_rx_data[15:8], pipe_rx_charisk[1]);
                if (!seen_com) begin
                    // S_EI 下只在见到 COM 后启动
                end
            end

            // ---------- 状态转移 ----------
            if (st != st_d) begin
                $display("[%t] RESP: st %02h -> %02h (ev: t2pad8=%b lw_acc=%b ln_acc=%b cpl8=%b link=%02h)",
                         $time, st_d, st, ev_ts2_pad8, ev_lw_accept, ev_ts2_link2, ev_ts2_match8, ev_link);
                st_d = st;
            end

            case (st)
                S_EI: begin
                    pipe_tx_elec_idle <= 1'b1;
                    if (rx_in_ts && pipe_rx_valid) begin
                        // 对端开始发 TS -> 进入 Polling 应答
                        st <= S_POLL_T1;
                        pipe_tx_elec_idle <= 1'b0;
                        q_wr = q_rd;                 // 清发送队列
                        tx_lfsr = 16'hFFFF;
                        tx_skp_cnt = 40'd0;
                    end
                end

                S_POLL_T1: begin
                    if (ev_ts2_pad8) st <= S_CFG_T2;
                end

                S_CFG_T2: begin
                    if (ev_lw_accept) begin
                        st <= S_CFG_LW1; lw1_cnt = 8'd0;
                    end
                end

                S_CFG_LW1: begin
                    if (lw1_cnt >= LW1_TS1S) st <= S_CFG_LW2;
                end

                S_CFG_LW2: begin
                    if (ev_lw_accept2) st <= S_CFG_LN;
                end

                S_CFG_LN: begin
                    if (ev_ts2_link2) begin
                        st <= S_COMPLETE; cpl_ts2_sent = 8'd0;
                    end
                end

                S_COMPLETE: begin
                    // Spec 4.2.6.3.5: 收到 8 个连续匹配 TS2 且首个之后发满 16 个 TS2
                    if (ev_ts2_match8 && cpl_ts2_sent >= 8'd16) st <= S_L0;
                end

                S_L0: ;
                default: st <= S_EI;
            endcase

            // ---------- 发送填充 ----------
            if (q_wr == q_rd) begin
                case (st)
                    S_POLL_T1:  enqueue_ts(K_PAD, K_PAD, TS1_ID);
                    S_CFG_T2:   enqueue_ts(K_PAD, K_PAD, TS2_ID);
                    S_CFG_LW1:  begin
                        enqueue_ts(K_PAD, K_PAD, TS1_ID);
                        lw1_cnt = lw1_cnt + 8'd1;
                    end
                    S_CFG_LW2:  enqueue_ts(ev_link, K_PAD, TS1_ID);
                    S_CFG_LN:   enqueue_ts(ev_link, 8'h00, TS1_ID);
                    S_COMPLETE: begin
                        enqueue_ts(ev_link, 8'h00, TS2_ID);
                        cpl_ts2_sent = cpl_ts2_sent + 8'd1;
                    end
                    S_L0: begin
                        if (tx_skp_cnt >= 40'd1350) begin
                            enqueue_sym(K_COM, 1'b1, 1'b0, 1'b0);
                            enqueue_sym(K_SKP, 1'b1, 1'b0, 1'b0);
                            enqueue_sym(K_SKP, 1'b1, 1'b0, 1'b0);
                            enqueue_sym(K_SKP, 1'b1, 1'b0, 1'b0);
                            tx_skp_cnt = 40'd0;
                        end else begin
                            enqueue_sym(8'h00, 1'b0, 1'b1, 1'b0);
                            enqueue_sym(8'h00, 1'b0, 1'b1, 1'b0);
                        end
                    end
                    default: ;
                endcase
            end

            // ---------- 发送弹出 ----------
            if (st == S_EI) begin
                pipe_tx_data      <= 16'h0000;
                pipe_tx_charisk   <= 2'b00;
                pipe_tx_elec_idle <= 1'b1;
            end else begin
                pipe_tx_elec_idle <= 1'b0;
                if (q_rd != q_wr) begin
                    pipe_tx_data    <= q[q_rd][7:0];
                    pipe_tx_charisk <= {q[q_rd][8], q[q_rd][8]};
                    q_rd = (q_rd + 1) & 31;
                    if (1) begin
                        pipe_tx_data[15:8] <= q[q_rd][7:0];
                        pipe_tx_charisk[1] <= q[q_rd][8];
                        q_rd = (q_rd + 1) & 31;
                    end
                end
            end
        end
    end

endmodule
