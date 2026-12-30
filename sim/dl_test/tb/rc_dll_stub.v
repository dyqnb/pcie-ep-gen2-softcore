//-----------------------------------------------------------------------------
// rc_dll_stub.v -- 行为 mini-RC (仅仿真): 下游训练应答器 + DLL FC + RC 事务发起
//
// P4x 事务序列 (dl_active 后): CfgRd0(VID/DID,tag0) -> CfgWr0 x4 配置 MSI Cap
//   (MsgCtrl En+64bit/MsgAddrLo/Hi/MsgData) -> MemWr0 BAR0 word15 敲 doorbell
//   -> MemRd0 word15 (tag1) 读回 -> 校验 EP 的 MSI posted MemWr (addr/data)
//   = PASS (cfgd_ok && memrd_ok && msi_ok)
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
`include "pcie_ep_params.vh"

module rc_dll_stub #(  // ep_resp_stub 训练引擎 + DLL/TL 层扩展
    parameter SCRAM     = 1,           // 0: TX 不扰码 (对 SCRAM_EN=0 的对端)
    parameter [15:0] VENDOR_ID = `PCIE_VENDOR_ID,   // 与 tl_cfg 默认参数一致
    parameter [15:0] DEVICE_ID = `PCIE_DEVICE_ID
) (
    input  wire        pipe_clk,
    input  wire        pipe_rst_n,

    // Gen2 版: 32-bit PIPE (每拍 4 符号, byte0 在 [7:0] 先发)
    output reg  [31:0] pipe_tx_data,
    output reg  [3:0]  pipe_tx_charisk,
    output reg         pipe_tx_elec_idle,
    output wire        pipe_tx_compliance,
    output wire        pipe_tx_detect_rx,
    output wire [1:0]  pipe_powerdown,

    input  wire [31:0] pipe_rx_data,
    input  wire [3:0]  pipe_rx_charisk,
    input  wire        pipe_rx_valid,
    input  wire        pipe_rx_elec_idle,
    input  wire [2:0]  pipe_rx_status,
    input  wire        pipe_phy_status,
    output wire        pipe_rx_polarity,

    output wire        link_up,
    output reg  [5:0]  ltssm_state,
    // DLL/TL 验证状态
    output wire        stub_pass,         // CplD 数据通路已验证 (LCRC+seq+内容)
    output wire        stub_cfgrd_sent,   // CfgRd 已发出
    output wire        stub_dl_active     // stub 的 DLL 已激活
);

`include "dl_crc.vh"
    localparam [7:0] K_COM=8'hBC, K_PAD=8'hF7, K_SKP=8'h1C,
                     TS1_ID=8'h4A, TS2_ID=8'h45;
    localparam [8:0] OS_COM  = 9'h1BC, OS_SKP = 9'h11C;

    // ---- 状态 ----
    localparam [3:0] S_EI=4'd0, S_POLL_T1=4'd1, S_CFG_T2=4'd2,
                     S_CFG_LW1=4'd3, S_CFG_LW2=4'd6, S_CFG_LN=4'd4,
                     S_COMPLETE=4'd5, S_L0=4'd7,
                     S_REC_LOCK=4'd8, S_REC_CFG=4'd9;
    // 上游 Linkwidth.Start: 先发 TS1(PAD,PAD) (Spec 4.2.6.3.1.2)，
    // Xilinx RP 的 0x26 子状态等的就是它；收满 LW1_TS1S 个后再转 TS1(Link,PAD)
    localparam integer LW1_TS1S = 48;
    reg [3:0] st;
    reg       rec_done;
    reg [7:0] rec_ts_cnt;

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
            if (!SCRAM) begin
                out = val;                             // 直通 (两侧均不扰码)
            end else if (k && val == K_COM) begin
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
    reg        ev_ts1_pad2;    // 2 个连续 TS1(PAD,PAD) -- EP LW.Start
    reg        ev_ts1_link2;   // 2 个连续 TS1(Link,PAD) -- EP LW.Accept
    reg        ev_ts1_link0;   // 2 个连续 TS1(Link,0) -- EP LN.Wait
    localparam [7:0] AS_LINK = 8'h10;  // 下游分配的链路号
    reg [7:0]  cpl_ts2_sent;   // Complete 阶段已发送的 TS2 数 (Spec: 首个收到后须发满 16 个)

    // ==================================================================
    // DLL 层扩展 (L0 后的 FC 初始化 / TLP / ACK 验证)
    // ==================================================================
    reg        dll_fi1_sent;       // 自己的 InitFC1 三件套发完
    reg [1:0]  dll_ch;             // 当前 InitFC 通道序号
    reg        dll_fi2_sent;       // 自己的 InitFC2 三件套发完
    reg        dll_active;         // stub 侧 DL 激活
    reg        dll_cfgrd;          // CfgRd 已发
    reg [11:0] dll_seq;            // stub TLP 序号
    reg [9:0]  dll_gap;            // DLL 帧间隔计数
    reg [2:0]  ep_fc1_bm;          // EP 的 InitFC1 通道位图
    reg        ep_ifc2_seen;       // EP 的 InitFC2 已收到
    reg        pass_flag;
    reg [15:0] dllp_cnt;
    reg  [47:0] dll_frame;         // 当前 DLLP 帧内容 (blocking 组装)
    reg        dll_send;           // 有 DLLP 待发
    // TLP 发送缓冲 (最长帧: 3DW 头 + 1DW 数据 = 24 项)
    reg [8:0]  tlpx_mem [0:31];
    reg [5:0]  tlpx_len;
    reg        tlpx_pend;
    // RC 事务状态
    localparam [31:0] MSI_ADDR = 32'hC000_0000;
    localparam [15:0] MSI_DATA = 16'h00A5;
    reg        cfgd_ok;             // CfgRd(tag0) 的 CplD 已验证
    reg        memrd_ok;            // MemRd(tag1) 读回 CAFE0001 已验证
    reg        msi_ok;              // EP 的 MSI posted MemWr 已验证
    reg        cfgwr_ok;            // E39: CfgWr0 各回一个 Cpl(SC) 已验证
    reg        bar_size_ok;         // E41: BAR0 写 FFFFFFFF 读回 FFFFF000 已验证
    reg        ro_bar_ok;           // E49: ROM BAR (0x30) 写 FFFFFFFF 读回 00000000 已验证
    reg        ext_cfg_ok;          // E51: 扩展配置空间 0x100/0xFFC 读返 0 且写 0x110 不污染 BAR0
    reg        ur_ok;               // E39: Fn!=0 CfgRd0 回 Cpl(UR) 已验证
    reg [3:0]  cfgwr_cpl_cnt;
    reg [4:0]  tx_step;
    reg        ack_pend;            // 收到 EP 的 TLP -> 回 ACK (RC 侧义务)
    reg [11:0] ack_seq;
    // 接收捕获 (descramble 后的 d 流)
    reg [1:0]  cap_st;
    reg [2:0]  dcnt;
    reg [7:0]  dmem [0:5];
    reg [7:0]  tmem [0:39];
    reg [7:0]  tcnt;
    reg [31:0] crc_a, crc_b;
    reg [7:0]  lag0, lag1, lag2, lag3;
    integer    ufc_cnt;
    reg [11:0] next_rcv_seq_c = 12'd0;
    assign stub_pass = pass_flag;
    assign stub_cfgrd_sent = dll_cfgrd;
    assign stub_dl_active = dll_active;

    // DLLP 帧组装 (E47 Spec §3.4.3 Fig 3-13 精确打包):
    //   ACK/NAK (b0[7:5]==0): b1=0, b2={4'b0, seq[11:8]}, b3=seq[7:0]
    //   InitFC/UpdateFC:      b1={2'b00, hdr[7:2]}, b2={hdr[1:0], 2'b00, dat[11:8]}, b3=dat[7:0]
    function [47:0] mk_dllp_bits;
        input [7:0] b0;
        input [11:0] hdr_fc;
        input [11:0] dat_fc;
        reg [7:0] fb1, fb2, fb3;
        begin
            if (b0[7:5] == 3'b000) begin
                fb1 = 8'h00;
                fb2 = {4'b0000, dat_fc[11:8]};
                fb3 = dat_fc[7:0];
            end else begin
                fb1 = {2'b00, hdr_fc[7:2]};
                fb2 = {hdr_fc[1:0], 2'b00, dat_fc[11:8]};
                fb3 = dat_fc[7:0];
            end
            mk_dllp_bits = {crc16_dllp({fb3, fb2, fb1, b0}), fb3, fb2, fb1, b0};
        end
    endfunction

    // 构造 3DW + 可选 1DW 数据的请求 TLP 帧 (CfgRd/CfgWr/MemRd/MemWr)
    // dw2: Cfg=寄存器字节偏移 (DW2[11:2]=DW号); Mem=低 32 位地址
    task mk_req;
        input [7:0]  ftype_b3;
        input [31:0] dw2;
        input [7:0]  tag;
        input [31:0] wdata;
        input        wr;
        reg [31:0] lc;
        integer ci, ilen;
        begin
            tlpx_mem[0]  = {1'b1, 8'hFB};
            tlpx_mem[1]  = {1'b0, {4'h0, dll_seq[11:8]}};
            tlpx_mem[2]  = {1'b0, dll_seq[7:0]};
            // 勘误 E31: TLP 头/数据改为真实线序 (DW 内 MSB 字节先传, 与 RP 帧
            // 及 tl_cfg E27 之后的解析一致)。旧实现 DW 内反排 (len 在首字节,
            // Fmt/Type 在末字节), 只与旧 tl_cfg 对称成立。
            tlpx_mem[3]  = {1'b0, ftype_b3};
            tlpx_mem[4]  = {1'b0, 8'h00};
            tlpx_mem[5]  = {1'b0, 8'h00};
            tlpx_mem[6]  = {1'b0, 8'h01};
            tlpx_mem[7]  = {1'b0, 8'h00};      // byte4 = ReqID[15:8]
            tlpx_mem[8]  = {1'b0, 8'h00};      // byte5 = ReqID[7:0]
            tlpx_mem[9]  = {1'b0, tag};        // byte6 = Tag
            tlpx_mem[10] = {1'b0, 8'h0F};      // byte7 = {LBE=0, FBE=F} (Spec)
            tlpx_mem[11] = {1'b0, dw2[31:24]};
            tlpx_mem[12] = {1'b0, dw2[23:16]};
            tlpx_mem[13] = {1'b0, dw2[15:8]};
            tlpx_mem[14] = {1'b0, dw2[7:0]};
            ilen = 15;
            if (wr) begin
                // E50: Spec §2.2.1 TLP 数据载荷为 Little-Endian (byte0=wdata[7:0] 首发)
                tlpx_mem[15] = {1'b0, wdata[7:0]};
                tlpx_mem[16] = {1'b0, wdata[15:8]};
                tlpx_mem[17] = {1'b0, wdata[23:16]};
                tlpx_mem[18] = {1'b0, wdata[31:24]};
                ilen = 19;
            end
            lc = 32'hFFFFFFFF;
            for (ci = 1; ci < ilen; ci = ci + 1)
                lc = crc32_byte(lc, tlpx_mem[ci][7:0]);
            lc = ~lc;
            tlpx_mem[ilen+0] = {1'b0, lc[7:0]};
            tlpx_mem[ilen+1] = {1'b0, lc[15:8]};
            tlpx_mem[ilen+2] = {1'b0, lc[23:16]};
            tlpx_mem[ilen+3] = {1'b0, lc[31:24]};
            tlpx_mem[ilen+4] = {1'b1, 8'hFD};
            tlpx_len  = ilen + 5;
            tlpx_pend = 1;
            dll_seq   = dll_seq + 12'd1;
        end
    endtask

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
                $display("[%t] STUBCOM: rx_lfsr=%04h", $time, rx_lfsr);
                d = sym; rx_lfsr = 16'hFFFF;
                rx_in_ts = 1'b1; rx_ts_idx = 5'd1;
            end else if (is_skp) begin
                d = sym;
                rx_in_ts = 1'b0;          // SKP 打断 TS 序列
            end else begin
                if (k || rx_in_ts || !SCRAM) d = sym;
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
                // ---- DLL 层捕获 (L0 后的 DLLP/TLP; TS 内符号跳过) ----
                if (!rx_in_ts) begin
                    if (cap_st == 2'd0) begin
                        if (k && d == 8'h5C) begin
                            cap_st = 2'd1; dcnt = 0;
                            $display("[%t] STUB: SDP seen, rx_lfsr=%04h", $time, rx_lfsr);
                        end
                        else if (k && d == 8'hFB) begin
                            cap_st = 2'd2; tcnt = 0;
                            crc_a = 32'hFFFFFFFF; crc_b = 32'hFFFFFFFF;
                            lag0 = 0; lag1 = 0; lag2 = 0; lag3 = 0;
                        end
                    end else if (cap_st == 2'd1) begin
                        if (k && d == 8'hFD) begin
                            cap_st = 2'd0;
                            if (dcnt == 3'd6 &&
                                {dmem[5], dmem[4]} ==
                                crc16_dllp({dmem[3], dmem[2], dmem[1], dmem[0]})) begin
                                dllp_cnt = dllp_cnt + 1;
                                if (dmem[0][7:6] == 2'b01 && dmem[0][2:0] == 3'b000) begin
                                    // EP InitFC1
                                    case (dmem[0][5:4])
                                        2'd0: ep_fc1_bm[0] = 1'b1;
                                        2'd1: ep_fc1_bm[1] = 1'b1;
                                        2'd2: ep_fc1_bm[2] = 1'b1;
                                    endcase
                                end else if (dmem[0][7:6] == 2'b11 && dmem[0][2:0] == 3'b000) begin
                                    if (!ep_ifc2_seen) begin
                                        ep_ifc2_seen = 1;
                                        $display("[%t] STUB: EP InitFC2 received", $time);
                                    end
                                end else if (dmem[0][7:6] == 2'b10 && dmem[0][2:0] == 3'b000) begin
                                    ufc_cnt = ufc_cnt + 1;
                                    $display("[%t] STUB: EP UpdateFC ch=%0d h=%03h d=%03h cnt=%0d",
                                             $time, dmem[0][5:4],
                                             {dmem[1], dmem[2][7:4]}, {dmem[2][3:0], dmem[3]}, ufc_cnt);
                                end else if (dmem[0][7:4] == 4'h0) begin
                                    // ACK: 我们的 CfgRd 被确认 (中间检查点, PASS 判据是 CplD)
                                    $display("[%t] STUB: *** ACK RECEIVED seq=%0d bytes=%02x %02x %02x %02x %02x %02x ***",
                                             $time, {dmem[2][3:0], dmem[3]},
                                             dmem[0], dmem[1], dmem[2], dmem[3], dmem[4], dmem[5]);
                                end
                            end else begin
                                $display("[%t] STUB: DLLP CRC BAD cnt=%0d: %02x %02x %02x %02x %02x %02x calc=%04h",
                                         $time, dcnt, dmem[0], dmem[1], dmem[2],
                                         dmem[3], dmem[4], dmem[5],
                                         crc16_dllp({dmem[3], dmem[2], dmem[1], dmem[0]}));
                            end
                        end else if (dcnt < 6) begin
                            dmem[dcnt] = d;
                            dcnt = dcnt + 1;
                        end
                    end else begin
                        if (k && d == 8'hFD) begin
                            cap_st = 2'd0;
                            if (!(tcnt >= 18 && tcnt <= 39 &&   // E39: 0 数据 Cpl=18B
                                  {tmem[tcnt-1], tmem[tcnt-2], tmem[tcnt-3], tmem[tcnt-4]} == ~crc_b)) begin
                            begin
                                $display("[%t] STUB: TLP LCRC BAD (len=%0d)", $time, tcnt);
                                $display("         bytes: %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x",
                                    tmem[0],tmem[1],tmem[2],tmem[3],tmem[4],tmem[5],
                                    tmem[6],tmem[7],tmem[8],tmem[9],tmem[10],tmem[11]);
                                $display("                %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x",
                                    tmem[12],tmem[13],tmem[14],tmem[15],tmem[16],tmem[17],
                                    tmem[18],tmem[19],tmem[20],tmem[21],tmem[22],tmem[23]);
                                $display("                %02x %02x %02x %02x %02x %02x %02x %02x",
                                    tmem[24],tmem[25],tmem[26],tmem[27],tmem[28],tmem[29],
                                    tmem[30],tmem[31]);
                            end
                            end else if ({tmem[0][3:0], tmem[1]} != next_rcv_seq_c &&
                                         (next_rcv_seq_c - {tmem[0][3:0], tmem[1]}) < 12'h800) begin
                                // 重复帧 (dl_tx 重放): 重发 ACK, 不计数
                                ack_pend = 1'b1;
                                ack_seq  = {tmem[0][3:0], tmem[1]};
                                $display("[%t] STUB: dup TLP seq=%0d (replay) -> re-ACK",
                                         $time, ack_seq);
                            end else begin
                                next_rcv_seq_c = next_rcv_seq_c + 12'd1;
                                ack_pend = 1'b1;
                                ack_seq  = {tmem[0][3:0], tmem[1]};
                                if (tmem[2] == 8'h4A) begin
                                    // CplD (Spec 2.0 Fig 2-23 + §2.2.1 Little-Endian payload):
                                    // data_le = {tmem[17], tmem[16], tmem[15], tmem[14]}
                                    if (tmem[12] == 8'h00) begin
                                        if (tmem[8] == 8'h00 && tmem[9] == 8'd4 &&
                                            {tmem[17], tmem[16], tmem[15], tmem[14]} ==
                                                {DEVICE_ID, VENDOR_ID}) begin
                                            cfgd_ok = 1'b1;
                                            $display("[%t] STUB: *** CfgRd CplD VERIFIED LE=%08x (wire %02x_%02x_%02x_%02x) ***",
                                                     $time, {tmem[17], tmem[16], tmem[15], tmem[14]},
                                                     tmem[14], tmem[15], tmem[16], tmem[17]);
                                        end else
                                            $display("[%t] STUB: CfgRd CplD BAD bc=%02x%02x LE=%08x (exp=%08x)",
                                                     $time, tmem[8], tmem[9],
                                                     {tmem[17], tmem[16], tmem[15], tmem[14]},
                                                     {DEVICE_ID, VENDOR_ID});
                                    end else if (tmem[12] == 8'h01) begin
                                        if (tmem[8] == 8'h00 && tmem[9] == 8'd4 &&
                                            {tmem[17], tmem[16], tmem[15], tmem[14]} == 32'hCAFE_0001) begin
                                            memrd_ok = 1'b1;
                                            $display("[%t] STUB: *** MemRd CplD VERIFIED LE=CAFE_0001 (BAR0 读回) ***", $time);
                                        end else
                                            $display("[%t] STUB: MemRd CplD BAD bc=%02x%02x LE=%08x (exp=CAFE_0001)",
                                                     $time, tmem[8], tmem[9],
                                                     {tmem[17], tmem[16], tmem[15], tmem[14]});
                                    end else if (tmem[12] == 8'h02) begin
                                        if (tmem[8] == 8'h00 && tmem[9] == 8'd4 &&
                                            {tmem[17], tmem[16], tmem[15], tmem[14]} == 32'hFFFF_F000) begin
                                            bar_size_ok = 1'b1;
                                            $display("[%t] STUB: *** BAR0 SIZING VERIFIED mask=FFFF_F000 (4KB) ***", $time);
                                        end else
                                            $display("[%t] STUB: BAR0 SIZING BAD LE=%08x (exp=FFFF_F000)",
                                                     $time, {tmem[17], tmem[16], tmem[15], tmem[14]});
                                    end else if (tmem[12] == 8'h04) begin
                                        if (tmem[8] == 8'h00 && tmem[9] == 8'd4 &&
                                            {tmem[17], tmem[16], tmem[15], tmem[14]} == 32'h0000_0000) begin
                                            ro_bar_ok = 1'b1;
                                            $display("[%t] STUB: *** ROM BAR RO VERIFIED LE=0000_0000 (E49 OK) ***", $time);
                                        end else
                                            $display("[%t] STUB: ROM BAR RO BAD LE=%08x (exp=0000_0000)",
                                                     $time, {tmem[17], tmem[16], tmem[15], tmem[14]});
                                    end else if (tmem[12] == 8'h05) begin
                                        if (tmem[8] == 8'h00 && tmem[9] == 8'd4 &&
                                            {tmem[17], tmem[16], tmem[15], tmem[14]} == 32'h0000_0000) begin
                                            ext_cfg_ok = 1'b1;
                                            $display("[%t] STUB: *** EXT CFG 0x100 VERIFIED LE=0000_0000 (E51 OK) ***", $time);
                                        end else
                                            $display("[%t] STUB: EXT CFG 0x100 BAD LE=%08x (exp=0000_0000)",
                                                     $time, {tmem[17], tmem[16], tmem[15], tmem[14]});
                                    end else
                                        $display("[%t] STUB: CplD tag=%02x (未知请求)", $time, tmem[12]);
                                end else if (tmem[2] == 8'h0A) begin
                                    // E39/E52: Cpl (无数据) -- byte6=tmem[8]: 00=SC, 20=UR; byte7=tmem[9]=BC(4)
                                    if (tmem[8][7:5] == 3'b001 && tmem[9] == 8'd4) begin
                                        ur_ok = 1'b1;
                                        $display("[%t] STUB: *** Cpl(UR) VERIFIED tag=%02x Status=%02x BC=%0d CplID=%02x%02x ***",
                                                 $time, tmem[12], tmem[8], tmem[9], tmem[6], tmem[7]);
                                    end else if (tmem[8][7:5] == 3'b000) begin
                                        cfgwr_cpl_cnt = cfgwr_cpl_cnt + 1;
                                        $display("[%t] STUB: *** CfgWr Cpl(SC) VERIFIED cnt=%0d tag=%02x ***",
                                                 $time, cfgwr_cpl_cnt, tmem[12]);
                                        if (cfgwr_cpl_cnt >= 8) cfgwr_ok = 1'b1;
                                    end
                                end else if (tmem[2] == 8'h40 || tmem[2] == 8'h60) begin
                                    // EP posted MemWr: 期望 MSI (addr=MSI_ADDR, LE data={0,MSI_DATA})
                                    if ({tmem[10], tmem[11], tmem[12], tmem[13]} == MSI_ADDR &&
                                        {tmem[17], tmem[16], tmem[15], tmem[14]} == {16'h0000, MSI_DATA}) begin
                                        msi_ok = 1'b1;
                                        $display("[%t] STUB: *** MSI VERIFIED addr=%08x LE=%08x ***",
                                                 $time, {tmem[10], tmem[11], tmem[12], tmem[13]},
                                                 {tmem[17], tmem[16], tmem[15], tmem[14]});
                                    end else
                                        $display("[%t] STUB: posted MemWr BAD addr=%08x LE=%08x (exp %08x/%08x)",
                                                 $time, {tmem[10], tmem[11], tmem[12], tmem[13]},
                                                 {tmem[17], tmem[16], tmem[15], tmem[14]},
                                                 MSI_ADDR, {16'h0000, MSI_DATA});
                                end else
                                    $display("[%t] STUB: TLP OK seq=%0d ftype=%02x (未分类)",
                                             $time, next_rcv_seq_c - 12'd1, tmem[5]);
                                if (cfgd_ok && memrd_ok && msi_ok && cfgwr_ok && bar_size_ok && ro_bar_ok && ext_cfg_ok && ur_ok)
                                    pass_flag = 1'b1;
                            end
                        end else if (tcnt < 40) begin
                            tmem[tcnt] = d;
                            tcnt = tcnt + 1;
                            if (!k) begin
                                crc_a = crc32_byte(crc_a, d);
                                if (tcnt >= 5) crc_b = crc32_byte(crc_b, lag0);  // 跳过 lag 前 4 个零字节
                                lag0 = lag1; lag1 = lag2; lag2 = lag3; lag3 = d;
                            end
                        end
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

                // ---- 事件判定 (下游角色: 与上游 EP 的状态序列配对) ----
                if (kind == 8'h22 && rx_ts_link == K_PAD && rx_ts_lane == K_PAD && r_cnt == 8'd8)
                    ev_ts2_pad8 = 1'b1;                       // EP Polling.Config
                if (kind == 8'h11 && rx_ts_link == K_PAD && rx_ts_lane == K_PAD && r_cnt == 8'd2)
                    ev_ts1_pad2 = 1'b1;                       // EP Cfg.LW.Start (TS1 PAD,PAD)
                if (kind == 8'h11 && rx_ts_link == AS_LINK && rx_ts_lane == K_PAD && r_cnt >= 8'd2)
                    ev_ts1_link2 = 1'b1;                      // EP Cfg.LW.Accept (TS1 Link,PAD)
                if (kind == 8'h11 && rx_ts_link == AS_LINK && rx_ts_lane == 8'h00 && r_cnt >= 8'd2)
                    ev_ts1_link0 = 1'b1;                      // EP Cfg.LN.Wait (TS1 Link,0)
                if (kind == 8'h22 && rx_ts_link == AS_LINK && rx_ts_lane == 8'h00 && r_cnt >= 8'd2)
                    ev_ts2_link2 = 1'b1;                      // EP Cfg.Complete 开始
                if (kind == 8'h22 && rx_ts_link == AS_LINK && rx_ts_lane == 8'h00 && r_cnt >= 8'd8)
                    ev_ts2_match8 = 1'b1;                     // EP Complete 收满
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
        pipe_tx_data = 32'h0000_0000; pipe_tx_charisk = 4'b0000; pipe_tx_elec_idle = 1'b1;
        ev_ts2_pad8 = 0; ev_lw_accept = 0; ev_lw_accept2 = 0; ev_ts2_link2 = 0; ev_ts2_match8 = 0; ev_link = 8'h00;
        lw1_cnt = 8'd0; cpl_ts2_sent = 8'd0;
        dll_fi1_sent = 0; dll_ch = 0; dll_fi2_sent = 0; dll_active = 0;
        dll_cfgrd = 0; dll_seq = 0; dll_gap = 0; ep_fc1_bm = 0;
        ep_ifc2_seen = 0; pass_flag = 0; dllp_cnt = 0;
        dll_send = 0; tlpx_pend = 0;
        cap_st = 0; dcnt = 0; tcnt = 0;
        crc_a = 32'hFFFFFFFF; crc_b = 32'hFFFFFFFF;
        lag0 = 0; lag1 = 0; lag2 = 0; lag3 = 0;
        ufc_cnt = 0;
        cfgd_ok = 0; memrd_ok = 0; msi_ok = 0; tx_step = 0; tlpx_len = 0;
        ack_pend = 0; ack_seq = 0;
        rec_done = 0; rec_ts_cnt = 8'd0;
        cfgwr_ok = 0; cfgwr_cpl_cnt = 0;
        bar_size_ok = 0; ro_bar_ok = 0; ext_cfg_ok = 0; ur_ok = 0;
    end

    reg [3:0] st_d = 4'hF;
    reg seen_com;
    initial seen_com = 1'b0;

    always @(posedge pipe_clk or negedge pipe_rst_n) begin
        if (!pipe_rst_n) begin
            st <= S_EI; q_wr = 0; q_rd = 0;
            pipe_tx_elec_idle <= 1'b1;
            pipe_tx_data <= 32'h0000_0000; pipe_tx_charisk <= 4'b0000;
            ev_ts2_pad8 = 0; ev_lw_accept = 0; ev_lw_accept2 = 0; ev_ts2_link2 = 0; ev_ts2_match8 = 0;
            ev_ts1_pad2 = 0; ev_ts1_link2 = 0;
            seen_com = 1'b0; st_d = 4'hF; lw1_cnt = 8'd0; cpl_ts2_sent = 8'd0;
            dll_fi1_sent = 0; dll_ch = 0; dll_fi2_sent = 0; dll_active = 0;
            dll_cfgrd = 0; dll_seq = 0; dll_gap = 0; ep_fc1_bm = 0;
            ep_ifc2_seen = 0; pass_flag = 0; dll_send = 0; tlpx_pend = 0;
            cap_st = 0; dcnt = 0; tcnt = 0;
            cfgd_ok = 0; memrd_ok = 0; msi_ok = 0; tx_step = 0; tlpx_len = 0;
            ack_pend = 0; ack_seq = 0;
            cfgwr_ok = 0; cfgwr_cpl_cnt = 0;
            bar_size_ok = 0; ro_bar_ok = 0; ext_cfg_ok = 0; ur_ok = 0;
        end else begin
            ev_ts2_pad8 = 1'b0; ev_lw_accept = 1'b0;
            ev_lw_accept2 = 1'b0; ev_ts2_link2 = 1'b0; ev_ts2_match8 = 1'b0;
            ev_ts1_pad2 = 1'b0; ev_ts1_link2 = 1'b0; ev_ts1_link0 = 1'b0;

            // ---------- 接收解析 (每拍 4 符号) ----------
            if (pipe_rx_valid) begin
                rx_sym(pipe_rx_data[ 7: 0], pipe_rx_charisk[0]);
                rx_sym(pipe_rx_data[15: 8], pipe_rx_charisk[1]);
                rx_sym(pipe_rx_data[23:16], pipe_rx_charisk[2]);
                rx_sym(pipe_rx_data[31:24], pipe_rx_charisk[3]);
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
                    if (ev_ts1_pad2) begin
                        st <= S_CFG_LW1; lw1_cnt = 8'd0;
                    end
                end

                S_CFG_LW1: begin
                    // 持续发 TS1(AS_LINK, PAD) 直到 EP 的 LW.Accept (TS1 Link,PAD x2)
                    if (ev_ts1_link2) st <= S_CFG_LW2;
                end

                S_CFG_LW2: begin
                    // 持续发 TS1(AS_LINK, 0); EP 转 LN 后 (TS1 Link,0 x2) 我方以 TS2 响应
                    if (ev_ts1_link0) st <= S_CFG_LN;
                    if (ev_ts2_link2) begin
                        st <= S_COMPLETE; cpl_ts2_sent = 8'd0;
                    end
                end

                S_CFG_LN: begin
                    if (ev_ts2_link2) begin
                        st <= S_COMPLETE; cpl_ts2_sent = 8'd0;
                    end
                end

                S_COMPLETE: begin
                    // Spec 4.2.6.3.5: 收到 8 个连续匹配 TS2 且首个之后发满 16 个 TS2
                    if (cpl_ts2_sent >= 8'd16) st <= S_L0;   // EP 已见 >=8 匹配 TS2
                end

                S_L0: begin
                    // 可选 +TEST_REC: CfgRd 验证通过且 ACK 发完后主动发起 Recovery.RcvrLock
                    if ($test$plusargs("TEST_REC") && dll_active && !rec_done &&
                        tx_step == 5'd1 && cfgd_ok && !dll_send && !tlpx_pend && !ack_pend &&
                        dll_gap >= 10'd180 && q_wr == q_rd) begin
                        $display("[%t] RESP: +TEST_REC initiating Recovery.RcvrLock (TS1 Link=%02x Lane=00)", $time, AS_LINK);
                        st <= S_REC_LOCK;
                        rec_ts_cnt = 8'd0;
                    end
                end

                S_REC_LOCK: begin
                    if ((ev_ts1_link0 || ev_ts2_link2) && rec_ts_cnt >= 8'd10) begin
                        st <= S_REC_CFG;
                        rec_ts_cnt = 8'd0;
                    end
                end

                S_REC_CFG: begin
                    if (ev_ts2_match8 && rec_ts_cnt >= 8'd16) begin
                        $display("[%t] RESP: +TEST_REC Recovery done -> back to L0", $time);
                        st <= S_L0;
                        rec_done = 1'b1;
                        dll_gap  = 10'd0;
                    end
                end
                default: st <= S_EI;
            endcase

            // ---------- 发送填充 ----------
            if (q_wr == q_rd) begin
                case (st)
                    S_POLL_T1:  enqueue_ts(K_PAD, K_PAD, TS1_ID);
                    S_CFG_T2:   enqueue_ts(K_PAD, K_PAD, TS2_ID);
                    S_CFG_LW1:  enqueue_ts(AS_LINK, K_PAD, TS1_ID);
                    S_CFG_LW2:  enqueue_ts(AS_LINK, 8'h00, TS1_ID);
                    S_CFG_LN:   enqueue_ts(AS_LINK, 8'h00, TS2_ID);
                    S_COMPLETE: begin
                        enqueue_ts(AS_LINK, 8'h00, TS2_ID);
                        cpl_ts2_sent = cpl_ts2_sent + 8'd1;
                    end
                    S_REC_LOCK: begin
                        enqueue_ts(AS_LINK, 8'h00, TS1_ID);
                        rec_ts_cnt = rec_ts_cnt + 8'd1;
                    end
                    S_REC_CFG: begin
                        enqueue_ts(AS_LINK, 8'h00, TS2_ID);
                        rec_ts_cnt = rec_ts_cnt + 8'd1;
                    end
                    S_L0: begin
                        // ---- DLL 帧调度 (优先于空闲; 队列 32 深可容 20 字节 TLP) ----
                        if (dll_send) begin
                            // 帧前插入 SKP OS: COM 复位对端解扰器, 保证帧首相位对齐
                            enqueue_sym(8'hBC, 1'b1, 1'b0, 1'b0);
                            enqueue_sym(8'h1C, 1'b1, 1'b0, 1'b0);
                            enqueue_sym(8'h1C, 1'b1, 1'b0, 1'b0);
                            enqueue_sym(8'h1C, 1'b1, 1'b0, 1'b0);
                            tx_skp_cnt = 40'd0;
                            if (tlpx_pend) begin
                                for (n = 0; n < tlpx_len; n = n + 1)
                                    enqueue_sym(tlpx_mem[n][7:0], tlpx_mem[n][8], 1'b1, 1'b0);
                                tlpx_pend = 0;
                                dll_send = 0;
                                dll_gap = 0;
                            end else begin
                                // DLLP 帧: SDP(K) b0..b5 END(K) (Spec 4.2.2: 8b/10b 8 符号)
                                enqueue_sym(8'h5C, 1'b1, 1'b0, 1'b0);
                                enqueue_sym(dll_frame[7:0],   1'b0, 1'b1, 1'b0);
                                enqueue_sym(dll_frame[15:8],  1'b0, 1'b1, 1'b0);
                                enqueue_sym(dll_frame[23:16], 1'b0, 1'b1, 1'b0);
                                enqueue_sym(dll_frame[31:24], 1'b0, 1'b1, 1'b0);
                                enqueue_sym(dll_frame[39:32], 1'b0, 1'b1, 1'b0);
                                enqueue_sym(dll_frame[47:40], 1'b0, 1'b1, 1'b0);
                                enqueue_sym(8'hFD, 1'b1, 1'b1, 1'b0);
                                dll_send = 0;
                                dll_gap = 0;
                            end
                        end else if (dll_gap < 10'd200) begin
                            dll_gap = dll_gap + 10'd1;
                            // 间隙发扰码空闲 (4 符号/拍 -- 每拍必须填满, 否则弹出端残留旧符号)
                            enqueue_sym(8'h00, 1'b0, 1'b1, 1'b0);
                            enqueue_sym(8'h00, 1'b0, 1'b1, 1'b0);
                            enqueue_sym(8'h00, 1'b0, 1'b1, 1'b0);
                            enqueue_sym(8'h00, 1'b0, 1'b1, 1'b0);
                        end else if (!dll_active) begin
                            // FC 初始化调度
                            dll_send = 1;
                            dll_gap = 0;
                            if (!dll_fi1_sent) begin
                                // InitFC1 轮播 P->NP->Cpl (E42: P/NP HdrFC=08h,
                                // CPL 无限信用 HdrFC=00/Dat=000)
                                dll_frame = mk_dllp_bits(
                                    (dll_ch == 2'd0) ? 8'h40 :
                                    (dll_ch == 2'd1) ? 8'h50 : 8'h60,
                                    (dll_ch == 2'd2) ? 12'h000 : 12'h008,
                                    (dll_ch == 2'd2) ? 12'h000 : 12'h1B5);
                                dll_ch = dll_ch + 2'd1;
                                if (dll_ch == 2'd3) begin
                                    dll_fi1_sent = 1;      // 三件套发完一轮
                                    dll_ch = 2'd0;         // FI2 从 P 重新轮播
                                end
                            end else if (ep_fc1_bm == 3'b111 && !dll_fi2_sent) begin
                                // FI1 完成 -> FI2: InitFC2 轮播 (E42 同布局)
                                dll_frame = mk_dllp_bits(
                                    (dll_ch == 2'd0) ? 8'hC0 :
                                    (dll_ch == 2'd1) ? 8'hD0 : 8'hE0,
                                    (dll_ch == 2'd2) ? 12'h000 : 12'h008,
                                    (dll_ch == 2'd2) ? 12'h000 : 12'h1B5);
                                dll_ch = dll_ch + 2'd1;
                                if (dll_ch == 2'd3) dll_fi2_sent = 1;
                            end else if (ep_ifc2_seen) begin
                                dll_active = 1;
                                dll_send = 0;
                                $display("[%t] STUB: DLL DL_ACTIVE (EP FI2 received)", $time);
                            end else begin
                                dll_send = 0;   // 条件未齐, 回到等待
                            end
                        end else begin
                            // DL 激活: RC 事务序列推进 (一帧/步, 帧完 gap 后进下一步)
                            if (ack_pend && !tlpx_pend) begin
                                // ACK DLLP: type=00, seq 在 {b2[3:0],b3} (勘误 E30,
                                // 与 dl_rx 出/入向新布局及 RP 实测帧一致)
                                dll_frame = mk_dllp_bits(8'h00, 12'h000, ack_seq);
                                ack_pend = 0;
                                dll_send = 1;
                                dll_gap  = 0;
                            end else if (tx_step == 5'd0) begin
                                dll_cfgrd = 1;
                                mk_req(8'h04, 32'h0000_0000, 8'h00, 32'h0, 1'b0);
                                tx_step = 5'd1;
                                $display("[%t] STUB: CfgRd0 sent (seq=%0d)", $time, dll_seq-12'd1);
                            end else if (tx_step == 5'd1 && cfgd_ok) begin
                                // E49: Command 复位=0x0000, 先写 0x0006 使能 MemSpace+BusMaster
                                mk_req(8'h44, 32'h0000_0004, 8'h00, 32'h0000_0006, 1'b1);
                                tx_step = 5'd2;
                                $display("[%t] STUB: CfgWr Command=0x0006 (Mem+BM En)", $time);
                            end else if (tx_step == 5'd2) begin
                                // E52: MSI Cap 移至 0x50..0x5C (无重叠)
                                mk_req(8'h44, 32'h0000_0050, 8'h00, 32'h0081_6005, 1'b1);
                                tx_step = 5'd3;
                                $display("[%t] STUB: CfgWr MsgCtrl En (0x50)", $time);
                            end else if (tx_step == 5'd3) begin
                                mk_req(8'h44, 32'h0000_0054, 8'h00, MSI_ADDR, 1'b1);
                                tx_step = 5'd4;
                                $display("[%t] STUB: CfgWr MsgAddrLo (0x54)", $time);
                            end else if (tx_step == 5'd4) begin
                                mk_req(8'h44, 32'h0000_0058, 8'h00, 32'h0, 1'b1);
                                tx_step = 5'd5;
                                $display("[%t] STUB: CfgWr MsgAddrHi (0x58)", $time);
                            end else if (tx_step == 5'd5) begin
                                mk_req(8'h44, 32'h0000_005C, 8'h00, {16'h0000, MSI_DATA}, 1'b1);
                                tx_step = 5'd6;
                                $display("[%t] STUB: CfgWr MsgData (0x5C)", $time);
                            end else if (tx_step == 5'd6) begin
                                mk_req(8'h40, 32'h0000_003C, 8'h00, 32'hCAFE_0001, 1'b1);
                                tx_step = 5'd7;
                                $display("[%t] STUB: MemWr doorbell (BAR0 word15 = CAFE_0001)", $time);
                            end else if (tx_step == 5'd7) begin
                                mk_req(8'h00, 32'h0000_003C, 8'h01, 32'h0, 1'b0);
                                tx_step = 5'd8;
                                $display("[%t] STUB: MemRd BAR0 word15 (tag1)", $time);
                            end else if (tx_step == 5'd8 && memrd_ok) begin
                                // E41: BAR0 Sizing 探测 (写 FFFFFFFF -> 读回 FFFFF000)
                                mk_req(8'h44, 32'h0000_0010, 8'h02, 32'hFFFF_FFFF, 1'b1);
                                tx_step = 5'd9;
                                $display("[%t] STUB: CfgWr BAR0 sizing (0x10 = FFFF_FFFF)", $time);
                            end else if (tx_step == 5'd9) begin
                                // E51: 写扩展空间 0x110 不得污染基本空间 0x10 (BAR0)!
                                mk_req(8'h44, 32'h0000_0110, 8'h05, 32'h1234_5678, 1'b1);
                                tx_step = 5'd10;
                                $display("[%t] STUB: CfgWr Ext 0x110 (must not clobber BAR0)", $time);
                            end else if (tx_step == 5'd10) begin
                                mk_req(8'h04, 32'h0000_0010, 8'h02, 32'h0, 1'b0);
                                tx_step = 5'd11;
                                $display("[%t] STUB: CfgRd BAR0 mask (tag2)", $time);
                            end else if (tx_step == 5'd11 && bar_size_ok) begin
                                // E51: 读扩展空间 0x100 须返回 0x0000_0000 (绝不混叠回 0x00 VID/DID!)
                                mk_req(8'h04, 32'h0000_0100, 8'h05, 32'h0, 1'b0);
                                tx_step = 5'd12;
                                $display("[%t] STUB: CfgRd Ext 0x100 (tag5, expect 0000_0000)", $time);
                            end else if (tx_step == 5'd12 && ext_cfg_ok) begin
                                // E49: Expansion ROM BAR (0x30) 写 FFFFFFFF -> 必须读回 00000000
                                mk_req(8'h44, 32'h0000_0030, 8'h04, 32'hFFFF_FFFF, 1'b1);
                                tx_step = 5'd13;
                                $display("[%t] STUB: CfgWr ROM BAR (0x30 = FFFF_FFFF, expect RO 0)", $time);
                            end else if (tx_step == 5'd13) begin
                                mk_req(8'h04, 32'h0000_0030, 8'h04, 32'h0, 1'b0);
                                tx_step = 5'd14;
                                $display("[%t] STUB: CfgRd ROM BAR (tag4)", $time);
                            end else if (tx_step == 5'd14 && ro_bar_ok) begin
                                // E39/E52: 扫描 Function 1 -> 须回 Cpl(UR), BC=4, CplID=00:00.1
                                mk_req(8'h04, 32'h0001_0000, 8'h03, 32'h0, 1'b0);
                                tx_step = 5'd15;
                                $display("[%t] STUB: CfgRd0 Fn=1 (expect UR, tag3)", $time);
                            end
                            if (!dll_send) begin
                                if (tlpx_pend) begin
                                    // 本拍有新帧入队
                                    dll_send = 1;
                                    dll_gap = 0;
                                end else if (tx_skp_cnt >= 40'd1350 && dll_gap >= 10'd200) begin
                                    enqueue_sym(K_COM, 1'b1, 1'b0, 1'b0);
                                    enqueue_sym(K_SKP, 1'b1, 1'b0, 1'b0);
                                    enqueue_sym(K_SKP, 1'b1, 1'b0, 1'b0);
                                    enqueue_sym(K_SKP, 1'b1, 1'b0, 1'b0);
                                    tx_skp_cnt = 40'd0;
                                end else if (dll_gap >= 10'd200) begin
                                    enqueue_sym(8'h00, 1'b0, 1'b1, 1'b0);
                                    enqueue_sym(8'h00, 1'b0, 1'b1, 1'b0);
                                    enqueue_sym(8'h00, 1'b0, 1'b1, 1'b0);
                                    enqueue_sym(8'h00, 1'b0, 1'b1, 1'b0);
                                end else begin
                                    dll_gap = dll_gap + 10'd1;
                                end
                            end
                        end
                    end
                    default: ;
                endcase
            end

            // ---------- 发送弹出 ----------
            if (st == S_EI) begin
                pipe_tx_data      <= 32'h0000_0000;
                pipe_tx_charisk   <= 4'b0000;
                pipe_tx_elec_idle <= 1'b1;
            end else begin
                pipe_tx_elec_idle <= 1'b0;
                // 每拍弹出最多 4 符号 (lane0 = byte0 先发)
                // 队列不足时剩余 lane 填空闲 00 (D 码) -- 残留旧符号会被对端
                // 持续重解 (帧永不断流, 对端 Cfg.Idle 判不出空闲)
                if (q_rd != q_wr) begin
                    pipe_tx_data[7:0]  <= q[q_rd][7:0];
                    pipe_tx_charisk[0] <= q[q_rd][8];
                    q_rd = (q_rd + 1) & 31;
                end else begin
                    pipe_tx_data[7:0]  <= 8'h00;
                    pipe_tx_charisk[0] <= 1'b0;
                end
                if (q_rd != q_wr) begin
                    pipe_tx_data[15:8]  <= q[q_rd][7:0];
                    pipe_tx_charisk[1]  <= q[q_rd][8];
                    q_rd = (q_rd + 1) & 31;
                end else begin
                    pipe_tx_data[15:8]  <= 8'h00;
                    pipe_tx_charisk[1]  <= 1'b0;
                end
                if (q_rd != q_wr) begin
                    pipe_tx_data[23:16] <= q[q_rd][7:0];
                    pipe_tx_charisk[2]  <= q[q_rd][8];
                    q_rd = (q_rd + 1) & 31;
                end else begin
                    pipe_tx_data[23:16] <= 8'h00;
                    pipe_tx_charisk[2]  <= 1'b0;
                end
                if (q_rd != q_wr) begin
                    pipe_tx_data[31:24] <= q[q_rd][7:0];
                    pipe_tx_charisk[3]  <= q[q_rd][8];
                    q_rd = (q_rd + 1) & 31;
                end else begin
                    pipe_tx_data[31:24] <= 8'h00;
                    pipe_tx_charisk[3]  <= 1'b0;
                end
            end
        end
    end

endmodule
