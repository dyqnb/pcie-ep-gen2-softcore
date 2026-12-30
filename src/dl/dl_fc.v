`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// dl_fc.v -- 流控子层 (P3, 可综合, 严格对齐 PCIe 2.0 Spec §2.6 / §3.4.3)
//
// 发送侧:
//   * FC 初始化 (Spec 3.3 两阶段): FI1 轮播 InitFC1-P/NP/Cpl (收齐对端 P/NP/Cpl
//     的 InitFC1 或 InitFC2 且自己三件套发完 -> FI2); FI2 轮播 InitFC2 (收到对端
//     InitFC2/UpdateFC/TLP 且自己 InitFC2 三件套发完 -> dl_active)
//   * UpdateFC 发送 (勘误 E47):
//       1) Spec §3.4.3 Fig 3-13 精确字节布局 (已由真主板 ila10 实测帧 80 0d c0 f4 验证):
//            b0 = Type (InitFC1: 40/50/60, InitFC2: C0/D0/E0, UpdateFC: 80/90/A0)
//            b1 = {2'b00, HdrFC[7:2]}
//            b2 = {HdrFC[1:0], 2'b00, DataFC[11:8]}
//            b3 = DataFC[7:0]
//       2) CREDITS_ALLOCATED 从初始通告值 OUR_HDR_*/OUR_DAT_* 起模递增 (每收 1 帧
//          Hdr+1, 仅带数据载荷 rxc_has_data=1 时 Data+1); 初始 NP Hdr=8 与 tl_cfg
//          8 深入站 FIFO 严格匹配, 永不溢出。
//       3) DL_Active 后按 Spec §3.4.3 每 ~30us (3750 拍 @125MHz) 周期补发 UpdateFC-P/NP
// 信用记账 (RP->US):
//   * 对端通告 HdrFC==0 或 DataFC==0 -> Spec §2.6.1 无限信用, 锁存 inf 标志永久放行
//-----------------------------------------------------------------------------
`include "pcie_ep_params.vh"
module dl_fc #(
    parameter SIM_INF_CPL = 0
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        link_up,
    input  wire        in_recovery,
    // 接收 DLLP (dl_rx, 已过 CRC16)
    input  wire        rx_dllp_vld,
    input  wire [47:0] rx_dllp_data,
    // 接收 TLP 信用消耗 (dl_rx): 0=P 1=NP
    input  wire        rxc_en,
    input  wire [1:0]  rxc_ch,
    input  wire        rxc_has_data,
    input  wire [5:0]  rxc_ndw,          // 该 TLP 载荷 DW 数 -> Data 信用按 ceil(ndw/4) 归还
    // 我们的 CplD/Cpl 发送消耗 RP->US 的 Cpl 信用
    input  wire        cpl_drain,
    output wire [11:0] cpl_avail,
    // 我们的 posted TLP (MSI / DMA MemWr) 发送消耗 RP->US 的 P 信用
    input  wire        drain_post,
    output wire [11:0] p_avail,
    // [E64] 我们的 non-posted TLP (DMA MemRd) 发送消耗 RP->US 的 NP 信用
    input  wire        drain_np,
    // E68: 当前 drain 对应的 TLP 数据信用数 = ceil(ndw/4), 0 表示无数据载荷
    input  wire [3:0]  drain_cred,
    output wire [11:0] np_avail,
    // 发送通道 (dl_top mux)
    output reg         fc_req,
    input  wire        fc_grant,
    input  wire        fc_adv,
    output reg  [7:0]  fc_sym_a,
    output reg         fc_k_a,
    output reg  [7:0]  fc_sym_b,
    output reg         fc_k_b,
    output reg  [7:0]  fc_sym_c,
    output reg         fc_k_c,
    output reg  [7:0]  fc_sym_d,
    output reg         fc_k_d,
    output wire        fc_last,
    output wire        fc_tag,
    // 状态
    output reg         dl_active,
    output wire [2:0]  fc_dbg_state,
    output wire [7:0]  fc_dbg2,
    output reg  [7:0]  fc_txcnt
);
    localparam [9:0]  FC_GAP_CYC  = 10'd30;
    localparam [11:0] UFC_PER_CYC = 12'd3750; // 30us @125MHz (Spec §3.4.3 周期 UpdateFC)

`include "dl_crc.vh"
    // ---- 初始信用通告 (与 tl_cfg 8 深入站 FIFO 严格匹配; CPL=0/0 无限) ----
    localparam [7:0]  OUR_HDR_P   = 8'd8;
    localparam [11:0] OUR_DAT_P   = 12'd64;
    localparam [7:0]  OUR_HDR_NP  = 8'd8;
    localparam [11:0] OUR_DAT_NP  = 12'd8;

    // ---- 帧常量 (Spec §3.4.3 Fig 3-13 精确打包 + CRC16 预计算) ----
    //   P : hdr=8(b1=02,b2[7:6]=00), dat=64(b2[3:0]=0,b3=40)
    //   NP: hdr=8(b1=02,b2[7:6]=00), dat=8 (b2[3:0]=0,b3=08)
    //   CPL: hdr=0, dat=0 (无限信用)
    localparam [47:0] FC_INIT1_P   = {8'h68, 8'hF3, 8'h40, 8'h00, 8'h02, 8'h40};
    localparam [47:0] FC_INIT1_NP  = {8'hBA, 8'h14, 8'h08, 8'h00, 8'h02, 8'h50};
    localparam [47:0] FC_INIT1_CPL = {8'h92, 8'hD8, 8'h00, 8'h00, 8'h00, 8'h60};
    localparam [47:0] FC_INIT2_P   = {8'h17, 8'h89, 8'h40, 8'h00, 8'h02, 8'hC0};
    localparam [47:0] FC_INIT2_NP  = {8'hC5, 8'h6E, 8'h08, 8'h00, 8'h02, 8'hD0};
    localparam [47:0] FC_INIT2_CPL = {8'hED, 8'hA2, 8'h00, 8'h00, 8'h00, 8'hE0};

    // ---- FC 初始化 FSM ----
    reg        phase2;
    reg [1:0]  seq;
    reg [9:0]  gap_cnt;
    reg [11:0] ufc_timer;
    reg [2:0]  peer_fc1_bm;
    reg        own_cpl_done;
    reg        own2_cpl_done;
    reg [47:0] tx_frame;
    reg        fc_is_init;

    // ---- 信用: RP->US (E42/E53: 仅 InitFC 阶段 0=无限信用; 有限信用按 Spec §2.6.1 模减记账) ----
    reg [7:0]  cpl_lim_h, cpl_con_h;
    reg [11:0] cpl_lim_d, cpl_con_d;
    reg        cpl_inf_h, cpl_inf_d;
    reg [7:0]  p_lim_h,   p_con_h;
    reg [11:0] p_lim_d,   p_con_d;
    reg        p_inf_h,   p_inf_d;
    reg [7:0]  np_lim_h,  np_con_h;    // [E64] NP 信用
    reg [11:0] np_lim_d,  np_con_d;
    reg        np_inf_h,  np_inf_d;
    wire [7:0]  cpl_diff_h = cpl_lim_h - cpl_con_h;
    wire [11:0] cpl_diff_d = cpl_lim_d - cpl_con_d;
    wire [7:0]  p_diff_h   = p_lim_h   - p_con_h;
    wire [11:0] p_diff_d   = p_lim_d   - p_con_d;
    wire        cpl_ok_h   = cpl_inf_h || (!cpl_diff_h[7]  && (cpl_diff_h != 8'd0));
    wire        cpl_ok_d   = cpl_inf_d || (!cpl_diff_d[11] && (cpl_diff_d != 12'd0));
    wire        p_ok_h     = p_inf_h   || (!p_diff_h[7]    && (p_diff_h   != 8'd0));
    wire        p_ok_d     = p_inf_d   || (!p_diff_d[11]   && (p_diff_d   != 12'd0));
    assign cpl_avail = SIM_INF_CPL          ? 12'hFFF :
                       (cpl_ok_h && cpl_ok_d) ? (cpl_inf_d ? 12'hFFF : cpl_diff_d) : 12'd0;
    wire [7:0]  np_diff_h = np_lim_h - np_con_h;
    wire [11:0] np_diff_d = np_lim_d - np_con_d;
    wire        np_ok_h   = np_inf_h || (!np_diff_h[7] && (np_diff_h != 8'd0));
    wire        np_ok_d   = np_inf_d || (!np_diff_d[11] && (np_diff_d != 12'd0));
    assign p_avail   = (p_ok_h   && p_ok_d)   ? (p_inf_d   ? 12'hFFF : p_diff_d)   : 12'd0;
    assign np_avail  = (np_ok_h  && np_ok_d)  ? (np_inf_d  ? 12'hFFF : np_diff_d)  : 12'd0;

    // ---- 信用: US->RP (E47: CREDITS_ALLOCATED 从初始通告值起模递增) ----
    reg [7:0]  alloc_p_h, alloc_n_h;
    reg [11:0] alloc_p_d, alloc_n_d;
    reg [1:0]  ufc_pend;
    reg [1:0]  ufc_ch;

    // 对端 InitFC/UpdateFC 解析 (Spec §3.4.3 Fig 3-13 精确位域)
    // rx_dllp_data = {crc_hi[47:40], crc_lo[39:32], b3[31:24], b2[23:16], b1[15:8], b0[7:0]}
    wire [7:0]  ptype     = rx_dllp_data[7:0];
    wire        p_is_ifc1 = (ptype[7:6] == 2'b01) && (ptype[2:0] == 3'b000);
    wire        p_is_ifc2 = (ptype[7:6] == 2'b11) && (ptype[2:0] == 3'b000);
    wire        p_is_ufc  = (ptype[7:6] == 2'b10) && (ptype[2:0] == 3'b000);
    wire [1:0]  p_ch      = ptype[5:4];
    wire [2:0]  p_bm      = 3'b001 << p_ch;
    wire [7:0]  p_hdr8    = {rx_dllp_data[13:8], rx_dllp_data[23:22]}; // {b1[5:0], b2[7:6]}
    wire [11:0] p_dat     = {rx_dllp_data[19:16], rx_dllp_data[31:24]};// {b2[3:0], b3[7:0]}

    // UpdateFC 帧组装 (Spec §3.4.3 Fig 3-13 精确打包)
    reg  [1:0]  u_ch;
    reg  [7:0]  u_hdr_alloc;
    reg  [11:0] u_dat_alloc;
    wire [7:0]  u_type  = {2'b10, u_ch, 4'b0000};
    wire [7:0]  u_b1    = {2'b00, u_hdr_alloc[7:2]};
    wire [7:0]  u_b2    = {u_hdr_alloc[1:0], 2'b00, u_dat_alloc[11:8]};
    wire [7:0]  u_b3    = u_dat_alloc[7:0];
    wire [47:0] ufc_frame = {crc16_dllp({u_b3, u_b2, u_b1, u_type}),
                             u_b3, u_b2, u_b1, u_type};

    // InitFC 帧选择
    wire [47:0] init_frame =
        (seq == 2'd0) ? (phase2 ? FC_INIT2_P   : FC_INIT1_P) :
        (seq == 2'd1) ? (phase2 ? FC_INIT2_NP  : FC_INIT1_NP) :
                        (phase2 ? FC_INIT2_CPL : FC_INIT1_CPL);

    wire want_init = !dl_active;
    wire want_ufc  = dl_active && (ufc_pend != 2'd0);
    wire [1:0] ufc_pick = ufc_pend[1] ? 2'd1 :
                          ufc_pend[0] ? 2'd0 : 2'd2;

    reg [1:0] fbeat;

    wire [1:0] fbeat_eff = fc_adv ? (fbeat + 2'd1) : fbeat;
    // DLLP = SDP + 6B + CRC16 = 8 字节 = 2 拍 x 4 符号 (Gen2: 4 lane)
    always @(*) begin
        case (fbeat_eff)
            2'd0: begin
                fc_sym_a = 8'h5C;            fc_k_a = 1'b1;
                fc_sym_b = tx_frame[ 7: 0];  fc_k_b = 1'b0;
                fc_sym_c = tx_frame[15: 8];  fc_k_c = 1'b0;
                fc_sym_d = tx_frame[23:16];  fc_k_d = 1'b0;
            end
            default: begin
                fc_sym_a = tx_frame[31:24];  fc_k_a = 1'b0;
                fc_sym_b = tx_frame[39:32];  fc_k_b = 1'b0;
                fc_sym_c = tx_frame[47:40];  fc_k_c = 1'b0;
                fc_sym_d = 8'hFD;            fc_k_d = 1'b1;   // DLLP END
            end
        endcase
    end

    assign fc_last      = (fbeat == 2'd1);
    assign fc_tag       = fbeat[0];
    assign fc_dbg_state = {fc_req, phase2, seq};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            phase2 <= 1'b0; seq <= 2'd0; gap_cnt <= 10'd0; ufc_timer <= 12'd0;
            peer_fc1_bm <= 3'b000; own_cpl_done <= 1'b0; own2_cpl_done <= 1'b0;
            dl_active <= 1'b0;
            cpl_lim_h <= 8'd0;  cpl_con_h <= 8'd0;
            cpl_lim_d <= 12'd0; cpl_con_d <= 12'd0;
            cpl_inf_h <= 1'b0;  cpl_inf_d <= 1'b0;
            p_lim_h   <= 8'd0;  p_con_h   <= 8'd0;
            p_lim_d   <= 12'd0; p_con_d   <= 12'd0;
            p_inf_h   <= 1'b0;  p_inf_d   <= 1'b0;
            np_lim_h  <= 8'd0;  np_con_h  <= 8'd0;
            np_lim_d  <= 12'd0; np_con_d  <= 12'd0;
            np_inf_h  <= 1'b0;  np_inf_d  <= 1'b0;
            alloc_p_h <= OUR_HDR_P;  alloc_p_d <= OUR_DAT_P;
            alloc_n_h <= OUR_HDR_NP; alloc_n_d <= OUR_DAT_NP;
            ufc_pend <= 2'd0; ufc_ch <= 2'd0; u_ch <= 2'd0;
            fc_req <= 1'b0; fbeat <= 2'd0;
            tx_frame <= FC_INIT1_P; fc_is_init <= 1'b1;
            u_hdr_alloc <= OUR_HDR_P; u_dat_alloc <= OUR_DAT_P;
            fc_txcnt <= 8'd0;
        end else begin
            if (!link_up) begin
                phase2 <= 1'b0; seq <= 2'd0; gap_cnt <= 10'd0; ufc_timer <= 12'd0;
                peer_fc1_bm <= 3'b000; own_cpl_done <= 1'b0; own2_cpl_done <= 1'b0;
                dl_active <= 1'b0;
                cpl_lim_h <= 8'd0;  cpl_con_h <= 8'd0;
                cpl_lim_d <= 12'd0; cpl_con_d <= 12'd0;
                cpl_inf_h <= 1'b0;  cpl_inf_d <= 1'b0;
                p_lim_h   <= 8'd0;  p_con_h   <= 8'd0;
                p_lim_d   <= 12'd0; p_con_d   <= 12'd0;
                p_inf_h   <= 1'b0;  p_inf_d   <= 1'b0;
                np_lim_h  <= 8'd0;  np_con_h  <= 8'd0;
                np_lim_d  <= 12'd0; np_con_d  <= 12'd0;
                np_inf_h  <= 1'b0;  np_inf_d  <= 1'b0;
                alloc_p_h <= OUR_HDR_P;  alloc_p_d <= OUR_DAT_P;
                alloc_n_h <= OUR_HDR_NP; alloc_n_d <= OUR_DAT_NP;
                ufc_pend <= 2'd0;
                fc_req <= 1'b0; fbeat <= 2'd0;
            end else if (in_recovery) begin
                // E37: Recovery 暂停发帧, 保留 dl_active/信用/FI 进度
                fc_req <= 1'b0; fbeat <= 2'd0; gap_cnt <= 10'd0;
            end else begin
                // ---- 接收 DLLP 事件 ----
                if (rx_dllp_vld) begin
                    if ((p_is_ifc1 || p_is_ifc2) && !phase2)
                        peer_fc1_bm <= peer_fc1_bm | p_bm;
                    if ((p_is_ifc2 || p_is_ufc) && phase2)
                        dl_active <= own2_cpl_done;
                    if (p_is_ifc1 || p_is_ifc2 || p_is_ufc) begin
                        if (p_ch == 2'd2) begin
                            if (!dl_active && (p_is_ifc1 || p_is_ifc2) && p_hdr8 == 8'd0)
                                cpl_inf_h <= 1'b1;
                            else if (!cpl_inf_h)
                                cpl_lim_h <= p_hdr8;
                            if (!dl_active && (p_is_ifc1 || p_is_ifc2) && p_dat == 12'd0)
                                cpl_inf_d <= 1'b1;
                            else if (!cpl_inf_d)
                                cpl_lim_d <= p_dat;
                        end else if (p_ch == 2'd1) begin
                            // [E64] NP 信用
                            if (!dl_active && (p_is_ifc1 || p_is_ifc2) && p_hdr8 == 8'd0)
                                np_inf_h <= 1'b1;
                            else if (!np_inf_h)
                                np_lim_h <= p_hdr8;
                            if (!dl_active && (p_is_ifc1 || p_is_ifc2) && p_dat == 12'd0)
                                np_inf_d <= 1'b1;
                            else if (!np_inf_d)
                                np_lim_d <= p_dat;
                        end else if (p_ch == 2'd0) begin
                            if (!dl_active && (p_is_ifc1 || p_is_ifc2) && p_hdr8 == 8'd0)
                                p_inf_h <= 1'b1;
                            else if (!p_inf_h)
                                p_lim_h <= p_hdr8;
                            if (!dl_active && (p_is_ifc1 || p_is_ifc2) && p_dat == 12'd0)
                                p_inf_d <= 1'b1;
                            else if (!p_inf_d)
                                p_lim_d <= p_dat;
                        end
                    end
                end
                if (rxc_en && !dl_active && phase2)
                    dl_active <= own2_cpl_done;

                // ---- 信用消耗 (E53: 模递增 CREDITS_CONSUMED; inf 模式不计) ----
                // E68: 数据信用按 TLP 的前 4DW 数 (ceil(ndw/4)) 消耗; ndw=0 不消耗,
                //      否则纯 header 的 MemRd/Cpl 会把对端数据信用漏光 -> 永久阻塞。
                if (cpl_drain) begin
                    if (!cpl_inf_h) cpl_con_h <= cpl_con_h + 8'd1;
                    if (!cpl_inf_d) cpl_con_d <= cpl_con_d + {8'd0, drain_cred};
                end
                if (drain_post) begin
                    if (!p_inf_h) p_con_h <= p_con_h + 8'd1;
                    if (!p_inf_d) p_con_d <= p_con_d + {8'd0, drain_cred};
                end
                if (drain_np) begin
                    if (!np_inf_h) np_con_h <= np_con_h + 8'd1;
                    if (!np_inf_d) np_con_d <= np_con_d + {8'd0, drain_cred};
                end

                // ---- 入站 TLP 消费 -> 累计释放 CREDITS_ALLOCATED (E47/E48) ----
                // 注意: Data 信用按 4DW 为单位, 一个 128B MemWr 要归还 8 个,
                // 旧代码每包只 +1, 会把对端可用信用越报越少, 长时间/大块传输后饿死对端.
                if (rxc_en) begin
                    if (rxc_ch == 2'd0) begin
                        alloc_p_h <= alloc_p_h + 8'd1;
                        if (rxc_has_data)
                            alloc_p_d <= alloc_p_d + {6'd0, ((rxc_ndw + 6'd3) >> 2)};
                        ufc_pend[0] <= 1'b1;
                    end else if (rxc_ch == 2'd1) begin
                        alloc_n_h <= alloc_n_h + 8'd1;
                        if (rxc_has_data)
                            alloc_n_d <= alloc_n_d + {6'd0, ((rxc_ndw + 6'd3) >> 2)};
                        ufc_pend[1] <= 1'b1;
                    end
                end

                // ---- 周期 UpdateFC (Spec §3.4.3: 独立每 ~30us 刷新 P/NP) ----
                if (dl_active) begin
                    if (ufc_timer >= UFC_PER_CYC) begin
                        ufc_timer <= 12'd0;
                        ufc_pend  <= ufc_pend | 2'b11;
                    end else begin
                        ufc_timer <= ufc_timer + 12'd1;
                    end
                end else begin
                    ufc_timer <= 12'd0;
                end

                // ---- 帧发送状态机 ----
                if (!fc_req) begin
                    u_hdr_alloc <= (ufc_pick == 2'd1) ? alloc_n_h : alloc_p_h;
                    u_dat_alloc <= (ufc_pick == 2'd1) ? alloc_n_d : alloc_p_d;
                    u_ch        <= ufc_pick;
                    ufc_ch      <= ufc_pick;
                    if (want_init) begin
                        if (!phase2 && peer_fc1_bm == 3'b111 && own_cpl_done) begin
                            phase2  <= 1'b1;
                            seq     <= 2'd0;
                            gap_cnt <= 10'd0;
                        end else if (gap_cnt >= FC_GAP_CYC) begin
                            fc_req     <= 1'b1;
                            fc_is_init <= 1'b1;
                            tx_frame   <= init_frame;
                            fbeat      <= 2'd0;
                            gap_cnt    <= 10'd0;
                        end else begin
                            gap_cnt <= gap_cnt + 10'd1;
                        end
                    end else if (want_ufc) begin
                        if (gap_cnt >= FC_GAP_CYC) begin
                            fc_req     <= 1'b1;
                            fc_is_init <= 1'b0;
                            tx_frame   <= ufc_frame;
                            fbeat      <= 2'd0;
                            gap_cnt    <= 10'd0;
                        end else begin
                            gap_cnt <= gap_cnt + 10'd1;
                        end
                    end
                end else if (fc_grant && fc_adv) begin
                    if (fbeat == 2'd1) begin
                        if (fc_txcnt != 8'hFF) fc_txcnt <= fc_txcnt + 8'd1;
                        fc_req  <= 1'b0;
                        gap_cnt <= 10'd0;
                        if (fc_is_init) begin
                            if (seq == 2'd2) begin
                                seq <= 2'd0;
                                if (!phase2) own_cpl_done  <= 1'b1;
                                else         own2_cpl_done <= 1'b1;
                            end else begin
                                seq <= seq + 2'd1;
                            end
                        end else begin
                            ufc_pend[ufc_ch] <= 1'b0;
                        end
                    end else begin
                        fbeat <= fbeat + 2'd1;
                    end
                end
            end
        end
    end

    assign fc_dbg2 = {phase2, peer_fc1_bm, own_cpl_done, own2_cpl_done,
                      (ufc_pend != 2'd0)};

endmodule
