`timescale 1ns/1ps

//-----------------------------------------------------------------------------
// ltssm.v -- 链路训练与状态状态机 (Gen1/Gen2 x1 EP, 可综合)
//
// 状态集合 (编码沿用 UG477 pl_ltssm_state, ILA 调试可直接对照):
//   Detect.Quiet -> Detect.Active -> Polling.Active -> Polling.Config
//   -> Cfg.LW1(LW.Start) -> Cfg.LW2(LW.Accept) -> Cfg.LN -> Cfg.Complete -> L0
//   Recovery: RcvrLock -> RcvrCfg -> {Idle | Speed} -> RcvrLock -> ... -> L0
//
// Gen1 已验证行为 (保留):
//   * LW.Start 必须先发 TS1(PAD,PAD) -- RP 的 0x26 子状态等它 (Xilinx 实现约束)
//   * TS 中的 N_FTS 必须回显对端值 (Xilinx 实现约束)
//   * Complete 出口 = 收 8 连续匹配 TS2 且发出 16 个 TS2
//
// Gen2 新增 (Spec 2.0 4.2.6.4):
//   * directed_speed_change: RcvrLock 中收 8 连续 TS(sc=1) 置位 (4.2.6.4.1.a);
//     置位后 TS1/TS2 的 RateId bit7=1; Recovery.Speed 中清零
//   * RcvrLock -> RcvrCfg: 8 连续匹配 TS 且 run_sc == directed (4.2.6.4.1)
//   * RcvrCfg 切速出口: 8 连续 TS2(sc=1) + 已发 >=32 个 TS2(sc=1)
//     -> Recovery.Speed(success=1, 新速率 = 双方通告最高公共速率) (4.2.6.4.2)
//   * RcvrCfg -> Idle 出口: 8 连续 TS2(sc=0) + 已发 16 个 (4.2.6.4.2)
//   * Recovery.Speed: 发 EIOS (当前 2.5G 发 1 个 / 5G 发 2 个) -> 进 EI ->
//     等对端进 EI -> 保持 >=800ns(成功)/6us(失败) -> 变频 (PIPE_RATE) ->
//     等 PHYSTATUS -> 回 RcvrLock (4.2.6.4.2); 失败路径新速率回 2.5G
//   * select_deemphasis: RcvrLock 出口记录对端 TS1 bit6 (下游请求的 5G
//     去加重); TS2 bit6 = select_deemphasis (上游约束, 4.2.6.4.2)
//   * RcvrLock 24ms 超时: 当前 5G 时进 Recovery.Speed(success=0) 降回 2.5G
//     (4.2.6.4.1 超时弧); 2.5G 时回 Detect (Gen1 行为)
//
// 计时: to_cnt 按 tick125 (MAC 提供: Gen1 62.5MHz 每 2 拍 1 tick / Gen2
// 125MHz 每 拍 1 tick) 保持与 Gen1 冻结版相同的 8ns 等效周期计数值。
//-----------------------------------------------------------------------------
`include "pcie_ep_params.vh"
module ltssm #(
    parameter FAST_SIM = 1,           // 1: 仿真加速 (超时除以 SIM_DIV, TS 计数减为 16)
    // v1.4 自恢复看门狗 (tick125 单位 = 8ns)
    //   L0 下正常每 ~3us 必收到 SKP OS; 收不到说明 RX 失步/对端已停止发送。
    //   RXVALID 持续为 0 说明 GT 收端失锁 (8b10b 错/bit slip), MAC 已全盲。
    parameter [31:0] L0_BLIND_TO  = 32'd2_500,   // 20us
    parameter [31:0] L0_SILENT_TO = 32'd62_500   // 500us
) (
    input  wire        clk,
    input  wire        rst_n,
    // 8ns 等效计时使能 (MAC: Gen1 = clk/2 分频, Gen2 = 恒 1)
    input  wire        tick125,
    // PIPE 状态输入
    input  wire        rx_elec_idle,
    input  wire [2:0]  rx_status,
    input  wire        phy_status,
    // ts_chk 事件
    input  wire        ev_poll,
    input  wire        ev_pcfg,
    input  wire        ev_lw1,
    input  wire        ev_lw2,
    input  wire        ev_ln,
    input  wire        ev_cpl8,
    input  wire        ev_rec_ts1,      // E37: 连续 2 TS1(lw_link,lw_lane)
    input  wire        ev_rec2,         // E37: 连续 2 TS1/TS2(lw_link,lw_lane)
    input  wire        ev_rec8,         // E37: 连续 8 TS1/TS2(lw_link,lw_lane)
    input  wire        ev_sc8,          // Gen2: 连续 8 TS(sc=1, 任意 Link/Lane)
    input  wire        run_sc,          // 当前连续段最后 TS 的 speed_change 位
    input  wire        run_deemph,      // 当前连续段最后 TS 的 bit6
    input  wire        run_ts1,         // 当前连续段最后 TS 是否 TS1
    input  wire [7:0]  lw_link,
    input  wire        peer_rate2,      // 对端通告 5GT/s (当前连续段 RateId bit2, ts_chk)
    input  wire [7:0]  peer_nfts,
    // frame_dec 逻辑空闲事件 (E36: Configuration.Idle / Recovery.Idle)
    input  wire [2:0]  idle_syms,
    input  wire        non_idle_sym,
    // ---- v1.4: L0 链路活性监视 (自恢复) ----
    input  wire        rx_valid,        // PIPE RXVALID: 0 = 收端数据无效 (GT 失锁/8b10b 错)
    input  wire        skp_os,          // frame_dec: 本拍收到 SKP 有序集
    input  wire        eios_os,         // frame_dec: 本拍收到 EIOS
    input  wire        ts_done,         // frame_dec: 本拍捕到一个 TS1/TS2
    input  wire        dl_err,          // dl_tx: 连续重放超限, 数据链路无进展
    output wire [7:0]  dbg_fault,       // {fail_cnt[3:0], blank, silent, dlerr, 1'b0}
    // 控制
    output reg  [5:0]  ltssm_state,     // UG477 编码
    output wire        link_up,         // L0 或 Recovery (Spec 3.2.1: Recovery 保持 DLL)
    output wire        in_recovery,     // Recovery 期间暂停 DLL 帧发送
    output reg         chk_clr,         // ts_chk 清除脉冲
    output reg         tx_detect_rx,
    output reg  [1:0]  powerdown,
    output reg  [1:0]  pipe_rate,       // PIPE RATE: 00=2.5G 01=5G (Recovery.Speed)
    output wire        cur_gen2,        // 当前链路速率: 0=2.5G 1=5G (LinkSta/调试)
    output wire        tx_deemph,       // 5G 发送去加重选择 (sel_deemphasis)
    // frame_enc 接口
    output reg  [3:0]  enc_mode,
    output reg  [7:0]  enc_link,
    output reg  [7:0]  enc_nfts,
    output wire [7:0]  enc_rate1,      // TS1 RateId: {sc,0,3'b000,adv5G,adv2.5G,0}
    output wire [7:0]  enc_rate2,      // TS2 RateId: {sc,sel_deemph,3'b000,adv5G,adv2.5G,0}
    output reg         enc_rst,
    input  wire        ts_sent,         // frame_enc: 一个 TS 发送完成
    input  wire        enc_idle_out     // frame_enc: 正在发送 M_IDLE_TRN 空闲符号
);
    // ---- 内部状态 ----
    localparam [3:0] S_DQ=4'd0, S_DA=4'd1, S_PA=4'd2, S_PC=4'd3,
                     S_LW1=4'd4, S_LW2=4'd5, S_LN=4'd6, S_CPL=4'd7,
                     S_CI=4'd8, S_L0=4'd9,
                     S_RL=4'd10, S_RC=4'd11, S_RI=4'd12, S_RS=4'd13;
    // frame_enc 模式 (与 frame_enc localparam 一致)
    localparam [3:0] M_EI=4'd0, M_TS1_PAD=4'd1, M_TS2_PAD=4'd2, M_TS1_LP=4'd3,
                     M_TS1_L0=4'd4, M_TS2_L0=4'd5, M_IDLE=4'd6, M_IDLE_TRN=4'd7,
                     M_EIOS=4'd8;

    reg [3:0]  state;
    reg [31:0] to_cnt;
    reg [15:0] sent_ts;
    reg        detect_pend;            // 已发出 TxDetectRx, 等 PHYSTATUS
    reg [4:0]  rx_idle_cnt;            // 连续收到的 Idle 符号数 (门限 8)
    reg        rx_idle_seen;           // 已收到首个 Idle 符号 (Spec 4.2.6.3.6)
    reg        rx_idle_ok;             // 已收满 8 连续 Idle 符号 (粘滞)
    reg [4:0]  tx_idle_cnt;            // 收到首个 Idle 后已发出的 Idle 符号数 (门限 16)

    // ---- Gen2 切速状态 ----
    reg        directed_sc;            // directed_speed_change (Spec 4.2.6.4.1.a)
    reg        sel_deemph;             // select_deemphasis (上游 TS2 bit6 / 5G TX 去加重)
    reg        changed_spd;            // changed_speed_recovery
    reg        new_gen2;               // Recovery.Speed 的新速率 (1=5G)
    reg        succ_sc;                // successful_speed_negotiation
    reg [2:0]  rs_phase;               // Recovery.Speed 内部相位
    reg [1:0]  rs_eios_cnt;            // 待发 EIOS 个数 (2.5G=1, 5G=2)
    reg [22:0] rs_cnt;                 // 相位计时
    reg [5:0]  sc_tx_cnt;              // RcvrCfg 中已发的 TS2(sc=1) 数 (门限 32)
    reg        cur_gen2_r;             // 当前速率寄存器 (Recovery.Speed 完成时更新)

    // ---- v1.4: L0 链路活性看门狗 ----
    reg [23:0] l0_blind_cnt;           // L0 下连续 RXVALID=0 的 tick 数
    reg [23:0] l0_silent_cnt;          // L0 下连续收不到有序集的 tick 数
    reg [3:0]  link_fail_cnt;          // 看门狗触发次数 (调试, 饱和)
    reg        hit_blind, hit_silent, hit_dlerr;  // 触发粘滞标志 (调试)

    reg        gen2_off;               // v1.5: 5G 连续致命失败后不再通告/切 5G (粘滞)
    reg        rs_fatal;               // v1.5: 本次 Recovery.Speed 是"降速+全重训"
    reg [2:0]  fatal_cnt;              // v1.5: 致命重训次数

    localparam [2:0] RS_EIOS=3'd0, RS_EI=3'd1, RS_HOLD=3'd2, RS_RATE=3'd3;

    // ---- 超时值 ----
    localparam [31:0] SIM_DIV = 32'd2000;
    localparam [31:0] T_DET_Q = FAST_SIM ? (32'd1_500_000 / SIM_DIV) : 32'd1_500_000; // 12ms
    localparam [31:0] T_PA    = FAST_SIM ? (32'd3_000_000 / SIM_DIV) : 32'd3_000_000; // 24ms
    localparam [31:0] T_PC    = FAST_SIM ? (32'd6_000_000 / SIM_DIV) : 32'd6_000_000; // 48ms
    // 注意 FAST_SIM 缩放值必须 > Complete 阶段 "发 16 个 TS2" 所需的拍数
    // [v1.5.1] Detect.Quiet 最短驻留: 进入 Detect 时 pipe_rate 被强制回 2.5G,
    // 需等 x_pipe_rate 完成 PCLK/DRP 切换后才能进 Detect.Active/Polling,
    // 否则仍以 5G 发 TS1, 对端(规范要求 Detect 用 2.5G)永远对不上 -> 死链。
    // [v1.5.2] 缩短到 ~18us: 500us 会让 Detect.Active 错过对端还在发 TS1 之前
    // 的接收检测窗口 (gt_top 仿真实测: 对端开始发 TS1 后 rx_status=000,
    // EP 在 Detect.Quiet<->Detect.Active 之间死循环). 18us 足够 DRP 重锁.
    localparam [31:0] T_DQ_MIN = FAST_SIM ? 32'd20 : 32'd1000;                       // ~18us
    localparam [31:0] T_LW    = FAST_SIM ? 32'd500 : 32'd250_000;                    // 2ms
    localparam [31:0] T_DA    = FAST_SIM ? (32'd3_000_000 / SIM_DIV) : 32'd3_000_000;
    localparam [15:0] N_TS_POLL_SENT = FAST_SIM ? 16'd16 : 16'd1024;
    localparam [15:0] N_TS_SENT16    = 16'd16;
    localparam [5:0]  N_TS2_SC       = 6'd32;   // RcvrCfg 切速: 至少发 32 个 TS2(sc=1)

    // ---- 状态输出映射 ----
    always @(*) begin
        case (state)
            S_DQ:    ltssm_state = `LT_DETECT_QUIET;
            S_DA:    ltssm_state = `LT_DETECT_ACTIVE;
            S_PA:    ltssm_state = `LT_POLLING_ACTIVE;
            S_PC:    ltssm_state = `LT_POLLING_CONFIG;
            S_LW1:   ltssm_state = `LT_CFG_LW_START;
            S_LW2:   ltssm_state = `LT_CFG_LW_ACCEPT;
            S_LN:    ltssm_state = `LT_CFG_LN_WAIT;
            S_CPL:   ltssm_state = `LT_CFG_COMPLETE;
            S_CI:    ltssm_state = `LT_CFG_IDLE;
            S_L0:    ltssm_state = `LT_L0;
            S_RL:    ltssm_state = `LT_RECOVERY_LOCK;
            S_RC:    ltssm_state = `LT_RECOVERY_CFG;
            S_RS:    ltssm_state = (rs_phase >= RS_RATE) ? `LT_RECOVERY_SPEED1 :
                                                       `LT_RECOVERY_SPEED;
            S_RI:    ltssm_state = `LT_RECOVERY_IDLE;
            default: ltssm_state = `LT_DETECT_QUIET;
        endcase
    end

    assign in_recovery = (state == S_RL) || (state == S_RC) ||
                         (state == S_RI) || (state == S_RS);
    assign link_up     = (state == S_L0) || in_recovery;

    // v1.4: 自恢复调试 {fail_cnt[3:0], 0, hit_silent, hit_dlerr, hit_blind}
    assign dbg_fault = {link_fail_cnt, 1'b0, hit_silent, hit_dlerr, hit_blind};

    // ---- frame_enc 模式 ----
    always @(*) begin
        case (state)
            S_DQ, S_DA:    enc_mode = M_EI;
            S_PA, S_LW1:   enc_mode = M_TS1_PAD;
            S_PC:          enc_mode = M_TS2_PAD;
            S_LW2:         enc_mode = M_TS1_LP;
            S_LN, S_RL:    enc_mode = M_TS1_L0;
            S_CPL, S_RC:   enc_mode = M_TS2_L0;
            S_CI, S_RI:    enc_mode = M_IDLE_TRN;
            S_L0:          enc_mode = M_IDLE;
            S_RS:          enc_mode = (rs_phase == RS_EIOS) ? M_EIOS : M_EI;
            default:       enc_mode = M_EI;
        endcase
    end

    always @(*) begin
        enc_link = lw_link;
        enc_nfts = peer_nfts;
    end

    // ---- RateId 组合 (Spec Table 4-2/4-3: bit7=sc, bit6=deemph(TS2 上游), bit2=5G, bit1=2.5G) ----
    assign enc_rate1 = {directed_sc, 1'b0, 3'b000, ~gen2_off, 1'b1, 1'b0}; // 0x06 | sc<<7
    assign enc_rate2 = {directed_sc, sel_deemph, 3'b000, ~gen2_off, 1'b1, 1'b0};

    // ---- 主状态机 ----
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= S_DQ; to_cnt <= 32'd0; sent_ts <= 16'd0;
            chk_clr <= 1'b0; tx_detect_rx <= 1'b0; powerdown <= `PD_P0;
            detect_pend <= 1'b0;
            enc_rst <= 1'b0;
            rx_idle_cnt <= 5'd0; rx_idle_seen <= 1'b0;
            rx_idle_ok <= 1'b0; tx_idle_cnt <= 5'd0;
            directed_sc <= 1'b0; sel_deemph <= 1'b0; changed_spd <= 1'b0;
            new_gen2 <= 1'b0; succ_sc <= 1'b0;
            rs_phase <= RS_EIOS; rs_eios_cnt <= 2'd0; rs_cnt <= 23'd0;
            sc_tx_cnt <= 6'd0;
            pipe_rate <= 2'b00;
            l0_blind_cnt <= 24'd0; l0_silent_cnt <= 24'd0;
            link_fail_cnt <= 4'd0;
            hit_blind <= 1'b0; hit_silent <= 1'b0; hit_dlerr <= 1'b0;
            gen2_off <= 1'b0; rs_fatal <= 1'b0; fatal_cnt <= 3'd0;
        end else begin
            // 超时计数 (tick125 = 8ns 等效节拍)
            if (tick125 && (to_cnt != 32'hFFFF_FFFF)) to_cnt <= to_cnt + 32'd1;

            enc_rst <= 1'b0;
            chk_clr <= 1'b0;

            // [v1.5.1] Spec 4.2.6.2: 进入 Detect 后链路必须工作在 2.5GT/s。
            // 旧版只在 Recovery.Speed 里改 pipe_rate, 5G 失效后若从 L0/Recovery
            // 直接掉进 Detect, EP 仍以 5G 发 TS1, 而对端按规范回到 2.5G,
            // 两端速率不一致 -> 永久死链 (实机 ILA: ltssm=0x04 Polling.Active,
            // pipe_rate=01, cur_gen2=1, rx 无任何 K28.5)。
            if (state == S_DQ) pipe_rate <= 2'b00;

            case (state)
                // ------------------------------------ Detect.Quiet
                S_DQ: begin
                    powerdown     <= `PD_P0;
                    tx_detect_rx  <= 1'b0;
                    detect_pend   <= 1'b0;
                    // 出口: 对端电气空闲被打破 (rx_ei 1->0) 或 12ms 超时
                    // [v1.5.1] 至少驻留 T_DQ_MIN, 保证 2.5G 速率请求已生效
                    if ((to_cnt >= T_DQ_MIN) &&
                        (!rx_elec_idle || to_cnt >= T_DET_Q)) begin
                        state <= S_DA;
                        to_cnt <= 32'd0;
                    end
                end

                // ------------------------------------ Detect.Active
                // PIPE 标准单脉冲协议: TxDetectRx 后 PhyStatus 单拍脉冲且 RxStatus 同拍有效
                S_DA: begin
                    powerdown    <= `PD_P1;          // 接收检测要求 P1 (UG482 Fig 3-23)
                    tx_detect_rx <= 1'b1;
                    if (phy_status) begin
                        if (rx_status == 3'b011) begin
                            // 接收端在位 -> Polling.Active
                            state        <= S_PA;
                            powerdown    <= `PD_P0;
                            tx_detect_rx <= 1'b0;
                            detect_pend  <= 1'b0;
                            to_cnt       <= 32'd0;
                            sent_ts      <= 16'd0;
                            enc_rst      <= 1'b1;
                            chk_clr      <= 1'b1;
                        end else if (rx_status == 3'b000) begin
                            // [v1.5.2] 对端已经在发码流(电气空闲被打破)时, GTP 的
                            // 接收检测会返回 000, 但这显然说明接收端是存在的.
                            // 旧代码照规矩回 Quiet -> Quiet/Active 死循环, 实机表现
                            // 为 ltssm 0x00<->0x02 反复、RX 收到 TS1 却永远不进 Polling,
                            // 只能靠重烧 FPGA 恢复. 现在直接进 Polling.Active 重新对齐.
                            if (!rx_elec_idle) begin
                                state        <= S_PA;
                                powerdown    <= `PD_P0;
                                tx_detect_rx <= 1'b0;
                                detect_pend  <= 1'b0;
                                to_cnt       <= 32'd0;
                                sent_ts      <= 16'd0;
                                enc_rst      <= 1'b1;
                                chk_clr      <= 1'b1;
                            end else begin
                                // 无接收端 -> 回 Quiet 等待
                                state        <= S_DQ;
                                powerdown    <= `PD_P0;
                                tx_detect_rx <= 1'b0;
                                detect_pend  <= 1'b0;
                                to_cnt       <= 32'd0;
                            end
                        end
                        // 其他 rx_status: 不动作, 超时兜底 (见下)
                    end else if (to_cnt >= T_DA) begin
                        // DA 超时视为接收端在位 (同 Xilinx SIM_RECEIVER_DETECT_PASS 思路)
                        state        <= S_PA;
                        powerdown    <= `PD_P0;
                        tx_detect_rx <= 1'b0;
                        detect_pend  <= 1'b0;
                        to_cnt       <= 32'd0;
                        sent_ts      <= 16'd0;
                        enc_rst      <= 1'b1;
                        chk_clr      <= 1'b1;
                    end
                end

                // ------------------------------------ Polling.Active
                S_PA: begin
                    if (ts_sent && sent_ts != 16'hFFFF) sent_ts <= sent_ts + 16'd1;
                    // 出口: 已发 >=N 个 TS1 且收到 8 连续 TS1/TS2(PAD,PAD,ComplRx=0)
                    if (ev_poll && sent_ts >= N_TS_POLL_SENT) begin
                        state   <= S_PC;
                        sent_ts <= 16'd0;
                        to_cnt  <= 32'd0;
                        enc_rst <= 1'b1;
                        chk_clr <= 1'b1;
                    end else if (to_cnt >= T_PA) begin
                        state <= S_DQ;           // 简化: 未实现 Compliance 分支
                        to_cnt <= 32'd0;
                    end
                end

                // ------------------------------------ Polling.Config
                S_PC: begin
                    if (ts_sent && sent_ts != 16'hFFFF) sent_ts <= sent_ts + 16'd1;
                    // 出口: 收到 8 连续 TS2(PAD,PAD) 且发出 16 个 TS2
                    if (ev_pcfg && sent_ts >= N_TS_SENT16) begin
                        state   <= S_LW1;
                        sent_ts <= 16'd0;
                        to_cnt  <= 32'd0;
                        enc_rst <= 1'b1;
                        chk_clr <= 1'b1;
                    end else if (to_cnt >= T_PC) begin
                        state <= S_DQ;
                        to_cnt <= 32'd0;
                    end
                end

                // ------------------------------------ Cfg.Linkwidth.Start (上游)
                S_LW1: begin
                    if (ev_lw1) begin
                        state <= S_LW2;
                        to_cnt <= 32'd0;
                        enc_rst <= 1'b1;
                        chk_clr <= 1'b1;
                    end else if (to_cnt >= T_LW) begin
                        state <= S_DQ;
                        to_cnt <= 32'd0;
                    end
                end

                // ------------------------------------ Cfg.Linkwidth.Accept (上游)
                S_LW2: begin
                    if (ev_lw2) begin
                        state <= S_LN;
                        to_cnt <= 32'd0;
                        enc_rst <= 1'b1;
                        chk_clr <= 1'b1;
                    end else if (to_cnt >= T_LW) begin
                        state <= S_DQ;
                        to_cnt <= 32'd0;
                    end
                end

                // ------------------------------------ Cfg.Lanenum.Wait/Accept (上游)
                S_LN: begin
                    if (ev_ln) begin
                        state <= S_CPL;
                        to_cnt <= 32'd0;
                        enc_rst <= 1'b1;
                        chk_clr <= 1'b1;
                    end else if (to_cnt >= T_LW) begin
                        state <= S_DQ;
                        to_cnt <= 32'd0;
                    end
                end

                // ------------------------------------ Cfg.Complete
                S_CPL: begin
                    if (ts_sent && sent_ts != 16'hFFFF) sent_ts <= sent_ts + 16'd1;
                    // 出口: 收 8 连续匹配 TS2 且发出 16 个 TS2 -> Cfg.Idle (Spec 4.2.6.3.6, E36)
                    if (ev_cpl8 && sent_ts >= N_TS_SENT16) begin
                        state        <= S_CI;
                        sent_ts      <= 16'd0;
                        to_cnt       <= 32'd0;
                        chk_clr      <= 1'b1;
                        rx_idle_cnt  <= 5'd0;
                        rx_idle_seen <= 1'b0;
                        rx_idle_ok   <= 1'b0;
                        tx_idle_cnt  <= 5'd0;
                    end else if (to_cnt >= T_LW) begin
                        state <= S_DQ;
                        to_cnt <= 32'd0;
                    end
                end

                // ------------------------------------ Cfg.Idle (Spec 4.2.6.3.6, E36)
                S_CI: begin
                    if (non_idle_sym) begin
                        rx_idle_cnt <= 5'd0;
                    end else if (idle_syms != 3'd0) begin
                        rx_idle_seen <= 1'b1;
                        if ({2'd0, rx_idle_cnt} + {2'd0, idle_syms} >= 5'd8) begin
                            rx_idle_cnt <= 5'd8;
                            rx_idle_ok  <= 1'b1;
                        end else begin
                            rx_idle_cnt <= rx_idle_cnt + {2'd0, idle_syms};
                        end
                    end
                    if (rx_idle_seen && enc_idle_out && tx_idle_cnt < 5'd16)
                        tx_idle_cnt <= tx_idle_cnt + 5'd4;

                    if (rx_idle_ok && tx_idle_cnt >= 5'd16) begin
                        state   <= S_L0;
                        to_cnt  <= 32'd0;
                        chk_clr <= 1'b1;
                        l0_blind_cnt <= 24'd0; l0_silent_cnt <= 24'd0;
                    end else if (!chk_clr && ev_rec_ts1) begin
                        state   <= S_RL;
                        sent_ts <= 16'd0;
                        to_cnt  <= 32'd0;
                        chk_clr <= 1'b1;
                    end else if (!chk_clr && ev_poll) begin
                        state   <= S_PA;
                        sent_ts <= 16'd0;
                        to_cnt  <= 32'd0;
                        chk_clr <= 1'b1;
                    end else if (to_cnt >= T_LW) begin
                        state  <= S_DQ;
                        to_cnt <= 32'd0;
                    end
                end

                // ------------------------------------ L0
                S_L0: begin
                    // ---- v1.4: 链路活性看门狗 (自恢复) ----
                    //  L0 下 RX 必须持续有有效符号:
                    //   (a) rx_valid 长时间为 0: GT 收端失锁/8b10b 错 -> MAC 全盲,
                    //       占着 L0 不动 (实机压测挂死的根因现象)
                    //   (b) 长时间收不到 SKP/TS/EIOS: 正常每 ~3us 必到 SKP OS,
                    //       收不到说明块对齐/解扰失步
                    //   (c) dl_tx 连续重放超限: 数据链路无法推进 (序号/信用死锁)
                    //  处理: 回 Detect 重新训练 (两端 DL/FC 状态一起复位), 无需重烧 FPGA
                    // ------------------------------------------------------------------
                    if (rx_valid) l0_blind_cnt <= 24'd0;
                    else if (tick125 && (l0_blind_cnt != 24'hFF_FFFF))
                        l0_blind_cnt <= l0_blind_cnt + 24'd1;
                    if (skp_os || ts_done || eios_os) l0_silent_cnt <= 24'd0;
                    else if (tick125 && (l0_silent_cnt != 24'hFF_FFFF))
                        l0_silent_cnt <= l0_silent_cnt + 24'd1;

                    // 勘误 E37: 真主机在 L0 发起 Recovery.RcvrLock 发的是 TS1(Link,Lane=0),
                    // 须完整走 Recovery.RcvrLock -> RcvrCfg -> Idle/Speed -> L0 (保持 DLL 不断链);
                    // 若对端已彻底掉回 Polling (TS1 PAD,PAD), 仍保留 E23 回 Polling.Active。
                    if (!chk_clr && ev_rec2) begin
                        state     <= S_RL;
                        to_cnt    <= 32'd0;
                        sent_ts   <= 16'd0;
                        chk_clr   <= 1'b1;
                        powerdown <= `PD_P0;
                        sc_tx_cnt <= 6'd0;
                    end else if (!chk_clr && ev_poll) begin
                        state     <= S_PA;
                        to_cnt    <= 32'd0;
                        sent_ts   <= 16'd0;
                        chk_clr   <= 1'b1;
                        powerdown <= `PD_P0;
                    end else if (dl_err || (l0_blind_cnt >= L0_BLIND_TO) ||
                                 (l0_silent_cnt >= L0_SILENT_TO)) begin
                        // v1.5 自恢复: 一律先做"原地 Recovery" (发 TS1 -> 对端若在 L0
                        // 会被拉进 Recovery), 保留速率/配置空间。
                        // 禁止像 v1.4 那样在 L0 里单方面把 5G 降到 2.5G:
                        // 对端仍停在 5G, 两端速率不一致 -> 收端永远解不出符号
                        // (实机压测挂死的直接原因, ILA: EP 2.5G / RP 5G, RX 全乱码)。
                        // 原地恢复超时 (S_RL 24ms) 才降速 + 回 Detect 全重训。
                        if (dl_err)                           hit_dlerr  <= 1'b1;
                        else if (l0_blind_cnt >= L0_BLIND_TO) hit_blind  <= 1'b1;
                        else                                  hit_silent <= 1'b1;
                        if (link_fail_cnt != 4'hF) link_fail_cnt <= link_fail_cnt + 4'd1;
                        to_cnt       <= 32'd0;
                        sent_ts      <= 16'd0;
                        chk_clr      <= 1'b1;
                        powerdown    <= `PD_P0;
                        detect_pend  <= 1'b0;
                        l0_blind_cnt <= 24'd0;
                        l0_silent_cnt<= 24'd0;
                        enc_rst      <= 1'b1;
                        state        <= S_RL;
                        sc_tx_cnt    <= 6'd0;
                    end
                end

                // ------------------------------------ Recovery.RcvrLock (Spec 4.2.6.4.1)
                S_RL: begin
                    if (ts_sent && sent_ts != 16'hFFFF) sent_ts <= sent_ts + 16'd1;
                    // 对端请求切速: 收 8 连续 TS(sc=1) -> directed_speed_change=1 (4.2.6.4.1.a)
                    if (!chk_clr && ev_sc8) directed_sc <= 1'b1;
                    if (!chk_clr && ev_rec8 && (run_sc == directed_sc)) begin
                        // 出口 (4.2.6.4.1): 8 连续匹配 TS 且 sc == directed -> RcvrCfg
                        state   <= S_RC;
                        sent_ts <= 16'd0;
                        to_cnt  <= 32'd0;
                        chk_clr <= 1'b1;
                        sc_tx_cnt <= 6'd0;
                        // 进入 RcvrCfg: 采纳对端 TS1 bit6 (Selectable De-emphasis
                        // 请求, 上游义务, Spec 4.2.6.4.1/4.2.6.4.2)
                        sel_deemph <= run_ts1 ? run_deemph : sel_deemph;
                    end else if (!chk_clr && ev_poll) begin
                        state   <= S_PA;
                        sent_ts <= 16'd0;
                        to_cnt  <= 32'd0;
                        chk_clr <= 1'b1;
                    end else if (to_cnt >= T_PA) begin
                        // 24ms 超时: 原地恢复失败 (对端始终没进 Recovery, 或收端已失锁),
                        // 5G 先走 Recovery.Speed 强制降回 2.5G, 随后回 Detect 全重训
                        // (让对端也看到链路断开 -> 两端都从 2.5G Detect 重新训练)。
                        // 2.5G 下直接回 Detect。
                        to_cnt <= 32'd0;
                        if (cur_gen2_r) begin
                            state    <= S_RS;
                            succ_sc  <= 1'b0;
                            new_gen2 <= 1'b0;               // 新速率回 2.5G
                            rs_fatal <= 1'b1;               // 降速完成后去 Detect
                            rs_phase <= RS_EIOS;
                            rs_eios_cnt <= 2'd2;            // 当前 5G -> 发 2 个 EIOS
                            rs_cnt   <= 23'd0;
                            enc_rst  <= 1'b1;
                            if (fatal_cnt != 3'd7) fatal_cnt <= fatal_cnt + 3'd1;
                            if (fatal_cnt != 3'd0) gen2_off  <= 1'b1;
                        end else begin
                            state <= S_DQ;
                        end
                    end
                end

                // ------------------------------------ Recovery.RcvrCfg (Spec 4.2.6.4.2)
                S_RC: begin
                    if (ts_sent && sent_ts != 16'hFFFF) sent_ts <= sent_ts + 16'd1;
                    if (directed_sc && ts_sent && (sc_tx_cnt != 6'h3F))
                        sc_tx_cnt <= sc_tx_cnt + 6'd1;     // 统计已发的 TS2(sc=1)
                    if (!chk_clr && ev_cpl8 && run_sc && directed_sc &&
                        (sc_tx_cnt >= N_TS2_SC)) begin
                        // 切速出口 (4.2.6.4.2): 8 连续 TS2(sc=1) + 已发 >=32 个
                        // 新速率 = 双方通告的最高公共速率 (我方恒通告 5G -> 看对端 bit2)
                        state    <= S_RS;
                        succ_sc  <= 1'b1;
                        new_gen2 <= peer_rate2 & ~gen2_off;
                        rs_fatal <= 1'b0;
                        rs_phase <= RS_EIOS;
                        rs_eios_cnt <= cur_gen2_r ? 2'd2 : 2'd1;
                        rs_cnt   <= 23'd0;
                        chk_clr  <= 1'b1;
                        enc_rst  <= 1'b1;
                    end else if (!chk_clr && ev_cpl8 && !run_sc &&
                                 sent_ts >= N_TS_SENT16) begin
                        // 正常出口 (4.2.6.4.2): 8 连续 TS2(sc=0) + 已发 16 个 -> Idle
                        state        <= S_RI;
                        sent_ts      <= 16'd0;
                        to_cnt       <= 32'd0;
                        chk_clr      <= 1'b1;
                        rx_idle_cnt  <= 5'd0;
                        rx_idle_seen <= 1'b0;
                        rx_idle_ok   <= 1'b0;
                        tx_idle_cnt  <= 5'd0;
                    end else if (!chk_clr && ev_poll) begin
                        state   <= S_PA;
                        sent_ts <= 16'd0;
                        to_cnt  <= 32'd0;
                        chk_clr <= 1'b1;
                    end else if (to_cnt >= T_PC) begin
                        state  <= S_DQ;
                        to_cnt <= 32'd0;
                    end
                end

                // ------------------------------------ Recovery.Speed (Spec 4.2.6.4.2)
                S_RS: begin
                    case (rs_phase)
                        // 发 EIOS: 当前 2.5G 发 1 个, 5G 发 2 个 (Spec 4.2.6.4.2)
                        RS_EIOS: begin
                            if (rs_eios_cnt != 2'd0) begin
                                rs_eios_cnt <= rs_eios_cnt - 2'd1;
                            end else begin
                                rs_phase <= RS_EI;
                                rs_cnt   <= 23'd0;
                            end
                        end
                        // 进 EI (enc_mode=M_EI), 等对端进 EI (兜底 T_SPEED_RXEI)
                        RS_EI: begin
                            if (rx_elec_idle || to_cnt >= `T_SPEED_RXEI) begin
                                rs_phase <= RS_HOLD;
                                rs_cnt   <= 23'd0;
                            end
                        end
                        // EI 保持: 成功 >=800ns / 失败 >=6us (T_SPEED_HOLD_*)
                        RS_HOLD: begin
                            if (rs_cnt >= (succ_sc ? `T_SPEED_HOLD_OK : `T_SPEED_HOLD_FAIL)) begin
                                if (new_gen2 == cur_gen2_r) begin
                                    // 速率不变 (对端不支持的"切速"或同速率降速):
                                    // 无需变频, 直接回 RcvrLock (Spec: 完成后回 RcvrLock)
                                    directed_sc <= 1'b0;
                                    changed_spd <= succ_sc;
                                    to_cnt      <= 32'd0;
                                    sent_ts     <= 16'd0;
                                    state       <= S_RL;
                                    enc_rst     <= 1'b1;
                                    chk_clr     <= 1'b1;
                                end else begin
                                    rs_phase  <= RS_RATE;
                                    rs_cnt    <= 23'd0;
                                    pipe_rate <= new_gen2 ? 2'b01 : 2'b00;  // 变频请求
                                end
                            end else if (tick125) begin
                                rs_cnt <= rs_cnt + 23'd1;
                            end
                        end
                        // 等 GT 切速完成 (PHYSTATUS, x_gtp_pipe_rate 自动流程)
                        RS_RATE: begin
                            if (phy_status || (to_cnt >= `T_SPEED_RATE)) begin
                                // 切速完成 (或兜底超时视为完成)
                                directed_sc <= 1'b0;       // Spec: Speed 中清零
                                changed_spd <= succ_sc;
                                to_cnt      <= 32'd0;
                                sent_ts     <= 16'd0;
                                enc_rst     <= 1'b1;
                                chk_clr     <= 1'b1;
                                if (rs_fatal) begin
                                    // 5G 收端已失锁: 直接回 Detect 全重训
                                    rs_fatal <= 1'b0;
                                    state    <= S_DQ;
                                end else begin
                                    // 切速完成 -> RcvrLock @新速率
                                    state    <= S_RL;
                                end
                            end
                        end
                        default: rs_phase <= RS_EIOS;
                    endcase
                end

                // ------------------------------------ Recovery.Idle (Spec 4.2.6.4.3, E37)
                S_RI: begin
                    changed_spd <= 1'b0;                   // Spec: 入 Idle 清零
                    if (non_idle_sym) begin
                        rx_idle_cnt <= 5'd0;
                    end else if (idle_syms != 3'd0) begin
                        rx_idle_seen <= 1'b1;
                        if ({2'd0, rx_idle_cnt} + {2'd0, idle_syms} >= 5'd8) begin
                            rx_idle_cnt <= 5'd8;
                            rx_idle_ok  <= 1'b1;
                        end else begin
                            rx_idle_cnt <= rx_idle_cnt + {2'd0, idle_syms};
                        end
                    end
                    if (rx_idle_seen && enc_idle_out && tx_idle_cnt < 5'd16)
                        tx_idle_cnt <= tx_idle_cnt + 5'd4;

                    if (rx_idle_ok && tx_idle_cnt >= 5'd16) begin
                        state   <= S_L0;
                        to_cnt  <= 32'd0;
                        chk_clr <= 1'b1;
                        l0_blind_cnt <= 24'd0; l0_silent_cnt <= 24'd0;
                    end else if (!chk_clr && ev_rec_ts1) begin
                        state   <= S_RL;
                        sent_ts <= 16'd0;
                        to_cnt  <= 32'd0;
                        chk_clr <= 1'b1;
                    end else if (!chk_clr && ev_poll) begin
                        state   <= S_PA;
                        sent_ts <= 16'd0;
                        to_cnt  <= 32'd0;
                        chk_clr <= 1'b1;
                    end else if (to_cnt >= T_LW) begin
                        state  <= S_DQ;
                        to_cnt <= 32'd0;
                    end
                end

                default: state <= S_DQ;
            endcase
        end
    end

    // ---- 当前速率寄存器 (变频在 Recovery.Speed 完成时生效) ----
    // cur_gen2_r 供主状态机读取 (跨 always 读 reg 合法, 值为旧拍 -- 语义正确:
    // RS 判定 "速率是否需要变" 用的是进入 RS 前的当前速率)。
    initial cur_gen2_r = 1'b0;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            cur_gen2_r <= 1'b0;
        else if (state == S_RS && rs_phase == RS_RATE &&
                 (phy_status || (to_cnt >= `T_SPEED_RATE)))
            cur_gen2_r <= new_gen2;
        // [v1.5.1] Detect 阶段速率恒为 2.5G (与 pipe_rate 强制清零配套)
        else if (state == S_DQ)
            cur_gen2_r <= 1'b0;
    end

    assign cur_gen2  = cur_gen2_r;
    assign tx_deemph = sel_deemph;

endmodule
