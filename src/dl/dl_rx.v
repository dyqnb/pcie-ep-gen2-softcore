`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// dl_rx.v -- 接收子层 (可综合, Gen2 4 符号/拍 @USRCLK 62.5/125MHz 流水实现)
//
// 职责 (与 Gen1 冻结版相同):
//   DLLP: SDP + 6B + END, CRC16 校验 -> dllp_ok 脉冲 + 完整字段 (送 dl_fc)
//   TLP : STP + {4'b0,seq[11:0]}(2B) + TLP(头+数据) + LCRC32(4B) + END
//         LCRC: poly 04C11DB7(位反转 0xEDB88320), seed/fin=FFFF, 覆盖前缀+TLP
//         序号: =NEXT_RCV_SEQ 接受; 重复 -> 重发 ACK; 超前/LCRC错 -> NAK
//   接受的 TLP: 信用消耗 (P/NP -> dl_fc), 递交 TL (3DW 头), ACK 调度
//   (简化: 每个接受 TLP 一个 ACK; NAK 后保持 NAK 态直到 dl_tx 重放修复)
//
// 实现结构 (勘误 E59 -- 125MHz 时序重构):
//   旧版在一拍内顺序调用 4 次 do_lane (blocking 级联: 帧状态/字节队列/tmem 写/
//   折叠/CRC/判决), 拍末 do_flush -> chk_ok, 单拍 12~19 级 LUT, Gen2 档
//   (USRCLK 125MHz) WNS -4.9ns。另有潜在缺陷: 同拍 END 后紧跟 STP 时, 新帧的
//   STP 分支以 blocking 覆盖 crc_b/lag/tcnt, 旧帧的 chk_ok 用到的是新帧状态 ->
//   对合法的背靠背 TLP 误发 NAK。
//   新版 5 级流水, 每级从寄存器出发 (<= ~7 级 LUT):
//     B 拍段预解码: 一拍拆成 "旧帧尾段 X"(首个控制符之前的数据符号, 0..4 个) 与
//       "新帧首段 Y"(首个 STP/SDP 之后的数据符号, 0..3 个), 各自压缩进寄存器;
//       同拍 END+STP 的两段互不覆盖。帧状态 fstate / 看门狗在本级。
//     C 帧上下文: TLP 字节进 256bit 帧历史窗口 hist (右对齐滑窗, 满 32 字节
//       冻结, 始终保留帧首 32 字节, 免地址写入); LCRC 滞后 4 字节折叠 (crc_b
//       覆盖 bytes[0..n-5], lag = 最近 4 字节 = LCRC 字段); END 拍把
//       {crc_b, lag, 长度, hist} 存入快照寄存器 (不回写上下文)。
//       DLLP 同理 (64bit 窗口, 长度须恰为 6)。
//     D 判决: 由快照做 LCRC/长度比较, hist 按帧长字节对齐后抽取 seq/头/数据
//       -> chk_* (原 chk_pend 拍)。
//     E 结算 / F 装载 / ACK 帧: 与 Gen1 验证过的 E33v2 三级流水相同。
//   语义差异 (相对旧版, 仅影响畸形流):
//     * 帧内 STP/SDP/其它 K 码 -> 丢弃当前帧并以新帧起始符重新同步
//       (旧版把它们当数据字节吞入); 超长帧按真实长度判非法 (旧版 tcnt 饱和在 64)
//     * 整帧短于一拍 (起始符后同拍即遇控制符): TLP 遇 END 走判决路径回 NAK
//       (与跨拍结束一致); EDB 等非 END 控制符打断 -> 静默丢弃
//   合法流下行为与旧版一致 (dl_eq 随机记分板 + dl_test/pipe_top/gt_top 回归)。
//-----------------------------------------------------------------------------
`include "pcie_ep_params.vh"
module dl_rx (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        link_up,
    input  wire        in_recovery,
    // frame_dec 解扰符号流 (每拍 4 符号, byte0 在 _a)
    input  wire [7:0]  dec_sym_a,
    input  wire        dec_k_a,
    input  wire [7:0]  dec_sym_b,
    input  wire        dec_k_b,
    input  wire [7:0]  dec_sym_c,
    input  wire        dec_k_c,
    input  wire [7:0]  dec_sym_d,
    input  wire        dec_k_d,
    // DLLP 结果 -> dl_fc (已过 CRC)
    output reg         dllp_ok,
    output reg  [47:0] dllp_field,       // {crc_hi,crc_lo,b3,b2,b1,b0}
    // 接收 TLP 的信用消耗 -> dl_fc (0=P 1=NP 2=Cpl)
    output reg         rxc_en,
    output reg  [1:0]  rxc_ch,
    output reg         rxc_has_data,     // E48: 1=TLP 带数据载荷 (Fmt[1]=1), 才释放 Data 信用
    output reg  [5:0]  rxc_ndw,          // 该 TLP 载荷 DW 数 (用于按 ceil(ndw/4) 归还 Data 信用)
    // ACK/NAK DLLP 发送 (经 dl_top mux)
    output reg         ack_req,
    input  wire        ack_grant,
    input  wire        ack_adv,          // mux 转发的 frame_enc 消费脉冲
    output reg  [7:0]  ack_sym_a,
    output reg         ack_k_a,
    output reg  [7:0]  ack_sym_b,
    output reg         ack_k_b,
    output reg  [7:0]  ack_sym_c,
    output reg         ack_k_c,
    output reg  [7:0]  ack_sym_d,
    output reg         ack_k_d,
    output wire        ack_last,
    output wire        ack_tag,
    // TLP 递交 -> TL
    output reg         rx_tlp_vld,
    output reg  [11:0] rx_tlp_seq,
    output reg  [95:0] rx_tlp_hdr,
    output reg  [127:0] rx_tlp_dw,           // 头后数据 4DW (MemWr/CfgWr/带数据 Cpl)
    // ACK/NAK 进度 (我们调度的 ACKD 值, 供 debug)
    output wire [11:0] ackd_seq,
    output wire [11:0] nakd_seq,
    // 收到的 ACK/NAK DLLP 解析 (对端确认我们的发送 -> dl_tx 重放缓冲释放)
    output reg         rcvd_ack,
    output reg  [11:0] rcvd_ackd,
    output reg         rcvd_nak,
    output reg  [11:0] rcvd_nakd,
    // 载荷字节流 (勘误 E62: 给大载荷消费方/未来 DMA 用; 逐拍推帧内数据字节)
    //   pl_vld  本拍有载荷字节 (pl_cnt 个, 从帧内字节 pl_off 开始)
    //   pl_data 4 字节 (byte0 在 [7:0], 与线上顺序一致)
    //   pl_last END 拍 (本拍之后帧结束; pl_len = 帧总字节数, 含序号/LCRC)
    output reg         pl_vld,
    output reg  [7:0]  pl_off,
    output reg  [2:0]  pl_cnt,
    output reg  [31:0] pl_data,
    output reg         pl_last,
    output reg  [7:0]  pl_len,
    // 统计
    output reg  [15:0] stat_tlp_ok,
    output reg  [15:0] stat_tlp_bad,
    output reg  [15:0] stat_dllp_bad
);
`include "dl_crc.vh"
`include "dl_crc_par.vh"
    localparam [1:0] F_IDLE = 2'd0, F_DLLP = 2'd1, F_TLP = 2'd2;

    // 流水使能: 链路无效/Recovery 期间清空各级; 恢复后再冲刷 7 拍
    // (frame_dec 3 拍流水里可能残留训练期符号)
    reg  [2:0] flush;
    wire       en = link_up && !in_recovery && (flush == 3'd0);

    // ==================================================================
    // B 级: 拍段预解码 (输入为 frame_dec 的寄存器输出)
    // ==================================================================
    wire skp_a = dec_k_a && (dec_sym_a == `PCIE_SKP);
    wire skp_b = dec_k_b && (dec_sym_b == `PCIE_SKP);
    wire skp_c = dec_k_c && (dec_sym_c == `PCIE_SKP);
    wire skp_d = dec_k_d && (dec_sym_d == `PCIE_SKP);
    wire stp_a = dec_k_a && (dec_sym_a == `PCIE_STP);
    wire stp_b = dec_k_b && (dec_sym_b == `PCIE_STP);
    wire stp_c = dec_k_c && (dec_sym_c == `PCIE_STP);
    wire stp_d = dec_k_d && (dec_sym_d == `PCIE_STP);
    wire sdp_a = dec_k_a && (dec_sym_a == `PCIE_SDP);
    wire sdp_b = dec_k_b && (dec_sym_b == `PCIE_SDP);
    wire sdp_c = dec_k_c && (dec_sym_c == `PCIE_SDP);
    wire sdp_d = dec_k_d && (dec_sym_d == `PCIE_SDP);
    wire end_a = dec_k_a && (dec_sym_a == `PCIE_END);
    wire end_b = dec_k_b && (dec_sym_b == `PCIE_END);
    wire end_c = dec_k_c && (dec_sym_c == `PCIE_END);
    wire end_d = dec_k_d && (dec_sym_d == `PCIE_END);
    // E44: SKP (K1c) 可因弹性缓冲删除而残留在任意位置, 视其不存在;
    //      其余 K 码均为帧相关控制符 (END/EDB/STP/SDP)
    wire ctl_a = dec_k_a && !skp_a;
    wire ctl_b = dec_k_b && !skp_b;
    wire ctl_c = dec_k_c && !skp_c;
    wire ctl_d = dec_k_d && !skp_d;
    wire dat_a = !dec_k_a;
    wire dat_b = !dec_k_b;
    wire dat_c = !dec_k_c;
    wire dat_d = !dec_k_d;
    wire ctl_any = ctl_a || ctl_b || ctl_c || ctl_d;

    // 首个控制符 (one-hot)
    wire f_a = ctl_a;
    wire f_b = ctl_b && !ctl_a;
    wire f_c = ctl_c && !ctl_a && !ctl_b;
    wire f_d = ctl_d && !ctl_a && !ctl_b && !ctl_c;
    wire first_end = (f_a && end_a) || (f_b && end_b) || (f_c && end_c) || (f_d && end_d);

    // ---- X 段: 旧帧尾段 = 首个控制符之前的数据符号 (压缩, byte0 在低位) ----
    wire xm_a = dat_a;
    wire xm_b = dat_b && !ctl_a;
    wire xm_c = dat_c && !ctl_a && !ctl_b;
    wire xm_d = dat_d && !ctl_a && !ctl_b && !ctl_c;
    wire [2:0] xc_w = {2'd0, xm_a} + {2'd0, xm_b} + {2'd0, xm_c} + {2'd0, xm_d};
    wire [7:0] xq0 = xm_a ? dec_sym_a : xm_b ? dec_sym_b : xm_c ? dec_sym_c : dec_sym_d;
    wire [7:0] xq1 = (xm_a && xm_b) ? dec_sym_b :
                     (xm_c && (xm_a ^ xm_b)) ? dec_sym_c : dec_sym_d;
    wire [7:0] xq2 = (xm_c && xm_a && xm_b) ? dec_sym_c : dec_sym_d;
    wire [7:0] xq3 = dec_sym_d;

    // ---- Y 段: 新帧首段 = 最后一个 STP/SDP 之后的数据符号 ----
    // 同拍可出现两个起始符 (前一帧被其后的控制符/起始符同拍终止, 必为畸形短帧):
    // 追踪最后一个起始符的帧; 前一短帧: TLP 且被 END 终止 -> 判决路径 (NAK),
    // 否则静默丢弃。两帧都需判决时只发一个 NAK (给后一帧), 与旧版逐符号处理一致。
    wire s_a = stp_a || sdp_a;
    wire s_b = stp_b || sdp_b;
    wire s_c = stp_c || sdp_c;
    wire s_d = stp_d || sdp_d;
    wire L_a = s_a && !s_b && !s_c && !s_d;
    wire L_b = s_b && !s_c && !s_d;
    wire L_c = s_c && !s_d;
    wire L_d = s_d;
    wire y_vw   = L_a || L_b || L_c || L_d;
    wire y_tlpw = L_a ? stp_a : L_b ? stp_b : L_c ? stp_c : stp_d;
    wire yb  = dat_b && L_a;
    wire yc_ = dat_c && (L_a ? !ctl_b : L_b);
    wire yd  = dat_d && (L_a ? (!ctl_b && !ctl_c) : L_b ? !ctl_c : L_c);
    wire [1:0] ycw = {1'b0, yb} + {1'b0, yc_} + {1'b0, yd};
    wire [7:0] yq0 = yb ? dec_sym_b : yc_ ? dec_sym_c : dec_sym_d;
    wire [7:0] yq1 = (yb && yc_) ? dec_sym_c : dec_sym_d;
    wire [7:0] yq2 = dec_sym_d;
    // 最后起始符之后、同拍内的首个控制符 (整帧短于一拍, 必为畸形):
    //   TLP 遇 END -> 走判决路径回 NAK (与跨拍结束一致)
    //   其余 (EDB 等非 END 控制符 / 短 DLLP) -> 静默丢弃
    wire hb = ctl_b;
    wire hc = ctl_c && !ctl_b;
    wire hd = ctl_d && !ctl_b && !ctl_c;
    wire jc = ctl_c;
    wire jd = ctl_d && !ctl_c;
    wire y_ctl_in = (L_a && (ctl_b || ctl_c || ctl_d)) ||
                    (L_b && (ctl_c || ctl_d)) || (L_c && ctl_d);
    wire y_inend  = (L_a && ((hb && end_b) || (hc && end_c) || (hd && end_d))) ||
                    (L_b && ((jc && end_c) || (jd && end_d))) ||
                    (L_c && ctl_d && end_d);
    wire yfinw = y_ctl_in && y_inend && y_tlpw;
    wire y_badw = y_ctl_in && !yfinw;
    // ---- 前一短帧: 首个起始符的帧, 其后同拍另有起始符 ----
    wire F_b = s_b && !s_a;
    wire F_c = s_c && !s_a && !s_b;
    wire e_vw = (s_a && (s_b || s_c || s_d)) || (s_b && (s_c || s_d)) || (s_c && s_d);
    wire e_end = (s_a && ((hb && end_b) || (hc && end_c) || (hd && end_d))) ||
                 (F_b && ((ctl_c && end_c) || (!ctl_c && ctl_d && end_d))) ||
                 (F_c && ctl_d && end_d);
    wire e_tlpw   = s_a ? stp_a : F_b ? stp_b : stp_c;
    wire e_finw   = e_vw && e_end && e_tlpw;
    wire e_issuew = e_finw && !yfinw;
    wire e_badw   = e_vw && !e_issuew;

    // ---- 帧状态 / 看门狗 ----
    reg  [1:0] fstate;
    reg  [7:0] cap_to;
    wire       x_vw    = (fstate != F_IDLE);
    wire       to_hit  = x_vw && (cap_to >= 8'd80);
    wire       x_endw  = x_vw && first_end && !to_hit;
    wire       x_killw = x_vw && !x_endw && (ctl_any || to_hit);
    wire       y_good  = y_vw && !y_badw && !yfinw;
    // 看门狗必须按帧清零: 背靠背连续帧 (END+STP 同拍/紧邻) 时 fstate 不回 IDLE,
    // 若只在 IDLE 清零会跨帧累加, 连续流约 80 拍后误杀正常帧 (dl_eq 抓出)
    wire       fr_evt  = y_good || x_endw || x_killw;
    wire [1:0] fstate_n = !en    ? F_IDLE :
                          y_good ? (y_tlpw ? F_TLP : F_DLLP) :
                          (x_vw && !x_endw && !x_killw) ? fstate : F_IDLE;

    // B 级寄存输出
    reg        x_v, x_tlp, x_end, x_kill;
    reg [31:0] xq;
    reg [2:0]  xc;
    reg        y_v, y_tlp, y_bad, yfin;
    reg [23:0] yq;
    reg [1:0]  yc;
    reg        e_fin, e_bad, e_tlp;       // 前一短帧: 发判决 / 静默丢弃, 及其类型

    // ==================================================================
    // C 级: 帧上下文 (TLP: 滞后 4 字节折叠 + 帧首 32 字节窗口; DLLP: 8 字节窗口)
//      窗口均为右对齐: 帧字节 k 位于窗口字节 (窗口长-n+k), n 为已收字节数
    // ==================================================================
    reg [7:0]   tcnt;                    // 已收 TLP 字节数 (饱和 200)
    reg [255:0] hist;                    // TLP 帧首 32 字节窗口 (n>=32 后冻结)
    reg [31:0]  crc_b;                   // LCRC: 延迟 4 字节 (覆盖 bytes[0..n-5])
    reg [7:0]   lag0, lag1, lag2, lag3;  // 滞后窗口 = 最近 4 字节 (LCRC 字段), 右对齐
    reg [3:0]   dcnt;                    // 已收 DLLP 字节数 (饱和 15)
    reg [63:0]  dhist;                   // DLLP 8 字节窗口, 右对齐
    // 快照 (END 拍锁存, 单拍驻留; 合法帧间隔 >= 5 拍, 不会覆盖)
    reg        snap_v, dsnap_v;
    reg [31:0] crc_end;
    reg [7:0]  lag0e, lag1e, lag2e, lag3e;
    reg [7:0]  n_end;
    reg [255:0] hend;
    reg [63:0] dh_end;
    reg [3:0]  dn_end;

    wire [2:0]  tlow = (tcnt[7:2] != 6'd0) ? 3'd4 : {1'b0, tcnt[1:0]};  // min(tcnt,4)
    wire [2:0]  pad4 = 3'd4 - tlow;                 // 右对齐空位
    wire [63:0] bs   = {xq, lag3, lag2, lag1, lag0} >> {pad4, 3'b000}; // 自全局字节 max(0,n-4) 起
    wire [3:0]  ttot = {1'b0, tlow} + {1'b0, xc};
    wire [2:0]  fc   = (ttot >= 4'd4) ? (ttot[2:0] - 3'd4) : 3'd0;     // 本拍折叠字节数
    wire [8:0]  tn9  = {1'b0, tcnt} + {6'd0, xc};
    wire [7:0]  tn   = (tn9 > 9'd200) ? 8'd200 : tn9[7:0];
    wire [31:0] lag_n = (tn[7:2] != 6'd0) ? (bs >> {fc, 3'b000}) :      // n>=4: 窗口滑动
                        (tn[1:0] == 2'd3) ? {bs[23:0], 8'h00} :
                        (tn[1:0] == 2'd2) ? {bs[15:0], 16'h00} :
                        (tn[1:0] == 2'd1) ? {bs[7:0], 24'h00} : 32'd0;   // n<4: 右对齐
    reg  [31:0] crc_n;
    always @(*) begin
        case (fc)
            3'd1:    crc_n = crc32_byte(crc_b, bs[7:0]);
            3'd2:    crc_n = crc32_d2(crc_b, bs[15:0]);
            3'd3:    crc_n = crc32_d3(crc_b, bs[23:0]);
            3'd4:    crc_n = crc32_d4(crc_b, bs[31:0]);
            default: crc_n = crc_b;
        endcase
    end
    // 历史窗口: 右对齐滑窗; 本拍将越过 32 字节时只移空位数, 使窗口恰好成为
    // 帧相对位置 (字节 k 在窗口字节 k) 并冻结
    // (注意 hpad 需 6 位: tcnt=0 时值为 32, 5 位会溢出成 0)
    wire [5:0]   hpad = (tcnt[7:5] != 3'b000) ? 6'd0 : (6'd32 - {1'b0, tcnt[4:0]});
    wire [2:0]   hsh  = ({3'd0, xc} <= hpad) ? xc : hpad[2:0];
    wire [287:0] hstrm = {xq, hist};
    wire [255:0] hist_n = hstrm >> {hsh, 3'b000};
    wire [255:0] hist_i = {232'd0, yq} << {1'b0, (6'd32 - {3'd0, yc}), 3'b000};
    wire [31:0]  lag_i  = {24'd0, yq} << {2'd0, (4'd4 - {2'd0, yc}), 3'b000};
    // DLLP 窗口 (恒右对齐; 长度须恰为 6)
    wire [95:0] dstrm  = {xq, dhist};
    wire [63:0] dhist_n = dstrm >> {xc, 3'b000};
    wire [63:0] dhist_i = {40'd0, yq} << {2'd0, (4'd8 - {2'd0, yc}), 3'b000};
    wire [4:0]  dn5 = {1'b0, dcnt} + {2'd0, xc};
    wire [3:0]  dn  = dn5[4] ? 4'd15 : dn5[3:0];

    // ---- 载荷流事件 FIFO (勘误 E62) ----
    // 每拍最多产生 3 个事件: X 段数据 / END 标记 / Y 段数据(新帧首段)。
    // 用深 8 FIFO 保证顺序与背压, 消费方每拍取一个事件。
    reg [7:0]  sfo [0:7];               // 帧内字节起始位置
    reg [2:0]  sfc [0:7];               // 字节数 0..4
    reg [31:0] sfd [0:7];               // 4 字节数据
    reg        sfl [0:7];               // 1 = 该事件后帧结束
    reg [7:0]  sfz [0:7];               // 帧总字节数 (仅 sfl 有效)
    reg [3:0]  sfw, sfr;
    wire       sf_empty = (sfw == sfr);
    wire [3:0] sfu     = sfw - sfr;

    // 本拍待入队的 3 个事件 (组合)
    reg        n0, n1, n2;
    reg [7:0]  o0, o1, o2;
    reg [2:0]  c0, c1, c2;
    reg [31:0] d0, d1, d2;
    reg        l0, l1, l2;
    reg [7:0]  z0, z1, z2;
    integer    si;

    always @(*) begin
        // 优先级: 旧帧 X 段数据 -> 旧帧 END -> 新帧 Y 段数据
        n0 = x_v && x_tlp && (xc != 3'd0);
        o0 = tcnt; c0 = xc; d0 = xq; l0 = 1'b0; z0 = 8'd0;
        n1 = x_v && x_tlp && x_end;
        o1 = 8'd0; c1 = 3'd0; d1 = 32'd0; l1 = 1'b1; z1 = tn;
        n2 = y_v && !y_bad && !yfin && y_tlp && (yc != 2'd0);
        o2 = 8'd0; c2 = {1'b0, yc}; d2 = {8'd0, yq}; l2 = 1'b0; z2 = 8'd0;
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tcnt <= 8'd0; hist <= 256'd0; crc_b <= 32'hFFFFFFFF;
            lag0 <= 8'h00; lag1 <= 8'h00; lag2 <= 8'h00; lag3 <= 8'h00;
            dcnt <= 4'd0; dhist <= 64'd0;
            snap_v <= 1'b0; dsnap_v <= 1'b0;
            crc_end <= 32'd0;
            lag0e <= 8'h00; lag1e <= 8'h00; lag2e <= 8'h00; lag3e <= 8'h00;
            n_end <= 8'd0; hend <= 256'd0; dh_end <= 64'd0; dn_end <= 4'd0;
            pl_vld <= 1'b0; pl_off <= 8'd0; pl_cnt <= 3'd0; pl_data <= 32'd0;
            pl_last <= 1'b0; pl_len <= 8'd0;
            sfw <= 4'd0; sfr <= 4'd0;
        end else begin
            snap_v  <= 1'b0;
            dsnap_v <= 1'b0;
            pl_vld  <= 1'b0;
            pl_last <= 1'b0;
            // ---- 载荷流 FIFO: 出队 (每拍 1 个) ----
            if (!sf_empty) begin
                pl_vld  <= (sfc[sfr[2:0]] != 3'd0);
                pl_off  <= sfo[sfr[2:0]];
                pl_cnt  <= sfc[sfr[2:0]];
                pl_data <= sfd[sfr[2:0]];
                pl_last <= sfl[sfr[2:0]];
                pl_len  <= sfz[sfr[2:0]];
                sfr     <= sfr + 4'd1;
            end
            if (!en) begin
                sfw <= 4'd0; sfr <= 4'd0;      // 冲刷载荷流 FIFO
                tcnt <= 8'd0; hist <= 256'd0; crc_b <= 32'hFFFFFFFF;
                lag0 <= 8'h00; lag1 <= 8'h00; lag2 <= 8'h00; lag3 <= 8'h00;
                dcnt <= 4'd0; dhist <= 64'd0;
            end else begin
                // X 段: 旧帧尾段
                if (x_v) begin
                    if (x_tlp) begin
                        if (x_end) begin                 // END: 结果进快照, 不回写上下文
                            snap_v  <= 1'b1;
                            crc_end <= crc_n;
                            {lag3e, lag2e, lag1e, lag0e} <= lag_n;
                            n_end   <= tn;
                            hend    <= hist_n;
                        end else begin
                            crc_b <= crc_n;
                            {lag3, lag2, lag1, lag0} <= lag_n;
                            tcnt   <= tn;
                            if (tcnt[7:5] == 3'b000) hist <= hist_n;
                        end
                    end else begin
                        if (x_end) begin
                            dsnap_v <= 1'b1;
                            dh_end  <= dhist_n;
                            dn_end  <= dn;
                        end else begin
                            dhist <= dhist_n;
                            dcnt  <= dn;
                        end
                    end
                end
                // ---- 载荷流入队 (X 数据 -> END -> Y 数据) ----
                if (en) begin
                    if (n0) begin
                        sfo[sfw[2:0]] <= o0; sfc[sfw[2:0]] <= c0; sfd[sfw[2:0]] <= d0;
                        sfl[sfw[2:0]] <= l0; sfz[sfw[2:0]] <= z0;
                    end
                    if (n1) begin
                        sfo[(sfw + 4'd1) & 4'h7] <= o1; sfc[(sfw + 4'd1) & 4'h7] <= c1;
                        sfd[(sfw + 4'd1) & 4'h7] <= d1; sfl[(sfw + 4'd1) & 4'h7] <= l1;
                        sfz[(sfw + 4'd1) & 4'h7] <= z1;
                    end
                    if (n2) begin
                        sfo[(sfw + {2'd0, n0} + {2'd0, n1}) & 4'h7] <= o2;
                        sfc[(sfw + {2'd0, n0} + {2'd0, n1}) & 4'h7] <= c2;
                        sfd[(sfw + {2'd0, n0} + {2'd0, n1}) & 4'h7] <= d2;
                        sfl[(sfw + {2'd0, n0} + {2'd0, n1}) & 4'h7] <= l2;
                        sfz[(sfw + {2'd0, n0} + {2'd0, n1}) & 4'h7] <= z2;
                    end
                    sfw <= sfw + {2'd0, n0} + {2'd0, n1} + {2'd0, n2};
                end

                // Y 段: 新帧首段 -> 初始化上下文 (后写优先; X 若为 END 已进快照)
                if (y_v && !y_bad && !yfin) begin
                    if (y_tlp) begin
                        tcnt  <= {6'd0, yc};
                        hist  <= hist_i;
                        crc_b <= 32'hFFFFFFFF;
                        {lag3, lag2, lag1, lag0} <= lag_i;
                    end else begin
                        dcnt  <= {2'd0, yc};
                        dhist <= dhist_i;
                    end
                end
            end
        end
    end

    // ==================================================================
    // D 级: 快照 -> 判决材料 (hist 按帧长对齐: 字节 k 回到窗口字节 k)
    // ==================================================================
    wire [5:0]   esh = (n_end[7:5] != 3'b000) ? 6'd0 : (6'd32 - {1'b0, n_end[4:0]});
    wire [255:0] hs  = hend >> {esh, 3'b000};
    wire [31:0] hw0 = hs[31:0],    hw1 = hs[63:32],  hw2 = hs[95:64],  hw3 = hs[127:96],
                hw4 = hs[159:128], hw5 = hs[191:160], hw6 = hs[223:192], hw7 = hs[255:224];
    // 帧字节 k 位于 hs 的 [8k+7:8k]; hw0 = {b3,b2,b1,b0}, hw1 = {b7,b6,b5,b4} ...
    wire [11:0]  seq_e = {hw0[3:0], hw0[15:8]};              // {b0[3:0], b1}
    wire [95:0]  hdr_e = {hw3[15:0], hw2, hw1, hw0[31:16]};  // b13..b2
    wire [127:0] dw_e  = {hw7[15:0], hw6, hw5, hw4, hw3[31:16]}; // b29..b14
    // 载荷 DW 数: 帧长 n_end = seq2 + 头(12/16) + 载荷 + LCRC4, 故
    //   ndw = (n_end - 18 - (Fmt[0] ? 4 : 0)) / 4
    // 这样不依赖具体头字节布局, 3DW/4DW 头都成立.
    wire [7:0]  snap_pl_bytes = (n_end >= (hw0[23] ? 8'd22 : 8'd18)) ?
                                (n_end - (hw0[23] ? 8'd22 : 8'd18)) : 8'd0;
    wire [5:0]  snap_ndw      = {2'b00, snap_pl_bytes[7:2]};
    // Posted 判定按 Fmt/Type (线上首字节, E27/E48): MemWr32/64 (40h/60h) 及
    // Msg/MsgD (byte2[4:3]==2'b10, 如 Set_Slot_Power_Limit=74h) 均属 Posted 通道
    wire posted_e  = (hw0[23:16] == 8'h40) || (hw0[23:16] == 8'h60) ||
                     (hw0[20:19] == 2'b10);          // b2[4:3] (Msg/MsgD 类型)
    // [E64] 收到的完成包 (Cpl/CplD: Type=01010) 不消耗我们通告给主机的 P/NP 信用
    // (完成包属于 CP 信用, 是另一个方向); 旧版会误记账导致主机侧信用耗尽
    wire is_cpl_e  = (hw0[20:16] == 5'b01010);
    wire hasdata_e = hw0[22];        // Fmt[1]=1 表示带数据载荷

    // ==================================================================
    // E/F 级: 结算 / 装载 / ACK 帧 (E33v2 三级流水)
    // ==================================================================
    // 勘误 E30: Seq_Num 字段位置经 RP 实测帧对齐 -- RP 的 ACK(1)=
    // {00,00,00,01,crc}, NAK={10,00,00,01,crc}: seq[11:8] 在 b2[3:0],
    // seq[7:0] 在 b3。CRC16 覆盖 {b3,b2,b1,b0} (反序, 已对 RP NAK 的 CRC 手工验证)。
    reg [1:0]  ack_beat;
    reg [11:0] ackd_r, nakd_r;
    reg        chk_pend;               // D 级输出: 判决材料已就绪
    reg [11:0] chk_seq;                // 帧序号
    reg        chk_ok;                 // LCRC+长度判决
    reg [95:0] chk_hdr;                // 头快照
    reg [127:0] chk_dw;                // 数据快照
    reg [1:0]  chk_ch;                 // 信用通道
    reg        is_cpl_q;               // [E64] 本帧是完成包 (不消耗 P/NP 信用)
    reg        chk_has_data;           // E48: 带数据载荷标记
    reg [5:0]  chk_ndw;                // 本帧载荷 DW 数 (E48 信用归还用)
    reg        arm_vld;                // E 级输出: 结算完成, 待装载
    reg        arm_isnak;
    reg        arm_isnew;
    reg [11:0] arm_rseq;               // 本帧序号
    reg [11:0] arm_n1;                 // next_rcv_seq - 1
    // DLLP CRC16 判决 1 拍流水 (纯寄存器出发)
    reg        dchk_pend;
    reg [47:0] dchk_buf;
    // 组合超前节拍 (adv 当拍呈现下一拍)
    wire [1:0] ack_beat_eff = ack_adv ? (ack_beat + 2'd1) : ack_beat;
    reg        nak_pend;
    wire [47:0] ackd_field = {crc16_dllp({ackd_r[7:0], {4'h0, ackd_r[11:8]}, 8'h00, 8'h00}),
                              ackd_r[7:0], {4'h0, ackd_r[11:8]}, 8'h00, 8'h00};
    wire [47:0] nakd_field = {crc16_dllp({nakd_r[7:0], {4'h0, nakd_r[11:8]}, 8'h00, 8'h10}),
                              nakd_r[7:0], {4'h0, nakd_r[11:8]}, 8'h00, 8'h10};
    wire [47:0] ack_frame = nak_pend ? nakd_field : ackd_field;

    // 序号比较 (模 4096): a 旧于 b (a != b 且差 < 2048)
    function rseq_lt;
        input [11:0] a;
        input [11:0] b;
        begin
            rseq_lt = ((b - a) < 12'h800) && (b != a);
        end
    endfunction

    reg [11:0] next_rcv_seq;
    wire tlp_bad_e = chk_pend && (~chk_ok ||
                    (chk_seq != next_rcv_seq && !rseq_lt(chk_seq, next_rcv_seq)));
    wire tlp_ok_e  = chk_pend && chk_ok && (chk_seq == next_rcv_seq);
    wire dllp_bad_e = dchk_pend && (dchk_buf[47:32] != crc16_dllp(dchk_buf[31:0]));
    // 同拍内完成判决的短帧 (yfin/e_fin) 与快照 (snap_v) 同时到达时, 快照优先
    wire mini_d = (yfin || e_fin) && !snap_v;

    // ACK/NAK 帧符号 (组合, 2 拍 x 4 lane)
    always @(*) begin
        case (ack_beat_eff)
            2'd0: begin
                ack_sym_a = 8'h5C;            ack_k_a = 1'b1;
                ack_sym_b = ack_frame[ 7: 0]; ack_k_b = 1'b0;
                ack_sym_c = ack_frame[15: 8]; ack_k_c = 1'b0;
                ack_sym_d = ack_frame[23:16]; ack_k_d = 1'b0;
            end
            default: begin
                ack_sym_a = ack_frame[31:24]; ack_k_a = 1'b0;
                ack_sym_b = ack_frame[39:32]; ack_k_b = 1'b0;
                ack_sym_c = ack_frame[47:40]; ack_k_c = 1'b0;
                ack_sym_d = 8'hFD;            ack_k_d = 1'b1;   // Spec 4.2.2: 8b/10b DLLP END
            end
        endcase
    end

    // 级内顺序: 先做 E/F 级的清零与结算, 再做 D 级置位 (同拍新帧不被清零覆盖)
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            next_rcv_seq <= 12'd0;
            dllp_ok <= 1'b0; dllp_field <= 48'd0;
            rxc_en <= 1'b0; rxc_ch <= 2'd0; rxc_has_data <= 1'b0; rxc_ndw <= 6'd0;
            rx_tlp_vld <= 1'b0; rx_tlp_seq <= 12'd0; rx_tlp_hdr <= 96'd0;
            rx_tlp_dw <= 128'd0;
            ack_req <= 1'b0; ackd_r <= 12'd0; nakd_r <= 12'd0; nak_pend <= 1'b0;
            chk_pend <= 1'b0; chk_seq <= 12'd0; chk_ok <= 1'b0;
            chk_hdr <= 96'd0; chk_dw <= 128'd0; chk_ch <= 2'd0; chk_has_data <= 1'b0;
            chk_ndw <= 6'd0;
            arm_vld <= 1'b0; arm_isnak <= 1'b0; arm_isnew <= 1'b0; is_cpl_q <= 1'b0;
            arm_rseq <= 12'd0; arm_n1 <= 12'd0;
            dchk_pend <= 1'b0; dchk_buf <= 48'd0;
            rcvd_ack <= 1'b0; rcvd_ackd <= 12'd0;
            rcvd_nak <= 1'b0; rcvd_nakd <= 12'd0;
            ack_beat <= 2'd0;
        end else begin
            dllp_ok    <= 1'b0;
            rxc_en     <= 1'b0;
            rx_tlp_vld <= 1'b0;
            rcvd_ack   <= 1'b0;
            rcvd_nak   <= 1'b0;
            if (!link_up) next_rcv_seq <= 12'd0;   // E37: Recovery 保留 next_rcv_seq

            if (!en) begin
                // 链路无效/Recovery: 清在途帧捕获与发包
                chk_pend <= 1'b0; arm_vld <= 1'b0; dchk_pend <= 1'b0;
                ack_req <= 1'b0; nak_pend <= 1'b0; ack_beat <= 2'd0;
            end else begin
                // ---- E 级: DLLP CRC16 判决 ----
                if (dchk_pend) begin
                    dchk_pend <= 1'b0;
                    if (!dllp_bad_e) begin
                        dllp_ok    <= 1'b1;
                        dllp_field <= dchk_buf;
                        // 收到的 ACK/NAK: Seq_Num = {b2[3:0], b3} (勘误 E30)
                        if (dchk_buf[7:4] == 4'h0) begin
                            rcvd_ack  <= 1'b1;
                            rcvd_ackd <= {dchk_buf[19:16], dchk_buf[31:24]};
                        end else if (dchk_buf[7:4] == 4'h1) begin
                            rcvd_nak  <= 1'b1;
                            rcvd_nakd <= {dchk_buf[19:16], dchk_buf[31:24]};
                        end
                    end
                end

                // ---- E 级: TLP 结算 (全部由寄存器出发) ----
                if (chk_pend) begin
                    chk_pend  <= 1'b0;
                    arm_isnew <= (chk_seq == next_rcv_seq);
                    arm_rseq  <= chk_seq;
                    arm_n1    <= next_rcv_seq - 12'd1;
                    arm_isnak <= (~chk_ok) ||
                                 (chk_seq != next_rcv_seq && !rseq_lt(chk_seq, next_rcv_seq));
                    arm_vld   <= 1'b1;
                    // 仅新序号帧递交 TL + 消耗信用
                    if (chk_ok && chk_seq == next_rcv_seq) begin
                        next_rcv_seq <= next_rcv_seq + 12'd1;
                        rx_tlp_vld   <= 1'b1;
                        rx_tlp_seq   <= chk_seq;
                        rx_tlp_hdr   <= chk_hdr;
                        rx_tlp_dw    <= chk_dw;
                        rxc_en       <= !is_cpl_q;      // [E64] Cpl 不计入我们的信用
                        rxc_ch       <= chk_ch;
                        rxc_has_data <= chk_has_data;
                        rxc_ndw      <= chk_ndw;
                    end
                end

                // ---- F 级: 装载 ackd_r/nakd_r + 置 ack_req ----
                // (E33c) ack_beat 必须在此复位: 否则残留值 3 使新 ACK 帧首拍
                // 直接输出尾拍 {crc_hi,FD} 且立即清 ack_req
                if (arm_vld && !ack_req && !nak_pend) begin
                    if (arm_isnak) begin
                        nakd_r   <= arm_n1;
                        nak_pend <= 1'b1;
                    end else begin
                        ackd_r <= arm_isnew ? arm_rseq : arm_n1;
                    end
                    ack_req  <= 1'b1;
                    ack_beat <= 2'd0;
                    arm_vld  <= 1'b0;
                end

                // ACK/NAK 流发送 (符号组合输出, 此处按 adv 推进/完成)
                if (ack_req && ack_grant && ack_adv) begin
                    if (ack_beat == 2'd1) begin
                        ack_req  <= 1'b0;
                        nak_pend <= 1'b0;
                    end else begin
                        ack_beat <= ack_beat + 2'd1;
                    end
                end

                // ---- D 级: 判决材料 ----
                if (dsnap_v && (dn_end == 4'd6)) begin
                    dchk_pend <= 1'b1;
                    dchk_buf  <= {dh_end[63:32], dh_end[31:16]};
                end
                if (snap_v) begin
                    chk_pend     <= 1'b1;
                    chk_seq      <= seq_e;
                    chk_hdr      <= hdr_e;
                    chk_dw       <= dw_e;
                    chk_ch       <= posted_e ? 2'd0 : 2'd1;
                    chk_has_data <= hasdata_e;
                    chk_ndw      <= snap_ndw;
                    is_cpl_q     <= is_cpl_e;
                    // 勘误 E62: 帧长上限 64 -> 160 (支持 3DW/4DW 头 + 128B 载荷 = 148 字节),
                    // 与 DevCap 通告的 MPS=128 一致 (旧上限会让主机的大块 MemWr 被 NAK)
                    chk_ok       <= (n_end >= 8'd18) && (n_end <= 8'd160) &&
                                    ({lag3e, lag2e, lag1e, lag0e} == ~crc_end);
                end else if (mini_d) begin
                    // 同拍内 END 的短 TLP: 长度必非法 -> NAK
                    chk_pend     <= 1'b1;
                    chk_seq      <= {yq[3:0], yq[15:8]};
                    chk_hdr      <= 96'd0;
                    chk_dw       <= 128'd0;
                    chk_ch       <= 2'd0;
                    chk_has_data <= 1'b0;
                    chk_ndw      <= 6'd0;
                    chk_ok       <= 1'b0;
                end
            end
        end
    end

    // ==================================================================
    // 统计 (各级增量求和, 同拍多事件不丢计数)
    // ==================================================================
    wire tlp_bad_c  = (x_v && x_kill &&  x_tlp) || (e_bad &&  e_tlp);
    wire tlp_bad_y  = y_v && y_bad  &&  y_tlp;
    wire dllp_bad_c = (x_v && x_kill && !x_tlp) || (e_bad && !e_tlp);
    wire dllp_bad_y = y_v && y_bad  && !y_tlp;
    wire dllp_bad_d = dsnap_v && (dn_end != 4'd6);
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            stat_tlp_ok  <= 16'd0;
            stat_tlp_bad <= 16'd0;
            stat_dllp_bad<= 16'd0;
        end else if (en) begin
            stat_tlp_ok  <= stat_tlp_ok  + {15'd0, tlp_ok_e};
            stat_tlp_bad <= stat_tlp_bad + {15'd0, tlp_bad_c} + {15'd0, tlp_bad_y} + {15'd0, tlp_bad_e};
            stat_dllp_bad<= stat_dllp_bad + {15'd0, dllp_bad_c} + {15'd0, dllp_bad_y} +
                           {15'd0, dllp_bad_d} + {15'd0, dllp_bad_e};
        end
    end

    // ==================================================================
    // B 级时序块
    // ==================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            flush <= 3'd7;
            fstate <= F_IDLE; cap_to <= 8'd0;
            x_v <= 1'b0; x_tlp <= 1'b0; x_end <= 1'b0; x_kill <= 1'b0;
            xq <= 32'd0; xc <= 3'd0;
            y_v <= 1'b0; y_tlp <= 1'b0; y_bad <= 1'b0; yfin <= 1'b0;
            yq <= 24'd0; yc <= 2'd0;
            e_fin <= 1'b0; e_bad <= 1'b0; e_tlp <= 1'b0;
        end else begin
            if (!link_up || in_recovery) flush <= 3'd7;
            else if (flush != 3'd0)     flush <= flush - 3'd1;

            x_v    <= x_vw;
            x_tlp  <= (fstate == F_TLP);
            x_end  <= x_endw;
            x_kill <= x_killw;
            xq     <= {xq3, xq2, xq1, xq0};
            xc     <= xc_w;
            y_v    <= y_vw;
            y_tlp  <= y_tlpw;
            y_bad  <= y_badw;
            yfin   <= yfinw;
            yq     <= {yq2, yq1, yq0};
            yc     <= ycw;
            e_fin  <= e_issuew;
            e_bad  <= e_badw;
            e_tlp  <= e_tlpw;
            fstate <= fstate_n;
            cap_to <= (fstate_n == F_IDLE || fr_evt || to_hit) ? 8'd0 : (cap_to + 8'd1);
        end
    end

    assign ackd_seq = ackd_r;
    assign nakd_seq = nakd_r;
    assign ack_last = (ack_beat == 2'd1);   // 寄存器值 = dl_adv 时刚消费的拍
    assign ack_tag  = ack_beat[0];

endmodule
