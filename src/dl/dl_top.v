`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// dl_top.v -- DLL 发送通道复用器 (可综合)
//
// 仲裁优先级 (Spec: FC 初始化 > ACK/NAK > TLP; UpdateFC 同 ACK 级):
//   fc (dl_fc: InitFC/UpdateFC) > ack (dl_rx) > tlp (dl_tx: TLP/重放)
//
// 与 frame_enc 的握手: 属主期间 dl_vld=1, frame_enc 每消费一拍脉冲 dl_adv,
// mux 把 dl_adv 转给当前属主; 属主以 last 标记末拍, mux 在 dl_adv && last
// 时当拍撤销 dl_vld (防止 frame_enc 多消费), 并清除属主。
// 节拍奇偶 (tag) 握手: frame_enc 仅在 tag 变化时消费, 生产者一拍更新符号。
// Gen2: 通道宽度 2 -> 4 符号 (FC 帧 2 拍 / ACK 帧 2 拍 / TLP 帧长/4 拍)。
//-----------------------------------------------------------------------------
module dl_top (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        link_up,
    input  wire        in_recovery,
    // -> frame_enc
    output wire        dl_vld,
    output wire [31:0] dl_data,
    output wire [3:0]  dl_k,
    output wire        dl_tag,
    input  wire        dl_adv,
    // dl_fc
    input  wire        fc_req,
    input  wire [7:0]  fc_sym_a,
    input  wire        fc_k_a,
    input  wire [7:0]  fc_sym_b,
    input  wire        fc_k_b,
    input  wire [7:0]  fc_sym_c,
    input  wire        fc_k_c,
    input  wire [7:0]  fc_sym_d,
    input  wire        fc_k_d,
    input  wire        fc_last,
    input  wire        fc_tag,
    output wire        fc_grant,
    output wire        fc_adv,
    // dl_rx (ACK/NAK)
    input  wire        ack_req,
    input  wire [7:0]  ack_sym_a,
    input  wire        ack_k_a,
    input  wire [7:0]  ack_sym_b,
    input  wire        ack_k_b,
    input  wire [7:0]  ack_sym_c,
    input  wire        ack_k_c,
    input  wire [7:0]  ack_sym_d,
    input  wire        ack_k_d,
    input  wire        ack_last,
    input  wire        ack_tag,
    output wire        ack_grant,
    output wire        ack_adv,
    // dl_tx
    input  wire        tlp_req,
    input  wire [7:0]  tlp_sym_a,
    input  wire        tlp_k_a,
    input  wire [7:0]  tlp_sym_b,
    input  wire        tlp_k_b,
    input  wire [7:0]  tlp_sym_c,
    input  wire        tlp_k_c,
    input  wire [7:0]  tlp_sym_d,
    input  wire        tlp_k_d,
    input  wire        tlp_last,
    input  wire        tlp_tag,
    output wire        tlp_grant,
    output wire        tlp_adv
);
    localparam [1:0] O_NONE = 2'd0, O_FC = 2'd1, O_ACK = 2'd2, O_TLP = 2'd3;

    reg [1:0] owner;

    wire owner_last = (owner == O_FC)  ? fc_last  :
                      (owner == O_ACK) ? ack_last :
                      (owner == O_TLP) ? tlp_last : 1'b0;
    wire frame_end  = dl_adv && owner_last;
    wire pick_fc    = (owner == O_NONE) && link_up && fc_req;
    wire pick_ack   = (owner == O_NONE) && link_up && !fc_req && ack_req;
    wire pick_tlp   = (owner == O_NONE) && link_up && !fc_req && !ack_req && tlp_req;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            owner <= O_NONE;
        end else if (!link_up || in_recovery) begin
            owner <= O_NONE;
        end else begin
            if (frame_end || owner == O_NONE) begin
                if (pick_fc)       owner <= O_FC;
                else if (pick_ack) owner <= O_ACK;
                else if (pick_tlp) owner <= O_TLP;
                else               owner <= O_NONE;
            end
        end
    end

    // frame_end 当拍即撤销 vld (防止 frame_enc 多消费)
    assign dl_vld = link_up && !in_recovery && (owner != O_NONE) && !frame_end;

    assign dl_data = (owner == O_FC)  ? {fc_sym_d, fc_sym_c, fc_sym_b, fc_sym_a} :
                     (owner == O_ACK) ? {ack_sym_d, ack_sym_c, ack_sym_b, ack_sym_a} :
                     (owner == O_TLP) ? {tlp_sym_d, tlp_sym_c, tlp_sym_b, tlp_sym_a} :
                                        32'h0000_0000;   // E34
    assign dl_k    = (owner == O_FC)  ? {fc_k_d, fc_k_c, fc_k_b, fc_k_a} :
                      (owner == O_ACK) ? {ack_k_d, ack_k_c, ack_k_b, ack_k_a} :
                      (owner == O_TLP) ? {tlp_k_d, tlp_k_c, tlp_k_b, tlp_k_a} :
                                         4'b0000;         // E34
    assign dl_tag   = (owner == O_FC)  ? fc_tag    :
                      (owner == O_ACK) ? ack_tag  : tlp_tag;

    assign fc_grant  = (owner == O_FC);
    assign ack_grant = (owner == O_ACK);
    assign tlp_grant = (owner == O_TLP);
    assign fc_adv    = dl_adv && (owner == O_FC);
    assign ack_adv   = dl_adv && (owner == O_ACK);
    assign tlp_adv   = dl_adv && (owner == O_TLP);

endmodule
