`timescale 1ns/1ps
`include "pcie_ep_params.vh"
//-----------------------------------------------------------------------------
// tl_dma.v -- TL 层顶层: 配置空间 + BAR0 用户窗口 + BAR1 DMA 寄存器 + 小型 DMA (E64)
//
// 对外接口 (用户只需接这些):
//   * BAR0 寄存器窗口 : bar0_we/bar0_addr/bar0_wdata/bar0_rdata   (4KB, 用户自定义)
//   * AXI-Stream      : m_axis (host->FPGA 数据出), s_axis (FPGA->host 数据入)
//   * BAR1 控制寄存器 : 主机通过 MemWr/MemRd 访问 (src/len/ctrl/status)
//
// 数据通路
//   FPGA->host: s_axis(32bit) --串行化--> 载荷字节流 --> MemWr TLP(3DW 头, <=128B)
//               (<=16B 的小包先在 D_PRE 预取到 ld_data, 不走 pl_* 流)
//               --> tx_arb (P 信用) --> dl_tx
//   host->FPGA: MemRd TLP(3DW 头, 每包 4/8/12/16B, NP 信用)
//               --> 主机 CplD --> rx 分流 --> cpl_rx (Tag/RID/Status/BC/超时) --> m_axis(1..4 拍)
//
// CplD 头布局 (Spec 2.0 Table 2-12, 与本核 tl_cfg 的组包一致):
//   byte 0    : Fmt | Type(01010)
//   byte 4-5  : Completer ID
//   byte 6    : {Status[2:0], R, ByteCount[11:8]}
//   byte 7    : ByteCount[7:0]
//   byte 8-9  : Requester ID
//   byte 10   : Tag
//   byte 11   : Lower Address[6:0], R
//
// v1 限制: 单 outstanding MemRd (Tag=0); 每包最多 4DW 数据; 完成包需匹配 Tag/RID。
//-----------------------------------------------------------------------------
module tl_dma #(
    parameter [15:0] VENDOR_ID        = `PCIE_VENDOR_ID,
    parameter [15:0] DEVICE_ID        = `PCIE_DEVICE_ID,
    parameter [7:0]  REV_ID           = `PCIE_REV_ID,
    parameter [15:0] SUBSYS_VENDOR_ID = `PCIE_SUBSYS_VID,
    parameter [15:0] SUBSYS_ID        = `PCIE_SUBSYS_ID,
    parameter [31:0] BAR0_MASK        = 32'hFFFF_F000,
    parameter [31:0] BAR1_MASK        = 32'hFFFF_F000,
    parameter [15:0] RD_TO            = 16'd40000   // MemRd 完成包超时 (拍)
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        link_up,
    input  wire        dl_active,
    input  wire        in_recovery,
    input  wire        cur_gen2,
    input  wire        msi_req,
    input  wire [31:0] dbg_lb,          // [E67] 顶层回环缓冲状态 {lb_cnt,lb_wr,lb_rd}

    // ---- 接收 TLP (来自 dl_rx) ----
    input  wire        rx_tlp_vld,
    input  wire [11:0] rx_tlp_seq,
    input  wire [95:0] rx_tlp_hdr,
    input  wire [127:0] rx_tlp_dw,

    // ---- 发送 TLP (到 dl_tx) ----
    output wire        ld_vld,
    output wire [95:0] ld_hdr,
    output wire [127:0] ld_data,
    output wire [5:0]  ld_ndw,
    output wire [1:0]  ld_type,
    input  wire        ld_rdy,
    output wire        pl_vld,
    output wire [7:0]  pl_data,
    input  wire        pl_rdy,

    // ---- 用户接口 1: BAR0 寄存器窗口 ----
    output wire        bar0_we,
    output wire [9:0]  bar0_addr,
    output wire [31:0] bar0_wdata,
    input  wire [31:0] bar0_rdata,

    // ---- 用户接口 2: AXI-Stream ----
    output wire        m_axis_tvalid,
    output wire [31:0] m_axis_tdata,
    output wire [3:0]  m_axis_tkeep,
    output wire        m_axis_tlast,
    input  wire        m_axis_tready,
    input  wire        s_axis_tvalid,
    input  wire [31:0] s_axis_tdata,
    input  wire [3:0]  s_axis_tkeep,
    input  wire        s_axis_tlast,
    output wire        s_axis_tready,

    // ---- 状态 ----
    output wire        dma_busy,
    output wire        dma_done,
    output wire        dma_err,
    output wire        dma_dir          // 1 = FPGA->host (写), 0 = host->FPGA (读)
);
    localparam [1:0] T_CPL = 2'd0, T_POST = 2'd1, T_NP = 2'd2;
    // 错误码 (BAR1 STATUS[15:8])
    localparam [7:0] ERR_CPL   = 8'h01;   // 完成包 Status != SC (UR/CA/CRS)
    localparam [7:0] ERR_UDF   = 8'h02;   // 写方向载荷欠载
    localparam [7:0] ERR_TMO   = 8'h03;   // 读方向 completion 超时
    localparam [7:0] ERR_PARAM = 8'h04;   // 启动参数非法 (len/src 对齐等)
    localparam [7:0] ERR_BC    = 8'h05;   // Cpl ByteCount 与请求长度不符
    localparam [7:0] DMA_TAG   = 8'd0;    // 单 outstanding, 固定 Tag 0

    reg  dma_msi_pend;          // DMA 完成中断请求 (E64), 与 msi_req 或后送 tl_cfg
    reg  [31:0] m_axis_last_q;  // 最近一个 m_axis 数据字 (BAR1 0x18 可读)
    reg  [15:0] m_axis_cnt;     // m_axis 已接收拍数 (BAR1 0x1C 可读)
    reg  [127:0] dma_wdata;     // 写方向 <=16B 小包: 先从 s_axis 预取到 ld_data

    // ==================================================================
    // 1. 接收分流: Type=01010 (Cpl/CplD) 不进配置空间
    // ==================================================================
    // Type 在 TLP byte0 (hdr[7:0]) 的低 5 位; 01010 = Cpl/CplD
    wire       rx_is_cpl  = (rx_tlp_hdr[4:0] == 5'b0_1010);
    wire       rx_req_vld = rx_tlp_vld && !rx_is_cpl;
    wire       rx_cpl_vld = rx_tlp_vld &&  rx_is_cpl;

    wire [7:0]  cpl_tag    = rx_tlp_hdr[87:80];                    // byte10
    wire [2:0]  cpl_stat   = rx_tlp_hdr[55:53];                    // byte6[7:5]
    wire [11:0] cpl_bc     = {rx_tlp_hdr[52:48], rx_tlp_hdr[63:56]}; // byte6[3:0],byte7
    // CplD 数据拍数 = ByteCount/4, 单包最多 4DW (本设计 MemRd 最大 16B)
    wire [9:0]  cpl_bc_dw  = cpl_bc[11:2];
    wire [2:0]  cpl_beats  = (cpl_bc_dw > 10'd4) ? 3'd4 : cpl_bc_dw[2:0];

    // ==================================================================
    // 2. 配置空间 + BAR0 (复用 tl_cfg; 请求走它, 完成包被旁路)
    // ==================================================================
    wire        cfg_ld_vld;
    wire [95:0] cfg_ld_hdr;
    wire [127:0] cfg_ld_data;
    wire [5:0]  cfg_ld_ndw;
    wire [1:0]  cfg_ld_type;
    wire [15:0] cfg_bdf;          // 本设备 BDF (tl_cfg 锁存) -> DMA RequesterID

    wire        bar1_we;
    wire [9:0]  bar1_addr;
    wire [31:0] bar1_wdata;
    wire [31:0] bar1_rdata;

    tl_cfg #(
        .VENDOR_ID(VENDOR_ID), .DEVICE_ID(DEVICE_ID), .REV_ID(REV_ID),
        .SUBSYS_VENDOR_ID(SUBSYS_VENDOR_ID), .SUBSYS_ID(SUBSYS_ID),
        .BAR0_MASK(BAR0_MASK), .BAR1_MASK(BAR1_MASK)
    ) u_cfg (
        .clk(clk), .rst_n(rst_n),
        .link_up(link_up), .dl_active(dl_active),
        .cur_gen2(cur_gen2),
        .rx_tlp_vld(rx_req_vld), .rx_tlp_seq(rx_tlp_seq),
        .rx_tlp_hdr(rx_tlp_hdr), .rx_tlp_dw(rx_tlp_dw),
        .ld_vld(cfg_ld_vld), .ld_hdr(cfg_ld_hdr), .ld_data(cfg_ld_data),
        .ld_ndw(cfg_ld_ndw), .ld_type(cfg_ld_type), .ld_rdy(ld_rdy),
        .bar0_rdata(bar0_rdata), .bar0_we(bar0_we), .bar0_wdata(bar0_wdata),
        .bar0_addr(bar0_addr),
        .msi_req(msi_req | dma_msi_pend),
        .cfg_bdf(cfg_bdf),
        .bar1_rdata(bar1_rdata), .bar1_we(bar1_we),
        .bar1_wdata(bar1_wdata), .bar1_addr(bar1_addr)
    );

    // ==================================================================
    // 3. BAR1 寄存器组
    // ==================================================================
    reg  [31:0] dma_src_lo, dma_src_hi, dma_len;
    reg  [3:0]  dma_ctrl;
    reg  [15:0] dma_done_cnt;
    reg  [15:0] tx_req_cnt;      // 已发出的 DMA 请求 TLP 数 (调试)
    reg  [15:0] rx_cpl_cnt;      // 已收到的 Cpl/CplD 数 (调试)
    reg         dma_busy_r, dma_done_r, dma_err_r;
    reg  [7:0]  dma_errcode;

    // STATUS: [15:8]=errcode, [2]=err, [1]=done, [0]=busy (与驱动 ST_* / 文档一致)
    wire [31:0] dma_status = {16'd0, dma_errcode, 5'd0,
                              dma_err_r, dma_done_r, dma_busy_r};

    // bar1_addr 已经是字地址 (mem_addr[11:2]), 直接比较低 6 位
    assign bar1_rdata = (bar1_addr[5:0] == 6'd6) ? m_axis_last_q :
                        (bar1_addr[5:0] == 6'd7) ? {16'd0, m_axis_cnt} :
                        (bar1_addr[5:0] == 6'd0) ? dma_src_lo :
                        (bar1_addr[5:0] == 6'd1) ? dma_src_hi :
                        (bar1_addr[5:0] == 6'd2) ? dma_len :
                        (bar1_addr[5:0] == 6'd3) ? {28'd0, dma_ctrl} :
                        (bar1_addr[5:0] == 6'd4) ? dma_status :
                        (bar1_addr[5:0] == 6'd5) ? {16'd0, dma_done_cnt} :
                        (bar1_addr[5:0] == 6'd8) ? {16'd0, cfg_bdf} :
                        (bar1_addr[5:0] == 6'd9) ? {16'd0, tx_req_cnt} :
                        (bar1_addr[5:0] == 6'd10) ? {16'd0, rx_cpl_cnt} :
                        (bar1_addr[5:0] == 6'd11) ? dbg_lb : 32'd0;

    // ==================================================================
    // 4. 状态机寄存器
    // ==================================================================
    localparam [2:0] D_IDLE = 3'd0, D_REQ = 3'd1, D_WR = 3'd2,
                     D_RD = 3'd3, D_DONE = 3'd4, D_ERR = 3'd5, D_PRE = 3'd6;

    reg  [2:0]  dst;
    reg  [2:0]  pre_dw;         // D_PRE 预取字数
    reg  [31:0] xfer_left;
    reg  [7:0]  beat_bytes;
    reg  [7:0]  byte_idx;
    reg  [31:0] ser_word;
    reg  [2:0]  ser_cnt;
    reg         dma_dir_wr;

    // 请求头 (组合; 必须在 assign 之前声明)
    // 本 TLP 的载荷字节数 (组合, 请求拍即有效)
    //  写: 每包最多 128B, 最后一包可为 4..128B;
    //  读: 每包最多 16B, 最后一包可为 4/8/12/16B (按剩余长度, 禁止越界读)
    wire [7:0] req_bytes = dma_dir_wr ?
                           ((xfer_left >= 32'd128) ? 8'd128 : xfer_left[7:0]) :
                           ((xfer_left >= 32'd16)  ? 8'd16  : xfer_left[7:0]);
    // ---- 3DW 头逐字节定义 (ld_hdr 96bit, 仅支持 32 位地址) ----
    //  Byte0 = {Fmt,Type}  Byte1 = TC/Attr  Byte2 = R  Byte3 = Length[7:0]
    //  Byte4/5 = RequesterID(BE)  Byte6 = Tag  Byte7 = {LastDWBE,FirstDWBE}
    //  Byte8..11 = Address[31:2] 大端 (与 tl_cfg 的 hdr_dw2 解析一致)
    wire [7:0] hb3        = {6'd0, req_bytes[7:2]};
    wire [7:0] hb7        = (req_bytes > 8'd4) ? 8'hFF : 8'h0F;   // 多 DW: Last=First=F
    wire [7:0] hb8        = dma_src_lo[31:24];
    wire [7:0] hb9        = dma_src_lo[23:16];
    wire [7:0] hb10       = dma_src_lo[15:8];
    wire [7:0] hb11       = {dma_src_lo[7:2], 2'b00};

    // Byte4/5 = RequesterID = 本设备 BDF (否则主机侧会当作非法请求)
    // Spec Fig 2-14: 头内每个 DW 按 MSB-first 字节序 -> Byte4 = RequesterID[15:8] = Bus,
    //                                       Byte5 = RequesterID[7:0] = Dev/Fn
    wire [95:0] dma_memwr_hdr = {hb11, hb10, hb9, hb8, hb7,
                                 8'h00, cfg_bdf[7:0], cfg_bdf[15:8],
                                 hb3, 8'h00, 8'h00, 8'h40};
    wire [95:0] dma_memrd_hdr = {hb11, hb10, hb9, hb8,
                                 hb7, 8'h00, cfg_bdf[7:0], cfg_bdf[15:8],
                                 hb3, 8'h00, 8'h00, 8'h00};  // 3DW MemRd: 地址在 byte8..11

    wire dma_req = (dst == D_REQ);

    // Recovery 期间不向 dl_tx 发起新的 DMA 请求 (dl_tx 也只在 L0 接收)
    assign ld_vld  = cfg_ld_vld | (dma_req & ~cfg_ld_vld & ~in_recovery);
    assign ld_hdr  = cfg_ld_vld ? cfg_ld_hdr :
                     (dma_dir_wr ? dma_memwr_hdr : dma_memrd_hdr);
    // 写方向 <=16B 的小包载荷已预取到 dma_wdata (dl_tx 从 ld_data 取);
    // 大包的载荷走 pl_* 流, dma_wdata 不参与。
    assign ld_data = cfg_ld_vld ? cfg_ld_data : dma_wdata;
    // MemRd 没有数据载荷 (4 只是头里的 Length 字段), ld_ndw 必须是 0;
    // 否则 dl_tx 会多拼 16 字节 0 载荷 -> 主机判为 Malformed TLP, 不回 CplD
    assign ld_ndw  = cfg_ld_vld ? cfg_ld_ndw :
                     (dma_dir_wr ? req_bytes[7:2] : 6'd0);
    assign ld_type = cfg_ld_vld ? cfg_ld_type : (dma_dir_wr ? T_POST : T_NP);

    // 载荷字节流: s_axis(32bit) 串行化 -> pl_* (1 字节/拍, 与 dl_tx 接口一致)
    // [E67] 载荷欠载看门狗: s_axis 一直没数据时, 用 0 填完当前 TLP, 避免把整条链路锁死
    reg [11:0] udf_cnt;
    wire       pl_force = (udf_cnt >= 12'd1024) && (dst == D_WR) && (byte_idx < beat_bytes);
    assign pl_vld  = (dst == D_WR) && ((ser_cnt != 3'd0) || pl_force);
    assign pl_data = pl_force ? 8'h00 : ser_word[7:0];
    // D_PRE: 写方向 <=16B 的小包先预取 1..4 个 32bit 字到 dma_wdata
    assign s_axis_tready = !in_recovery &&
                           (((dst == D_WR) && (ser_cnt == 3'd0) && (byte_idx < beat_bytes)) ||
                            ((dst == D_PRE) && (req_bytes <= 8'd16) && (pre_dw < req_bytes[4:2])));

    assign dma_busy = dma_busy_r;
    assign dma_done = dma_done_r;
    assign dma_err  = dma_err_r;
    assign dma_dir  = dma_dir_wr;

    // ==================================================================
    // 5. 完成包 -> m_axis (按 CplD ByteCount 输出 1..4 拍 x 32bit)
    // ==================================================================
    reg  [127:0] cpl_data_q;
    reg  [2:0]   m_axis_pos;        // 当前输出的拍号 0..beats-1
    reg  [2:0]   m_axis_beats;      // 本完成包的数据拍数 (1..4)
    reg          m_axis_vld, m_axis_last_r;
    reg  [31:0]  m_axis_data_r;
    reg          cpl_pend;
    reg  [2:0]   cpl_stat_q;
    reg  [11:0]  cpl_bc_q;          // 已捕获完成包的 ByteCount
    reg  [7:0]   rd_bytes_q;        // 最近一次 MemRd 请求的字节数
    reg          rd_os;             // 有 outstanding MemRd (只在此期间接收 Cpl)
    reg  [15:0]  rd_timer;          // 完成包超时计数


    assign m_axis_tvalid = m_axis_vld;
    assign m_axis_tdata  = m_axis_data_r;
    assign m_axis_tkeep  = 4'hF;
    assign m_axis_tlast  = m_axis_last_r;

    // 需要新字时装载串行化缓存
    wire [7:0] ser_need = beat_bytes - byte_idx;

    // ==================================================================
    // 6. 主时序
    // ==================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dma_src_lo <= 32'd0; dma_src_hi <= 32'd0; dma_len <= 32'd0;
            dma_ctrl <= 4'd0; dma_done_cnt <= 16'd0; dma_errcode <= 8'd0;
            dma_busy_r <= 1'b0; dma_done_r <= 1'b0; dma_err_r <= 1'b0;
            dst <= D_IDLE; xfer_left <= 32'd0;
            beat_bytes <= 8'd0; byte_idx <= 8'd0; ser_word <= 32'd0; ser_cnt <= 3'd0;
            dma_dir_wr <= 1'b0;
            cpl_data_q <= 128'd0; m_axis_pos <= 3'd0; m_axis_beats <= 3'd0;
            m_axis_vld <= 1'b0; m_axis_last_r <= 1'b0; m_axis_data_r <= 32'd0;
            cpl_pend <= 1'b0; cpl_stat_q <= 3'd0; dma_msi_pend <= 1'b0;
            cpl_bc_q <= 12'd0; rd_bytes_q <= 8'd0; rd_os <= 1'b0; rd_timer <= 16'd0;
            dma_wdata <= 128'd0; pre_dw <= 3'd0; udf_cnt <= 12'd0;
            m_axis_last_q <= 32'd0; m_axis_cnt <= 16'd0;
            tx_req_cnt <= 16'd0; rx_cpl_cnt <= 16'd0;
        end else begin
            // ---- BAR1 写 (E68: DMA busy 期间锁住 SRC/LEN/CTRL, 防止改飞行中参数) ----
            if (bar1_we && !dma_busy_r) begin
                case (bar1_addr[5:0])
                    6'd0: dma_src_lo <= bar1_wdata;
                    6'd1: dma_src_hi <= bar1_wdata;
                    6'd2: dma_len    <= bar1_wdata;
                    6'd3: dma_ctrl   <= bar1_wdata[3:0];
                    default: ;
                endcase
            end

            dma_msi_pend <= 1'b0;

            // [E67] 欠载计数 (D_WR 大包流 / D_PRE 小包预取 都算)
            if (((dst != D_WR) && (dst != D_PRE)) || s_axis_tvalid || (ser_cnt != 3'd0))
                udf_cnt <= 12'd0;
            else if (udf_cnt != 12'hFFF)
                udf_cnt <= udf_cnt + 12'd1;
            if (pl_force && pl_rdy) begin
                byte_idx   <= byte_idx + 8'd1;
                dma_err_r  <= 1'b1;
                dma_errcode <= ERR_UDF;    // 载荷欠载
            end

            // 调试计数
            if (dma_req && ld_rdy && !cfg_ld_vld && !in_recovery)
                tx_req_cnt <= tx_req_cnt + 16'd1;
            if (rx_cpl_vld) rx_cpl_cnt <= rx_cpl_cnt + 16'd1;

            // 读完成超时计数 (从 MemRd 发出到 Cpl 捕获)
            // Recovery 期间链路停顿不算超时
            if (rd_os && !cpl_pend && !in_recovery) begin
                if (rd_timer != 16'hFFFF) rd_timer <= rd_timer + 16'd1;
            end else begin
                rd_timer <= 16'd0;
            end

            // ---- m_axis 输出: 按 ByteCount 输出的 1..4 拍 ----
            if (m_axis_vld && m_axis_tready) begin
                m_axis_last_q <= m_axis_data_r;
                m_axis_cnt   <= m_axis_cnt + 16'd1;
                if (m_axis_pos == m_axis_beats - 3'd1) begin
                    m_axis_vld    <= 1'b0;
                    m_axis_pos    <= 3'd0;
                    m_axis_last_r <= 1'b0;
                end else begin
                    m_axis_pos    <= m_axis_pos + 3'd1;
                    m_axis_last_r <= (m_axis_pos == m_axis_beats - 3'd2);
                    case (m_axis_pos + 3'd1)
                        3'd1: m_axis_data_r <= cpl_data_q[63:32];
                        3'd2: m_axis_data_r <= cpl_data_q[95:64];
                        default: m_axis_data_r <= cpl_data_q[127:96];
                    endcase
                end
            end

            // ---- 完成包捕获 ----
            // 只在有 outstanding MemRd 且 Tag/RequesterID 匹配时接收;
            // 避免空闲时被垃圾/陈旧 Cpl 置位, 或与上一包的 m_axis 输出打架。
            if (rx_cpl_vld && rd_os && !cpl_pend && !m_axis_vld &&
                (cpl_tag == DMA_TAG) &&
                ({rx_tlp_hdr[71:64], rx_tlp_hdr[79:72]} == cfg_bdf)) begin
                cpl_stat_q <= cpl_stat;
                cpl_bc_q   <= cpl_bc;
                cpl_data_q <= rx_tlp_dw;
                cpl_pend   <= 1'b1;
                m_axis_pos   <= 3'd0;
                m_axis_beats <= cpl_beats;
                // 只有 SC 且 ByteCount 与请求一致时才把数据写到 m_axis,
                // 否则先报错, 避免向目的内存写入不完整/非法数据
                m_axis_vld   <= (cpl_stat == 3'b000) && (cpl_beats != 3'd0) &&
                                (cpl_bc == {4'd0, rd_bytes_q});
                m_axis_data_r <= rx_tlp_dw[31:0];
                m_axis_last_r <= (cpl_beats == 3'd1);
            end

            // ---- DMA 状态机 ----
            case (dst)
                D_IDLE: begin
                    dma_busy_r <= 1'b0;
                    if (dma_ctrl[0] && link_up && !in_recovery) begin
                        dma_ctrl[0] <= 1'b0;
                        // 启动参数校验 (驱动已限制, 硬件仍需兜底, 否则会发非法 TLP 或死锁)
                        if ((dma_len == 32'd0) || (dma_len[1:0] != 2'b00) ||
                            (dma_len > 32'd4096) || (dma_src_lo[1:0] != 2'b00) ||
                            (dma_src_hi != 32'd0)) begin
                            dma_busy_r  <= 1'b0;
                            dma_done_r  <= 1'b0;
                            dma_err_r   <= 1'b1;
                            dma_errcode <= ERR_PARAM;
                            dst         <= D_ERR;
                        end else begin
                            dma_busy_r  <= 1'b1;
                            dma_done_r  <= 1'b0;
                            dma_err_r   <= 1'b0;
                            dma_errcode <= 8'd0;
                            xfer_left   <= dma_len;
                            dma_dir_wr  <= dma_ctrl[1];
                            byte_idx    <= 8'd0;
                            ser_cnt     <= 3'd0;
                            pre_dw      <= 3'd0;
                            dma_wdata   <= 128'd0;
                            udf_cnt     <= 12'd0;
                            cpl_pend    <= 1'b0;
                            rd_os       <= 1'b0;
                            rd_timer    <= 16'd0;
                            m_axis_vld  <= 1'b0;
                            m_axis_pos  <= 3'd0;
                            // 写方向先预取 (小包从 ld_data 发, 大包走 pl_* 流)
                            dst         <= dma_ctrl[1] ? D_PRE : D_REQ;
                        end
                    end
                end

                // ---- 写方向: 计算本包长度; <=16B 时把载荷预取到 dma_wdata ----
                D_PRE: begin
                    beat_bytes <= req_bytes;
                    byte_idx   <= 8'd0;
                    if (req_bytes > 8'd16) begin
                        // 大包载荷由 pl_* 流提供, 不需要预取
                        dst <= D_REQ;
                    end else if (s_axis_tvalid) begin
                        case (pre_dw)
                            3'd0: dma_wdata[31:0]   <= s_axis_tdata;
                            3'd1: dma_wdata[63:32]  <= s_axis_tdata;
                            3'd2: dma_wdata[95:64]  <= s_axis_tdata;
                            default: dma_wdata[127:96] <= s_axis_tdata;
                        endcase
                        if (pre_dw == (req_bytes[4:2] - 3'd1)) begin
                            pre_dw <= 3'd0;
                            dst    <= D_REQ;
                        end else begin
                            pre_dw <= pre_dw + 3'd1;
                        end
                    end else if (udf_cnt >= 12'd1024) begin
                        // 小包载荷长时间不到: 不能永久 busy
                        dma_errcode <= ERR_UDF;
                        dma_err_r   <= 1'b1;
                        dst         <= D_ERR;
                    end
                end

                D_REQ: begin
                    byte_idx <= 8'd0;
                    // cfg 的 CplD 优先占用 ld_*; 冲突/Recovery 时本拍不发, 下拍重试
                    if (ld_rdy && !cfg_ld_vld && !in_recovery) begin
                        if (dma_dir_wr) begin
                            if (req_bytes <= 8'd16) begin
                                // 载荷已在 dma_wdata, 本 TLP 发出即完成
                                xfer_left    <= xfer_left - {24'd0, req_bytes};
                                dma_done_cnt <= dma_done_cnt + 16'd1;
                                dst          <= D_DONE;
                            end else begin
                                dst <= D_WR;
                            end
                        end else begin
                            rd_os      <= 1'b1;
                            rd_bytes_q <= req_bytes;
                            rd_timer   <= 16'd0;
                            dst        <= D_RD;
                        end
                    end
                end

                D_WR: begin
                    if (pl_force) begin
                        // byte_idx 由全局欠载逻辑推进
                    end else if ((ser_cnt != 3'd0) && pl_rdy) begin
                        ser_word <= {8'd0, ser_word[31:8]};
                        ser_cnt  <= ser_cnt - 3'd1;
                        byte_idx <= byte_idx + 8'd1;
                    end else if ((ser_cnt == 3'd0) && s_axis_tvalid &&
                                 (byte_idx < beat_bytes)) begin
                        ser_word <= s_axis_tdata;
                        ser_cnt  <= (ser_need >= 8'd4) ? 3'd4 : {1'b0, ser_need[1:0]};
                    end
                    if ((byte_idx == beat_bytes) && (ser_cnt == 3'd0)) begin
                        xfer_left <= xfer_left - {24'd0, beat_bytes};
                        dma_done_cnt <= dma_done_cnt + 16'd1;   // 每发完一个 TLP 计 1
                        if (xfer_left <= {24'd0, beat_bytes}) begin
                            dst <= D_DONE;
                        end else begin
                            // 多 TLP: 目的地址按本 TLP 载荷字节数推进
                            dma_src_lo <= dma_src_lo + {24'd0, beat_bytes};
                            dst <= D_PRE;   // 下一包可能是小包, 统一走预取判定
                        end
                    end
                end

                D_RD: begin
                    if (cpl_pend && !m_axis_vld) begin
                        cpl_pend <= 1'b0;
                        rd_os    <= 1'b0;
                        if (cpl_stat_q != 3'b000) begin
                            dma_errcode <= ERR_CPL;        // UR/CA/CRS
                            dma_err_r   <= 1'b1;
                            dst <= D_ERR;
                        end else if (cpl_bc_q != {4'd0, rd_bytes_q}) begin
                            dma_errcode <= ERR_BC;         // ByteCount 与请求不符
                            dma_err_r   <= 1'b1;
                            dst <= D_ERR;
                        end else begin
                            dma_done_cnt <= dma_done_cnt + 16'd1;
                            xfer_left <= (xfer_left > {24'd0, rd_bytes_q}) ?
                                         (xfer_left - {24'd0, rd_bytes_q}) : 32'd0;
                            if (xfer_left <= {24'd0, rd_bytes_q}) begin
                                dst <= D_DONE;
                            end else begin
                                // 下一个 MemRd: 源地址 + 本包字节数 (1..4DW)
                                dma_src_lo <= dma_src_lo + {24'd0, rd_bytes_q};
                                dst <= D_REQ;
                            end
                        end
                    end else if (rd_os && (rd_timer >= RD_TO)) begin
                        // 完成包丢失: 不能永久 busy, 报超时并结束
                        rd_os       <= 1'b0;
                        cpl_pend    <= 1'b0;
                        dma_errcode <= ERR_TMO;
                        dma_err_r   <= 1'b1;
                        dst         <= D_ERR;
                    end
                end

                D_DONE: begin
                    dma_busy_r  <= 1'b0;
                    dma_done_r  <= 1'b1;
                    dma_msi_pend <= dma_ctrl[2];    // 完成中断 (ctrl[2]=使能)
                    dst <= D_IDLE;
                end

                D_ERR: begin
                    dma_busy_r <= 1'b0;
                    rd_os      <= 1'b0;
                    cpl_pend   <= 1'b0;
                    dst <= D_IDLE;
                end
                default: dst <= D_IDLE;
            endcase
        end
    end

endmodule
