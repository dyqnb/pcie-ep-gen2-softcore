`timescale 1ns/1ps
`include "build_cfg.vh"   // 构建变体宏 (make_proj.tcl 生成: nodbg 定义 DEBUG_ILA_OFF)
//-----------------------------------------------------------------------------
// pcie_ep_top.v -- PCIe 软核 EP 板级顶层 (Gen1/Gen2, XC7A35T-FGG484-2 NIC 卡)
//
// 层次: gt_glue (IBUFDS_GTE2 + Xilinx 原厂 PIPE wrapper 栈) <-> pcie_ep_mac
//       <-> tl_cfg + tl_bar0 + 用户 doorbell->MSI 演示块
// 演示行为: 主机写 BAR0 word15 (doorbell) -> EP 发一条 MSI (posted MemWr,
//           目标/数据 = 主机经 MSI Cap 配置的 MsgAddr/MsgData)。
// LED: led_link   = 链路 L0 (点亮常亮)
//      led_active = TLP 收发活动指示 (翻转)
// Gen2: PIPE 32-bit @USRCLK 62.5MHz (Gen1) / 125MHz (Gen2); 训练后主机 RP
//       发起 directed speed change -> Recovery.Speed -> 5GT/s。
// 引脚: 见 design/constraints/pcie_ep_a35t.xdc (取自 ref/fpga XDMA 工程板卡)
//-----------------------------------------------------------------------------
module pcie_ep_top #(
    // 环回自检: 0=正常对主机, 1=近端PCS环回, 2=近端PMA环回 (无主机时可自检 PHY)
    parameter [2:0] LOOPBACK = 3'b000
) (
    input  wire       sys_clk_p,          // PCIe 参考时钟 100MHz 差分
    input  wire       sys_clk_n,
    input  wire       sys_rst_n,          // 板级复位
    input  wire       pcie_rxp,           // lane0 串行
    input  wire       pcie_rxn,
    output wire       pcie_txp,
    output wire       pcie_txn,
    output wire       led_link,
    output wire       led_active
);
    wire        tl_pl_vld;
    wire [7:0]  tl_pl_data;
    wire        tl_pl_rdy;

    // ---- DMA 演示内部信号 (不引出引脚; 需要观察可加 mark_debug 到 ILA) ----
    wire        m_axis_tvalid;
    wire [31:0] m_axis_tdata;
    wire        m_axis_tlast;
    wire        s_axis_tready;
    wire        dma_busy;
    wire        dma_done;
    wire        dma_err;
    wire        dma_dir;
    wire        s_axis_tvalid;
    wire [31:0] s_axis_tdata;
    wire        s_axis_tlast;
    wire        m_axis_tready;
    // ---- PHY ----
    wire        pipe_clk, pipe_rst_n, mmcm_lock, pclk_sel;
    wire [4:0]  gt_reset_fsm, rate_fsm;
    wire [2:0]  rxbuf_status;
    wire [31:0] pipe_tx_data, pipe_rx_data;
    wire [3:0]  pipe_tx_charisk, pipe_rx_charisk;
    wire        pipe_tx_elec_idle, pipe_tx_compliance, pipe_tx_detect_rx;
    wire [1:0]  pipe_powerdown;
    wire [1:0]  pipe_rate;
    wire        pipe_tx_deemph;
    wire        pipe_rx_polarity;
    wire        pipe_rx_valid, pipe_rx_elec_idle, pipe_phy_status;
    wire [2:0]  pipe_rx_status;

    gt_glue #(
        .LOOPBACK    (LOOPBACK),
        .SIM_SPEEDUP ("FALSE")
    ) u_phy (
        .refclk_p          (sys_clk_p),
        .refclk_n          (sys_clk_n),
        .sys_rst_n         (sys_rst_n),
        .pcie_rxp          (pcie_rxp),
        .pcie_rxn          (pcie_rxn),
        .pcie_txp          (pcie_txp),
        .pcie_txn          (pcie_txn),
        .pipe_clk          (pipe_clk),
        .pipe_rst_n        (pipe_rst_n),
        .mac_tx_data       (pipe_tx_data),
        .mac_tx_charisk    (pipe_tx_charisk),
        .mac_tx_elec_idle  (pipe_tx_elec_idle),
        .mac_tx_compliance (pipe_tx_compliance),
        .mac_tx_detect_rx  (pipe_tx_detect_rx),
        .mac_powerdown     (pipe_powerdown),
        .mac_rate          (pipe_rate),
        .mac_tx_deemph     (pipe_tx_deemph),
        .mac_rx_polarity   (pipe_rx_polarity),
        .mac_rx_data       (pipe_rx_data),
        .mac_rx_charisk    (pipe_rx_charisk),
        .mac_rx_valid      (pipe_rx_valid),
        .mac_rx_elec_idle  (pipe_rx_elec_idle),
        .mac_phy_status    (pipe_phy_status),
        .mac_rx_status     (pipe_rx_status),
        .mmcm_lock         (mmcm_lock),
        .pclk_sel          (pclk_sel),
        .gt_reset_fsm      (gt_reset_fsm),
        .rate_fsm          (rate_fsm),
        .rxbuf_status      (rxbuf_status)
    );

    // ---- MAC ----
    wire        link_up, dl_active, cur_gen2;
    wire [5:0]  ltssm_state;
    wire        rx_tlp_vld, tl_ld_vld, tl_ld_rdy;
    wire [11:0] rx_tlp_seq;
    wire [95:0] rx_tlp_hdr;
    wire [127:0] rx_tlp_dw;
    wire [95:0]  tl_ld_hdr;
    wire [127:0] tl_ld_data;
    wire [5:0]   tl_ld_ndw;     // E63/E64: 0..32 DW
    wire [1:0]   tl_ld_type;    // 0=Cpl 1=Posted 2=NP
    wire         in_recovery;
    assign in_recovery = (ltssm_state >= 6'h1C) && (ltssm_state <= 6'h20);
    wire [15:0]  dbg_stat;            // MAC 调试状态 (ILA probe5)
    wire [39:0]  dbg_stat2;           // [v1.5.2] DL 错误计数 (ILA probe6)
    wire [7:0]   fc_txcnt;            // dl_fc 已发出的帧数 (ILA probe6)
    wire [7:0]   dbg_fault;           // v1.4 自恢复调试 (ILA probe7)
    wire [31:0]  bar0_rdata, bar0_wdata;
    wire         bar0_we;
    wire [9:0]   bar0_addr;

    pcie_ep_mac #(.SCRAM_EN(1)) u_mac (
        .pipe_clk          (pipe_clk),
        .pipe_rst_n        (pipe_rst_n),
        .pipe_tx_data      (pipe_tx_data),
        .pipe_tx_charisk   (pipe_tx_charisk),
        .pipe_tx_elec_idle (pipe_tx_elec_idle),
        .pipe_tx_compliance(pipe_tx_compliance),
        .pipe_tx_detect_rx (pipe_tx_detect_rx),
        .pipe_powerdown    (pipe_powerdown),
        .pipe_rate         (pipe_rate),
        .pipe_tx_deemph    (pipe_tx_deemph),
        .pipe_rx_data      (pipe_rx_data),
        .pipe_rx_charisk   (pipe_rx_charisk),
        .pipe_rx_valid     (pipe_rx_valid),
        .pipe_rx_elec_idle (pipe_rx_elec_idle),
        .pipe_rx_status    (pipe_rx_status),
        .pipe_phy_status   (pipe_phy_status),
        .pipe_rx_polarity  (pipe_rx_polarity),
        .link_up           (link_up),
        .ltssm_state       (ltssm_state),
        .dl_active         (dl_active),
        .cur_gen2          (cur_gen2),
        .rx_tlp_vld        (rx_tlp_vld),
        .rx_tlp_seq        (rx_tlp_seq),
        .rx_tlp_hdr        (rx_tlp_hdr),
        .rx_tlp_dw         (rx_tlp_dw),
        .tl_ld_vld         (tl_ld_vld),
        .tl_ld_hdr         (tl_ld_hdr),
        .tl_ld_data        (tl_ld_data),
        .tl_ld_ndw         (tl_ld_ndw),
        .tl_ld_type        (tl_ld_type),
        .tl_ld_rdy         (tl_ld_rdy),
        .tl_pl_vld         (tl_pl_vld),
        .tl_pl_data        (tl_pl_data),
        .tl_pl_rdy         (tl_pl_rdy),
        .dbg_stat          (dbg_stat),
        .dbg_stat2         (dbg_stat2),
        .fc_txcnt_out      (fc_txcnt),
        .dbg_fault         (dbg_fault)
    );

    // ---- DMA 演示: m_axis -> 4KB 回环缓冲 -> s_axis ----
    //   驱动用法: 先做 DMA 读 (主机内存 -> 本缓冲), 再做 DMA 写 (本缓冲 -> 另一片主机内存),
    //   两次传输长度相同即可实现"内存到内存"搬运, 由驱动比对两端数据。
    (* ram_style = "distributed" *) reg [31:0] loop_buf [0:1023];  // 异步读 (LUTRAM)
    reg  [9:0]  lb_wr, lb_rd;
    reg  [10:0] lb_cnt;                       // 可装 1024 字 (4KB)
    reg         lb_busy_d;
    wire        lb_xfer_start = dma_busy & ~lb_busy_d;
    wire        lb_wen = m_axis_tvalid && m_axis_tready;
    wire        lb_ren = s_axis_tready && s_axis_tvalid;
    wire [31:0] dbg_lb = {1'b0, lb_cnt, lb_wr, lb_rd};   // [E67] 回环缓冲状态

    // RAM 写保持"纯时钟块"(无复位), 否则综合会把 1024x32 推断成 32768 个 FF
    always @(posedge pipe_clk) begin
        if (lb_wen) loop_buf[lb_wr] <= m_axis_tdata;
    end

    // 指针/计数: 单一带复位块 (不能分两个块驱动同一组寄存器)
    always @(posedge pipe_clk or negedge pipe_rst_n) begin
        if (!pipe_rst_n) begin
            lb_wr <= 10'd0; lb_rd <= 10'd0; lb_cnt <= 11'd0; lb_busy_d <= 1'b0;
        end else begin
            lb_busy_d <= dma_busy;
            if (lb_xfer_start && !dma_dir) begin     // DMA 读: 缓冲清空重新装
                lb_wr <= 10'd0; lb_rd <= 10'd0; lb_cnt <= 11'd0;
            end else if (lb_xfer_start && dma_dir) begin
                lb_rd <= 10'd0;                       // DMA 写: 从头读出
            end else begin
                if (lb_wen) lb_wr <= lb_wr + 10'd1;
                if (lb_ren) lb_rd <= lb_rd + 10'd1;
                case ({lb_wen, lb_ren})
                    2'b10:   lb_cnt <= lb_cnt + 11'd1;
                    2'b01:   lb_cnt <= lb_cnt - 11'd1;
                    default: ;
                endcase
            end
        end
    end

    assign m_axis_tready = 1'b1;
    assign s_axis_tvalid = (lb_cnt != 11'd0);
    assign s_axis_tdata  = loop_buf[lb_rd];
    assign s_axis_tlast  = 1'b0;

    // ---- TL: 配置空间 + BAR0 + MSI ----
    reg  msi_req;

    tl_dma u_tl (
        .clk        (pipe_clk),
        .rst_n      (pipe_rst_n),
        .link_up    (link_up),
        .dl_active  (dl_active),
        .cur_gen2   (cur_gen2),
        .rx_tlp_vld (rx_tlp_vld),
        .rx_tlp_seq (rx_tlp_seq),
        .rx_tlp_hdr (rx_tlp_hdr),
        .rx_tlp_dw  (rx_tlp_dw),
        .ld_vld     (tl_ld_vld),
        .ld_hdr     (tl_ld_hdr),
        .ld_data    (tl_ld_data),
        .ld_ndw     (tl_ld_ndw),
        .ld_type    (tl_ld_type),
        .ld_rdy     (tl_ld_rdy),
        .pl_vld     (tl_pl_vld),
        .pl_data    (tl_pl_data),
        .pl_rdy     (tl_pl_rdy),
        .bar0_rdata (bar0_rdata),
        .bar0_wdata (bar0_wdata),
        .bar0_we    (bar0_we),
        .bar0_addr  (bar0_addr),
        .msi_req    (msi_req),
        // DMA 用户接口
        .m_axis_tvalid (m_axis_tvalid),
        .m_axis_tdata  (m_axis_tdata),
        .m_axis_tkeep  (),
        .m_axis_tlast  (m_axis_tlast),
        .m_axis_tready (m_axis_tready),
        .s_axis_tvalid (s_axis_tvalid),
        .s_axis_tdata  (s_axis_tdata),
        .s_axis_tkeep  (4'hF),
        .s_axis_tlast  (s_axis_tlast),
        .s_axis_tready (s_axis_tready),
        .dma_busy      (dma_busy),
        .dma_done      (dma_done),
        .dma_err       (dma_err),
        .dma_dir       (dma_dir),
        .dbg_lb        (dbg_lb),
        .in_recovery   (in_recovery)
    );

    tl_bar0 u_bar0 (
        .clk   (pipe_clk),
        .rst_n (pipe_rst_n),
        .addr  (bar0_addr),
        .we    (bar0_we),
        .wdata (bar0_wdata),
        .rdata (bar0_rdata)
    );

    // ---- TL 活动计数 (ILA probe6): 收到的 TLP / 发出的 TLP ----
    //   rx_tlp_cnt 增加 = 主机在访问我们 (CfgRd/MemWr...)
    //   tx_tlp_cnt 增加 = 我们在回应 (CplD/MSI)
    reg [7:0] rx_tlp_cnt, tx_tlp_cnt;
    always @(posedge pipe_clk or negedge pipe_rst_n) begin
        if (!pipe_rst_n) begin
            rx_tlp_cnt <= 8'd0;
            tx_tlp_cnt <= 8'd0;
        end else begin
            if (rx_tlp_vld  && rx_tlp_cnt != 8'hFF) rx_tlp_cnt <= rx_tlp_cnt + 8'd1;
            if (tl_ld_vld   && tx_tlp_cnt != 8'hFF) tx_tlp_cnt <= tx_tlp_cnt + 8'd1;
        end
    end

    // ---- LTSSM 进入次数 (判断是否在 L0 <-> 训练 之间反复) + 切速次数 ----
    reg [7:0] l0_cnt, poll_cnt, spd_cnt;
    reg       l0_d, poll_d, spd_d;
    always @(posedge pipe_clk or negedge pipe_rst_n) begin
        if (!pipe_rst_n) begin
            l0_cnt <= 8'd0; poll_cnt <= 8'd0; spd_cnt <= 8'd0;
            l0_d <= 1'b0; poll_d <= 1'b0; spd_d <= 1'b0;
        end else begin
            l0_d   <= (ltssm_state == 6'h16);
            poll_d <= (ltssm_state == 6'h04);
            spd_d  <= (ltssm_state == 6'h1E) || (ltssm_state == 6'h1F);
            if ((ltssm_state == 6'h16) && !l0_d   && l0_cnt   != 8'hFF) l0_cnt   <= l0_cnt + 8'd1;
            if ((ltssm_state == 6'h04) && !poll_d && poll_cnt != 8'hFF) poll_cnt <= poll_cnt + 8'd1;
            if (((ltssm_state == 6'h1E) || (ltssm_state == 6'h1F)) && !spd_d && spd_cnt != 8'hFF)
                spd_cnt <= spd_cnt + 8'd1;
        end
    end

    // ---- 用户演示块: BAR0 word15 doorbell -> MSI 请求 ----
    always @(posedge pipe_clk or negedge pipe_rst_n) begin
        if (!pipe_rst_n) msi_req <= 1'b0;
        else begin
            msi_req <= 1'b0;
            if (bar0_we && bar0_addr[3:0] == 4'hF)
                msi_req <= 1'b1;
        end
    end

    // ------------------------------------------------------------------
    // ILA 调试总线 (P5 硬件调试): mark_debug 供综合保留, 仅调试构建
    //   配合 synth -mark_debug + dbg_ila.tcl 插入 ILA 核
    // ------------------------------------------------------------------
    wire [5:0]  dbg_ltssm;
    wire [15:0] dbg_link;   // 见下方 assign (粘滞诊断 + DLLP 计数)
    wire [35:0] dbg_rx;     // {rx_charisk[3:0], rx_data[31:0]}
    wire [35:0] dbg_tx;     // {tx_charisk[3:0], tx_data[31:0]}
    wire [23:0] dbg_gt;     // {powerdown[1:0], rate[1:0], rx_status[2:0],
                            //  gt_reset_fsm[4:0], rate_fsm[4:0], rxbuf[2:0],
                            //  pclk_sel, mmcm_lock, cur_gen2, dl_active}

    assign dbg_ltssm = ltssm_state;
    // ---- 接收方向活动粘滞标志 (定位 "L0 后 RX 是否有数据") ----
    reg rx_nz_seen, rx_k_seen;          // 见过非零 RX 数据 / 见过 K 码
    always @(posedge pipe_clk or negedge pipe_rst_n) begin
        if (!pipe_rst_n) begin
            rx_nz_seen <= 1'b0;
            rx_k_seen  <= 1'b0;
        end else begin
            if (pipe_rx_data != 32'd0 || pipe_rx_charisk != 4'b0000) rx_nz_seen <= 1'b1;
            if (pipe_rx_charisk != 4'b0000)                          rx_k_seen  <= 1'b1;
        end
    end

    // dbg_link[15:0]:
    //  [15:12] 收到合法 DLLP 计数低 4 位
    //  [11]    dl_active
    //  [10]    rx 从未见过 K 码 (1=没见过)
    //  [9]     rx 从未见过非零数据 (1=没见过)
    //  [8]     ltssm == L0 (0x16)
    //  [7]     link_up      [6] rx_elec_idle   [5] tx_elec_idle
    //  [4]     phy_status   [3] tx_detect_rx   [2] spd_cnt[0] (进过 Recovery.Speed)
    //  [1]     mmcm_lock    [0] cur_gen2 (1=5GT/s)
    assign dbg_link  = {dbg_stat[11:8], dl_active,
                        ~rx_k_seen, ~rx_nz_seen,
                        (ltssm_state == 6'h16),
                        link_up, pipe_rx_elec_idle, pipe_tx_elec_idle,
                        pipe_phy_status, pipe_tx_detect_rx,
                        spd_cnt[0], mmcm_lock, cur_gen2};
    assign dbg_rx    = {pipe_rx_charisk, pipe_rx_data};
    assign dbg_tx    = {pipe_tx_charisk, pipe_tx_data};
    assign dbg_gt    = {pipe_powerdown, pipe_rate, pipe_rx_status,
                        gt_reset_fsm, rate_fsm, rxbuf_status,
                        pclk_sel, mmcm_lock, cur_gen2, dl_active};
    // v1.4 链路故障/自恢复探针 (probe7, 32bit):
    //   [0] rx_valid  [3:1] rx_status  [4] rx_elec_idle  [5] phy_status
    //   [13:6] dbg_fault {fail_cnt[3:0],0,hit_silent,hit_dlerr,hit_blind}
    //   [31:14] 保留
    wire [31:0] dbg_fault_bus = {18'd0, dbg_fault, pipe_phy_status,
                                 pipe_rx_elec_idle, pipe_rx_status, pipe_rx_valid};

    // ------------------------------------------------------------------
    // ILA 核 (xilinx.com:ip:ila, 模块名 ila_link, 由工程脚本 create_ip 生成)
    //   深度 4096 @ pipe_clk(62.5/125MHz); 7 条探针见上方 dbg_* 定义
    //   抓取: 下载后由硬件管理器设置触发 (建议 dbg_ltssm == 0x1E/0x1F 切速)
    // ------------------------------------------------------------------
    // DEBUG_ILA=0 时裁剪 ILA (时序优化: 探针网占 MAC 周边拥塞大头)。
    // make_proj.tcl 会在 work 目录生成 build_cfg.vh 定义该宏; 仿真 stub 同理。
`ifdef DEBUG_ILA_OFF
    // (ILA 裁剪构建: dbg_* 总线仍保留寄存, 便于后续需要时重新挂 ILA)
`else
    ila_link u_ila (
        .clk    (pipe_clk),
        .probe0 (dbg_ltssm),
        .probe1 (dbg_link),
        .probe2 (dbg_rx),
        .probe3 (dbg_tx),
        .probe4 (dbg_gt),
        .probe5 (dbg_stat),      // [v1.5.2] dl_tx ACK 通路 (rcvd_ack/进展/unack_cnt/rp_timer)
        // probe6 (40bit, v1.5.2): [39:32]=TX 重放次数 [31:24]=TX TLP 数
        //   [23:16]=RX 坏 DLLP [15:8]=RX 坏 TLP [7:0]=RX 好 TLP
        .probe6 (dbg_stat2),
        .probe7 (dbg_fault_bus)
    );
`endif

    // ---- LED ----
    reg act_tgl = 1'b0;
    always @(posedge pipe_clk) begin
        if (rx_tlp_vld || tl_ld_vld)
            act_tgl <= ~act_tgl;
    end
    assign led_link   = link_up;
    assign led_active = act_tgl;

endmodule
