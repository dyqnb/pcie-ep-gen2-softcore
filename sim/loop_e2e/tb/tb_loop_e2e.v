`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// tb_loop_e2e.v -- tl_dma + 顶层 4KB 回环缓冲 的端到端读写 (模拟驱动 selftest)
//   1) CfgWr: Command/BAR0/BAR1
//   2) 1024B: DMA 读 (主机->设备) 然后 DMA 写 (设备->主机), 逐字节比对
//   3) 4096B: 同上 (覆盖回环缓冲写满 1024 字、指针回绕的边界)
//-----------------------------------------------------------------------------
module tb_loop_e2e;
    reg clk = 0; always #4 clk = ~clk;
    reg rst_n = 0, link_up = 1, dl_active = 1, in_recovery = 0, cur_gen2 = 1, msi_req = 0;

    reg         rx_tlp_vld = 0;
    reg  [11:0] rx_tlp_seq = 0;
    reg  [95:0] rx_tlp_hdr = 0;
    reg  [127:0] rx_tlp_dw = 0;

    wire        ld_vld, pl_vld;
    wire [95:0] ld_hdr;
    wire [127:0] ld_data;
    wire [5:0]  ld_ndw;
    wire [1:0]  ld_type;
    wire [7:0]  pl_data;
    wire        s_axis_tready;

    wire        bar0_we;
    wire [9:0]  bar0_addr;
    wire [31:0] bar0_wdata;
    reg  [31:0] bar0_rdata = 32'd0;

    wire        m_axis_tvalid, m_axis_tlast;
    wire [31:0] m_axis_tdata;
    wire        dma_busy, dma_done, dma_err, dma_dir;

    // ---- 顶层回环缓冲 (与 pcie_ep_top.v 完全一致) ----
    (* ram_style = "distributed" *) reg [31:0] loop_buf [0:1023];
    reg  [9:0]  lb_wr, lb_rd;
    reg  [10:0] lb_cnt;
    reg         lb_busy_d;
    wire        lb_xfer_start = dma_busy & ~lb_busy_d;
    wire        lb_wen = m_axis_tvalid;
    wire        lb_ren = s_axis_tready && (lb_cnt != 11'd0);

    always @(posedge clk) begin
        if (lb_wen) loop_buf[lb_wr] <= m_axis_tdata;
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            lb_wr <= 0; lb_rd <= 0; lb_cnt <= 0; lb_busy_d <= 1'b0;
        end else begin
            lb_busy_d <= dma_busy;
            if (lb_xfer_start && !dma_dir) begin
                lb_wr <= 0; lb_rd <= 0; lb_cnt <= 0;
            end else if (lb_xfer_start && dma_dir) begin
                lb_rd <= 0;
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

    tl_dma u_dma (
        .clk(clk), .rst_n(rst_n), .link_up(link_up), .dl_active(dl_active),
        .in_recovery(in_recovery), .cur_gen2(cur_gen2), .msi_req(msi_req),
        .rx_tlp_vld(rx_tlp_vld), .rx_tlp_seq(rx_tlp_seq),
        .rx_tlp_hdr(rx_tlp_hdr), .rx_tlp_dw(rx_tlp_dw),
        .ld_vld(ld_vld), .ld_hdr(ld_hdr), .ld_data(ld_data), .ld_ndw(ld_ndw),
        .ld_type(ld_type), .ld_rdy(1'b1),
        .pl_vld(pl_vld), .pl_data(pl_data), .pl_rdy(1'b1),
        .bar0_we(bar0_we), .bar0_addr(bar0_addr), .bar0_wdata(bar0_wdata),
        .bar0_rdata(bar0_rdata),
        .m_axis_tvalid(m_axis_tvalid), .m_axis_tdata(m_axis_tdata),
        .m_axis_tkeep(), .m_axis_tlast(m_axis_tlast), .m_axis_tready(1'b1),
        .s_axis_tvalid(lb_cnt != 11'd0), .s_axis_tdata(loop_buf[lb_rd]),
        .s_axis_tkeep(4'hF), .s_axis_tlast(1'b0),
        .s_axis_tready(s_axis_tready),
        .dma_busy(dma_busy), .dma_done(dma_done), .dma_err(dma_err), .dma_dir(dma_dir)
    );

    integer errors = 0;
    task err; input [255:0] tag;
        begin errors = errors + 1; $display("tb_loop_e2e: ERROR #%0d %0s", errors, tag); end
    endtask

    task cfg_wr; input [7:0] boff; input [31:0] dat;
        begin
            rx_tlp_hdr <= {boff[7:2], 2'b00, 8'h00, 8'h00, 8'h00,
                           8'h0F, 8'h00, 8'h00, 8'h00, 8'h01, 8'h00, 8'h00, 8'h44};
            rx_tlp_dw  <= {96'd0, dat};
            rx_tlp_vld <= 1'b1; @(posedge clk); rx_tlp_vld <= 1'b0;
            repeat (8) @(posedge clk);
        end
    endtask

    task mem_wr; input [31:0] a; input [31:0] dat;
        begin
            rx_tlp_hdr <= {a[7:0], a[15:8], a[23:16], a[31:24],
                           8'h0F, 8'h00, 8'h00, 8'h00, 8'h01, 8'h00, 8'h00, 8'h40};
            rx_tlp_dw  <= {96'd0, dat};
            rx_tlp_vld <= 1'b1; @(posedge clk); rx_tlp_vld <= 1'b0;
            repeat (8) @(posedge clk);
        end
    endtask

    task mem_wr_pulse; input [31:0] a; input [31:0] dat;
        begin
            rx_tlp_hdr <= {a[7:0], a[15:8], a[23:16], a[31:24],
                           8'h0F, 8'h00, 8'h00, 8'h00, 8'h01, 8'h00, 8'h00, 8'h40};
            rx_tlp_dw  <= {96'd0, dat};
            rx_tlp_vld <= 1'b1; @(posedge clk); rx_tlp_vld <= 1'b0;
        end
    endtask

    reg [31:0] pat [0:1023];
    reg [7:0]  wbytes [0:4095];
    integer    wb = 0;
    integer    nrd = 0;
    integer    req_rd = 0;
    always @(posedge clk) if (ld_vld && ld_type == 2'd2) req_rd <= req_rd + 1;
    always @(posedge clk) if (pl_vld) begin wbytes[wb] = pl_data; wb = wb + 1; end

    // ---- DMA 读: 主机内存 -> 设备回环缓冲, 每个 MemRd 回 16B CplD ----
    task host_to_dev; input integer nbytes; input [31:0] ha;
        integer k, npk, w;
        begin
            wb = 0; req_rd = 0; nrd = 0;
            mem_wr(32'h1000_0000, ha);              // SRC_LO
            mem_wr(32'h1000_0008, nbytes);          // LEN
            mem_wr_pulse(32'h1000_000C, 32'h0000_0001);  // CTRL start, dir=0
            w = 0;
            while (!dma_busy && !dma_err && w < 1000) begin @(posedge clk); w = w + 1; end
            npk = nbytes / 16;
            for (k = 0; k < npk; k = k + 1) begin
                while ((req_rd <= k) || m_axis_tvalid) @(posedge clk);
                @(posedge clk);
                // CplD: Tag=0, RequesterID=本设备 BDF (cfg_bdf=0x0000), ByteCount=16
                rx_tlp_hdr <= {8'h00, 8'h00, 8'h00, 8'h00, 8'h10, 8'h00, 8'h00, 8'h00,
                               8'h00, 8'h00, 8'h00, 8'h4A};
                rx_tlp_dw  <= {pat[nrd*4+3], pat[nrd*4+2], pat[nrd*4+1], pat[nrd*4]};
                rx_tlp_vld <= 1'b1;
                @(posedge clk);
                rx_tlp_vld <= 1'b0;
                nrd = nrd + 1;
            end
            w = 0;
            while (!dma_done && !dma_err && w < 200000) begin @(posedge clk); w = w + 1; end
            repeat (16) @(posedge clk);   // 等最后几拍 m_axis 落盘
            $display("tb_loop_e2e: 读 %0dB done=%b err=%b cnt=%0d lb_cnt=%0d wr=%0d rd=%0d",
                     nbytes, dma_done, dma_err, u_dma.dma_done_cnt, lb_cnt, lb_wr, lb_rd);
            if (!dma_done || dma_err) err("read not done");
            if (lb_cnt !== nbytes/4) begin err("lb_cnt after read"); $display("   lb_cnt=%0d", lb_cnt); end
        end
    endtask

    // ---- DMA 写: 设备回环缓冲 -> 主机内存, 比对 pl_* 字节流 ----
    task dev_to_host; input integer nbytes; input [31:0] ha;
        integer w, i;
        reg [31:0] exp_word;
        begin
            wb = 0;
            mem_wr(32'h1000_0000, ha);              // SRC_LO = 目的地址
            mem_wr(32'h1000_0008, nbytes);
            mem_wr_pulse(32'h1000_000C, 32'h0000_0003);  // CTRL start, dir=1
            w = 0;
            while (!dma_busy && !dma_err && w < 1000) begin @(posedge clk); w = w + 1; end
            w = 0;
            while (!dma_done && !dma_err && w < 200000) begin @(posedge clk); w = w + 1; end
            repeat (16) @(posedge clk);
            $display("tb_loop_e2e: 写 %0dB done=%b err=%b cnt=%0d lb_cnt=%0d 采集字节=%0d",
                     nbytes, dma_done, dma_err, u_dma.dma_done_cnt, lb_cnt, wb);
            if (!dma_done || dma_err) err("write not done");
            if (wb != nbytes) begin err("payload bytes"); $display("   wb=%0d ref=%0d", wb, nbytes); end
            else for (i = 0; i < nbytes; i = i + 1) begin
                exp_word = pat[i/4];
                if (wbytes[i] !== exp_word[8*(i%4) +: 8]) begin
                    err("payload byte"); $display("   [%0d]=%02x ref=%02x", i, wbytes[i], exp_word[8*(i%4)+:8]);
                    i = nbytes;
                end
            end
        end
    endtask

    integer i;
    initial begin
        for (i = 0; i < 1024; i = i + 1) pat[i] = 32'hC0DE0000 + i;
        $display("tb_loop_e2e: start");
        rst_n = 0; repeat (5) @(posedge clk); rst_n = 1; repeat (5) @(posedge clk);

        cfg_wr(8'h04, 32'h0000_0006);
        cfg_wr(8'h10, 32'h2000_0000);
        cfg_wr(8'h14, 32'h1000_0000);

        // 对应驱动 probe 自检
        host_to_dev(1024, 32'h2000_0000);
        dev_to_host(1024, 32'h3000_0000);

        // 对应 test.sh 4096B: 先主机->设备写满 4KB 回环缓冲, 再整段读回
        host_to_dev(4096, 32'h2100_0000);
        dev_to_host(4096, 32'h3100_0000);

        repeat (10) @(posedge clk);
        if (errors == 0) $display("SIM_RESULT: PASS");
        else             $display("SIM_RESULT: FAIL errors=%0d", errors);
        $finish;
    end

    initial begin
        #2000000; $display("SIM_RESULT: FAIL timeout"); $finish;
    end
endmodule
