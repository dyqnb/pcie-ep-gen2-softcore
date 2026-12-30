`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// tb_tl_cfg.v -- tl_cfg 配置空间读通路回归 (E64 补充)
//
// 目的: 抓 "BAR1 内存读之后再读配置空间, 返回了 bar1_rdata" 的 bug。
// 序列:
//   1) CfgWr0 Command=0x0006 (MemSpaceEn + BusMasterEn)
//   2) CfgWr0 BAR1 = 0x1000_0000
//   3) MemRd  BAR1+0x10      -> 读走 BAR1 (会把 fetch_bar1 置 1)
//   4) CfgRd0 0x04           -> 必须返回 {Status=0x0010, Command=0x0006}
//-----------------------------------------------------------------------------
module tb_tl_cfg;
    reg clk = 1'b0;
    always #4 clk = ~clk;

    reg rst_n = 1'b0, link_up = 1'b1, dl_active = 1'b1;
    reg        rx_tlp_vld = 1'b0;
    reg [11:0] rx_tlp_seq = 12'd0;
    reg [95:0] rx_tlp_hdr = 96'd0;
    reg [127:0] rx_tlp_dw = 128'd0;

    wire        ld_vld;
    wire [95:0] ld_hdr;
    wire [127:0] ld_data;
    wire [5:0]  ld_ndw;
    wire [1:0]  ld_type;
    reg         ld_rdy = 1'b1;

    wire        bar0_we, bar1_we;
    wire [9:0]  bar0_addr, bar1_addr;
    wire [31:0] bar0_wdata, bar1_wdata;
    reg  [31:0] bar0_rdata = 32'd0;
    wire [31:0] bar1_rdata;
    reg         msi_req = 1'b0;
    wire [15:0] cfg_bdf;

    // BAR1 寄存器模型: 读出值与字地址相关, 便于识别
    assign bar1_rdata = {16'hA5A5, 8'h00, bar1_addr[7:0]};

    tl_cfg u_cfg (
        .clk(clk), .rst_n(rst_n),
        .link_up(link_up), .dl_active(dl_active), .cur_gen2(1'b0),
        .rx_tlp_vld(rx_tlp_vld), .rx_tlp_seq(rx_tlp_seq),
        .rx_tlp_hdr(rx_tlp_hdr), .rx_tlp_dw(rx_tlp_dw),
        .ld_vld(ld_vld), .ld_hdr(ld_hdr), .ld_data(ld_data),
        .ld_ndw(ld_ndw), .ld_type(ld_type), .ld_rdy(ld_rdy),
        .bar0_rdata(bar0_rdata), .bar0_we(bar0_we), .bar0_wdata(bar0_wdata),
        .bar0_addr(bar0_addr),
        .msi_req(msi_req), .cfg_bdf(cfg_bdf),
        .bar1_rdata(bar1_rdata), .bar1_we(bar1_we),
        .bar1_wdata(bar1_wdata), .bar1_addr(bar1_addr)
    );

    integer errors = 0;
    task err; input [255:0] tag;
        begin errors = errors + 1;
            $display("tb_tl_cfg: ERROR #%0d t=%0t %0s", errors, $time, tag); end
    endtask

    // CplD 采集
    reg [95:0] c_hdr; reg [127:0] c_data; reg [5:0] c_ndw;
    integer c_cnt = 0;
    always @(posedge clk) begin
        if (ld_vld) begin
            c_hdr <= ld_hdr; c_data <= ld_data; c_ndw <= ld_ndw;
            c_cnt <= c_cnt + 1;
            $display("tb_tl_cfg: CPL#%0d hdr=%024h ndw=%0d data=%08x (bar1_addr=%0d rdata=%08x fb=%b fb1=%b cra=%0d)",
                     c_cnt, ld_hdr, ld_ndw, ld_data[31:0], u_cfg.bar1_addr, u_cfg.bar1_rdata,
                     u_cfg.fetch_bar, u_cfg.fetch_bar1, u_cfg.cfg_ra);
        end
    end

    task send_tlp; input [95:0] h; input [127:0] d;
        begin
            rx_tlp_hdr <= h; rx_tlp_dw <= d; rx_tlp_vld <= 1'b1;
            @(posedge clk);
            rx_tlp_vld <= 1'b0;
        end
    endtask

    task wait_cpl; input integer prev; input integer maxcyc;
        integer w;
        begin
            w = 0;
            while ((c_cnt == prev) && (w < maxcyc)) begin
                @(posedge clk); w = w + 1;
            end
            if (c_cnt == prev) err("timeout waiting Cpl");
            @(posedge clk);
        end
    endtask

    // 3DW 头组装: b0..b11
    function [95:0] mk_hdr;
        input [7:0] b0,b3,b7,b8,b9,b10,b11;
        begin
            mk_hdr = {b11,b10,b9,b8,b7, 8'h00, 8'h00, 8'h00, b3, 8'h00,8'h00,b0};
        end
    endfunction

    integer prev;
    initial begin
        $display("tb_tl_cfg: tl_cfg 配置读回归 (BAR1 读 -> CfgRd)");
        rst_n = 0; repeat (5) @(posedge clk); rst_n = 1;
        repeat (5) @(posedge clk);

        // 1) Command = 0x0006
        prev = c_cnt;
        send_tlp(mk_hdr(8'h44, 8'd1, 8'h0F, 8'h00, 8'h00, 8'h00, 8'h04), {96'd0, 32'h0000_0006});
        wait_cpl(prev, 50);
        if (u_cfg.cmd_mem_en !== 1'b1) err("cmd_mem_en not set");

        // 1b) BAR0 = 0x2000_0000 (offset 0x10 -> byte11=0x10)
        //     必须先把 BAR0 配上: bar0_base==0 时 tl_cfg 为了仿真兼容会命中任意地址,
        //     导致 BAR1 永远命中不到
        prev = c_cnt;
        send_tlp(mk_hdr(8'h44, 8'd1, 8'h0F, 8'h00, 8'h00, 8'h00, 8'h10), {96'd0, 32'h2000_0000});
        wait_cpl(prev, 50);

        // 2) BAR1 = 0x1000_0000 (offset 0x14 -> byte11=0x14)
        prev = c_cnt;
        send_tlp(mk_hdr(8'h44, 8'd1, 8'h0F, 8'h00, 8'h00, 8'h00, 8'h14), {96'd0, 32'h1000_0000});
        wait_cpl(prev, 50);
        if (u_cfg.bar1_base !== 20'h1000_0) begin
            err("bar1_base"); $display("   new=%05x ref=10000", u_cfg.bar1_base);
        end

        // 3) MemRd BAR1 + 0x10 (为了把 fetch_bar1 置 1)
        prev = c_cnt;
        send_tlp(mk_hdr(8'h00, 8'd4, 8'hFF, 8'h10, 8'h00, 8'h00, 8'h10), 128'd0);
        wait_cpl(prev, 50);
        if (c_ndw !== 6'd1) err("bar1 MemRd ndw");
        if (c_data[31:0] !== 32'hA5A5_0004) begin
            err("bar1 MemRd data"); $display("   new=%08x ref=A5A50004", c_data[31:0]);
        end

        // 4) CfgRd0 0x04 -> 必须还是配置空间, 不能是 bar1_rdata
        prev = c_cnt;
        send_tlp(mk_hdr(8'h04, 8'd1, 8'h0F, 8'h00, 8'h00, 8'h00, 8'h04), 128'd0);
        wait_cpl(prev, 50);
        if (c_data[31:0] !== 32'h0010_0006) begin
            err("cfg read after bar1 read");
            $display("   new=%08x ref=00100006 (Status=0010, Command=0006)", c_data[31:0]);
        end
        if (cfg_bdf !== 16'h0) err("cfg_bdf");

        repeat (10) @(posedge clk);
        if (errors == 0) $display("SIM_RESULT: PASS");
        else             $display("SIM_RESULT: FAIL errors=%0d", errors);
        $finish;
    end

    initial begin
        #100000;
        $display("SIM_RESULT: FAIL timeout");
        $finish;
    end
endmodule
