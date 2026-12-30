`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// tb_tl_dma.v -- tl_dma 引擎单元测试 (E64)
//
// 不接完整链路, 直接驱动 tl_dma 的 DLL 侧接口:
//   用例 1 (FPGA->host): BAR1 编程后启动, s_axis 送 64 字节
//        -> 检查发出的 MemWr TLP 头/长度/载荷字节流与 s_axis 数据一致
//   用例 2 (host->FPGA): BAR1 编程后启动(读), 检查 MemRd 头
//        -> 注入一个 CplD (Status=SC, 4DW 数据), 检查 m_axis 输出 4 拍
//-----------------------------------------------------------------------------
module tb_tl_dma;
    reg clk = 1'b0;
    always #4 clk = ~clk;                 // 125MHz

    reg rst_n = 1'b0, link_up = 1'b1, dl_active = 1'b1, in_recovery = 1'b0;
    reg cur_gen2 = 1'b1, msi_req = 1'b0;

    reg         rx_tlp_vld = 1'b0;
    reg  [11:0] rx_tlp_seq = 12'd0;
    reg  [95:0] rx_tlp_hdr = 96'd0;
    reg  [127:0] rx_tlp_dw = 128'd0;

    wire        ld_vld, pl_vld;
    wire [95:0] ld_hdr;
    wire [127:0] ld_data;
    wire [5:0]  ld_ndw;
    wire [1:0]  ld_type;
    wire [7:0]  pl_data;
    wire        ld_rdy, pl_rdy;

    wire        bar0_we;
    wire [9:0]  bar0_addr;
    wire [31:0] bar0_wdata;
    reg  [31:0] bar0_rdata = 32'd0;

    wire        m_axis_tvalid, m_axis_tlast, s_axis_tready;
    wire [31:0] m_axis_tdata;
    reg         m_axis_tready = 1'b1;
    reg         s_axis_tvalid = 1'b0;
    reg  [31:0] s_axis_tdata = 32'd0;
    reg         s_axis_tlast = 1'b0;

    wire        dma_busy, dma_done, dma_err;

    tl_dma #(.RD_TO(16'd60)) u_dma (   // 缩短完成超时, 便于仿真覆盖
        .clk(clk), .rst_n(rst_n), .link_up(link_up), .dl_active(dl_active),
        .in_recovery(in_recovery), .cur_gen2(cur_gen2), .msi_req(msi_req),
        .rx_tlp_vld(rx_tlp_vld), .rx_tlp_seq(rx_tlp_seq),
        .rx_tlp_hdr(rx_tlp_hdr), .rx_tlp_dw(rx_tlp_dw),
        .ld_vld(ld_vld), .ld_hdr(ld_hdr), .ld_data(ld_data), .ld_ndw(ld_ndw),
        .ld_type(ld_type), .ld_rdy(ld_rdy),
        .pl_vld(pl_vld), .pl_data(pl_data), .pl_rdy(pl_rdy),
        .bar0_we(bar0_we), .bar0_addr(bar0_addr), .bar0_wdata(bar0_wdata),
        .bar0_rdata(bar0_rdata),
        .m_axis_tvalid(m_axis_tvalid), .m_axis_tdata(m_axis_tdata),
        .m_axis_tkeep(), .m_axis_tlast(m_axis_tlast), .m_axis_tready(m_axis_tready),
        .s_axis_tvalid(s_axis_tvalid), .s_axis_tdata(s_axis_tdata),
        .s_axis_tkeep(4'hF), .s_axis_tlast(s_axis_tlast),
        .s_axis_tready(s_axis_tready),
        .dma_busy(dma_busy), .dma_done(dma_done), .dma_err(dma_err)
    );

    integer errors = 0;
    task err; input [255:0] tag;
        begin errors = errors + 1;
            $display("tb_tl_dma: ERROR #%0d t=%0t %0s", errors, $time, tag); end
    endtask

    // ---- 发送采集 (模拟 dl_tx 的 ld/pl 握手) ----
    reg [7:0] cap [0:511];
    integer   capn = 0;
    reg       got_req = 1'b0;
    integer   req_cnt = 0;
    integer   cpl_n = 0;
    integer   k, prev2;
    reg [31:0] cpl_dat_l;
    reg [127:0] ldata_l;        // 最近一次 ld_data (小包写载荷)
    reg [31:0] mapv [0:7];
    reg [31:0] rdv;
    reg [95:0] hdr_l;
    reg [5:0]  ndw_l;
    reg [1:0]  type_l;

    // ld_rdy: 请求出现即可接收 (dl_tx 的 ld_rdy 语义)
    wire ld_rdy_comb = ld_vld;
    always @(posedge clk) begin
        if (ld_vld) begin
            $display("tb_tl_dma: REQ b0=%02x b1=%02x b2=%02x b3=%02x b4=%02x b5=%02x b6=%02x b7=%02x b8=%02x b9=%02x b10=%02x b11=%02x ndw=%0d src=%08x",
                     ld_hdr[7:0], ld_hdr[15:8], ld_hdr[23:16], ld_hdr[31:24],
                     ld_hdr[39:32], ld_hdr[47:40], ld_hdr[55:48], ld_hdr[63:56],
                     ld_hdr[71:64], ld_hdr[79:72], ld_hdr[87:80], ld_hdr[95:88],
                     ld_ndw, u_dma.dma_src_lo);
            req_cnt <= req_cnt + 1;
            cpl_n <= cpl_n + 1;
            cpl_dat_l <= ld_data[31:0];
            ldata_l   <= ld_data;
            hdr_l <= ld_hdr; ndw_l <= ld_ndw; type_l <= ld_type;
            if (ld_rdy_comb) got_req <= 1'b1;
        end
    end
    // dl_tx 空闲时 ld_rdy 恒为 1
    assign ld_rdy = 1'b1;
    assign pl_rdy = 1'b1;

    // 载荷字节流采集
    always @(posedge clk) begin
        if (pl_vld && pl_rdy) begin
            cap[capn] = pl_data;
            capn = capn + 1;
        end
    end

    // ---- m_axis 监视器 ----
    reg [31:0] cap_axis [0:7];
    integer    axn = 0;
    always @(posedge clk) begin
        if (m_axis_tvalid && m_axis_tready) begin
            cap_axis[axn] = m_axis_tdata;
            axn = axn + 1;
        end
    end

    // ---- s_axis 激励: 预置 64 字节 ----
    reg [7:0] src [0:255];
    integer si;
    initial for (si = 0; si < 256; si = si + 1) src[si] = (si * 13 + 5) & 8'hFF;

    // ---- 用例 1: FPGA->host 64 字节 ----
    integer i;
    task prog_bar1; input [31:0] src_lo, len, ctrl;
        begin
            // 直接写内部寄存器 (等价于主机 MemWr 到 BAR1)
            u_dma.dma_src_lo <= src_lo;
            u_dma.dma_src_hi <= 32'd0;
            u_dma.dma_len    <= len;
            u_dma.dma_ctrl   <= ctrl;
            @(posedge clk);
        end
    endtask

    // 注入一个 CplD; RequesterID 回填本设备 BDF, 保证 Tag/RID 匹配
    task inj_cpl;
        input [7:0]   tag;
        input [2:0]   stat;
        input [11:0]  bc;
        input [127:0] dat;
        begin
            rx_tlp_hdr <= {8'h00,                       // b11 LowerAddr
                           tag,                         // b10 Tag
                           u_dma.cfg_bdf[7:0],          // b9  RID lo
                           u_dma.cfg_bdf[15:8],         // b8  RID hi
                           bc[7:0],                     // b7  BC[7:0]
                           {stat, 1'b0, bc[11:8]},      // b6  {Status,R,BC[11:8]}
                           8'h00, 8'h00,                // b5,b4 completer id
                           8'h00, 8'h00, 8'h00,         // b3,b2,b1
                           8'h4A};                      // b0  CplD
            rx_tlp_dw  <= dat;
            rx_tlp_vld <= 1'b1;
            @(posedge clk);
            rx_tlp_vld <= 1'b0;
        end
    endtask

    // 注入任意 RequesterID 的 Cpl (用于 RID 不匹配测试)
    task inj_cpl_rid;
        input [15:0] rid;
        input [7:0]  tag;
        input [2:0]  stat;
        input [11:0] bc;
        begin
            rx_tlp_hdr <= {8'h00, tag, rid[7:0], rid[15:8],
                           bc[7:0], {stat, 1'b0, bc[11:8]},
                           8'h00, 8'h00, 8'h00, 8'h00, 8'h00, 8'h4A};
            rx_tlp_dw  <= 128'd0;
            rx_tlp_vld <= 1'b1;
            @(posedge clk);
            rx_tlp_vld <= 1'b0;
        end
    endtask

    initial begin
        $display("tb_tl_dma: tl_dma 引擎单元测试");
        rst_n = 0; repeat (5) @(posedge clk); rst_n = 1;
        repeat (5) @(posedge clk);

        // ============ 用例 0: 注入 CfgRd0, 锁存本设备 BDF = 01:00.0 ============
        rx_tlp_hdr <= {8'h00, 8'h00, 8'h00, 8'h01,   // byte11 偏移, byte10 ExtReg, byte9 Dev/Fn=00, byte8 Bus=01
                       8'h0F, 8'h00, 8'h00, 8'h00,   // byte7 BE, byte6 Tag, byte5/4 RequesterID=0
                       8'h01, 8'h00, 8'h00, 8'h04};  // byte3 len=1DW, byte0 CfgRd0
        rx_tlp_vld <= 1'b1;
        @(posedge clk);
        rx_tlp_vld <= 1'b0;
        repeat (30) @(posedge clk);
        if (u_dma.u_cfg.bdf_q !== 16'h0100) begin
            err("case0 cfg_bdf"); $display("   new=%04x ref=0100", u_dma.u_cfg.bdf_q);
        end else
            $display("tb_tl_dma: case0 cfg_bdf=%04x (01:00.0) 已锁存", u_dma.u_cfg.bdf_q);

        // ============ 用例 1: MemWr (FPGA->host), 256 字节 = 2 个 TLP ============
        capn = 0; got_req = 0; req_cnt = 0;
        // 启动 (方向=1)
        u_dma.dma_src_lo <= 32'h0000_1000;
        u_dma.dma_src_hi <= 32'd0;
        u_dma.dma_len    <= 32'd256;
        u_dma.dma_ctrl   <= 4'b0011;      // bit0=启动, bit1=写
        @(posedge clk);
        // 送 s_axis 数据: 64 个 32bit 字 (256B)
        fork
            begin : feed
                integer n;
                for (n = 0; n < 64; n = n + 1) begin
                    s_axis_tdata  = {src[n*4+3], src[n*4+2], src[n*4+1], src[n*4]};
                    s_axis_tvalid = 1'b1;
                    s_axis_tlast  = (n == 63);
                    @(posedge clk);
                    while (!s_axis_tready) @(posedge clk);   // 等到可接收
                    @(posedge clk);                           // 该沿完成接收
                end
                s_axis_tvalid = 1'b0;
            end
            begin : wait_done
                integer w;
                for (w = 0; w < 3000; w = w + 1) begin
                    @(posedge clk);
                    if (dma_done) w = 3000;
                end
            end
        join

        if (!got_req) err("case1 no MemWr request");
        else begin
            $display("tb_tl_dma: case1 MemWr(last) hdr=%024h ndw=%0d type=%0d reqs=%0d",
                     hdr_l, ndw_l, type_l, req_cnt);
            if (type_l !== 2'd1) err("case1 ld_type != Posted");
            if (ndw_l !== 6'd32) begin err("case1 ndw"); $display("   new:%0d ref:32", ndw_l); end
            if (req_cnt !== 2) begin err("case1 req_cnt"); $display("   new:%0d ref:2", req_cnt); end
            // 头: byte0=0x40 (3DW+数据), byte7=0xFF (BE)
            if (hdr_l[7:0] !== 8'h40) err("case1 Fmt/Type (3DW+data=0x40)");
            // 第二个 TLP 的地址应为 0x1000 + 128 = 0x1080
            if ({hdr_l[71:64],hdr_l[79:72],hdr_l[87:80],hdr_l[95:88]} !== 32'h1080)
                begin err("case1 addr inc"); $display("   new:%08x ref:1080",
                    {hdr_l[71:64],hdr_l[79:72],hdr_l[87:80],hdr_l[95:88]}); end
            if (hdr_l[63:56] !== 8'hFF) err("case1 BE");
            // RequesterID = 01:00.0 -> byte4(bus)=01, byte5(devfn)=00 (MSB-first)
            if (hdr_l[39:32] !== 8'h01 || hdr_l[47:40] !== 8'h00) begin
                err("case1 RequesterID"); $display("   new: byte4=%02x byte5=%02x ref: 00/01",
                    hdr_l[39:32], hdr_l[47:40]);
            end
            // 载荷: 256 字节应全部按序发出
            if (capn != 256) begin err("case1 payload len"); $display("   new:%0d ref:256", capn); end
            else for (i = 0; i < 256; i = i + 1)
                if (cap[i] !== src[i]) begin
                    err("case1 payload byte"); $display("   new[%0d]=%02x ref=%02x", i, cap[i], src[i]); i = 256;
                end
        end
        $display("tb_tl_dma: case1 (MemWr 64B) done=%b busy=%b cnt=%0d", dma_done, dma_busy, u_dma.dma_done_cnt);

        // ============ 用例 2: MemRd (host->FPGA) ============
        @(posedge clk); @(posedge clk);
        capn = 0; got_req = 0;
        u_dma.dma_src_lo <= 32'h0000_2000;
        u_dma.dma_len    <= 32'd16;
        u_dma.dma_ctrl   <= 4'b0001;      // 读方向
        @(posedge clk);
        begin : wait_req
            integer w;
            for (w = 0; w < 200; w = w + 1) begin
                @(posedge clk);
                if (got_req) w = 200;
            end
        end
        if (!got_req) err("case2 no MemRd request");
        else begin
            $display("tb_tl_dma: case2 MemRd hdr=%024h ndw=%0d type=%0d", hdr_l, ndw_l, type_l);
            if (type_l !== 2'd2) err("case2 ld_type != NP");
            if (hdr_l[7:0] !== 8'h00) err("case2 Fmt/Type (3DW MemRd=0x00)");
            if (ndw_l !== 6'd0) begin err("case2 MemRd 不应有载荷"); $display("   new ndw=%0d ref=0", ndw_l); end
            if (hdr_l[39:32] !== 8'h01 || hdr_l[47:40] !== 8'h00) err("case2 RequesterID");
        end
        // 注入 CplD: byte0=0x4A, byte6=0 (Status=SC, BC[11:8]=0), byte7=0x10 (16B), byte10=Tag
        // RequesterID 必须回填 EP 的 BDF (case0 锁存 01:00.0: bus=01, devfn=00)
        @(posedge clk);
        rx_tlp_hdr <= {8'h00,           // byte11 LA
                       8'h00,           // byte10 Tag (0)
                       8'h00,           // byte9  req id lo (devfn=00)
                       8'h01,           // byte8  req id hi (bus=01)
                       8'h10,           // byte7  BC[7:0] = 16 字节
                       8'h00,           // byte6  {Stat,R,BC11:8}
                       8'h00, 8'h00,    // byte5,4 completer id
                       8'h00,           // byte3
                       8'h00,           // byte2
                       8'h00,           // byte1
                       8'h4A};          // byte0 = CplD
        rx_tlp_dw  <= {32'h44444444, 32'h33333333, 32'h22222222, 32'h11111111};
        rx_tlp_vld <= 1'b1;
        @(posedge clk);
        rx_tlp_vld <= 1'b0;

        // m_axis 由监视器采集, 这里等它收满 4 拍
        begin : get_axis
            integer w;
            for (w = 0; w < 200; w = w + 1) begin
                @(posedge clk);
                if (axn >= 4) w = 200;
            end
        end
        if (axn != 4) begin
            err("case2 m_axis beats"); $display("   new:%0d ref:4", axn);
        end else begin
            for (i = 0; i < 4; i = i + 1)
                if (cap_axis[i] !== ((i == 0) ? 32'h11111111 : (i == 1) ? 32'h22222222 :
                                     (i == 2) ? 32'h33333333 : 32'h44444444)) begin
                    err("case2 m_axis data");
                    $display("   new[%0d]=%08x", i, cap_axis[i]);
                end
            $display("tb_tl_dma: case2 (MemRd + CplD) m_axis 4 拍已核对");
        end
        repeat (20) @(posedge clk);
        // 等前面的用例结束
        @(posedge clk); @(posedge clk); @(posedge clk);
        cfg_wr(8'h04, 32'h0000_0006);
        cfg_wr(8'h10, 32'h2000_0000);
        cfg_wr(8'h14, 32'h1000_0000);

        // ============ 用例 4: 小包 DMA 写 (4/8/12/16B, 载荷必须走 ld_data) ============
        // 原缺陷: dl_tx 对 ndw<=4 从 ld_data 取载荷, 而 tl_dma 恒送 0 且 pl_rdy=0 -> 死锁
        begin : small_wr
            integer n, bytes, words, w;
            reg [31:0] e0, e1, e2, e3;
            for (n = 0; n < 4; n = n + 1) begin
                bytes = (n + 1) * 4;
                words = n + 1;
                e0 = 32'hA0A0_0000 + bytes;
                e1 = 32'hB1B1_0000 + bytes;
                e2 = 32'hC2C2_0000 + bytes;
                e3 = 32'hD3D3_0000 + bytes;
                capn = 0; got_req = 0; req_cnt = 0; ldata_l = 128'd0;
                @(posedge clk);
                u_dma.dma_src_lo <= 32'h0000_3000 + bytes;
                u_dma.dma_src_hi <= 32'd0;
                u_dma.dma_len    <= bytes;
                u_dma.dma_ctrl   <= 4'b0011;          // 启动 + 写方向
                @(negedge clk);
                // negedge 看 tready -> 下一个 posedge 采样;
                // 数据用非阻塞在采样沿之后更新, 避免与 DUT 的采样竞争
                s_axis_tvalid = 1'b1;
                s_axis_tdata  = e0;
                w = 0;
                while (w < words) begin
                    @(negedge clk);
                    if (s_axis_tready) begin
                        w = w + 1;
                        @(posedge clk);          // DUT 采样当前字
                        case (w)
                            1: s_axis_tdata <= e1;
                            2: s_axis_tdata <= e2;
                            3: s_axis_tdata <= e3;
                            default: ;
                        endcase
                    end
                end
                @(negedge clk);
                s_axis_tvalid = 1'b0;
                w = 0;
                while (!dma_done && !dma_err && w < 300) begin @(posedge clk); w = w + 1; end
                if (req_cnt !== 1) begin err("small_wr req_cnt"); $display("   bytes=%0d reqs=%0d", bytes, req_cnt); end
                if (ndw_l !== words) begin err("small_wr ndw"); $display("   bytes=%0d ndw=%0d", bytes, ndw_l); end
                if (hdr_l[31:24] !== words[7:0]) begin err("small_wr length"); $display("   bytes=%0d len=%0d", bytes, hdr_l[31:24]); end
                if (hdr_l[7:0] !== 8'h40) err("small_wr fmt");
                if (hdr_l[63:56] !== ((words > 1) ? 8'hFF : 8'h0F)) err("small_wr BE");
                if ({hdr_l[71:64],hdr_l[79:72],hdr_l[87:80],hdr_l[95:88]} !== (32'h0000_3000 + bytes))
                    begin err("small_wr addr");
                          $display("   bytes=%0d addr=%08x", bytes,
                                   {hdr_l[71:64],hdr_l[79:72],hdr_l[87:80],hdr_l[95:88]}); end
                if (ldata_l[31:0] !== e0) err("small_wr data0");
                if (words > 1 && ldata_l[63:32]  !== e1) err("small_wr data1");
                if (words > 2 && ldata_l[95:64]  !== e2) err("small_wr data2");
                if (words > 3 && ldata_l[127:96] !== e3) err("small_wr data3");
                if (capn !== 0) err("small_wr pl stream should be empty");
                if (!dma_done || dma_err) err("small_wr done");
            end
            $display("tb_tl_dma: case4 小包写 4/8/12/16B 已核对");
        end

        // ============ 用例 4b: 混合长度写 136B = 1x128B(pl 流) + 1x8B(ld_data) ============
        // 覆盖 D_WR -> D_PRE 的切换: 大包走 pl_*, 尾包小包走 ld_data
        begin : mix_wr
            integer n, i;
            reg [31:0] wd;
            capn = 0; got_req = 0; req_cnt = 0; ldata_l = 128'd0; axn = 0;
            prev2 = u_dma.dma_done_cnt;
            @(posedge clk);
            u_dma.dma_src_lo <= 32'h0000_3800;
            u_dma.dma_src_hi <= 32'd0;
            u_dma.dma_len    <= 32'd136;
            u_dma.dma_ctrl   <= 4'b0011;
            @(negedge clk);
            s_axis_tvalid = 1'b1;
            s_axis_tdata  = 32'h5000_0000;
            n = 0;
            while (n < 34) begin
                @(negedge clk);
                if (s_axis_tready) begin
                    n = n + 1;
                    @(posedge clk);
                    s_axis_tdata <= 32'h5000_0000 + n;
                end
            end
            @(negedge clk);
            s_axis_tvalid = 1'b0;
            n = 0;
            while (!dma_done && !dma_err && n < 400) begin @(posedge clk); n = n + 1; end
            if (!dma_done || dma_err) begin
                err("mix_wr done"); $display("   dst=%0d bidx=%0d", u_dma.dst, u_dma.byte_idx);
            end
            if (req_cnt !== 2) begin err("mix_wr req_cnt"); $display("   reqs=%0d", req_cnt); end
            if (capn !== 128) begin err("mix_wr pl bytes"); $display("   capn=%0d", capn); end
            else for (i = 0; i < 128; i = i + 1) begin
                wd = 32'h5000_0000 + (i / 4);
                if (cap[i] !== wd[(i % 4) * 8 +: 8]) begin
                    err("mix_wr stream byte"); $display("   i=%0d new=%02x ref=%02x",
                                                        i, cap[i], wd[(i % 4) * 8 +: 8]);
                end
            end
            // 最后一个请求应为 8B 小包 (走 ld_data)
            if (ndw_l !== 6'd2) begin err("mix_wr last ndw"); $display("   ndw=%0d", ndw_l); end
            if (hdr_l[31:24] !== 8'd2) err("mix_wr last len");
            if (hdr_l[63:56] !== 8'hFF) err("mix_wr last BE");
            if ({hdr_l[71:64],hdr_l[79:72],hdr_l[87:80],hdr_l[95:88]} !== 32'h0000_3880) begin
                err("mix_wr last addr");
                $display("   addr=%08x", {hdr_l[71:64],hdr_l[79:72],hdr_l[87:80],hdr_l[95:88]});
            end
            if (ldata_l[31:0]  !== 32'h5000_0020) err("mix_wr ld data0");
            if (ldata_l[63:32] !== 32'h5000_0021) err("mix_wr ld data1");
            if ((u_dma.dma_done_cnt - prev2) !== 2) begin
                err("mix_wr done_cnt");
                $display("   delta=%0d", u_dma.dma_done_cnt - prev2);
            end
            $display("tb_tl_dma: case4b 136B 混合长度写 (128B 流 + 8B 小包) 已核对");
        end

        // ============ 用例 4c: 小包写等不到 s_axis 数据 -> 欠载看门狗报错 ============
        begin : pre_udf
            integer w;
            req_cnt = 0;
            @(posedge clk);
            u_dma.dma_src_lo <= 32'h0000_3A00;
            u_dma.dma_src_hi <= 32'd0;
            u_dma.dma_len    <= 32'd8;
            u_dma.dma_ctrl   <= 4'b0011;
            // 故意不驱动 s_axis_tvalid
            w = 0;
            while (!dma_err && w < 2000) begin @(posedge clk); w = w + 1; end
            repeat (4) @(posedge clk);
            if (!dma_err || dma_busy) err("pre_udf no error");
            if (u_dma.dma_status[15:8] !== 8'h02) begin
                err("pre_udf errcode"); $display("   status=%08x", u_dma.dma_status); end
            if (req_cnt !== 0) err("pre_udf issued req");
            $display("tb_tl_dma: case4c 小包写欠载看门狗已核对");
        end

        // ============ 用例 5: 非 16B 整数倍 DMA 读 (8/12B) ============
        // 原缺陷: 固定读 16B -> 越界; m_axis 固定 4 拍
        begin : rd_small
            integer n, rb, dws, w;
            reg [127:0] cdat;
            for (n = 0; n < 2; n = n + 1) begin
                rb  = (n == 0) ? 8 : 12;
                dws = rb / 4;
                got_req = 0; req_cnt = 0; axn = 0; hdr_l = 96'd0;
                @(posedge clk);
                u_dma.dma_src_lo <= 32'h0000_5000;
                u_dma.dma_src_hi <= 32'd0;
                u_dma.dma_len    <= rb;
                u_dma.dma_ctrl   <= 4'b0001;
                @(posedge clk);
                w = 0;
                while (!got_req && w < 100) begin @(posedge clk); w = w + 1; end
                if (!got_req) err("rd_small no req");
                else begin
                    if (hdr_l[7:0] !== 8'h00) err("rd_small fmt");
                    if (hdr_l[31:24] !== dws[7:0]) begin err("rd_small length"); $display("   rb=%0d len=%0d", rb, hdr_l[31:24]); end
                    if (ndw_l !== 6'd0) err("rd_small ndw");
                    if (hdr_l[63:56] !== 8'hFF) err("rd_small BE");
                end
                cdat = {32'hDDDDDDDD, 32'hCCCCCCCC, 32'hBBBBBBBB, 32'hAAAAAAAA};
                inj_cpl(8'd0, 3'b000, rb, cdat);
                w = 0;
                while (axn < dws && w < 100) begin @(posedge clk); w = w + 1; end
                if (axn !== dws) begin err("rd_small beats"); $display("   rb=%0d beats=%0d", rb, axn); end
                else for (w = 0; w < dws; w = w + 1)
                    if (cap_axis[w] !== ((w==0) ? 32'hAAAAAAAA : (w==1) ? 32'hBBBBBBBB :
                                         (w==2) ? 32'hCCCCCCCC : 32'hDDDDDDDD))
                        err("rd_small data");
                w = 0;
                while (!dma_done && !dma_err && w < 100) begin @(posedge clk); w = w + 1; end
                if (!dma_done || dma_err) err("rd_small done");
                if (u_dma.dma_status[15:8] !== 8'h00) begin
                    err("rd_small errcode"); $display("   status=%08x", u_dma.dma_status); end
            end
            $display("tb_tl_dma: case5 非 16B 整数倍读 8/12B 已核对");
        end

        // ============ 用例 6: 完成包 Status 错误 (UR) ============
        begin : cpl_err
            integer w;
            got_req = 0; axn = 0;
            @(posedge clk);
            u_dma.dma_src_lo <= 32'h0000_6000;
            u_dma.dma_src_hi <= 32'd0;
            u_dma.dma_len    <= 32'd16;
            u_dma.dma_ctrl   <= 4'b0001;
            @(posedge clk);
            w = 0;
            while (!got_req && w < 100) begin @(posedge clk); w = w + 1; end
            inj_cpl(8'd0, 3'b001, 12'd16, 128'd0);     // UR
            w = 0;
            while (!dma_err && w < 100) begin @(posedge clk); w = w + 1; end
            // dma_busy 在 D_ERR->D_IDLE 后多保持一拍, 必须等它落下
            repeat (4) @(posedge clk);
            if (!dma_err || dma_busy) err("cpl_err no error");
            if (u_dma.dma_status[15:8] !== 8'h01) begin
                err("cpl_err errcode"); $display("   status=%08x", u_dma.dma_status); end
            if (axn !== 0) err("cpl_err unexpected beats");
            $display("tb_tl_dma: case6 Cpl Status=UR 报错已核对");
        end

        // ============ 用例 6b: Cpl ByteCount 与请求不符 -> 0x05, 且不输出数据 ============
        begin : cpl_bc
            integer w;
            got_req = 0; axn = 0;
            @(posedge clk);
            u_dma.dma_src_lo <= 32'h0000_6800;
            u_dma.dma_src_hi <= 32'd0;
            u_dma.dma_len    <= 32'd16;
            u_dma.dma_ctrl   <= 4'b0001;
            @(posedge clk);
            w = 0;
            while (!got_req && w < 100) begin @(posedge clk); w = w + 1; end
            inj_cpl(8'd0, 3'b000, 12'd8,               // 请求 16B 却只回 8B
                    {32'h44444444,32'h33333333,32'h22222222,32'h11111111});
            w = 0;
            while (!dma_err && w < 100) begin @(posedge clk); w = w + 1; end
            repeat (4) @(posedge clk);
            if (!dma_err || dma_busy) err("cpl_bc no error");
            if (u_dma.dma_status[15:8] !== 8'h05) begin
                err("cpl_bc errcode"); $display("   status=%08x", u_dma.dma_status); end
            if (axn !== 0) err("cpl_bc should not write partial data");
            $display("tb_tl_dma: case6b ByteCount 不符报错已核对");
        end

        // ============ 用例 7: Cpl 丢失 -> 超时报错, 不能永久 busy ============
        begin : rd_timeout
            integer w;
            got_req = 0;
            @(posedge clk);
            u_dma.dma_src_lo <= 32'h0000_7000;
            u_dma.dma_src_hi <= 32'd0;
            u_dma.dma_len    <= 32'd16;
            u_dma.dma_ctrl   <= 4'b0001;
            @(posedge clk);
            w = 0;
            while (!got_req && w < 100) begin @(posedge clk); w = w + 1; end
            // 故意不注入 Cpl
            w = 0;
            while (!dma_err && w < 300) begin @(posedge clk); w = w + 1; end
            repeat (4) @(posedge clk);
            if (!dma_err || dma_busy) err("rd_timeout no error");
            if (u_dma.dma_status[15:8] !== 8'h03) begin
                err("rd_timeout errcode"); $display("   status=%08x", u_dma.dma_status); end
            $display("tb_tl_dma: case7 Cpl 丢失超时报错已核对");
        end

        // ============ 用例 8: Tag 不匹配的 Cpl 必须被忽略 -> 超时 ============
        begin : tag_mismatch
            integer w;
            got_req = 0; axn = 0;
            @(posedge clk);
            u_dma.dma_src_lo <= 32'h0000_8000;
            u_dma.dma_src_hi <= 32'd0;
            u_dma.dma_len    <= 32'd16;
            u_dma.dma_ctrl   <= 4'b0001;
            @(posedge clk);
            w = 0;
            while (!got_req && w < 100) begin @(posedge clk); w = w + 1; end
            inj_cpl(8'd1, 3'b000, 12'd16,
                    {32'h44444444,32'h33333333,32'h22222222,32'h11111111});
            w = 0;
            while (!dma_err && w < 300) begin @(posedge clk); w = w + 1; end
            repeat (4) @(posedge clk);
            if (axn !== 0) err("tag_mismatch Cpl not ignored");
            if (!dma_err || u_dma.dma_status[15:8] !== 8'h03) err("tag_mismatch timeout");
        end

        // ============ 用例 8b: RequesterID 不匹配的 Cpl 必须被忽略 -> 超时 ============
        begin : rid_mismatch
            integer w;
            got_req = 0; axn = 0;
            @(posedge clk);
            u_dma.dma_src_lo <= 32'h0000_8800;
            u_dma.dma_src_hi <= 32'd0;
            u_dma.dma_len    <= 32'd16;
            u_dma.dma_ctrl   <= 4'b0001;
            @(posedge clk);
            w = 0;
            while (!got_req && w < 100) begin @(posedge clk); w = w + 1; end
            inj_cpl_rid(16'h0200, 8'd0, 3'b000, 12'd16);   // RID 不是本设备
            w = 0;
            while (!dma_err && w < 300) begin @(posedge clk); w = w + 1; end
            repeat (4) @(posedge clk);
            if (axn !== 0) err("rid_mismatch Cpl not ignored");
            if (!dma_err || u_dma.dma_status[15:8] !== 8'h03) err("rid_mismatch timeout");
            $display("tb_tl_dma: case8 Tag/RequesterID 不匹配过滤已核对");
        end

        // ============ 用例 9: 非法启动参数被硬件拒绝 ============
        begin : bad_param
            integer w;
            got_req = 0; req_cnt = 0;
            @(posedge clk);
            u_dma.dma_src_lo <= 32'h0000_7012;         // 源地址未 4B 对齐
            u_dma.dma_src_hi <= 32'd0;
            u_dma.dma_len    <= 32'd16;
            u_dma.dma_ctrl   <= 4'b0001;
            repeat (12) @(posedge clk);
            if (req_cnt !== 0) err("bad_param issued req (src align)");
            if (!dma_err || dma_busy) err("bad_param no err (src align)");
            if (u_dma.dma_status[15:8] !== 8'h04) err("bad_param errcode");
            // 长度非 4 倍数
            got_req = 0; req_cnt = 0;
            u_dma.dma_src_lo <= 32'h0000_7000;
            u_dma.dma_len    <= 32'd6;
            u_dma.dma_ctrl   <= 4'b0001;
            repeat (12) @(posedge clk);
            if (req_cnt !== 0) err("bad_param issued req (len align)");
            if (!dma_err || u_dma.dma_status[15:8] !== 8'h04) err("bad_param no err (len align)");
            // 长度 0
            u_dma.dma_len  <= 32'd0;
            u_dma.dma_ctrl <= 4'b0001;
            repeat (12) @(posedge clk);
            if (req_cnt !== 0 || !dma_err) err("bad_param len=0");
            // 超过 4096
            req_cnt = 0;
            u_dma.dma_len  <= 32'd4100;
            u_dma.dma_ctrl <= 4'b0001;
            repeat (12) @(posedge clk);
            if (req_cnt !== 0 || !dma_err || u_dma.dma_status[15:8] !== 8'h04)
                err("bad_param len>4096");
            $display("tb_tl_dma: case9 非法参数拒绝已核对");
        end

        // ============ 用例 10: DMA busy 时 BAR1 SRC 写必须被忽略 ============
        begin : busy_wr
            integer w, n;
            got_req = 0; req_cnt = 0;
            @(posedge clk);
            u_dma.dma_src_lo <= 32'h0000_4000;
            u_dma.dma_src_hi <= 32'd0;
            u_dma.dma_len    <= 32'd128;
            u_dma.dma_ctrl   <= 4'b0011;               // 写方向
            @(posedge clk);
            w = 0;
            while (!dma_busy && w < 100) begin @(posedge clk); w = w + 1; end
            // 主机写 BAR1 SRC = DEADBEEF (DMA busy, 应被硬件丢弃)
            mem_wr(32'h1000_0000, 32'hDEAD_BEEF);
            prev2 = cpl_n;
            mem_rd(32'h1000_0000, prev2);
            if (rdv !== 32'h0000_4000) begin
                err("busy SRC write NOT ignored");
                $display("   new=%08x ref=00004000", rdv);
            end
            // 喂完 128B, 让本次 DMA 正常结束 (内容不校验, 保持 tvalid 即可)
            s_axis_tvalid = 1'b1;
            s_axis_tdata  = 32'h0101_0101;
            w = 0;
            while (!dma_done && !dma_err && w < 2000) begin @(posedge clk); w = w + 1; end
            @(negedge clk);
            s_axis_tvalid = 1'b0;
            if (!dma_done || dma_err) begin
                err("busy_wr finish");
                $display("   done=%b err=%b dst=%0d bidx=%0d",
                         dma_done, dma_err, u_dma.dst, u_dma.byte_idx);
            end
            $display("tb_tl_dma: case10 busy 期间 BAR1 写保护已核对");
        end

        for (k = 0; k < 8; k = k + 1)
            mem_wr(32'h1000_0000 + k*4, 32'h1000_0000 + (k<<4));
        repeat (10) @(posedge clk);
        for (k = 0; k < 8; k = k + 1) begin
            prev2 = cpl_n;
            mem_rd(32'h1000_0000 + k*4, prev2);
            mapv[k] = rdv;
        end
        // 0x00/0x04/0x08 是普通 RW 寄存器, 必须精确回读; 0x0C 只保留 4bit;
        // 0x10..0x1C 是状态寄存器, 只打印
        for (k = 0; k < 8; k = k + 1) begin
            $display("tb_tl_dma: REGMAP[%02x]=%08x (wrote %08x)%s",
                     k*4, mapv[k], 32'h1000_0000 + (k<<4),
                     (k < 3 && mapv[k] !== (32'h1000_0000 + (k<<4))) ? "  <-- MISMATCH" : "");
            if (k < 3 && mapv[k] !== (32'h1000_0000 + (k<<4))) err("regmap");
        end
        $display("tb_tl_dma: done_cnt=%0d busy=%b err=%b", u_dma.dma_done_cnt, dma_busy, dma_err);
        if (errors == 0) $display("SIM_RESULT: PASS");
        else             $display("SIM_RESULT: FAIL errors=%0d", errors);
        $finish;
    end

    // 探针
    integer pc = 0;
    always @(posedge clk) begin
        pc = pc + 1;
        if (pc < 200 && (pc % 10 == 0))
            $display("tb_tl_dma: DBG cyc=%0d dst=%0d bidx=%0d bb=%0d ser=%0d rdy=%b pv=%b pr=%b sav=%b",
                     pc, u_dma.dst, u_dma.byte_idx, u_dma.beat_bytes, u_dma.ser_cnt,
                     s_axis_tready, pl_vld, pl_rdy, s_axis_tvalid);
    end

    initial begin
        #200000;
        $display("SIM_RESULT: FAIL timeout");
        $finish;
    end

    // ============ 用例 3: BAR1 寄存器读写映射 (与驱动 regmap dump 等价) ============
    // 需要: Command=0x0006, BAR0=0x20000000, BAR1=0x10000000
    task cfg_wr; input [7:0] boff; input [31:0] dat;
        begin
            rx_tlp_hdr <= {boff[7:2], 2'b00,  // byte11 = {RegNum[5:0],2'b00}
                           8'h00,             // byte10 ExtReg
                           8'h00, 8'h00,      // byte9/8 Dev/Fn, Bus
                           8'h0F, 8'h00,      // byte7 BE, byte6 Tag
                           8'h00, 8'h00,      // byte5/4 RID
                           8'h01, 8'h00, 8'h00, 8'h44}; // len=1, CfgWr0
            rx_tlp_dw  <= {96'd0, dat};
            rx_tlp_vld <= 1'b1;
            @(posedge clk);
            rx_tlp_vld <= 1'b0;
            repeat (8) @(posedge clk);
        end
    endtask

    task mem_wr; input [31:0] a; input [31:0] dat;
        begin
            rx_tlp_hdr <= {a[7:0], a[15:8], a[23:16], a[31:24],
                           8'h0F, 8'h00, 8'h00, 8'h00, 8'h01, 8'h00, 8'h00, 8'h40};
            rx_tlp_dw  <= {96'd0, dat};
            rx_tlp_vld <= 1'b1;
            @(posedge clk);
            rx_tlp_vld <= 1'b0;
            repeat (8) @(posedge clk);
        end
    endtask

    task mem_rd; input [31:0] a; input integer prev;
        begin
            rx_tlp_hdr <= {a[7:0], a[15:8], a[23:16], a[31:24],
                           8'h0F, 8'h00, 8'h00, 8'h00, 8'h01, 8'h00, 8'h00, 8'h00};
            rx_tlp_dw  <= 128'd0;
            rx_tlp_vld <= 1'b1;
            @(posedge clk);
            rx_tlp_vld <= 1'b0;
            begin : wc
                integer w;
                w = 0;
                while ((cpl_n == prev) && (w < 60)) begin @(posedge clk); w = w + 1; end
            end
            rdv = cpl_dat_l;
        end
    endtask



endmodule
