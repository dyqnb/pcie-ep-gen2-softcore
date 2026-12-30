`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// tb_dl_fc_credit.v -- dl_fc 信用记账定向测试 (RP->US 方向)
//
// 背景: 4096B "FPGA->host" (posted MemWr) 在真机上失败, 1024B 成功.
//   128B 大包 = 8 个数据信用, 初始 P 数据信用 64 -> 恰好 8 个包 (1024B).
//   4096B 需要 RP 的 UpdateFC-P 补充信用才能继续. 本测试验证:
//     1) 初始 p_avail 是否 == 对端 InitFC 通告值
//     2) 消耗到 0 后, 收到 UpdateFC-P 能否正确恢复 p_avail
//     3) 用真机 ILA 抓到的原始 UpdateFC-P 帧 (80 16 42 04 20 ab) 直接喂入
//     4) NP 方向同样验证
// 若 (2)/(3) 失败, 说明 EP 无法使用主机的 UpdateFC-P -> 4096B 卡死.
//-----------------------------------------------------------------------------
module tb_dl_fc_credit;
    reg clk = 0, rst_n = 0;
    always #4 clk = ~clk;          // 125MHz

    reg link_up = 1, in_recovery = 0;
    reg rx_dllp_vld = 0;
    reg [47:0] rx_dllp_data = 0;
    reg rxc_en = 0;
    reg [1:0] rxc_ch = 0;
    reg rxc_has_data = 0;
    reg [5:0] rxc_ndw = 0;
    reg fc_grant = 0, fc_adv = 0;
    reg post_drain = 0, np_drain = 0;
    reg [3:0] drain_cred = 0;

    wire [11:0] cpl_avail, p_avail, np_avail;
    wire cpl_drain;
    wire fc_req, fc_last, fc_tag, dl_active;
    wire [7:0] fc_sym_a, fc_sym_b, fc_sym_c, fc_sym_d;
    wire fc_k_a, fc_k_b, fc_k_c, fc_k_d;
    wire [2:0] fc_dbg_state;
    wire [7:0] fc_dbg2, fc_txcnt;

    dl_fc dut (
        .clk(clk), .rst_n(rst_n), .link_up(link_up), .in_recovery(in_recovery),
        .rx_dllp_vld(rx_dllp_vld), .rx_dllp_data(rx_dllp_data),
        .rxc_en(rxc_en), .rxc_ch(rxc_ch), .rxc_has_data(rxc_has_data),
        .rxc_ndw(rxc_ndw),
        .cpl_drain(cpl_drain), .cpl_avail(cpl_avail),
        .drain_post(post_drain), .p_avail(p_avail),
        .drain_np(np_drain), .np_avail(np_avail),
        .drain_cred(drain_cred),
        .fc_req(fc_req), .fc_grant(fc_grant), .fc_adv(fc_adv),
        .fc_sym_a(fc_sym_a), .fc_k_a(fc_k_a),
        .fc_sym_b(fc_sym_b), .fc_k_b(fc_k_b),
        .fc_sym_c(fc_sym_c), .fc_k_c(fc_k_c),
        .fc_sym_d(fc_sym_d), .fc_k_d(fc_k_d),
        .fc_last(fc_last), .fc_tag(fc_tag),
        .dl_active(dl_active), .fc_dbg_state(fc_dbg_state),
        .fc_dbg2(fc_dbg2), .fc_txcnt(fc_txcnt)
    );

    // 自发自收: 等价 dl_top 的 fc 属主授权
    always @(*) begin
        fc_grant = fc_req;
        fc_adv   = fc_req;
    end

    // ---- DLLP 帧构造 (只用于 InitFC; 信用字段按 Spec Fig 3-13 打包) ----
    function [47:0] mkfc;
        input [7:0] typ;
        input [7:0] hdr;
        input [11:0] dat;
        reg [7:0] b1,b2,b3;
        begin
            b1 = {2'b00, hdr[7:2]};
            b2 = {hdr[1:0], 2'b00, dat[11:8]};
            b3 = dat[7:0];
            mkfc = {16'h0000, b3, b2, b1, typ};
        end
    endfunction

    task send_fc(input [7:0] typ, input [7:0] hdr, input [11:0] dat);
        begin
            @(posedge clk); #0.1;
            rx_dllp_data = mkfc(typ, hdr, dat);
            rx_dllp_vld  = 1'b1;
            @(posedge clk); #0.1;
            rx_dllp_vld  = 1'b0;
        end
    endtask

    // 直接发送原始 48bit DLLP (低 32bit = {b3,b2,b1,b0})
    task send_raw(input [31:0] raw);
        begin
            @(posedge clk); #0.1;
            rx_dllp_data = {16'h0000, raw};
            rx_dllp_vld  = 1'b1;
            @(posedge clk); #0.1;
            rx_dllp_vld  = 1'b0;
        end
    endtask

    task pulse_post_drain(input [3:0] cred);
        begin
            @(posedge clk); #0.1;
            post_drain = 1'b1; drain_cred = cred;
            @(posedge clk); #0.1;
            post_drain = 1'b0;
        end
    endtask

    task pulse_np_drain(input [3:0] cred);
        begin
            @(posedge clk); #0.1;
            np_drain = 1'b1; drain_cred = cred;
            @(posedge clk); #0.1;
            np_drain = 1'b0;
        end
    endtask

    // 模拟收到一个入站 TLP: 需要 dl_rx 侧归还给对端的信用
    task pulse_rxc(input [1:0] ch, input has, input [5:0] ndw);
        begin
            @(posedge clk); #0.1;
            rxc_en = 1'b1; rxc_ch = ch; rxc_has_data = has; rxc_ndw = ndw;
            @(posedge clk); #0.1;
            rxc_en = 1'b0; rxc_has_data = 1'b0; rxc_ndw = 6'd0;
        end
    endtask

    integer errors = 0;
    task check_avail(input integer id, input [11:0] got, input [11:0] want);
        begin
            if (got !== want) begin
                $display("tb_dl_fc_credit: FAIL case%0d p=%0d want=%0d (np=%0d cpl=%0d)",
                         id, got, want, np_avail, cpl_avail);
                errors = errors + 1;
            end else begin
                $display("tb_dl_fc_credit: ok   case%0d p=%0d", id, got);
            end
        end
    endtask

    integer i;
    initial begin
        repeat (10) @(posedge clk);
        @(negedge clk); rst_n = 1'b1;

        // 对端 InitFC1: P 8/64, NP 8/8, Cpl 8/8 (有限信用)
        // NP DataFC=0 表示无限信用 (Spec §2.6.1, 仅 InitFC 如此解释), 与真机 RP 一致
        send_fc(8'h40, 8'd8, 12'd64);
        send_fc(8'h50, 8'd8, 12'd0);
        send_fc(8'h60, 8'd8, 12'd8);

        for (i = 0; i < 4000 && !fc_dbg_state[1]; i = i + 1) @(posedge clk);
        if (!fc_dbg_state[1]) begin $display("SIM_RESULT: FAIL no phase2"); $finish; end

        send_fc(8'hC0, 8'd8, 12'd64);
        send_fc(8'hD0, 8'd8, 12'd0);
        send_fc(8'hE0, 8'd8, 12'd8);
        for (i = 0; i < 4000 && !fc_dbg2[1]; i = i + 1) @(posedge clk);
        if (!fc_dbg2[1]) begin $display("SIM_RESULT: FAIL no own2_cpl_done"); $finish; end
        send_fc(8'hE0, 8'd8, 12'd8);
        for (i = 0; i < 200 && !dl_active; i = i + 1) @(posedge clk);
        if (!dl_active) begin $display("SIM_RESULT: FAIL no dl_active"); $finish; end
        $display("tb_dl_fc_credit: dl_active 初始 p=%0d np=%0d cpl=%0d", p_avail, np_avail, cpl_avail);

        // ---- case0: 初始通告值 ----
        check_avail(0, p_avail, 12'd64);

        // ---- case6: 入站 TLP 的 Data 信用按 ceil(ndw/4) 归还 ----
        // 初值 alloc_p_d=64; 收到 128B posted (ndw=32) -> +8; 收到 32B (ndw=8) -> +2
        if (dut.alloc_p_d !== 12'd64 || dut.alloc_n_d !== 12'd8) begin
            $display("tb_dl_fc_credit: FAIL case6 init alloc p=%0d n=%0d want 64/8",
                     dut.alloc_p_d, dut.alloc_n_d);
            errors = errors + 1;
        end
        pulse_rxc(2'd0, 1'b1, 6'd32);            // 128B posted
        repeat (2) @(posedge clk);
        if (dut.alloc_p_d !== 12'd72) begin
            $display("tb_dl_fc_credit: FAIL case6a alloc_p_d=%0d want 72", dut.alloc_p_d);
            errors = errors + 1;
        end else $display("tb_dl_fc_credit: ok   case6a 128B -> alloc_p_d=72");
        pulse_rxc(2'd0, 1'b1, 6'd8);             // 32B posted
        repeat (2) @(posedge clk);
        if (dut.alloc_p_d !== 12'd74) begin
            $display("tb_dl_fc_credit: FAIL case6b alloc_p_d=%0d want 74", dut.alloc_p_d);
            errors = errors + 1;
        end else $display("tb_dl_fc_credit: ok   case6b 32B -> alloc_p_d=74");
        pulse_rxc(2'd0, 1'b0, 6'd32);            // 无数据 TLP: 不改 Data
        repeat (2) @(posedge clk);
        if (dut.alloc_p_d !== 12'd74) begin
            $display("tb_dl_fc_credit: FAIL case6c alloc_p_d=%0d want 74", dut.alloc_p_d);
            errors = errors + 1;
        end else $display("tb_dl_fc_credit: ok   case6c no-data unchanged");
        pulse_rxc(2'd1, 1'b1, 6'd32);            // 128B NP posted
        repeat (2) @(posedge clk);
        if (dut.alloc_n_d !== 12'd16) begin
            $display("tb_dl_fc_credit: FAIL case6d alloc_n_d=%0d want 16", dut.alloc_n_d);
            errors = errors + 1;
        end else $display("tb_dl_fc_credit: ok   case6d 128B NP -> alloc_n_d=16");

        // ---- case1: 8 x 8DW posted 消耗光 64 个 P 数据信用 ----
        for (i = 0; i < 8; i = i + 1) pulse_post_drain(4'd8);
        repeat (2) @(posedge clk);
        check_avail(1, p_avail, 12'd0);

        // ---- case2: 真机 ILA 原始 UpdateFC-P (80 16 42 04 20 ab), 累计分配 dat=516 ----
        send_raw({8'h04, 8'h42, 8'h16, 8'h80});
        repeat (2) @(posedge clk);
        check_avail(2, p_avail, 12'd452);   // 516 - 64 已消耗

        // ---- case3: 再消耗 8, 剩余 444 ----
        pulse_post_drain(4'd8);
        repeat (2) @(posedge clk);
        check_avail(3, p_avail, 12'd444);

        // ---- NP: 初始 8, 8 次无数据 MemRd 消耗光 ----
        for (i = 0; i < 8; i = i + 1) pulse_np_drain(4'd0);
        repeat (2) @(posedge clk);
        if (np_avail !== 12'd0) begin
            $display("tb_dl_fc_credit: FAIL case4 np=%0d want=0", np_avail);
            errors = errors + 1;
        end else $display("tb_dl_fc_credit: ok   case4 np=0");

        // ---- case5: 真机 ILA 原始 UpdateFC-NP (90 1d c0 00 1e 54), 累计分配 hdr=119, dat=0 ----
        // NP Data 在 InitFC 已通告 0 (=无限), 因此 dat=0 的 UpdateFC 不应把 NP 信用拉死
        send_raw({8'h00, 8'hc0, 8'h1d, 8'h90});
        repeat (2) @(posedge clk);
        if (np_avail !== 12'hFFF) begin
            $display("tb_dl_fc_credit: FAIL case5 np=%0d want=FFF(inf)", np_avail);
            errors = errors + 1;
        end else $display("tb_dl_fc_credit: ok   case5 np=FFF(inf)");

        if (errors == 0) $display("SIM_RESULT: PASS");
        else             $display("SIM_RESULT: FAIL (%0d)", errors);
        $finish;
    end

    initial begin
        #2000000;
        $display("SIM_RESULT: FAIL timeout");
        $finish;
    end
endmodule
