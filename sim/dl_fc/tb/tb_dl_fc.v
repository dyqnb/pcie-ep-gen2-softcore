`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// tb_dl_fc.v -- 定向验证 dl_fc 的 UpdateFC 发送通道
//
// 目标: 复现 "空闲后第一次 UpdateFC 用上一拍的类型/信用值, 却清除新通道
//       pending" 的缺陷. 期望: 收到 1 个 NP TLP 后必须发出 UpdateFC-NP
//       (type 0x90). 缺陷存在时会发成 0xA0/0x80 且 NP pending 被清掉.
//-----------------------------------------------------------------------------
module tb_dl_fc;
    reg clk = 0, rst_n = 0;
    always #4 clk = ~clk;          // 125MHz

    reg link_up = 1, in_recovery = 0;
    reg rx_dllp_vld = 0;
    reg [47:0] rx_dllp_data = 0;
    reg rxc_en = 0;
    reg [1:0] rxc_ch = 0;
    reg rxc_has_data = 0;
    reg fc_grant = 0, fc_adv = 0;

    wire [11:0] cpl_avail, p_avail, np_avail;
    wire cpl_drain, post_drain, np_drain;
    wire [3:0] drain_cred;
    wire fc_req, fc_last, fc_tag, dl_active;
    wire [7:0] fc_sym_a, fc_sym_b, fc_sym_c, fc_sym_d;
    wire fc_k_a, fc_k_b, fc_k_c, fc_k_d;
    wire [2:0] fc_dbg_state;
    wire [7:0] fc_dbg2, fc_txcnt;

    dl_fc dut (
        .clk(clk), .rst_n(rst_n), .link_up(link_up), .in_recovery(in_recovery),
        .rx_dllp_vld(rx_dllp_vld), .rx_dllp_data(rx_dllp_data),
        .rxc_en(rxc_en), .rxc_ch(rxc_ch), .rxc_has_data(rxc_has_data),
        .rxc_ndw(6'd0),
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

    // 自发自收: 每拍推进一拍, 等价 dl_top 的 fc 属主授权
    always @(*) begin
        fc_grant = fc_req;
        fc_adv   = fc_req;
    end

    // ---- DLLP 帧构造 (dl_fc 收方向不校验 CRC, 填 0 即可) ----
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

    task inject_tlp(input [1:0] ch);
        begin
            @(posedge clk); #0.1;
            rxc_en = 1'b1; rxc_ch = ch; rxc_has_data = 1'b0;
            @(posedge clk); #0.1;
            rxc_en = 1'b0;
        end
    endtask

    // ---- 抓取发出的 FC 帧: 直接看 dl_fc 锁存的 tx_frame (fc_req 上升沿) ----
    reg [47:0] cap_frame;
    reg        cap_hit;
    reg        fc_req_d;
    always @(posedge clk) begin
        fc_req_d <= fc_req;
        if (fc_req && !fc_req_d) begin
            cap_frame <= dut.tx_frame;
            cap_hit   <= 1'b1;
        end
    end

    task wait_frame;
        integer t;
        begin
            cap_hit = 1'b0;
            t = 0;
            while (!cap_hit && t < 400) begin @(posedge clk); t = t + 1; end
            #0.1;
        end
    endtask

    integer errors = 0;
    task expect_type(input [7:0] want, input integer id);
        reg [7:0] typ, b1, b2, b3;
        begin
            typ = cap_frame[7:0];
            b1  = cap_frame[15:8];
            b2  = cap_frame[23:16];
            b3  = cap_frame[31:24];
            if (typ !== want) begin
                $display("tb_dl_fc: FAIL case%0d: got type %02x hdr=%02x dat=%03x want %02x",
                         id, typ, {b1[5:0],b2[7:6]}, {b2[3:0],b3}, want);
                errors = errors + 1;
            end else begin
                $display("tb_dl_fc: ok   case%0d: type %02x hdr=%02x dat=%03x",
                         id, typ, {b1[5:0],b2[7:6]}, {b2[3:0],b3});
            end
        end
    endtask

    integer i;
    initial begin
        repeat (10) @(posedge clk);
        @(negedge clk); rst_n = 1'b1;

        // 对端 InitFC1 (有限信用: P 8/64, NP 8/8, Cpl 8/8)
        send_fc(8'h40, 8'd8, 12'd64);
        send_fc(8'h50, 8'd8, 12'd8);
        send_fc(8'h60, 8'd8, 12'd8);

        // 等自己 InitFC1 三件套发完 -> phase2
        for (i = 0; i < 4000 && !fc_dbg_state[1]; i = i + 1) @(posedge clk);
        if (!fc_dbg_state[1]) begin
            $display("tb_dl_fc: FAIL never reached phase2");
            $finish;
        end
        $display("tb_dl_fc: phase2 reached after %0d cycles", i);

        // phase2 下发对端 InitFC2, 再等自己 InitFC2 三件套发完
        send_fc(8'hC0, 8'd8, 12'd64);
        send_fc(8'hD0, 8'd8, 12'd8);
        send_fc(8'hE0, 8'd8, 12'd8);
        for (i = 0; i < 4000 && !fc_dbg2[1]; i = i + 1) @(posedge clk);
        if (!fc_dbg2[1]) begin
            $display("tb_dl_fc: FAIL never reached own2_cpl_done");
            $finish;
        end
        // 再来一个 FC2 触发 dl_active (此时 own2_cpl_done=1)
        send_fc(8'hE0, 8'd8, 12'd8);
        for (i = 0; i < 200 && !dl_active; i = i + 1) @(posedge clk);
        if (!dl_active) begin
            $display("tb_dl_fc: FAIL never reached dl_active");
            $finish;
        end
        $display("tb_dl_fc: dl_active reached, avail P=%0d NP=%0d Cpl=%0d",
                 p_avail, np_avail, cpl_avail);

        // ---- 4 次 "空闲 >=30 拍后收到 1 个 NP TLP" ----
        for (i = 0; i < 4; i = i + 1) begin
            repeat (60) @(posedge clk);          // 空闲 > FC_GAP_CYC
            inject_tlp(2'd1);                    // NP
            repeat (2) @(posedge clk);
            wait_frame;                          // 期望 UpdateFC-NP(0x90)
            expect_type(8'h90, i);
            // 若 pending 未被正确清除, 后续可能还有帧; 清掉 cap
            repeat (40) @(posedge clk);
        end

        // ---- 2 次 "空闲后收到 1 个 P TLP", 期望 UpdateFC-P(0x80) ----
        for (i = 0; i < 2; i = i + 1) begin
            repeat (60) @(posedge clk);
            inject_tlp(2'd0);                    // P
            repeat (2) @(posedge clk);
            wait_frame;
            expect_type(8'h80, i + 10);
            repeat (40) @(posedge clk);
        end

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
