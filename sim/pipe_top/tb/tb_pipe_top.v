//-----------------------------------------------------------------------------
// tb_pipe_top.v -- PIPE 层顶层仿真
//
// 模块名必须为 board：Xilinx usrapp 测试平台通过 board.RP.<x>_usrapp.* 跨层次引用。
//
// 结构 (设计见《PCIe软核EP详细设计》§7)：
//
//   board
//   ├── RP   xilinx_pcie_2_1_rport_7x   Xilinx Root Port 行为模型 (external PIPE 接口)
//   │        └── usrapp 测试平台 (tx/rx/com/cfg/pl)
//   ├── u_phy  pipe_phy_model           行为 PHY：标准 PIPE <-> RP 的 ext-pipe 束，
//   │                                     并产生 rxstatus / phystatus
//   ├── u_dut  pcie_ep_mac (或 ep_stub_loopback)   被测软核 MAC
//   └── 监视器：两侧符号流解码 + 双方 LTSSM 状态
//
// 时钟：整个 PIPE 域使用 RP 模型输出的 pipe_clk (common_commands_out[0], 125MHz)，
//       软核与行为 PHY 都以它为时钟，保证收发采样同源无竞争。
//
// plusargs：
//   +TESTNAME=<name>   usrapp 用例名 (默认 noop：把流程控制权交给本文件的场景)
//   +SCENARIO=<name>   场景：observe(仅观察) | link_up(双方到 L0 即 PASS)
//   +TIMEOUT_US=<n>    看门狗，默认 500
//   +VCD               导出 DUT 侧 VCD 到 tmp/
//-----------------------------------------------------------------------------
`timescale 1ns/1ps

module board;

    localparam integer RP_CLK_HALF_NS = 5;        // RP sys_clk 100MHz (本文件 timescale 为 1ns/1ps)

    // --------------------------------------------------------------- 时钟 / 复位
    reg rp_sys_clk = 1'b0;
    always #(RP_CLK_HALF_NS) rp_sys_clk = ~rp_sys_clk;

    reg sys_rst_n = 1'b0;
    initial begin
        repeat (500) @(posedge rp_sys_clk);
        sys_rst_n = 1'b1;
        $display("[%t] TB: sys_rst_n released (rp_sys_clk toggles seen: 500)", $time);
    end

    // --------------------------------------------------------------- plusargs
    reg [255:0] scenario;
    reg [31:0]  timeout_us;
    initial begin
        if (!$value$plusargs("SCENARIO=%s", scenario)) scenario = "link_up";
        if (!$value$plusargs("TIMEOUT_US=%d", timeout_us)) timeout_us = 500;
    end

    // --------------------------------------------------------------- RP 模型
    wire [11:0] rp_cc_out;
    wire [24:0] rp_tx0;
    wire [24:0] rp_rx0;
    wire        pclk;
    assign pclk = rp_cc_out[0];                   // RP 输出的 pipe_clk

    xilinx_pcie_2_1_rport_7x # (
        .REF_CLK_FREQ                 (0),
        .PL_FAST_TRAIN                ("TRUE"),
        .ALLOW_X8_GEN2                ("FALSE"),
        .C_DATA_WIDTH                 (64),
        .LINK_CAP_MAX_LINK_WIDTH      (6'h1),
        .DEVICE_ID                    (16'h7100),
        .LINK_CAP_MAX_LINK_SPEED      (4'h1),
        .LINK_CTRL2_TARGET_LINK_SPEED (4'h1),
        .DEV_CAP_MAX_PAYLOAD_SUPPORTED(2),
        .TRN_DW                       ("FALSE"),
        .VC0_TX_LASTPACKET            (29),
        .VC0_RX_RAM_LIMIT             (13'h7FF),
        .VC0_CPL_INFINITE             ("TRUE"),
        .VC0_TOTAL_CREDITS_PD         (437),
        .VC0_TOTAL_CREDITS_CD         (461),
        .USER_CLK_FREQ                (1),
        .USER_CLK2_DIV2               ("FALSE")
    ) RP (
        .sys_clk            (rp_sys_clk),
        .sys_rst_n          (sys_rst_n),

        // external PIPE 接口：仅 lane 0 在用
        // common_commands_in[0] 必须回接 pipe_clk (Xilinx 官方 board.v 同款做法，secureip 内部依赖)
        .common_commands_in ({11'b0, rp_cc_out[0]}),
        .pipe_rx_0_sigs     (rp_rx0),
        .pipe_rx_1_sigs     (25'b0),
        .pipe_rx_2_sigs     (25'b0),
        .pipe_rx_3_sigs     (25'b0),
        .pipe_rx_4_sigs     (25'b0),
        .pipe_rx_5_sigs     (25'b0),
        .pipe_rx_6_sigs     (25'b0),
        .pipe_rx_7_sigs     (25'b0),
        .common_commands_out(rp_cc_out),
        .pipe_tx_0_sigs     (rp_tx0),
        .pipe_tx_1_sigs     (),
        .pipe_tx_2_sigs     (),
        .pipe_tx_3_sigs     (),
        .pipe_tx_4_sigs     (),
        .pipe_tx_5_sigs     (),
        .pipe_tx_6_sigs     (),
        .pipe_tx_7_sigs     (),
        .pci_exp_rxn        (1'b0),
        .pci_exp_rxp        (1'b0),
        .pci_exp_txn        (),
        .pci_exp_txp        ()
    );

    // RP wrapper 没有把这两个仿真模式参数透传出来，Xilinx 的 board 同样用 defparam 设置：
    //   PIPE_SIM_MODE   : 用行为 PIPE 模型代替 GT
    //   EXT_PIPE_SIM    : 启用 external PIPE 束接口 (pipe_tx/rx_N_sigs)
    defparam RP.rport.PIPE_SIM_MODE = "TRUE";
    defparam RP.rport.EXT_PIPE_SIM = "TRUE";

    // --------------------------------------------------------------- 被测 MAC 的 PIPE 线
    // Gen2: MAC 时钟 = usrclk = pclk/2 (62.5MHz@Gen1 / 125MHz@Gen2), 32-bit PIPE。
    // 行为 PHY 做 16<->32 齿轮箱。usrclk 在 pclk 负沿翻转 (与 pclk 正沿系对齐,
    // MAC 字在负沿更新, PHY 在正沿采样留有 8ns 余量)。
    reg usrclk_r = 1'b0;
    always @(negedge pclk or negedge sys_rst_n)
        if (!sys_rst_n) usrclk_r <= 1'b0;
        else            usrclk_r <= ~usrclk_r;
    wire usrclk = usrclk_r;

    wire [31:0] ep_tx_data;
    wire [3:0]  ep_tx_isk;
    wire        ep_tx_ei;
    wire        ep_tx_compliance;
    wire        ep_tx_detect;
    wire [1:0]  ep_pd;
    wire [1:0]  ep_rate;
    wire        ep_deemph;

    wire [31:0] ep_rx_data;
    wire [3:0]  ep_rx_isk;
    wire        ep_rx_valid;
    wire        ep_rx_ei;
    wire [2:0]  ep_rx_status;
    wire        ep_phy_status;
    wire        ep_rx_polarity;

    wire        ep_link_up;
    wire [5:0]  ep_ltssm;
    wire        dl_act;

`ifdef EP_RTL
    pcie_ep_mac #(.SCRAM_EN(1), .FAST_SIM(1)) u_dut (
        .pipe_clk(usrclk), .pipe_rst_n(sys_rst_n),
        .pipe_tx_data(ep_tx_data), .pipe_tx_charisk(ep_tx_isk),
        .pipe_tx_elec_idle(ep_tx_ei), .pipe_tx_compliance(ep_tx_compliance),
        .pipe_tx_detect_rx(ep_tx_detect), .pipe_powerdown(ep_pd),
        .pipe_rate(ep_rate), .pipe_tx_deemph(ep_deemph), .cur_gen2(),
        .pipe_rx_data(ep_rx_data), .pipe_rx_charisk(ep_rx_isk),
        .pipe_rx_valid(ep_rx_valid), .pipe_rx_elec_idle(ep_rx_ei),
        .pipe_rx_status(ep_rx_status), .pipe_phy_status(ep_phy_status),
        .pipe_rx_polarity(ep_rx_polarity),
        .link_up(ep_link_up), .ltssm_state(ep_ltssm),
        .dl_active(dl_act), .rx_tlp_vld(), .rx_tlp_seq(), .rx_tlp_hdr(), .rx_tlp_dw(),
        .tl_ld_vld(1'b0), .tl_ld_hdr(96'h0), .tl_ld_data(128'h0), .tl_ld_ndw(6'd0), .tl_pl_vld(1'b0), .tl_pl_data(8'd0),
        .tl_ld_rdy()
    );
`elsif EP_RESP
    ep_resp_stub u_dut (
        .pipe_clk(pclk), .pipe_rst_n(sys_rst_n),
        .pipe_tx_data(ep_tx_data), .pipe_tx_charisk(ep_tx_isk),
        .pipe_tx_elec_idle(ep_tx_ei), .pipe_tx_compliance(ep_tx_compliance),
        .pipe_tx_detect_rx(ep_tx_detect), .pipe_powerdown(ep_pd),
        .pipe_rx_data(ep_rx_data), .pipe_rx_charisk(ep_rx_isk),
        .pipe_rx_valid(ep_rx_valid), .pipe_rx_elec_idle(ep_rx_ei),
        .pipe_rx_status(ep_rx_status), .pipe_phy_status(ep_phy_status),
        .pipe_rx_polarity(ep_rx_polarity),
        .link_up(ep_link_up), .ltssm_state(ep_ltssm)
    );
`elsif EP_STUB
    ep_stub_loopback u_dut (
        .pipe_clk(pclk), .pipe_rst_n(sys_rst_n),
        .pipe_tx_data(ep_tx_data), .pipe_tx_charisk(ep_tx_isk),
        .pipe_tx_elec_idle(ep_tx_ei), .pipe_tx_compliance(ep_tx_compliance),
        .pipe_tx_detect_rx(ep_tx_detect), .pipe_powerdown(ep_pd),
        .pipe_rx_data(ep_rx_data), .pipe_rx_charisk(ep_rx_isk),
        .pipe_rx_valid(ep_rx_valid), .pipe_rx_elec_idle(ep_rx_ei),
        .pipe_rx_status(ep_rx_status), .pipe_phy_status(ep_phy_status),
        .pipe_rx_polarity(ep_rx_polarity),
        .link_up(ep_link_up), .ltssm_state(ep_ltssm)
    );
`else
`include "dut_inst.vh"
`endif

    // --------------------------------------------------------------- 行为 PHY
    // 注意: rp_rx0_phy 必须在实例化前显式声明完整宽度 --
    // 隐式声明会被 xsim 降为 1 位, 端口高位全部断开 (RP RX 全零的直接原因)
    wire [24:0] rp_rx0_phy;
    pipe_phy_model u_phy (
        .clk             (pclk),
        .usrclk          (usrclk),
        .rst_n           (sys_rst_n),
        .ep_tx_data      (ep_tx_data),
        .ep_tx_charisk   (ep_tx_isk),
        .ep_tx_elec_idle (ep_tx_ei),
        .ep_tx_compliance(ep_tx_compliance),
        .ep_tx_detect_rx (ep_tx_detect),
        .ep_powerdown    (ep_pd),
        .ep_rx_data      (ep_rx_data),
        .ep_rx_charisk   (ep_rx_isk),
        .ep_rx_valid     (ep_rx_valid),
        .ep_rx_elec_idle (ep_rx_ei),
        .ep_rx_status    (ep_rx_status),
        .ep_phy_status   (ep_phy_status),
        .ep_rx_polarity  (ep_rx_polarity),
        .rp_tx0_sigs     (rp_tx0),
        .rp_rx0_sigs     (rp_rx0_phy)
    );

    // +LOOPBACK: RP 发送 -> RP 接收自回环 (诊断 RP ext-pipe RX 通路)

    reg  [24:0] lp_q = 25'd0;
    always @(posedge pclk)
        lp_q <= {6'b0, 2'b00, 1'b0, rp_tx0[18], rp_tx0[17:16], rp_tx0[15:0]};
    // +REPLAY: 录 RP 的 TX 原始字流, L0 后原样回放给 RP 自己 (对照实验)
    reg [24:0] rec_mem [0:4095];
    integer rec_i = 0;
    integer rep_i = 0;
    reg        rec_done = 1'b0;
    reg [24:0] replay_q = 25'd0;
    // 仅从 EP L0 起录制 (训练期保持正常 phy 路径), 录满后循环回放
    always @(posedge pclk) begin
        if (!sys_rst_n) begin
            rec_i <= 0; rec_done <= 1'b0;
        end else if (u_dut.link_up === 1'b1 && !rec_done) begin
            rec_mem[rec_i[11:0]] <= rp_tx0;
            rec_i <= rec_i + 1;
            if (rec_i == 4095) rec_done <= 1'b1;
        end
    end
    always @(posedge pclk) begin
        if (u_dut.link_up === 1'b1 && rec_done) begin
            replay_q <= rec_mem[rep_i[11:0]];
            rep_i <= rep_i + 1;
        end else begin
            replay_q <= rp_rx0_phy;   // 未回放时直通 (保持训练)
            rep_i <= 0;
        end
    end
    wire use_replay;
    assign use_replay = $test$plusargs("REPLAY");
    assign rp_rx0 = $test$plusargs("LOOPBACK") ? lp_q :
                    use_replay                 ? replay_q : rp_rx0_phy;

    // --------------------------------------------------------------- RP 原始收发字打印 (+RAWRP)
    // 对比 EP 与 RP 的线上原始字流, 找约定差异 (空闲符号/K 码布局/SKP)
    reg [15:0] rrp_cnt = 16'd0;
    always @(posedge pclk) begin
        if ($test$plusargs("RAWRP")) begin
            if (sys_rst_n && rrp_cnt < 16'd3000) begin
                rrp_cnt = rrp_cnt + 16'd1;
                $display("RPTX %04h %b%b ei=%b", rp_tx0[15:0], rp_tx0[17], rp_tx0[16], rp_tx0[18]);
                $display("RPRX %04h %b%b ei=%b", rp_rx0[15:0], rp_rx0[17], rp_rx0[16], rp_rx0[18]);
            end
        end
    end

    // --------------------------------------------------------------- DLLP 捕获探针 (+QDBG)
    // frame_dec 的 DLLP 调试端口已删除 (E59), 改用 dl_rx 的 dllp_ok 脉冲
    reg fd_dllp_vld_d = 1'b0;
    reg [2:0] fc_st_d = 3'b111;
    always @(posedge pclk) begin
        if ($test$plusargs("QDBG")) begin
            if (u_dut.dlrx_dllp_ok && !fd_dllp_vld_d)
                $display("[%t] FDCAP: field=%012x", $time, u_dut.dlrx_dllp_field);
            fd_dllp_vld_d <= u_dut.dlrx_dllp_ok;
            if (u_dut.u_fc.fc_dbg_state !== fc_st_d) begin
                $display("[%t] FCST: req=%b bm=%b vld=%b p2=%b seq=%0d gap=%0d act=%b ocd=%b",
                         $time, u_dut.fc_req, u_dut.u_fc.peer_fc1_bm, u_dut.dlrx_dllp_ok,
                         u_dut.u_fc.phase2, u_dut.u_fc.seq, u_dut.u_fc.gap_cnt, u_dut.dl_active,
                         u_dut.u_fc.own_cpl_done);
                fc_st_d = u_dut.u_fc.fc_dbg_state;
            end
        end
    end

    // --------------------------------------------------------------- RP 核 DLL 观察窗 (+QDBG)
    // RP.pcie_top_i = ext-pipe 分支的 rp_pcie_top (加密核 wrapper) 端口:
    //   trn_rdllp_data/src_rdy   -- RP DLLP 接收通路输出 (解扰/成帧后)
    //   cfg_link_status_dll_active -- DL_Active 状态位
    //   fc_ph/pd/nph/npd/cplh/cpld -- 流控信用 (FI 完成后非零)
    // 核 gt 输入引脚观察 (ext-pipe 分支的 pcie_top_i 输入)
    reg [18:0] gt_in_d = 19'h7ffff;
    always @(posedge pclk) begin
        if ($test$plusargs("QDBG")) begin
            if ({RP.rport.g_ext.pcie_top_i.pipe_rx0_char_is_k_gt,
                 RP.rport.g_ext.pcie_top_i.pipe_rx0_data_gt} !== gt_in_d) begin
                $display("[%t] GTIN: k=%b data=%04h", $time,
                         RP.rport.g_ext.pcie_top_i.pipe_rx0_char_is_k_gt,
                         RP.rport.g_ext.pcie_top_i.pipe_rx0_data_gt);
                gt_in_d = {RP.rport.g_ext.pcie_top_i.pipe_rx0_char_is_k_gt,
                           RP.rport.g_ext.pcie_top_i.pipe_rx0_data_gt};
            end
        end
    end

    // dl_fc 密集探针: link_up 后 80 拍
    integer dfc_i;
    initial begin
        wait (u_dut.link_up === 1'b1);
        repeat (10) @(posedge pclk);
        for (dfc_i = 0; dfc_i < 80; dfc_i = dfc_i + 1) begin
            @(posedge pclk);
            $display("[%t] FCDBG: lu=%b gap=%0d req=%b grnt=%b adv=%b vld=%b tag=%b fb=%0d seq=%0d",
                     $time, u_dut.u_fc.link_up, u_dut.u_fc.gap_cnt, u_dut.fc_req,
                     u_dut.fc_grant, u_dut.fc_adv, u_dut.dl_vld, u_dut.dl_tag,
                     u_dut.u_fc.fbeat, u_dut.u_fc.seq);
        end
    end

    // dl_rx 统计周期打印
    reg [11:0] drx_i = 12'd0;
    always @(posedge pclk) begin
        drx_i <= drx_i + 12'd1;
        if (drx_i == 12'd512)
            $display("[%t] RXSTAT: bad_dllp=%0d tlp_ok=%0d tlp_bad=%0d nrcv=%0d bm=%b p2=%b act=%b ocd=%b o2cd=%b",
                     $time, u_dut.u_dl_rx.stat_dllp_bad, u_dut.u_dl_rx.stat_tlp_ok,
                     u_dut.u_dl_rx.stat_tlp_bad, u_dut.u_dl_rx.next_rcv_seq,
                     u_dut.u_fc.peer_fc1_bm, u_dut.u_fc.phase2, u_dut.dl_active, u_dut.u_fc.own_cpl_done, u_dut.u_fc.own2_cpl_done);
    end

    // dl_rx DLLP 捕获内容探针 (前 12 帧): END 拍快照 (E59: 帧字节 0..5 = 右对齐窗口字节 2..7)
    integer drxp_i = 0;
    always @(posedge pclk) begin
        if (u_dut.u_dl_rx.dsnap_v && drxp_i < 12) begin
            drxp_i = drxp_i + 1;
            $display("[%t] DLRXCAP: %02x %02x %02x %02x %02x %02x", $time,
                     u_dut.u_dl_rx.dh_end[23:16], u_dut.u_dl_rx.dh_end[31:24],
                     u_dut.u_dl_rx.dh_end[39:32], u_dut.u_dl_rx.dh_end[47:40],
                     u_dut.u_dl_rx.dh_end[55:48], u_dut.u_dl_rx.dh_end[63:56]);
        end
    end

    reg rp_dll_rdy_d = 1'b0;
    always @(posedge pclk) begin
        if ($test$plusargs("QDBG")) begin
            if (RP.rport.g_ext.pcie_top_i.trn_rdllp_src_rdy !== rp_dll_rdy_d) begin
                $display("[%t] RPDLLP: src_rdy=%b data=%08h", $time,
                         RP.rport.g_ext.pcie_top_i.trn_rdllp_src_rdy, RP.rport.g_ext.pcie_top_i.trn_rdllp_data);
                rp_dll_rdy_d = RP.rport.g_ext.pcie_top_i.trn_rdllp_src_rdy;
            end
        end
    end
    reg [9:0] rp_poll_cnt = 10'd0;
    always @(posedge pclk) begin
        if ($test$plusargs("QDBG")) begin
            rp_poll_cnt <= (rp_poll_cnt == 10'd1023) ? 10'd0 : rp_poll_cnt + 10'd1;
            if (rp_poll_cnt == 10'd1023)
                $display("[%t] RPSTAT: dll_act=%b trn_lnk=%b fc_ph=%03h fc_pd=%03h fc_nph=%02h fc_npd=%02h fc_cplh=%02h fc_cpld=%03h",
                         $time, RP.rport.g_ext.pcie_top_i.cfg_link_status_dll_active, RP.trn_lnk_up,
                         RP.rport.g_ext.pcie_top_i.fc_ph, RP.rport.g_ext.pcie_top_i.fc_pd, RP.rport.g_ext.pcie_top_i.fc_nph,
                         RP.rport.g_ext.pcie_top_i.fc_npd, RP.rport.g_ext.pcie_top_i.fc_cplh, RP.rport.g_ext.pcie_top_i.fc_cpld);
        end
    end

    // --------------------------------------------------------------- 符号流监视
    // (Gen2: EP 侧 @usrclk 32-bit; RP 侧 16-bit@pclk 不再实例化 -- 判定不使用)
    tb_sym_mon #(.TAG("EP_RX")) u_mon_rx (
        .clk(usrclk), .valid(ep_rx_valid), .data(ep_rx_data),
        .isk(ep_rx_isk), .elec_idle(ep_rx_ei));
    tb_sym_mon #(.TAG("EP_TX")) u_mon_tx (
        .clk(usrclk), .valid(~ep_tx_ei), .data(ep_tx_data),
        .isk(ep_tx_isk), .elec_idle(ep_tx_ei));

    // --------------------------------------------------------------- 场景判定
    task finish_with;
        input [8*4:1] result;
        input [8*160:1] detail;
        begin
            u_mon_rx.summary;
            u_mon_tx.summary;
            $display("[%t] SIM_RESULT: %0s %0s", $time, result, detail);
            $finish;
        end
    endtask

    integer hold_us;
    initial begin
        if (!$value$plusargs("HOLD_US=%d", hold_us)) hold_us = 30;
    end

    integer stable;
    initial begin
        wait (sys_rst_n === 1'b1);

        if (scenario == "observe") begin
            // 仅观察：等 RP 进入 L0 后再看 3us，然后输出统计
            wait (RP.pl_ltssm_state == 6'h16);
            $display("[%t] TB: observe scenario - RP reached L0, observing 3us", $time);
            #(3_000);
            finish_with("PASS", "observe done");
        end else begin
            // link_up：双方 LTSSM 都到 L0 并保持 2000 拍
            wait (RP.pl_ltssm_state == 6'h16 && ep_ltssm == 6'h16);
            $display("[%t] TB: both sides in L0, checking stability", $time);
            stable = 0;
            while (stable < 2000) begin
                @(posedge pclk);
                if (RP.pl_ltssm_state == 6'h16 && ep_ltssm == 6'h16) stable = stable + 1;
                else stable = 0;
            end
            // L0 稳定后再延长观察窗 (观察 RP DLL 行为/枚举流量)
            #(hold_us * 1000);
            if (RP.pl_ltssm_state == 6'h16 && ep_ltssm == 6'h16 &&
                u_mon_rx.stat_err == 0 && u_mon_tx.stat_err == 0)
                finish_with("PASS", "link_up stable + observation done");
            else
                finish_with("FAIL", "link_up lost or symbol errors in observation window");
        end
    end

    // --------------------------------------------------------------- 看门狗
    //     训练本身约需 70~100us (Polling.Active 至少 1024 个 TS1)，默认给 500us
    initial begin
        #(timeout_us * 1000);                      // us -> ns
        finish_with("FAIL", "timeout before scenario completed");
    end

    // --------------------------------------------------------------- 可选 VCD
    initial begin
        if ($test$plusargs("VCD")) begin
            $dumpfile("pipe_top.vcd");
            $dumpvars(0, u_dut);
            $dumpvars(0, u_phy);
        end
    end

endmodule
