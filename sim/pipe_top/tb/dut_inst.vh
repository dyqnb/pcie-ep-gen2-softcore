    // dut_inst.vh -- 默认分支 DUT: pcie_ep_mac (SCRAM_EN=1) 对 Xilinx RP
    // 经 pipe_phy_model 行为 PIPE 互通 (与 `ifdef EP_RTL 分支同构)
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
        .dl_active(dl_act),
        .rx_tlp_vld(), .rx_tlp_seq(), .rx_tlp_hdr(), .rx_tlp_dw(),
        .tl_ld_vld(1'b0), .tl_ld_hdr(96'h0), .tl_ld_data(128'h0), .tl_ld_ndw(6'd0), .tl_pl_vld(1'b0), .tl_pl_data(8'd0),
        .tl_ld_rdy()
    );
