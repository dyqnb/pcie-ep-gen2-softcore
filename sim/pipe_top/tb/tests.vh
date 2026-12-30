//-----------------------------------------------------------------------------
// tests.vh -- usrapp 测试用例 (软核自有的用例集)
//
// 本文件被 Xilinx pci_exp_usrapp_tx.v 的 initial 块 include 在
//     if (testname == "dummy_test") begin ... end
// 之后，因此每一项必须以 "else if (testname == ...)" 开头。
// 通过 +TESTNAME=<name> 选择用例。
//
// PHY/MAC 层的场景 (训练、SKP、Recovery 等) 由 tb_pipe_top.v 的 +SCENARIO 驱动，
// 这里只放需要 RC 侧发起 TLP 的事务层用例。
//-----------------------------------------------------------------------------

    // noop: RC 侧不发任何 TLP，流程控制权交给 TB 的 +SCENARIO
    else if (testname == "noop")
    begin
      board.RP.tx_usrapp.TSK_SIMULATION_TIMEOUT(32'hFFFF_FFFF);
      $display("[%t] : usrapp test 'noop': RC side idle, TB scenario drives the run", $realtime);
    end
