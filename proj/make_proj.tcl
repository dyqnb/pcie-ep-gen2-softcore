# -----------------------------------------------------------------------------
# make_proj.tcl -- PCIe 软核 EP 板级工程 (XC7A35T-FGG484-2, Gen1/Gen2)
# 用法: vivado -mode batch -source make_proj.tcl [-tclargs synth|impl|bit]
# 纯脚本, 工程输出到 ./work/
# -----------------------------------------------------------------------------
set STEP "impl"
if {$argc > 0} { set STEP [lindex $argv 0] }
set NODBG 0
if {$argc > 1 && [lindex $argv 1] eq "nodbg"} { set NODBG 1 }
puts "NODBG=$NODBG STEP=$STEP argc=$argc argv=$argv"

set here [file normalize [file dirname [info script]]]     ;# design_g2/proj
set root [file normalize [file join $here ..]]              ;# design_g2 根
# 工作目录可由环境变量 PCIE_WORK 覆盖 (避免与已打开的 GUI 工程抢占同一 runs 目录)
set work [expr {[info exists env(PCIE_WORK)] ? $env(PCIE_WORK) : [file join $here work]}]
file mkdir $work

# 器件为 -2 速度等级 (用户确认实际焊接 -2 芯片): DS181 GTP -2 上限 6.6Gb/s,
# Gen2 5GT/s 在 CPLL 3.2-6.6Gb/s 规格内
create_project -force pcie_ep_a35t $work -part xc7a35tfgg484-2

# ---- RTL 源 ----
set src [file join $root src]
set rtl [list \
    [file join $src common pcie_ep_params.vh] \
    [file join $src mac ts_gen.v] \
    [file join $src mac frame_enc.v] \
    [file join $src mac frame_dec.v] \
    [file join $src mac ts_chk.v] \
    [file join $src mac ltssm.v] \
    [file join $src mac pcie_ep_mac.v] \
    [file join $src dl dl_fc.v] \
    [file join $src dl dl_rx.v] \
    [file join $src dl dl_tx.v] \
    [file join $src dl dl_top.v] \
    [file join $src tl tl_cfg.v] \
    [file join $src tl tl_dma.v] \
    [file join $src tl tl_bar0.v] \
    [file join $src phy gt_glue.v] \
    [file join $src top pcie_ep_top.v]]
# Xilinx 原厂 PIPE wrapper 栈 (Gen2 切速由原厂 rate/reset/drp/sync FSM 完成)
foreach f [glob -directory [file join $root src phy xpipe] *.v] { lappend rtl $f }
add_files -fileset sources_1 $rtl
set_property include_dirs [list [file join $src common] [file join $src dl]] [current_fileset]
set_property top pcie_ep_top [current_fileset]

# ---- ILA IP (RTL 中例化 ila_link, 深度 4096, 8 探针) ----
# nodbg 变体: 跳过 ILA, RTL 由 DEBUG_ILA_OFF 宏裁剪 ila_link 实例 (STA 全绿目标)
# build_cfg.vh 总是生成: nodbg 定义 DEBUG_ILA_OFF (裁剪 ILA), 默认构建为空
set fh [open [file join $work build_cfg.vh] w]
if {$NODBG} { puts $fh "`define DEBUG_ILA_OFF" } else { puts $fh "// ILA enabled build" }
close $fh
set_property include_dirs [list [file join $src common] [file join $src dl] $work] [current_fileset]
if {!$NODBG && [llength [get_ips -quiet ila_link]] == 0} {
    create_ip -name ila -vendor xilinx.com -library ip -version 6.2 -module_name ila_link
}
# 8 探针: probe0=ltssm(6) 1=dbg_link(16) 2=rx(36) 3=tx(36) 4=gt(24) 5=dbg_stat(16) 6=TLP计数(40)
#         7=v1.4 链路故障 (32: rx_valid/rx_status/fault 标志)
if {!$NODBG} {
set_property -dict [list \
    CONFIG.C_NUM_OF_PROBES     {8} \
    CONFIG.C_PROBE0_WIDTH      {6} \
    CONFIG.C_PROBE1_WIDTH      {16} \
    CONFIG.C_PROBE2_WIDTH      {36} \
    CONFIG.C_PROBE3_WIDTH      {36} \
    CONFIG.C_PROBE4_WIDTH      {24} \
    CONFIG.C_PROBE5_WIDTH      {16} \
    CONFIG.C_PROBE6_WIDTH      {40} \
    CONFIG.C_PROBE7_WIDTH      {32} \
    CONFIG.C_DATA_DEPTH        {4096} \
    CONFIG.C_INPUT_PIPE_STAGES {1} \
] [get_ips ila_link]
if {!$NODBG} {
generate_target {instantiation_template synthesis} [get_files ila_link.xci]
}
puts "ILA IP: [get_property CONFIG.C_NUM_OF_PROBES [get_ips ila_link]] probes"
}
# 实现力度: 时序收敛 (布局/布线指令) — 目标 WNS >= -0.5ns
set_property STEPS.PLACE_DESIGN.ARGS.DIRECTIVE ExtraTimingOpt [get_runs impl_1]
set_property STEPS.PHYS_OPT_DESIGN.IS_ENABLED true [get_runs impl_1]
set_property STEPS.PHYS_OPT_DESIGN.ARGS.DIRECTIVE AggressiveExplore [get_runs impl_1]
set_property STEPS.ROUTE_DESIGN.ARGS.DIRECTIVE AggressiveExplore [get_runs impl_1]
# 布线后物理优化: 对 route 占比高的违例路径最有效
set_property STEPS.POST_ROUTE_PHYS_OPT_DESIGN.IS_ENABLED true [get_runs impl_1]
set_property STEPS.POST_ROUTE_PHYS_OPT_DESIGN.ARGS.DIRECTIVE AggressiveExplore [get_runs impl_1]

# ---- 约束 ----
add_files -fileset constrs_1 [file join $root constraints pcie_ep_a35t.xdc]

# ---- 只建工程不构建 (GUI 手动编译用) ----
if {$STEP eq "proj"} {
    puts "PROJ_RESULT: PASS setup (project created, no build)"
    exit 0
}

# ---- 运行 ----
if {$STEP eq "synth"} {
    launch_runs synth_1 -jobs 4
    wait_on_run synth_1
    set st [get_property STATUS [get_runs synth_1]]
    puts "==== synth: $st ===="
    if {[string first "Complete" $st] < 0} { puts "PROJ_RESULT: FAIL synth ($st)"; exit 1 }
    open_run synth_1 -name synth
    report_utilization -file [file join $work util_synth.rpt]
    # ---- 综合冒烟断言 (E17 防线): MAC 时钟/逻辑必须存在 -------------------
    set macff [llength [get_cells -hier -quiet -filter {PRIMITIVE_GROUP == FLOP_LATCH && NAME =~ *u_mac*}]]
    set tlff  [llength [get_cells -hier -quiet -filter {PRIMITIVE_GROUP == FLOP_LATCH && NAME =~ *u_tl*} ]]
    set totff [llength [get_cells -hier -filter {PRIMITIVE_GROUP == FLOP_LATCH}]]
    puts "SMOKE: total_ff=$totff mac_ff=$macff tl_ff=$tlff"
    if {$macff < 500 || $tlff < 500} {
        puts "PROJ_RESULT: FAIL smoke (MAC/TL 被常量折叠: mac_ff=$macff tl_ff=$tlff -- 检查综合日志 8-3848 'does not have driver')"
        exit 1
    }
    puts "PROJ_RESULT: PASS synth"
    exit 0
}

launch_runs synth_1 -jobs 4
wait_on_run synth_1
set st [get_property STATUS [get_runs synth_1]]
puts "==== synth: $st ===="
if {[string first "Complete" $st] < 0} { puts "PROJ_RESULT: FAIL synth ($st)"; exit 1 }

launch_runs impl_1 -to_step write_bitstream -jobs 4
wait_on_run impl_1
set st [get_property STATUS [get_runs impl_1]]
puts "==== impl: $st ===="
if {[string first "Complete" $st] < 0} { puts "PROJ_RESULT: FAIL impl ($st)"; exit 1 }

open_run impl_1
report_utilization -file [file join $work util_impl.rpt]
# ILA 探针文件 (硬件管理器抓取时需要)
write_debug_probes -force [file join $work pcie_ep_top.ltx]
set macff [llength [get_cells -hier -quiet -filter {PRIMITIVE_GROUP == FLOP_LATCH && NAME =~ *u_mac*}]]
puts "SMOKE_IMPL: mac_ff=$macff"
if {$macff < 500} {
    puts "PROJ_RESULT: FAIL smoke_impl (MAC 被优化删除: mac_ff=$macff)"
    exit 1
}
report_timing_summary -file [file join $work timing_impl.rpt]
set bit [glob -nocomplain [file join $work pcie_ep_a35t.runs impl_1 *.bit]]
puts "==== bit: $bit ===="
puts "PROJ_RESULT: PASS impl (bitstream done)"
