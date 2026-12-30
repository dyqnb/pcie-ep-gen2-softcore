# -----------------------------------------------------------------------------
# report.tcl -- 打开已实现的工程, 生成分析报告 (不做任何优化/改动)
# 用法: vivado -mode batch -source report.tcl
# 输出: work/rpt/ 下 tim*_impl.rpt / util_impl.rpt / clock_util.rpt / drc_impl.rpt
# -----------------------------------------------------------------------------
set here [file normalize [file dirname [info script]]]
set work [file join $here work]
set out  [file join $work rpt]
file mkdir $out

open_project [file join $work pcie_ep_a35t.xpr]
open_run impl_1

puts "==== [1/6] 设计状态 ===="
puts "STATUS impl_1 : [get_property STATUS [get_runs impl_1]]"
puts "STATUS synth_1: [get_property STATUS [get_runs synth_1]]"
puts "PART          : [get_property PART [current_design]]"
puts "BIT           : [glob -nocomplain [file join $work pcie_ep_a35t.runs impl_1 *.bit]]"

puts "==== [2/6] 规模/层级 sanity (E17 防线的运行时复核) ===="
foreach m {u_mac u_mac/u_ltssm u_mac/u_enc u_mac/u_dec u_mac/u_dl_rx u_mac/u_dl_tx u_mac/u_fc u_tl u_bar0 u_phy u_phy/u_pipe} {
    set ff [llength [get_cells -hier -quiet -filter "PRIMITIVE_GROUP == FLOP_LATCH && NAME =~ *$m/*"]]
    puts [format "  %-18s FF=%d" $m $ff]
}
puts "  TOTAL_FF=[llength [get_cells -hier -filter {PRIMITIVE_GROUP == FLOP_LATCH}]]"
puts "  TOTAL_LUT=[llength [get_cells -hier -filter {PRIMITIVE_GROUP == LUT}]]"

puts "==== [3/6] 时序汇总 ===="
report_timing_summary -file [file join $out timing_summary_impl.rpt] \
    -max_paths 10 -report_unconstrained -warn_on_violation
report_timing -sort_by group -max_paths 20 -path_type summary \
    -file [file join $out timing_paths_impl.rpt]

set wns [get_property STATS.WNS [get_runs impl_1]]
set tns [get_property STATS.TNS [get_runs impl_1]]
set whs [get_property STATS.WHS [get_runs impl_1]]
set ths [get_property STATS.THS [get_runs impl_1]]
set wpl [get_property STATS.WPWS [get_runs impl_1]]
puts "  WNS=$wns  TNS=$tns  WHS=$whs  THS=$ths  WPWS=$wpl"

puts "==== [4/6] 时钟 ===="
report_clock_utilization -file [file join $out clock_util.rpt]
foreach c [get_clocks -quiet] {
    puts [format "  %-16s period=%-8s" [get_property NAME $c] [get_property PERIOD $c]]
}

puts "==== [5/6] 资源 ===="
report_utilization -file [file join $out util_impl.rpt]
report_utilization -hierarchical -file [file join $out util_hier_impl.rpt]

puts "==== [6/6] DRC / 高扇出 ===="
report_drc -file [file join $out drc_impl.rpt]
report_high_fanout_nets -file [file join $out hfn.rpt] -max_nets 20

puts "REPORT_DONE out=$out"
