# impl_only.tcl -- 复用已完成综合, 只重跑实现并出比特流/探针文件
set here [file normalize [file dirname [info script]]]
set work [file join $here work]
open_project [file join $work pcie_ep_a35t.xpr]
reset_run impl_1
launch_runs impl_1 -to_step write_bitstream -jobs 4
wait_on_run impl_1
set st [get_property STATUS [get_runs impl_1]]
puts "IMPL_STATUS: $st"
if {[string first "Complete" $st] < 0} { puts "PROJ_RESULT: FAIL impl ($st)"; exit 1 }
open_run impl_1
write_debug_probes -force [file join $work pcie_ep_top.ltx]
report_utilization -file [file join $work util_impl.rpt]
report_timing_summary -file [file join $work timing_impl.rpt]
set macff [llength [get_cells -hier -quiet -filter {PRIMITIVE_GROUP == FLOP_LATCH && NAME =~ *u_mac*}]]
puts "SMOKE_IMPL: mac_ff=$macff"
puts "PROJ_RESULT: PASS impl (bitstream + ltx)"
