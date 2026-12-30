# -----------------------------------------------------------------------------
# hw_program_ve.tcl -- Vivado 2019.1 旧 HW API 下载 bit + ltx (ILA 探针)
# 用法: vivado -mode batch -source hw_program_ve.tcl -tclargs <impl_dir>
# -----------------------------------------------------------------------------
set here [file normalize [file dirname [info script]]]
set dir  [file join $here work_v25b pcie_ep_a35t.runs impl_1]
if {$argc > 0} { set dir [lindex $argv 0] }
set bit [file join $dir pcie_ep_top.bit]
set ltx [file join $dir pcie_ep_top.ltx]
foreach f [list $bit $ltx] {
    if {![file exists $f]} { puts "HW_RESULT: FAIL missing $f"; exit 1 }
}

open_hw
connect_hw_server -url localhost:3121
open_hw_target
set dev [lindex [get_hw_devices] 0]
current_hw_device $dev
refresh_hw_device -update_hw_probes false $dev
puts "DEVICE: $dev PART=[get_property PART $dev] IDCODE=[get_property IDCODE $dev]"
puts "  bit: $bit"
set_property PROGRAM.FILE      $bit $dev
set_property PROBES.FILE       $ltx $dev
set_property FULL_PROBES.FILE  $ltx $dev
program_hw_devices $dev
refresh_hw_device -update_hw_probes true $dev
puts "  PROGRAM done (old API: no IS_PROGRAMMED property)"
puts "  ILA probes: [llength [get_hw_probes -quiet]]"
puts "HW_RESULT: PASS programmed"
close_hw
