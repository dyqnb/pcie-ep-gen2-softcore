# -----------------------------------------------------------------------------
# hw_program.tcl -- JTAG: 连接 hw_server, 报告设备, 下载比特流
# 用法: vivado -mode batch -source hw_program.tcl [-tclargs <bit文件>]
# -----------------------------------------------------------------------------
set here [file normalize [file dirname [info script]]]
set bit [file join $here work pcie_ep_a35t.runs impl_1 pcie_ep_top.bit]
if {$argc > 0} { set bit [lindex $argv 0] }

puts "==== [1] 打开硬件管理器 ===="
open_hw_manager
catch { disconnect_hw_server }
connect_hw_server -url localhost:3121
puts "  server: [get_property URL [current_hw_server]]"

puts "==== [2] 目标/设备 ===="
open_hw_target
set devs [get_hw_devices]
puts "  devices: $devs"
if {[llength $devs] == 0} {
    puts "HW_RESULT: FAIL no hw device (检查 JTAG 连接/驱动)"
    exit 1
}
set dev [lindex $devs 0]
current_hw_device $dev
refresh_hw_device -update_hw_probes false $dev
puts "  PART    = [get_property PART $dev]"
puts "  IDCODE  = [get_property IDCODE $dev]"
puts "  PROGRAM = [get_property PROGRAM.IS_PROGRAMMED $dev]"

puts "==== [3] 下载比特流 ===="
puts "  bit: $bit"
if {![file exists $bit]} { puts "HW_RESULT: FAIL bit not found"; exit 1 }
set_property PROGRAM.FILE $bit $dev
program_hw_devices $dev
refresh_hw_device -update_hw_probes false $dev
puts "  PROGRAM after = [get_property PROGRAM.IS_PROGRAMMED $dev]"

puts "==== [4] 探针 ===="
puts "  probes: [get_hw_probes -quiet]"

puts "HW_RESULT: PASS programmed $dev"
