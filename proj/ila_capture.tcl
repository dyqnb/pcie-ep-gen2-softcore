# -----------------------------------------------------------------------------
# ila_capture.tcl -- 下载 ILA 比特流, 设触发, 抓取波形并导出
# 用法: vivado -mode batch -source ila_capture.tcl [-tclargs <hw_server_url> [<impl_dir>]]
#   <hw_server_url> 省略则连本机 localhost:3121
#   <impl_dir>      bit/ltx 所在目录, 省略则用 work/pcie_ep_a35t.runs/impl_1
#   远程用法示例: -tclargs <hw_server_host>:3121
#   独立工作目录构建 (work_v2) 示例:
#     -tclargs localhost:3121 <impl_dir>
# 需要: 带 Hardware Manager 的 Vivado (Lab Edition 即可)
# 产物: work/dbg/ila_capture.csv / ila_capture.vcd
#
# 触发策略: ltssm_state != 0 (离开 Detect.Quiet, 说明训练启动)
#           如需抓 L0 进入瞬间, 把 -trigger 改成带 @ltssm==0x16 的表达式
# -----------------------------------------------------------------------------
set here [file normalize [file dirname [info script]]]
set out  [file join $here work pcie_ep_a35t.runs impl_1]
set url  "localhost:3121"
if {$argc > 0} { set url [lindex $argv 0] }
if {$argc > 1} { set out [lindex $argv 1] }

set bit [file join $out pcie_ep_top.bit]
set ltx [file join $out pcie_ep_top.ltx]
foreach f [list $bit $ltx] {
    if {![file exists $f]} { puts "ILA_RESULT: FAIL missing $f"; exit 1 }
}

open_hw_manager
catch { disconnect_hw_server }
connect_hw_server -url $url
puts "SERVERS: [get_hw_servers]"
open_hw_target
set dev [lindex [get_hw_devices] 0]
current_hw_device $dev
refresh_hw_device -update_hw_probes false $dev
puts "DEVICE: $dev  PART=[get_property PART $dev]"

set_property PROGRAM.FILE         $bit $dev
set_property PROBES.FILE          $ltx $dev
set_property FULL_PROBES.FILE     $ltx $dev
program_hw_devices $dev
refresh_hw_device -update_hw_probes false $dev

set ila [lindex [get_hw_ilas -of_objects $dev] 0]
if {$ila eq ""} { puts "ILA_RESULT: FAIL no ILA core found"; exit 1 }
puts "ILA: $ila"

# 触发: probe0 = dbg_ltssm (6bit), 触发条件 != 0 (离开 Detect.Quiet)
set probes [get_hw_probes -of_objects $ila]
puts "PROBES: [llength $probes]"
foreach c $probes { puts "  $c width=[get_property WIDTH $c]" }
set p0 [lindex $probes 0]
if {$argc > 2} {
    set trg [lindex $argv 2]
    set_property TRIGGER_COMPARE_VALUE $trg $p0
    puts "TRIGGER on [get_property NAME $p0] : $trg"
} else {
    set_property TRIGGER_COMPARE_VALUE neq_6'h00 $p0
    puts "TRIGGER on [get_property NAME $p0] : neq 0"
}
set_property CONTROL.TRIGGER_POSITION 2048 $ila
run_hw_ila $ila
set to 30
while {[get_property CONTROL.CAPTURE_STATUS $ila] neq "Full" && $to > 0} {
    after 1000
    incr to -1
}
puts "CAPTURE_STATUS: [get_property CONTROL.CAPTURE_STATUS $ila]"

upload_hw_ila_data $ila
set data [lindex [get_hw_ila_datas -of_objects $ila] 0]
set csv [file join $out ila_capture.csv]
set vcd [file join $out ila_capture.vcd]
write_hw_ila_data -force -csv_file $csv $data
write_hw_ila_data -force -vcd_file $vcd $data
puts "ILA_RESULT: PASS csv=$csv vcd=$vcd"
close_hw_manager
