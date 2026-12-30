#-----------------------------------------------------------------------------
# run.tcl -- gt_top 仿真入口 (纯脚本，无 Vivado 工程依赖)
#
# 与 pipe_top 的区别: DUT 是完整板级顶层 pcie_ep_top (含 tl_cfg/tl_bar0),
# RP 模型走非 EXT 模式 (自带 GT 栈), EP 侧为 gt_glue 真 GTPE2 (Gen2)
# 覆盖 8b10b/加扰/弹性缓冲/receiver detect 等真实物理层行为。
#
# 用法：
#   vivado -mode batch -source tcl/run.tcl [-tclargs <选项>]
#     +TESTNAME=<s>    usrapp 用例名，默认 noop
#     +SCENARIO=<s>    场景：observe | link_up (默认)
#     +TIMEOUT_US=<n>  看门狗 (默认 1000)
#     +VCD             导出 VCD 到 tmp/xsim/
#
# 结果：日志 tmp/simulate.log 中的 "SIM_RESULT: PASS|FAIL ..." 行，
#       进程退出码 0 = PASS，1 = FAIL。
#-----------------------------------------------------------------------------

set here [file dirname [file normalize [info script]]]
set sim  [file normalize [file join $here ..]]
set root [file normalize [file join $sim .. ..]]
set tb   [file join $sim tb]
set ptop [file normalize [file join $sim .. pipe_top]]
set ref  [file join $ptop tb ref]
set src  [file join $root src]
set tmp  [file join $sim tmp]
set wdir [file join $tmp xsim]

file mkdir $tmp
file mkdir $wdir
# pcie_ep_top 顶部 include build_cfg.vh (构建变体宏): 仿真按带 ILA 处理 (stub 顶替)
set fh [open [file join $wdir build_cfg.vh] w]
puts  $fh "// ILA enabled build (sim: ila_link_stub)"
close $fh

# ---- 参数 ----
puts "ARGV_RAW: [concat $argv]"
set plus {}
for {set i 0} {$i < [llength $argv]} {incr i} {
    set a [lindex $argv $i]
    if {[string index $a 0] eq "+" && [string first "=" $a] < 0 &&
        $i + 1 < [llength $argv] && [string index [lindex $argv [expr {$i+1}]] 0] ne "+"} {
        incr i
        set a "$a=[lindex $argv $i]"
    }
    lappend plus $a
}
puts "PLUS_PARSED: $plus"

# ---- 调用 Vivado 自带仿真器 ----
# batch 模式下 xvlog/xelab/xsim 不是 Tcl 命令，须经 exec 调用其 .bat 包装。
# 但 Tcl 的 exec 在 Windows 上把参数中的引号转义成 \"，而 cmd.exe 不认这种转义，
# 导致 plusarg ("NAME=VALUE") 里的 "=" 被当作分隔符拆开。
# 解决：把完整命令行(含引号)写进一个中间批处理文件，再无参数地执行它。
set sim_wdir {}

proc sim_quote {args} {
    set out {}
    foreach a $args {
        if {[regexp {[ ="]} $a]} { lappend out "\"$a\"" } else { lappend out $a }
    }
    return [join $out " "]
}

proc sim_tool {tool cmdargs} {
    global env
    set bat [file join $::env(XILINX_VIVADO) bin "$tool.bat"]
    set sh  [file join $::sim_wdir "_run_$tool.bat"]
    set fh [open $sh w]
    puts  $fh "@echo off"
    puts  $fh "call \"$bat\" [sim_quote {*}$cmdargs]"
    close $fh
    if {[catch {exec $sh 2>@1} out]} {
        set code -1
        if {[lindex $::errorCode 0] eq "CHILDSTATUS"} { set code [lindex $::errorCode 2] }
        puts $out
        if {$code != 0} { error "$tool failed (exit code $code)" }
    } else {
        puts $out
    }
}

# ---- 源文件 ----
set rtl_files [lsort [glob -nocomplain -directory $src -types f *.v */*.v]]
# Xilinx 原厂 PIPE wrapper 栈 (src/phy/xpipe)
foreach f [glob -directory [file join $src phy xpipe] *.v] { lappend rtl_files $f }
puts "DBG_PATHS: root=$root src=$src rtl=[llength $rtl_files]"
set ref_files [list \
    $ref/sys_clk_gen.v \
    $ref/pcie_axi_trn_bridge.v \
    $ref/pcie_2_1_rport_7x.v \
    $ref/xilinx_pcie_2_1_rport_7x.v \
    $ref/pci_exp_usrapp_cfg.v \
    $ref/pci_exp_usrapp_com.v \
    $ref/pci_exp_usrapp_rx.v \
    $ref/pci_exp_usrapp_tx.v \
    $ref/pci_exp_usrapp_pl.v]
set tb_files [list \
    [file join $ptop tb tb_sym_mon.v] \
    $tb/ila_link_stub.v \
    $tb/tb_gt_top.v]

# Xilinx 仿真标准要求：glbl 作为第二个顶层 (unisims 原语引用 glbl.GSR 等)
set glbl_v [file join $::env(XILINX_VIVADO) data verilog src glbl.v]

set incdirs [list -i $src/common -i $ref -i $tb -i [file join $ptop tb] -i $wdir]

cd $wdir
set ::sim_wdir $wdir

puts "==== gt_top: compile ===="
if {[catch {
    sim_tool xvlog [list -work xil_defaultlib -log xvlog.log {*}$incdirs {*}$rtl_files {*}$ref_files {*}$tb_files $glbl_v]
} msg]} {
    puts "SIM_RESULT: FAIL xvlog error: $msg"
    exit 1
}

puts "==== gt_top: elaborate ===="
if {[catch {
    # GT 全栈: 两侧 GTPE2 走 secureip 加密行为模型 (unisims/secureip 库)
    sim_tool xelab [list --debug typical -L unisims_ver -L unimacro_ver -L secureip \
                        xil_defaultlib.board xil_defaultlib.glbl -snapshot gt_top -log xelab.log]
} msg]} {
    puts "SIM_RESULT: FAIL xelab error: $msg"
    exit 1
}

puts "==== gt_top: simulate ===="
# TESTNAME 缺省为 noop: 不带参数时 Xilinx usrapp 会跑 pio_writeReadBack_test0
# 并在用例不存在时 $finish (time 0)
set has_test 0
foreach p $plus { if {[string first "TESTNAME" $p] == 0} { set has_test 1 } }
if {!$has_test} { lappend plus "TESTNAME=noop" }
set sim_args {}
foreach p $plus { lappend sim_args --testplusarg [string trimleft $p "+"] }
puts "SIM_ARGS: $sim_args"
if {[catch {
    sim_tool xsim [list gt_top -runall {*}$sim_args -log simulate.log]
} msg]} {
    puts "SIM_RESULT: FAIL xsim error: $msg"
    exit 1
}

# ---- 判定 ----
set result "FAIL"
set detail "no SIM_RESULT line in simulate.log"
set logf [file join $wdir simulate.log]
if {[file exists $logf]} {
    set fh [open $logf r]
    set log [read $fh]
    close $fh
    foreach line [split $log "\n"] {
        if {[regexp {SIM_RESULT: (PASS|FAIL)\s*(.*)$} $line -> r d]} {
            set result $r
            set detail $d
        }
    }
}
puts "==== gt_top: $result ===="
puts "SIM_RESULT: $result $detail"
exit [expr {$result eq "PASS" ? 0 : 1}]
