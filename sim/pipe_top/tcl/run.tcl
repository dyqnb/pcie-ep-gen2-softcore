#-----------------------------------------------------------------------------
# run.tcl -- pipe_top 仿真入口 (纯脚本，无 Vivado 工程依赖)
#
# 用法：
#   vivado -mode batch -source tcl/run.tcl [-tclargs <选项>]
#     -stub            用环回桩代替真实 MAC (平台联调/观察 RP 行为时使用)
#     +TESTNAME=<s>    usrapp 用例名，默认 noop
#     +SCENARIO=<s>    场景：observe | link_up (默认)
#     +TIMEOUT_US=<n>  看门狗
#     +VCD             导出 DUT 侧 VCD 到 tmp/xsim/pipe_top.vcd
#
# 结果：日志 tmp/simulate.log 中的 "SIM_RESULT: PASS|FAIL ..." 行，
#       进程退出码 0 = PASS，1 = FAIL。
#-----------------------------------------------------------------------------

set here [file dirname [file normalize [info script]]]
set sim  [file normalize [file join $here ..]]
set root [file normalize [file join $sim .. ..]]
set tb   [file join $sim tb]
set ref  [file join $tb ref]
set src  [file join $root src]
set tmp  [file join $sim tmp]
set wdir [file join $tmp xsim]

file mkdir $tmp
file mkdir $wdir
# pcie_ep_top 顶部 include build_cfg.vh (构建变体宏): 仿真按带 ILA 处理
set fh [open [file join $wdir build_cfg.vh] w]
puts  $fh "// ILA enabled build (sim)"
close $fh

# ---- 参数 ----
puts "ARGV_RAW: [concat $argv]"
# 注意：cmd.exe 把 "+" plusarg 里的 "=" 当作参数分隔符，到达这里的 argv 中
# "+SCENARIO=observe" 已被拆成 "+SCENARIO" "observe" 两个元素，下面把它们拼回去。
set use_stub 0
    set use_resp 0
    set use_rtl 0
set plus {}
for {set i 0} {$i < [llength $argv]} {incr i} {
    set a [lindex $argv $i]
    if {$a eq "-stub"} { set use_stub 1; continue }
    if {$a eq "-resp"} { set use_resp 1; continue }
    if {$a eq "-rtl"} { set use_rtl 1; continue }
    if {[string index $a 0] eq "+" && [string first "=" $a] < 0 &&
        $i + 1 < [llength $argv] && [string index [lindex $argv [expr {$i+1}]] 0] ne "+"} {
        incr i
        set a "$a=[lindex $argv $i]"
    }
    lappend plus $a
}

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
    $tb/tb_sym_mon.v \
    $tb/pipe_phy_model.v \
    $tb/tb_pipe_top.v]
if {$use_stub} { lappend tb_files $tb/ep_stub_loopback.v }
if {$use_resp} { lappend tb_files $tb/ep_resp_stub.v }
# RTL 文件已在 rtl_files 的 glob 中, 此处不重复添加 (xvlog 对重复文件参数会挂起)

# Xilinx 仿真标准要求：glbl 作为第二个顶层 (unisims 原语引用 glbl.GSR 等)
set glbl_v [file join $::env(XILINX_VIVADO) data verilog src glbl.v]

set incdirs [list -i $src/common -i $ref -i $tb -i $wdir]
if {$use_rtl}  { lappend incdirs -d EP_RTL }
if {$use_resp} { lappend incdirs -d EP_RESP }
if {$use_stub} { lappend incdirs -d EP_STUB }

cd $wdir
set ::sim_wdir $wdir

puts "==== pipe_top: compile ===="
if {[catch {
    sim_tool xvlog [list -work xil_defaultlib -log xvlog.log {*}$incdirs {*}$rtl_files {*}$ref_files {*}$tb_files $glbl_v]
} msg]} {
    puts "SIM_RESULT: FAIL xvlog error: $msg"
    exit 1
}

puts "==== pipe_top: elaborate ===="
if {[catch {
    # RP 模型的核心例化了 7 系列 PCIe 硬核行为模型 PCIE_2_1 (unisims + secureip 加密模型)
    sim_tool xelab [list --debug typical -L unisims_ver -L unimacro_ver -L secureip \
                        xil_defaultlib.board xil_defaultlib.glbl -snapshot pipe_top -log xelab.log]
} msg]} {
    puts "SIM_RESULT: FAIL xelab error: $msg"
    exit 1
}

puts "==== pipe_top: simulate ===="
# xsim 的 --testplusarg 会自动补 "+" 前缀，这里传 "NAME=VALUE" 形式
# TESTNAME 缺省为 noop: 不带参数时 Xilinx usrapp 会跑 pio_writeReadBack_test0
# 并在用例不存在时 $finish (time 0)
set has_test 0
foreach p $plus { if {[string first "TESTNAME" $p] == 0} { set has_test 1 } }
if {!$has_test} { lappend plus "TESTNAME=noop" }
set sim_args {}
foreach p $plus { lappend sim_args --testplusarg [string trimleft $p "+"] }
if {[catch {
    sim_tool xsim [list pipe_top -runall {*}$sim_args -log simulate.log]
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
puts "==== pipe_top: $result ===="
puts "SIM_RESULT: $result $detail"
exit [expr {$result eq "PASS" ? 0 : 1}]
