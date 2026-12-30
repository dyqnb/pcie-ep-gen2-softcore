# -----------------------------------------------------------------------------
# run.tcl -- fd_eq: frame_dec 新 (流水/并行) vs 旧 (串行) 随机逐拍对拍
# -----------------------------------------------------------------------------
set ::CH {}
proc emit {s} {
    puts $s
    if {$::CH ne ""} { puts $::CH $s }
}
if {[info exists env(XILINX_VIVADO)]} {
    set VIVADO $env(XILINX_VIVADO)
} else {
    set VIVADO "D:/FPGA/vivado2019.1/Vivado/2019.1"
}
set bindir [file join $VIVADO bin]
set here [file normalize [file dirname [info script]]]
set eqdir  [file normalize [file join $here ..]]
set srtdir [file normalize [file join $eqdir .. .. src]]
set tbdir  [file join $eqdir tb]
set wdir   [file join $eqdir tmp]
file mkdir $wdir
cd $wdir

# plusarg 重组 (cmd.exe 在 '=' 处切分: "+N" "=" "50000" 或 "+N" "=50000")
set plus {}
set raw $argv
set i 0
while {$i < [llength $raw]} {
    set a [lindex $raw $i]
    if {[string index $a 0] eq "+"} {
        set name [string trimleft $a "+"]
        set val ""
        while {$i + 1 < [llength $raw] && [string index [lindex $raw [expr {$i + 1}]] 0] ne "+"} {
            append val [string trimleft [lindex $raw [expr {$i + 1}]] "="]
            set i [expr {$i + 1}]
        }
        if {$val ne ""} { lappend plus "+$name=$val" } else { lappend plus "+$name" }
    }
    set i [expr {$i + 1}]
}
emit "==== fd_eq: args = $plus ===="

set rtl_files [list \
    [file join $tbdir ref frame_dec_seq.v] \
    [file join $srtdir mac frame_dec.v] \
    [file join $tbdir tb_fd_eq.v]]
set flist [join $rtl_files " "]
set idirs "-i [file join $srtdir common] -i [file join $srtdir mac]"

set ::CH [open [file join $wdir _run_compile.bat] w]
puts $::CH "@echo off"
puts $::CH "\"[file join $bindir xvlog]\" -work xil_defaultlib $idirs $flist"
close $::CH; set ::CH {}
emit "==== compile ===="
if {[catch {exec cmd /c [file join $wdir _run_compile.bat] >& [file join $wdir xvlog.log]} e]} {
    emit "SIM_RESULT: FAIL xvlog error: $e"; return
}
set ::CH [open [file join $wdir _run_elab.bat] w]
puts $::CH "@echo off"
puts $::CH "\"[file join $bindir xelab]\" -debug typical xil_defaultlib.tb_fd_eq -s tb_eq"
close $::CH; set ::CH {}
emit "==== elaborate ===="
if {[catch {exec cmd /c [file join $wdir _run_elab.bat] >& [file join $wdir xelab.log]} e]} {
    emit "SIM_RESULT: FAIL xelab error: $e"; return
}
# 值必须加引号: cmd 批处理行里未加引号的 NAME=VALUE 会被 xsim 在 '=' 处切错
set sargs ""
foreach p $plus {
    append sargs " -testplusarg \"[string trimleft $p "+"]\""
}
set ::CH [open [file join $wdir _run_sim.bat] w]
puts $::CH "@echo off"
puts $::CH "cd /d [file nativename $wdir]"
puts $::CH "\"[file join $bindir xsim]\" tb_eq -runall $sargs"
close $::CH; set ::CH {}
emit "==== simulate ===="
if {[catch {exec cmd /c [file join $wdir _run_sim.bat] > [file join $wdir simulate.log] 2>&1} e]} {
    emit "SIM_RESULT: FAIL xsim error: $e"; return
}
set log [open [file join $wdir simulate.log] r]
set data [read $log]; close $log
foreach line [split $data \n] {
    if {[string first "SIM_RESULT" $line] >= 0 || [string first "tb_fd_eq:" $line] >= 0 || [string first "MISMATCH" $line] >= 0 || [string first "   new:" $line] >= 0 || [string first "   ref:" $line] >= 0 || [string first "   dbg:" $line] >= 0} {
        emit $line
    }
}
