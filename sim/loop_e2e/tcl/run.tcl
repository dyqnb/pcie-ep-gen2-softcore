# -----------------------------------------------------------------------------
# run.tcl -- loop_e2e: tl_dma + top loop buffer end-to-end (1024B / 4096B)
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
set here   [file normalize [file dirname [info script]]]
set eqdir  [file normalize [file join $here ..]]
set srtdir [file normalize [file join $eqdir .. .. src]]
set tbdir  [file join $eqdir tb]
set wdir   [file join $eqdir tmp]
file mkdir $wdir
cd $wdir

emit "==== loop_e2e: start ===="

set rtl_files [list \
    [file join $srtdir tl tl_dma.v] \
    [file join $srtdir tl tl_cfg.v] \
    [file join $tbdir tb_loop_e2e.v]]
set flist [join $rtl_files " "]
set idirs "-i [file join $srtdir common] -i [file join $srtdir tl]"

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
puts $::CH "\"[file join $bindir xelab]\" -debug typical xil_defaultlib.tb_loop_e2e -s tb_eq"
close $::CH; set ::CH {}
emit "==== elaborate ===="
if {[catch {exec cmd /c [file join $wdir _run_elab.bat] >& [file join $wdir xelab.log]} e]} {
    emit "SIM_RESULT: FAIL xelab error: $e"; return
}
set ::CH [open [file join $wdir _run_sim.bat] w]
puts $::CH "@echo off"
puts $::CH "cd /d [file nativename $wdir]"
puts $::CH "\"[file join $bindir xsim]\" tb_eq -runall"
close $::CH; set ::CH {}
emit "==== simulate ===="
if {[catch {exec cmd /c [file join $wdir _run_sim.bat] > [file join $wdir simulate.log] 2>&1} e]} {
    emit "SIM_RESULT: FAIL xsim error: $e"; return
}
set log [open [file join $wdir simulate.log] r]
set data [read $log]; close $log
foreach line [split $data \n] {
    if {[string first "SIM_RESULT" $line] >= 0 || [string first "tb_loop_e2e:" $line] >= 0} {
        emit $line
    }
}