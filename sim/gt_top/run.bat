@echo off
setlocal
rem Vivado 2019.1 XSim runner (uses xtclsh bundled with Vivado, no external tclsh needed)
set "VIVADO=%XILINX_VIVADO%"
if "%VIVADO%"=="" set "VIVADO=D:\FPGA\vivado2019.1\Vivado\2019.1"
set "XILINX_VIVADO=%VIVADO%"
if not exist "%~dp0tmp" mkdir "%~dp0tmp"
cd /d "%~dp0"
"%VIVADO%\bin\xtclsh" tcl\run.tcl %*
endlocal