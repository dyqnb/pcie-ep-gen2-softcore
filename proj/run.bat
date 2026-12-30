@echo off
rem make_proj.bat -- PCIe soft EP board project (synth/impl/bit)
rem usage: run.bat [synth|impl|bit]
setlocal
if "%XILINX_VIVADO%"=="" set XILINX_VIVADO=D:/FPGA/vivado2019.1/Vivado/2019.1
set HERE=%~dp0
"%XILINX_VIVADO%\bin\vivado.bat" -mode batch -source "%HERE%make_proj.tcl" -tclargs %1 -nolog -nojournal
