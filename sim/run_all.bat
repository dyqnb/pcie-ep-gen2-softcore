@echo off
setlocal
rem PCIe EP simulation regression. Usage: run_all.bat [quick]
set "HERE=%~dp0"
set "Q=0"
if /I "%1"=="quick" set "Q=1"
set FAILS=0

call :run "fd_eq"        "+N=50000 +RAW=30 +SEED=1"
call :run "dl_eq"        "+N=6000 +SEED=1 +SKP=20 +REC=0 +EXOTIC=0"
call :run "dl_test"      ""
call :run "dl_test"      "+TEST_REC"
call :run "dl_big"       ""
call :run "dl_tx_big"    ""
call :run "dl_tx_burst"  ""
call :run "dl_fc"        ""
call :run "dl_fc_credit" ""
call :run "tl_dma"       ""
call :run "tl_cfg"       ""
call :run "loop_e2e"     ""
call :run "pipe_top"     ""
if "%Q%"=="0" call :run "gt_top" "+SCENARIO=speed_change"

echo ============================================================
if "%FAILS%"=="0" (echo REGRESSION: PASS) else (echo REGRESSION: FAIL)
echo ============================================================
exit /b %FAILS%

:run
echo ============================================================
echo [%~1] %~2
echo ============================================================
call "%HERE%%~1\run.bat" %~2
set "LOG=%HERE%%~1\tmp\simulate.log"
if not exist "%LOG%" set "LOG=%HERE%%~1\tmp\xsim\simulate.log"
if not exist "%LOG%" (
  echo   %~1: NO LOG
  set FAILS=1
  goto :eof
)
findstr /C:"SIM_RESULT: PASS" "%LOG%" >nul
if errorlevel 1 (echo   %~1: FAIL & set FAILS=1) else (echo   %~1: PASS)
goto :eof