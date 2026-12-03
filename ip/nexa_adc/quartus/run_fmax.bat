@echo off
rem =============================================================================
rem  NEXA-SoC | run_fmax.bat | block-level Quartus run of nexa_apb_adc (Windows)
rem  Usage:   run_fmax.bat [tag] ["NAME=VALUE" ...]
rem  Examples:
rem     run_fmax.bat base
rem     run_fmax.bat pipe "RES_PIPE=1"
rem     run_fmax.bat big  "NUM_CH=8" "RES=16" "OVS_MAX=3" "RES_PIPE=1"
rem  NOTE: put every NAME=VALUE in double quotes (cmd treats '=' as a separator).
rem  Quartus location: set QUARTUS_BIN if it is not C:\altera_lite\25.1std\quartus\bin64
rem  Results are copied to results\<tag>.sta.summary / .fit.summary / .sta.rpt
rem =============================================================================
setlocal
if "%QUARTUS_BIN%"=="" set "QUARTUS_BIN=C:\altera_lite\25.1std\quartus\bin64"
if not exist "%QUARTUS_BIN%\quartus_sh.exe" (
    echo quartus_sh.exe not found in "%QUARTUS_BIN%"
    echo Set QUARTUS_BIN to your Quartus bin64 folder, then run again.
    pause
    exit /b 1
)
cd /d "%~dp0"

set "TAG=%~1"
if "%TAG%"=="" set "TAG=base"
shift

set ARGS=
:loop
if "%~1"=="" goto run
set ARGS=%ARGS% %1
shift
goto loop

:run
echo Running Quartus for tag "%TAG%"  parameters:%ARGS%
"%QUARTUS_BIN%\quartus_sh.exe" -t nexa_adc_fmax.tcl %ARGS%
if errorlevel 1 (
    echo.
    echo Quartus run FAILED - see the messages above.
    pause
    exit /b 1
)
if not exist output_files\nexa_adc_fmax.sta.summary (
    echo.
    echo Reports not found in output_files\ . Look for nexa_adc_fmax.sta.summary in this folder.
    pause
    exit /b 1
)
if not exist results mkdir results
copy /y output_files\nexa_adc_fmax.sta.summary results\%TAG%.sta.summary >nul
copy /y output_files\nexa_adc_fmax.fit.summary results\%TAG%.fit.summary >nul
copy /y output_files\nexa_adc_fmax.sta.rpt     results\%TAG%.sta.rpt     >nul
if exist output_files\worst_paths.rpt copy /y output_files\worst_paths.rpt results\%TAG%.worst_paths.rpt >nul
echo.
echo Done. Results saved in quartus\results\%TAG%.*
echo Quick look:   type results\%TAG%.sta.summary
echo Fmax lines:   findstr /i /c:"Fmax" results\%TAG%.sta.rpt
pause
