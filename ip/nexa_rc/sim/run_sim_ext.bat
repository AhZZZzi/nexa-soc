@echo off
rem NEXA-SoC | extended RC testbench in the QuestaSim console (Windows).
rem Usage: run_sim_ext.bat      (from anywhere; set QUESTA_BIN if Questa is installed elsewhere)
cd /d "%~dp0"
if "%QUESTA_BIN%"=="" set QUESTA_BIN=C:\altera_lite\25.1std\questa_fse\win64
"%QUESTA_BIN%\vsim.exe" -c -do "do run_sim_ext.do; quit -f" | findstr /i /c:"FAIL" /c:"TB RESULT" /c:"Error"
pause
