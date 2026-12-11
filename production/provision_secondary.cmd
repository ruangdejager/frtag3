@echo off
rem provision_secondary.cmd
rem
rem Double-click launcher for the frtag3 production station: runs
rem provision_tag.ps1 for one SECONDARY (collar tag) and keeps the window open
rem so the operator can read the result.
rem
rem Power tests: start the Otii 3 app (TCP server on, Arc connected) before
rem the first unit; the station measures through it. Without it the run
rem carries on with a note and no power data, never a failed unit.
rem -NoOtii skips the Otii on purpose.
rem
rem Extra options can still be given when run from a prompt, for example
rem   provision_secondary.cmd -NoFlash
rem   provision_secondary.cmd -DryRun
rem They are passed straight through to provision_tag.ps1.

title frtag3 production - secondary
cd /d "%~dp0"
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0provision_tag.ps1" -Role secondary %*
set RC=%ERRORLEVEL%
echo.
if "%RC%"=="0" (echo ===== PASS =====) else (echo ===== FAIL - see the lines above =====)
echo Records: production_tests.csv, units\^<serial^>\, runs\ in %~dp0
echo.
pause
exit /b %RC%
