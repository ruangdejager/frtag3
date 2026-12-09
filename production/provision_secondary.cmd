@echo off
rem provision_secondary.cmd
rem
rem Double-click launcher for the frtag3 production station: runs
rem provision_tag.ps1 for one SECONDARY (collar tag) and keeps the window open
rem so the operator can read the result.
rem
rem -NoOtii: there is no Otii Automation licence on the station yet, so the
rem current measurements are skipped. Remove -NoOtii here once the Otii is
rem licensed and the station's Otii 3 client is in place.
rem
rem Extra options can still be given when run from a prompt, for example
rem   provision_secondary.cmd -NoFlash
rem   provision_secondary.cmd -DryRun
rem They are passed straight through to provision_tag.ps1.

title frtag3 production - secondary
cd /d "%~dp0"
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0provision_tag.ps1" -Role secondary -NoOtii %*
set RC=%ERRORLEVEL%
echo.
if "%RC%"=="0" (echo ===== PASS =====) else (echo ===== FAIL - see the lines above =====)
echo Records: production_tests.csv, units\^<serial^>\, runs\ in %~dp0
echo.
pause
exit /b %RC%
