@echo off
rem provision_secondary_primlabel.cmd
rem
rem Double-click launcher for the frtag3 production station: runs
rem provision_tag.ps1 for one SECONDARY (collar tag), exactly as
rem provision_secondary.cmd does, but prints Sheet 6 of the primary's label
rem layout (Label_Prim.lbx: the serial in text only, no logo or QR code)
rem instead of the tag's frtag3_label.lbx. The unit's print_label.cmd reprints
rem the same sheet.
rem
rem Power tests: start the Otii 3 app (TCP server on, Arc connected) before
rem the first unit; the station measures through it. Without it the run
rem carries on with a note and no power data, never a failed unit.
rem -NoOtii skips the Otii on purpose.
rem
rem Extra options given from a prompt are passed straight through to
rem provision_tag.ps1 (for example -NoFlash or -DryRun).

title frtag3 production - secondary (primary label, Sheet 6)
cd /d "%~dp0"
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0provision_tag.ps1" -Role secondary -LabelLayout primary -LabelSheet 6 %*
set RC=%ERRORLEVEL%
echo.
if "%RC%"=="0" (echo ===== PASS =====) else (echo ===== FAIL - see the lines above =====)
echo Records: production_tests.csv, units\^<serial^>\, runs\ in %~dp0
echo.
pause
exit /b %RC%
