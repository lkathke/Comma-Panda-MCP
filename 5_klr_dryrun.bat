@echo off
REM ===========================================================================
REM  5 - LENKRAD-TOUCH: nur mitlesen  (sendet NICHTS)
REM ---------------------------------------------------------------------------
REM  Zuendung an, Auto steht. Zeigt ob das Gateway KLR_01 sendet und in
REM  welchem Modus wir arbeiten wuerden (MITM oder SYNTH).
REM ===========================================================================
cd /d "%~dp0"
set PY=.venv\Scripts\python.exe
if not exist "%PY%" (
  echo FEHLER: %PY% nicht gefunden. Liegt die .bat im Repo-Root mit .venv\ ?
  pause
  exit /b 1
)
echo KLR_01 Survey (read-only) - es wird nichts gesendet.
echo.
"%PY%" scripts\klr_touch_emu.py --dry-run
echo.
pause
