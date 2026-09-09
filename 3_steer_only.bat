@echo off
REM ===========================================================================
REM  3 - NUR LENKUNG  (kein Radar-Disable, keine Laengsregelung)
REM ---------------------------------------------------------------------------
REM  Lane Assist im Auto ausschalten. Stock-Radar/ACC bleibt aktiv.
REM  Motor darf laufen - es wird kein Laengsbefehl gesendet.
REM  A = Lenkung scharf, B = Stop, linker Stick = lenken.
REM ===========================================================================
cd /d "%~dp0"
set PY=.venv\Scripts\python.exe
if not exist "%PY%" (
  echo FEHLER: %PY% nicht gefunden. Liegt die .bat im Repo-Root mit .venv\ ?
  pause
  exit /b 1
)
echo Lenk-Test (nur HCA_03). Radar/ACC bleiben unangetastet.
echo.
"%PY%" scripts\steer_and_acc_test.py --bench
echo.
pause
