@echo off
REM ===========================================================================
REM  2 - RADAR-DISABLE TESTEN  (Auto steht, MOTOR AUS)
REM ---------------------------------------------------------------------------
REM  Voraussetzung: Zuendung an, MOTOR AUS, Lane Assist im Auto ausgeschaltet.
REM  Ziel: nur pruefen ob der Radar per UDS stillgelegt werden kann.
REM
REM  Achte auf:  "OK: Radar still. Wir uebernehmen die Laengsregelung."
REM  Danach Ctrl+C, Dash anschauen, dann ZUENDZYKLUS (aus, 30s, an).
REM ===========================================================================
cd /d "%~dp0"
set PY=.venv\Scripts\python.exe
if not exist "%PY%" (
  echo FEHLER: %PY% nicht gefunden. Liegt die .bat im Repo-Root mit .venv\ ?
  pause
  exit /b 1
)
echo Radar-Disable-Test. MOTOR MUSS AUS SEIN.
echo.
"%PY%" scripts\steer_and_acc_test.py --bench --disable-radar
echo.
echo Fertig. Bei Front-Assist-Fehler im Dash: Zuendzyklus (key off, 30s, on).
pause
