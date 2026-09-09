@echo off
REM ===========================================================================
REM  6 - LENKRAD-TOUCH SIMULIEREN  (Auto steht, Zuendung an)
REM ---------------------------------------------------------------------------
REM  Sendet KLR_01 an die Kamera mit ERFUNDENEN, aber realistisch aussehenden
REM  Werten: 8s "Haende dran" / 4s "los" im Wechsel.
REM  -> Kombi/Dash beobachten: aendert sich etwas im 8/4-Takt?
REM
REM  Das ist KEINE Hands-on-Erkennung. Nur zum Pruefen ob die Kamera die
REM  Message annimmt. Reagiert nichts, ist Travel Assist nicht codiert.
REM ===========================================================================
cd /d "%~dp0"
set PY=.venv\Scripts\python.exe
if not exist "%PY%" (
  echo FEHLER: %PY% nicht gefunden. Liegt die .bat im Repo-Root mit .venv\ ?
  pause
  exit /b 1
)
echo KLR_01 Simulation (Muster: cycle, 8s an / 4s aus).
echo Die Touch-Werte sind erfunden - das erkennt keine Haende.
echo.
"%PY%" scripts\klr_touch_emu.py --simulate cycle
echo.
pause
