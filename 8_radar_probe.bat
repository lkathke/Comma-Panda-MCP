@echo off
REM ===========================================================================
REM  8 - RADAR-DIAGNOSE  (harmlos, Motor darf laufen)
REM ---------------------------------------------------------------------------
REM  Prueft, ob der Radar (0x757) auf Diagnose antwortet. Sendet NUR
REM  Tester Present + Teilenummer lesen. KEIN Radar-Disable.
REM ===========================================================================
cd /d "%~dp0"
set PY=.venv\Scripts\python.exe
if not exist "%PY%" (
  echo FEHLER: %PY% nicht gefunden. Liegt die .bat im Repo-Root mit .venv\ ?
  pause
  exit /b 1
)
echo ===========================================================================
echo  8 - RADAR-DIAGNOSE  (harmlos, Motor darf laufen)
echo ---------------------------------------------------------------------------
echo  Sendet nur Tester Present + Teilenummer lesen an Radar, Kamera, EPS, Gateway.
echo  KEIN Radar-Disable, keine Programming Session.
echo.
echo  Voraussetzung: Zuendung an, Panda per USB verbunden.
echo  Dauer: ca. 20 Sekunden. Danach die komplette Ausgabe kopieren.
echo ===========================================================================
echo.
"%PY%" scripts\radar_uds_probe.py
echo.
pause
