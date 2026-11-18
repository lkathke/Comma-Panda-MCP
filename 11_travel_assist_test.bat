@echo off
REM ===========================================================================
REM  11 - TRAVEL ASSIST TEST  (virtuelle TA-Taste + gefaktes Hands-on)
REM ---------------------------------------------------------------------------
REM  IM STAND testen: Zuendung an, Gang P, ACC-Hauptschalter an.
REM  Sendet GRA_ACC_01 mit TA-Bit an die Kamera und KLR_01 (Hands-on-Fake).
REM  Beobachtet TA_01 und meldet jede Reaktion der Kamera.
REM
REM    A  = TA-Taste kurz          Y  = TA-Taste lang
REM    X  = naechste Variante      LB = vorherige Variante (Lenkrad-Typfelder)
REM    RB = HALTEN = Haende am Lenkrad (Totmann)      B = Ende
REM
REM  Weitere Aufrufe (Parameter einfach anhaengen):
REM    11_travel_assist_test.bat --dry-run                (nur mitlesen)
REM    11_travel_assist_test.bat --auto --klr sim         (alle Varianten automatisch)
REM    11_travel_assist_test.bat --bench --camera-passthrough   (TA darf lenken)
REM  Log: scripts\logs\talog_*.csv
REM ===========================================================================
cd /d "%~dp0"
set PY=.venv\Scripts\python.exe
if not exist "%PY%" (
  echo FEHLER: %PY% nicht gefunden. Liegt die .bat im Repo-Root mit .venv\ ?
  pause
  exit /b 1
)
echo Selbsttest (offline) ...
"%PY%" scripts\travel_assist_test.py --selftest
if errorlevel 1 (
  echo Selbsttest fehlgeschlagen - Abbruch.
  pause
  exit /b 1
)
echo.
"%PY%" scripts\travel_assist_test.py %*
echo.
pause
