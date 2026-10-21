@echo off
REM ===========================================================================
REM  7 - FAHRTEST STOP^&GO: Lenkung + Gas/Bremse bis in den Stand  *** EXPERIMENTELL ***
REM ---------------------------------------------------------------------------
REM  Wie 4_acc_fahrtest.bat, zusaetzlich --stop-and-go (Fork-Muster):
REM    - A wirkt erst ab 3 km/h, danach bleibt Laengs bis in den Stand aktiv
REM    - LT bis 0 km/h -> Anhalten, ESP haelt das Auto (HMS HOLD)
REM    - RT aus dem Stand -> Anfahren (HMS RELEASE, startAccel 0.8 m/s2)
REM  Erst testen, wenn 4_acc_fahrtest.bat oberhalb 3 km/h sauber laeuft.
REM  Im Auto noch NICHT getestet. Fuss immer UEBER der Bremse.
REM ===========================================================================
cd /d "%~dp0"
set PY=.venv\Scripts\python.exe
if not exist "%PY%" (
  echo FEHLER: %PY% nicht gefunden. Liegt die .bat im Repo-Root mit .venv\ ?
  pause
  exit /b 1
)
REM --- Gas-Limit hier anpassen (0.5 = sehr zahm, 1.0 = Default) ---
set ACCEL_MAX=1.0

echo ===========================================================================
echo  7 - FAHRTEST STOP+GO: Lenkung + Gas/Bremse bis in den Stand
echo      *** EXPERIMENTELL - im Auto noch nicht getestet ***
echo ---------------------------------------------------------------------------
echo  ABLAUF:
echo    1^) Zuendung an, MOTOR AUS, Lane Assist aus
echo    2^) Auf "OK: Radar still" warten
echo    3^) Motor starten - auf Front-Assist-Warnung achten (= Radar zurueck!)
echo    4^) Tempomat-Hauptschalter an, einmal SET - TSK sollte 2 bis 5 zeigen
echo    5^) Losfahren, ueber 3 km/h, dann A
echo    6^) LT bis in den Stand: Status STOP, dann HOLD = ESP haelt
echo    7^) RT aus dem Stand: Status START, Auto faehrt an
echo.
echo  AEB IST WAEHREND DES LAUFS AUS. Privatgelaende / leere Strasse.
echo  Fuss UEBER der Bremse. Echte Bremse beendet Laengs sofort.
echo  Anfahren nutzt 0.8 m/s2, auch wenn das Gas-Limit niedriger ist.
echo  Tasten: Stick links = Lenken, RT = Gas, LT = Bremse, A = an, B = aus.
echo  Log: scripts\logs\acclog_*.csv
echo ===========================================================================
echo.
"%PY%" scripts\steer_and_acc_test.py --bench --disable-radar --stop-and-go --accel-max %ACCEL_MAX%
echo.
echo Bei Front-Assist-Fehler im Dash: Zuendzyklus (key off, 30s, on).
pause
