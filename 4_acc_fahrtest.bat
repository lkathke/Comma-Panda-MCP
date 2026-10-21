@echo off
REM ===========================================================================
REM  4 - FAHRTEST: Lenkung + Gas/Bremse   *** HOECHSTES RISIKO ***
REM ---------------------------------------------------------------------------
REM  ABLAUF:
REM    1) Zuendung an, MOTOR AUS, Lane Assist aus
REM    2) Diese .bat starten -> auf "OK: Radar still" warten
REM    3) Motor starten -> auf Front-Assist-Warnung achten (= Radar zurueck!)
REM    4) Tempomat-Hauptschalter an, einmal SET -> TSK sollte 2..5 zeigen
REM    5) Losfahren, ueber 3 km/h (darunter ist Accel gesperrt)
REM    6) Fuss UEBER der Bremse (nicht drauf!), dann A, dann vorsichtig RT
REM
REM  STAND: Script ist vollstaendig (Heartbeat, QFK_01-Status, Auto-Recovery,
REM  Kruemmungs-Rampe, Logger nach scripts\logs\acclog_*.csv). Im Fahrzeug
REM  noch nicht durchgetestet - beim ersten Lauf Log pruefen.
REM
REM  AEB IST WAEHREND DES LAUFS AUS. Privatgelaende / leere Strasse.
REM  Ctrl+C ist immer sicher: Panda silent nach 2s, Radar zurueck nach 5s.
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
echo  4 - FAHRTEST: Lenkung + Gas/Bremse   *** HOECHSTES RISIKO ***
echo ---------------------------------------------------------------------------
echo  ABLAUF:
echo    1^) Zuendung an, MOTOR AUS, Lane Assist aus
echo    2^) Auf "OK: Radar still" warten
echo    3^) Motor starten - auf Front-Assist-Warnung achten (= Radar zurueck!)
echo    4^) Tempomat-Hauptschalter an, einmal SET - TSK sollte 2 bis 5 zeigen
echo    5^) Losfahren, ueber 3 km/h (darunter ist Accel gesperrt)
echo    6^) Fuss UEBER der Bremse (nicht drauf!), dann A, dann vorsichtig RT
echo.
echo  AEB IST WAEHREND DES LAUFS AUS. Privatgelaende / leere Strasse.
echo  Ctrl+C ist sicher: Panda silent nach 2s, Radar zurueck nach 5s.
echo  Tasten: Stick links = Lenken, RT = Gas, LT = Bremse, A = an, B = aus.
echo  Log: scripts\logs\acclog_*.csv
echo ===========================================================================
echo.
echo FAHRTEST - Gas-Limit %ACCEL_MAX% m/s2, Radar wird abgeschaltet.
echo Motor muss beim Start AUS sein.
echo.
"%PY%" scripts\steer_and_acc_test.py --bench --disable-radar --accel-max %ACCEL_MAX%
echo.
echo Bei Front-Assist-Fehler im Dash: Zuendzyklus (key off, 30s, on).
pause
