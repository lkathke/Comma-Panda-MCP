@echo off
REM ===========================================================================
REM  10 - LICHT-AUFNAHME per Controller  (NUR MITLESEN, sendet NICHTS)
REM ---------------------------------------------------------------------------
REM  Wie 9, aber mit Abschnitts-Aufnahme per Xbox-Controller:
REM    A = Aufnahme starten  -> dann das Fernlicht ausloesen
REM    B = Aufnahme beenden
REM  Mehrere Abschnitte nacheinander moeglich. Am Ende (Ctrl+C) sucht das
REM  Script die GEMEINSAMKEITEN: welche Nachricht/welches Byte sich in JEDEM
REM  Abschnitt geaendert hat = der heisseste Fernlicht-Kandidat.
REM
REM  Panda im SILENT-Modus, Relais offen, Auto faehrt normal. KEIN Senden.
REM  Log: scripts\logs\lightlog_*.csv
REM
REM  Tipp: 4-5 Abschnitte machen, jeweils sauber A -> Fernlicht an/aus -> B.
REM ===========================================================================
cd /d "%~dp0"
set PY=.venv\Scripts\python.exe
if not exist "%PY%" (
  echo FEHLER: %PY% nicht gefunden. Liegt die .bat im Repo-Root mit .venv\ ?
  pause
  exit /b 1
)
echo LICHT-AUFNAHME per Controller - nur mitlesen, es wird nichts gesendet.
echo   A = Aufnahme starten (dann Fernlicht ausloesen), B = beenden, Ctrl+C = Auswertung.
echo.
"%PY%" scripts\light_sniffer.py --controller %*
echo.
pause
