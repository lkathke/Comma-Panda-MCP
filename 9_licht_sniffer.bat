@echo off
REM ===========================================================================
REM  9 - LICHT-/FERNLICHT-SNIFFER  (NUR MITLESEN, sendet NICHTS)
REM ---------------------------------------------------------------------------
REM  Panda im SILENT-Modus: Relais OFFEN, Kamera und Auto reden direkt und
REM  funktionieren normal. Der Panda hoert nur mit (Bus 0 = Auto, Bus 2 = Kamera).
REM  Es wird KEIN Frame gesendet, kein Eingriff.
REM
REM  So findest du das Fernlicht-Signal der Kamera:
REM    1) Dunkelheit / Tiefgarage, Fernlichtautomat im Auto EIN (Hebel/Menue)
REM    2) Diese .bat starten, ~3s Baseline (Auto in Ruhe lassen)
REM    3) Fernlicht ausloesen (dunkel -> an, Hand vor Kamera -> aus) oder
REM       Blinkerhebel Richtung Fernlicht ziehen
REM    4) Geaenderte Nachrichten erscheinen; Licht-IDs sind benannt (<<< LICHT)
REM    5) Ctrl+C -> Zusammenfassung. Log: scripts\logs\lightlog_*.csv
REM ===========================================================================
cd /d "%~dp0"
set PY=.venv\Scripts\python.exe
if not exist "%PY%" (
  echo FEHLER: %PY% nicht gefunden. Liegt die .bat im Repo-Root mit .venv\ ?
  pause
  exit /b 1
)
echo LICHT-SNIFFER - nur mitlesen, es wird nichts gesendet.
echo.
"%PY%" scripts\light_sniffer.py %*
echo.
pause
