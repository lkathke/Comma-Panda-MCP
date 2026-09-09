@echo off
REM ===========================================================================
REM  1 - BUS-SURVEY  (read-only, sendet NICHTS, kein Controller noetig)
REM ---------------------------------------------------------------------------
REM  Voraussetzung: Zuendung an, Motor aus, Auto steht.
REM  Zeigt: TSK_Status (ACC-Zustand), ob der Radar ACC_18 sendet,
REM         ob die Kamera TA_01 sendet, ob der Motor laeuft.
REM
REM  TIPP: einmal mit Tempomat AUS und einmal mit Tempomat AN laufen lassen.
REM        TSK muss dabei von 0 auf 2 springen.
REM ===========================================================================
cd /d "%~dp0"
set PY=.venv\Scripts\python.exe
if not exist "%PY%" (
  echo FEHLER: %PY% nicht gefunden. Liegt die .bat im Repo-Root mit .venv\ ?
  pause
  exit /b 1
)
echo Bus-Survey (read-only) - es wird nichts gesendet.
echo.
"%PY%" scripts\steer_and_acc_test.py --survey-only
echo.
pause
