#!/usr/bin/env python3
"""
CAN-Aufnahme-Script: schreibt alle CAN-Messages in eine Logdatei für spätere Analyse.

Format: candump-style  →  (timestamp) busN ID#DATA
  Beispiel:  (1739472000.123456) can0 0C9#0102030405060708

Kompatibel mit can-utils, SavvyCAN, Cabana und den Projekt-Tools
(export_candump / send_replay / analyze_*).

  • Safety-Mode SILENT (0) → Panda hört nur zu, sendet NICHTS, kein Relais-Klick.
  • Schreibt live mit (line-buffered) — Abbruch mit Ctrl+C verliert nichts.

Bedienung
─────────
  python scripts/record.py                       # alle Busse, Auto-Dateiname
  python scripts/record.py -o fahrt1.log         # eigener Dateiname
  python scripts/record.py --bus 0               # nur Bus 0 (ADAS/Harness)
  python scripts/record.py --duration 60         # 60 s aufnehmen, dann beenden
  Ctrl+C                                         # beenden

Abhängigkeiten
──────────────
  pip install pandacan
"""

from __future__ import annotations

import argparse
import sys
import time
from datetime import datetime

# ─── Konfiguration ────────────────────────────────────────────────────────────

BUSES    = (0, 1, 2)   # comma-Harness: 0 = Auto/ADAS, 2 = Kamera-Seite
CAN_KBPS = 500         # VW MQB/MEB Antriebs-CAN

SAFETY_SILENT = 0


def main() -> None:
    parser = argparse.ArgumentParser(description="CAN-Aufnahme in candump-Logdatei")
    parser.add_argument("-o", "--output", default=None,
                        help="Ziel-Logdatei. Default: candump_<datum>_<zeit>.log")
    parser.add_argument("--bus", type=int, default=None,
                        help="Nur diesen Bus aufnehmen (0/1/2). Default: alle.")
    parser.add_argument("--duration", type=float, default=None,
                        help="Nach N Sekunden automatisch beenden.")
    args = parser.parse_args()

    out_path = args.output or f"candump_{datetime.now():%Y%m%d_%H%M%S}.log"

    try:
        from panda import Panda  # type: ignore
    except ImportError:
        sys.exit("pandacan nicht gefunden — bitte: pip install pandacan")

    print("Verbinde Panda …")
    p = Panda()
    p.set_safety_mode(SAFETY_SILENT)   # nur zuhören, sendet nichts
    for b in BUSES:
        p.set_can_speed_kbps(b, CAN_KBPS)
    print(f"  Panda {p.get_version()} — SILENT, {CAN_KBPS} kbps auf Bus {BUSES}")

    bus_filter = args.bus
    if bus_filter is not None:
        print(f"  Filter: nur Bus {bus_filter}")
    print(f"  Schreibe nach: {out_path}")
    print("  Aufnahme läuft … (Ctrl+C beendet)\n")

    total = 0
    start = time.monotonic()
    last_status = start

    # line-buffered öffnen → jede Zeile landet sofort auf der Platte
    with open(out_path, "w", buffering=1) as fh:
        try:
            while True:
                now = time.monotonic()
                ts = time.time()   # absoluter Zeitstempel für die Logzeile

                for arb_id, data, bus in (p.can_recv() or []):
                    if bus_filter is not None and bus != bus_filter:
                        continue
                    fh.write(f"({ts:.6f}) can{bus} {arb_id:X}#{bytes(data).hex().upper()}\n")
                    total += 1

                # Statuszeile ~1x pro Sekunde (geht auf die Konsole, nicht in die Datei)
                if now - last_status >= 1.0:
                    last_status = now
                    elapsed = now - start
                    fps = total / elapsed if elapsed > 0 else 0.0
                    print(f"\r  {elapsed:6.1f}s   {total:8d} Frames   {fps:7.0f} f/s",
                          end="", flush=True)

                if args.duration is not None and (now - start) >= args.duration:
                    break

                time.sleep(0.002)

        except KeyboardInterrupt:
            pass
        finally:
            p.close()

    elapsed = time.monotonic() - start
    print(f"\n\nFertig. {total} Frames in {elapsed:.1f}s → {out_path}")
    if total == 0:
        print("  ⚠ Keine Frames empfangen! Prüfen: Zündung an? Richtiger Bus? "
              "CAN-Speed korrekt? Steckverbindung?")
    else:
        print(f"  Analyse z.B. mit SavvyCAN/Cabana oder send_replay aus dem MCP-Server.")


if __name__ == "__main__":
    main()
