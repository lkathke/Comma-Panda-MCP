#!/usr/bin/env python3
"""
CAN-Bus Mitlese-Script (read-only Sniffer) für den comma.ai Panda.

Zeigt live alle CAN-IDs pro Bus mit Zähler, Rate (Hz) und letzten Datenbytes.
Ideal als ERSTER Test: prüfen, ob das Harness Daten liefert, bevor man mit
Steering/TX anfängt.

  • Safety-Mode SILENT (0) → Panda hört nur zu, sendet NICHTS, kein Relais-Klick.
  • Decodiert ein paar bekannte VW-MEB-Signale (Lenkwinkel) zur Plausibilität.

Bedienung
─────────
  python scripts/read.py                  # alle Busse, Live-Tabelle
  python scripts/read.py --bus 0          # nur Bus 0 (ADAS/Harness-Seite)
  python scripts/read.py --raw            # zusätzlich jede Nachricht als Roh-Log
  python scripts/read.py --duration 10    # 10 s laufen, dann beenden
  Ctrl+C                                  # beenden

Abhängigkeiten
──────────────
  pip install pandacan
"""

from __future__ import annotations

import argparse
import sys
import time

# ─── Konfiguration ────────────────────────────────────────────────────────────

BUSES      = (0, 1, 2)   # comma-Harness: 0 = Auto/ADAS, 2 = Kamera-Seite
CAN_KBPS   = 500         # VW MQB/MEB Antriebs-CAN
REFRESH_HZ = 5           # Tabelle 5x pro Sekunde neu zeichnen

SAFETY_SILENT = 0

# Bekannte VW-MEB-IDs für die Decode-Zeile (rein informativ)
MSG_LH_EPS_03 = 0x09F
_HCA_STATUS = {0: "disabled", 1: "init", 2: "FAULT", 3: "ready", 4: "rejected", 5: "active"}


def parse_lh_eps_03(data: bytes) -> tuple[float, str]:
    """LH_EPS_03 → (Lenkwinkel °, HCA-Status). Scale 0.15°/LSB, Bit31 = Vorzeichen."""
    if len(data) < 8:
        return 0.0, "?"
    raw = data[2] | ((data[3] & 0x0F) << 8)
    angle = raw * 0.15
    if (data[3] >> 7) & 0x01:
        angle = -angle
    hca = data[4] & 0x0F
    return angle, _HCA_STATUS.get(hca, f"?{hca}")


# ─── Aggregation ──────────────────────────────────────────────────────────────

class Stat:
    __slots__ = ("count", "first_ts", "last_data", "dlc")

    def __init__(self) -> None:
        self.count = 0
        self.first_ts = time.monotonic()
        self.last_data = b""
        self.dlc = 0

    def update(self, data: bytes) -> None:
        self.count += 1
        self.last_data = data
        self.dlc = len(data)

    def rate_hz(self, now: float) -> float:
        dt = now - self.first_ts
        return self.count / dt if dt > 0.05 else 0.0


def main() -> None:
    parser = argparse.ArgumentParser(description="CAN-Bus Mitlese-Script (read-only)")
    parser.add_argument("--bus", type=int, default=None,
                        help="Nur diesen Bus anzeigen (0/1/2). Default: alle.")
    parser.add_argument("--raw", action="store_true",
                        help="Zusätzlich jede Nachricht als Roh-Log ausgeben.")
    parser.add_argument("--duration", type=float, default=None,
                        help="Nach N Sekunden automatisch beenden.")
    args = parser.parse_args()

    try:
        from panda import Panda  # type: ignore
    except ImportError:
        sys.exit("pandacan nicht gefunden — bitte: pip install pandacan")

    try:
        import colorama
        colorama.init()   # ANSI-Codes auch auf älteren Windows-Konsolen
    except ImportError:
        pass

    print("Verbinde Panda …")
    p = Panda()
    p.set_safety_mode(SAFETY_SILENT)   # nur zuhören, sendet nichts
    for b in BUSES:
        p.set_can_speed_kbps(b, CAN_KBPS)
    print(f"  Panda {p.get_version()} — SILENT, {CAN_KBPS} kbps auf Bus {BUSES}")
    bus_filter = args.bus
    if bus_filter is not None:
        print(f"  Filter: nur Bus {bus_filter}")
    print("  Warte auf CAN-Frames … (Ctrl+C beendet)\n")

    stats: dict[tuple[int, int], Stat] = {}
    eps_angle = 0.0
    eps_hca = "?"
    total = 0
    start = time.monotonic()
    last_draw = 0.0
    draw_period = 1.0 / REFRESH_HZ

    try:
        while True:
            now = time.monotonic()

            for arb_id, data, bus in (p.can_recv() or []):
                if bus_filter is not None and bus != bus_filter:
                    continue
                total += 1
                key = (bus, arb_id)
                st = stats.get(key)
                if st is None:
                    st = stats[key] = Stat()
                st.update(bytes(data))

                if arb_id == MSG_LH_EPS_03 and len(data) >= 8:
                    eps_angle, eps_hca = parse_lh_eps_03(bytes(data))

                if args.raw:
                    print(f"  bus{bus}  0x{arb_id:03X}  [{len(data)}]  {bytes(data).hex(' ')}")

            # Tabelle periodisch neu zeichnen (nicht im --raw-Modus)
            if not args.raw and (now - last_draw) >= draw_period:
                last_draw = now
                elapsed = now - start
                fps = total / elapsed if elapsed > 0 else 0.0

                lines = ["\033[H\033[J"]   # Cursor home + Bildschirm löschen
                lines.append(
                    f"CAN-Sniffer  |  {elapsed:6.1f}s  |  {len(stats):3d} IDs  |  "
                    f"{total:7d} Frames  |  {fps:7.0f} f/s"
                )
                if MSG_LH_EPS_03 in (k[1] for k in stats):
                    lines.append(f"Lenkwinkel: {eps_angle:+6.1f}°   HCA: {eps_hca}")
                lines.append("")
                lines.append(f"{'BUS':>3}  {'ID':>5}  {'DLC':>3}  {'Hz':>6}  {'COUNT':>7}  DATA")
                lines.append("─" * 70)
                for (bus, arb_id) in sorted(stats):
                    st = stats[(bus, arb_id)]
                    lines.append(
                        f"{bus:>3}  0x{arb_id:03X}  {st.dlc:>3}  "
                        f"{st.rate_hz(now):6.1f}  {st.count:>7}  {st.last_data.hex(' ')}"
                    )
                print("\n".join(lines), flush=True)

            if args.duration is not None and (now - start) >= args.duration:
                break

            time.sleep(0.002)

    except KeyboardInterrupt:
        pass
    finally:
        p.close()
        elapsed = time.monotonic() - start
        print(f"\n\nGestoppt. {total} Frames in {elapsed:.1f}s, {len(stats)} verschiedene IDs.")
        if total == 0:
            print("  ⚠ Keine Frames empfangen! Prüfen: Harness/Zündung an? Richtiger Bus? "
                  "CAN-Speed korrekt? Steckverbindung?")


if __name__ == "__main__":
    main()
