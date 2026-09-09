#!/usr/bin/env python3
"""
CAN-TX-Diagnose: warum schlaegt can_send mit LIBUSB_ERROR_TIMEOUT fehl?

Unterscheidet 'No-ACK auf dem Bus' (TX-Error-Counter steigt, evtl. bus_off)
von einem reinen USB-Problem. Liest die CAN-Fehlerzaehler vor/nach ein paar
Sende-Versuchen und faengt Timeouts ab (kein harter Crash).

Aufruf:
  python can_tx_diag.py            # Standard: VW MEB + bench, Bus 0
  python can_tx_diag.py --bus 0
"""
from __future__ import annotations
import argparse
import time

SAFETY_VOLKSWAGEN_MEB = 34
FLAG_BENCH = 4


def dump_can_health(p, bus, label):
    try:
        h = p.can_health(bus)
    except Exception as e:
        print(f"  [{label}] can_health({bus}) Fehler: {e}")
        return
    keys = ["bus_off", "bus_off_cnt", "error_warning", "error_passive",
            "transmit_error_cnt", "receive_error_cnt", "total_tx_cnt",
            "total_rx_cnt", "total_error_cnt", "total_tx_lost_cnt",
            "can_speed", "canfd_enabled"]
    parts = []
    for k in keys:
        if k in h:
            parts.append(f"{k}={h[k]}")
    print(f"  [{label}] " + "  ".join(parts))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bus", type=int, default=0)
    ap.add_argument("--sends", type=int, default=5)
    args = ap.parse_args()

    from panda import Panda

    print("Verbinde Panda ...")
    p = Panda()
    print("  Version:", p.get_version())
    p.set_safety_mode(SAFETY_VOLKSWAGEN_MEB, FLAG_BENCH)
    p.set_can_speed_kbps(args.bus, 500)
    time.sleep(0.2)

    h = p.health()
    print("  controls_allowed:", h.get("controls_allowed", "?"),
          "| safety_tx_blocked:", h.get("safety_tx_blocked", "?"),
          "| faults:", h.get("faults", "?"))
    print()

    # RX-Beleg: empfangen wir ueberhaupt was auf dem Bus?
    print(f"RX-Test auf Bus {args.bus} (1 s) ...")
    t0 = time.monotonic()
    rx = 0
    while time.monotonic() - t0 < 1.0:
        for _ in (p.can_recv() or []):
            rx += 1
    print(f"  {rx} Frames empfangen (Bus lebt: {'JA' if rx else 'NEIN'})")
    print()

    print("CAN-Fehlerzaehler VOR dem Senden:")
    dump_can_health(p, args.bus, "vorher")
    print()

    print(f"Sende {args.sends}x HCA_03 (0x303, inaktiv) auf Bus {args.bus} ...")
    ok = to = 0
    hca_inactive = bytes(bytearray(24))  # alles 0 = inaktiv, harmlos
    hca_inactive = bytes([0x00, 0x20] + [0x00] * 22)  # RequestStatus=2 (bereit)
    for i in range(args.sends):
        try:
            p.can_send(0x303, hca_inactive, args.bus, timeout=200)
            ok += 1
            print(f"  send #{i+1}: OK")
        except Exception as e:
            to += 1
            print(f"  send #{i+1}: FEHLER {type(e).__name__}: {e}")
        time.sleep(0.05)
    print(f"  -> {ok} OK, {to} Fehler")
    print()

    print("CAN-Fehlerzaehler NACH dem Senden:")
    dump_can_health(p, args.bus, "nachher")
    print()

    print("=== Deutung ===")
    print("  transmit_error_cnt gestiegen / bus_off=1  -> No-ACK auf dem Bus")
    print("     (Auto nicht voll wach, falscher Bus, oder Harness/Relay).")
    print("  total_tx_cnt gestiegen, keine Fehler      -> TX ging raus (anderswo Problem).")
    print("  RX=0                                      -> falscher Bus / Bus tot.")
    p.set_safety_mode(0)
    p.close()


if __name__ == "__main__":
    main()
