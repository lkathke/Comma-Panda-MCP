#!/usr/bin/env python3
"""
Radar-UDS-Probe: Antwortet der Radar (0x757) — oder ueberhaupt irgendein
Steuergeraet — auf Diagnose ueber Bus 0 (Kamera-Harness-Position)?

Hintergrund: Der Radar-Disable in steer_and_acc_test.py bekam auf
Tester Present / Extended Session / Programming Session KEINE Antwort.
Erster Probe-Lauf: auch auf funktionales Tester Present (0x700) antwortete
niemand. Jetzt zusaetzlich Kamera / EPS / Gateway physikalisch abfragen:
  * antwortet die Kamera (sitzt sicher an diesem Kabel) -> Diagnose geht hier,
    der Radar haengt dann an einem anderen Bus (ACC_18 nur vom Gateway geroutet)
  * antwortet niemand -> an diesem Bus-Segment wird Diagnose generell nicht
    direkt angenommen

Sendet NUR harmlose Anfragen (Tester Present, ReadDataByIdentifier F187 =
Teilenummer). KEINE Programming Session, KEIN Disable -> Motor darf laufen.
Probiert zwei Panda-Modi: ALLOUTPUT (Relais an, wie unser Script) und
ELM327 (Relais aus, wie openpilot beim Fingerprinting).

Ob ein Frame wirklich gesendet wurde, zeigt das Panda-Echo (Bus 128+): der
Panda meldet einen Frame erst zurueck, wenn er erfolgreich (mit Ack) raus ist.

Verwendung:
    python scripts/radar_uds_probe.py
"""

from __future__ import annotations

import sys
import time

BUS             = 0
VW_RX_OFFSET    = 0x6A            # Antwort-ID = Anfrage-ID + 0x6A
DIAG_FUNCTIONAL = 0x700
LISTEN_S        = 0.5

SAFETY_SILENT    = 0
SAFETY_ELM327    = 3
SAFETY_ALLOUTPUT = 17

# (Anzeige, Safety-Modus, Sende-Bus)
# Bus 1: in ELM327 (param 0) auf die OBD-Pins gemultiplext -> ueber OBD-Port + Gateway,
#        so liest openpilot die Firmware (values.py FW_QUERY_CONFIG: bus 1, obd_multiplexing).
#        In ALLOUTPUT ist Bus 1 der Radar-Kamera-Fusions-CAN (CanBus.alt).
TESTS = [
    ("ALLOUTPUT bus0 (Relais an)",   SAFETY_ALLOUTPUT, 0),
    ("ELM327 bus0 (Relais aus)",     SAFETY_ELM327,    0),
    ("ELM327 bus1 (OBD-Port)",       SAFETY_ELM327,    1),
    ("ALLOUTPUT bus1 (Fusions-CAN)", SAFETY_ALLOUTPUT, 1),
]

# Physikalische VW-Diagnoseadressen (Fork fingerprints.py / values.py)
TARGETS = [
    ("Radar",   0x757),
    ("Kamera",  0x74F),
    ("EPS",     0x712),
    ("Gateway", 0x710),
]

TP   = [0x3E, 0x00]
F187 = [0x22, 0xF1, 0x87]


def build_requests() -> list:
    reqs = [("TP funktional     -> 0x700", DIAG_FUNCTIONAL, TP, None)]
    for name, addr in TARGETS:
        reqs.append((f"TP {name:<8}       -> 0x{addr:03X}", addr, TP, addr))
    for name, addr in TARGETS:
        reqs.append((f"F187 {name:<8}     -> 0x{addr:03X}", addr, F187, addr))
    return reqs


def isotp_sf(payload: list[int]) -> bytes:
    sf = bytes([len(payload)]) + bytes(payload)
    return sf + b"\x00" * (8 - len(sf))


class Beat:
    """Heartbeat waehrend der Wartephasen (wie in steer_and_acc_test.py)."""
    def __init__(self, p):
        self.p, self.last = p, 0.0

    def __call__(self):
        now = time.monotonic()
        if now - self.last > 0.2:
            try:
                self.p.send_heartbeat()
            except Exception:
                pass
            self.last = now


def listen(p, beat, seconds: float, fc_target: int | None = None, bus_tx: int = BUS) -> list:
    """Sammelt alle Frames 0x700-0x7FF (alle Busse inkl. Echo). Schickt bei einer
    ISO-TP First Frame von fc_target+0x6A einmal Flow Control an fc_target."""
    frames = []
    fc_sent = False
    t0 = time.monotonic()
    deadline = t0 + seconds
    while time.monotonic() < deadline:
        beat()
        for addr, data, bus in (p.can_recv() or []):
            if 0x700 <= addr <= 0x7FF:
                frames.append((round(time.monotonic() - t0, 3), bus, addr, bytes(data)))
                if (fc_target is not None and not fc_sent and bus == bus_tx
                        and addr == fc_target + VW_RX_OFFSET and len(data) >= 1 and (data[0] >> 4) == 0x1):
                    p.can_send(fc_target, bytes([0x30, 0x00, 0x00]) + b"\x00" * 5, bus_tx)
                    fc_sent = True
        time.sleep(0.002)
    return frames


def isotp_payload(frames: list, addr: int, bus_rx: int = BUS) -> bytes | None:
    """Baut eine Antwort (Single oder Multi Frame) von addr auf bus_rx zusammen."""
    data_frames = [d for _, bus, a, d in frames if bus == bus_rx and a == addr]
    if not data_frames:
        return None
    first = data_frames[0]
    kind = first[0] >> 4
    if kind == 0x0:
        return first[1:1 + (first[0] & 0x0F)]
    if kind == 0x1:
        total = ((first[0] & 0x0F) << 8) | first[1]
        out = bytearray(first[2:])
        for d in data_frames[1:]:
            if (d[0] >> 4) == 0x2:
                out += d[1:]
        return bytes(out[:total])
    return None


def describe(payload: bytes, req_sid: int) -> str:
    if not payload:
        return "?"
    sid = payload[0]
    if sid == req_sid + 0x40:
        if req_sid == 0x22 and len(payload) > 3:
            txt = payload[3:].decode("ascii", errors="replace").strip()
            return f"POSITIV - Teilenummer '{txt}'"
        return "POSITIV"
    if sid == 0x7F and len(payload) >= 3:
        return f"NEGATIV (NRC 0x{payload[2]:02X})"
    return f"unbekannt ({payload.hex()})"


def main() -> None:
    try:
        from panda import Panda
    except ImportError:
        sys.exit("pandacan nicht gefunden -- bitte: pip install pandacan")

    print("Radar-UDS-Probe (nur Tester Present + Teilenummer lesen, KEIN Disable)\n")
    try:
        p = Panda()
    except Exception as e:
        sys.exit(f"Kein Panda gefunden ({e}).")
    for b in (0, 1, 2):
        p.set_can_speed_kbps(b, 500)
    beat = Beat(p)
    print(f"Panda {p.get_version()}")

    results = []
    try:
        # ── Passiv: laeuft schon Diagnose-Traffic? ────────────────────────────
        p.set_safety_mode(SAFETY_SILENT)
        time.sleep(0.1)
        p.can_recv()
        passive = listen(p, beat, 1.0)
        ids = sorted({(bus, addr) for _, bus, addr, _ in passive})
        print(f"\nPassiv 1 s (SILENT): {len(passive)} Diagnose-Frames"
              + (": " + ", ".join(f"bus{b}:0x{a:03X}" for b, a in ids) if ids else ""))

        for mode_name, mode, bus_tx in TESTS:
            print(f"\n=== {mode_name} ===")
            p.set_safety_mode(mode)
            time.sleep(0.2)
            h = p.health()
            print(f"  safety_mode={h.get('safety_mode', h.get('safety_model'))} faults={h.get('faults')}")
            for name, addr, payload, target in build_requests():
                p.can_recv()                                   # Puffer leeren
                try:
                    p.can_send(addr, isotp_sf(payload), bus_tx)
                    tx_err = None
                except Exception as e:
                    tx_err = f"{type(e).__name__}: {e}"
                frames = listen(p, beat, LISTEN_S, fc_target=target, bus_tx=bus_tx)
                echoed = any(b >= 128 and a == addr for _, b, a, _ in frames)
                # Antworten: jede 0x7xx-ID auf dem Sende-Bus, die nicht unser eigener Request ist
                responders = sorted({a for _, b, a, _ in frames if b == bus_tx and a != addr})
                if target is not None:
                    resp = isotp_payload(frames, target + VW_RX_OFFSET, bus_tx)
                    verdict = describe(resp, payload[0]) if resp is not None else \
                        f"keine Antwort von 0x{target + VW_RX_OFFSET:03X}"
                else:
                    verdict = ("Antworten von " + ", ".join(f"0x{a:03X}" for a in responders)
                               if responders else "keine Antwort")
                print(f"  {name}")
                print(f"    gesendet: {'FEHLER ' + tx_err if tx_err else ('ja (Echo)' if echoed else 'KEIN Echo')}"
                      f"  | {verdict}")
                extra = [a for a in responders if target is None or a != target + VW_RX_OFFSET]
                if target is not None and extra:
                    print(f"    weitere IDs auf Bus {bus_tx}: " + ", ".join(f"0x{a:03X}" for a in extra))
                for t, b, a, d in [f for f in frames if f[1] < 128][:4]:
                    print(f"      +{t:.3f}s bus{b} 0x{a:03X} {d.hex()}")
                results.append((mode_name, name, echoed, verdict))
    except KeyboardInterrupt:
        print("\nAbgebrochen.")
    finally:
        try:
            p.set_safety_mode(SAFETY_SILENT)
            p.close()
        except Exception:
            pass

    print("\n=== Zusammenfassung ===")
    for mode_name, name, echoed, verdict in results:
        print(f"  {mode_name:<29} {name:<30} {'Echo' if echoed else 'kein Echo':<9} {verdict}")
    print("\nDeutung:")
    print("  kein Echo                 -> Frame ging nicht raus (Modus/Relais/Firmware).")
    print("  (Kamera ist nur im ELM327-Modus an Bus 0 - in ALLOUTPUT trennt das Relais sie ab.)")
    print("  Kamera/EPS antworten, Radar nicht -> Diagnose geht hier, der Radar haengt an")
    print("                              einem anderen Bus (ACC_18 vom Gateway geroutet).")
    print("  niemand antwortet         -> Diagnose wird an diesem Bus-Segment nicht direkt")
    print("                              angenommen (nur ueber Gateway/OBD).")
    print("  Radar POSITIV/NEGATIV     -> Radar erreichbar; Problem liegt im Disable-Ablauf.")
    print("  Antwort nur bei 'ELM327 bus1 (OBD-Port)' -> Diagnose geht nur ueber OBD/Gateway;")
    print("                              Radar-Disable muesste ueber diesen Weg laufen.")
    print("  bus1 ohne Echo            -> an Bus 1 haengt nichts (z.B. keine OBD-Verbindung am Harness).")


if __name__ == "__main__":
    main()
