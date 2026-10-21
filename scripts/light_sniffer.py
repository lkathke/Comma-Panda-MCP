#!/usr/bin/env python3
"""
Licht-/Fernlicht-Sniffer — NUR MITLESEN, sendet NICHTS.

Zweck: herausfinden, welche CAN-Nachricht die Kamera fuer den Fernlicht-
assistenten (FLA) schickt und wie das Fernlicht-Kommando aussieht.

Betrieb: Panda im SILENT-Modus. Das Relais bleibt OFFEN -> Kamera und Auto
sind direkt verbunden und funktionieren voellig normal. Der Panda haengt nur
als Mithoerer an beiden Seiten (Bus 0 = Auto, Bus 2 = Kamera). Es wird KEIN
einziger Frame gesendet, keine Safety-Freigabe, kein Eingriff.

So findest du das Fernlicht-Signal:
  1. Dunkelheit / Tiefgarage, Fernlichtautomat im Auto EIN (Hebel/Menue).
  2. Dieses Script starten. Es lernt ~3 s lang den Ruhezustand ("Baseline").
  3. Fernlichtautomat ausloesen (dunkel genug -> Auto schaltet Fernlicht an;
     Hand vor die Kamera / entgegenkommendes Auto -> wieder aus). Oder den
     Blinkerhebel Richtung Fernlicht ziehen.
  4. Das Script zeigt JEDE geaenderte Nachricht mit Bus, ID und welche Bytes/
     Bits sich geaendert haben. Die bekannten Licht-IDs werden benannt.

Alles wird zusaetzlich nach scripts/logs/lightlog_*.csv geschrieben (jede
geaenderte Nachricht mit Zeitstempel), damit man es hinterher auswerten kann.

Verwendung:
    python scripts/light_sniffer.py                 # beide Busse, Fokus Bus 2
    python scripts/light_sniffer.py --bus 2         # nur Kamera-Bus
    python scripts/light_sniffer.py --only 0x645    # nur eine ID beobachten
    python scripts/light_sniffer.py --all           # jede geaenderte ID zeigen
                                                     # (nicht nur Licht-Verdacht)
"""

from __future__ import annotations

import argparse
import csv
import datetime
import os
import sys
import time

BUS_CAR = 0
BUS_CAM = 2
BASELINE_S = 3.0

# Bekannte licht-relevante IDs (vw_mqbevo.dbc). Dezimal-ID in Klammern.
KNOWN_LIGHT_IDS = {
    0x3D4: "0x3D4 (980) BH_Fernlicht / Blinkerhebel",
    0x3D5: "0x3D5 (981) Licht_Anf_01 (Licht-Anforderung)",
    0x3D6: "0x3D6 (982) Licht_hinten_01",
    0x645: "0x645 (1605) FLA_01  <-- Fernlichtassistent (Kamera)",
    0x658: "0x658 (1624) Licht_vorne_01",
    0x65A: "0x65A (1626) BCM_01",
}

# IDs, die erfahrungsgemaess staendig zappeln (Zaehler/Zeit) und beim Sniffen
# nur stoeren. Werden ohne --all ausgeblendet.
NOISE_IDS = {0x0FD, 0x10B, 0x101, 0x3BE, 0x09F, 0x13D, 0x14D}


def changed_bits(old: bytes, new: bytes) -> str:
    """Zeigt geaenderte Bytes als 'idx:alt->neu' plus gesetzte/geloeschte Bits."""
    parts = []
    for i in range(max(len(old), len(new))):
        a = old[i] if i < len(old) else 0
        b = new[i] if i < len(new) else 0
        if a != b:
            diff = a ^ b
            set_bits = [str(bit) for bit in range(8) if (b & (1 << bit)) and (diff & (1 << bit))]
            clr_bits = [str(bit) for bit in range(8) if (a & (1 << bit)) and (diff & (1 << bit))]
            marks = ""
            if set_bits:
                marks += " +bit" + ",".join(set_bits)
            if clr_bits:
                marks += " -bit" + ",".join(clr_bits)
            parts.append(f"B{i}:{a:02X}->{b:02X}{marks}")
    return "  ".join(parts)


def main() -> None:
    parser = argparse.ArgumentParser(description="Licht-/Fernlicht-Sniffer (nur mitlesen)")
    parser.add_argument("--bus", type=int, choices=[0, 2], default=None,
                        help="Nur diesen Bus beobachten (0=Auto, 2=Kamera). Default: beide.")
    parser.add_argument("--only", type=lambda s: int(s, 0), default=None, metavar="ID",
                        help="Nur diese CAN-ID beobachten, z.B. 0x645.")
    parser.add_argument("--all", action="store_true",
                        help="Jede geaenderte ID zeigen, nicht nur licht-verdaechtige.")
    parser.add_argument("--baseline", type=float, default=BASELINE_S,
                        help=f"Lernzeit fuer den Ruhezustand in s (Default {BASELINE_S}).")
    parser.add_argument("--controller", action="store_true",
                        help="Abschnitte per Xbox-Controller: A startet eine Aufnahme (jetzt "
                             "Fernlicht ausloesen), B beendet sie. Am Ende werden die "
                             "GEMEINSAMKEITEN aller Abschnitte gesucht (welche Nachricht/Byte "
                             "sich in JEDEM Abschnitt aendert).")
    args = parser.parse_args()

    try:
        from panda import Panda
    except ImportError:
        sys.exit("pandacan nicht gefunden -- bitte: pip install pandacan")

    print("Licht-/Fernlicht-Sniffer  —  NUR MITLESEN, es wird nichts gesendet.\n")

    joy = None
    if args.controller:
        try:
            import pygame
        except ImportError:
            sys.exit("pygame nicht gefunden -- bitte: pip install pygame  (oder ohne --controller)")
        pygame.init()
        pygame.joystick.init()
        if pygame.joystick.get_count() == 0:
            pygame.quit()
            sys.exit("Kein Controller gefunden! (oder ohne --controller starten)")
        joy = pygame.joystick.Joystick(0)
        joy.init()
        print(f"  Controller: {joy.get_name()}")

    try:
        p = Panda()
    except Exception as e:
        sys.exit(f"Kein Panda gefunden ({e}). USB/Harness pruefen, Zuendung an?")

    # SILENT: Relais offen, Panda hoert nur mit. Kein TX, kein Eingriff.
    p.set_safety_mode(0)   # SAFETY_SILENT
    for b in (0, 1, 2):
        try:
            p.set_can_speed_kbps(b, 500)
        except Exception:
            pass
    print(f"  Panda {p.get_version()}  (SILENT, Relais offen — Auto faehrt normal)")

    watch_bus = None if args.bus is None else args.bus
    print("  Beobachte: " + (f"nur ID 0x{args.only:03X}" if args.only is not None else
          (f"Bus {watch_bus}" if watch_bus is not None else "Bus 0 (Auto) + Bus 2 (Kamera)")))
    print(f"  Lerne {args.baseline:.0f} s Ruhezustand — Auto in Ruhe lassen ...")

    log_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs")
    os.makedirs(log_dir, exist_ok=True)
    log_path = os.path.join(log_dir, f"lightlog_{datetime.datetime.now():%Y%m%d_%H%M%S}.csv")
    log_f = open(log_path, "w", newline="")
    logw = csv.writer(log_f)
    logw.writerow(["t", "segment", "bus", "id_hex", "id_dec", "name", "data_hex", "changed"])

    def want(bus: int, arb_id: int) -> bool:
        if args.only is not None:
            return arb_id == args.only
        if watch_bus is not None and bus != watch_bus:
            return False
        if not args.all:
            if arb_id in NOISE_IDS:
                return False
        return True

    # Zustand je (bus, id)
    last: dict[tuple[int, int], bytes] = {}
    change_count: dict[tuple[int, int], int] = {}
    t_start = time.monotonic()

    # Controller-Abschnitte: pro Abschnitt der Startwert je Nachricht + beobachtete Aenderungen
    seg_active = False
    seg_idx = 0
    seg_base: dict[tuple[int, int], bytes] = {}   # Werte beim A-Druck
    seg_changed: dict[tuple[int, int], set] = {}  # (bus,id) -> geaenderte Byte-Indizes im Abschnitt
    seg_values: dict[tuple[int, int], bytes] = {} # letzter abweichender Wert im Abschnitt
    segments: list[dict] = []                     # je Abschnitt: {changed:{key:set}, base, val}
    a_prev = b_prev = False

    def src_of(bus):
        return "Kamera" if bus == BUS_CAM else ("Auto" if bus == BUS_CAR else f"Bus{bus}")

    try:
        # ── Baseline lernen ────────────────────────────────────────────────
        deadline = t_start + args.baseline
        while time.monotonic() < deadline:
            for arb_id, data, bus in (p.can_recv() or []):
                if want(bus, arb_id):
                    last[(bus, arb_id)] = bytes(data)
            time.sleep(0.002)
        print(f"  Baseline fertig: {len(last)} verschiedene Nachrichten gelernt.")
        if joy is not None:
            print("\n  A = Aufnahme starten (dann Fernlicht ausloesen), B = Aufnahme beenden.")
            print("  Mehrere Abschnitte moeglich. Ctrl+C -> Gemeinsamkeiten aller Abschnitte.\n")
        else:
            print("\n  JETZT Fernlicht ausloesen (oder Blinkerhebel Richtung Fernlicht).")
            print("  Geaenderte Nachrichten erscheinen hier. Ctrl+C beendet.\n")

        # ── Live-Loop ──────────────────────────────────────────────────────
        while True:
            # Controller-Tasten (A startet, B beendet Abschnitt)
            if joy is not None:
                import pygame
                pygame.event.pump()
                a_now, b_now = joy.get_button(0), joy.get_button(1)
                if a_now and not a_prev and not seg_active:
                    seg_active = True
                    seg_idx += 1
                    seg_base = dict(last)          # aktueller Stand = Referenz
                    seg_changed = {}
                    seg_values = {}
                    print(f"\n=== Abschnitt {seg_idx} AUFNAHME (A) — jetzt Fernlicht ausloesen ===", flush=True)
                if b_now and not b_prev and seg_active:
                    seg_active = False
                    segments.append({"idx": seg_idx, "changed": seg_changed, "val": dict(seg_values),
                                     "base": {k: seg_base.get(k) for k in seg_changed}})
                    ch = ", ".join(f"{src_of(b)} 0x{i:03X}" for (b, i) in seg_changed) or "nichts"
                    print(f"=== Abschnitt {seg_idx} ENDE (B) — geaendert: {ch} ===\n", flush=True)
                a_prev, b_prev = a_now, b_now

            for arb_id, data, bus in (p.can_recv() or []):
                if not want(bus, arb_id):
                    continue
                data = bytes(data)
                key = (bus, arb_id)
                prev = last.get(key)
                last[key] = data

                # Abschnitts-Tracking: Abweichung vom Wert bei A-Druck
                if seg_active:
                    base = seg_base.get(key)
                    if base is not None and data != base:
                        idxs = {i for i in range(max(len(base), len(data)))
                                if (base[i] if i < len(base) else 0) != (data[i] if i < len(data) else 0)}
                        seg_changed.setdefault(key, set()).update(idxs)
                        seg_values[key] = data

                if prev is None or data == prev:
                    continue
                diff = changed_bits(prev, data)
                change_count[key] = change_count.get(key, 0) + 1
                rel = time.monotonic() - t_start
                name = KNOWN_LIGHT_IDS.get(arb_id, "")
                tag = "  <<< LICHT" if arb_id in KNOWN_LIGHT_IDS else ""
                head = f"[{rel:7.2f}s] {src_of(bus):6} 0x{arb_id:03X} ({arb_id:4d})"
                if name:
                    head += f"  {name}"
                # In der Live-Anzeige ohne Controller alles zeigen; mit Controller nur
                # waehrend einer Aufnahme (sonst wird es beim Fahren unuebersichtlich).
                if joy is None or seg_active:
                    print(f"{head}{tag}")
                    print(f"           {diff}")
                    print(f"           neu: {data.hex()}")
                logw.writerow([f"{rel:.3f}", (seg_idx if seg_active else 0), bus,
                               f"0x{arb_id:03X}", arb_id, name, data.hex(), diff])
                log_f.flush()
            time.sleep(0.002)

    except KeyboardInterrupt:
        print("\n\nStoppe.")
        if segments:
            # GEMEINSAMKEITEN: welche (bus,id,byte) aenderten sich in JEDEM Abschnitt?
            print(f"\n=== {len(segments)} Abschnitte — Gemeinsamkeiten ===")
            common = None
            for seg in segments:
                triples = {(b, i, byte) for (b, i), bytes_set in seg["changed"].items() for byte in bytes_set}
                common = triples if common is None else (common & triples)
            if common:
                print("  In JEDEM Abschnitt geaendert (heisseste Kandidaten):")
                for (bus, arb_id, byte) in sorted(common):
                    name = KNOWN_LIGHT_IDS.get(arb_id, "")
                    tag = "  <<< LICHT" if arb_id in KNOWN_LIGHT_IDS else ""
                    vals = []
                    for seg in segments:
                        base = seg["base"].get((bus, arb_id))
                        val = seg["val"].get((bus, arb_id))
                        if base is not None and val is not None:
                            vals.append(f"{base[byte]:02X}->{val[byte]:02X}")
                    print(f"  {src_of(bus):6} 0x{arb_id:03X} ({arb_id:4d}) Byte {byte}: "
                          f"{'  '.join(vals)}  {name}{tag}")
            else:
                print("  Keine ID aenderte sich in ALLEN Abschnitten.")
            # Pro Abschnitt, was sich jeweils aenderte (zur Kontrolle)
            print("\n  Pro Abschnitt geaenderte IDs:")
            for seg in segments:
                ids = ", ".join(f"{src_of(b)} 0x{i:03X}" for (b, i) in sorted(seg["changed"]))
                print(f"    Abschnitt {seg['idx']}: {ids or 'nichts'}")
        elif change_count:
            print("\n=== Zusammenfassung: geaenderte Nachrichten (Haeufigkeit) ===")
            for (bus, arb_id), n in sorted(change_count.items(), key=lambda kv: -kv[1]):
                name = KNOWN_LIGHT_IDS.get(arb_id, "")
                tag = "  <<< LICHT" if arb_id in KNOWN_LIGHT_IDS else ""
                print(f"  {src_of(bus):6} 0x{arb_id:03X} ({arb_id:4d})  {n:4d}x  {name}{tag}")
            print("\n  Wenige Aenderungen genau beim Fernlicht-Ausloesen = heisser Kandidat.")
            print("  Dauernd zappelnde IDs sind meist Zaehler/Zeit (mit --all zu sehen).")
    finally:
        if joy is not None:
            try:
                import pygame
                pygame.quit()
            except Exception:
                pass
        try:
            log_f.close()
            print(f"Log gespeichert: {log_path}")
        except Exception:
            pass
        try:
            p.set_safety_mode(0)
            p.close()
        except Exception:
            pass
        print("Getrennt.")


if __name__ == "__main__":
    main()
