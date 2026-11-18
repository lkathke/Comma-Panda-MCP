#!/usr/bin/env python3
"""
Travel Assist ohne Lenkradtaste - virtuelle TA-Taste + gefaktes Hands-on.

Hintergrund (siehe CAN_SIGNALS.md, Abschnitt "Travel Assist ohne Lenkradtaste")
------------------------------------------------------------------------------
Original-Kette:  TA-Taste -> LIN -> Lenksaeule/Gateway -> GRA_ACC_01 (0x12B)
                 Bit 30 "GRA_TravelAssist" -> Frontkamera -> Status in TA_01 (0x26B)

Das Lenkrad hier hat KEINE TA-Taste, die Kamera meldet aber
TA_01.Travel_Assist_Available = 1. Dieses Script
  1. schickt der Kamera (Bus 2) zusaetzliche GRA_ACC_01-Frames mit gesetztem
     TA-Bit = virtuelle Taste. Technik wie openpilot create_acc_buttons_control:
     Felder vom Original kopieren, COUNTER = Original + 1, CRC neu (8H2F + Magic).
  2. probiert VARIANTEN der Lenkrad-Typfelder (GRA_ButtonTypeInfo, GRA_Typ468,
     GRA_Tip_Stufe_2, GRA_Codierung): Ein Lenkrad MIT TA-Taste meldet dort
     evtl. andere Werte, und die Kamera koennte das TA-Bit sonst ignorieren.
  3. faked das Hands-on-Signal KLR_01 (0x25D) des kapazitiven Lenkrads, das
     dieses Auto nicht hat (SYNTH-Modus aus klr_touch_emu.py).
  4. beobachtet TA_01 (Status / Request / Available + Rohbytes) und meldet
     jede Aenderung mit der gerade aktiven Variante.
  5. optional (--camera-passthrough, braucht --bench): leitet HCA_03 / LDW_02 /
     EA_02 der Kamera selbst ans Auto weiter. Ohne das blockt der Panda diese
     Kamera-Botschaften (check_relay) - TA koennte dann zwar "aktiv" werden,
     aber nie lenken.

TA_01-Werte (DBC): Status 0 disabled / 3 pre_ready / 2 ready / 4 enabled
                   Request 0 none / 1 error / 3 disable / 4 enable

Sicherheit
----------
* Erste Tests IM STAND (Zuendung an, P). Im Stand passiert bei TA nichts.
* Hands-on ist per Default ein TOTMANN: nur solange RB gedrueckt ist, meldet das
  Script "Haende dran". --klr sim (erfundene Werte) laeuft NUR im Stand und
  faellt ab > 1 km/h automatisch auf "keine Haende" zurueck.
* Gefaktes Hands-on hebelt die Haende-weg-Warnung aus -> beim Fahren Haende
  IMMER am Lenkrad, Fuss bremsbereit.
* Ctrl+C / B beendet sauber (KLR "keine Haende", Safety SILENT).

Controller (Xbox)
-----------------
  A  = TA-Taste kurz (300 ms)        Y  = TA-Taste lang (1,5 s)
  X  = naechste Variante            LB = vorherige Variante
  RB = (halten) Haende am Lenkrad    B  = Beenden

Beispiele
---------
  python scripts/travel_assist_test.py --selftest      # offline, ohne Panda
  python scripts/travel_assist_test.py --dry-run       # nur mitlesen
  python scripts/travel_assist_test.py                 # Controller-Test im Stand
  python scripts/travel_assist_test.py --auto          # alle Varianten automatisch
  python scripts/travel_assist_test.py --bench --camera-passthrough   # TA darf lenken
"""

from __future__ import annotations

import argparse
import csv
import datetime
import glob
import os
import re
import sys
import time

# ─── Konstanten ────────────────────────────────────────────────────────────────

BUS_CAR = 0
BUS_CAM = 2

MSG_GRA_ACC_01 = 0x12B
MSG_TA_01      = 0x26B
MSG_KLR_01     = 0x25D
MSG_KOMBI_01   = 0x30B
MSG_HCA_03     = 0x303
MSG_LDW_02     = 0x397
MSG_EA_02      = 0x1F0
MSG_ACC_19     = 0x300     # Radar: ACC_Status_ACC (208|3)
PASSTHROUGH_IDS = (MSG_HCA_03, MSG_LDW_02, MSG_EA_02)   # Kamera -> Auto, alle in der STOCK-TX-Liste

SAFETY_SILENT         = 0
SAFETY_VOLKSWAGEN_MEB = 34
FLAG_VW_BENCH_TEST    = 4

GRA_MAGIC = [0x6A, 0x38, 0xB4, 0x27, 0x22, 0xEF, 0xE1, 0xBB,
             0xF8, 0x80, 0x84, 0x49, 0xC7, 0x9E, 0x1E, 0x2B]

# GRA_ACC_01-Layout (vw_mqbevo_2024.dbc). (startbit, laenge), Intel.
GRA_FIELDS = {
    "GRA_Hauptschalter":          (12, 1),
    "GRA_Abbrechen":              (13, 1),
    "GRA_Typ_Hauptschalter":      (14, 1),
    "GRA_Limiter":                (15, 1),
    "GRA_Tip_Setzen":             (16, 1),
    "GRA_Tip_Hoch":               (17, 1),
    "GRA_Tip_Runter":             (18, 1),
    "GRA_Tip_Wiederaufnahme":     (19, 1),
    "GRA_Verstellung_Zeitluecke": (20, 2),
    "GRA_Codierung":              (22, 2),
    "GRA_Fehler":                 (24, 1),
    "GRA_Typ468":                 (25, 2),
    "GRA_Tip_Stufe_2":            (27, 1),
    "GRA_ButtonTypeInfo":         (28, 2),
    "GRA_TravelAssist":           (30, 1),
}
# Felder, die wir NIE vom Original uebernehmen (Set/Resume blockt die Safety ohne
# controls_allowed ohnehin, und wir wollen keine Fahrer-Tastendruecke verdoppeln).
GRA_ZERO = ("GRA_Tip_Setzen", "GRA_Tip_Hoch", "GRA_Tip_Runter",
            "GRA_Tip_Wiederaufnahme", "GRA_Verstellung_Zeitluecke", "GRA_TravelAssist")

TA_STATUS  = {0: "disabled", 2: "ready", 3: "pre_ready", 4: "ENABLED"}
TA_REQUEST = {0: "none", 1: "error", 3: "disable", 4: "ENABLE"}
ACC_STATUS = {0: "aus", 1: "init", 2: "standby", 3: "AKTIV", 4: "override", 5: "abschalt", 6: "fehler", 7: "FEHLER"}

SHORT_PRESS_S = 0.30
LONG_PRESS_S  = 1.50
AUTO_WAIT_S   = 3.0
KLR_PERIOD_S  = 0.05     # 20 Hz wie klr_touch_emu SYNTH
SIM_MAX_KMH   = 1.0      # --klr sim nur im Stand


# ─── Bits / CRC ────────────────────────────────────────────────────────────────

def sig(data: bytes, start: int, length: int) -> int:
    return (int.from_bytes(data, "little") >> start) & ((1 << length) - 1)


def _crc_lut() -> list[int]:
    lut = []
    for i in range(256):
        c = i
        for _ in range(8):
            c = ((c << 1) ^ 0x2F) & 0xFF if c & 0x80 else (c << 1) & 0xFF
        lut.append(c)
    return lut


_LUT = _crc_lut()


def gra_crc(data: bytes) -> int:
    """CRC-8H2F/AUTOSAR + VW-Magic fuer 0x12B. Verifiziert gegen 5896 echte Frames."""
    c = 0xFF
    for b in data[1:]:
        c = _LUT[c ^ b]
    c = _LUT[c ^ GRA_MAGIC[data[1] & 0x0F]]
    return c ^ 0xFF


def ta_payload(data: bytes) -> bytes:
    """TA_01 ohne CHECKSUM (Byte 0) und COUNTER (Byte 1, Bits 0-3) - nur echte Inhaltsaenderungen zaehlen."""
    return bytes([data[1] & 0xF0]) + bytes(data[2:])


def gra_decode(data: bytes) -> dict:
    out = {k: sig(data, s, n) for k, (s, n) in GRA_FIELDS.items()}
    out["COUNTER"] = data[1] & 0x0F
    return out


def gra_build(stock: dict, counter: int, ta: bool, overrides: dict) -> bytes:
    """GRA_ACC_01 bauen: Config-Felder vom Original, Tasten 0, TA-Bit, Variante drueber."""
    vals = dict(stock)
    for k in GRA_ZERO:
        vals[k] = 0
    vals.update(overrides)
    vals["GRA_TravelAssist"] = 1 if ta else 0
    v = 0
    for k, (s, n) in GRA_FIELDS.items():
        v |= (int(vals.get(k, 0)) & ((1 << n) - 1)) << s
    v |= (counter & 0x0F) << 8
    data = bytearray(v.to_bytes(8, "little"))
    data[0] = gra_crc(bytes(data))
    return bytes(data)


# ─── Varianten der Lenkrad-Typfelder ───────────────────────────────────────────

def build_variants() -> list[tuple[str, dict]]:
    """Variante 0 = Original-Lenkrad + TA-Bit. Danach je ein Feld veraendert.
    Original hier (Candump 06/2026): Typ_Hauptschalter=1, Codierung=2, Typ468=1,
    Tip_Stufe_2=1, ButtonTypeInfo=2."""
    v = [("Original + TA-Bit", {})]
    for x in (0, 1, 3):
        v.append((f"ButtonTypeInfo={x}", {"GRA_ButtonTypeInfo": x}))
    for x in (0, 2, 3):
        v.append((f"Typ468={x}", {"GRA_Typ468": x}))
    v.append(("Tip_Stufe_2=0", {"GRA_Tip_Stufe_2": 0}))
    v.append(("Typ_Hauptschalter=0", {"GRA_Typ_Hauptschalter": 0}))
    for x in (0, 1, 3):
        v.append((f"Codierung={x}", {"GRA_Codierung": x}))
    return v


# ─── Selbsttest (ohne Panda) ───────────────────────────────────────────────────

def selftest() -> int:
    """Prueft CRC/Packing gegen echte Frames aus den Candumps und
    simuliert die Injektion (Counter-Folge, TA-Bit, Varianten)."""
    here = os.path.dirname(os.path.abspath(__file__))
    files = sorted(glob.glob(os.path.join(here, "candump_*.log")))
    frames = []
    for f in files:
        for line in open(f, errors="ignore"):
            m = re.search(r"can0 12B#([0-9A-Fa-f]{16})", line)
            if m:
                frames.append(bytes.fromhex(m.group(1)))
    if not frames:
        print("Keine GRA_ACC_01-Frames in scripts/candump_*.log gefunden.")
        return 1

    fails = 0
    # 1) CRC + Roundtrip: Original dekodieren und 1:1 wieder bauen
    for d in frames:
        if gra_crc(d) != d[0]:
            fails += 1
        st = gra_decode(d)
        v = 0
        for k, (s, n) in GRA_FIELDS.items():
            v |= st[k] << s
        v |= st["COUNTER"] << 8
        rb = bytearray(v.to_bytes(8, "little"))
        rb[0] = gra_crc(bytes(rb))
        if bytes(rb) != d:
            fails += 1
    print(f"[1] CRC + Roundtrip gegen {len(frames)} echte Frames: "
          f"{'OK' if fails == 0 else f'{fails} FEHLER'}")

    # 2) Abgleich mit opendbc-Packer (falls installiert)
    try:
        from opendbc.can import CANPacker
        pk = CANPacker("vw_mqbevo")
        st = gra_decode(frames[len(frames) // 2])
        ours = gra_build(st, (st["COUNTER"] + 1) % 16, True, {})
        vals = {k: 0 for k in GRA_FIELDS}
        vals.update({k: st[k] for k in GRA_FIELDS if k not in GRA_ZERO})
        vals.update({"GRA_TravelAssist": 1, "COUNTER": (st["COUNTER"] + 1) % 16})
        ref = bytes(pk.make_can_msg("GRA_ACC_01", BUS_CAM, vals)[1])
        ok2 = ours == ref
        fails += 0 if ok2 else 1
        print(f"[2] Identisch mit opendbc-Packer (TA-Bit gesetzt): {'OK' if ok2 else 'FEHLER'}"
              f"   {ours.hex(' ')}")
    except ImportError:
        print("[2] opendbc nicht installiert - Packer-Abgleich uebersprungen")

    # 3) Injektion simulieren: jede Variante, Counter = Original + 1, TA-Bit an
    variants = build_variants()
    bad = 0
    for name, ov in variants:
        for d in frames[:200]:
            st = gra_decode(d)
            f = gra_build(st, (st["COUNTER"] + 1) % 16, True, ov)
            dec = gra_decode(f)
            if (gra_crc(f) != f[0] or dec["GRA_TravelAssist"] != 1
                    or dec["COUNTER"] != (st["COUNTER"] + 1) % 16
                    or any(dec[k] != x for k, x in ov.items())
                    or dec["GRA_Tip_Setzen"] or dec["GRA_Tip_Wiederaufnahme"]):
                bad += 1
    fails += bad
    print(f"[3] Injektion fuer {len(variants)} Varianten x 200 Frames: "
          f"{'OK' if bad == 0 else f'{bad} FEHLER'}")
    print("    Safety: Bits 16/19 (Set/Resume) immer 0 -> TX-Hook blockt nichts.")

    # 3b) TA_01-Vergleich: echte Frames vom 18.11. (nur CRC/Counter verschieden) = KEINE Reaktion
    same = [bytes.fromhex(h) for h in ("d808800000000000", "9a09800000000000", "0c0a800000000000",
                                       "a300800000000000", "560d800000000000")]
    diff = bytes.fromhex("9a09a00000000000")          # Byte 2 anders -> echte Aenderung
    ok_ta = (all(ta_payload(x) == ta_payload(same[0]) for x in same)
             and ta_payload(diff) != ta_payload(same[0]))
    fails += 0 if ok_ta else 1
    print(f"[4] TA_01-Vergleich ignoriert CRC/Counter, erkennt Inhaltsaenderung: {'OK' if ok_ta else 'FEHLER'}")

    # 5) Beispiel-Frames zeigen
    st = gra_decode(frames[0])
    print(f"\n    Original:        {frames[0].hex(' ')}   "
          f"(ButtonTypeInfo={st['GRA_ButtonTypeInfo']} Typ468={st['GRA_Typ468']} "
          f"Stufe2={st['GRA_Tip_Stufe_2']} Codierung={st['GRA_Codierung']})")
    for name, ov in variants[:4]:
        f = gra_build(st, (st["COUNTER"] + 1) % 16, True, ov)
        print(f"    {name:18s} {f.hex(' ')}")

    print("\nSELBSTTEST " + ("BESTANDEN" if fails == 0 else "FEHLGESCHLAGEN"))
    return 0 if fails == 0 else 1


# ─── Controller ────────────────────────────────────────────────────────────────

class Pad:
    A, B, X, Y, LB, RB = 0, 1, 2, 3, 4, 5

    def __init__(self):
        import pygame
        self.pg = pygame
        pygame.init()
        pygame.joystick.init()
        if pygame.joystick.get_count() == 0:
            raise RuntimeError("Kein Controller gefunden")
        self.joy = pygame.joystick.Joystick(0)
        self.joy.init()
        self.prev = [False] * 16

    def poll(self) -> tuple[set, set]:
        """-> (gerade gedrueckt (Flanke), aktuell gehalten)"""
        self.pg.event.pump()
        edges, held = set(), set()
        for i in range(min(16, self.joy.get_numbuttons())):
            b = bool(self.joy.get_button(i))
            if b:
                held.add(i)
                if not self.prev[i]:
                    edges.add(i)
            self.prev[i] = b
        return edges, held

    def close(self):
        self.pg.quit()


# ─── Main ──────────────────────────────────────────────────────────────────────

def main() -> None:
    ap = argparse.ArgumentParser(description="Travel Assist: virtuelle TA-Taste + Hands-on-Fake (VW MQB Evo)")
    ap.add_argument("--selftest", action="store_true", help="Offline-Pruefung gegen Candumps, kein Panda noetig.")
    ap.add_argument("--dry-run", action="store_true", help="Nur mitlesen: GRA_ACC_01, TA_01, KLR_01 anzeigen.")
    ap.add_argument("--auto", action="store_true",
                    help="Alle Varianten automatisch durchprobieren (kurz + lang druecken, je 3 s beobachten).")
    ap.add_argument("--auto-all", action="store_true", help="Mit --auto: nach erster Reaktion weitermachen.")
    ap.add_argument("--klr", choices=["hold", "sim", "on", "off"], default="hold",
                    help="Hands-on-Fake: hold = nur solange RB gehalten (Default, Totmann) | "
                         "sim = erfundene Werte, NUR im Stand | on = dauerhaft, NUR im Stand | off = kein KLR_01.")
    ap.add_argument("--gra-bus", choices=["cam", "car", "both"], default="cam",
                    help="Wohin die virtuelle Taste geht. cam = Bus 2 / Kamera (Default).")
    ap.add_argument("--press-only", action="store_true",
                    help="Nur waehrend des Tastendrucks injizieren (Default: dauerhaft, wie ein echtes TA-Lenkrad).")
    ap.add_argument("--variant", type=int, default=0, help="Start-Variante (Index, s. Liste beim Start).")
    ap.add_argument("--bench", action="store_true",
                    help="BENCH_TEST-Flag (gepatchte FW): controls_allowed erzwungen. Noetig fuer --camera-passthrough.")
    ap.add_argument("--camera-passthrough", action="store_true",
                    help="HCA_03/LDW_02/EA_02 der Kamera selbst ans Auto weiterleiten, damit TA lenken KANN.")
    args = ap.parse_args()

    if args.selftest:
        sys.exit(selftest())
    if args.camera_passthrough and not args.bench:
        sys.exit("--camera-passthrough braucht --bench (sonst blockt die Safety HCA_03 ohne controls_allowed).")

    variants = build_variants()
    vi = max(0, min(len(variants) - 1, args.variant))

    try:
        from panda import Panda
    except ImportError:
        sys.exit("pandacan nicht gefunden -- bitte: pip install pandacan")
    from klr_touch_emu import build_klr01, SimulatedSensor   # gleiche KLR-Logik wie Script 6
    from opendbc.can import CANPacker
    packer = CANPacker("vw_mqbevo")

    pad = None
    if not args.dry_run and not args.auto:
        try:
            pad = Pad()
        except Exception as e:
            sys.exit(f"{e}. Ohne Controller: --auto oder --dry-run.")
    elif args.auto and args.klr == "hold":
        try:
            pad = Pad()          # fuer RB-Totmann auch im Auto-Modus
        except Exception:
            print("Kein Controller: --auto mit --klr hold -> KLR meldet 'keine Haende'.")
            print("  Fuer einen Test im Stand: --klr sim oder --klr on")

    print("Verbinde Panda ...")
    try:
        p = Panda()
    except Exception as e:
        sys.exit(f"Kein Panda gefunden ({e}). USB/Harness/Zuendung pruefen; nur ein Script gleichzeitig!")
    p.set_can_speed_kbps(BUS_CAR, 500)
    p.set_can_speed_kbps(BUS_CAM, 500)

    # ── Survey (silent) ───────────────────────────────────────────────────────
    p.set_safety_mode(SAFETY_SILENT)
    print("  Hoere 1,5 s mit (read-only) ...")
    stock = None
    ta = None
    klr_seen = {0: False, 2: False}
    hca_cam = False
    acc_st = None
    t_end = time.monotonic() + 1.5
    while time.monotonic() < t_end:
        p.send_heartbeat()
        for addr, data, bus in (p.can_recv() or []):
            data = bytes(data)
            if addr == MSG_GRA_ACC_01 and bus == BUS_CAR and len(data) >= 8:
                stock = gra_decode(data)
            elif addr == MSG_TA_01 and len(data) >= 8:
                ta = data
            elif addr == MSG_KLR_01 and bus in klr_seen:
                klr_seen[bus] = True
            elif addr == MSG_ACC_19 and bus == BUS_CAR and len(data) >= 27:
                acc_st = sig(data, 208, 3)
            elif addr == MSG_HCA_03 and bus in (BUS_CAR, BUS_CAM):
                hca_cam = True
        time.sleep(0.01)

    if stock is None:
        p.set_safety_mode(SAFETY_SILENT)
        sys.exit("Kein GRA_ACC_01 auf Bus 0 - Zuendung an? Harness richtig?")
    print(f"    GRA_ACC_01 Original: ButtonTypeInfo={stock['GRA_ButtonTypeInfo']} "
          f"Typ468={stock['GRA_Typ468']} Stufe2={stock['GRA_Tip_Stufe_2']} "
          f"Codierung={stock['GRA_Codierung']} Typ_HS={stock['GRA_Typ_Hauptschalter']} "
          f"TA-Bit={stock['GRA_TravelAssist']}  (Hauptschalter ist ein Taster)")
    if ta is not None:
        print(f"    TA_01: Status={TA_STATUS.get(sig(ta,13,3), sig(ta,13,3))} "
              f"Request={TA_REQUEST.get(sig(ta,19,3), sig(ta,19,3))} "
              f"Available={sig(ta,23,1)}   raw {ta.hex(' ')}")
    else:
        print("    TA_01: NICHT gesehen (Kamera an? TA codiert?)")
    print(f"    ACC (ACC_19): {ACC_STATUS.get(acc_st, 'nicht gesehen') if acc_st is not None else 'nicht gesehen'}"
          + ("   -> fuer TA vermutlich mind. 'standby' noetig (ACC-Taste, Fahrstufe D)" if acc_st in (None, 0, 1) else ""))
    print(f"    KLR_01 vom Auto: {'ja (!)' if klr_seen[0] else 'nein -> SYNTH'}"
          f"{'   KLR_01 auf Bus 2 (!)' if klr_seen[2] else ''}")
    print(f"    HCA_03 der Kamera aktiv: {'ja - Lane Assist ist AN' if hca_cam else 'nein'}")
    if klr_seen[0]:
        print("    WARNUNG: Auto sendet selbst KLR_01 -> unser Fake wuerde kollidieren. --klr off empfohlen.")

    if args.dry_run:
        print("\n--dry-run: lese weiter mit (Ctrl+C beendet) ...")
        print("  Jetzt am Lenkrad ACC an/aus, SET, RES druecken -> wir sehen, welche Bits kommen.")
        last = None
        last_gra = None
        last_acc = acc_st
        try:
            while True:
                p.send_heartbeat()
                for addr, data, bus in (p.can_recv() or []):
                    if addr == MSG_TA_01:
                        d = bytes(data)
                        if last is None or ta_payload(d) != ta_payload(last):
                            print(f"  {time.strftime('%H:%M:%S')} TA_01 bus{bus} "
                                  f"Status={TA_STATUS.get(sig(d,13,3), sig(d,13,3))} "
                                  f"Req={TA_REQUEST.get(sig(d,19,3), sig(d,19,3))} "
                                  f"Avail={sig(d,23,1)}  {d.hex(' ')}")
                            last = d
                    elif addr == MSG_ACC_19 and bus == BUS_CAR and len(data) >= 27:
                        st = sig(bytes(data), 208, 3)
                        if st != last_acc:
                            print(f"  {time.strftime('%H:%M:%S')} ACC -> {ACC_STATUS.get(st, st)}")
                            last_acc = st
                    elif addr == MSG_GRA_ACC_01 and bus == BUS_CAR and len(data) >= 8:
                        g = gra_decode(bytes(data))
                        g.pop("COUNTER")
                        if g != last_gra:
                            on = [k.replace("GRA_", "") for k, v in g.items() if v and k not in
                                  ("GRA_Typ_Hauptschalter", "GRA_Codierung", "GRA_Typ468",
                                   "GRA_Tip_Stufe_2", "GRA_ButtonTypeInfo")]
                            print(f"  {time.strftime('%H:%M:%S')} GRA_ACC_01: {', '.join(on) or '(keine Taste)'}"
                                  f"   raw {bytes(data).hex(' ')}")
                            last_gra = g
                time.sleep(0.01)
        except KeyboardInterrupt:
            pass
        p.set_safety_mode(SAFETY_SILENT)
        p.close()
        return

    # ── Safety scharf ─────────────────────────────────────────────────────────
    param = FLAG_VW_BENCH_TEST if args.bench else 0
    p.set_safety_mode(SAFETY_VOLKSWAGEN_MEB, param)
    h = p.health()
    if h.get("safety_mode", h.get("safety_model", 0)) != SAFETY_VOLKSWAGEN_MEB:
        p.close()
        sys.exit("VOLKSWAGEN_MEB (34) konnte nicht gesetzt werden.")
    print(f"\n  Safety: VOLKSWAGEN_MEB (param={param}{' BENCH' if args.bench else ''})")
    if not args.camera_passthrough:
        print("  HINWEIS: HCA_03/LDW_02/EA_02 der Kamera werden jetzt vom Panda geblockt")
        print("           (Lane-Assist-Anzeige weg). TA kann aktiv werden, aber nicht lenken.")
    else:
        print("  Kamera-Passthrough AN: HCA_03/LDW_02/EA_02 werden ans Auto weitergereicht.")

    gra_busses = {"cam": [BUS_CAM], "car": [BUS_CAR], "both": [BUS_CAM, BUS_CAR]}[args.gra_bus]
    print(f"  Virtuelle TA-Taste auf: {', '.join('Bus 2 (Kamera)' if b == 2 else 'Bus 0 (Auto)' for b in gra_busses)}"
          f"  | Injektion: {'nur beim Druecken' if args.press_only else 'dauerhaft'}")
    print(f"  Hands-on (KLR_01): {args.klr}")
    print("\n  Varianten:")
    for i, (n, _) in enumerate(variants):
        print(f"    [{i:2d}] {n}")
    if pad:
        print("\n  A=TA kurz  Y=TA lang  X/LB=Variante +/-  RB halten=Haende dran  B=Ende")

    log_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs")
    os.makedirs(log_dir, exist_ok=True)
    log_path = os.path.join(log_dir, f"talog_{datetime.datetime.now():%Y%m%d_%H%M%S}.csv")
    log_f = open(log_path, "w", newline="")
    logw = csv.writer(log_f)
    logw.writerow(["t", "event", "variant", "ta_pressed", "hands_on", "kmh",
                   "ta_status", "ta_request", "ta_available", "ta_raw", "gra_sent_hex", "acc_status"])
    print(f"  Log: {log_path}\n")

    sim = SimulatedSensor("grip") if args.klr == "sim" else None
    t0 = time.monotonic()
    hb_t = klr_t = 0.0
    klr_counter = 0
    press_until = 0.0
    kmh = 0.0
    ta_last = ta
    gra_last_sent = b""
    pass_cnt = 0
    ta_frames = 0                       # gesendete GRA-Frames mit TA-Bit = 1
    main_last = stock["GRA_Hauptschalter"]
    reactions = []

    # Auto-Ablauf: Liste von (variante, druckdauer)
    auto_plan = [(i, d) for i in range(len(variants)) for d in (SHORT_PRESS_S, LONG_PRESS_S)] if args.auto else []
    auto_next = time.monotonic() + 2.0
    auto_reacted_at = None

    def log(event: str, hands: bool):
        d = ta_last or bytes(8)
        logw.writerow([f"{time.monotonic() - t0:.3f}", event, variants[vi][0],
                       int(time.monotonic() < press_until), int(hands), f"{kmh:.1f}",
                       sig(d, 13, 3), sig(d, 19, 3), sig(d, 23, 1), d.hex(), gra_last_sent.hex(),
                       acc_st if acc_st is not None else ""])

    hands_on = False
    try:
        while True:
            now = time.monotonic()
            if now - hb_t > 0.2:
                p.send_heartbeat()
                hb_t = now

            # ── Controller ────────────────────────────────────────────────────
            held = set()
            if pad:
                edges, held = pad.poll()
                if Pad.B in edges:
                    break
                if Pad.X in edges:
                    vi = (vi + 1) % len(variants); print(f"\n  -> Variante [{vi}] {variants[vi][0]}"); log("variant", hands_on)
                if Pad.LB in edges:
                    vi = (vi - 1) % len(variants); print(f"\n  -> Variante [{vi}] {variants[vi][0]}"); log("variant", hands_on)
                if Pad.A in edges:
                    press_until = now + SHORT_PRESS_S; log("press_short", hands_on)
                if Pad.Y in edges:
                    press_until = now + LONG_PRESS_S; log("press_long", hands_on)

            # ── Auto-Modus ────────────────────────────────────────────────────
            if args.auto and now >= auto_next:
                if not auto_plan or (auto_reacted_at and not args.auto_all):
                    break
                vi, dur = auto_plan.pop(0)
                press_until = now + dur
                print(f"\n  AUTO: Variante [{vi}] {variants[vi][0]}  druecke {dur:.1f} s")
                log("auto_press", hands_on)
                auto_next = now + dur + AUTO_WAIT_S

            pressed = now < press_until

            # ── Hands-on bestimmen (fail-safe) ────────────────────────────────
            standstill = kmh < SIM_MAX_KMH
            if args.klr == "off":
                hands_on, touch, zones = False, 0.0, (1.0, 1.0, 1.0)
            elif args.klr == "hold":
                hands_on = Pad.RB in held
                touch, zones = (0.85 if hands_on else 0.0), (1.0, 1.0, 1.0)
            elif args.klr == "on":
                hands_on = standstill
                touch, zones = (0.85 if hands_on else 0.0), (1.0, 1.0, 1.0)
            else:  # sim
                touch, _ = sim.read()
                hands_on = standstill and touch > 0
                zones = sim.zone_scale()
                if not hands_on:
                    touch = 0.0

            # ── Empfangen + reagieren ─────────────────────────────────────────
            for addr, data, bus in (p.can_recv() or []):
                if bus >= 128:
                    continue                       # eigene TX-Echos
                data = bytes(data)
                if addr == MSG_GRA_ACC_01 and bus == BUS_CAR and len(data) >= 8:
                    stock = gra_decode(data)
                    if pressed or not args.press_only:
                        f = gra_build(stock, (stock["COUNTER"] + 1) % 16, pressed, variants[vi][1])
                        for b in gra_busses:
                            p.can_send(MSG_GRA_ACC_01, f, b)
                        gra_last_sent = f
                        if pressed:
                            ta_frames += 1
                    if stock["GRA_Hauptschalter"] != main_last:
                        main_last = stock["GRA_Hauptschalter"]
                        print(f"\n  GRA_Hauptschalter -> {main_last}")
                        log("hauptschalter", hands_on)
                elif addr == MSG_TA_01 and len(data) >= 8:
                    changed = ta_last is None or ta_payload(data) != ta_payload(ta_last)
                    old = ta_last
                    ta_last = data
                    if changed:
                        msg = (f"TA_01 Status={TA_STATUS.get(sig(data,13,3), sig(data,13,3))} "
                               f"Req={TA_REQUEST.get(sig(data,19,3), sig(data,19,3))} "
                               f"Avail={sig(data,23,1)}  raw {data.hex(' ')}")
                        if old is not None:
                            print(f"\n  *** {time.strftime('%H:%M:%S')} REAKTION bei [{vi}] {variants[vi][0]} "
                                  f"(Taste {'gedrueckt' if pressed else 'los'}, Haende {'dran' if hands_on else 'weg'}): {msg}")
                            reactions.append((vi, variants[vi][0], msg))
                            auto_reacted_at = auto_reacted_at or now
                        log("ta_change", hands_on)
                elif addr == MSG_KOMBI_01 and bus == BUS_CAR and len(data) >= 8:
                    kmh = sig(data, 48, 10) * 0.32
                elif addr == MSG_ACC_19 and bus == BUS_CAR and len(data) >= 27:
                    st = sig(data, 208, 3)
                    if st != acc_st:
                        acc_st = st
                        print(f"\n  ACC -> {ACC_STATUS.get(st, st)}")
                        log("acc_status", hands_on)
                elif args.camera_passthrough and bus == BUS_CAM and addr in PASSTHROUGH_IDS:
                    p.can_send(addr, data, BUS_CAR)  # unveraendert (eigene CRC/Counter der Kamera)
                    pass_cnt += 1

            # ── KLR_01 (SYNTH, 20 Hz, Kamera + Auto wie klr_touch_emu) ─────────
            if args.klr != "off" and now - klr_t >= KLR_PERIOD_S:
                klr_t = now
                klr_counter = (klr_counter + 1) % 16
                for b in (BUS_CAM, BUS_CAR):
                    m = build_klr01(packer, b, klr_counter, touch, None, zone_scale=zones)
                    p.can_send(m[0], m[1], m[2])

            d = ta_last or bytes(8)
            print(f"\r  [{vi:2d}] {variants[vi][0][:20]:20s} | TA-Taste {'##' if pressed else '--'} | "
                  f"Haende {'DRAN' if hands_on else 'weg '} | {kmh:5.1f} km/h | ACC {ACC_STATUS.get(acc_st, '?'):8s} | "
                  f"TA {TA_STATUS.get(sig(d,13,3), sig(d,13,3)):9s} req={TA_REQUEST.get(sig(d,19,3), sig(d,19,3)):7s} "
                  f"avail={sig(d,23,1)} | TA-Frames {ta_frames}"
                  + (f" | pass {pass_cnt}" if args.camera_passthrough else "") + "   ",
                  end="", flush=True)
            time.sleep(0.003)

    except KeyboardInterrupt:
        pass
    finally:
        print("\n\nStoppe ...")
        try:
            for _ in range(3):                      # sauber "keine Haende"
                klr_counter = (klr_counter + 1) % 16
                for b in (BUS_CAM, BUS_CAR):
                    m = build_klr01(packer, b, klr_counter, 0.0, None)
                    p.can_send(m[0], m[1], m[2])
                time.sleep(0.05)
        except Exception:
            pass
        try:
            h = p.health()
            blocked = h.get("safety_tx_blocked", "?")
            print(f"  Safety-TX geblockt: {blocked}   Faults: {h.get('faults', '?')}")
        except Exception:
            pass
        try:
            p.set_safety_mode(SAFETY_SILENT)
            p.close()
        except Exception:
            pass
        log_f.close()
        if pad:
            pad.close()
        print(f"  Log: {log_path}")
        print(f"  Gesendete GRA-Frames mit TA-Bit: {ta_frames}"
              + (f"   Kamera-Passthrough-Frames: {pass_cnt}" if args.camera_passthrough else ""))
        if reactions:
            print("\n  REAKTIONEN von TA_01:")
            for i, n, m in reactions:
                print(f"    [{i:2d}] {n:20s} {m}")
        else:
            print("\n  Keine Aenderung an TA_01 gesehen.")


if __name__ == "__main__":
    main()
