#!/usr/bin/env python3
"""
Xbox-Controller → HCA_03 Lenktest für VW MQB Evo
(SEAT_LEON_MK4: Cupra Leon 2021 / SEAT Leon 2020-25; Golf 8 / VOLKSWAGEN_GOLF_MK8)

Was dieses Script sendet
────────────────────────
  NUR HCA_03 (Lenkung). Kein EA_01/EA_02, kein KLR_01.
  Grund: Der infinitecable2-Fork sendet für MEB/MQB_EVO ebenfalls KEIN EA. Die
  EA-Inaktivitäts-Mitigation läuft im Fork nur über KLR_01 (kapazitiver Lenkrad-
  Touch) — und nur bei Fahrzeugen mit kapazitivem Lenkrad (STOCK_KLR_PRESENT).
  Dieser Cupra hat keins → es muss nichts gesendet werden außer HCA_03.

  Die Lenkkraft wird gerampt wie im Fork (carcontroller.py): Start bei
  STEERING_POWER_MIN, max. STEERING_POWER_STEP pro Frame, im Stillstand nur MIN.
  Ein sofortiger Kraft-Sprung würde die EPS auf HCA-Status 4 ("rejected") werfen.

Sicherheits-Modus (--bench / kein Flag / --alloutput)
───────────────────────────────────────────────────────
Standard (kein Flag) — Kamera angeschlossen:
  SAFETY_VOLKSWAGEN_MEB (34).  check_relay aktiv → Kamera-HCA_03 geblockt sobald wir senden.
  controls_allowed = true erst wenn ACC im Fahrzeug aktiv ist (Motor_51 Status 3/4/5).
  Kamera-Seitenassistent (Lane Assist) MUSS aus sein, sonst Relay-Konflikt bei HCA_03.
  → Fahren mit aktivem ACC nötig (ACC engagiert).

--bench (Stand-Test MIT angeschlossener Kamera — braucht gepatchte Firmware!):
  SAFETY_VOLKSWAGEN_MEB (34) + param=4 (FLAG_VOLKSWAGEN_BENCH_TEST).
  Erfordert die gepatchte ALLOW_DEBUG-Firmware aus panda-fw/ (firmware/panda_h7.bin.signed):
  dort forced das Bench-Flag controls_allowed → Lenkung reagiert im STAND ohne ACC.
  check_relay bleibt aktiv → Kamera bleibt geblockt; Lane Assist MUSS trotzdem AUS sein
  (sonst sendet die Kamera selbst HCA_03 → echter Relay-Konflikt blockt auch uns).
  Mit UNGEPATCHTER Firmware ist param=4 wirkungslos (controls_allowed bleibt an ACC geknüpft).

--alloutput (Standalone-Test ohne Kamera):
  SAFETY_ALLOUTPUT (17), kein check_relay, alle TX erlaubt.
  Kamera MUSS vorher getrennt werden (kein relay-conflict-check).
  controls_allowed-Prüfung entfällt → EPS-Lenkung reagiert ohne ACC.
  EPS hat kein Mindestgeschwindigkeitslimit (bestätigt von Teal [IQ]); die 60km/h-Grenze
  ist kamera-seitig.

WARNUNG
───────
Nur auf Privatgelände / stehendem Fahrzeug testen.
Fahrer muss jederzeit eingreifen können.

Abhängigkeiten
──────────────
  pip install pandacan pygame
"""

from __future__ import annotations

import argparse
import sys
import time

# ─── Konfiguration ────────────────────────────────────────────────────────────

BUS        = 0       # ADAS-Bus (Harness-Seite J533/Gateway)
RATE_HZ    = 50      # 50 Hz — gleich wie openpilot
MAX_CURV   = 0.05    # rad/m Limit (konservativ; 0.05 ≈ weite Kurve, 0.10 ≈ enge)
DEADZONE   = 0.05    # Joystick-Totzone

# Lenkkraft-Rampe — exakt wie infinitecable2-Fork (CarControllerParams MEB/MQB_EVO)
# Kraft wird NIE sprunghaft gesetzt: max. STEP pro Frame, im Stand nur MIN.
STEERING_POWER_MAX  = 50   # max. Lenkkraft in Prozent (raw = 50/0.4 = 125)
STEERING_POWER_MIN  = 4    # min. Lenkkraft beim Einsetzen / im Stillstand
STEERING_POWER_STEP = 2    # max. Änderung pro Frame (50 Hz)
RAMP_SPEED_MS       = 0.5  # ab dieser vEgo volle Zielkraft (Stillstand-Schutz)

MSG_ESP_21 = 0x0FD   # Fahrzeuggeschwindigkeit (km/h)

# ─── HCA_03 Nachricht (0x303, 24 Byte, kein CRC, kein Counter) ────────────────
#
# Signal-Layout (DBC vw_mqbevo.dbc, BO_ 771):
#   Byte 1  Bits 4-7  : RequestStatus  4=aktiv, 2=bereit
#   Byte 2            : Power raw      factor 0.4 → pct/0.4
#   Bytes 3+4[0:6]    : Curvature      factor 6.7e-6 rad/m → val/6.7e-6
#   Byte 4  Bit 7     : Curvature_VZ   1=links (positiv), 0=rechts
#   Byte 8  Bit 2     : HighSendRate   1=50 Hz aktiv


def build_hca03(curvature: float, power_pct: float, active: bool) -> bytes:
    """Baut eine 24-Byte HCA_03-Nachricht für MQB Evo (vw_mqbevo.dbc).

    curvature : Krümmung in rad/m — positiv = links, negativ = rechts
    power_pct : Lenkkraft in Prozent (0-100%); openpilot-Max 50%
                MQB Evo: 8-Bit-Feld, factor 0.4 → raw = pct/0.4 (0-250)
                Kein separates Power_Boost-Bit (anders als vw_meb.dbc)!
    active    : True = Lenkeingriff anfordern
    """
    data = bytearray(24)

    # RequestStatus: Byte 1, Bits 12-15 (oberes Nibble)
    data[1] = (4 if active else 2) << 4

    # Power: Byte 2, alle 8 Bit, factor 0.4 → raw = pct/0.4 (max 250)
    p = min(250, max(0, int(power_pct / 0.4))) if active else 0
    data[2] = p

    # Curvature: 15 Bit ab Bit 24, factor 6.7e-6
    curv_raw = min(32767, int(abs(curvature) / 6.7e-6))
    data[3] = curv_raw & 0xFF
    data[4] = (curv_raw >> 8) & 0x7F

    # Curvature_VZ: Bit 39 = Byte 4, Bit 7
    if curvature > 0.0:
        data[4] |= 0x80

    # HighSendRate: Bit 66 = Byte 8, Bit 2
    if active:
        data[8] |= 0x04

    return bytes(data)


# ─── Lenkkraft-Rampe (wie infinitecable2 mebcan/carcontroller) ────────────────

def ramp_steering_power(active: bool, power_last: float, curv_target: float,
                        curv_last: float, speed_ms: float,
                        standstill_test: bool = False) -> tuple[bool, float, float]:
    """Rampt die Lenkkraft genau wie der Fork (carcontroller.py Zeile 102-121).

    Aktiv:   Zielkraft = STEERING_POWER_MAX (kein Fahrer-Override im Bench-Test).
             Normal bei vEgo < RAMP_SPEED_MS Richtung MIN reduziert (Stillstand-Schutz).
             Im Standtest (standstill_test=True, also --bench/--alloutput) wird dieser
             Stillstand-Schutz übersprungen → volle Zielkraft auch bei v=0, sonst würde
             das Rad gegen die Reifenreibung im Stand mit nur 4 % nicht losbrechen.
             Kraft ändert sich trotzdem max. STEERING_POWER_STEP pro Frame (kein Sprung).
    Inaktiv: HCA bleibt aktiv und hält die letzte Kurve, bis die Kraft auf 0
             heruntergerampt ist — erst dann hca_enabled=False. Verhindert den
             abrupten Abriss, der die EPS auf Fehler gehen lässt.

    Returns (hca_enabled, curvature, steering_power).
    """
    if active:
        target_driver = STEERING_POWER_MAX
        frac          = 1.0 if standstill_test else min(1.0, max(0.0, speed_ms / RAMP_SPEED_MS))
        target_power  = STEERING_POWER_MIN + frac * (target_driver - STEERING_POWER_MIN)
        lo = max(power_last - STEERING_POWER_STEP, STEERING_POWER_MIN)
        hi = min(power_last + STEERING_POWER_STEP, STEERING_POWER_MAX)
        power = min(max(target_power, lo), hi)
        return True, curv_target, power

    if power_last > 0:
        # HCA am Leben halten bis Kraft auf 0 — Kurve einfrieren (synchron)
        power = max(power_last - STEERING_POWER_STEP, 0)
        return True, curv_last, power

    return False, 0.0, 0.0


def parse_esp_21_speed(data: bytes) -> float:
    """Fahrzeuggeschwindigkeit in km/h aus ESP_21 (0x0FD)."""
    if len(data) < 6:
        return 0.0
    return (data[4] | (data[5] << 8)) * 0.01


# ─── Relay-Status diagnostizieren ─────────────────────────────────────────────

def check_hca03_from_camera(panda, timeout_s: float = 1.0) -> bool:
    """Gibt True zurück wenn die Kamera HCA_03 auf bus 2 sendet (Relay-Konflikt!)."""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        for arb_id, data, bus in (panda.can_recv() or []):
            if arb_id == 0x303 and bus == 2:
                return True
        time.sleep(0.01)
    return False


# ─── Hauptschleife ────────────────────────────────────────────────────────────

SAFETY_ALLOUTPUT        = 17
SAFETY_VOLKSWAGEN_MEB   = 34
FLAG_VW_BENCH_TEST      = 4   # FLAG_VOLKSWAGEN_BENCH_TEST (gepatchte Firmware): forced controls_allowed im Stand, Kamera bleibt geblockt

MSG_LH_EPS_03 = 0x09F  # EPS feedback: steering angle + driver torque
MSG_QFK_01    = 0x13D  # MQB Evo: LatCon_HCA_Status (massgebend!) + curvature

# MQB Evo HCA-Status aus QFK_01.LatCon_HCA_Status (vw_mqbevo.dbc, VAL_ 317).
# ACHTUNG: anderes Mapping als LH_EPS_03! Hier ist 4 = active, 7 = rejected.
_HCA_STATUS = {0: "disabled", 1: "init", 2: "ready", 3: "fault",
               4: "active", 5: "preempted", 6: "fault", 7: "rejected"}


def parse_lh_eps_03_angle(data: bytes) -> float:
    """Lenkwinkel (Grad) aus LH_EPS_03 (0x09F).

    EPS_Berechneter_LW: bits 16-27 LE, scale 0.15 deg/LSB
    EPS_VZ_BLW:         bit 31 (1 = left/negative)
    """
    if len(data) < 8:
        return 0.0
    raw = data[2] | ((data[3] & 0x0F) << 8)
    angle = raw * 0.15
    if (data[3] >> 7) & 0x01:
        angle = -angle
    return angle


def parse_qfk01_hca_status(data: bytes) -> str:
    """MQB-Evo HCA-Status aus QFK_01 (0x13D).

    LatCon_HCA_Status: bits 20-22 LE = (byte2 >> 4) & 0x7
    """
    if len(data) < 3:
        return "?"
    hca = (data[2] >> 4) & 0x07
    return _HCA_STATUS.get(hca, f"?{hca}")


def _setup_safety(p, bench: bool, alloutput: bool) -> tuple[int, int, str]:
    """Setzt den Safety-Modus entsprechend dem gewählten Modus.

    Returns (safety_mode, param, label).
    """
    if alloutput:
        p.set_safety_mode(SAFETY_ALLOUTPUT)
        return SAFETY_ALLOUTPUT, 0, "ALLOUTPUT (kein check_relay — Kamera MUSS getrennt sein!)"

    param = FLAG_VW_BENCH_TEST if bench else 0
    try:
        p.set_safety_mode(SAFETY_VOLKSWAGEN_MEB, param)
        h = p.health()
        mode = h.get("safety_mode", h.get("safety_model", 0))
        if mode == SAFETY_VOLKSWAGEN_MEB:
            if bench:
                label = "VOLKSWAGEN_MEB + BENCH_TEST (param=4): controls_allowed geforced, check_relay aktiv (Kamera geblockt) — braucht gepatchte ALLOW_DEBUG-Firmware"
            else:
                label = "VOLKSWAGEN_MEB (check_relay aktiv, braucht ACC aktiv)"
            return SAFETY_VOLKSWAGEN_MEB, param, label
    except Exception as e:
        print(f"  Warnung: VW MEB Modus fehlgeschlagen ({e}), falle auf ALLOUTPUT zurück")

    p.set_safety_mode(SAFETY_ALLOUTPUT)
    return SAFETY_ALLOUTPUT, 0, "ALLOUTPUT (Fallback — kein check_relay, Kamera trennen!)"


def safe_can_send(p, addr: int, data: bytes, bus: int, state: dict) -> bool:
    """Sendet einen CAN-Frame und fängt transiente USB/CAN-Fehler ab.

    Ein einzelner LIBUSB_ERROR_TIMEOUT (z.B. kurz voller TX-Puffer auf busy Bus)
    soll den 50-Hz-Loop nicht killen. state["errs"] zählt aufeinanderfolgende
    Fehler; nach ~3 s Dauerfehler wird sauber abgebrochen.
    Returns True bei Erfolg, False bei (toleriertem) Fehler.
    """
    try:
        p.can_send(addr, data, bus)
        state["errs"] = 0
        return True
    except Exception as e:
        state["errs"] += 1
        if state["errs"] == 1 or state["errs"] % 50 == 0:
            print(f"\n  WARN: CAN-TX-Fehler ({state['errs']}x): {type(e).__name__}", flush=True)
        if state["errs"] >= 150:
            raise RuntimeError("Dauerhafte CAN-TX-Fehler — Panda/USB neu stecken.") from e
        return False


def main() -> None:
    parser = argparse.ArgumentParser(description="Xbox-Controller HCA_03 Lenktest")
    mode_grp = parser.add_mutually_exclusive_group()
    mode_grp.add_argument(
        "--bench", action="store_true",
        help="Stand-Test mit angeschlossener Kamera: VOLKSWAGEN_MEB + param=4 (FLAG_VOLKSWAGEN_BENCH_TEST). "
             "Forced controls_allowed → Lenkung im Stand ohne ACC, Kamera bleibt via check_relay geblockt "
             "(Lane Assist muss aus sein). Braucht die gepatchte ALLOW_DEBUG-Firmware aus panda-fw/.",
    )
    mode_grp.add_argument(
        "--alloutput", action="store_true",
        help="Fallback-Modus ALLOUTPUT (kein check_relay). Kamera MUSS getrennt sein.",
    )
    args = parser.parse_args()

    try:
        import pygame
    except ImportError:
        sys.exit("pygame nicht gefunden — bitte: pip install pygame")

    try:
        from panda import Panda  # type: ignore
    except ImportError:
        sys.exit("pandacan nicht gefunden — bitte: pip install pandacan")

    # HCA_03 wird manuell gebaut (kein CRC/Counter) → opendbc/CANPacker nicht nötig.

    # Panda verbinden
    print("Verbinde Panda …")
    p = Panda()
    p.set_can_speed_kbps(BUS, 500)

    safety_mode, safety_param, safety_label = _setup_safety(p, bench=args.bench, alloutput=args.alloutput)
    print(f"  Panda {p.get_version()} — Safety: {safety_label}")
    # WICHTIG: Im Car-Safety-Mode ignoriert die Firmware set_heartbeat_disabled()
    # (board/main.c erzwingt heartbeat_disabled=false). Wir senden aktiv Heartbeats
    # im Loop, sonst revertiert der Panda nach ~2 s in SILENT (Relay klickt zu).
    print("  Sende Heartbeats im Loop (Totmann aktiv).")

    if safety_mode == SAFETY_ALLOUTPUT:
        # Relay-Konflikt prüfen — nur nötig wenn kein check_relay aktiv
        print("Prüfe ob Kamera HCA_03 auf bus 2 sendet …")
        if check_hca03_from_camera(p):
            print(
                "\n  WARNUNG: Kamera sendet HCA_03 auf bus 2!\n"
                "  Im ALLOUTPUT-Modus gibt es kein automatisches Relay-Blocking.\n"
                "  → Kamera vom Harness trennen ODER mit --bench neu starten:\n"
                "    python scripts/steer_test.py --bench\n"
                "    (braucht: python scripts/flash_panda.py → firmware/panda_h7.bin.signed)\n"
                "  Mit [Enter] trotzdem fortfahren, mit Ctrl+C abbrechen."
            )
            try:
                input()
            except KeyboardInterrupt:
                p.close()
                return
        else:
            print("  OK — kein HCA_03 von Kamera erkannt.")

    # Xbox Controller init
    pygame.init()
    pygame.joystick.init()
    if pygame.joystick.get_count() == 0:
        p.close()
        sys.exit("Kein Controller gefunden!")

    joy = pygame.joystick.Joystick(0)
    joy.init()
    print(f"\nController: {joy.get_name()}")
    print("  Linker Stick X  → Lenkung")
    print("  A (Button 0)    → Lenkeingriff aktivieren")
    print("  B (Button 1)    → Lenkeingriff deaktivieren (Nothalt)")
    print("  Ctrl+C          → Beenden\n")

    active         = False
    standstill_test = args.bench or args.alloutput   # volle Kraft bei v=0 erlauben
    period         = 1.0 / RATE_HZ
    eps_angle      = 0.0
    eps_hca_str    = "?"
    speed_ms       = 0.0
    steering_power = 0.0     # gerampte Lenkkraft (Zustand über Frames)
    curvature_last = 0.0     # letzte Kurve (für Ramp-Down halten)
    tx_state       = {"errs": 0}   # für robuste Sendeschleife
    hb_frame       = 0             # Heartbeat-Throttle

    try:
        while True:
            t0 = time.monotonic()
            pygame.event.pump()

            # Heartbeat halten (~5 Hz), sonst revertiert der Panda nach 2 s -> Relay zu.
            hb_frame += 1
            if hb_frame % 10 == 0:
                try:
                    p.send_heartbeat()
                except Exception:
                    pass

            # Drain CAN buffer — EPS-Feedback (LH_EPS_03) + Geschwindigkeit (ESP_21)
            for arb_id, data, bus in (p.can_recv() or []):
                if bus != BUS:
                    continue
                if arb_id == MSG_LH_EPS_03 and len(data) >= 8:
                    eps_angle = parse_lh_eps_03_angle(data)
                elif arb_id == MSG_QFK_01 and len(data) >= 3:
                    eps_hca_str = parse_qfk01_hca_status(data)
                elif arb_id == MSG_ESP_21:
                    speed_ms = parse_esp_21_speed(data) / 3.6

            # Buttons
            if joy.get_button(0):   # A = aktivieren
                active = True
            if joy.get_button(1):   # B = deaktivieren
                active = False

            # Joystick X-Achse (Axis 0): -1.0 = ganz links, +1.0 = ganz rechts
            raw_x = joy.get_axis(0)
            if abs(raw_x) < DEADZONE:
                raw_x = 0.0

            # Vorzeichen so, dass Stick-Richtung = Lenkrichtung am Cupra
            curv_target = raw_x * MAX_CURV

            # Lenkkraft + HCA-Status rampen (Fork-Logik, kein Kraft-Sprung)
            # Im Standtest (--bench/--alloutput) volle Kraft auch bei v=0 zulassen.
            hca_enabled, curvature, steering_power = ramp_steering_power(
                active, steering_power, curv_target, curvature_last, speed_ms,
                standstill_test=standstill_test,
            )
            curvature_last = curvature

            # Kein EA_01/EA_02-Send: der infinitecable2-Fork sendet für MQB Evo
            # KEIN EA — die Inaktivitäts-Mitigation läuft dort nur über KLR_01
            # (kapazitives Lenkrad), das dieser Cupra nicht hat.

            # HCA_03 bei 50 Hz
            msg = build_hca03(curvature, steering_power, hca_enabled)
            safe_can_send(p, 0x303, msg, BUS, tx_state)

            # Statuszeile
            arrow = "←" if curvature > 0.001 else ("→" if curvature < -0.001 else "·")
            state = "AKTIV  " if hca_enabled else "STANDBY"
            print(
                f"\r[{state}] {arrow}  "
                f"Krümmung: {curvature:+.4f} rad/m  "
                f"Kraft: {steering_power:4.1f}%  "
                f"| {speed_ms * 3.6:4.1f} km/h  "
                f"| EPS: {eps_angle:+6.1f}°  HCA: {eps_hca_str}   ",
                end="", flush=True,
            )

            elapsed = time.monotonic() - t0
            time.sleep(max(0.0, period - elapsed))

    except KeyboardInterrupt:
        print("\n\nStoppe …")
    finally:
        # Deaktivieren und sauber trennen (Fehler hier ignorieren)
        try:
            p.can_send(0x303, build_hca03(0.0, 0.0, False), BUS)
            time.sleep(0.05)
        except Exception:
            pass
        p.close()
        pygame.quit()
        print("Getrennt.")


if __name__ == "__main__":
    main()
