#!/usr/bin/env python3
"""
Xbox-Controller → HCA_03 Lenktest (AGGRESSIV) für VW MQB Evo / MEB
(Golf 8, Cupra Leon 2021, ID.3, ID.4, ...)

Variante von steer_test.py mit HÖHEREN Lenkwerten — aber bewusst unter den
Hard-Limits, die die Panda-VW-MEB-Safety erzwingt. Höher zu gehen bringt nichts,
weil der Panda das TX dann einfach blockt.

VW-MEB-Safety-Caps (opendbc/safety/modes/volkswagen_meb.h):
  max_curvature   = 29105 raw  →  29105 * 6.7e-6 ≈ 0.195 rad/m  (absolutes Maximum)
  max_steer_power = 125 raw    →  125 * 0.4       = 50 %         (= openpilot-Maximum)
  Lateral-Jerk-Limit ~3.6 m/s³ → begrenzt die Änderung pro Frame
  Lateral-Accel-Cap  3.6/v²    → bei höherem Tempo wird die Krümmung stark beschnitten

Diese Variante nutzt:
  MAX_CURV  = 0.15 rad/m   (aggressiv, mit Reserve zum 0.195-Cap)
  MAX_POWER = 50 %         (Safety-Maximum)
  + Slew-Limiter, damit die Krümmung sanft anfährt (bleibt im Jerk-Limit, schont EPS)

Modi
────
Ohne Flag (Standard):
  SAFETY_VOLKSWAGEN_MEB (34), kein bench-test param.
  check_relay aktiv → Kamera-HCA_03 wird geblockt.
  TX nur wenn Fahrzeug controls_allowed setzt (ACC aktiv).

--bench (Standtest mit Kamera verbunden):
  SAFETY_VOLKSWAGEN_MEB (34) + FLAG_VOLKSWAGEN_BENCH_TEST (param=4).
  check_relay aktiv → Kamera-HCA_03 geblockt (Lane Assist muss aus sein).
  Bench-Flag forced controls_allowed → funktioniert im Stand ohne ACC.
  Erfordert die gepatchte ALLOW_DEBUG-Firmware aus panda-fw/ (firmware/panda_h7.bin.signed).

--alloutput (Fallback ohne Debug-Firmware):
  SAFETY_ALLOUTPUT (17), kein check_relay.
  Kamera MUSS vorher getrennt werden.

WARNUNG
───────
Höhere Lenkwerte = kräftigerer Eingriff. Nur auf Privatgelände / stehendem
Fahrzeug testen. Fahrer muss jederzeit eingreifen können.

Abhängigkeiten
──────────────
  pip install pandacan pygame
"""

from __future__ import annotations

import argparse
import csv
import datetime
import os
import sys
import time

# ─── Konfiguration ────────────────────────────────────────────────────────────

BUS        = 0       # ADAS-Bus (Harness-Seite J533/Gateway)
RATE_HZ    = 50      # 50 Hz — gleich wie openpilot
MAX_CURV   = 0.15    # rad/m — aggressiv, bleibt unter dem Safety-Cap (0.195 rad/m)
MAX_POWER  = 50      # % Lenkkraft — entspricht max_steer_power=125 (Safety-Maximum)
SLEW_RATE  = 0.010   # rad/m pro Frame (50 Hz) — Krümmungs-Slew gegen Jerk-Limit / EPS-Ruckeln
POWER_STEP = 2       # % Lenkkraft-Änderung pro Frame — kein Kraft-Sprung → EPS geht nicht auf "rejected"
DEADZONE   = 0.05    # Joystick-Totzone
RECOVER_HOLD_FRAMES = 25  # ~0.5 s sauberer Standby nach EPS-Fault, bevor automatisch neu scharf

# ─── HCA_03 Nachricht (0x303, 24 Byte, kein CRC, kein Counter) ────────────────
#
# Signal-Layout (DBC vw_mqbevo.dbc, BO_ 771):
#   Byte 1  Bits 4-7  : RequestStatus  4=aktiv, 2=bereit
#   Byte 2            : Power raw      factor 0.4 → pct/0.4
#   Bytes 3+4[0:6]    : Curvature      factor 6.7e-6 rad/m → val/6.7e-6
#   Byte 4  Bit 7     : Curvature_VZ   1=links (positiv), 0=rechts
#   Byte 8  Bit 2     : HighSendRate   1=50 Hz aktiv


def build_hca03(curvature: float, power_pct: float, active: bool) -> bytes:
    """Baut eine 24-Byte HCA_03-Nachricht.

    curvature  : Krümmung in rad/m — positiv = links, negativ = rechts
    power_pct  : Lenkkraft 0-100 %
    active     : True = Lenkeingriff anfordern
    """
    data = bytearray(24)

    # RequestStatus: Byte 1, oberes Nibble (Bits 12-15 im DBC)
    data[1] = (4 if active else 2) << 4

    # Power: Byte 2, factor 0.4
    data[2] = min(255, int(power_pct / 0.4))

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
MSG_ESP_21    = 0x0FD  # Fahrzeuggeschwindigkeit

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


def parse_qfk01_accept(data: bytes) -> int:
    """LatCon_HCA_Accept aus QFK_01: bits 17-18 LE = (byte2 >> 1) & 0x3."""
    if len(data) < 3:
        return -1
    return (data[2] >> 1) & 0x03


def parse_qfk01_curvature(data: bytes) -> float:
    """Gemessene Curvature (rad/m, signiert) aus QFK_01.

    Curvature: bits 40-54 LE, factor 6.7e-6 ; Curvature_VZ: bit 55.
    """
    if len(data) < 8:
        return 0.0
    raw = data[5] | ((data[6] & 0x7F) << 8)
    curv = raw * 6.7e-6
    if not ((data[6] >> 7) & 0x01):   # VZ=0 -> negativ (analog HCA_03-Konvention)
        curv = -curv
    return curv


def parse_lh_eps_03_torque(data: bytes) -> float:
    """Fahrer-Lenkmoment (cNm, signiert) aus LH_EPS_03.

    EPS_Lenkmoment: bits 40-49 LE ; EPS_VZ_Lenkmoment: bit 55.
    """
    if len(data) < 8:
        return 0.0
    raw = data[5] | ((data[6] & 0x03) << 8)
    if (data[6] >> 7) & 0x01:
        raw = -raw
    return float(raw)


def parse_esp_21_speed(data: bytes) -> float:
    """Fahrzeuggeschwindigkeit (km/h) aus ESP_21 (0x0FD)."""
    if len(data) < 6:
        return 0.0
    return (data[4] | (data[5] << 8)) * 0.01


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
                label = "VOLKSWAGEN_MEB + BENCH_TEST (check_relay aktiv, controls_allowed überbrückt)"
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
    parser = argparse.ArgumentParser(description="Xbox-Controller HCA_03 Lenktest (AGGRESSIV)")
    mode_grp = parser.add_mutually_exclusive_group()
    mode_grp.add_argument(
        "--bench", action="store_true",
        help="Bench/Stand-Test: VOLKSWAGEN_MEB + FLAG_VOLKSWAGEN_BENCH_TEST (param=4). "
             "check_relay aktiv (Kamera geblockt, Lane Assist aus), controls_allowed geforced → Stand ohne ACC. "
             "Braucht die gepatchte ALLOW_DEBUG-Firmware aus panda-fw/ (firmware/panda_h7.bin.signed).",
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

    # Panda verbinden
    print("Verbinde Panda …")
    p = Panda()
    p.set_can_speed_kbps(BUS, 500)

    safety_mode, safety_param, safety_label = _setup_safety(p, bench=args.bench, alloutput=args.alloutput)
    print(f"  Panda {p.get_version()} — Safety: {safety_label}")
    print(f"  Limits: MAX_CURV={MAX_CURV} rad/m  MAX_POWER={MAX_POWER}%  SLEW={SLEW_RATE} rad/m/Frame")
    # WICHTIG: Im Car-Safety-Mode ignoriert die Firmware set_heartbeat_disabled()
    # (board/main.c erzwingt heartbeat_disabled=false). Wir müssen aktiv Heartbeats
    # senden, sonst revertiert der Panda nach ~2 s in SILENT (Relay klickt zu).
    # Vorteil: bleibt Totmann-Schutz — Script tot -> Lenkung stoppt nach ~2 s.
    print("  Sende Heartbeats im Loop (Totmann aktiv).")

    if safety_mode == SAFETY_ALLOUTPUT:
        # Relay-Konflikt prüfen — nur nötig wenn kein check_relay aktiv
        print("Prüfe ob Kamera HCA_03 auf bus 2 sendet …")
        if check_hca03_from_camera(p):
            print(
                "\n  WARNUNG: Kamera sendet HCA_03 auf bus 2!\n"
                "  Im ALLOUTPUT-Modus gibt es kein automatisches Relay-Blocking.\n"
                "  → Kamera vom Harness trennen ODER mit --bench neu starten:\n"
                "    python scripts/steer_test_high.py --bench\n"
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
    period         = 1.0 / RATE_HZ
    cmd_curv       = 0.0   # aktuell kommandierte Krümmung (Slew-limitiert)
    steering_power = 0.0   # gerampte Lenkkraft (Zustand über Frames)
    eps_angle      = 0.0
    eps_hca_str    = "?"
    eps_hca_prev   = "?"
    hca_accept     = -1
    meas_curv      = 0.0
    driver_torque  = 0.0
    speed_kmh      = 0.0
    ctrl_allowed   = "?"
    tx_blocked     = "?"
    faults         = "?"
    tx_state       = {"errs": 0}   # für robuste Sendeschleife
    hb_frame       = 0             # Heartbeat-Throttle
    recover_hold   = 0             # Cooldown-Frames nach EPS-Fault

    # ─── Logfile ───────────────────────────────────────────────────────────────
    log_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs")
    os.makedirs(log_dir, exist_ok=True)
    log_path = os.path.join(log_dir, f"steerlog_{datetime.datetime.now():%Y%m%d_%H%M%S}.csv")
    log_f = open(log_path, "w", newline="")
    logw = csv.writer(log_f)
    logw.writerow(["t", "active", "cmd_curv", "cmd_power", "hca_status", "hca_accept",
                   "eps_angle_deg", "meas_curv", "driver_torque", "speed_kmh",
                   "controls_allowed", "safety_tx_blocked", "faults",
                   "qfk01_hex", "lh_eps03_hex"])
    print(f"  Logge nach: {log_path}")
    t_start = time.monotonic()
    qfk01_hex = ""
    lh_eps03_hex = ""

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

            # Drain CAN buffer — Lenkwinkel/Drehmoment (LH_EPS_03), HCA-Status/Accept/Curv (QFK_01), Speed
            for arb_id, data, bus in (p.can_recv() or []):
                if bus != BUS:
                    continue
                if arb_id == MSG_LH_EPS_03 and len(data) >= 8:
                    eps_angle = parse_lh_eps_03_angle(data)
                    driver_torque = parse_lh_eps_03_torque(data)
                    lh_eps03_hex = bytes(data[:8]).hex()
                elif arb_id == MSG_QFK_01 and len(data) >= 8:
                    eps_hca_str = parse_qfk01_hca_status(data)
                    hca_accept = parse_qfk01_accept(data)
                    meas_curv = parse_qfk01_curvature(data)
                    qfk01_hex = bytes(data[:8]).hex()
                elif arb_id == MSG_ESP_21 and len(data) >= 6:
                    speed_kmh = parse_esp_21_speed(data)

            # HCA-Statuswechsel auffällig melden (z.B. active -> rejected/disabled)
            if eps_hca_str != eps_hca_prev:
                rel = time.monotonic() - t_start
                print(f"\n>>> t+{rel:6.2f}s  HCA {eps_hca_prev} -> {eps_hca_str}  "
                      f"(accept={hca_accept}, cmd_curv={cmd_curv:+.4f}, kraft={steering_power:.0f}%, "
                      f"driver_trq={driver_torque:+.0f}, v={speed_kmh:.1f}, tx_blocked={tx_blocked})", flush=True)
                eps_hca_prev = eps_hca_str

            # Health periodisch (~2 Hz): controls_allowed / tx_blocked / faults
            if hb_frame % 25 == 0:
                try:
                    h = p.health()
                    ctrl_allowed = h.get("controls_allowed", "?")
                    tx_blocked = h.get("safety_tx_blocked", "?")
                    faults = h.get("faults", "?")
                except Exception:
                    pass

            # Buttons
            if joy.get_button(0):   # A = aktivieren
                active = True
            if joy.get_button(1):   # B = deaktivieren
                active = False

            # Joystick X-Achse (Axis 0): -1.0 = ganz links, +1.0 = ganz rechts
            raw_x = joy.get_axis(0)
            if abs(raw_x) < DEADZONE:
                raw_x = 0.0

            # Auto-Recovery: Wenn die EPS nicht steuerbar ist (preempted/fault/rejected,
            # z.B. durch Bremsen oder Fahrer-Override), Befehl auf 0 zurücknehmen statt
            # weiter zu hämmern. Über hca_active=effective_active senden wir dann
            # RequestStatus=2 (kein aktiver Wunsch) — das setzt die EPS sauber zurück
            # (wie manuelles B). Nach der Rückkehr auf ready noch RECOVER_HOLD_FRAMES
            # in sauberem Standby warten (kein Chattern beim Bremsen), dann automatisch
            # wieder scharf — kein manuelles B+A nötig.
            controllable = eps_hca_str not in ("preempted", "fault", "rejected", "FAULT")
            if not controllable:
                recover_hold = RECOVER_HOLD_FRAMES
            elif recover_hold > 0:
                recover_hold -= 1
            effective_active = active and controllable and recover_hold == 0

            # Zielkrümmung (Vorzeichen so, dass Stick-Richtung = Lenkrichtung am Cupra).
            # Bei Standby/nicht-steuerbar auf 0 (Safety verlangt curvature==0 wenn inaktiv).
            target_curv = (raw_x * MAX_CURV) if effective_active else 0.0

            # Slew-Limiter: Krümmung nur um max. SLEW_RATE pro Frame ändern.
            # Hält den Lateral-Jerk-Limit der VW-Safety ein und schont die EPS.
            delta = target_curv - cmd_curv
            if delta >  SLEW_RATE:
                delta =  SLEW_RATE
            elif delta < -SLEW_RATE:
                delta = -SLEW_RATE
            cmd_curv += delta

            # Lenkkraft rampen: max. POWER_STEP pro Frame (kein Sprung → EPS bleibt happy).
            target_power = (MAX_POWER * abs(raw_x)) if effective_active else 0.0
            if target_power > steering_power:
                steering_power = min(target_power, steering_power + POWER_STEP)
            else:
                steering_power = max(target_power, steering_power - POWER_STEP)

            # HCA-Anforderung an effective_active koppeln (NICHT an active):
            # Bei Preempt/Fault rampt die Kraft auf 0 und dann senden wir RequestStatus=2
            # ("kein aktiver Wunsch") — genau das, was B manuell macht. Die EPS setzt sich
            # dadurch von fault/rejected -> ready zurück, und sobald sie wieder steuerbar ist,
            # greift effective_active automatisch -> RequestStatus=4. Kein manuelles B+A mehr.
            hca_active = effective_active or steering_power > 0.0

            msg = build_hca03(cmd_curv, steering_power, hca_active)
            safe_can_send(p, 0x303, msg, BUS, tx_state)

            # CSV-Zeile (jeder Frame)
            logw.writerow([f"{time.monotonic() - t_start:.3f}", int(hca_active),
                           f"{cmd_curv:.5f}", f"{steering_power:.1f}", eps_hca_str, hca_accept,
                           f"{eps_angle:.1f}", f"{meas_curv:.5f}", f"{driver_torque:.0f}",
                           f"{speed_kmh:.1f}", ctrl_allowed, tx_blocked, faults,
                           qfk01_hex, lh_eps03_hex])

            # Statuszeile
            arrow = "←" if cmd_curv > 0.001 else ("→" if cmd_curv < -0.001 else "·")
            state = "AKTIV  " if hca_active else "STANDBY"
            print(
                f"\r[{state}] {arrow}  "
                f"Krümmung: {cmd_curv:+.4f} rad/m  "
                f"Kraft: {steering_power:4.1f}%  "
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
        try:
            log_f.close()
            print(f"Log gespeichert: {log_path}")
        except Exception:
            pass
        p.close()
        pygame.quit()
        print("Getrennt.")


if __name__ == "__main__":
    main()
