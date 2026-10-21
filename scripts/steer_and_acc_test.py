#!/usr/bin/env python3
"""
Xbox-Controller -> HCA_03 (Lenkung) + ACC_18 (Gas/Bremse)
fuer VW MQB Evo (SEAT_LEON_MK4: Cupra Leon 2021 / SEAT Leon 2020-25; Golf 8)

WICHTIG — Panda haengt an der KAMERA (fwdCamera-Position)
--------------------------------------------------------
Der Stock-Radar sitzt car-seitig auf Bus 0 und sendet sein EIGENES ACC_18 (0x14D).
Solange er laeuft, kollidiert unser ACC_18 mit seinem -> "Front Assist aus"-
Warnungen + Lenkverlust.

Der infinitecable2-Fork loest das fuer fwdCamera ausschliesslich ueber
DISABLE_RADAR (interface.py:95-97, alphaLongitudinalAvailable interface.py:163):
der Radar wird per UDS-Programming-Session stillgelegt und openpilot uebernimmt
seine Rolle komplett. Das heisst fuer uns:

  1. Radar per UDS abschalten (nur moeglich bei MOTOR AUS, Zuendung an).
  2. Radar-Ersatz-Messages DAUERHAFT streamen (auch ohne A-Button!), sonst
     meldet das Auto den fehlenden Radar als Fehler:
       AWV_03 (1 Hz) + MEB_AWV_01 (5 Hz) + Strukturen_01 (25 Hz)
       + Tester-Present 0x700 (1 Hz, haelt die Programming-Session am Leben)
  3. ACC_18 (50 Hz) + ACC_19-HUD (16 Hz) dauerhaft streamen; nur der Accel-WERT
     und der ACC-Status haengen am A-Button.
  4. Safety-Param = LONG|BENCH|DISABLE_RADAR = 1|4|8 = 13.

==> AEB ist damit AUS. Fuss auf der echten Bremse. Rollend testen, nie <3 km/h
    Accel injizieren (EPB/Park-Bug, Safety volkswagen_meb.h:388).

Fork-Treue (bewusst uebernommen)
--------------------------------
  * ACC_Typ = 2 fest — genau wie carstate.py:336 unter DISABLE_RADAR.
  * acc_control_value() / acc_hold_type() 1:1 aus mebcan.py.
  * HMS RAMP_RELEASE (5) fuer 5 Frames beim Beenden der Laengsregelung und am
    Beginn eines Fahrer-Overrides — der Fork nennt das explizit
    "prevents car error with EPB at low speed" (mebcan.py:166-188).
  * Gaspedal-Override: acceleration 0.0 + ACC_CTRL_OVERRIDE (mebcan.py:209-217).
  * TA_01 nur, wenn die Kamera selbst TA_01 sendet (travel_assist_available,
    carstate.py:337) — Cupra Leon ohne Travel Assist sendet es nicht.

Controller-Belegung
-------------------
  Linker Stick X   -> Lenkung (Kruemmung ±MAX_CURV rad/m)
  Rechter Trigger  -> Gas     (0 bis +accel-max)
  Linker Trigger   -> Bremse  (0 bis -3.5 m/s²)
  A (Button 0)     -> Aktivieren
  B (Button 1)     -> Deaktivieren
  Ctrl+C           -> Beenden

Flags
-----
  --bench           BENCH_TEST-Flag (param-Bit 4): forced controls_allowed.
  --disable-radar   Radar per UDS stilllegen und Laengsregelung uebernehmen.
                    NUR bei Motor aus moeglich. Ohne dies: Lenkung only.
  --accel-max MS2   Gas-Limit fuer diesen Lauf (Default 1.0, hart auf 2.0 gedeckelt).
  --allow-standstill  Accel-Injektion auch <3 km/h zulassen (GEFAEHRLICH: EPB/Park).
  --stop-and-go     EXPERIMENTELL: Stop&Go wie der Fork. A wirkt ab 3 km/h, danach
                    LT bis 0 -> ACC_Anhalten + HMS HOLD (ESP haelt), RT aus dem
                    Stand -> HMS RELEASE + ACC_Anfahren (startAccel 0.8).

Abhaengigkeiten
---------------
  pip install pandacan pygame   (opendbc ist Teil des Projekts)
"""

from __future__ import annotations

import argparse
import csv
import datetime
import os
import sys
import time

# ─── Konfiguration ─────────────────────────────────────────────────────────────

BUS        = 0         # ADAS-Bus (Harness-/Car-Seite). Radar ist hier erreichbar.
CAM_BUS    = 2         # Kamera-Seite
RATE_HZ    = 50        # 50 Hz Loop — gleich wie openpilot ACC_CONTROL_STEP
MAX_CURV   = 0.15      # rad/m Lenkgrenze (wie steer_test_high; Safety-Cap 0.195), dazu
                       # geschwindigkeitsabhaengig begrenzt (siehe curvature_limits)
DEADZONE   = 0.05      # Joystick-Totzone

# Lenkkraft-Rampe — exakt wie infinitecable2-Fork (CarControllerParams MEB/MQB_EVO)
STEERING_POWER_MAX  = 50   # max. Lenkkraft in Prozent (raw = 50/0.4 = 125)
STEERING_POWER_MIN  = 4    # min. Lenkkraft beim Einsetzen / im Stillstand
STEERING_POWER_STEP = 2    # max. Änderung pro Frame (50 Hz)
RAMP_SPEED_MS       = 0.5  # ab dieser vEgo volle Zielkraft (Stillstand-Schutz)
RECOVER_HOLD_FRAMES = 10   # ~0.2 s sauberer Standby nach EPS-Fault, bevor neu scharf

# Stick-Gefuehl
STEER_EXPO = 0.6           # 0 = linear, 1 = rein kubisch: kleine Ausschlaege lenken feiner
HOLD_RATE  = 0.6           # Halte-Modus: Anteil des Max-Einschlags pro Sekunde bei vollem Stick
CURV_SLEW  = 0.010         # rad/m pro Frame (50 Hz) — Obergrenze der Krümmungs-Rampe (wie steer_test_high)

# Fahrer-Override wie Fork (values.py MEB/MQB_EVO): Lenkkraft sinkt mit Fahrer-Moment
STEER_DRIVER_ALLOWANCE = 60    # cNm (0.6 Nm): ab hier Kraft reduzieren
STEER_DRIVER_MAX       = 300   # cNm (3.0 Nm): hier nur noch STEERING_POWER_MIN

# Geschwindigkeitsabhaengige Grenzen wie Fork lateral.py (apply_std_curvature_limits).
# Die Panda-Safety (lateral.h) prueft dieselben Formeln; drueber -> Frame geblockt.
MAX_LAT_ACCEL = 3.6        # m/s²  (ISO 3.0 + Strassenneigung)
MAX_LAT_JERK  = 5.0        # m/s³  (ISO_LATERAL_JERK)
LIMIT_MARGIN  = 0.9        # Reserve, da Safety evtl. eine andere Speed-Quelle nutzt
BUS_TIMEOUT_S = 1.0        # so lange nichts auf Bus 0 empfangen -> Auto aus, Senden pausieren
TX_PAUSE_ERRS = 25         # ~0.5 s TX-Fehler am Stueck (USB-Timeout) -> Senden pausieren

ACCEL_MAX  = 2.0       # m/s² Gaslimit (Panda erzwingt max. 2.0)
ACCEL_MIN  = -3.5      # m/s² Bremslimit (Panda erzwingt min. -3.5)
ACCEL_INACTIVE = 3.01  # Sentinel: "kein ACC-Kommando" (raw 2046)
ACCEL_OVERRIDE = 0.00  # Fahrer-Override: Auto erwartet nicht-inaktiven Wert
ACCEL_SLEW = 1.5       # m/s² pro Sekunde — Gas-Aufbau (sanfte Übergabe)
BRAKE_SLEW = 4.0       # m/s² pro Sekunde — Bremsen + Bremse loesen (= Fork-Jerk 4.0 m/s³)
STANDSTILL_KMH = 3.0   # <-- darunter KEINE Accel-Injektion (EPB/Park-Bug); mit --stop-and-go
                       #     nur noch die Aktivierungsschwelle (A wirkt erst ab hier)

# Stop&Go — Werte aus dem Fork (interface.py MEB/MQB_EVO, mebcan.create_acc_accel_control)
V_STOPPING_KMH = 0.36  # vEgoStopping 0.1 m/s: darunter (ohne Gas) Anhalte-Modus
V_STARTING_KMH = 1.8   # vEgoStarting 0.5 m/s: bis hier Anfahr-Modus, sonst Fehler bei zu langsamem Start
STOP_ACCEL     = -0.55 # stopAccel beim Anhalten
START_ACCEL    = 0.8   # startAccel beim Anfahren (Fork: zu sanft -> EPB-Abschalt-Bug)
STOP_DISTANCE  = 0.5   # ACC_Anhalteweg beim Anhalten, MQB_EVO (0 = harte Bremsung!)
TRIGGER_ON     = 0.05  # Trigger gilt ab hier als gedrueckt

# ACC-Zustaende (mebcan.py)
ACC_CTRL_ERROR    = 6
ACC_CTRL_OVERRIDE = 4
ACC_CTRL_ACTIVE   = 3
ACC_CTRL_ENABLED  = 2
ACC_CTRL_DISABLED = 0

ACC_HMS_RAMP_RELEASE = 5
ACC_HMS_RELEASE      = 4
ACC_HMS_HOLD         = 1
ACC_HMS_NO_REQUEST   = 0

# ─── Safety-Konstanten ─────────────────────────────────────────────────────────

SAFETY_SILENT          = 0
SAFETY_ALLOUTPUT       = 17  # fuer die UDS-Radar-Disable-Sequenz (0x757 erlaubt)
SAFETY_VOLKSWAGEN_MEB  = 34
FLAG_VW_LONG_CONTROL   = 1   # ACC_18 etc. in TX-Whitelist
FLAG_VW_BENCH_TEST     = 4   # forced controls_allowed im Stand (gepatchte FW)
FLAG_VW_DISABLE_RADAR  = 8   # Radar-Ersatz-Messages + 0x700 in TX-Whitelist

MSG_LH_EPS_03 = 0x09F   # EPS-Feedback: Lenkwinkel + Fahrer-Drehmoment
MSG_QFK_01    = 0x13D   # MQB Evo: LatCon_HCA_Status (massgebend!) + Curvature
MSG_ESP_21    = 0x0FD   # Fahrzeuggeschwindigkeit (km/h)
MSG_Motor_51  = 0x10B   # TSK_Status (ACC-Zustand des Autos) + Fahrpedal
MSG_ACC_18    = 0x14D   # Laengs-Soll (vom Radar ODER von uns)
MSG_MOTOR_54  = 0x14C   # Engine_On-Flag (fuer Radar-Disable-Vorbedingung)
MSG_MOTOR_14  = 0x3BE   # Bremslichtschalter (Bit 28)
MSG_TA_01     = 0x26B   # Travel Assist (von der Kamera)

# Alles, was der Radar auf Bus 0 sendet und das wir unter LONG|DISABLE_RADAR selbst
# senden (check_relay=true in volkswagen_meb.h). Sieht der Panda eines davon von einem
# fremden Steuergeraet auf Bus 0, setzt er nach 1 s relay_malfunction -> ALLE TX geblockt.
RADAR_TX_IDS = {MSG_ACC_18: "ACC_18", 0x300: "ACC_19", 0x0DB: "AWV_03",
                0x16A954AD: "MEB_AWV_01", 0x24F: "Strukturen_01"}

FAULT_RELAY_MALFUNCTION = 1 << 0   # panda board/sys/sys.h

# UDS Radar
RADAR_REQ_ADDR  = 0x757
RADAR_RESP_ADDR = 0x757 + 0x6A   # = 0x7C1 (volkswagen_rx_offset)
DIAG_KEEPALIVE  = 0x700          # Tester-Present zum Sessionerhalt

# MQB Evo HCA-Status aus QFK_01.LatCon_HCA_Status (vw_mqbevo.dbc, VAL_ 317).
_HCA_STATUS = {0: "disabled", 1: "init", 2: "ready", 3: "fault",
               4: "active", 5: "preempted", 6: "fault", 7: "rejected"}


# ─── HCA_03 Aufbau (Lenkung) ───────────────────────────────────────────────────

def build_hca03(curvature: float, power_pct: float, active: bool) -> bytes:
    """24-Byte HCA_03 fuer MQB Evo (kein CRC/Counter). Power factor 0.4 -> raw=pct/0.4."""
    data = bytearray(24)
    data[1] = (4 if active else 2) << 4
    p = min(250, max(0, int(power_pct / 0.4))) if active else 0
    data[2] = p
    curv_raw = min(32767, int(abs(curvature) / 6.7e-6))
    data[3] = curv_raw & 0xFF
    data[4] = (curv_raw >> 8) & 0x7F
    if curvature > 0.0:
        data[4] |= 0x80
    if active:
        data[8] |= 0x04
    return bytes(data)


def curvature_limits(speed_ms: float, period: float) -> tuple[float, float]:
    """Max. Krümmung und max. Krümmungsänderung pro Frame bei dieser Geschwindigkeit
    (Fork lateral.py get_max_curvature_average / get_max_curvature_jerk, mit Reserve)."""
    v2 = max(speed_ms, 1.0) ** 2
    curv_max  = min(MAX_CURV, LIMIT_MARGIN * MAX_LAT_ACCEL / v2)
    curv_slew = min(CURV_SLEW, LIMIT_MARGIN * MAX_LAT_JERK / v2 * period)
    return curv_max, curv_slew


def driver_power_target(driver_torque: float) -> float:
    """Fork carcontroller.py L104: Zielkraft sinkt linear von MAX (0.6 Nm) auf MIN (3.0 Nm).
    Der Fork nimmt das vorzeichenbehaftete Moment — wir den Betrag, damit es in beide
    Richtungen wirkt."""
    trq = abs(driver_torque)
    if trq <= STEER_DRIVER_ALLOWANCE:
        return STEERING_POWER_MAX
    if trq >= STEER_DRIVER_MAX:
        return STEERING_POWER_MIN
    frac = (trq - STEER_DRIVER_ALLOWANCE) / (STEER_DRIVER_MAX - STEER_DRIVER_ALLOWANCE)
    return STEERING_POWER_MAX - frac * (STEERING_POWER_MAX - STEERING_POWER_MIN)


def ramp_steering_power(active: bool, power_last: float, curv_target: float,
                        curv_meas: float, speed_ms: float, driver_torque: float = 0.0,
                        standstill_test: bool = False) -> tuple[bool, float, float]:
    """Lenkkraft-Rampe wie carcontroller.py L102-121. Returns (hca_enabled, curvature, power).
    Beim Abschalten wird die Krümmung auf die gemessene synchronisiert (wie Fork), damit die
    EPS beim Herunterfahren nicht gegen den Fahrer zum alten Ziel zieht."""
    if active:
        frac         = 1.0 if standstill_test else min(1.0, max(0.0, speed_ms / RAMP_SPEED_MS))
        target_drv   = driver_power_target(driver_torque)
        target_power = STEERING_POWER_MIN + frac * (target_drv - STEERING_POWER_MIN)
        lo = max(power_last - STEERING_POWER_STEP, STEERING_POWER_MIN)
        hi = min(power_last + STEERING_POWER_STEP, STEERING_POWER_MAX)
        power = min(max(target_power, lo), hi)
        return True, curv_target, power
    if power_last > 0:
        power = max(power_last - STEERING_POWER_STEP, 0)
        return True, curv_meas, power
    return False, 0.0, 0.0


# ─── ACC-Zustandslogik (1:1 aus mebcan.py) ─────────────────────────────────────

def acc_control_value(main_switch_on: bool, acc_faulted: bool,
                      long_active: bool, override: bool) -> int:
    """mebcan.acc_control_value()"""
    if acc_faulted:
        return ACC_CTRL_ERROR
    if long_active:
        return ACC_CTRL_OVERRIDE if override else ACC_CTRL_ACTIVE
    if main_switch_on:
        return ACC_CTRL_ENABLED
    return ACC_CTRL_DISABLED


def acc_hold_type(acc_faulted: bool, long_active: bool, starting: bool, stopping: bool,
                  esp_hold: bool, override: bool, override_begin: bool,
                  long_disabling: bool) -> int:
    """mebcan.acc_hold_type() 1:1. Ohne --stop-and-go sind starting/stopping/esp_hold
    immer False. RAMP_RELEASE verhindert den EPB-Fehler bei niedriger Geschwindigkeit."""
    if acc_faulted:
        return ACC_HMS_NO_REQUEST
    if not long_active:
        return ACC_HMS_RAMP_RELEASE if long_disabling else ACC_HMS_NO_REQUEST
    if override:
        return ACC_HMS_RAMP_RELEASE if override_begin else ACC_HMS_NO_REQUEST
    if starting:
        return ACC_HMS_RELEASE
    if stopping or esp_hold:
        return ACC_HMS_HOLD
    return ACC_HMS_NO_REQUEST


# ─── Laengs-Messages (alle via opendbc CANPacker -> CRC+Counter automatisch) ────

def build_acc18(packer, acc_control: int, acc_hold: int, acceleration: float,
                long_active: bool, speed_kmh: float, stopping: bool = False,
                starting: bool = False, esp_hold: bool = False):
    """ACC_18 (0x14D) — Spiegelt mebcan.create_acc_accel_control inkl. Stop&Go-Feldern.
    ACC_Typ=2 fest: genau das macht carstate.py:336 unter DISABLE_RADAR.
    Den Accel-Wert (inkl. INACTIVE bei full stop) bestimmt der Aufrufer."""
    controlling = acc_control in (ACC_CTRL_ACTIVE, ACC_CTRL_OVERRIDE)
    full_stop_no_start = esp_hold and not starting
    actually_stopping  = stopping and not esp_hold
    # Fork ohne comfort mode: 4.0 m/s³; im gehaltenen Stand 0
    jerk = 4.0 if controlling and not full_stop_no_start else 0.0

    values = {
        "ACC_Typ":                    2,        # ACC_mit_StopAndGo
        "ACC_Status_ACC":             acc_control,
        "ACC_StartStopp_Info":        1 if long_active else 0,
        "ACC_Sollbeschleunigung_02":  acceleration,
        "ACC_zul_Regelabw_unten":     0.0,
        "ACC_zul_Regelabw_oben":      0.0,
        "ACC_neg_Sollbeschl_Grad_02": jerk,
        "ACC_pos_Sollbeschl_Grad_02": jerk,
        "ACC_Anfahren":               1 if starting else 0,
        "ACC_Anhalten":               1 if actually_stopping else 0,
        "ACC_Anhalteweg":             STOP_DISTANCE if actually_stopping else 20.46,
        "ACC_Anforderung_HMS":        acc_hold,
        "ACC_AKTIV_regelt":           1 if acc_control == ACC_CTRL_ACTIVE else 0,
        "Speed":                      speed_kmh,
        "SET_ME_0XFE":                0xFE,
        "SET_ME_0X1":                 0x1,
        "SET_ME_0X9":                 0x9,
    }
    return packer.make_can_msg("ACC_18", BUS, values)


def build_ta01(packer, long_active: bool):
    """TA_01 (0x26B) — nur senden wenn die Kamera es auch sendet (mebcan L246-254)."""
    values = {
        "Travel_Assist_Status":    4 if long_active else 2,
        "Travel_Assist_Request":   0,
        "Travel_Assist_Available": 1,
    }
    return packer.make_can_msg("TA_01", BUS, values)


def build_acc19(packer, acc_control: int, set_speed_kmh: float):
    """ACC_19 (0x300) — ACC-HUD ans Kombi. Minimal (kein Lead/FCW/Tempolimit),
    Konstanten 1:1 aus mebcan.create_acc_hud_control. ACC_HUD_* == ACC_CTRL_* numerisch."""
    controlling = acc_control in (ACC_CTRL_ACTIVE, ACC_CTRL_OVERRIDE)
    values = {
        "ACC_Status_ACC":                acc_control,
        "ACC_Tempolimit":                0,
        "ACC_Wunschgeschw_02":           set_speed_kmh if set_speed_kmh < 250 else 327.36,
        "ACC_Gesetzte_Zeitluecke":       3,
        "ACC_Display_Prio":              1,
        "ACC_Optischer_Fahrerhinweis":   0,
        "ACC_Akustischer_Fahrerhinweis": 0,
        "ACC_Texte_Zusatzanz_02":        0,
        "ACC_Abstandsindex_02":          569,
        "ACC_EGO_Fahrzeug":              1 if acc_control == ACC_CTRL_ACTIVE else 0,
        "Lead_Type_Detected":            0,
        "Lead_Type":                     0,
        "Lead_Distance":                 0,
        "ACC_Enabled":                   1 if controlling else 0,
        "ACC_Standby_Override":          0 if acc_control == ACC_CTRL_ACTIVE else 1,
        "Street_Color":                  1 if controlling else 0,
        "Lead_Brightness":               3 if acc_control == ACC_CTRL_ACTIVE else 0,
        "ACC_Events":                    0,
        "ACC_Event_Wunschgeschw":        0,
        "Zeitluecke_1":                  0, "Zeitluecke_2": 0, "Zeitluecke_3": 0,
        "Zeitluecke_4":                  0, "Zeitluecke_5": 0,
        "Zeitluecke_Farbe":              1 if acc_control in (ACC_CTRL_ENABLED, ACC_CTRL_ACTIVE,
                                                              ACC_CTRL_OVERRIDE) else 0,
        "ACC_Anzeige_Zeitluecke":        0,
        "SET_ME_0X1":                    0x1,
        "SET_ME_0X6A":                   0x6A,
        "SET_ME_0XFFFF":                 0xFFFF,
        "SET_ME_0X7FFF":                 0x7FFF,
    }
    return packer.make_can_msg("ACC_19", BUS, values)


def build_awv03(packer):
    """AWV_03 (0xDB) — AEB-Ersatz, inaktive Default-Werte (mebcan.create_aeb_control,
    MQB_EVO-Variante mit SET_ME_1)."""
    values = {
        "SET_ME_126":         126,
        "SET_ME_30":          30,
        "Timer_SET_ME_254":   254,
        "Speed_SET_ME_254":   254,
        "Accel_SET_ME_1023":  1023,
        "Timer_2_SET_ME_255": 255,
        "Timer_3_SET_ME_126": 126,
        "SET_ME_15":          15,
        "SET_ME_2":           2,
        "SET_ME_1":           1,     # MQB_EVO
    }
    return packer.make_can_msg("AWV_03", BUS, values)


def build_meb_awv01(packer):
    """MEB_AWV_01 (ext 0x16A954AD) — AEB-HUD-Ersatz, stabiler inaktiver Zustand."""
    values = {
        "AWV_Enabled": 1,
        "AWV_Init":    1,
        "SET_ME_1":    1,
        "SET_ME_511":  511,
    }
    return packer.make_can_msg("MEB_AWV_01", BUS, values)


def build_strukturen01(packer):
    """Strukturen_01 (0x24F) — leere Radar-Objekte (Dummy)."""
    return packer.make_can_msg("Strukturen_01", BUS, {})


# ─── UDS Radar-Disable ─────────────────────────────────────────────────────────

def _isotp_sf(payload: list[int]) -> bytes:
    """ISO-TP Single Frame, auf 8 Byte gepadded."""
    sf = bytes([len(payload)]) + bytes(payload)
    return sf + b"\x00" * (8 - len(sf))


def _beat(p, state: dict) -> None:
    """Haelt den Panda-Heartbeat waehrend blockierender Wartephasen am Leben.
    Ohne das faellt der Panda nach ~2 s in SILENT und die UDS-Sequenz stirbt."""
    now = time.monotonic()
    if now - state.get("last", 0.0) > 0.2:
        try:
            p.send_heartbeat()
        except Exception:
            pass
        state["last"] = now


def survey_bus(p, duration: float = 1.5) -> dict:
    """Hoert kurz mit, bevor wir irgendetwas senden:
      engine_on  Motor_54 (0x14C) byte9 bit5 — Vorbedingung fuer Radar-Disable
      acc18      sendet der Radar ACC_18 auf Bus 0?
      tsk        Motor_51 TSK_Status (ACC-Zustand des Autos)
      ta01_cam   sendet die Kamera TA_01? (-> travel_assist_available)
    """
    found = {"engine_on": None, "acc18": False, "tsk": None, "ta01_cam": False,
             "radar_ids": set()}
    hb = {}
    deadline = time.monotonic() + duration
    while time.monotonic() < deadline:
        _beat(p, hb)
        for arb_id, data, bus in (p.can_recv() or []):
            if bus == BUS:
                if arb_id in RADAR_TX_IDS:
                    found["radar_ids"].add(arb_id)
                if arb_id == MSG_MOTOR_54 and len(data) >= 10:
                    found["engine_on"] = bool((data[9] >> 5) & 0x01)
                elif arb_id == MSG_ACC_18:
                    found["acc18"] = True
                elif arb_id == MSG_Motor_51 and len(data) >= 12:
                    found["tsk"] = data[11] & 0x07
            elif bus == CAM_BUS and arb_id == MSG_TA_01:
                found["ta01_cam"] = True
        time.sleep(0.005)
    return found


def uds_radar_disable(p) -> None:
    """Tester Present -> Extended Diagnostic Session -> Programming Session an 0x757.
    Panda muss ALLOUTPUT sein (0x757 sonst nicht in Whitelist). Best effort."""
    hb = {}
    seq = [
        ("Tester Present",              [0x3E, 0x00]),
        ("Extended Diagnostic Session", [0x10, 0x03]),
        ("Programming Session",         [0x10, 0x02]),
    ]
    for name, payload in seq:
        try:
            p.can_send(RADAR_REQ_ADDR, _isotp_sf(payload), BUS)
        except Exception as e:
            print(f"    {name}: TX-Fehler {type(e).__name__}")
            return
        resp = None
        deadline = time.monotonic() + 0.4
        while time.monotonic() < deadline and resp is None:
            _beat(p, hb)
            for arb_id, data, bus in (p.can_recv() or []):
                if bus == BUS and arb_id == RADAR_RESP_ADDR:
                    resp = bytes(data)
                    break
            time.sleep(0.005)
        if resp and len(resp) >= 2 and resp[1] == (payload[0] + 0x40):
            print(f"    {name}: OK ({resp.hex()})")
        elif resp:
            print(f"    {name}: Antwort {resp.hex()}")
        else:
            print(f"    {name}: keine Antwort")


def uds_radar_revive(p) -> None:
    """Best-effort: Default Session (10 01) an 0x757 -> Radar verlaesst Programming-
    Session. Braucht ALLOUTPUT. Bei Misserfolg hilft ein Zuendzyklus (key off/on)."""
    try:
        p.can_send(RADAR_REQ_ADDR, _isotp_sf([0x10, 0x01]), BUS)
        time.sleep(0.05)
    except Exception:
        pass


def keepalive_tester_present(p) -> None:
    """Sofortiges Tester-Present auf 0x700 (funktional), damit zwischen
    Programming-Session und Loop-Start keine S3-Luecke entsteht."""
    try:
        p.can_send(DIAG_KEEPALIVE, _isotp_sf([0x3E, 0x80]), BUS)
    except Exception:
        pass


# ─── Feedback parsen ───────────────────────────────────────────────────────────

def parse_lh_eps_03_angle(data: bytes) -> float:
    if len(data) < 8:
        return 0.0
    raw = data[2] | ((data[3] & 0x0F) << 8)
    angle = raw * 0.15
    if (data[3] >> 7) & 0x01:
        angle = -angle
    return angle


def parse_lh_eps_03_torque(data: bytes) -> float:
    if len(data) < 8:
        return 0.0
    raw = data[5] | ((data[6] & 0x03) << 8)
    if (data[6] >> 7) & 0x01:
        raw = -raw
    return float(raw)


def parse_qfk01_hca_status(data: bytes) -> str:
    if len(data) < 3:
        return "?"
    return _HCA_STATUS.get((data[2] >> 4) & 0x07, f"?{(data[2] >> 4) & 0x07}")


def parse_qfk01_accept(data: bytes) -> int:
    if len(data) < 3:
        return -1
    return (data[2] >> 1) & 0x03


def parse_qfk01_curvature(data: bytes) -> float:
    if len(data) < 8:
        return 0.0
    raw = data[5] | ((data[6] & 0x7F) << 8)
    curv = raw * 6.7e-6
    if not ((data[6] >> 7) & 0x01):
        curv = -curv
    return curv


def parse_esp_21_speed(data: bytes) -> float:
    if len(data) < 6:
        return 0.0
    return (data[4] | (data[5] << 8)) * 0.01


def parse_esp_21_hold(data: bytes) -> bool:
    """ESP_Haltebestaetigung (ESP_21 bit 53 = byte6 bit5): ESP haelt das Auto im Stand.
    Fork carstate.py:356 (MQB_EVO) -> esp_hold_confirmation."""
    if len(data) < 7:
        return False
    return bool((data[6] >> 5) & 0x01)


def parse_motor_51_tsk(data: bytes) -> int:
    """TSK_Status (Motor_51 bit 88|3 = byte11 bits 0-2) — wie volkswagen_meb.h:283.
    2 = bereit/main on, 3/4/5 = ACC engaged, 6/7 = Fehler."""
    if len(data) < 12:
        return -1
    return data[11] & 0x07


def parse_motor_51_gas(data: bytes) -> bool:
    """Fahrpedal > 0 — wie volkswagen_meb.h:324."""
    if len(data) < 3:
        return False
    return (((data[1] >> 4) & 0x0F) | ((data[2] & 0x1F) << 4)) > 0


def parse_motor_14_brake(data: bytes) -> bool:
    """Bremslichtschalter, MOTOR_14 Bit 28 — wie volkswagen_meb.h:319."""
    if len(data) < 4:
        return False
    return bool((data[3] >> 4) & 0x01)


def trigger_value(axis_raw: float) -> float:
    """Xbox-Trigger -> 0.0..1.0 (faengt -1..1 und 0..1 Treibervarianten ab)."""
    return max(0.0, min(1.0, (axis_raw + 1.0) / 2.0))


# ─── Robuste Sendeschleife ─────────────────────────────────────────────────────

def safe_can_send(p, addr: int, data: bytes, bus: int, state: dict) -> bool:
    try:
        p.can_send(addr, data, bus)
        state["errs"] = 0
        return True
    except Exception as e:
        state["errs"] += 1
        if state["errs"] == 1 or state["errs"] % 50 == 0:
            print(f"\n  WARN: CAN-TX-Fehler ({state['errs']}x): {type(e).__name__}", flush=True)
        return False   # Dauerfehler behandelt der Main-Loop (Pause statt Absturz)


def send_msg(p, msg, state: dict) -> bool:
    """packer.make_can_msg() liefert (addr, data, bus)."""
    addr, data, bus = msg
    return safe_can_send(p, addr, data, bus, state)


# ─── Radar-Disable-Ablauf ──────────────────────────────────────────────────────

def perform_radar_disable(p, survey: dict) -> bool:
    """ALLOUTPUT -> UDS-Disable -> Verify. Returns True wenn Radar still."""
    print("\n=== Radar-Disable (UDS) ===")

    eng = survey["engine_on"]
    if eng is True:
        print("  ABBRUCH: Motor laeuft (Motor_54 Engine_On=1).")
        print("  Programming-Session wird bei laufendem Motor abgelehnt.")
        print("  -> Zuendung an, Motor AUS, dann erneut starten.")
        return False
    elif eng is None:
        print("  WARNUNG: Engine-Status unbekannt (Motor_54 nicht gesehen) -- fahre fort.")
    else:
        print("  Motor aus -> Radar-Disable erlaubt.")

    if not survey["acc18"]:
        print("  HINWEIS: vor dem Disable kam kein ACC_18 auf Bus 0 (Radar evtl. schon still).")

    p.set_safety_mode(SAFETY_ALLOUTPUT)
    time.sleep(0.1)

    print("  Sende UDS-Sequenz an Radar (0x757):")
    uds_radar_disable(p)
    keepalive_tester_present(p)

    print("  Pruefe ob Radar noch sendet (ACC_18/ACC_19/AWV_03/MEB_AWV_01/Strukturen_01) ...")
    check = survey_bus(p, duration=0.8)
    keepalive_tester_present(p)
    if check["radar_ids"]:
        names = ", ".join(sorted(RADAR_TX_IDS[a] for a in check["radar_ids"]))
        print(f"  FEHLGESCHLAGEN: Radar sendet weiter ({names}) -> NICHT abgeschaltet.")
        print("  -> Kein Laengsbefehl (Lenkung only). Motor-aus pruefen / neu versuchen.")
        print("     (Sonst wuerde der Panda Relay-Malfunction melden und ALLES blocken.)")
        return False
    print("  OK: Radar still. Wir uebernehmen die Laengsregelung.")
    return True


# ─── Safety-Setup fuer den Control-Loop ────────────────────────────────────────

def setup_control_safety(p, bench: bool, radar_disabled: bool) -> tuple[int, str]:
    # LONG nur zusammen mit DISABLE_RADAR: LONG allein (param=5) nimmt ACC_18/ACC_19 mit
    # check_relay in die TX-Liste. In Kamera-Position sendet der Stock-Radar ACC_18 auf
    # Bus 0 -> nach 1 s relay_malfunction -> auch HCA_03 geblockt (Lenkung tot).
    param = 0
    if bench:
        param |= FLAG_VW_BENCH_TEST
    if radar_disabled:
        param |= FLAG_VW_LONG_CONTROL | FLAG_VW_DISABLE_RADAR
    try:
        p.set_safety_mode(SAFETY_VOLKSWAGEN_MEB, param)
        h = p.health()
        mode = h.get("safety_mode", h.get("safety_model", 0))
        if mode != SAFETY_VOLKSWAGEN_MEB:
            raise RuntimeError(f"Safety-Modus {mode} statt 34")
    except Exception as e:
        sys.exit(
            f"FEHLER: VOLKSWAGEN_MEB Modus nicht verfuegbar: {e}\n"
            "-> Debug-Firmware flashen: python scripts/flash_panda.py"
        )
    parts = []
    if radar_disabled:
        parts.append("LONG")
    if bench:
        parts.append("BENCH")
    if radar_disabled:
        parts.append("DISABLE_RADAR")
    return param, f"VOLKSWAGEN_MEB + {'|'.join(parts) or 'STOCK'} (param={param})"


# ─── Hauptschleife ─────────────────────────────────────────────────────────────

def main() -> None:
    parser = argparse.ArgumentParser(
        description="Xbox-Controller Lenk- und Laengstest (VW MQB Evo, fwdCamera)"
    )
    parser.add_argument("--bench", action="store_true",
                        help="BENCH_TEST-Flag (param-Bit 4): forced controls_allowed.")
    parser.add_argument("--disable-radar", action="store_true",
                        help="Radar per UDS stilllegen und Laengsregelung uebernehmen "
                             "(nur Motor aus). Ohne dies: Lenkung only, kein Laengsbefehl.")
    parser.add_argument("--accel-max", type=float, default=1.0, metavar="MS2",
                        help="Gas-Limit in m/s2 (Default 1.0, hart auf %.1f gedeckelt)." % ACCEL_MAX)
    parser.add_argument("--allow-standstill", action="store_true",
                        help="GEFAEHRLICH: Accel-Injektion auch <3 km/h zulassen (EPB/Park-Bug).")
    parser.add_argument("--stop-and-go", action="store_true",
                        help="EXPERIMENTELL: Stop&Go nach Fork-Muster. Aktivieren weiter erst ab "
                             "3 km/h, danach bleibt Laengs bis in den Stand aktiv: LT bis 0 -> "
                             "Anhalten + ESP-Halten, RT aus dem Stand -> Anfahren.")
    parser.add_argument("--survey-only", action="store_true",
                        help="Nur mitlesen und Bus-Zustand anzeigen (TSK, Radar-ACC_18, "
                             "Kamera-TA_01, Motor). Sendet NICHTS, beendet danach. "
                             "Braucht keinen Controller.")
    args = parser.parse_args()

    accel_max = max(0.0, min(args.accel_max, ACCEL_MAX))

    try:
        import pygame
    except ImportError:
        sys.exit("pygame nicht gefunden -- bitte: pip install pygame")
    try:
        from panda import Panda
    except ImportError:
        sys.exit("pandacan nicht gefunden -- bitte: pip install pandacan")
    try:
        from opendbc.can import CANPacker
    except ImportError:
        sys.exit("opendbc nicht gefunden -- bitte: pip install -e '.[panda]'")

    packer = CANPacker("vw_mqbevo")

    # ── Controller ZUERST (vor dem Radar-Disable!) ────────────────────────────
    # Wichtig: pygame/Joystick/Logfile-Init dauert teils Sekunden. Passiert das
    # NACH dem Programming-Session-Request, reisst die S3-Luecke (~5 s) und der
    # Radar wacht wieder auf. Darum alles Langsame vorher erledigen.
    joy = None
    log_f = None
    if not args.survey_only:
        pygame.init()
        pygame.joystick.init()
        if pygame.joystick.get_count() == 0:
            pygame.quit()
            sys.exit("Kein Controller gefunden!")
        joy = pygame.joystick.Joystick(0)
        joy.init()
        print(f"Controller: {joy.get_name()}")
        print("  Linker Stick X -> Lenkung | RT (Axis 5) -> Gas | LT (Axis 4) -> Bremse")
        print("  A -> Aktivieren | B -> Deaktivieren | Ctrl+C -> Beenden")
        print("  X -> Lenkmodus DIREKT/HALTEN | Y -> im Halte-Modus gerade stellen")

    # Logfile nur anlegen, wenn auch geloggt wird -- --survey-only liest nur.
    log_path = None
    logw = None
    if not args.survey_only:
        log_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs")
        os.makedirs(log_dir, exist_ok=True)
        log_path = os.path.join(log_dir, f"acclog_{datetime.datetime.now():%Y%m%d_%H%M%S}.csv")
        log_f = open(log_path, "w", newline="")
        logw = csv.writer(log_f)
        logw.writerow(["t", "active", "long_active", "override", "acc_control", "acc_hold",
                       "cmd_curv", "cmd_power", "hca_status", "hca_accept", "eps_angle_deg",
                       "meas_curv", "driver_torque", "speed_kmh", "accel_cmd", "accel_sent",
                       "tsk_status", "gas_pressed", "brake_pressed",
                       "controls_allowed", "safety_tx_blocked", "faults",
                       "stopping", "starting", "esp_hold", "hold_mode", "stick_x"])
        print(f"  Logge nach: {log_path}")

    # ── Panda ─────────────────────────────────────────────────────────────────
    print("\nVerbinde Panda ...")
    try:
        p = Panda()
    except Exception as e:
        if log_f is not None:
            log_f.close()
            os.remove(log_path)
        print(f"Kein Panda gefunden ({e}).")
        print("  -> USB-Kabel und Harness pruefen, Zuendung an?")
        print("  -> Laeuft schon ein anderes Script auf dem Panda? Nur eines gleichzeitig!")
        sys.exit(1)
    p.set_can_speed_kbps(BUS, 500)
    print(f"  Panda {p.get_version()}")

    # Read-only mithoeren, bevor wir irgendetwas senden.
    p.set_safety_mode(SAFETY_SILENT)
    print("  Hoere Bus ab (read-only) ...")
    survey = survey_bus(p, duration=1.5)
    tsk_txt = "?" if survey["tsk"] is None else str(survey["tsk"])
    print(f"    Motor_51 TSK_Status = {tsk_txt}   (2=bereit, 3/4/5=ACC aktiv, 6/7=Fehler)")
    print(f"    Radar ACC_18 auf Bus 0: {'ja' if survey['acc18'] else 'nein'}")
    print(f"    Kamera TA_01 auf Bus 2: {'ja' if survey['ta01_cam'] else 'nein'}")
    if survey["engine_on"] is not None:
        print(f"    Motor laeuft: {'ja' if survey['engine_on'] else 'nein'}")

    send_ta01 = survey["ta01_cam"]   # Fork: nur wenn travel_assist_available

    if args.survey_only:
        tsk = survey["tsk"]
        print("\n  Deutung:")
        if tsk is None:
            print("    TSK unbekannt - Motor_51 nicht gesehen. Zuendung wirklich an?")
        elif tsk == 0:
            print("    TSK=0 -> ACC-Hauptschalter AUS. So wuerde das Auto unser ACC_18")
            print("            ignorieren. Vor dem Fahrtest Tempomat einschalten.")
        elif tsk in (2, 3, 4, 5):
            print(f"    TSK={tsk} -> ACC bereit/aktiv. Das ist der Zustand, den wir brauchen.")
        elif tsk in (6, 7):
            print(f"    TSK={tsk} -> ACC im FEHLER. Erst klaeren, Laengs geht so nicht.")
        if survey["acc18"]:
            print("    Radar sendet ACC_18 -> laeuft normal, muss fuer Laengs abgeschaltet werden.")
        else:
            print("    Kein ACC_18 auf Bus 0 -> Radar schon still ODER ACC-System aus.")
        print("\n  --survey-only: es wurde nichts gesendet. Beende.")
        p.set_safety_mode(SAFETY_SILENT)
        p.close()
        return

    # ── Radar-Disable (optional) ──────────────────────────────────────────────
    radar_disabled = False
    if args.disable_radar:
        radar_disabled = perform_radar_disable(p, survey)
        if not radar_disabled:
            print("\n  Hinweis: Laengsregelung deaktiviert. Lenkung laeuft trotzdem.")
    else:
        print("\n  Kein --disable-radar -> Lenkung only (Stock-Radar laeuft, kein ACC-Befehl).")

    long_enabled = radar_disabled   # nur mit stillem Radar duerfen wir ACC senden

    # ── Control-Safety setzen ─────────────────────────────────────────────────
    param, label = setup_control_safety(p, bench=args.bench, radar_disabled=radar_disabled)
    if long_enabled:
        keepalive_tester_present(p)   # sofort nach dem Moduswechsel, kein S3-Loch
    print(f"\n  Safety: {label}")
    print("  Sende Heartbeats im Loop (Totmann aktiv).")
    if long_enabled:
        print(f"  Laengs AKTIV. Gas-Limit +{accel_max:.1f} m/s2  Bremse {ACCEL_MIN:.1f} m/s2")
        print(f"  TA_01 senden: {'ja' if send_ta01 else 'nein (Kamera sendet keins)'}")
        print("  ACHTUNG: AEB ist AUS. Fuss auf der echten Bremse. Nicht <3 km/h injizieren"
              + (" (--allow-standstill aktiv!)" if args.allow_standstill else "") + ".")
        if args.stop_and_go:
            print("  STOP&GO (experimentell): A wirkt ab 3 km/h; dann LT bis 0 = Anhalten+Halten,")
            print("  RT aus dem Stand = Anfahren. Echte Bremse beendet Laengs sofort.")
    else:
        print("  Laengs INAKTIV (Lenkung only).")
    print()

    # ── Zustaende ─────────────────────────────────────────────────────────────
    active          = False
    standstill_test = args.bench
    period          = 1.0 / RATE_HZ
    eps_angle       = 0.0
    eps_hca_str     = "?"
    eps_hca_prev    = "?"
    hca_accept      = -1
    meas_curv       = 0.0
    driver_torque   = 0.0
    speed_kmh       = 0.0
    tsk_status      = survey["tsk"] if survey["tsk"] is not None else -1
    gas_pressed     = False
    brake_pressed   = False
    ctrl_allowed    = "?"
    tx_blocked      = "?"
    faults          = "?"
    steering_power  = 0.0
    curvature_last  = 0.0
    accel_cmd       = 0.0
    tx_state        = {"errs": 0}
    f               = 0           # Frame-Zaehler @ 50 Hz
    recover_hold    = 0
    long_disabled_counter = 0
    long_override_counter = 0
    relay_warned    = False
    hold_mode       = False       # Lenkmodus: False = direkt, True = halten (Taste X)
    hold_target     = 0.0         # Halte-Modus: Ziel als Anteil von curv_max (-1..1)
    btn_x_prev      = False
    esp_hold        = False       # ESP_21.ESP_Haltebestaetigung
    long_latched    = False       # Stop&Go: einmal >=3 km/h aktiviert -> bleibt bis in den Stand
    stopping        = False
    starting        = False
    stopped_latched = False       # war im Stand -> RT darf Anfahr-Modus ausloesen
    paused          = False       # Auto aus / USB haengt -> nichts senden, warten
    last_rx         = time.monotonic()
    t_start         = time.monotonic()

    try:
        while True:
            t0 = time.monotonic()
            pygame.event.pump()
            f += 1

            # Heartbeat (~5 Hz)
            if f % 10 == 0:
                try:
                    p.send_heartbeat()
                except Exception:
                    pass

            # CAN lesen
            for arb_id, data, bus in (p.can_recv() or []):
                if bus != BUS:
                    continue
                last_rx = t0
                if arb_id == MSG_LH_EPS_03 and len(data) >= 8:
                    eps_angle = parse_lh_eps_03_angle(data)
                    driver_torque = parse_lh_eps_03_torque(data)
                elif arb_id == MSG_QFK_01 and len(data) >= 8:
                    eps_hca_str = parse_qfk01_hca_status(data)
                    hca_accept = parse_qfk01_accept(data)
                    meas_curv = parse_qfk01_curvature(data)
                elif arb_id == MSG_ESP_21 and len(data) >= 6:
                    speed_kmh = parse_esp_21_speed(data)
                    esp_hold = parse_esp_21_hold(data)
                elif arb_id == MSG_Motor_51 and len(data) >= 12:
                    tsk_status = parse_motor_51_tsk(data)
                    gas_pressed = parse_motor_51_gas(data)
                elif arb_id == MSG_MOTOR_14 and len(data) >= 4:
                    brake_pressed = parse_motor_14_brake(data)

            # HCA-Statuswechsel melden
            if eps_hca_str != eps_hca_prev:
                rel = time.monotonic() - t_start
                print(f"\n>>> t+{rel:6.2f}s  HCA {eps_hca_prev} -> {eps_hca_str}  "
                      f"(accept={hca_accept}, v={speed_kmh:.1f}, TSK={tsk_status})", flush=True)
                eps_hca_prev = eps_hca_str

            # Health (~2 Hz)
            if f % 25 == 0:
                try:
                    h = p.health()
                    ctrl_allowed = h.get("controls_allowed", "?")
                    tx_blocked = h.get("safety_tx_blocked", "?")
                    faults = h.get("faults", "?")
                except Exception:
                    pass
                if isinstance(faults, int) and faults & FAULT_RELAY_MALFUNCTION and not relay_warned:
                    relay_warned = True
                    print("\n  FEHLER: Panda meldet RELAY-MALFUNCTION -> ALLE TX geblockt (auch Lenkung).\n"
                          "  Ein anderes Steuergeraet sendet eine unserer Nachrichten auf Bus 0:\n"
                          "    - HCA_03/LDW_02 von der Kamera  -> Lane Assist an? (geht nach Zuendung wieder an)\n"
                          "    - ACC_18/AWV_03/... vom Radar   -> Radar nicht (mehr) abgeschaltet\n"
                          "  Bleibt bis zum Neustart des Scripts gesetzt.", flush=True)

            # ── Auto aus / USB haengt -> pausieren statt abstuerzen ───────────
            rx_dead = time.monotonic() - last_rx > BUS_TIMEOUT_S
            tx_dead = tx_state["errs"] >= TX_PAUSE_ERRS
            if rx_dead or tx_dead:
                if not paused:
                    paused = True
                    active = False
                    why = "kein CAN-Empfang (Zuendung aus?)" if rx_dead else "CAN-TX haengt (USB-Timeout)"
                    if long_enabled:
                        # Ohne Radar-Ersatz-Stream wacht der Radar auf; nach Zuendzyklus ist
                        # der Disable eh weg -> Weitermachen wuerde Relay-Malfunction geben.
                        print(f"\n\n  {why} -> Laengs-Lauf beendet (Radar-Disable ist damit verloren).")
                        break
                    print(f"\n\n  {why} -> Senden pausiert, warte auf Auto ... (Ctrl+C beendet)", flush=True)
                if f % RATE_HZ == 0:   # 1 Hz Probe-Frame (Standby), testet ob TX wieder geht
                    safe_can_send(p, 0x303, build_hca03(0.0, 0.0, False), BUS, tx_state)
                time.sleep(max(0.0, period - (time.monotonic() - t0)))
                continue
            if paused:
                paused = False
                steering_power = 0.0
                curvature_last = 0.0
                recover_hold   = RECOVER_HOLD_FRAMES
                print("\n  Auto/USB wieder da -> STANDBY. Mit A neu aktivieren.", flush=True)

            # Buttons
            if joy.get_button(0):
                active = True
            if joy.get_button(1):
                active = False
            # Echte Bremse = Fahrer uebernimmt -> Laengsregelung sofort abgeben
            if brake_pressed:
                active = False

            # ── Lenkung ───────────────────────────────────────────────────────
            # X schaltet zwischen Direkt- und Halte-Modus, Y stellt das Halte-Ziel gerade
            btn_x, btn_y = joy.get_button(2), joy.get_button(3)
            if btn_x and not btn_x_prev:
                hold_mode = not hold_mode
                print(f"\n>>> Lenkmodus: {'HALTEN (Stick dreht weiter, Loslassen haelt)' if hold_mode else 'DIREKT (Stick = Einschlag)'}",
                      flush=True)
            btn_x_prev = btn_x
            if btn_y:
                hold_target = 0.0

            raw_x = joy.get_axis(0)
            if abs(raw_x) < DEADZONE:
                raw_x = 0.0
            stick = STEER_EXPO * raw_x ** 3 + (1.0 - STEER_EXPO) * raw_x   # Expo-Kennlinie
            # Voller Stick = groesste bei dieser Geschwindigkeit erlaubte Krümmung
            curv_max, curv_slew = curvature_limits(speed_kmh / 3.6, period)

            # Auto-Recovery: bei preempted/fault/rejected Befehl zuruecknehmen
            controllable = eps_hca_str not in ("preempted", "fault", "rejected", "FAULT")
            if not controllable:
                recover_hold = RECOVER_HOLD_FRAMES
            elif recover_hold > 0:
                recover_hold -= 1
            steer_active = active and controllable and recover_hold == 0

            if hold_mode:
                if steer_active:
                    hold_target = max(-1.0, min(1.0, hold_target + stick * HOLD_RATE * period))
                else:
                    # Waehrend Fahrer-Uebernahme / Standby: Ziel = aktueller Einschlag,
                    # damit es nach dem Wieder-Aktivieren nicht zur alten Position zieht
                    hold_target = max(-1.0, min(1.0, meas_curv / curv_max)) if curv_max > 0 else 0.0
                curv_target = hold_target * curv_max
            else:
                curv_target = stick * curv_max

            hca_enabled, curv_goal, steering_power = ramp_steering_power(
                steer_active, steering_power, curv_target, meas_curv,
                speed_kmh / 3.6, driver_torque=driver_torque, standstill_test=standstill_test,
            )
            if hca_enabled:
                # Jerk- und Querbeschleunigungs-Limit wie Safety (sonst blockt der Panda den Frame)
                curvature = max(curvature_last - curv_slew, min(curvature_last + curv_slew, curv_goal))
                curvature = max(-curv_max, min(curv_max, curvature))
            else:
                curvature = 0.0   # Kraft ist dann 0 — Krümmung darf sofort auf 0
            curvature_last = curvature
            safe_can_send(p, 0x303, build_hca03(curvature, steering_power, hca_enabled), BUS, tx_state)

            # ── Laengs ────────────────────────────────────────────────────────
            rt = trigger_value(joy.get_axis(5))   # Gas
            lt = trigger_value(joy.get_axis(4))   # Bremse
            below_standstill = speed_kmh < STANDSTILL_KMH and not args.allow_standstill
            if not (long_enabled and active):
                long_latched = False
            elif not below_standstill:
                long_latched = True
            if args.stop_and_go:
                # Aktivieren nur ab 3 km/h, danach aktiv bleiben bis in den Stand (wie Fork:
                # kein abruptes Aussteigen bei niedrigem Tempo)
                long_active = long_latched
            else:
                long_active = long_enabled and active and not below_standstill

            # ── Stop&Go-Zustand (Fork: stopping / starting / esp_hold) ────────
            gas_req = rt > TRIGGER_ON
            if long_active and args.stop_and_go:
                stopping = not gas_req and (speed_kmh < V_STOPPING_KMH or stopping)
                if stopping or esp_hold:
                    stopped_latched = True
                elif speed_kmh > V_STARTING_KMH:
                    stopped_latched = False
                starting = gas_req and stopped_latched and speed_kmh <= V_STARTING_KMH
            else:
                stopping = starting = stopped_latched = False

            # Fork-Zustandsmaschine (carcontroller.py L191-205)
            override = gas_pressed
            long_override_counter = min(long_override_counter + 1, 5) if override else 0
            override_begin = override and long_override_counter < 5

            long_disabled_counter = min(long_disabled_counter + 1, 5) if not long_active else 0
            long_disabling = not long_active and long_disabled_counter < 5

            main_switch_on = tsk_status in (2, 3, 4, 5)
            acc_faulted    = tsk_status in (6, 7)

            acc_control = acc_control_value(main_switch_on, acc_faulted, long_active, override)
            acc_hold    = acc_hold_type(acc_faulted, long_active, starting, stopping, esp_hold,
                                        override, override_begin, long_disabling)

            if long_active:
                accel_target = max(ACCEL_MIN, min(accel_max, rt * accel_max - lt * abs(ACCEL_MIN)))
            else:
                accel_target = 0.0
            # Gas sanft aufbauen, Bremsen (und Bremse loesen) schneller
            gas_rising = accel_target > accel_cmd and accel_cmd >= 0.0
            max_delta = (ACCEL_SLEW if gas_rising else BRAKE_SLEW) * period
            accel_cmd += max(-max_delta, min(max_delta, accel_target - accel_cmd))
            if starting:
                # startAccel auch in den Rampenwert uebernehmen -> kein Einbruch nach dem Anfahren
                accel_cmd = max(accel_cmd, START_ACCEL)

            # mebcan.create_acc_accel_control L209-217
            if not long_active:
                accel_sent = ACCEL_INACTIVE
            elif override:
                accel_sent = ACCEL_OVERRIDE
            elif stopping and esp_hold:
                accel_sent = ACCEL_INACTIVE   # full stop: ESP haelt (HMS HOLD)
            else:
                accel_sent = accel_cmd
                if stopping:
                    accel_sent = min(accel_sent, STOP_ACCEL)

            if long_enabled:
                # Radar-Ersatz + ACC dauerhaft streamen (auch ohne A-Button!)
                send_msg(p, build_acc18(packer, acc_control, acc_hold, accel_sent,
                                        long_active, speed_kmh, stopping=stopping,
                                        starting=starting, esp_hold=esp_hold), tx_state)
                if send_ta01:
                    send_msg(p, build_ta01(packer, long_active), tx_state)
                if f % 3 == 1:    # ~16 Hz
                    send_msg(p, build_acc19(packer, acc_control, speed_kmh), tx_state)
                if f % 2 == 1:    # 25 Hz
                    send_msg(p, build_strukturen01(packer), tx_state)
                if f % 10 == 1:   # 5 Hz
                    send_msg(p, build_meb_awv01(packer), tx_state)
                if f % 50 == 1:   # 1 Hz — startet auf Frame 1, kein S3-Loch
                    send_msg(p, build_awv03(packer), tx_state)
                    safe_can_send(p, DIAG_KEEPALIVE, _isotp_sf([0x3E, 0x80]), BUS, tx_state)

            # ── Logger ────────────────────────────────────────────────────────
            logw.writerow([f"{time.monotonic() - t_start:.3f}", int(active), int(long_active),
                           int(override), acc_control, acc_hold,
                           f"{curvature:.5f}", f"{steering_power:.1f}", eps_hca_str, hca_accept,
                           f"{eps_angle:.1f}", f"{meas_curv:.5f}", f"{driver_torque:.0f}",
                           f"{speed_kmh:.1f}", f"{accel_cmd:.3f}", f"{accel_sent:.3f}",
                           tsk_status, int(gas_pressed), int(brake_pressed),
                           ctrl_allowed, tx_blocked, faults,
                           int(stopping), int(starting), int(esp_hold),
                           int(hold_mode), f"{raw_x:+.3f}"])

            # ── Statuszeile ───────────────────────────────────────────────────
            arrow = "<<" if curvature > 0.001 else (">>" if curvature < -0.001 else " |")
            lstate = ("AKTIV  " if hca_enabled else "STANDBY") + (" HALT" if hold_mode else "")
            if not long_enabled:
                astr = "Laengs:aus"
            elif override:
                astr = "Accel:OVERRIDE"
            elif long_active:
                sg = (" HOLD" if stopping and esp_hold else " STOP" if stopping
                      else " START" if starting else "")
                astr = f"Accel:{accel_sent if accel_sent != ACCEL_INACTIVE else 0.0:+5.2f}{sg}"
            else:
                astr = "Accel:standby" + (" <3km/h" if below_standstill and active else "")
            print(f"\r[{lstate}] {arrow} K:{curvature:+.4f} P:{steering_power:4.1f}%  "
                  f"| {astr} S{acc_control}H{acc_hold} | EPS:{eps_angle:+6.1f} HCA:{eps_hca_str} "
                  f"TSK:{tsk_status} | {speed_kmh:.1f}km/h   ",
                  end="", flush=True)

            time.sleep(max(0.0, period - (time.monotonic() - t0)))

    except KeyboardInterrupt:
        print("\n\nStoppe ...")
    finally:
        try:
            p.can_send(0x303, build_hca03(0.0, 0.0, False), BUS)
            time.sleep(0.05)
        except Exception:
            pass
        if radar_disabled:
            print("Versuche Radar wieder zu aktivieren (Default Session) ...")
            try:
                p.set_safety_mode(SAFETY_ALLOUTPUT)
                time.sleep(0.05)
                uds_radar_revive(p)
            except Exception:
                pass
            print("  Falls Front-Assist im Dash weiter Fehler zeigt: Zuendzyklus (key off/on).")
        try:
            if log_f is not None:
                log_f.close()
                print(f"Log gespeichert: {log_path}")
        except Exception:
            pass
        try:
            p.set_safety_mode(SAFETY_SILENT)
            p.close()
        except Exception:
            pass
        pygame.quit()
        print("Getrennt.")


if __name__ == "__main__":
    main()
