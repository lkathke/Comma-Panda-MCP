#!/usr/bin/env python3
"""
KLR_01 (0x25D) - Hands-on-Signal des kapazitiven Lenkrads an die Kamera senden.

Zweck
-----
Die Frontkamera erwartet fuer Travel Assist ein Hands-on-Signal. Im Serienauto
kommt das als KLR_01 vom **Gateway** (die Lenkradelektronik haengt am Gateway,
nicht direkt am ADAS-Bus). Dieses Script versorgt die Kamera mit KLR_01 -
gespeist aus einem ECHTEN Sensor am Lenkrad.

Zwei Betriebsarten, automatisch erkannt:
  MITM   Gateway sendet KLR_01 auf Bus 0 -> wir uebernehmen dessen Status-/
         Fehlerbits und ueberschreiben nur die Touch-Felder. Zwingend noetig,
         sobald ein KLR-Modul verbaut ist: der Panda blockt die Gateway-Kopie
         Richtung Kamera statisch (check_relay=true, safety.h:276), d.h. ohne
         uns bekommt die Kamera GAR KEIN KLR_01 mehr.
  SYNTH  Kein Gateway-KLR_01 (Auto ohne kapazitives Lenkrad) -> wir bauen die
         Message komplett selbst, Counter freilaufend.

Wichtig
-------
Die Kamera reagiert nur, wenn Travel Assist in ihr auch CODIERT ist. Ist die
TA-Funktion nicht freigeschaltet, aendert KLR_01 gar nichts. Das ist ein
Codier-/Teilenummern-Thema, kein CAN-Thema.

Sensor & Fail-Safe
------------------
Der Sensorwert kommt ueber serielle Schnittstelle von einem Mikrocontroller
(ESP32/Arduino), eine Zeile je Messung:

    T:0.83\\n          (0.0 = keine Hand, 1.0 = voller Kontakt)

Fail-safe by design - jede dieser Bedingungen ergibt SOFORT "keine Haende":
  * kein Sensor-Update seit --sensor-timeout Sekunden (Kabelbruch, MCU haengt)
  * Wert nicht parsebar oder ausserhalb 0.0..1.0
  * serielle Verbindung weg
Ein offener/abgezogener Eingang darf niemals "Haende dran" bedeuten.

Safety-Mode
-----------
KLR_01 steht bereits im STOCK-TX-Satz (volkswagen_meb.h:158), es braucht also
weder LONG_CONTROL noch das BENCH-Flag noch controls_allowed. Wir laufen mit
VOLKSWAGEN_MEB param=0 und fassen sonst nichts an.

Beispiele
---------
  # Ohne Hardware testen - realistische Fake-Daten, 8s an / 4s aus
  python scripts/klr_touch_emu.py --simulate cycle

  # Ohne Hardware, dauerhaft "gegriffen"
  python scripts/klr_touch_emu.py --simulate

  # CAN-Pfad manuell testen (rechter Trigger = Griffstaerke)
  python scripts/klr_touch_emu.py --controller

  # Echter Sensor am COM5
  python scripts/klr_touch_emu.py --serial COM5

  # Nur mitlesen, nichts senden
  python scripts/klr_touch_emu.py --dry-run
"""

from __future__ import annotations

import argparse
import csv
import datetime
import os
import sys
import time

# ─── Konfiguration ─────────────────────────────────────────────────────────────

BUS_CAR = 0        # Auto-/Gateway-Seite
BUS_CAM = 2        # Kamera-Seite  <- hierhin geht das Touch-Signal
MSG_KLR_01 = 0x25D

DEFAULT_RATE_HZ = 20      # KLR_01-Zykluszeit steht NICHT im DBC -> Annahme 50 ms.
                          # Im MITM-Modus synchronisieren wir uns ohnehin aufs Gateway.
SENSOR_TIMEOUT  = 0.5     # s ohne Sensorwert -> haende weg (fail-safe)

# Touch-Werte fuer "Haende dran" - exakt die des Forks (mebcan.create_capacitive_wheel_touch)
KLR_ON_INTENSITY = (80, 200, 10)
KLR_ON_AUSWERTUNG = 10

SAFETY_SILENT         = 0
SAFETY_VOLKSWAGEN_MEB = 34


# ─── KLR_01 bauen / parsen ─────────────────────────────────────────────────────

def parse_klr01_stock(data: bytes) -> dict:
    """COUNTER (8|4) und die vier Statusbits (12..15) liegen alle in Byte 1."""
    return {
        "COUNTER":              data[1] & 0x0F,
        "KLR_Fehler":          (data[1] >> 4) & 1,
        "KLR_ResponseError":   (data[1] >> 5) & 1,
        "KLR_Lokalaktiv":      (data[1] >> 6) & 1,
        "KLR_Fehler_Codierung":(data[1] >> 7) & 1,
    }


def build_klr01(packer, bus: int, counter: int, touch: float, stock: dict | None,
                zone_scale: tuple[float, float, float] = (1.0, 1.0, 1.0)):
    """KLR_01 bauen. CHECKSUM (0|8) und COUNTER (8|4) fuellt der CANPacker.

    touch:      0.0..1.0 vom Sensor. 0.0 => alle Touch-Felder 0 (keine Haende).
    stock:      im MITM-Modus die Statusbits des Gateways, sonst None (SYNTH).
    zone_scale: Feinfaktor je Touch-Zone. Ein echtes Lenkrad liefert in den drei
                Zonen nie exakt proportionale Werte; der Simulator nutzt das, um
                plausibel auszusehen. Echte Sensoren lassen es auf (1,1,1).
    """
    values = {
        "KLR_Fehler":           0,
        "KLR_ResponseError":    0,
        "KLR_Lokalaktiv":       1,
        "KLR_Fehler_Codierung": 0,
    }
    if stock is not None:
        # Status-/Fehlerbits des Gateways unveraendert durchreichen
        for k in ("KLR_Fehler", "KLR_ResponseError", "KLR_Lokalaktiv", "KLR_Fehler_Codierung"):
            values[k] = stock[k]

    values["COUNTER"] = counter % 16

    if touch > 0.0:
        t = min(1.0, max(0.0, touch))
        vals = [min(250, max(0, int(round(KLR_ON_INTENSITY[i] * t * zone_scale[i]))))
                for i in range(3)]
        values.update({
            "KLR_Touchintensitaet_1": vals[0],
            "KLR_Touchintensitaet_2": vals[1],
            "KLR_Touchintensitaet_3": vals[2],
            "KLR_Touchauswertung":    KLR_ON_AUSWERTUNG,
        })
    else:
        values.update({
            "KLR_Touchintensitaet_1": 0,
            "KLR_Touchintensitaet_2": 0,
            "KLR_Touchintensitaet_3": 0,
            "KLR_Touchauswertung":    0,
        })
    return packer.make_can_msg("KLR_01", bus, values)


# ─── Sensor-Quellen ────────────────────────────────────────────────────────────

class SensorBase:
    """Liefert (touch 0.0..1.0, ok). ok=False => fail-safe, haende weg."""
    name = "?"
    simulated = False      # True => Daten sind erfunden, wird ueberall markiert

    def read(self) -> tuple[float, bool]:
        raise NotImplementedError

    def zone_scale(self) -> tuple[float, float, float]:
        """Feinfaktor je Touch-Zone. Echte Sensoren: neutral."""
        return (1.0, 1.0, 1.0)

    def close(self) -> None:
        pass


class SerialSensor(SensorBase):
    """Echter Sensor am Mikrocontroller. Erwartet Zeilen 'T:<float>'.

    Fail-safe: kein Update seit SENSOR_TIMEOUT, unparsebarer Wert, Wert
    ausserhalb 0..1 oder Portfehler => (0.0, False).
    """

    def __init__(self, port: str, baud: int, timeout: float):
        try:
            import serial  # pyserial
        except ImportError:
            sys.exit("pyserial nicht gefunden -- bitte: pip install pyserial")
        self.name = f"Serial {port}@{baud}"
        self._timeout = timeout
        self._last_val = 0.0
        self._last_ts = 0.0
        self._buf = b""
        self._fault = False   # Messwert kam an, war aber kaputt -> sofort fail-safe
        try:
            self._ser = serial.Serial(port, baud, timeout=0)
        except Exception as e:
            sys.exit(f"Serieller Port {port} nicht zu oeffnen: {e}")

    def read(self) -> tuple[float, bool]:
        try:
            chunk = self._ser.read(256)
            if chunk:
                self._buf += chunk
                while b"\n" in self._buf:
                    line, self._buf = self._buf.split(b"\n", 1)
                    line = line.strip()
                    if not line.startswith(b"T:"):
                        # Fremdzeile (MCU-Bootmeldung, Debugtext) -> ignorieren.
                        # Verlaengert die Gueltigkeit NICHT, der Watchdog laeuft weiter.
                        continue
                    # Ab hier ist es ein Messwert. Ist er kaputt, ist das ein
                    # SENSORFEHLER -> sofort fail-safe, nicht auf den Watchdog warten
                    # (sonst haelt der letzte gute Wert bis zu --sensor-timeout
                    #  faelschlich "Haende dran" aufrecht).
                    try:
                        v = float(line[2:])
                    except ValueError:
                        self._fault = True
                        continue
                    if not (0.0 <= v <= 1.0):
                        self._fault = True
                        continue
                    self._fault = False
                    self._last_val = v
                    self._last_ts = time.monotonic()
                if len(self._buf) > 4096:
                    self._buf = b""       # Schutz gegen Muellflut
        except Exception:
            return 0.0, False             # Port weg -> fail-safe

        if self._fault:
            return 0.0, False             # kaputter Messwert -> fail-safe
        if time.monotonic() - self._last_ts > self._timeout:
            return 0.0, False             # keine Daten -> Watchdog -> fail-safe
        return self._last_val, True

    def close(self) -> None:
        try:
            self._ser.close()
        except Exception:
            pass


class ControllerSensor(SensorBase):
    """Bench-Ersatz: rechter Trigger simuliert die Griffstaerke.
    Nur zum Testen des CAN-Pfads, ersetzt keinen Sensor im Fahrbetrieb."""

    name = "Controller (rechter Trigger = Griffstaerke)"

    def __init__(self, joy):
        self._joy = joy

    def read(self) -> tuple[float, bool]:
        import pygame
        pygame.event.pump()
        raw = self._joy.get_axis(5)
        return max(0.0, min(1.0, (raw + 1.0) / 2.0)), True


class SimulatedSensor(SensorBase):
    """Erfundene, aber realistisch aussehende Sensordaten - zum Pruefen des
    CAN-Pfads ohne Hardware.

    Ein konstanter Wert waere unbrauchbar: ein echtes kapazitives Lenkrad
    liefert nie einen flachen Wert. Nachgebildet werden deshalb
      * langsame Drift (Random Walk, Hand verrutscht / Griff aendert sich)
      * Messrauschen je Sample
      * leicht unterschiedliche Werte in den drei Touch-Zonen
    Beim Loslassen gehen alle Zonen sauber auf 0.

    Muster:
      grip     dauerhaft gegriffen
      cycle    8 s gegriffen / 4 s losgelassen - der aussagekraeftigste Test:
               zeigt, ob die Kamera auf BEIDE Zustaende reagiert
      release  15 s gegriffen, danach dauerhaft los
    """

    simulated = True

    def __init__(self, pattern: str = "grip", seed: int | None = None):
        import random
        self.name = f"SIMULIERT ({pattern}) - keine echten Sensordaten"
        self.pattern = pattern
        self._rng = random.Random(seed)
        self._t0 = time.monotonic()
        self._walk = 0.0
        self._zones = (1.0, 1.0, 1.0)

    def _target(self, t: float) -> float:
        if self.pattern == "cycle":
            return 1.0 if (t % 12.0) < 8.0 else 0.0
        if self.pattern == "release":
            return 1.0 if t < 15.0 else 0.0
        return 1.0                     # "grip"

    def read(self) -> tuple[float, bool]:
        t = time.monotonic() - self._t0

        if self._target(t) <= 0.0:     # losgelassen: sauber auf 0
            self._walk *= 0.8
            self._zones = (1.0, 1.0, 1.0)
            return 0.0, True

        # langsame Drift (Random Walk, begrenzt) + Messrauschen
        self._walk = max(-0.18, min(0.18, self._walk + self._rng.gauss(0.0, 0.010)))
        value = 0.82 + self._walk + self._rng.gauss(0.0, 0.015)

        # Zonen leicht entkoppeln - nie exakt proportional
        self._zones = tuple(1.0 + self._rng.gauss(0.0, 0.04) for _ in range(3))

        return max(0.05, min(1.0, value)), True

    def zone_scale(self) -> tuple[float, float, float]:
        return self._zones


# ─── Bus-Survey ────────────────────────────────────────────────────────────────

def survey(p, duration: float = 1.5) -> dict:
    """Vor dem ersten Senden mitlesen: sendet das Gateway KLR_01 (Bus 0)?
    Taucht KLR_01 auf Bus 2 auf (waere Relay-Malfunction-Ausloeser)?"""
    out = {"stock_bus0": None, "seen_bus2": False, "count0": 0, "rate_hz": None}
    first_ts = last_ts = None
    hb = 0.0
    deadline = time.monotonic() + duration
    while time.monotonic() < deadline:
        now = time.monotonic()
        if now - hb > 0.2:
            try:
                p.send_heartbeat()
            except Exception:
                pass
            hb = now
        for arb_id, data, bus in (p.can_recv() or []):
            if arb_id != MSG_KLR_01:
                continue
            if bus == BUS_CAR and len(data) >= 8:
                out["stock_bus0"] = bytes(data)
                out["count0"] += 1
                if first_ts is None:
                    first_ts = time.monotonic()
                last_ts = time.monotonic()
            elif bus == BUS_CAM:
                out["seen_bus2"] = True
        time.sleep(0.005)
    if out["count0"] > 1 and first_ts and last_ts and last_ts > first_ts:
        out["rate_hz"] = (out["count0"] - 1) / (last_ts - first_ts)
    return out


# ─── Main ──────────────────────────────────────────────────────────────────────

def main() -> None:
    ap = argparse.ArgumentParser(
        description="KLR_01 Hands-on-Signal an die Frontkamera senden (VW MQB Evo)")
    src = ap.add_mutually_exclusive_group()
    src.add_argument("--serial", metavar="PORT",
                     help="Echter Sensor: serieller Port (z.B. COM5). Erwartet Zeilen 'T:0.83'.")
    src.add_argument("--controller", action="store_true",
                     help="Benchtest: rechter Trigger simuliert die Griffstaerke.")
    src.add_argument("--simulate", nargs="?", const="grip", metavar="MUSTER",
                     choices=["grip", "cycle", "release"],
                     help="Ohne Hardware testen: erzeugt realistisch aussehende Sensordaten "
                          "(Drift, Rauschen, entkoppelte Zonen). MUSTER: grip (dauerhaft "
                          "gegriffen, Default) | cycle (8s an / 4s aus - zeigt am besten ob "
                          "die Kamera reagiert) | release (15s an, dann aus). "
                          "Das sind ERFUNDENE Daten, keine Hands-on-Erkennung.")
    ap.add_argument("--baud", type=int, default=115200, help="Baudrate fuer --serial (Default 115200).")
    ap.add_argument("--sensor-timeout", type=float, default=SENSOR_TIMEOUT, metavar="S",
                    help=f"Watchdog: ohne Sensorwert seit S Sekunden -> haende weg (Default {SENSOR_TIMEOUT}).")
    ap.add_argument("--rate", type=float, default=DEFAULT_RATE_HZ, metavar="HZ",
                    help=f"Sende-Rate im SYNTH-Modus (Default {DEFAULT_RATE_HZ} Hz). "
                         "Im MITM-Modus wird auf das Gateway synchronisiert.")
    ap.add_argument("--also-bus0", action="store_true",
                    help="KLR_01 auch auf Bus 0 erzwingen (im MITM-Modus riskant: das Gateway sendet dort selbst -> Kollision).")
    ap.add_argument("--cam-only", action="store_true",
                    help="Nur an die Kamera (Bus 2) senden, Bus 0 auslassen.")
    ap.add_argument("--dry-run", action="store_true",
                    help="Nur mitlesen und anzeigen, nichts senden.")
    args = ap.parse_args()

    try:
        from panda import Panda
    except ImportError:
        sys.exit("pandacan nicht gefunden -- bitte: pip install pandacan")
    try:
        from opendbc.can import CANPacker
    except ImportError:
        sys.exit("opendbc nicht gefunden -- bitte: pip install -e '.[panda]'")

    packer = CANPacker("vw_mqbevo")

    # ── Sensor zuerst (langsame Inits vor dem Senden) ─────────────────────────
    joy = None
    if args.controller:
        try:
            import pygame
        except ImportError:
            sys.exit("pygame nicht gefunden -- bitte: pip install pygame")
        pygame.init()
        pygame.joystick.init()
        if pygame.joystick.get_count() == 0:
            sys.exit("Kein Controller gefunden!")
        joy = pygame.joystick.Joystick(0)
        joy.init()
        sensor: SensorBase = ControllerSensor(joy)
    elif args.simulate:
        sensor = SimulatedSensor(args.simulate)
        print("=" * 72)
        print(f" SIMULATIONSMODUS ({args.simulate}) - die Touch-Werte sind ERFUNDEN.")
        print(" Zweck: pruefen ob die Kamera KLR_01 ueberhaupt annimmt, ohne Hardware.")
        print(" Das erkennt keine Haende. Zum Fahren gehoert ein echter Sensor dran.")
        print("=" * 72)
    elif args.serial:
        sensor = SerialSensor(args.serial, args.baud, args.sensor_timeout)
    elif args.dry_run:
        sensor = SensorBase()          # wird nie gelesen, --dry-run sendet nichts
        sensor.name = "keiner (--dry-run liest nur mit)"
    else:
        print("Keine Sensorquelle gewaehlt. Eine von --serial / --controller / --simulate")
        print("angeben (oder --dry-run zum reinen Mitlesen).")
        print("  Ohne Hardware testen:  --simulate cycle")
        print("  Echter Sensor:         --serial COMx")
        sys.exit(1)

    # Logfile nur anlegen, wenn auch gesendet wird -- --dry-run liest nur.
    log_path = None
    log_f = None
    logw = None
    if not args.dry_run:
        log_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs")
        os.makedirs(log_dir, exist_ok=True)
        log_path = os.path.join(log_dir, f"klrlog_{datetime.datetime.now():%Y%m%d_%H%M%S}.csv")
        log_f = open(log_path, "w", newline="")
        logw = csv.writer(log_f)
        # "simulated" mitloggen, damit ein Log spaeter nicht faelschlich fuer
        # echte Sensordaten gehalten werden kann.
        logw.writerow(["t", "mode", "simulated", "touch", "z1", "z2", "z3",
        "sensor_ok", "hands_on", "counter", "tx_ok"])

    # ── Panda ─────────────────────────────────────────────────────────────────
    print("Verbinde Panda ...")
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
    p.set_can_speed_kbps(BUS_CAR, 500)
    p.set_can_speed_kbps(BUS_CAM, 500)
    print(f"  Panda {p.get_version()}")
    print(f"  Sensor: {sensor.name}")

    p.set_safety_mode(SAFETY_SILENT)
    print("  Hoere Bus ab (read-only) ...")
    s = survey(p)
    mitm = s["stock_bus0"] is not None
    print(f"    Gateway KLR_01 auf Bus 0: {'ja' if mitm else 'nein'}"
          + (f"  (~{s['rate_hz']:.0f} Hz)" if s["rate_hz"] else ""))
    print(f"    KLR_01 auf Bus 2:         {'JA (!)' if s['seen_bus2'] else 'nein'}")
    if s["seen_bus2"]:
        print("    WARNUNG: KLR_01 auf der Kamera-Seite empfangen. Das loest im")
        print("             Car-Safety-Mode eine Relay-Malfunction aus (safety.h:214).")
    print(f"    Modus: {'MITM (Gateway-Werte uebernehmen)' if mitm else 'SYNTH (selbst erzeugen)'}")

    if not mitm:
        print("\n  HINWEIS: Ohne KLR-Modul erzeugen wir KLR_01 neu. Die Kamera reagiert")
        print("           NUR, wenn Travel Assist in ihr codiert ist (Teilenummer/Codierung).")

    if args.dry_run:
        print("\n  --dry-run: es wird nichts gesendet. Beende.")
        p.set_safety_mode(SAFETY_SILENT)
        p.close()
        return

    # KLR_01 steht im STOCK-TX-Satz -> param=0 genuegt, kein LONG/BENCH noetig.
    p.set_safety_mode(SAFETY_VOLKSWAGEN_MEB, 0)
    h = p.health()
    if h.get("safety_mode", h.get("safety_model", 0)) != SAFETY_VOLKSWAGEN_MEB:
        p.close()
        sys.exit("VOLKSWAGEN_MEB (34) konnte nicht gesetzt werden.")
    print("\n  Safety: VOLKSWAGEN_MEB (param=0)")
    # Wohin senden?
    #   SYNTH (kein KLR-Modul): niemand sonst sendet 0x25D -> beide Busse, wie der
    #     Fork (carcontroller.py sendet an CAN.cam UND CAN.pt). Wichtig, weil auch
    #     das ACC-Modul auf der Autoseite (Bus 0) Verbraucher sein kann - es hat
    #     eine eigene Codierung "kapazitives Lenkrad".
    #   MITM (Gateway sendet selbst auf Bus 0): nur Kamera, sonst Kollision.
    send_bus0 = (not mitm) or args.also_bus0
    if args.cam_only:
        send_bus0 = False
    busses = f"Bus {BUS_CAM} (Kamera)" + (f" + Bus {BUS_CAR} (Auto/ACC-Modul)" if send_bus0 else "")
    print(f"  Sende KLR_01 auf {busses}")
    print(f"  Logge nach: {log_path}")
    print("  Ctrl+C zum Beenden.\n")

    period = 1.0 / max(1.0, args.rate)
    counter = 0
    stock_counter_last = None
    stock_vals = None
    tx_errs = 0
    t_start = time.monotonic()
    hb_t = 0.0
    hands_frames = 0

    try:
        while True:
            t0 = time.monotonic()

            if t0 - hb_t > 0.2:                 # Panda-Totmann (~5 Hz)
                try:
                    p.send_heartbeat()
                except Exception:
                    pass
                hb_t = t0

            # Gateway-KLR_01 mitlesen (MITM-Quelle)
            new_stock = False
            for arb_id, data, bus in (p.can_recv() or []):
                if arb_id == MSG_KLR_01 and bus == BUS_CAR and len(data) >= 8:
                    stock_vals = parse_klr01_stock(bytes(data))
                    if stock_vals["COUNTER"] != stock_counter_last:
                        stock_counter_last = stock_vals["COUNTER"]
                        new_stock = True

            # Sensor lesen - fail-safe: nicht ok => keine Haende
            touch, ok = sensor.read()
            if not ok:
                touch = 0.0
            hands_on = touch > 0.0
            zs = sensor.zone_scale() if ok else (1.0, 1.0, 1.0)

            # Senden: im MITM auf den Gateway-Counter synchronisiert, sonst feste Rate
            do_send = new_stock if (mitm and stock_vals is not None) else True
            tx_ok = False
            if do_send:
                counter = ((stock_vals["COUNTER"] + 1) if (mitm and stock_vals) else (counter + 1)) % 16
                msg = build_klr01(packer, BUS_CAM, counter, touch,
                                  stock_vals if mitm else None, zone_scale=zs)
                try:
                    p.can_send(msg[0], msg[1], msg[2])
                    tx_ok = True
                    tx_errs = 0
                except Exception as e:
                    tx_errs += 1
                    if tx_errs == 1 or tx_errs % 50 == 0:
                        print(f"\n  WARN: TX-Fehler ({tx_errs}x): {type(e).__name__}", flush=True)
                    if tx_errs >= 150:
                        raise RuntimeError("Dauerhafte CAN-TX-Fehler -- Panda pruefen.") from e
                if send_bus0:
                    m0 = build_klr01(packer, BUS_CAR, counter, touch,
                                     stock_vals if mitm else None, zone_scale=zs)
                    try:
                        p.can_send(m0[0], m0[1], m0[2])
                    except Exception:
                        pass

            hands_frames = hands_frames + 1 if hands_on else 0
            logw.writerow([f"{t0 - t_start:.3f}", "MITM" if mitm else "SYNTH",
                           int(sensor.simulated), f"{touch:.3f}",
                           f"{zs[0]:.3f}", f"{zs[1]:.3f}", f"{zs[2]:.3f}",
                           int(ok), int(hands_on), counter, int(tx_ok)])

            state = "HAENDE DRAN" if hands_on else "keine Haende"
            warn = "" if ok else "  [SENSOR AUSGEFALLEN -> fail-safe]"
            tag = " SIM" if sensor.simulated else ""
            bar = "#" * int(touch * 20) + "-" * (20 - int(touch * 20))
            print(f"\r  [{state:12s}] [{bar}] {touch:4.2f}  cnt={counter:2d} "
                  f"{'MITM' if mitm else 'SYNTH'}{tag}{warn}   ", end="", flush=True)

            time.sleep(max(0.0, period - (time.monotonic() - t0)))

    except KeyboardInterrupt:
        print("\n\nStoppe ...")
    finally:
        # Sauber abmelden: ein paar Frames "keine Haende"
        try:
            for _ in range(3):
                counter = (counter + 1) % 16
                m = build_klr01(packer, BUS_CAM, counter, 0.0, stock_vals if mitm else None)
                p.can_send(m[0], m[1], m[2])
                time.sleep(0.02)
        except Exception:
            pass
        sensor.close()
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
        if joy is not None:
            import pygame
            pygame.quit()
        print("Getrennt.")


if __name__ == "__main__":
    main()
