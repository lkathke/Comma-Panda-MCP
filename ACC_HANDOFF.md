# Cupra Leon 2021 (MQB Evo) — Controller-Steuerung: Stand & ACC-Handoff

> Ziel der nächsten Sitzung: **Gas + Bremse per Xbox-Controller (Längsregelung / ACC)** sauber ans Laufen bringen.
> Lenken läuft bereits. Diese Datei enthält alles, um in einer frischen Sitzung sofort weiterzumachen.

**Fahrzeug:** Cupra Leon 2021, **MQB Evo** (NICHT MEB-Elektro, NICHT Standard-MQB). VW-Steuergeräte. CAN 500 kbps. Fingerprint im Fork = `SEAT_LEON_MK4`, dbc `vw_mqbevo`. Kein kapazitives Lenkrad.

**Panda:** Red Panda H7 (HW-Typ 0x07), Serial `42001a000c51303436323838`. Library: `pandacan 0.0.10`. **Immer `.venv\Scripts\python.exe` benutzen**, nicht das System-Python.

---

## 1. Was JETZT funktioniert (Lenken)

- Steuerung der EPS über **HCA_03 (0x303)** im Stand und während der Fahrt, mit angeschlossener Kamera (Lane Assist im Auto AUS).
- Script: **`scripts/steer_test_high.py --bench`** (Referenz-Implementierung mit Logging + Auto-Recovery). Sanfte Variante: `scripts/steer_test.py --bench`.
- Bekannte Grenze: **Bremsen → EPS „preempted"** (Fahrer übernimmt Lenkhoheit). Das ist EPS-eigenes Verhalten, nicht überstimmbar. Das Script erholt sich jetzt automatisch (siehe Auto-Recovery), kein B+A mehr nötig.

---

## 2. Custom Panda-Firmware (gebaut & geflasht)

Vendored Quellen in **`panda-fw/`** (siehe `panda-fw/PATCH_NOTES.md`):
- `infiniteCable2/panda` @ `259fb097` + `infiniteCable2/opendbc` @ `3b5b192c` (`.git` entfernt).
- Geflasht: `firmware/panda_h7.bin.signed` (ALLOW_DEBUG, debug-cert-signiert, Version `DEV-unknown-DEBUG`). Original (ohne Patch) gesichert als `firmware/panda_h7.bin.signed.orig-nobench`.

**Zwei Firmware-Patches** (in `panda-fw/opendbc/opendbc/safety/modes/`):
1. **Bench-Flag** `FLAG_VOLKSWAGEN_BENCH_TEST = 4` (`volkswagen_common.h`). In `volkswagen_meb_init()` gelesen (unter `#ifdef ALLOW_DEBUG`); im `volkswagen_meb_rx_hook()` wird `controls_allowed = true` geforct. → Lenkung/Längs ohne echtes ACC, **`check_relay` bleibt aktiv** (Kamera geblockt).
2. **Health-Kompat-Fix** (`board/health.h` + `board/main_comms.h`): zwei Felder (`controls_allowed_lateral_pkt`, `controls_allowed_longitudinal_pkt`) entfernt, damit `HEALTH_PACKET_VERSION` zu pandacan 0.0.10 passt (`0xF63F9DE2`). CAN-Packet `0x75ABF276` passte bereits.

**Neu bauen (WSL Ubuntu 22.04, als root für apt):**
```bash
# einmalig: sudo apt install gcc-arm-none-eabi ; pip3 install "scons>=4.5" pycryptodome
cd panda-fw
export PYTHONPATH=$PWD/opendbc:$PYTHONPATH
scons board/obj/panda_h7.bin.signed -j4
# -> nach firmware/panda_h7.bin.signed kopieren
```

---

## 3. Safety-Modi & Flags (panda safety)

`SAFETY_VOLKSWAGEN_MEB = 34` (gilt für MEB **und** MQB Evo). Param-Bits:
| Bit | Wert | Flag | Bedeutung |
|----|----|----|----|
| 0 | 1 | `LONG_CONTROL` | ACC_18 etc. in TX-Whitelist (nur ALLOW_DEBUG) |
| 1 | 2 | `ALT_CRC_VARIANT_1` | Gen2-CRC-Variante |
| 2 | 4 | `BENCH_TEST` | **unser Patch**: forced controls_allowed (nur ALLOW_DEBUG) |
| 3 | 8 | `DISABLE_RADAR` | Radar-Ersatz/Abschaltung |

- Lenken im Stand: **param = 4**.
- Längs (Kamera-Position): **nur param = 13** (LONG | BENCH | DISABLE_RADAR), und nur nachdem der Radar per UDS still ist.
- ⚠️ **param = 5 (LONG ohne DISABLE_RADAR) tötet in Kamera-Position auch die Lenkung:** LONG nimmt ACC_18/ACC_19 mit `check_relay` in die TX-Liste; der Stock-Radar sendet ACC_18 auf Bus 0 → nach 1 s `relay_malfunction` (`safety.h stock_ecu_check`, health `faults` Bit 0) → **alle** TX geblockt, auch HCA_03 → EPS `rejected`/`fault`. Das war die Ursache für „steer only geht nicht mehr" (Okt. 2026). Gleiches passiert, wenn der Radar nach einem Disable wieder aufwacht.
- ⚠️ Frühere Annahme „BENCH_TEST = 2" war falsch (2 = ALT_CRC). Echtes Bench-Bit ist **4** (eigener Firmware-Patch).

---

## 4. Wichtige Erkenntnisse aus dem Lenk-Debugging (gelten auch für ACC!)

Diese vier Dinge waren die Knackpunkte und **müssen im ACC-Script genauso drin sein**:

1. **Heartbeat zwingend.** Im Car-Safety-Mode setzt die Firmware `heartbeat_disabled=false` jede Sekunde zwangsweise zurück (`board/main.c` ~Z.184). Ohne `p.send_heartbeat()` revertiert der Panda nach **2 s** in SILENT → Relay klickt zu. → Im Loop **`p.send_heartbeat()` ~5 Hz** senden (Totmann-Schutz). `set_heartbeat_disabled()` ist im Car-Mode wirkungslos.
2. **HCA-Status bei MQB Evo aus `QFK_01` (0x13D)**, NICHT `LH_EPS_03`! `LatCon_HCA_Status` = Bits 20-22 = `(byte2>>4)&0x7`. Mapping: `0=disabled 1=init 2=ready 3=fault 4=active 5=preempted 6=fault 7=rejected`. (Quelle: `carstate.py update_meb` gilt für MEB|MQB_EVO; `values.py:132`.)
3. **CRC/Counter:** HCA_03 hat **keine**. ACC_18 **hat** `CHECKSUM(0|8)+COUNTER(8|4)` → immer über `opendbc.can.CANPacker("vw_mqbevo").make_can_msg(...)` bauen (füllt beide automatisch).
4. **Auto-Recovery-Muster** (in `steer_test_high.py`): bei `preempted/fault/rejected` Befehl auf 0 rampen UND `RequestStatus=2` senden (= sauberer Reset, was Knopf „B" macht); nach kurzer Beruhigung automatisch wieder anfragen. Verhindert die `safety_tx_blocked`-Kaskade.

**Diagnose-Signale (für Logging):**
- `LH_EPS_03` (0x09F): Winkel `EPS_Berechneter_LW` (16|12, 0.15°), Fahrer-Moment `EPS_Lenkmoment` (40|10) + Vorzeichen Bit 55.
- `QFK_01` (0x13D): `LatCon_HCA_Status` (20|3), `LatCon_HCA_Accept` (17|2), gemessene `Curvature` (40|15, 6.7e-6) + VZ Bit 55.
- `ESP_21` (0x0FD): Speed (`data[4]|data[5]<<8` *0.01 km/h). Brake: `MOTOR_14` (0x3BE) Bit 28.

---

## 5. ACC / Längsregelung — der eigentliche Auftrag

### Warum „nur ACC_18 senden" NICHT reicht (heutige Beobachtung)
Beim Test mit `steer_and_acc_test.py` (sendet nur ACC_18) kamen Dash-Warnungen **„Front Assist aus" + „Verkehrszeichenerkennung aus"**, und die **Lenkung brach mit ab**. Ursache: der **Stock-Radar läuft weiter und sendet seine eigene ACC-Regelung** → Konflikt mit unserem ACC_18.

### Architektur-Entscheidung: ZUERST Panda-Netzwerkposition klären ⚠️
`interface.py:163`: `alphaLongitudinalAvailable = networkLocation == gateway OR disable_radar`.
- **Gateway-Position** (Panda zwischen Radar und Rest): kann den Radar-ACC_18 inline abfangen/ersetzen → **kein** Radar-Disable nötig, **AEB bleibt erhalten** (das war die alte Projekt-Annahme).
- **Kamera-Position** (fwdCamera, typische OP-Harness hinter der Scheibe): Radar parallel aktiv → **Radar muss per UDS abgeschaltet werden** (`DISABLE_RADAR`).

→ **Erster Schritt nächste Sitzung: feststellen, wo der Panda sitzt** (welche Messages auf Bus 0 vs Bus 2; ob Radar-ACC_18 von der ECU kommt). Davon hängt der ganze Rest ab.

### Voller Message-Satz, den der Fork für MQB-Evo-Längs sendet
(`mebcan.py` / `carcontroller.py` long-Zweig ~Z.181-270)
| Message | Funktion | Zweck |
|----|----|----|
| `ACC_18` | `create_acc_accel_control` | Soll-Beschleunigung (haben wir) |
| `TA_01` | (in `create_acc_accel_control`, `if travel_assist_available`) | Travel-Assist-Status — „prevent errors" (**fehlt uns**) |
| `ACC_19` | `create_acc_hud_control` | ACC-HUD ans Kombi (**fehlt**) |
| `AWV_03` | `create_aeb_control` | AEB-Ersatz (nur bei DISABLE_RADAR) |
| `MEB_AWV_01` | `create_aeb_hud` | AEB-HUD-Ersatz (nur DISABLE_RADAR) |
| `Strukturen_01` | `create_radar_objects` | Radar-Objekte-Ersatz, 25 Hz (nur DISABLE_RADAR) |
| Tester-Present `0x700` | `make_tester_present_msg` | hält Radar-Diagnose-Session (= Radar bleibt abgeschaltet) |

### Radar-Disable-Prozedur (falls Kamera-Position)
`interface.py` `_radar_communication_control` (UDS). **RISIKO:** Code-Kommentar `interface.py:219`: *„the radar has to be revived manually"* falls es schiefgeht. Vorbedingung `radarDisableEngineOn` (Z.213). → Erst **trocken analysieren/dokumentieren**, bevor wir den Radar wirklich abschalten.

**Ergebnis Okt. 2026 (`scripts/radar_uds_probe.py` / `8_radar_probe.bat`): Radar per UDS von der Kamera-Position aus NICHT erreichbar.**
- Bus 0, Relais an (ALLOUTPUT) und Relais aus (ELM327): Frames gehen nachweislich raus (Panda-Echo; bei Relais aus auch auf Bus 2 sichtbar), aber **kein einziges Steuergerät antwortet** — weder Radar 0x757, noch Kamera 0x74F (hängt bei Relais aus am selben Draht!), EPS 0x712, Gateway 0x710, noch funktional 0x700. Weder Tester Present noch Read DID F187.
- Bus 1 (ELM327 = OBD-Mux, ALLOUTPUT = Fusions-CAN): kein Ack/Echo, `faults=8` (CAN-2-Interrupt-Rate) → an Bus 1 hängt nichts (keine OBD-Verbindung am Harness).
- Die Adressen sind korrekt (Fork `fingerprints.py` SEAT_LEON_MK4 hat FW für 0x757/0x74F) — openpilot liest die aber primär über **Bus 1 mit OBD-Multiplexing**, d. h. über OBD-Port + Gateway.
- Folge: `--disable-radar` scheitert hier zwangsläufig; Längsregelung über Radar-Ersatz geht so nicht. Optionen: OBD-Verbindung zum Panda-Bus-1 herstellen und Disable + Tester-Present (0x700) darüber schicken, oder Gateway-Position (Panda zwischen Radar und Rest, ACC_18 inline ersetzen).

### ACC_18-Details (verifiziert gegen Safety + dbc)
- 32 Byte. `ACC_Sollbeschleunigung_02` Bits 24|11, factor 0.005, offset -7.22. **raw 2046 = 3.01 = INACTIVE**, 2047 = Fehler.
- Safety-Limits: `max +2.0`, `min -3.5` m/s². Safety blockt ACC_18 ≠ inactive, solange Stock-AEB feuert (`volkswagen_stock_aeb` aus AWV_03 Bit 65).
- ⚠️ **GEFAHR (Safety ~Z.376): ACC_18 überschreiben, während ACC aktiv und < ~3 km/h → Auto geht in PARK mit EPB.** Nicht aus dem Stand/Kriechen heraus Gas/Bremse injizieren. Längs am besten erst rollend testen, Fuß auf der echten Bremse.

---

## 6. Konkreter Plan für nächste Sitzung (ACC)

1. **Netzwerkposition bestimmen** (Gateway vs Kamera) — read-only Bus-Analyse. Entscheidet ob Radar-Disable nötig.
2. ~~`steer_and_acc_test.py` auf den Stand bringen~~ — erledigt (Heartbeat, QFK_01, Auto-Recovery, Logger, Krümmungs-Rampe).
3. ~~Message-Satz vervollständigen~~ — erledigt (TA_01, ACC_19, Radar-Ersatz-Messages, Tester-Present). Offline mit CANPacker geprüft.
4. **Safety-Param prüfen:** Der Code setzt `LONG|BENCH (=5)` bzw. `|DISABLE_RADAR (=13)`. Die Flag-Werte stimmen mit `volkswagen_common.h` überein.
5. **Im Fahrzeug testen** (`4_acc_fahrtest.bat`): rollend, nicht <3 km/h; AEB ist dann AUS → Fuß auf der Bremse; gedrosseltes Gas-Limit (`--accel-max`, Default 1.0 m/s²).

---

## 7. Dateien-Übersicht

- `scripts/steer_test_high.py` — **Referenz** (Lenken): Heartbeat, QFK_01-Status, Power-Ramp, Auto-Recovery, CSV-Logger (`scripts/logs/`). Richtungs-Vorzeichen `curv = +raw_x`.
- `scripts/steer_test.py` — sanftes Lenken (gleiche Fixes, speed-Ramp).
- `scripts/steer_and_acc_test.py` — Lenken + ACC (RT=Gas, LT=Bremse, `--accel-max`). Enthält Heartbeat (5 Hz), QFK_01-Status, Auto-Recovery, Logger, TA_01/ACC_19 und den Radar-Ersatz (AWV_03/MEB_AWV_01/Strukturen_01/0x700). Krümmung wird mit `CURV_SLEW` rampiert. **Im Fahrzeug noch nicht durchgetestet** (Stand: Message-Builder offline geprüft).
- Batch-Dateien: `3_steer_only.bat` (nur Lenken, Radar bleibt aktiv), `4_acc_fahrtest.bat` (Lenken + ACC mit `--disable-radar`, nur >3 km/h) und `7_acc_stopandgo.bat` (zusätzlich `--stop-and-go`, experimentell).
- **Stop&Go (`--stop-and-go`)** nach Fork-Muster: Aktivierung erst ab 3 km/h, danach bleibt Längs bis in den Stand aktiv. Unter 0,36 km/h ohne Gas → `ACC_Anhalten=1`, Anhalteweg 0,5 m, −0,55 m/s², HMS HOLD; sobald `ESP_21.ESP_Haltebestaetigung` (Bit 53) kommt → Accel INACTIVE + HOLD. RT aus dem Stand bis 1,8 km/h → HMS RELEASE + `ACC_Anfahren=1`, mind. 0,8 m/s². Offline simuliert, **im Auto nicht getestet**.
- Bremsrampe 4 m/s² pro s (Gas-Aufbau weiter 1,5 m/s² pro s).
- `scripts/can_tx_diag.py` — CAN-TX/Health-Diagnose.
- `scripts/flash_panda.py` — Flasher (Option [2] → `firmware/panda_h7.bin.signed`). Flash-Tipp Windows: wenn `LIBUSB_ERROR` mitten im Flash, ist der Panda im Bootstub — einfach nochmal aus dem Bootstub flashen (`reconnect=False`).
- `panda-fw/` — vendored Firmware-Quelle + `PATCH_NOTES.md`.
- Referenz-Code: `panda-fw/opendbc/opendbc/car/volkswagen/{carcontroller,mebcan,interface,carstate}.py`, `.../safety/modes/volkswagen_meb.h`, `.../dbc/vw_mqbevo.dbc`.

## 8. Controller-Mapping
Linker Stick X = Lenken · **A** = aktivieren · **B** = Stop · **RT** = Gas · **LT** = Bremse.
