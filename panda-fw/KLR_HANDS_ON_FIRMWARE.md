# KLR_01 Hands-on-Sender in der Panda-Firmware — Änderungs-Map

Ziel: Der Panda sendet KLR_01 (0x25D, Hands-on) autonom, gespeist von einem
**echten** Sensor an einem Panda-GPIO — ohne Laptop. Totmann-Schutz für die
aktorischen Funktionen (Lenkung/ACC) bleibt erhalten.

Status: **Design-Map, noch nicht implementiert.** Alle Datei:Zeile-Angaben gegen
die vendored Quelle in `panda-fw/` (infiniteCable2, panda@259fb097).

---

## 0. Was schon vorhanden ist (kein Neubau nötig)

| Baustein | Ort | Bemerkung |
|---|---|---|
| VW CRC-8H2F für KLR_01 | `opendbc/opendbc/safety/modes/volkswagen_meb.h:92-93` | Counter-XOR-Tabelle für 0x25D liegt bereits vor |
| CRC-LUT-Generator | `volkswagen_meb.h:205` (`gen_crc_lookup_table_8(0x2F, ...)`) | wird im MEB-Init schon aufgebaut |
| Firmware-eigenes Senden | `board/drivers/can_common.h:179` `can_send(pkt, bus, skip_tx_hook)` | `skip_tx_hook=true` umgeht die Safety-TX-Whitelist komplett |
| Periodischer Task | `board/main.c:116` `tick_handler()` @ **8 Hz** | für schnellere Raten siehe §4 |
| ADC | `board/stm32h7/lladc.h`, `adc_get_mV(...)` | STM32H7-ADC, mV-Rückgabe |

---

## 1. Der Kernmechanismus — Totmann bleibt, ohne Chirurgie

Der Totmann (Revert nach SILENT + Power-Save) hängt an **einer** Bedingung:

```c
// board/main.c:212
if (!heartbeat_disabled) {
    if (heartbeat_counter >= (started ? 5U : 2U)) {   // main.c:214, HEARTBEAT_IGNITION_CNT_*
        set_safety_mode(SAFETY_SILENT, 0U);           // main.c:233
        set_power_save_state(true);                   // main.c:237
    }
}
```

`heartbeat_disabled` wird aber **nur in Car-Safety-Modi zwangsweise auf false**
gesetzt:

```c
// board/main.c:184-186
if (is_car_safety_mode(current_safety_mode)) {
    heartbeat_disabled = false;
}
```

Und `is_car_safety_mode` schließt SILENT / NOOUTPUT / ALLOUTPUT / ELM327 aus
(`board/main.c:91-95`).

**Konsequenz:** In einem **Nicht-Car-Modus** darf der Heartbeat legal deaktiviert
bleiben → der Totmann feuert nie → der Panda lebt headless weiter. Kein Eingriff
in den Totmann-Pfad nötig.

Der Haken: KLR_01 steht in der TX-Whitelist nur im **VW-MEB-Car-Modus**. Deshalb
senden wir KLR **firmware-direkt mit `skip_tx_hook=true`** (umgeht die Whitelist)
und laufen im Nicht-Car-Modus. Damit entkoppeln wir KLR sauber vom Totmann.

---

## 2. Zwei Wege

### Weg A — dediziertes KLR-Setup (empfohlen, kein Totmann-Eingriff)
Der Panda macht **nur** Hands-on, keine Lenkung/ACC gleichzeitig.

1. Safety-Mode = ALLOUTPUT (17) **oder** ein eigener Custom-Mode (Nicht-Car).
2. `heartbeat_disabled = true` setzen (per USB einmalig, oder im Init forcieren).
   → Totmann feuert nicht, Panda bleibt an, Transceiver bleiben aktiv.
3. In `tick_handler` (bzw. Main-Loop-Timer §4): Sensor am ADC lesen, KLR_01
   bauen, `can_send(&pkt, bus, true)`.

Vorteil: fasst den Totmann **nicht** an. Nachteil: kein gleichzeitiges Lenken/ACC.

### Weg B — Ausnahme im Car-Modus (das, was du wörtlich gefragt hast)
Lenkung/ACC laufen im MEB-Car-Modus **mit** Totmann; KLR soll den Revert
überleben. Das ist echte Chirurgie, weil SILENT + Power-Save auf **Hardware-Ebene**
wirken — es reicht nicht, „eine Message durchzulassen". Drei Gates:

| Gate | Ort | Was passiert im Revert | Was du brauchst |
|---|---|---|---|
| Safety → SILENT | `main.c:233` `set_safety_mode(SILENT)` → `can_silent=true` (`main.c:58`) → FDCAN geht in **Monitor-Mode** (`fdcan.h:16`, via `can_set_speed`) | der Sende-Bus treibt den Bus gar nicht mehr | den KLR-Sende-Bus **nicht** in Monitor-Mode nehmen |
| Power-Save | `main.c:237` `set_power_save_state(true)` → `enable_can_transceivers(false)` (`power_saving.h:13-19`) schaltet Transceiver auf Bus 0/2 **ab** (nur Main-Bus bleibt) | Transceiver deines Sende-Bus ist tot | Transceiver des KLR-Bus anlassen |
| Der Send | `tick_handler` | — | `can_send(..., skip_tx_hook=true)` trotz SILENT |

Konkret im Revert-Block `main.c:214-240` einhaken:
- vor `set_power_save_state(true)`: KLR-Sende-Bus-Transceiver explizit anlassen
  (`current_board->enable_can_transceiver(<bus>, true)` nach dem power-save-Call),
- den KLR-Bus aus dem Monitor-Mode heraushalten (eigener `can_set_speed` für
  diesen Bus mit `can_silent=false`, nachdem SILENT gesetzt wurde),
- KLR-Send weiter aus `tick_handler` mit `skip_tx_hook=true`.

⚠️ Damit hältst du **einen** CAN-Bus dauerhaft aktiv trotz fehlendem Host. Das ist
vertretbar, weil KLR sensor-gated und nicht-aktorisch ist — aber es ist bewusst
eine Aufweichung der Power-Save-Annahme. Weg A vermeidet das.

---

## 3. Sensor an den GPIO — die Hardware-Realität (red panda H7)

Nur diese Pins sind extern erreichbar und analogfähig (`board/boards/red.h`):

```
SBU1 = GPIOC pin 4  -> ADC1 Kanal 4    (red.h:106,110)
SBU2 = GPIOA pin 1  -> ADC1 Kanal 17   (red.h:107,111)
```

ADC lesen (Muster aus `red.h:70-72`):
```c
uint32_t mv = adc_get_mV(&(const adc_signal_t) ADC_CHANNEL_DEFAULT(ADC1, 4));
```

**Konflikt:** SBU1/SBU2 sind schon vergeben — Harness-Orientierung + Relais
(`board/drivers/harness.h:21-25,59-63`). Genau dieses Relais blockt per
`check_relay` die Kamera-HCA_03, damit dein Lenken funktioniert. Belegst du einen
SBU-Pin für den Sensor, brichst du die Relais-Logik. Alternative: Gehäuse öffnen,
freien MCU-Pin anlöten.

**Zweiter Punkt:** Der STM32H7 hat **kein** natives kapazitives Touch-Peripheral
(anders als ESP32). Der ADC liest nur Spannung → du brauchst ein analoges
Kapazitiv-Frontend (Kapazität → Spannung), das seinen Ausgang auf den ADC-Pin gibt.

**Stop-Mode-Falle:** Geht der Panda doch in echten Stop-Mode
(`power_saving.h:enter_stop_mode`), werden alle GPIO auf Analog gesetzt, ADC per
`DEEPPWD` abgeschaltet und am Ende `NVIC_SystemReset()`. In Weg A (Heartbeat
disabled, kein Revert) passiert das nicht — ein weiterer Grund für Weg A.

---

## 4. Sende-Rate

`tick_handler` läuft mit **8 Hz** (`main.c:115,322`). KLR_01 hat keine Zykluszeit
im DBC; falls >8 Hz nötig:
- entweder im **Main-Loop** `while (true)` (`main.c:345`) mit
  `microsecond_timer_get()`-Gate sicher takten,
- oder einen eigenen Timer-IRQ registrieren (Muster: `REGISTER_INTERRUPT(...)`,
  `main.c:323`).
Erst mit 8 Hz testen — reicht das der Kamera/dem ACC-Modul, spart es Aufwand.

---

## 5. Counter + CRC beim firmware-eigenen Bau

`skip_tx_hook=true` umgeht den Safety-TX-Hook — **aber** `can_send` ruft am Ende
`can_set_checksum()` nur im geblockten Zweig auf (`can_common.h`). Für den
durchgelassenen Zweig musst du CRC/Counter **selbst** in den Frame schreiben:
- Counter: eigene `static uint8_t klr_counter; klr_counter = (klr_counter+1) & 0xF;`
  in Byte 1 (Bits 8-11).
- CRC: `volkswagen_meb_compute_crc()` (`volkswagen_meb.h:67`) über den fertigen
  Frame laufen lassen, Ergebnis in Byte 0. Der KLR-Zweig (Zeile 92) ist schon da.

---

## 6. Bauen & Flashen

Siehe `panda-fw/PATCH_NOTES.md` §"Neu bauen". WSL/Linux, `scons`, dann
`scripts/flash_panda.py`. Jede Änderung = rebuild + sign + flash — der Grund,
warum ein ESP32 zum Iterieren schneller ist.

---

## Kurzfazit

- **Weg A** (dedizierter KLR-Panda, Nicht-Car-Modus, `heartbeat_disabled`,
  `skip_tx_hook`): sauber, kein Totmann-Eingriff, aber kein gleichzeitiges Lenken/ACC.
- **Weg B** (KLR-Ausnahme im Car-Modus): möglich, aber drei Hardware-Gates
  (SILENT/Monitor-Mode, Power-Save-Transceiver, Send) müssen im Revert-Block
  durchbrochen werden. Totmann bleibt für die Aktorik, ein Bus bleibt bewusst aktiv.
- Physisch bleibt der Sensor-Pin (SBU vs. Löten) + fehlendes Touch-Peripheral die
  eigentliche Hürde — unabhängig vom Software-Weg.

---

## 7. Relais-Zustand: ein Bus oder zwei? (spart evtl. den Doppel-Send)

Das Harness-Relais (`board/drivers/harness.h`, `set_intercept_relay`) entscheidet,
ob Bus 0 (Auto) und Bus 2 (Kamera) **ein** Segment sind oder zwei:

| Relais | Busse | Modus (aus `set_safety_mode`, `main.c:54-86`) |
|---|---|---|
| ZU (`set_intercept_relay(false)`) | ein Segment, verbunden | SILENT / NOOUTPUT / ELM327 |
| AUF (`set_intercept_relay(true)`) | zwei Segmente, nur Software-Forwarding | **alle Car-Modi, inkl. VW_MEB (34)** |

**Folge für KLR:**
- Relais **AUF** (Car-Modus): eine Injektion auf Bus 2 erreicht Bus 0 **nicht** →
  auf beide Busse senden (so macht es der Fork und `klr_touch_emu.py`).
- Relais **ZU** (Nicht-Car-Modus): ein Segment → **eine** Injektion reicht für
  Kamera **und** car-seitiges ACC-Modul.

**Warum das vom Laptop-Script aus NICHT nutzbar ist:**
Host-Sends laufen immer mit `skip_tx_hook=false` (`board/can_comms.h:95,116`),
also durch den Safety-Hook. Die Relais-ZU-Modi haben KLR_01 aber nicht in der
Whitelist → geblockt. Es gibt keinen Modus mit „Relais zu" UND „KLR erlaubt".

**Nur firmware-intern nutzbar:** mit `skip_tx_hook=true` kann die Firmware auch in
NOOUTPUT (Relais zu, Nicht-Car → Totmann abschaltbar) senden → **ein** KLR-Send
genügt. Kombiniert also gut mit Weg A (§2). Aber: in NOOUTPUT filtert der Panda
nichts mehr — mit gleichzeitigem Lenken/ACC unvereinbar (das braucht Relais AUF).

---

## 8. EMPFOHLENER PLAN: headless senden, getriggert per Heartbeat

Kernidee (vom Nutzer): KLR **nur** senden, wenn kein PC dran ist. Das deckt sich
exakt mit dem Heartbeat — dem eingebauten "redet ein Host mit mir?"-Signal. Kein
eigener Erkennungsmechanismus nötig.

### Ablauf
1. **PC dran** (Heartbeat frisch): normaler Betrieb. Laptop macht Lenkung/ACC im
   Car-Modus (Relais AUF). Der headless-KLR-Sender ist AUS → kein Konflikt.
2. **PC weg** (`heartbeat_counter >= 5/2`, `main.c:214`): Firmware erkennt "Host
   weg". Der Revert schließt bereits das Relais (SILENT → `set_intercept_relay(false)`)
   → Bus 0 und Bus 2 sind EIN Segment → **ein** KLR-Send reicht für beide.
3. In genau diesem Zweig: sensor-gated KLR periodisch senden.

### Einhak-Punkt: Revert-Block `main.c:212-240`
Statt nur SILENT + Power-Save: in einen "headless KLR"-Zustand verzweigen und dort

| Revert-Effekt | Gegenmassnahme im KLR-Zweig |
|---|---|
| Relais schliesst (SILENT) | erwünscht — ein Segment, ein Send |
| `can_silent=true` → Monitor-Mode (`fdcan.h`) | Sende-Bus per `can_set_speed(bus)` mit `can_silent=false` aus Monitor-Mode holen |
| Power-Save → Transceiver Bus 0/2 aus (`power_saving.h:13-19`) | `current_board->enable_can_transceiver(<bus>, true)` für den Sende-Bus |
| (Stop-Mode-Eskalation → Reset) | in diesem Zweig NICHT in Stop-Mode gehen |
| — | periodisch KLR bauen (Counter+CRC, §5) und `can_send(..., skip_tx_hook=true)` |

`skip_tx_hook=true` ist zwingend: im SILENT-Modus ist KLR nicht in der Whitelist,
und der Safety-Hook würde es sonst blocken.

### Fail-safe (kritischer als im Laptop-Betrieb!)
Der Panda sendet hier autonom, wenn niemand mitschaut. Die Watchdog-/Plausibilitäts-
Logik aus `scripts/klr_touch_emu.py` (SerialSensor) MUSS in C mit:
- ADC-Wert ausserhalb Fenster → sofort "keine Hände" (0-Frame), nicht letzten
  guten Wert halten.
- Kein plausibler Sensorwert seit X ms → "keine Hände".
Ein offener/klemmender Sensoreingang darf niemals dauerhaft "Hände dran" liefern.

### Vorbehalt (vor Verlass auf Single-Send prüfen)
Dass eine Injektion auf dem GESCHLOSSENEN Segment beide Seiten (Kamera + ACC-Modul)
erreicht, ist die logische Erwartung, aber aus der Firmware allein nicht bewiesen —
Tap-Topologie des Harness. Empirisch verifizieren, bevor man sich darauf verlässt.

### Strom/Zündung
Bei Zündung AN bleibt der Panda länger wach (Schwelle 5 statt 2). Der KLR-Sender
läuft also im Fahrbetrieb — genau dann, wenn man ihn will. Zündung aus → Panda
schläft/reset (gewollt).

### Wichtig: schliesst gleichzeitiges Lenken/ACC aus
Headless-KLR läuft im geschlossenen Relais / Nicht-Filter-Zustand. Lenkung/ACC
brauchen das offene Relais (HCA_03-Blocking). Beide gleichzeitig geht nicht — ist
aber ok, weil headless-KLR ja gerade dann greift, wenn KEIN Laptop (also kein
Lenk-/ACC-Betrieb) da ist. Die zwei Betriebsarten schliessen sich zeitlich sauber
gegenseitig aus.

---

## 9. IMPLEMENTIERT (Stand) — Dateien, Enable, offene Bench-Punkte

Umgesetzt in dieser Session (geschrieben + gegen opendbc verifiziert, **nicht**
kompiliert/geflasht):

### Geaenderte/neue Dateien
- **`board/klr_handson.h`** (neu): self-contained Sender.
  - `klr_read_sensor_mV()` — liest den ADC (Default ADC1 ch17 = SBU2/PA1).
  - `klr_vw_crc()` — VW CRC-8H2F mit KLR-Counter-XOR, eigener LUT
    (`gen_crc_lookup_table_8(0x2F, ...)`), unabhaengig vom Safety-Mode-Zustand.
  - `klr_handson_enter()` — Sensorpin auf Analog, `set_safety_mode(NOOUTPUT)`
    (Relais zu = ein Segment).
  - `klr_handson_tick()` — sensor-gated KLR_01 bauen + `can_send(..., skip=true)`.
    Schaltet sich ab, sobald der Modus nicht mehr NOOUTPUT ist (Laptop uebernimmt).
- **`board/main.c`**: Include (Z. ~23) + im Revert-Block (Host weg) statt
  SILENT+PowerSave -> `klr_handson_enter()` + `heartbeat_disabled=true`; dazu
  `klr_handson_tick()` je Tick (8 Hz). Alles unter `#if defined(ALLOW_DEBUG) &&
  defined(KLR_HANDSON)` — **Default-Build unveraendert**.
- **`SConscript`**: `KLR_HANDSON=1` env fuegt `-DKLR_HANDSON` hinzu.

### Bauen (WSL) und aktivieren
```bash
cd panda-fw
export PYTHONPATH=$PWD/opendbc:$PYTHONPATH
# Echt (ADC-Sensor):
KLR_HANDSON=1 scons board/obj/panda_h7.bin.signed -j4
# Test OHNE Pin (synthetische Werte, 8s Hand / 4s keine Hand):
KLR_SIM=1     scons board/obj/panda_h7.bin.signed -j4
# -> nach firmware/ kopieren, dann scripts/flash_panda.py
```
Ohne `KLR_HANDSON`/`KLR_SIM` ist das Binary identisch zum bisherigen Bench-Build.
`KLR_SIM` impliziert `KLR_HANDSON`, ersetzt den ADC-Read durch synthetische
zyklische Werte und fasst KEINEN GPIO an (SBU/Relais unberuehrt) -- ideal, um den
CAN-Pfad (reagiert Kamera/ACC-Modul?) zu pruefen, bevor Hardware verdrahtet wird.

### Verifiziert
- Message-Inhalt: `klr_vw_crc()` + Byte-Layout == opendbc CANPacker fuer alle
  16 Counter x {Haende, keine Haende} (0 Abweichungen).
- Symbol-Sichtbarkeit im Include-Graph (config.h zieht adc/gpio/current_board/
  heartbeat_disabled vor den Include; set_safety_mode als Forward-Decl ergaenzt).

### NOCH auf dem Bench zu pruefen (nicht aus Code beweisbar)
1. Kompiliert sauber mit arm-none-eabi + `-DKLR_HANDSON` (kein -Werror-Stolperer).
2. NOOUTPUT-Uebergang: bleiben Transceiver an / sendet der Bus wirklich? (In
   NOOUTPUT KEIN PowerSave -> sollte, aber verifizieren.)
3. Single-Send auf geschlossenem Relais erreicht Kamera UND ACC-Modul (Topologie).
4. Sensor-Pin: Default SBU2 kollidiert mit Harness/Relais -> auf freien ADC-Pin
   umziehen und `KLR_SENSOR_*` in klr_handson.h anpassen; analoges Frontend noetig.
5. Fail-safe-Fenster (`KLR_SENSOR_MV_*`) an das reale Frontend kalibrieren.
