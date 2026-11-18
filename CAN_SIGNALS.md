# CAN-Signale am Kamera-Stecker (Cupra Leon MQB Evo, e-Hybrid)

Was man am Panda-Abgriff (Kamera-Harness, Bus 0 = Auto / Bus 2 = Kamera) **passiv
mitlesen** kann. Grundlage: `scripts/logs/lightlog_20261021_204133.csv`
(21.10.2026, ~950 s Fahrt bis 80 km/h, 5 Controller-Abschnitte, aufgenommen mit
`10_licht_aufnahme.bat` / `scripts/light_sniffer.py --controller`).

> **Hinweis zum Log:** `light_sniffer.py` schreibt **nur Frames, deren Inhalt sich
> geändert hat**. Frame-Zahlen im Log sind also keine Sendefrequenzen.
> Der Log liegt nicht in git (`scripts/logs/` ist ignoriert, ~245 MB).

DBC-Referenz: `panda-fw/opendbc/opendbc/dbc/vw_mqbevo_2024.dbc` (am vollständigsten),
dazu `vw_mqbevo.dbc` / `vw_mqb.dbc`. Startbits = Intel/little-endian über den ganzen Frame.

Fahrzeug laut `Motor_Code_01` (0x641): 1.4 l, 4 Zyl., Verbrenner 115 kW,
`MO_Hybridfahrzeug=3`, Tank max. 41,5 l (`Kombi_03`).

Status: ✅ = im Log verifiziert, ⚠️ = Botschaft vorhanden, Bedeutung noch nicht
bestätigt, ❌ = nicht auf diesem Bus.

---

## 1. Fahrdynamik

| | ID | Botschaft.Signal | Bemerkung |
|---|---|---|---|
| ✅ Tacho-Geschwindigkeit | `0x30B` | Kombi_01.KBI_angez_Geschw (0.32 km/h) / KBI_V_Digital | 0 … 81 km/h |
| ✅ Fahrzeuggeschwindigkeit | `0x102` | ESC_50.Longitudinal_Speed (bit 181, 10 bit, 0.25) | 0 … 77,8 km/h |
| ✅ Radgeschwindigkeiten ×4 | `0x0FC` | ESC_51.{VL,VR,HL,HR}_Radgeschw | |
| ✅ Wegimpulse ×4 + Fahrtrichtung | `0x116` | ESP_10.ESP_Wegimpuls_*, *_Fahrtrichtung | für Odometrie |
| ✅ Längs-/Querbeschleunigung | `0x102` | ESC_50.Longitudinal_Accel / Lateral_Accel | −3,6 … +2,4 m/s² |
| ✅ Gierrate | `0x102` | ESC_50.Yaw_Rate | |
| ✅ Lenkradwinkel + -geschw. | `0x086` | LWI_01 | |
| ✅ Bremsdruck | `0x139` / `0x0FC` / `0x105` | VMM_02.Brake_Pressure, ESC_51.Brake_Pressure, VMM_01.Brake | |
| ✅ Bremsleistung, Rekuperation | `0x102` | ESC_50.Brake_Power(_02), Regen_Braking | |
| ✅ Bremslicht | `0x3D6` | Licht_hinten_01.LH_Bremslicht_H_aktiv | |
| ✅ Steigung | `0x65F` | Motor_16.TSK_Steigung (%) | |
| ✅ Fahrzeugmasse (Schätzung) | `0x65F` | Motor_16.TSK_Fahrzeugmasse_02 | 1792–1824 kg |
| ⚠️ weitere Speed-Kopien | `0x374`, `0x53F`, `0x12DD54E3` | 16-bit-Wert ab Byte 2 bzw. 0 | Korrelation 1,00 mit Speed, ohne DBC |

## 2. Antrieb / Motor

| | ID | Botschaft.Signal | Bemerkung |
|---|---|---|---|
| ✅ Verbrenner läuft | `0x14C` | Motor_54.Engine_On | toggelt → Hybrid-Wechsel EV ↔ Verbrenner |
| ✅ Fahrstufe P/R/N/D | `0x3DC` / `0x187` | Gateway_73.GE_Fahrstufe, EV_Gearshift.GearPosition | |
| ✅ Feststellbremse | `0x102` / `0x3DC` | EPB_Status | |
| ✅ Zündung | `0x3C0` | Klemmen_Status_01.ZAS_Kl_15 | |
| ⚠️ **Motorlast/Moment oder Drehzahl?** | `0x14C` | Motor_54 Byte 16 und **Byte 19 + Byte 20 Bit 0** (9 bit) | siehe unten |
| ⚠️ Motortemperatur? | `0x14C` | Motor_54 Byte 17 | siehe unten |
| ✅ Drehzahlgrenze | `0x670` | Motor_18.MO_obere_Drehzahlgrenze | statisch 6500 |

### Motor_54 (0x14C, 32 Byte CAN-FD), nicht dokumentierte Bytes

Das DBC kennt nur `Engine_On`. Im Log:

- **Byte 16** (8 bit) und **Byte 19 | (Byte 20 & 1) << 8** (9 bit) sind exakt **0,
  solange der Verbrenner aus ist**. Beim Beschleunigen steigen sie
  (B16 81 → 233, 9-bit-Wert 188 → 412) und fallen bei Gaswegnahme bzw.
  beim Hochschalten. Im Stand mit laufendem Motor (Laden): B16 ≈ 115,
  9-bit ≈ 91. Konstant 80 km/h: B16 ≈ 110, 9-bit ≈ 180.
  → Sieht eher nach **Moment / Last** als nach Drehzahl aus. Gegen die
  Geschwindigkeit bilden sich keine Gang-Cluster, und der Wert bleibt
  zeitweise flach, während das Auto weiter beschleunigt. Skala unbekannt
  (bei ×0,5 → Nm wären max. ~206 Nm, das wäre plausibel für den 1.4 TSI mit 250 Nm).
- **Byte 18** (unteres Nibble ändert sich auch bei Motor aus): Bedeutung unklar.
- **Byte 17** sinkt langsam bei Motor aus (114 → 111) und steigt bei Motor an
  (111 → 132) → sehr wahrscheinlich **Kühlmittel- oder Öltemperatur**. Bei
  `raw − 40` wären das 70 → 92 °C (passt zu warm gefahrenem Motor).
- **Verifizieren:** Gleichzeitig per OBD Mode 01 Drehzahl (PID 0x0C),
  Last (0x04) und Kühlmittel (0x05) abfragen und gegen diese Bytes legen.

### Nicht auf diesem Bus ❌

`0x0A8 Motor_12` (MO_Drehzahl_01), `0x0A7 Motor_11` (Momente),
`0x121 Motor_20` (Fahrpedal), `0x107 Motor_04` (Gang), `0x640 Motor_07`
(Öl-/Kühlmittel-/Ansaugtemp.), `0x0FD ESP_21`, `0x0B2 ESP_19`, `0x583 ZV_02`.
Das ist der Antriebsstrang-CAN. Das Gateway (J533) leitet ihn nicht auf den
Bus am Kamera-Stecker weiter.

## 3. Karosserie / Komfort

| | ID | Botschaft.Signal | Bemerkung |
|---|---|---|---|
| ⚠️ **Türen** | `0x3DB` | Gateway_72.ZV_FT_offen (Fahrer), ZV_BT_offen (Beifahrer), ZV_HFS_offen / ZV_HBFS_offen (hinten), ZV_HD_offen (Heckklappe), VS_VD_offen_ver (Haube) | bei der Fahrt alle 0 → **mit offener Tür testen** |
| ✅ Gurtschlösser | `0x520` | Airbag_02.AB_Gurtschloss_FA / _BF / _Reihe2_* | Fahrer = 3 (gesteckt), Rest = 2 |
| ✅ Beifahrersitz belegt | `0x520` | Airbag_02.AB_Belegung_VB | |
| ✅ Gurtwarnung, Airbag-Lampe | `0x040` | Airbag_01.AB_Gurtwarn_VF/VB, AB_Lampe | |
| ✅ Blinker (Hebel + Lampen) | `0x3D4` / `0x366` | SMLS_01.BH_Blinker_li/re, Blinkmodi_02.BM_links/rechts | |
| ✅ Lichthupe / Fernlicht-Hebel | `0x3D4` | SMLS_01.BH_Lichthupe, BH_Fernlicht | |
| ✅ Scheibenwischer | `0x3DB` / `0x5A0` | Gateway_72.Wischer_vorne_aktiv, RLS_01.RS_Wischergeschwindigkeit | |
| ✅ Regenmenge, Helligkeit | `0x5A0` | RLS_01.RS_Regenmenge (%), LS_Helligkeit_FW (lux) | |
| ✅ Außentemperatur | `0x6B7` / `0x3DB` | Kombi_02.KBI_Aussen_Temp_gef, Gateway_72.BCM1_Aussen_Temp_ungef | 9–12 °C |
| ✅ Tankfüllstand | `0x6B8` | Kombi_03.KBI_Tankfuellstand_Prozent, KBI_Tankinhalt_hochaufl (0,1 l) | 99 %, 41,1 l |
| ✅ Kilometerstand | `0x6B7` / `0x6B2` | KBI_Kilometerstand | 50906 … 50912 km |
| ✅ Datum + Uhrzeit | `0x6B2` | Diagnose_01.UH_Jahr/Monat/Tag/Stunde/Minute/Sekunde | |
| ✅ Standzeit | `0x6B7` | Kombi_02.KBI_Standzeit_02 (s) | |
| ✅ Reifenumfang | `0x6B8` / `0x65D` | KBI_Reifenumfang / BR_Reifenumfang | 1958 mm |
| ✅ Fahrgestellnummer | `0x6B4` | VIN_01 (gemultiplext, 3 Teile) | |

## 4. Licht / Fernlicht

| | ID | Signal | Werte |
|---|---|---|---|
| ✅ Fernlicht-Zustand | `0x658` Licht_vorne_01 | Byte 1 Bit 6 | `0x30` aus, `0x70` **an** |
| ✅ Fernlicht-Anforderung (Kamera) | `0x645` FLA_01 | Byte 7 Bit 6 | `0x40` = anfordern |

- Im Log toggelt das Bit bei ~59–61 s, 621/628 s, 647 s (Abschnitt 4) und
  708/717/722 s (Abschnitt 5). Abschnitte 1–3 ohne Toggle.
- ~822 s: Byte 1 `0x30→0x10`, Byte 2 Bit 2 und Byte 3 Bit 3 fallen → Abblend-/Fahrlicht aus.
- **Auslöser = FLA_01**: ~30–50 ms nach Byte 7 → `0x40` springt `0x658` auf `0x70`.
  - Aufbau `00 20 XX 64 3E 3E DE YY`. Byte 2 = Status (`0x80` Ruhe, `0x00`
    beim Anfordern), Byte 3–6 konstant, **kein Zähler, keine Prüfsumme**.
  - AN: `00 20 00 64 3E 3E DE 40` / AUS: `00 20 80 64 3E 3E DE 00`
  - Selbst senden ist **noch nicht getestet**. Dafür muss die Firmware TX auf `0x645`
    freigeben (wie beim Bench-Patch für HCA_03).

## 5. Fahrerassistenz / Umfeld (Kamera + Radar + Karte)

| | ID | Botschaft.Signal |
|---|---|---|
| ✅ Vorderfahrzeug: Abstand | `0x300` | ACC_19.Lead_Distance (0 … 50 m), Lead_Type |
| ✅ Radar-Objekte eigene/linke Spur | `0x24F` | Strukturen_01.Same_Lane_01_Long/Lat_Distance, _Rel_Velo; Left_Lane_01_* |
| ✅ ACC-Wunschgeschwindigkeit, Status | `0x300` | ACC_19.ACC_Wunschgeschw_02, ACC_Status_ACC |
| ✅ Verkehrszeichenerkennung | `0x12DD54A7` | VZE_04.VZE_Verkehrszeichen_1 (30/50/70/100 im Log), Quelle Kamera/Karte |
| ✅ Spurhalteassistent | `0x397` | LDW_02.LDW_DLC (Abstand zur Linie, m), LDW_TLC (Zeit bis Linie, s) |
| ✅ Kartendaten (PSD) | `0x462–0x464` | Tempolimit lt. Karte, Straßenkategorie, Spuranzahl, Kurvenkrümmung, Steigungen voraus, Überholverbot, Ländercode |
| ✅ Travel Assist verfügbar | `0x26B` | TA_01.Travel_Assist_Available |

## 6. Ohne DBC-Eintrag (für später)

| ID | Beobachtung |
|---|---|
| `0x374`, `0x53F`, `0x12DD54E3` | weitere Geschwindigkeits-Kopien |
| `0x380` Byte 2 | 0 / 96, korreliert mit "fährt" |
| `0x3FB` | zählerartig, korreliert mit Speed (0,65), evtl. Wegstrecke |
| `0x36F` ≙ `0x12DD54E2`, `0x486` | gleicher Aufbau, korrelieren schwach mit Motor an (0,6) |
| `0x663` Byte 5/6 | wechselt nur bei Fahrbereitschaft/Zündung (Start/Ende), nicht mit dem Motor |
| `0x193`, `0x202`, `0x20E`, `0x2BC`, `0x484/485` | keine klare Zuordnung |

## 7. Fahrmodus (Sport/Cupra) und Vollgas

- ✅ **Fahrprofil = `0x12DD5496` (29-bit, 24 Byte, kein DBC-Eintrag), Byte 4**
  (identisch in Byte 19). Verifiziert am 18.11.2026 (`scripts/candump_fahrmodi_20261118.log`,
  Reihenfolge Comfort → Sport → Cupra → Individual → Cupra → Sport → Comfort):

  | Modus | Byte 4 | Byte 2 | Byte 6 | Byte 7 | Byte 23 | ganzer Frame (Bytes 2–7) |
  |---|---|---|---|---|---|---|
  | Comfort | `0x04` | `22` | `51` | `21` | `10` | `22 30 04 00 51 21` |
  | Sport | `0x08` | `33` | `22` | `23` | `20` | `33 30 08 00 22 23` |
  | **Cupra** | `0x0C` | `33` | `33` | `26` | `30` | `33 30 0C 00 33 26` |
  | Individual | `0x01` | `55` | `32` | `51` | `10` | `55 30 01 00 32 51` |

  - Byte 1 Bit 6 (`0x40`) pulst ~1,5 s nach jedem Wechsel, vermutlich die Kombi-Anzeige.
  - Bytes 2/6/7 sind nibbleweise Einzeleinstellungen (Motor, Getriebe, Lenkung, Fahrwerk …),
    bei Individual gemischt. Byte 23 High-Nibble: 1 = Comfort/Individual, 2 = Sport, 3 = Cupra.
  - Bus-Rate gering (nur bei Änderung / langsam zyklisch).
- Weitere Profil-Spuren: `0x3DF Gateway_76` Byte 7 (`0x44` Comfort, `0x48` Sport/Individual,
  `0x4C` Cupra; Byte 5 `0x41`→`0x43` solange das Profil-Menü offen ist),
  `0x187` Byte 2 (`5` = D, `6` = **S** bei Sport/Cupra) und `0x3DC` Byte 5 (8/9/10) → Getriebeprogramm.
- `0x65D ESP_20.ESP_Charisma_FahrPr` bleibt bei allen Modi 0 → ESP bekommt das Profil nicht.
- **Gaspedal / Kickdown:** ❌ `Motor_51` (0x10B, Accel_Pedal_Pressure),
  `Motor_20` (0x121) und `Motor_14` (0x3BE, MO_Kickdown) fehlen alle.
  Ersatz: Motor_54 Byte 16 (max. 233 im Log bei 1,6–2,1 m/s²) zusammen mit
  `ESC_50.Longitudinal_Accel`. ⚠️ Für eine Schwelle eine Vollgas-Aufnahme machen.
- Motor_54 Bytes 5/6 (`E6 04` ↔ `8F 06`) wechseln alle 200 ms → Multiplex, **kein** Modus.

## 8. Aktiv steuern (Senden)

Der Panda sitzt zwischen Kamera und Auto. Sauber ersetzen lassen sich nur
Botschaften, die die **Kamera** (oder das abgeschaltete Radar) sendet, denn das
Relais trennt deren Original ab. Wer Botschaften anderer Steuergeräte zusätzlich
einspeist, erzeugt doppelte Sender (Counter-/CRC-Chaos, Fehlerspeicher).

| Funktion | ID | Firmware-Whitelist (`volkswagen_meb.h`) | Status |
|---|---|---|---|
| Lenken | `0x303 HCA_03` | ✅ | **funktioniert** |
| Hands-on | `0x25D KLR_01` | ✅ | eigene Firmware vorhanden |
| ACC-Tasten (Set/Resume/Cancel) | `0x12B GRA_ACC_01` | ✅ (ohne Relais, Spam-Methode wie opendbc) | |
| Längsregelung | `0x300 ACC_19`, `0x14D ACC_18` | ✅ Long-Modus | in Arbeit (`ACC_HANDOFF.md`) |
| Spurhalte-Anzeige + Texte im Kombi | `0x397 LDW_02` | ✅ | ungetestet, ungefährlich |
| Travel-Assist-Symbol | `0x26B TA_01` | ✅ Long-Modus | ungetestet |
| Emergency Assist: **Warnblinker**, Bremslicht-Blinken, Innenlicht, Türen entriegeln, Infotainment | `0x1A4 EA_01`, `0x1F0 EA_02` (`zFAS_Warnblinken`, `EA_Bremslichtblinken`, `EA_Innenraumlicht_Anf`, `EA_Tueren_Anf`, `EA_Infotainment_Anf`) | ✅ | ungetestet, **nur im Stand testen** |
| **Fernlicht** | `0x645 FLA_01` | ❌ (Patch nötig) | Werte bekannt, s. Abschnitt 4 |
| **Verkehrszeichen im Kombi** (eigenes Tempolimit anzeigen) | `0x12DD54A7 VZE_04` | ❌ (Patch nötig) | Sender vermutlich Kamera, prüfen |
| Radar-Ersatz (AEB-/Objekt-Botschaften) | `0xDB AWV_03`, `0x16A954AD MEB_AWV_01`, `0x24F Strukturen_01` | ✅ nur Long + Radar aus | **Finger weg** (Notbremse) |

### Travel Assist ohne Lenkradtaste (Idee, ungetestet)

Kette im Original: Lenkradtaste → LIN → Lenksäule/Gateway → **`0x12B GRA_ACC_01.GRA_TravelAssist`
(Bit 30 = Byte 3 Bit 6)** → Kamera → Status in **`0x26B TA_01`**
(`Travel_Assist_Status` 0 aus / 3 pre_ready / 2 ready / 4 enabled, `_Request`, `_Available`).

- Im Log meldet die Kamera **`Travel_Assist_Available = 1` während der ganzen Fahrt**
  → die Funktion scheint in der Kamera vorhanden/codiert zu sein, nur die Taste fehlt.
- In den Candumps vom 26.06. ist Bit 30 nie gesetzt (wie erwartet ohne Taste).
- **Virtuelle Taste:** GRA_ACC_01 auf **Bus 2 (zur Kamera)** zusätzlich senden mit
  `GRA_TravelAssist = 1`. Die übrigen Felder kopiert man vom Original, dazu COUNTER = Original + 1
  und CRC-8H2F mit der Magic-Tabelle für 0x12B
  (`0x6A,0x38,0xB4,0x27,0x22,0xEF,0xE1,0xBB,0xF8,0x80,0x84,0x49,0xC7,0x9E,0x1E,0x2B`).
  Das ist dieselbe Technik wie bei openpilots `create_acc_buttons_control`.
- Firmware: GRA_ACC_01 ist auf Bus 0 und 2 freigegeben (`check_relay=false`). Der TX-Hook
  blockt nur Set/Resume (Bits 16/19) ohne `controls_allowed`, **Bit 30 ist nicht gesperrt**.
- Mögliche Hürden: Die Kamera ignoriert das Bit, wenn `GRA_Typ_Hauptschalter`/`GRA_ButtonTypeInfo`
  ein Lenkrad ohne TA-Taste melden. Travel Assist verlangt außerdem Hands-on-Erkennung
  (kapazitives Lenkrad / `KLR_01`, vgl. KLR-Firmware).
- Erster Test **im Stand**: Zündung an, ACC-Hauptschalter an, Bit kurz pulsen und
  `TA_01.Travel_Assist_Status/Request` beobachten.
- **Test-Script:** `scripts/travel_assist_test.py` / `11_travel_assist_test.bat`.
  Es enthält einen Offline-Selbsttest (CRC gegen 35.780 echte Frames ✅), 12 Varianten der
  Lenkrad-Typfelder, gefaktes KLR_01 (Totmann über RB, `--klr sim/on` nur im Stand),
  eine Auto-Suche über alle Varianten (`--auto`) und optional Kamera-Passthrough für
  HCA_03/LDW_02/EA_02 (`--bench --camera-passthrough`), damit TA auch lenken kann.
- Original-Typfelder dieses Lenkrads: `Typ_Hauptschalter=1, Codierung=2, Typ468=1,
  Tip_Stufe_2=1, ButtonTypeInfo=2` (Byte 3 = `0x2A`). Mit TA-Bit wird Byte 3 zu `0x6A`.
- Kein KLR_01 vom Auto (kein kapazitives Lenkrad) → das Hands-on muss komplett
  synthetisch kommen (SYNTH, 20 Hz, Bus 2 + Bus 0).

Vor dem Patchen prüfen, wer eine Botschaft wirklich sendet: Relais in
Intercept-Modus (Steer-Mode), dann erscheinen Kamera-Botschaften nur auf
Bus 2 und nicht mehr auf Bus 0.

## Nächste Schritte

1. **Türtest im Stand:** Türen/Klappe/Haube einzeln öffnen,
   `python scripts/light_sniffer.py --only 0x3DB` → Bits bestätigen.
2. **Motor_54 kalibrieren:** OBD Mode 01 (an `0x7DF`, Antwort `0x7E8`) parallel
   zum Mitschnitt abfragen: Drehzahl (0x0C), Last (0x04), Kühlmittel (0x05),
   Fahrpedal (0x49). Damit wären auch Drehzahl/Last selbst verfügbar, falls das
   Gateway die Diagnose am Kamera-Bus durchroutet (bisher ungetestet, vgl.
   `scripts/radar_uds_probe.py`). Sonst am OBD-Stecker.
3. Fernlicht-Senden über FLA_01 (Firmware-Whitelist für `0x645`).

Online fand sich zu den undokumentierten MQB-Evo-IDs (Motor_54-Bytes,
0x193/0x20E/0x3FB …) nichts Verlässliches. opendbc ist die beste Quelle,
und das DBC dort ist bei diesen Botschaften lückenhaft.
