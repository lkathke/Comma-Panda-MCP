# Panda-Firmware: VW MEB Bench/Standstill-Test Patch

Vendored Kopie von **infiniteCable2/panda** mit einer minimalen Safety-Änderung,
damit die Lenkung (HCA_03) im **Stand ohne aktives ACC** getestet werden kann,
**während die Kamera angeschlossen bleibt** (Relay-Schutz bleibt aktiv).

## Quelle

| Repo | Commit |
|------|--------|
| `infiniteCable2/panda`  | `259fb09704c12d0b449ad071665fc44f831c6100` |
| `infiniteCable2/opendbc` (in `./opendbc/`) | `3b5b192cdd4c235165f8ce1de3fe70f7e2d2913c` |

`.git` wurde entfernt (vendored), damit der Code direkt im übergeordneten
`Comma-Panda-MCP`-Repo committet werden kann.

## Die Änderung (3 Stellen, alle in `opendbc/opendbc/safety/modes/`)

Neues Flag-Bit **`4`** (`1`, `2`, `8` waren belegt):

1. `volkswagen_common.h` — `FLAG_VOLKSWAGEN_BENCH_TEST = 4` + `bool volkswagen_bench_test`.
2. `volkswagen_meb.h` → `volkswagen_meb_init()` (im `#ifdef ALLOW_DEBUG`-Block):
   `volkswagen_bench_test = GET_FLAG(param, FLAG_VOLKSWAGEN_BENCH_TEST);`
3. `volkswagen_meb.h` → Ende von `volkswagen_meb_rx_hook()` (im `#ifdef ALLOW_DEBUG`):
   `if (volkswagen_bench_test) { controls_allowed = true; }`

### Warum das funktioniert
- HCA_03-TX wird über `steer_power/curvature_cmd_checks` geblockt, die intern
  `controls_allowed` verlangen. Wir forcen `controls_allowed = true` jeden RX-Zyklus,
  also überlebt es das `if (!acc_main_on) controls_allowed = false` aus Motor_51.
- `check_relay` / relay-malfunction ist **unabhängig** von `controls_allowed` →
  die angeschlossene Kamera bleibt geblockt. Lane Assist muss trotzdem **AUS** sein
  (sonst sendet die Kamera selbst HCA_03 → echter Relay-Konflikt blockt auch uns).
- Nur in `ALLOW_DEBUG`-Builds wirksam (Default-Build ist Debug → enthält es).

## Verwendung
Panda mit dieser Firmware flashen, dann Safety-Mode mit **param = 4** setzen:
`set_safety_mode(SAFETY_VOLKSWAGEN_MEB, 4)`. Siehe `scripts/steer_test.py --bench`.

## Kompatibilitäts-Fix: health_t an pandacan 0.0.10 angeglichen

Der Fork-`master` hatte zwei zusätzliche Felder in `board/health.h`
(`controls_allowed_lateral_pkt`, `controls_allowed_longitudinal_pkt`). Dadurch wich
die `HEALTH_PACKET_VERSION` von der installierten Library (pandacan 0.0.10) ab →
`health()` hätte `RuntimeError: health packet version mismatch ... Reflash panda`
geworfen. Die zwei Felder wurden entfernt (in `board/health.h` und der Zuweisung in
`board/main_comms.h`), rein Health-Reporting, nicht sicherheitsrelevant.

Verifizierte Packet-Versionen dieser Firmware (== was pandacan 0.0.10 erwartet):

| | Firmware | Library 0.0.10 |
|---|---|---|
| CAN_PACKET_VERSION | `0x75ABF276` | `0x75ABF276` ✅ |
| HEALTH_PACKET_VERSION | `0xF63F9DE2` | `0xF63F9DE2` ✅ |

## Neu bauen (WSL / Linux)

```bash
# Toolchain (einmalig):
sudo apt install gcc-arm-none-eabi
pip3 install "scons>=4.5" pycryptodome

cd panda-fw
export PYTHONPATH=$PWD/opendbc:$PYTHONPATH
scons board/obj/panda_h7.bin.signed -j4
# Ergebnis: board/obj/panda_h7.bin.signed  (Debug-Cert-signiert, läuft auf comma-Panda)
```

Die fertige Binärdatei wird nach `../firmware/panda_h7.bin.signed` kopiert
(Original ohne Patch liegt als `panda_h7.bin.signed.orig-nobench` daneben).

---

## Zusatz-Patch (opt-in): Headless KLR_01 Hands-on-Sender

Neu: `board/klr_handson.h` + Hook in `board/main.c` + `KLR_HANDSON`-Env in
`SConscript`. Sendet KLR_01 (0x25D) autonom aus einem echten Sensor am ADC,
wenn kein Host redet (Heartbeat weg) -> NOOUTPUT (Relais zu) statt SILENT.
Nur unter `ALLOW_DEBUG` UND `-DKLR_HANDSON`. Ohne die Env unveraendert.
Details + Bench-Checkliste: `KLR_HANDS_ON_FIRMWARE.md` §8-9.
