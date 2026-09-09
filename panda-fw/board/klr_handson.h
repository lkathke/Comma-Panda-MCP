#pragma once
// ============================================================================
//  Headless KLR_01 Hands-on-Sender  (VW MQB Evo, Travel-Assist-Retrofit)
// ----------------------------------------------------------------------------
//  Sendet KLR_01 (0x25D) autonom aus der Firmware, gespeist von einem ECHTEN
//  kapazitiven Sensor an einem Panda-ADC-Pin -- OHNE Laptop.
//
//  Aktiv NUR, wenn kein Host mit dem Panda redet (Heartbeat weg). Der Trigger
//  ist derselbe Zaehler, der sonst den Totmann ausloest (main.c). Statt in
//  SILENT+PowerSave zu gehen, wechseln wir in NOOUTPUT:
//    - Relais ZU  -> Bus 0 und Bus 2 sind EIN Segment -> ein Send reicht fuer
//                    Kamera UND car-seitiges ACC-Modul
//    - Nicht-Car-Modus -> heartbeat_disabled darf true bleiben -> Totmann feuert
//                    nicht erneut (der Panda bleibt wach, Transceiver an)
//    - can_silent=false -> CAN sendebereit; KLR via can_send(..., skip=true),
//                    das umgeht die (in NOOUTPUT leere) TX-Whitelist
//
//  Sobald ein Laptop-Tool wieder einen Car-Modus (VW_MEB) setzt, verlaesst der
//  Panda NOOUTPUT -> dieser Sender schaltet sich selbst ab (siehe _tick()).
//
//  NUR unter ALLOW_DEBUG und nur wenn KLR_HANDSON definiert ist (Opt-in-Build).
//
//  -DKLR_SIM: Testmodus OHNE Sensor/Pin. klr_read_sensor_mV() liefert dann
//  synthetische, zyklische Werte (8 s Hand / 4 s keine Hand). So laesst sich der
//  CAN-Pfad flashen und pruefen, bevor irgendein ADC-Pin verdrahtet ist. In
//  diesem Modus wird KEIN GPIO angefasst (SBU/Relais bleiben unberuehrt).
//
//  !!! HARDWARE-VORBEHALT !!!
//  Default-Sensorpin unten ist SBU2 (PA1 / ADC1 ch17). Diese Leitung ist beim
//  red panda fuer Harness-Orientierung + Relais in Benutzung (harness.h). Das
//  Aktivieren als Analog-Eingang bricht diese Funktion -> fuer echten Einsatz
//  einen freien ADC-Pin waehlen und hier eintragen. Ausserdem braucht ein
//  kapazitiver Sensor ein analoges Frontend (Kapazitaet -> Spannung), der
//  STM32H7 hat kein natives Touch-Peripheral.
//
//  Status: geschrieben, NICHT kompiliert/geflasht. CRC/Message gegen opendbc
//  verifiziert (siehe PATCH_NOTES). CAN-Bringup + Pinwahl auf dem Bench pruefen.
// ============================================================================

#include "opendbc/safety/declarations.h"   // CANPacket_t, gen_crc_lookup_table_8, SAFETY_NOOUTPUT, current_safety_mode
#include "board/drivers/drivers.h"          // can_send, can_set_checksum, set_gpio_mode
#include "board/stm32h7/lladc_declarations.h"  // adc_signal_t, ADC_CHANNEL_DEFAULT (adc_get_mV kommt aus lladc.h, via config.h)

// set_safety_mode ist erst in main_comms.h deklariert (nach unserem Include in
// main.c). Forward-Deklaration, damit die Reihenfolge egal ist. Prototyp
// identisch zu board/main_comms.h:4.
void set_safety_mode(uint16_t mode, uint16_t param);

// --- Konfiguration (an dein Setup anpassen) ---------------------------------
#define KLR_SENSOR_ADC        ADC1
#define KLR_SENSOR_ADC_CH     17U       // ADC1 ch17 = SBU2 (PA1). SIEHE HARDWARE-VORBEHALT.
#define KLR_SENSOR_GPIO       GPIOA
#define KLR_SENSOR_PIN        1U

// Plausibilitaets-Fenster (fail-safe): nur innerhalb = Sensor lebt.
// Ausserhalb (offener/kurzgeschlossener Eingang) -> sofort "keine Haende".
#define KLR_SENSOR_MV_FLOOR   200U      // darunter: implausibel -> Fehler
#define KLR_SENSOR_MV_CEIL    3200U     // darueber: implausibel -> Fehler
#define KLR_SENSOR_MV_TOUCH   1500U     // ab hier gilt die Hand als erkannt

#define KLR_MSG_ADDR          0x25DU    // KLR_01
#define KLR_TX_BUS            0U         // im geschlossenen Relais ein Segment -> ein Bus genuegt

// "Haende dran"-Werte -- exakt wie der Fork (mebcan.create_capacitive_wheel_touch)
#define KLR_ON_T1  80U
#define KLR_ON_T2  200U
#define KLR_ON_T3  10U
#define KLR_ON_AUSW 10U

// --- interner Zustand -------------------------------------------------------
static bool    klr_headless_active = false;
static uint8_t klr_counter = 0U;
static uint8_t klr_crc_lut[256];
static bool    klr_crc_ready = false;

// KLR_01-Counter-XOR-Tabelle (identisch zu volkswagen_meb.h:92, CRC-8H2F poly 0x2F)
static const uint8_t KLR_CRC_XOR[16] = {
  0xDA,0x6B,0x0E,0xB2,0x78,0xBD,0x5A,0x81,0x7B,0xD6,0x41,0x39,0x76,0xB6,0xD7,0x35
};

// VW CRC-8H2F/AUTOSAR ueber data[1..7], mit KLR-Counter-XOR. Ergebnis -> data[0].
static uint8_t klr_vw_crc(const uint8_t *d) {
  uint8_t crc = 0xFFU;
  for (uint8_t i = 1U; i < 8U; i++) {
    crc ^= d[i];
    crc = klr_crc_lut[crc];
  }
  crc ^= KLR_CRC_XOR[d[1] & 0x0FU];
  crc = klr_crc_lut[crc];
  return (uint8_t)(crc ^ 0xFFU);
}

#ifdef KLR_SIM
static uint32_t klr_sim_tick = 0U;
#endif

// ===================================================================
//  >>> HIER wird der Sensor gelesen (ADC) <<<
//  Rueckgabe: mV am Sensorpin. Fail-safe passiert im Aufrufer.
//
//  Mit -DKLR_SIM: KEIN ADC/Pin noetig. Liefert plausible In-Band-mV im
//  Zyklus 8 s "Hand" / 4 s "keine Hand" (bei 8 Hz Tick = 96 Ticks Periode),
//  damit die komplette Fail-safe-/Sende-Logik wie im Echtbetrieb laeuft.
//  Zum Verifizieren des CAN-Pfads (reagiert Kamera/ACC-Modul?) ohne Hardware.
// ===================================================================
static uint16_t klr_read_sensor_mV(void) {
#ifdef KLR_SIM
  uint32_t phase = klr_sim_tick % 96U;
  klr_sim_tick++;
  return (phase < 64U) ? 2500U : 800U;  // 2500 = Hand (>= TOUCH), 800 = plausibel/keine Hand
#else
  const adc_signal_t sig = ADC_CHANNEL_DEFAULT(KLR_SENSOR_ADC, KLR_SENSOR_ADC_CH);
  return adc_get_mV(&sig);
#endif
}

// Bringt den Panda in den headless-Hands-on-Zustand. Einmalig beim Host-Verlust.
static void klr_handson_enter(void) {
  if (!klr_crc_ready) {
    gen_crc_lookup_table_8(0x2FU, klr_crc_lut);
    klr_crc_ready = true;
  }
#ifndef KLR_SIM
  // Sensorpin auf Analog (bricht die Harness-Funktion dieses Pins -- siehe Vorbehalt).
  // Im KLR_SIM-Modus NICHT anfassen: wir brauchen keinen Pin.
  set_gpio_mode(KLR_SENSOR_GPIO, KLR_SENSOR_PIN, MODE_ANALOG);
#endif

  // NOOUTPUT: Relais zu (ein Segment), can_silent=false (sendebereit), Nicht-Car.
  if (current_safety_mode != SAFETY_NOOUTPUT) {
    set_safety_mode(SAFETY_NOOUTPUT, 0U);
  }
  klr_headless_active = true;
}

// Jeden Tick aufgerufen. Sendet KLR_01 nur, solange wir im headless-Zustand sind.
static void klr_handson_tick(void) {
  // Host wieder da / Laptop hat einen anderen Modus gesetzt -> abschalten.
  if (current_safety_mode != SAFETY_NOOUTPUT) {
    klr_headless_active = false;
    return;
  }
  if (!klr_headless_active) {
    return;
  }

  // --- Sensor + fail-safe ---
  uint16_t mv = klr_read_sensor_mV();
  bool plausible = (mv >= KLR_SENSOR_MV_FLOOR) && (mv <= KLR_SENSOR_MV_CEIL);
  bool hands_on  = plausible && (mv >= KLR_SENSOR_MV_TOUCH);
  // implausibel (offen/kurz) ODER keine Hand -> alle Touch-Felder 0

  CANPacket_t pkt = {0};
  pkt.bus = KLR_TX_BUS;
  pkt.addr = KLR_MSG_ADDR;
  pkt.data_len_code = 8U;   // KLR_01 = 8 Byte

  klr_counter = (uint8_t)((klr_counter + 1U) & 0x0FU);
  // data[1]: COUNTER (Bits 0-3) + KLR_Lokalaktiv (Bit 6). Fehlerbits 0.
  pkt.data[1] = (uint8_t)(klr_counter | (1U << 6));
  if (hands_on) {
    pkt.data[2] = KLR_ON_T1;
    pkt.data[3] = KLR_ON_T2;
    pkt.data[4] = KLR_ON_T3;
    pkt.data[5] = KLR_ON_AUSW;   // KLR_Touchauswertung (Bits 40-43)
  }
  // data[2..5] bleiben 0 wenn keine Hand / Sensorfehler

  // VW-CRC in data[0] (NICHT can_set_checksum -- das ist die panda-interne Pruefsumme!)
  pkt.data[0] = klr_vw_crc(pkt.data);

  // panda-interne Header-Pruefsumme setzen, dann senden (skip_tx_hook: NOOUTPUT
  // wuerde es sonst blocken)
  can_set_checksum(&pkt);
  can_send(&pkt, KLR_TX_BUS, true);
}
