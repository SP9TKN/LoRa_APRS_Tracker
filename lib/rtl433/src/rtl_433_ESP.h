/* Zaslepka naglowka rtl_433_ESP dla T-Decka (SP9TKN 15.11): tylko to, czego potrzebuje silnik dekoderow
 * (signalDecoder.cpp + rtl_433). Czesc radiowa oryginalu (CC1101 / SX127x, RadioLib) jest pominieta -
 * impulsy OOK przychodza z szybkiego odczytu RSSI SX1262 (src/spectrum_utils.cpp).
 * Oryginal: https://github.com/NorthernMan54/rtl_433_ESP (GPL-3.0).
 */
#ifndef rtl_433_ESP_H
#define rtl_433_ESP_H

#include <Arduino.h>
#include <functional>

#include "rtl_log.h"
#include "tools/aprintf.h"

#ifndef OOK_MODULATION
#  define OOK_MODULATION true
#endif

typedef void (*rtl_433_ESPCallBack)(char* message);
typedef void (*rtl_433_raw_pulse_cb)(const int* pulse_us, const int* gap_us,
                                     unsigned int num_pulses,
                                     unsigned long duration_us, int rssi);
typedef struct pulse_data pulse_data_t;

class rtl_433_ESP {
public:
  static bool ookModulation;
  static int unparsedSignals;
  static volatile unsigned int decoderSignals;
  static volatile unsigned int decodedMessages;
  static volatile unsigned int zeroDecodedSignals;
  static volatile unsigned int droppedDecoderQueue;
};

#endif
