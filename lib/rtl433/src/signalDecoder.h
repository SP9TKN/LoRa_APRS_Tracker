/*
  rtl_433_ESP - 433.92 MHz protocols library for ESP32

  This library is free software; you can redistribute it and/or
  modify it under the terms of the GNU Lesser General Public
  License as published by the Free Software Foundation; either
  version 3 of the License, or (at your option) any later version.
  This library is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
  Lesser General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with library. If not, see <http://www.gnu.org/licenses/>


  Project Structure

  rtl_433_ESP - Main Class
  decoder.cpp - Wrapper and interface for the rtl_433 classes
  receiver.cpp - Wrapper and interface for RadioLib
  rtl_433 - subset of rtl_433 package

*/

#ifndef rtl_433_DECODER_H
#define rtl_433_DECODER_H

#include "rtl_433_ESP.h"

extern "C" {
#include "bitbuffer.h"
#include "fatal.h"
#include "list.h"
#include "pulse_analyzer.h"
#include "pulse_detect.h"
#include "r_api.h"
#include "r_private.h"
#include "rtl_433.h"
#include "rtl_433_devices.h"
}

#include "rtl_log.h"
#include "tools/aprintf.h"

/*----------------------------- functions -----------------------------*/

bool rtlSetup();
void rtlShutdown();
void rtlTaskStop();     // T-Deck 30.11: zadanie dekodera konczy sie samo (RAM wewnetrzna z powrotem)
void _setCallback(rtl_433_ESPCallBack callback, char* messageBuffer,
                  int bufferSize);
void _setRawPulsesCallback(rtl_433_raw_pulse_cb callback);
extern volatile unsigned rtl433RawTag;    // T-Deck 15.11 noc: depth_bits paczki = (zrodlo << 1) | drugie ciecie
extern volatile uint32_t rtl433RawMs;    // T-Deck 15.11 noc: czas nagrania paczki (millis)
extern volatile uint64_t rtlTWaitUs, rtlTDecUs, rtlTRawUs;   // T-Deck 16.11 noc: czekanie / dekodowanie / callback RAW
#ifdef DEV_DIAG
void rtlProfDump();                       // T-Deck 16.11 noc: #RTLPROF - 25 najwolniejszych dekoderow na ESP32
extern volatile int rtlBenchReq;          // T-Deck 16.11: #RTLBENCH - ponowne dekodowanie ostatniej dlugiej paczki
#endif
extern volatile float rtl433RawFreqHz;     // T-Deck 15.11: czestotliwosc paczki podanej do callbacku surowych impulsow
void _setDebug(int debug);
void processSignal(pulse_data_t* rtl_pulses);
int rtlQueueFree();
int rtlFskDecode(const uint8_t* b, int n, int rssi, uint32_t hz);   // T-Deck 17.11: Ecowitt / Fine Offset (bajty po AA 2D D4)
void rtl_433_DecoderTask(void* pvParameters);
extern TaskHandle_t rtl_433_DecoderHandle;

#endif
