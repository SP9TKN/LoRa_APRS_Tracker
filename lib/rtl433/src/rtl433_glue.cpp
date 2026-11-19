/* Zaslepka czesci rtl_433_ESP.cpp potrzebnej silnikowi dekoderow (SP9TKN 15.11). */
#include "rtl_433_ESP.h"

bool rtl_433_ESP::ookModulation = true;
int rtl_433_ESP::unparsedSignals = 0;
volatile unsigned int rtl_433_ESP::decoderSignals = 0;
volatile unsigned int rtl_433_ESP::decodedMessages = 0;
volatile unsigned int rtl_433_ESP::zeroDecodedSignals = 0;
volatile unsigned int rtl_433_ESP::droppedDecoderQueue = 0;

extern "C" unsigned long rtl_433_millis(void) { return millis(); }
