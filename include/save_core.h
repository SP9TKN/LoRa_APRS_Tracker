/* 22.11: rdzen zadan zapisu w tle (SP9TKN 2026)
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 *
 * Zawis 22.11 06:30 (TKN-8, APRS 2m): zadanie zapisu (priorytet 1) na rdzeniu 0 bylo wywlaszczane przez silnik radia
 * "r70" (priorytet 3, probkuje bez przerwy) miedzy xTaskResumeAll a zwolnieniem blokady flasha - petla glowna przy
 * nastepnym dostepie do flasha stawala na zawsze. Zapisy w tle ida na rdzen 1 (tam silnika radia nie ma).
 * #SAVECORE 0 (wersja testowa) przywraca stary rdzen - tylko do testu odtwarzajacego zawis.
 */
#pragma once
#include <stdint.h>

extern volatile uint8_t g_saveCore;
