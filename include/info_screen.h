/* Strony INFO (14.11, uzytkownik): objasnienia tego, co jest na ekranach (kolory, klawisze, dotyk).
 * Klawisz I (w WIDMO "?", bo I to skala); dowolny klawisz / kulka / stukniecie zamyka.
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 */

#ifndef INFO_SCREEN_H_
#define INFO_SCREEN_H_

#include <Arduino.h>

namespace INFO_Screen {

    enum Page : uint8_t { INFO_MAIN, INFO_MAP, INFO_WIDMO, INFO_POCSAG, INFO_GLOS, INFO_GPS, INFO_WIFI, INFO_BT, INFO_ISM,
                          INFO_SSTV, INFO_MESH, INFO_SAT, INFO_MAIN2, INFO_APRS2, INFO_TRASY, INFO_NAV };   // 29.11: + TRASY, NAWIGACJA

    void show(Page p, bool push = true);   // pelny ekran: tytul, objasnienia, pasek "dowolny klawisz zamyka";
                                           // push = false: tylko do bufora (SSTV wysyla sam - szyna u radia)
    bool page(Page p, const char*& title, const char* const*& lines, uint8_t& n);   // 22.11: tekst strony (dymki WWW)

}

#endif
