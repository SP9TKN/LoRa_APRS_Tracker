/* SATELITY: przeloty satelitow amatorskich (TLE + SGP4), Doppler, odbior SSTV z ISS przez Radio70 - SP9TKN 2026
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 *
 * Dodatki > Satelity albo Z na ekranie glownym (21.11: bylo A - A zostaje na dekoder APRS 2 m). Ekran jak Mapa / Informacje GPS - tracker APRS pracuje dalej;
 * radio zajmuje dopiero odbior (S: SSTV przez Radio70 z poprawka Dopplera).
 */

#ifndef SAT_UTILS_H_
#define SAT_UTILS_H_

#include <Arduino.h>
#include "board_pinout.h"

#ifdef HAS_SAT

namespace SAT_Utils {

    bool isActive();
    bool textEntry();                   // 29.11: haslo WiFi
    void enter();
    void exit();
    void loop();                                // z petli trackera (tracker pracuje dalej)
    void processKey(char key);
    void joystick(char key);                    // kulka (z kolejki joystick_utils, petla glowna)
    void serialCommand(const String& l);        // DEV_DIAG: #SAT...

    // Sledzenie Dopplera dla odbioru (SSTV przez Radio70): czestotliwosc z poprawka na teraz i opis do paska.
    bool   trackActive();
    bool   trackHz(uint32_t& hz);
    String trackText();
    void   trackEnd();
    uint32_t trackF0();                         // 21.11: czestotliwosc nominalna satelity (bez Dopplera) - do ekranu Radio70
    const char* trackName();                    // 21.11: nazwa sledzonego satelity (zrodlo ramek APRS w tle)
    void   resumeDetail();                      // 20.11: Q z odbioru SSTV satelity -> szczegoly tego satelity

}

#endif

#endif
