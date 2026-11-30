/* SSTV - odbior i nadawanie obrazow SSTV (T-Deck Plus) - SP9TKN 2026
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 *
 * Dodatki > SSTV albo klawisz S na ekranie glownym. Tracker LoRa APRS stoi (jak Radio70), po wyjsciu wraca.
 */

#ifndef SSTV_UTILS_H_
#define SSTV_UTILS_H_

#include <Arduino.h>
#include "board_pinout.h"

#ifdef HAS_SSTV

class AsyncWebServer;

namespace SSTV_Utils {

    bool isActive();
    bool textEntry();                   // 29.11: wpisywanie MHz
    void enter();
    void exit();
    void loop();                                // petla glowna w trybie SSTV
    void processKey(char key);
    void joystick(char key);                    // z przerwania kulki: tylko kolejka
    void serialCommand(const String& l);        // DEV_DIAG: #SSTV...
    void webRoutes(AsyncWebServer& server);
    void webPoll();                             // 22.11: strona WWW w tle - po uzyciu karty ekran od nowa (petla glowna)
    void enterSat(uint32_t hz, uint8_t w);      // 21.11: odbior z satelity (SATELITY -> S): Radio70 + Doppler, nastawy SSTV bez zmian     // panel WWW (tryb WiFi AP): /sstv - wgrywanie obrazow do nadania

}

#endif

#endif
