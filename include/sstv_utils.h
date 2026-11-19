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
    void enter();
    void exit();
    void loop();                                // petla glowna w trybie SSTV
    void processKey(char key);
    void joystick(char key);                    // z przerwania kulki: tylko kolejka
    void serialCommand(const String& l);        // DEV_DIAG: #SSTV...
    void webRoutes(AsyncWebServer& server);     // panel WWW (tryb WiFi AP): /sstv - wgrywanie obrazow do nadania

}

#endif

#endif
