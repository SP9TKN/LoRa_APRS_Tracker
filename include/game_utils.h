/* WYSCIGI: auta z gory na drogach z mapy trackera, gra przez radio ISM 433 (SX1262 GFSK) - SP9TKN 2026
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 *
 * Dodatki > Wyscigi albo J na ekranie glownym. Tracker LoRa APRS stoi (jak Radio70 / SSTV), po wyjsciu wraca.
 */

#ifndef GAME_UTILS_H_
#define GAME_UTILS_H_

#include <Arduino.h>
#include "board_pinout.h"

#ifdef HAS_GAME

namespace GAME_Utils {

    bool isActive();
    void enter();
    void exit();
    void loop();                                // petla glowna w czasie gry
    void processKey(char key);
    void joystick(char key);                    // kulka (z kolejki joystick_utils, petla glowna)
    void serialCommand(const String& l);        // DEV_DIAG: #GAME...

}

#endif

#endif
