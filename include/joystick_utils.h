/* Copyright (C) 2026 Ricardo Guzman - CA2RXU
 *
 * This file is part of LoRa APRS Tracker.
 *
 * LoRa APRS Tracker is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * LoRa APRS Tracker is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with LoRa APRS Tracker. If not, see <https://www.gnu.org/licenses/>.
 */

#ifndef JOYSTICK_UTILS_H_
#define JOYSTICK_UTILS_H_

#include <Arduino.h>


namespace JOYSTICK_Utils {

    void loop();
    void setup();
    void direction(uint8_t d);          // 14.11: jeden ruch kulki (0 gora, 1 dol, 2 lewo, 3 prawo) - tez z dotyku

    // 29.11 (uzytkownik): Konfiguracja -> Kulka. "Tylko pisanie" = fizyczna kulka (toczenie i klik) dziala tylko na
    // ekranach wpisywania tekstu (znak, wiadomosc, status, MHz, haslo WiFi...); dotyk i przyciski strony WWW bez zmian.
    bool typingOnly();
    void setTypingOnly(bool on);        // zapis NVS "kulka"/"pis"
    bool textEntryNow();                // biezacy ekran = wpisywanie tekstu z klawiatury
    bool physBlocked();                 // fizyczna kulka zablokowana na tym ekranie (tylko pisanie i nie pisanie)
    void noteBlocked();                 // licznik zablokowanych ruchow / klikow (DIAG #JOYST)
    #ifdef DEV_DIAG
        void diagDir(uint8_t d);        // test: ruch kulki do kolejki (0 gora, 1 dol, 2 lewo, 3 prawo) - ta sama droga co przerwanie
        String diagState();             // 29.11 #JOYST: tryb kulki, ekran pisania, zablokowane
    #endif

}

#endif