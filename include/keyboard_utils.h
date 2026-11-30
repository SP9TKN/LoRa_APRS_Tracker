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

#ifndef KEYBOARD_UTILS_H
#define KEYBOARD_UTILS_H

#include <Arduino.h>


namespace KEYBOARD_Utils {

    void upArrow();
    void downArrow();
    void leftArrow();
    void rightArrow();

    void processPressedKey(char key);
    void read();
    bool anyKeyRaw();               // 16.11: czy nacisnieto klawisz (T-Deck, bez obslugi) - wyjscie z KONFIG. WWW

    void setup();

    // T-Deck (11.11): podswietlenie klawiatury (firmware klawiatury LilyGO od 12.2024: komenda 0x01 = jasnosc)
    uint8_t keyboardLightLevel();               // 0 Off, 1 Low, 2 Mid, 3 Max
    void    setKeyboardLightLevel(uint8_t level);   // ustawia, zapisuje (/kbdLight.txt) i wysyla
    uint8_t keyboardLightTimer();               // 0..3 = 1/3/5/10 s od ostatniego klawisza, 4 = Always
    void    setKeyboardLightTimer(uint8_t idx);
    void    keyboardLightFollow(bool screenOn); // ekran wlaczony/wygaszony
    void    lightShortcut();                    // klawisz K (ekran glowny): podswietlenie 3 s po klawiszu, drugie K = wylacz

    // 15.11 (uzytkownik): BLOKADA KLAWIATURY - B na ekranie glownym wlacza, B (gdziekolwiek) wylacza; klodka przed
    // symbolem na ekranie glownym. Zablokowane: klawisze, kulka (ruch i klik) i dotyk nic nie robia.
    bool    trackerTextEntry();                 // 29.11: menu trackera z wpisywaniem tekstu (Kulka "tylko pisanie")
    bool    keyLocked();
    bool    lockBlocks();                       // zablokowane? (tak = klodka na czerwono 1,5 s jako podpowiedz)
    bool    lockHint();

}

#endif
