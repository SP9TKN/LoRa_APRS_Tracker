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

#ifndef TOUCH_UTILS_H_
#define TOUCH_UTILS_H_

#include <Arduino.h>
#include "board_pinout.h"


struct TouchButton {
    int Xmin;
    int Xmax;
    int Ymin;
    int Ymax;
    String label;       // Optional: for button text or identification
    int color;
    void (*action)();   // Pointer to a function for button press action
};

namespace TOUCH_Utils {

    void loop();
    void setup();
    bool enabled();                                 // 14.11: Konfiguracja -> Dotyk (wl./wyl., NVS)
    void setEnabled(bool on);
    void startCalibration();                        // 2 celowniki, wynik w NVS
    bool calibrating();
    void cancelCalibration();
    #ifdef HAS_WEBAPP
        void webPointer(uint8_t e, int16_t x, int16_t y);  // 22.11 strona WWW: dotyk (0 dol, 1 ruch, 2 gora; uklad ekranu)
    #endif
    #ifdef DEV_DIAG
        void diagTap(uint16_t x, uint16_t y);       // test: stukniecie poza mapa (surowe wspolrzedne dotyku)
        void diagTapRaw(int16_t px, int16_t py);    // test: surowy punkt GT911 (kalibracja)
        void diagSwipe(int16_t x1, int16_t y1, int16_t x2, int16_t y2);    // test: przeciagniecie poza mapa (uklad ekranu)
    #endif

}

#endif