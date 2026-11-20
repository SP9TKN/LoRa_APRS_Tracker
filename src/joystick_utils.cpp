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

#include "joystick_utils.h"
#include "keyboard_utils.h"
#include "configuration.h"
#include "board_pinout.h"
#include "button_utils.h"
#ifdef HAS_POCSAG
    #include "pocsag_utils.h"
#endif
#ifdef HAS_VOICE
    #include "voice_utils.h"
#endif
#ifdef HAS_SPECTRUM
    #include "spectrum_utils.h"
#endif
#ifdef HAS_RADIO70
    #include "radio70_utils.h"
#endif
#ifdef HAS_SSTV
    #include "sstv_utils.h"
#endif
#ifdef HAS_MAP
    #include "map_utils.h"
#endif
#ifdef HAS_GPSINFO
    #include "gpsinfo_utils.h"
#endif
#ifdef HAS_WIFIBT
    #include "wifibt_utils.h"           // 15.11: Dodatki -> Analizator WiFi / BT
#endif
#ifdef HAS_GAME
    #include "game_utils.h"             // 20.11: Dodatki -> Wyscigi
#endif

extern  int                     menuDisplay;
extern  uint32_t                refreshDisplayTime;
extern  Configuration           Config;

bool    exitJoystickInterrupt  = false;
volatile uint32_t joyIsrCount  = 0;     // wszystkie wejscia do przerwan kulki (pomiar w petli glownej)

typedef void (*DirectionFunc)();

#ifdef HAS_JOYSTICK

    namespace JOYSTICK_Utils {

        // Kulka T-Decka: czujnik zmienia stan przy KAZDYM kroku obrotu, wiec przerwanie na kazda zmiane
        // (CA2RXU: tylko zbocze opadajace = co drugi krok) i osobna blokada na kierunek (CA2RXU: wspolne
        // 400 ms dla wszystkich). Gora/dol szybko, lewo/prawo wolniej (bez przypadkowego wybierz/wstecz).
        const uint16_t      DIR_GAP_MS[4]       = {130, 130, 250, 250}; // gora, dol, lewo, prawo (11.11: 80 = za agresywnie)
        const uint8_t       EDGES_PER_STEP      = 2;                    // krok co pelny impuls czujnika (2 zmiany stanu)
        volatile uint8_t    edgeCnt[4]          = {0, 0, 0, 0};
        volatile uint32_t   lastDirMs[4]        = {0, 0, 0, 0};
        volatile uint32_t   lastAnyMs           = 0;
        volatile int8_t     lastDir             = -1;
        bool IRAM_ATTR acceptDir(uint8_t d) {
            uint32_t t = millis();
            if (t - lastDirMs[d] < DIR_GAP_MS[d]) return false;
            if (lastDir >= 0 && lastDir != (int8_t)d && t - lastAnyMs < 60) return false;   // drgniecie w bok przy toczeniu
            lastDirMs[d] = t;
            lastAnyMs    = t;
            lastDir      = (int8_t)d;
            return true;
        }

        bool checkMenuDisplayToExitInterrupt(int menu) {
            #ifdef HAS_POCSAG
                if (menu == 7) return true;     // 7.POCSAG: wejscie zapisuje NVS i stroi radio - poza przerwaniem
            #endif
            #ifdef HAS_VOICE
                if (menu == 8) return true;     // 8.VOICE: wejscie poza przerwaniem
            #endif
            #ifdef HAS_SPECTRUM
                if (menu == 9) return true;     // 9.WIDMO: radio w FSK - poza przerwaniem
            #endif
            if (menu == 10 || menu == 120  || (menu >= 130 && menu <= 133) || menu == 200 || menu == 210 || menu == 1300 || menu == 1310 || (menu >= 2210 && menu <= 2212) || (menu >= 2220 && menu <= 2223) || (menu >= 2230 && menu <= 2234) || menu == 51 || (menu >= 50100 && menu <= 50101) || (menu >= 50110 && menu <= 50111) || menu == 9001) {
                return true;    // read / delete/ callsignIndex / loraIndex / brightness x 3 / readW / readW / delete / enter WiFiAP
            } else {
                return false;
            }
        }

        // Przerwanie kulki tylko wpisuje kierunek do kolejki. CA2RXU wykonywal akcje menu w przerwaniu
        // (wlaczanie ekranu, rysowanie, SPIFFS) - na wspolnej szynie SPI z LoRa i ekranem to zawieszalo
        // i gubilo ruchy. Teraz wszystko dzieje sie w petli glownej.
        volatile uint8_t    dirQ[16];
        volatile uint8_t    dirHead             = 0;
        volatile uint8_t    dirTail             = 0;

        void IRAM_ATTR pushDir(uint8_t d) {
            joyIsrCount = joyIsrCount + 1;
            if (++edgeCnt[d] < EDGES_PER_STEP) return;  // lagodniej: polowa impulsow czujnika nie daje kroku
            for (uint8_t k = 0; k < 4; k++) edgeCnt[k] = 0;
            if (!acceptDir(d)) return;
            uint8_t next = (dirHead + 1) & 15;
            if (next == dirTail) return;
            dirQ[dirHead] = d;
            dirHead = next;
        }

        void joystickHandler(DirectionFunc directionFunc) {
            if (menuDisplay == 9200) {                  // 14.11: INFO ekranu glownego - kulka zamyka
                menuDisplay = 0;
                refreshDisplayTime = 0;
                return;
            }
            if (menuDisplay == 0) {                     // ekran glowny: kulka w prawo = menu (jak ENTER)
                if (directionFunc == BUTTON_Utils::longPress1) {
                    menuDisplay = 1;
                    refreshDisplayTime = 0;
                }
                return;
            }
            directionFunc();
            refreshDisplayTime = 0;
        }

        bool pocsagJoystick(char key) {                 // POCSAG / VOICE / WIDMO: kierunek do ich kolejki
            #ifdef HAS_GAME
                if (GAME_Utils::isActive()) {           // 20.11: gra (juz w petli glownej - od razu)
                    GAME_Utils::joystick(key);
                    return true;
                }
            #endif
            #ifdef HAS_RADIO70
                if (RADIO70_Utils::isActive()) {        // 17.11: Radio70 - kolejka, obsluga w petli
                    RADIO70_Utils::joystick(key);
                    return true;
                }
            #endif
            #ifdef HAS_SSTV
                if (SSTV_Utils::isActive()) {           // 18.11: SSTV - kolejka, obsluga w petli
                    SSTV_Utils::joystick(key);
                    return true;
                }
            #endif
            #ifdef HAS_SPECTRUM
                if (SPECTRUM_Utils::isActive()) {
                    SPECTRUM_Utils::joystick(key);
                    return true;
                }
            #endif
            #ifdef HAS_POCSAG
                if (POCSAG_Utils::isActive()) {
                    POCSAG_Utils::joystick(key);
                    return true;
                }
            #endif
            #ifdef HAS_VOICE
                if (VOICE_Utils::screenActive()) {
                    VOICE_Utils::joystick(key);
                    return true;
                }
            #endif
            #ifdef HAS_MAP
                if (MAP_Utils::isActive()) {
                    MAP_Utils::joystick(key);
                    return true;
                }
            #endif
            #ifdef HAS_GPSINFO
                if (GPSINFO_Utils::isActive()) {
                    GPSINFO_Utils::joystick(key);
                    return true;
                }
            #endif
            #ifdef HAS_WIFIBT
                if (WIFIBT_Utils::isActive()) {
                    WIFIBT_Utils::joystick(key);
                    return true;
                }
            #endif
            return false;
        }

        void direction(uint8_t d) {                 // jeden ruch kulki: 0 gora, 1 dol, 2 lewo, 3 prawo (14.11: tez dotyk)
            static const char KEYS[4] = {(char)181, (char)182, (char)180, (char)183};
            if (d > 3) return;
            if (KEYBOARD_Utils::lockBlocks()) return;  // 15.11: blokada klawiatury (kulka i przeciagniecia tez)
            if (pocsagJoystick(KEYS[d])) return;
            switch (d) {
                case 0:  joystickHandler(KEYBOARD_Utils::upArrow); break;
                case 1:  joystickHandler(KEYBOARD_Utils::downArrow); break;
                case 2:  joystickHandler(KEYBOARD_Utils::leftArrow); break;
                default: joystickHandler(BUTTON_Utils::longPress1); break;
            }
        }

        void loop() {
            while (dirTail != dirHead) {
                uint8_t d = dirQ[dirTail];
                dirTail = (dirTail + 1) & 15;
                direction(d);
            }
        }

        #ifdef DEV_DIAG
            void diagDir(uint8_t d) {
                if (d > 3) return;
                uint8_t next = (dirHead + 1) & 15;
                if (next == dirTail) return;
                dirQ[dirHead] = d;
                dirHead = next;
            }
        #endif

        void IRAM_ATTR joystickUp() { pushDir(0); }
        void IRAM_ATTR joystickDown() { pushDir(1); }
        void IRAM_ATTR joystickLeft() { pushDir(2); }
        void IRAM_ATTR joystickRight() { pushDir(3); }

        void setup() {
            if (!Config.simplifiedTrackerMode) {
                pinMode(JOYSTICK_CENTER, INPUT_PULLUP);
                pinMode(JOYSTICK_UP, INPUT_PULLUP);
                pinMode(JOYSTICK_DOWN, INPUT_PULLUP);
                pinMode(JOYSTICK_LEFT, INPUT_PULLUP);
                pinMode(JOYSTICK_RIGHT, INPUT_PULLUP);

                attachInterrupt(digitalPinToInterrupt(JOYSTICK_UP), joystickUp, CHANGE);
                attachInterrupt(digitalPinToInterrupt(JOYSTICK_DOWN), joystickDown, CHANGE);
                attachInterrupt(digitalPinToInterrupt(JOYSTICK_LEFT), joystickLeft, CHANGE);
                attachInterrupt(digitalPinToInterrupt(JOYSTICK_RIGHT), joystickRight, CHANGE);
            }
        }
    }

#endif