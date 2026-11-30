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

#include "board_pinout.h"
#ifdef HAS_GPSINFO
    #include "gpsinfo_utils.h"
#endif
#ifdef HAS_WIFIBT
    #include "wifibt_utils.h"           // 15.11: Dodatki -> Analizator WiFi / BT
#endif
#include <OneButton.h>
#include "joystick_utils.h"          // 29.11: Kulka "tylko pisanie"
#include "keyboard_utils.h"
#include "configuration.h"
#include "board_pinout.h"
#include "button_utils.h"
#include "power_utils.h"
#include "display.h"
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
#ifdef HAS_APRS2
    #include "aprs2_utils.h"
#endif
#ifdef HAS_SSTV
    #include "sstv_utils.h"
#endif
#ifdef HAS_MAP
    #include "map_utils.h"
#endif

#ifdef BUTTON_PIN

    extern Configuration    Config;
    extern int              menuDisplay;
    extern uint32_t         displayTime;
    extern uint32_t         refreshDisplayTime;
    extern uint32_t         menuTime;

    namespace BUTTON_Utils {

        OneButton userButton = OneButton(BUTTON_PIN, true, true);
        bool      physTick   = false;           // 29.11: wywolanie z fizycznego przycisku kulki (nie ze strony WWW)

        bool physOff(bool ptt = false) {        // 29.11: Konfiguracja -> Kulka "tylko pisanie" - klik poza pisaniem nic
            #ifdef HAS_VOICE
                if (ptt && VOICE_Utils::screenActive()) return false;  // uzytkownik: wyjatek - przytrzymanie w GLOSIE nagrywa
            #endif
            #ifdef HAS_JOYSTICK
                if (physTick && JOYSTICK_Utils::physBlocked()) {
                    JOYSTICK_Utils::noteBlocked();
                    return true;
                }
            #endif
            return false;
        }

        #ifdef RPC_Electronics_1W_LoRa_GPS
            OneButton userButton2 = OneButton(BUTTON2_PIN, true, true);
            OneButton userButton3 = OneButton(BUTTON3_PIN, true, true);
            OneButton userButton4 = OneButton(BUTTON4_PIN, true, true);
        #endif

        void singlePress1() {
            if (physOff()) return;
            if (KEYBOARD_Utils::lockBlocks()) return;  // 15.11: blokada klawiatury
            menuTime = millis();
            #ifdef HAS_RADIO70
                if (RADIO70_Utils::isActive()) {        // 17.11: klik kulki w Radio70 = ENTER (pamieci / wybor)
                    RADIO70_Utils::processKey(13);
                    return;
                }
            #endif
            #ifdef HAS_APRS2
                if (APRS2_Utils::isActive()) return;    // 21.11: APRS 2m - klik kulki nic
            #endif
            #ifdef HAS_SSTV
                if (SSTV_Utils::isActive()) return;     // 18.11: SSTV - klik kulki nic (nie nadaje przypadkiem)
            #endif
            #ifdef HAS_SPECTRUM
                if (SPECTRUM_Utils::isActive()) {
                    SPECTRUM_Utils::buttonClick();
                    return;
                }
            #endif
            #ifdef HAS_POCSAG
                if (POCSAG_Utils::isActive()) {
                    POCSAG_Utils::buttonSingle();
                    return;
                }
            #endif
            #ifdef HAS_VOICE
                if (VOICE_Utils::screenActive()) {
                    VOICE_Utils::buttonClick();
                    return;
                }
            #endif
            #ifdef HAS_MAP
                if (MAP_Utils::isActive()) {
                    MAP_Utils::buttonClick();
                    return;
                }
            #endif
            #ifdef HAS_GPSINFO
                if (GPSINFO_Utils::isActive()) return;          // Informacje GPS: klik nic nie robi
            #endif
            #ifdef HAS_WIFIBT
                if (WIFIBT_Utils::isActive()) {
                    WIFIBT_Utils::buttonClick();                // analizator: klik = w dol
                    return;
                }
            #endif
            KEYBOARD_Utils::downArrow();
        }
        #ifdef RPC_Electronics_1W_LoRa_GPS
            void singlePress2() {
                menuTime = millis();
                KEYBOARD_Utils::upArrow();
            }
            void singlePress3() {
                menuTime = millis();
                KEYBOARD_Utils::rightArrow();
            }
            void singlePress4() {
                menuTime = millis();
                KEYBOARD_Utils::leftArrow();
            }
        #endif

        void longPress1() {
            if (physOff(true)) return;
            if (KEYBOARD_Utils::lockBlocks()) return;  // 15.11: blokada klawiatury
            menuTime = millis();
            #ifdef HAS_RADIO70
                if (RADIO70_Utils::isActive()) return;
            #endif
            #ifdef HAS_APRS2
                if (APRS2_Utils::isActive()) return;    // 21.11: APRS 2m - klik kulki nic
            #endif
            #ifdef HAS_SSTV
                if (SSTV_Utils::isActive()) return;
            #endif
            #ifdef HAS_SPECTRUM
                if (SPECTRUM_Utils::isActive()) {
                    SPECTRUM_Utils::buttonLong();
                    return;
                }
            #endif
            #ifdef HAS_POCSAG
                if (POCSAG_Utils::isActive()) {
                    POCSAG_Utils::buttonLong();
                    return;
                }
            #endif
            #ifdef HAS_VOICE
                if (VOICE_Utils::screenActive()) {
                    VOICE_Utils::buttonLongStart();     // przytrzymanie kulki = PTT
                    return;
                }
            #endif
            #ifdef HAS_MAP
                if (MAP_Utils::isActive()) {
                    MAP_Utils::buttonLong();
                    return;
                }
            #endif
            #ifdef HAS_GPSINFO
                if (GPSINFO_Utils::isActive()) return;          // przytrzymanie: nic
            #endif
            #ifdef HAS_WIFIBT
                if (WIFIBT_Utils::isActive()) {
                    WIFIBT_Utils::buttonLong();                 // analizator: przytrzymanie = ENTER
                    return;
                }
            #endif
            KEYBOARD_Utils::rightArrow();
        }

        void doublePress1() {
            if (physOff()) return;
            if (KEYBOARD_Utils::lockBlocks()) return;  // 15.11: blokada klawiatury (bez budzenia ekranu)
            #ifdef HAS_RADIO70
                if (RADIO70_Utils::isActive()) return;  // 17.11: bez komend do ekranu (szyna SPI u radia)
            #endif
            #ifdef HAS_APRS2
                if (APRS2_Utils::isActive()) return;    // 21.11: APRS 2m - klik kulki nic
            #endif
            #ifdef HAS_SSTV
                if (SSTV_Utils::isActive()) return;
            #endif
            displayToggle(true);
            menuTime = millis();
            refreshDisplayTime = 0;
            #ifdef HAS_SPECTRUM
                if (SPECTRUM_Utils::isActive()) {
                    SPECTRUM_Utils::buttonDouble();
                    return;
                }
            #endif
            #ifdef HAS_POCSAG
                if (POCSAG_Utils::isActive()) {
                    POCSAG_Utils::buttonDouble();
                    return;
                }
            #endif
            #ifdef HAS_VOICE
                if (VOICE_Utils::screenActive()) {
                    VOICE_Utils::buttonDouble();
                    return;
                }
            #endif
            #ifdef HAS_MAP
                if (MAP_Utils::isActive()) {
                    MAP_Utils::buttonLong();            // 2x kulka = wyjscie z mapy
                    return;
                }
            #endif
            #ifdef HAS_GPSINFO
                if (GPSINFO_Utils::isActive()) {
                    GPSINFO_Utils::exit();              // 2x kulka = powrot
                    return;
                }
            #endif
            #ifdef HAS_WIFIBT
                if (WIFIBT_Utils::isActive()) {
                    WIFIBT_Utils::buttonDouble();       // 2x kulka = wstecz
                    return;
                }
            #endif
            if (menuDisplay == 0) {
                menuDisplay = 1;
            } else if (menuDisplay > 0) {
                menuDisplay = 0;
                displayTime = millis();
            }
        }

        void multiPress1() {
            if (physOff()) return;
            #ifdef HAS_WIFIBT
                if (WIFIBT_Utils::isActive()) return;           // 15.11: 3x kulka w analizatorze = nic (bez menu KONFIG)
            #endif
            #ifdef HAS_RADIO70
                if (RADIO70_Utils::isActive()) return;
            #endif
            #ifdef HAS_APRS2
                if (APRS2_Utils::isActive()) return;    // 21.11: APRS 2m - klik kulki nic
            #endif
            #ifdef HAS_SSTV
                if (SSTV_Utils::isActive()) return;
            #endif
            displayToggle(true);
            menuTime = millis();
            #ifdef HAS_POCSAG
                if (POCSAG_Utils::isActive()) return;
            #endif
            menuDisplay = 9000;
        }

        #ifdef HAS_WEBAPP
            void webClick(uint8_t n) {          // 22.11 strona WWW: 1 klik, 2 podwojny, 3 potrojny, 4 dlugi
                if (n == 2) doublePress1();
                else if (n == 3) multiPress1();
                else if (n == 4) {
                    #ifdef HAS_VOICE
                        if (VOICE_Utils::screenActive()) return;    // dlugi = nadawanie glosu do puszczenia - nie ze strony
                    #endif
                    longPress1();
                } else singlePress1();
            }
        #endif

        void loop() {
            if (!Config.simplifiedTrackerMode) {
                physTick = true;                // 29.11: callbacki z tego tick() = fizyczna kulka
                userButton.tick();
                physTick = false;
                #ifdef RPC_Electronics_1W_LoRa_GPS
                    userButton2.tick();
                    userButton3.tick();
                    userButton4.tick();
                #endif
            }
        }

        void setup() {
            if (!Config.simplifiedTrackerMode) {
                userButton.setClickTicks(250);          // bylo 400 ms czekania na drugi klik: klik kulki za wolny
                userButton.setPressTicks(600);
                userButton.attachClick(singlePress1);
                userButton.attachLongPressStart(longPress1);
                #ifdef HAS_VOICE
                    userButton.attachLongPressStop(VOICE_Utils::buttonLongStop);   // puszczenie kulki = wyslij glos
                #endif
                userButton.attachDoubleClick(doublePress1);
                userButton.attachMultiClick(multiPress1);
                #ifdef RPC_Electronics_1W_LoRa_GPS
                    userButton2.attachClick(singlePress2);
                    userButton3.attachClick(singlePress3);
                    userButton4.attachClick(singlePress4);
                #endif
            }
        }

    }

#endif