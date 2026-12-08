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

#include "fs_check.h"                     // 23.11: zapis pliku z kontrola rozmiaru (SPIFFS ucina koncowke)
#include "tocall.h"                 // 08.12: TOCALL APZTKN (T-Deck)
#include <WiFi.h>                   // 21.11: WiFi.getMode() - analizator nie wchodzi, gdy Satelity pobieraja TLE
#include <APRSPacketLib.h>
#include <vector>
#include <TinyGPS++.h>
#include <logger.h>
#include <Wire.h>
#include <SPIFFS.h>
#include "keyboard_utils.h"
#include "webapp_utils.h"            // 22.11: strona WWW w tle (naglowek sam sprawdza HAS_WEBAPP)
#include "winlink_utils.h"
#include "station_utils.h"
#include "configuration.h"
#include "board_pinout.h"
#include "power_utils.h"
#include "sleep_utils.h"
#include "menu_utils.h"
#include "msg_utils.h"
#include "lora_utils.h"
#include "joystick_utils.h"             // 29.11: Konfiguracja -> Kulka (zawsze / tylko pisanie)
#include "notification_utils.h"
#include "display.h"
#include "utils.h"
#ifdef HAS_GAME
    #include "game_utils.h"                 // 20.11: Dodatki -> Wyscigi
#endif
#ifdef HAS_STNC
    #include "stnc_utils.h"                 // 23.11: modem STNC
#endif
#ifdef HAS_NPR
    #include "npr_utils.h"                  // 24.11: NPR
#endif
#ifdef HAS_MESH
    #include "mesh_utils.h"                 // 20.11: Dodatki -> Mesh (Meshtastic + MeshCore)
#endif
#ifdef HAS_SAT
    #include "sat_utils.h"                  // 21.11: Dodatki -> Satelity
#endif
#ifdef HAS_GPSINFO
    #include "gpsinfo_utils.h"
#endif
#ifdef HAS_WIFIBT
    #include "wifibt_utils.h"
#ifdef HAS_APRS2
    #include "aprs2_utils.h"
#endif
#endif
#if defined(HAS_GPSINFO) && defined(HAS_WIFIBT) && defined(HAS_ISM) && defined(APPS_IN_EXTRAS) && defined(HAS_RADIO70) && defined(HAS_SSTV) && defined(HAS_GAME) && defined(HAS_MESH) && defined(HAS_SAT)
    #if defined(HAS_APRS2) && defined(HAS_RADIO2M)
    #define EXTRAS_LAST 79                      // 21.11: + Radio 2m (79)
    #elif defined(HAS_APRS2)
    #define EXTRAS_LAST 78                      // 21.11: + APRS 2m (78)
    #else
    #define EXTRAS_LAST 77                      // 21.11: + Satelity (77)
    #endif
#elif defined(HAS_GPSINFO) && defined(HAS_WIFIBT) && defined(HAS_ISM) && defined(APPS_IN_EXTRAS) && defined(HAS_RADIO70) && defined(HAS_SSTV) && defined(HAS_GAME) && defined(HAS_MESH)
    #define EXTRAS_LAST 76                      // 20.11: + Mesh (76)
#elif defined(HAS_GPSINFO) && defined(HAS_WIFIBT) && defined(HAS_ISM) && defined(APPS_IN_EXTRAS) && defined(HAS_RADIO70) && defined(HAS_SSTV) && defined(HAS_GAME)
    #define EXTRAS_LAST 75                      // 20.11: + Wyscigi (75)
#elif defined(HAS_GPSINFO) && defined(HAS_WIFIBT) && defined(HAS_ISM) && defined(APPS_IN_EXTRAS) && defined(HAS_RADIO70) && defined(HAS_SSTV)
    #define EXTRAS_LAST 74                      // 18.11: + Radio70 (73), SSTV (74)
#elif defined(HAS_GPSINFO) && defined(HAS_WIFIBT) && defined(HAS_ISM) && defined(APPS_IN_EXTRAS) && defined(HAS_RADIO70)
    #define EXTRAS_LAST 73                      // 18.11: + Radio70 (73) - z menu glownego do Dodatkow
#elif defined(HAS_GPSINFO) && defined(HAS_WIFIBT) && defined(HAS_ISM) && defined(APPS_IN_EXTRAS)
    #define EXTRAS_LAST 72                      // 15.11: + Dekoder ISM (68), MAPA (69), POCSAG (70), GLOS (71), WIDMO (72)
#elif defined(HAS_GPSINFO) && defined(HAS_WIFIBT)
    #define EXTRAS_LAST 67                      // Dodatki: + Informacje GPS + Analizator WiFi + Analizator BT
#elif defined(HAS_GPSINFO)
    #define EXTRAS_LAST 65                      // Dodatki: + Informacje GPS
#else
    #define EXTRAS_LAST 64
#endif
#if defined(TTGO_T_DECK_PLUS) || defined(TTGO_T_DECK_GPS)
    #define MSG_LAST 14                         // 20.11: Wiadomosci -> Oznacz przeczytane (piata pozycja, T-Deck)
#else
    #define MSG_LAST 13
#endif
#ifdef HAS_TOUCHSCREEN                          // po board_pinout.h (tam HAS_TOUCHSCREEN)
    #include "touch_utils.h"
    #define CFG_OWN  29                         // 14.11: Konfiguracja -> Moje ramki (echo przez digi)
    #define CFG_LAST 29                         // 14.11: Konfiguracja + Dotyk + Moje ramki
    #define CFG_TIME 2900                       // 15.11: Konfiguracja -> Czas (11. pozycja, za 29; 30 = menu 3);
                                                // podmenu 29000 = UTC, 29001 = PL
    #ifdef HAS_WEBAPP
        #define CFG_WWW 2901                    // 22.11 (uzytkownik): Konfiguracja -> WiFi / strona WWW (12. pozycja)
        #define CFG_MOC 2902                    // 29.11 (uzytkownik): Konfiguracja -> Moc LoRa (13. pozycja);
                                                // podmenu 29020..29024 = LoRa_Utils::MOC_POZIOMY
        #define CFG_KUL 2903                    // 29.11 (uzytkownik): Konfiguracja -> Kulka (14. pozycja);
                                                // podmenu 29030 = zawsze, 29031 = tylko pisanie
    #endif
#else
    #define CFG_LAST 27
#endif
#ifdef HAS_TCA8418_KEYBOARD
    #include "tdeckpro_keyboard.h"
#endif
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
#if defined(APPS_IN_EXTRAS) && defined(RADIO70_IN_MAIN)
    #define MAIN_MENU_LAST  7       // 17.11: + 7.Radio70 (18.11: Radio70 w Dodatkach, menu glowne znow 1-6)
#elif defined(APPS_IN_EXTRAS)
    #define MAIN_MENU_LAST  6       // 15.11: menu glowne jak CA2RXU, aplikacje w Dodatkach
#elif defined(HAS_POCSAG) && defined(HAS_VOICE) && defined(HAS_SPECTRUM)
    #define MAIN_MENU_LAST  9       // 7.POCSAG, 8.VOICE, 9.WIDMO
#elif defined(HAS_POCSAG) && defined(HAS_VOICE)
    #define MAIN_MENU_LAST  8       // 7.POCSAG, 8.VOICE
#elif defined(HAS_POCSAG)
    #define MAIN_MENU_LAST  7       // 7.POCSAG
#else
    #define MAIN_MENU_LAST  6
#endif
#if defined(HAS_MAP) && !defined(APPS_IN_EXTRAS)
    #define MENU_MAPA       19      // 0.MAPA w menu glownym: po ostatniej pozycji, klawisz 0 (10-13 zajete przez 1.Messages)
#endif


extern Configuration    Config;
extern Beacon           *currentBeacon;
extern TinyGPSPlus      gps;
extern logging::Logger  logger;
extern bool             sendUpdate;
extern int              menuDisplay;
extern uint32_t         menuTime;
extern uint32_t         popupUntilMs;
extern uint8_t          wwwNoteKind;            // 23.11: okienko stanu WiFi (menu_utils)
extern uint32_t         wwwNoteDoneMs;
extern uint8_t          myBeaconsIndex;
extern int              myBeaconsSize;
extern uint8_t          loraIndex;
extern bool             displayState;
extern uint32_t         displayTime;
extern bool             displayEcoMode;
extern uint8_t          screenBrightness;
extern bool             statusUpdate;
extern uint32_t         statusTime;
extern int              messagesIterator;
extern std::vector<String> loadedAPRSMessages;      // 17.11: O = odpowiedz (msg_utils)
extern bool             messageLed;
extern String           messageCallsign;
extern String           messageText;
extern bool             sendStandingUpdate;
extern bool             flashlight;
extern bool             digipeaterActive;
extern bool             sosActive;
extern uint8_t          winlinkStatus;
extern String           winlinkMailNumber;
extern String           winlinkAddressee;
extern String           winlinkSubject;
extern String           winlinkBody;
extern String           winlinkAlias;
extern String           winlinkAliasComplete;
extern bool             winlinkCommentState;
extern bool             gpsIsActive;
extern bool             sendStartTelemetry;
extern uint8_t          keyboardAddress;
extern uint32_t         refreshDisplayTime;     // 0 = przerysuj ekran od razu (bez czekania do sekundowego odswiezenia)
uint32_t                kbdErrCount = 0;        // nieudane odczyty klawiatury (pomiar w petli glownej)

// T-Deck: podswietlenie i tryb surowy klawiatury (ESP32-C3 pod 0x55, firmware LilyGO Keyboard_ESP32C3)
static uint8_t          kbdLightLevel   = 0;        // 0 Off, 1 Low, 2 Mid, 3 Max (/kbdLight.txt, 1. linia)
static uint8_t          kbdTimerIdx     = 4;        // 1/3/5/10 s od ostatniego klawisza, 4 = Always (2. linia)
static uint8_t          kbdLastLevel    = 2;        // jasnosc przywracana przez L (3. linia)
static bool             kbdScreenOn     = true;
static int              kbdLightSent    = -1;       // ostatnio wyslana jasnosc (bez powtarzania po I2C)
static uint32_t         kbdLastKeyMs    = 0;
static uint32_t         kbdManualUntil  = 0;        // K: wlaczone do (0 = brak)
static bool             kbdManualOff    = false;    // drugie K: wylaczone do nastepnego klawisza
static const uint8_t    KBD_LIGHT_DUTY[4] = {0, 40, 120, 255};
static const uint8_t    KBD_TIMER_S[5]  = {1, 3, 5, 10, 0};

extern std::vector<String>  outputMessagesBuffer;

bool        keyboardConnected       = false;
bool        keyDetected             = false;
uint32_t    keyboardTime            = millis();

String      messageCallsign         = "";
String      messageText             = "";

int         messagesIterator        = 0;

bool        showHumanHeading        = false;

static bool     keyLock         = false;        // 15.11: blokada klawiatury (B)
static uint32_t keyLockHintMs   = 0;            // ostatni zablokowany klawisz / ruch (klodka na czerwono)


namespace KEYBOARD_Utils {

    static void applyKeyboardLight();           // podswietlenie klawiatury (definicja przy setup)

    bool keyLocked() {
        return keyLock;
    }

    bool lockHint() {
        return keyLock && keyLockHintMs && millis() - keyLockHintMs < 1500;
    }

    bool lockBlocks() {
        if (!keyLock) return false;
        if (!lockHint()) refreshDisplayTime = 0;    // klodka na czerwono od razu (po 1,5 s znow zolta)
        keyLockHintMs = millis();
        return true;
    }

    bool flashlightKeyOff() {                   // 14.11: latarka z ekranu - pierwszy klawisz / ruch kulki tylko ja gasi
        #ifdef HAS_TOUCHSCREEN
            if (TOUCH_Utils::calibrating()) return true;        // kalibracja dotyku: kulka nie rusza menu pod spodem
        #endif
        #ifdef SCREEN_FLASHLIGHT
            if (flashlight) {
                flashlight = false;
                return true;
            }
        #endif
        return false;
    }

    void upArrow() {
        if (flashlightKeyOff()) return;
        refreshDisplayTime = 0;
        #ifdef MENU_MAPA
            if (menuDisplay == MENU_MAPA) { menuDisplay = MAIN_MENU_LAST; return; }
            if (menuDisplay == 1) { menuDisplay = MENU_MAPA; return; }
        #endif
        #ifdef CFG_KUL                              // 29.11: Kulka = ostatnia pozycja (za Moc LoRa) i jej podmenu
            if (menuDisplay == 20) { menuDisplay = CFG_KUL; return; }
            if (menuDisplay == CFG_KUL) { menuDisplay = CFG_MOC; return; }
            if (menuDisplay == CFG_KUL * 10 || menuDisplay == CFG_KUL * 10 + 1) {
                menuDisplay = menuDisplay == CFG_KUL * 10 ? CFG_KUL * 10 + 1 : CFG_KUL * 10;
                return;
            }
        #endif
        #ifdef CFG_MOC                              // 29.11: Moc LoRa = ostatnia pozycja (za WiFi) i jej podmenu
            if (menuDisplay == 20) { menuDisplay = CFG_MOC; return; }
            if (menuDisplay == CFG_MOC) { menuDisplay = CFG_WWW; return; }
            if (menuDisplay >= CFG_MOC * 10 && menuDisplay < CFG_MOC * 10 + LoRa_Utils::MOC_POZIOMOW) {
                menuDisplay = menuDisplay == CFG_MOC * 10 ? CFG_MOC * 10 + LoRa_Utils::MOC_POZIOMOW - 1 : menuDisplay - 1;
                return;
            }
        #endif
        #ifdef CFG_WWW                              // 22.11: WiFi / strona WWW = ostatnia pozycja (za Czasem)
            if (menuDisplay == 20) { menuDisplay = CFG_WWW; return; }
            if (menuDisplay == CFG_WWW) { menuDisplay = CFG_TIME; return; }
        #endif
        #ifdef CFG_TIME                             // 15.11: Czas = ostatnia pozycja Konfiguracji (za CFG_LAST)
            if (menuDisplay == 20) { menuDisplay = CFG_TIME; return; }
            if (menuDisplay == CFG_TIME) { menuDisplay = CFG_LAST; return; }
            if (menuDisplay == CFG_TIME * 10 || menuDisplay == CFG_TIME * 10 + 1) {
                menuDisplay = menuDisplay == CFG_TIME * 10 ? CFG_TIME * 10 + 1 : CFG_TIME * 10;
                return;
            }
        #endif
        if (menuDisplay >= 1 && menuDisplay <= MAIN_MENU_LAST) {
            menuDisplay--;
            if (menuDisplay < 1) menuDisplay = MAIN_MENU_LAST;
        } else if (menuDisplay >= 10 && menuDisplay <= MSG_LAST) {
            menuDisplay--;
            if (menuDisplay < 10) menuDisplay = MSG_LAST;
        } else if (menuDisplay >= 130 && menuDisplay <= 133) {
            menuDisplay--;
            if (menuDisplay < 130) menuDisplay = 133;
        }

        else if (menuDisplay >= 20 && menuDisplay <= CFG_LAST) {
            menuDisplay--;
            if (menuDisplay < 20) menuDisplay = CFG_LAST;
        } else if (menuDisplay >= 220 && menuDisplay <= 223) {
            menuDisplay--;
            if (menuDisplay < 220) menuDisplay = 223;
        } else if (menuDisplay >= 2210 && menuDisplay <= 2212) {
            menuDisplay--;
            if (menuDisplay < 2210) menuDisplay = 2212;
        } else if (menuDisplay >= 2220 && menuDisplay <= 2223) {
            menuDisplay--;
            if (menuDisplay < 2220) menuDisplay = 2223;
        } else if (menuDisplay >= 2230 && menuDisplay <= 2234) {
            menuDisplay--;
            if (menuDisplay < 2230) menuDisplay = 2234;
        } else if (menuDisplay >= 240 && menuDisplay <= 241) {
            menuDisplay--;
            if (menuDisplay < 240) menuDisplay = 241;
        } else if (menuDisplay >= 280 && menuDisplay <= 281) {      // Dotyk: wl./wyl. / kalibracja
            menuDisplay = menuDisplay == 280 ? 281 : 280;
        } else if (menuDisplay >= 250 && menuDisplay <= 255) {     // Sound
            menuDisplay--;
            if (menuDisplay < 250) menuDisplay = 255;
        } else if (menuDisplay == 50101) {                         // Winlink: przewijanie w gore
            messagesIterator = messagesIterator > 4 ? messagesIterator - 4 : 0;
        }

        else if (menuDisplay >= 30 && menuDisplay <= 33) {
            menuDisplay--;
            if (menuDisplay < 30) menuDisplay = 33;
        }

        else if (menuDisplay >= 40 && menuDisplay <= 41) {
            menuDisplay--;
            if (menuDisplay < 40) menuDisplay = 41;
        }

        else if (menuDisplay >= 50 && menuDisplay <= 53) {
            menuDisplay--;
            if (menuDisplay < 50) menuDisplay = 53;
        } else if (menuDisplay == 5000 || menuDisplay == 5010 || menuDisplay == 5020 || menuDisplay == 5030 || menuDisplay == 5040 || menuDisplay == 5050 || menuDisplay == 5060 || menuDisplay == 5070 || menuDisplay == 5080) {
            menuDisplay = menuDisplay - 10;
            if (menuDisplay < 5000) menuDisplay = 5080;
        } else if (menuDisplay == 50100 || menuDisplay == 50110) {
            menuDisplay = menuDisplay - 10;
            if (menuDisplay < 50100) menuDisplay = 50110;
        } else if (menuDisplay >= 5061 && menuDisplay <= 5063) {
            menuDisplay--;
            if (menuDisplay < 5061) menuDisplay = 5063;
        } else if (menuDisplay >= 5084 && menuDisplay <= 5085) {
            menuDisplay--;
            if (menuDisplay < 5084) menuDisplay = 5085;
        }

        else if (menuDisplay >= 60 && menuDisplay <= EXTRAS_LAST) {
            menuDisplay--;
            if (menuDisplay < 60) menuDisplay = EXTRAS_LAST;
        }

        else if (menuDisplay >= 9000 && menuDisplay <= 9001) {
            menuDisplay--;
            if (menuDisplay < 9000) menuDisplay = 9001;
        }
    }

    void downArrow() {
        if (flashlightKeyOff()) return;
        if (menuDisplay == 9200 || menuDisplay == 9201) {   // INFO ekranu glownego: klik kulki zamyka
            menuDisplay = 0;
            return;
        }
        refreshDisplayTime = 0;
        #ifdef CFG_KUL                              // 29.11: za Moc LoRa Kulka, potem od poczatku; podmenu
            if (menuDisplay == CFG_MOC) { menuDisplay = CFG_KUL; return; }
            if (menuDisplay == CFG_KUL) { menuDisplay = 20; return; }
            if (menuDisplay == CFG_KUL * 10 || menuDisplay == CFG_KUL * 10 + 1) {
                menuDisplay = menuDisplay == CFG_KUL * 10 ? CFG_KUL * 10 + 1 : CFG_KUL * 10;
                return;
            }
        #endif
        #ifdef CFG_MOC                              // 29.11: za WiFi Moc LoRa, potem od poczatku; podmenu poziomow
            if (menuDisplay == CFG_WWW) { menuDisplay = CFG_MOC; return; }
            if (menuDisplay == CFG_MOC) { menuDisplay = 20; return; }
            if (menuDisplay >= CFG_MOC * 10 && menuDisplay < CFG_MOC * 10 + LoRa_Utils::MOC_POZIOMOW) {
                menuDisplay = menuDisplay == CFG_MOC * 10 + LoRa_Utils::MOC_POZIOMOW - 1 ? CFG_MOC * 10 : menuDisplay + 1;
                return;
            }
        #endif
        #ifdef CFG_WWW                              // 22.11: za Czasem WiFi / strona WWW, potem od poczatku
            if (menuDisplay == CFG_TIME) { menuDisplay = CFG_WWW; return; }
            if (menuDisplay == CFG_WWW) { menuDisplay = 20; return; }
        #endif
        #ifdef CFG_TIME                             // 15.11: Konfiguracja -> Czas (za CFG_LAST) i jej podmenu
            if (menuDisplay == CFG_LAST) { menuDisplay = CFG_TIME; return; }
            if (menuDisplay == CFG_TIME) { menuDisplay = 20; return; }
            if (menuDisplay == CFG_TIME * 10 || menuDisplay == CFG_TIME * 10 + 1) {
                menuDisplay = menuDisplay == CFG_TIME * 10 ? CFG_TIME * 10 + 1 : CFG_TIME * 10;
                return;
            }
        #endif
        if (menuDisplay == 0) {
            if (displayState) {
                sendUpdate = true;
                if (!gpsIsActive) SLEEP_Utils::gpsWakeUp();
            } else {
                displayToggle(true);
                displayTime = millis();
                displayState = true;
            }
        }
        #ifdef MENU_MAPA
            if (menuDisplay == MENU_MAPA) { menuDisplay = 1; return; }
            if (menuDisplay == MAIN_MENU_LAST) { menuDisplay = MENU_MAPA; return; }
        #endif
        if (menuDisplay >= 1 && menuDisplay <= MAIN_MENU_LAST) {
            menuDisplay++;
            if (menuDisplay > MAIN_MENU_LAST) menuDisplay = 1;
        }
        else if (menuDisplay >= 10 && menuDisplay <= MSG_LAST) {
            menuDisplay++;
            if (menuDisplay > MSG_LAST) menuDisplay = 10;
        } else if (menuDisplay >= 130 && menuDisplay <= 133) {
            menuDisplay++;
            if (menuDisplay > 133) menuDisplay = 130;
        } else if (menuDisplay == 100) {
            messagesIterator++;
            if (messagesIterator == MSG_Utils::getNumAPRSMessages()) {
                menuDisplay = 10;
                messagesIterator = 0;
                if (Config.notification.ledMessage) messageLed = false;
            } else {
                menuDisplay = 100;
            }
        } else if (menuDisplay == 110) {
            menuDisplay = 11;
        }

        else if (menuDisplay >= 20 && menuDisplay <= CFG_LAST) {
        menuDisplay++;
        if (menuDisplay > CFG_LAST) menuDisplay = 20;
        } else if (menuDisplay >= 220 && menuDisplay <= 223) {
            menuDisplay++;
            if (menuDisplay > 223) menuDisplay = 220;
        } else if (menuDisplay >= 2210 && menuDisplay <= 2212) {
            menuDisplay++;
            if (menuDisplay > 2212) menuDisplay = 2210;
        } else if (menuDisplay >= 2220 && menuDisplay <= 2223) {
            menuDisplay++;
            if (menuDisplay > 2223) menuDisplay = 2220;
        } else if (menuDisplay >= 2230 && menuDisplay <= 2234) {
            menuDisplay++;
            if (menuDisplay > 2234) menuDisplay = 2230;
        } else if (menuDisplay >= 240 && menuDisplay <= 241) {
            menuDisplay++;
            if (menuDisplay > 241) menuDisplay = 240;
        } else if (menuDisplay >= 280 && menuDisplay <= 281) {
            menuDisplay = menuDisplay == 280 ? 281 : 280;
        } else if (menuDisplay >= 250 && menuDisplay <= 255) {     // Sound
            menuDisplay++;
            if (menuDisplay > 255) menuDisplay = 250;
        }

        else if (menuDisplay >= 30 && menuDisplay <= 33) {
            menuDisplay++;
            if (menuDisplay > 33) menuDisplay = 30;
        }

        else if (menuDisplay >= 40 && menuDisplay <= 41) {
            menuDisplay++;
            if (menuDisplay > 41) menuDisplay = 40;
        }

        else if (menuDisplay >= 50 && menuDisplay <= 53) {
        menuDisplay++;
        if (menuDisplay > 53) menuDisplay = 50;
        } else if (menuDisplay == 5000 || menuDisplay == 5010 || menuDisplay == 5020 || menuDisplay == 5030 || menuDisplay == 5040 || menuDisplay == 5050 || menuDisplay == 5060 || menuDisplay == 5070 || menuDisplay == 5080) {
            menuDisplay = menuDisplay + 10;
            if (menuDisplay > 5080) menuDisplay = 5000;
        } else if (menuDisplay == 50100 || menuDisplay == 50110) {
            menuDisplay = menuDisplay + 10;
            if (menuDisplay > 50110) menuDisplay = 50100;
        } else if (menuDisplay == 50101) {          // czytnik: 4 wiersze dalej, za koncem wyjscie
            messagesIterator += 4;
            if (messagesIterator >= MENU_Utils::wlnkRowCount()) {
                if (winlinkStatus == 0) {
                    menuDisplay = 51;
                } else {
                    menuDisplay = 50100;
                }
                messagesIterator = 0;
                if (Config.notification.ledMessage) messageLed = false;
            } else {
                menuDisplay = 50101;
            }
        } else if (menuDisplay >= 5061 && menuDisplay <= 5063) {
            menuDisplay++;
            if (menuDisplay > 5063) menuDisplay = 5061;
        } else if (menuDisplay >= 5084 && menuDisplay <= 5085) {
            menuDisplay++;
            if (menuDisplay > 5085) menuDisplay = 5084;
        }

        else if (menuDisplay >= 60 && menuDisplay <= EXTRAS_LAST) {
            menuDisplay++;
            if (menuDisplay > EXTRAS_LAST) menuDisplay = 60;
        }

        else if (menuDisplay >= 9000 && menuDisplay <= 9001) {
            menuDisplay++;
            if (menuDisplay > 9001) menuDisplay = 9000;
        }
    }

    void leftArrow() {
        if (flashlightKeyOff()) return;
        refreshDisplayTime = 0;
        #ifdef MENU_MAPA
            if (menuDisplay == MENU_MAPA) { menuDisplay = 0; return; }
        #endif
        if (menuDisplay == 2400) {                  // status: wpisywanie przerwane
            messageText = "";
            menuDisplay = 240;
            return;
        }
        #ifdef CFG_KUL
            if (menuDisplay == CFG_KUL) { menuDisplay = 2; return; }                // 29.11: z pozycji Kulka do menu
            if (menuDisplay == CFG_KUL * 10 || menuDisplay == CFG_KUL * 10 + 1) { menuDisplay = CFG_KUL; return; }
        #endif
        #ifdef CFG_MOC
            if (menuDisplay == CFG_MOC) { menuDisplay = 2; return; }                // 29.11: z pozycji Moc LoRa do menu
            if (menuDisplay >= CFG_MOC * 10 && menuDisplay < CFG_MOC * 10 + LoRa_Utils::MOC_POZIOMOW) { menuDisplay = CFG_MOC; return; }
        #endif
        #ifdef CFG_WWW
            if (menuDisplay == CFG_WWW) { menuDisplay = 2; return; }                // 22.11: z pozycji WiFi do menu
        #endif
        #ifdef CFG_TIME
            if (menuDisplay == CFG_TIME) { menuDisplay = 2; return; }               // 15.11: z pozycji Czas do menu
            if (menuDisplay == CFG_TIME * 10 || menuDisplay == CFG_TIME * 10 + 1) { menuDisplay = CFG_TIME; return; }
        #endif
        if (menuDisplay >= 1 && menuDisplay <= MAIN_MENU_LAST) {
            menuDisplay = 0;
        } else if (menuDisplay == 100) {
            messagesIterator = 0;
            menuDisplay = 10;
        } else if (menuDisplay == 110) {
            messageCallsign = "";
            menuDisplay = 11;
        } else if (menuDisplay == 111) {
            messageText = "";
            menuDisplay = 110;
        } else if (menuDisplay == 1300 ||  menuDisplay == 1310) {
            messageText = "";
            menuDisplay = menuDisplay/10;
        } else if ((menuDisplay>=10 && menuDisplay<=MSG_LAST) || (menuDisplay>=20 && menuDisplay<=29) || (menuDisplay == 120) || (menuDisplay>=130 && menuDisplay<=133) || (menuDisplay>=50 && menuDisplay<=53) || (menuDisplay>=200 && menuDisplay<=290) || (menuDisplay>=2210 && menuDisplay<=2212) || (menuDisplay>=2220 && menuDisplay<=2223) || (menuDisplay>=2230 && menuDisplay<=2234) || (menuDisplay>=60 && menuDisplay<=EXTRAS_LAST) || (menuDisplay>=30 && menuDisplay<=33) || (menuDisplay>=40 && menuDisplay<=41) || (menuDisplay>=400 && menuDisplay<=410)) {
            menuDisplay = int(menuDisplay/10);
        } else if (menuDisplay == 5000 || menuDisplay == 5010 || menuDisplay == 5020 || menuDisplay == 5030 || menuDisplay == 5040 || menuDisplay == 5050 || menuDisplay == 5060 || menuDisplay == 5070 || menuDisplay == 5080) {
            menuDisplay = 5;
        } else if (menuDisplay == 5021 || menuDisplay == 5041 || menuDisplay == 5051) {
            winlinkMailNumber = "_?";
            menuDisplay--;
        } else if (menuDisplay >= 5061 && menuDisplay <= 5063) {
            menuDisplay = 5060;
        } else if (menuDisplay == 50100 || menuDisplay == 50110) {
            menuDisplay = 5010;
        } else if (menuDisplay == 50101) {
            messagesIterator = 0;
            if (winlinkStatus == 0) {
                menuDisplay = 51;
            } else {
                menuDisplay = 50100;
            }
        } else if (menuDisplay == 50111) {
            if (winlinkStatus == 0) {
                menuDisplay = 52;
            } else {
                menuDisplay = 50110;
            }
        } else if (menuDisplay == 630) {
            messageText = "";
            menuDisplay = 63;
        }
    }

    void rightArrow() {
        if (flashlightKeyOff()) return;
        refreshDisplayTime = 0;
        if (menuDisplay == 110) {                   // 14.11: wiadomosc - kulka w prawo po wpisaniu znaku = ENTER (dalej do tresci)
            messageCallsign.trim();
            messageCallsign.toUpperCase();
            if (messageCallsign.length() > 0) menuDisplay = 111;    // pusty znak: przypadkowe toczenie nic nie robi
            return;
        }
        if (menuDisplay == 0 || menuDisplay == 200) {
            if (myBeaconsIndex >= (myBeaconsSize - 1)) {
                myBeaconsIndex = 0;
            } else {
                myBeaconsIndex++;
            }
            displayToggle(true);
            displayTime = millis();
            statusUpdate  = true;
            statusTime = millis();
            winlinkCommentState = false;

            String newCallsign = "-----> ";
            newCallsign += Config.beacons[myBeaconsIndex].callsign;
            String profileLabel = "";
            int labelLength = Config.beacons[myBeaconsIndex].profileLabel.length();
            if (labelLength > 0 ) {
                int extraSpaces = (max(0, (22 - (labelLength + 2)))) / 2;
                for (int i = 0; i < extraSpaces; i++) {
                    profileLabel += " ";
                }
                profileLabel += "(";
                profileLabel += Config.beacons[myBeaconsIndex].profileLabel;
                profileLabel += ")";
            }
            displayShow("   INFO", "", "  ZMIANA ZNAKU!", newCallsign, profileLabel, "", 2000);

            STATION_Utils::saveIndex(0, myBeaconsIndex);
            sendStartTelemetry = true;
            if (menuDisplay == 200) menuDisplay = 20;
        #if defined(HAS_RADIO70) && defined(APPS_IN_EXTRAS) && defined(RADIO70_IN_MAIN)
        } else if (menuDisplay == 7) {              // 17.11: 7.Radio70
            RADIO70_Utils::enter();
        #endif
        #ifdef HAS_POCSAG
        } else if (menuDisplay == 7) {
            POCSAG_Utils::enter();
        #endif
        #ifdef HAS_VOICE
        } else if (menuDisplay == 8) {
            VOICE_Utils::enter();
        #endif
        #ifdef HAS_SPECTRUM
        } else if (menuDisplay == 9) {
            SPECTRUM_Utils::enter();
        #endif
        #ifdef MENU_MAPA
        } else if (menuDisplay == MENU_MAPA) {
            MAP_Utils::enter();
        #endif
        #ifdef CFG_OWN
        } else if (menuDisplay == CFG_OWN) {        // 14.11: Moje ramki WL/WYL (bez podmenu)
            MSG_Utils::setOwnShown(!MSG_Utils::ownShown());
        #endif
        #ifdef CFG_WWW
        } else if (menuDisplay == CFG_WWW) {        // 22.11 (uzytkownik): WiFi / strona WWW wl./wyl. - jak 3x kulka -> KONFIG
            WEBAPP_Utils::menuToggle();             // 23.11: start w tle - bez lagu; okienko stanu na zywo (menu_utils)
            wwwNoteKind   = 1;
            wwwNoteDoneMs = 0;
            displayTime = millis();
        #endif
        #ifdef CFG_MOC
        } else if (menuDisplay == CFG_MOC) {        // 29.11 (uzytkownik): Moc LoRa -> podmenu poziomow, kursor na obecnej
            menuDisplay = CFG_MOC * 10 + LoRa_Utils::mocIndeks(Config.loraTypes[loraIndex].power);
        } else if (menuDisplay >= CFG_MOC * 10 && menuDisplay < CFG_MOC * 10 + LoRa_Utils::MOC_POZIOMOW) {
            const int p = LoRa_Utils::MOC_POZIOMY[menuDisplay - CFG_MOC * 10];
            Config.loraTypes[loraIndex].power = p;  // osobno dla typu LoRa (EU / PL / UK / US) - jak strona konfiguracji
            LoRa_Utils::applyPower(p);              // od razu, bez restartu
            Config.writeFile();
            displayShow(" MOC LORA", "", "  MOC -> " + String(p) + " dBm", 1000);
            #ifdef HAS_JOYSTICK
                menuDisplay = CFG_MOC;
            #endif
        #endif
        #ifdef CFG_KUL
        } else if (menuDisplay == CFG_KUL) {        // 29.11 (uzytkownik): Kulka -> podmenu, kursor na obecnym
            menuDisplay = JOYSTICK_Utils::typingOnly() ? CFG_KUL * 10 + 1 : CFG_KUL * 10;
        } else if (menuDisplay == CFG_KUL * 10 || menuDisplay == CFG_KUL * 10 + 1) {
            const bool on = menuDisplay == CFG_KUL * 10 + 1;
            JOYSTICK_Utils::setTypingOnly(on);      // NVS "kulka" - od razu, bez restartu
            displayShow(" KULKA", "", on ? "  TYLKO PISANIE" : "  ZAWSZE", 1000);
            #ifdef HAS_JOYSTICK
                menuDisplay = CFG_KUL;
            #endif
        #endif
        #ifdef CFG_TIME
        } else if (menuDisplay == CFG_TIME) {       // 15.11: Czas -> podmenu UTC / PL, kursor na obecnym
            menuDisplay = Utils::timePL() ? CFG_TIME * 10 + 1 : CFG_TIME * 10;
        } else if (menuDisplay == CFG_TIME * 10 || menuDisplay == CFG_TIME * 10 + 1) {
            Utils::setTimePL(menuDisplay == CFG_TIME * 10 + 1);     // zapis w NVS "czas"
        #endif
        } else if ((menuDisplay >= 1 && menuDisplay <= 6) || (menuDisplay >= 11 &&menuDisplay <= 13) || (menuDisplay >= 20 && menuDisplay <= CFG_LAST) || (menuDisplay >= 40 && menuDisplay <= 41)) {
            menuDisplay = menuDisplay * 10;
        } else if (menuDisplay == 10) {
            MSG_Utils::loadMessagesFromMemory(0);
            if (MSG_Utils::warnNoAPRSMessages()) {
                #ifdef HAS_JOYSTICK
                    menuDisplay = 11;
                #else
                    menuDisplay = 10;
                #endif
            } else {
                messagesIterator = MSG_Utils::firstUnreadAPRS();   // 20.11: od pierwszej nieprzeczytanej
                if (messagesIterator >= (int)loadedAPRSMessages.size()) messagesIterator = 0;
                menuDisplay = 100;
            }
        #if MSG_LAST == 14
        } else if (menuDisplay == 14) {             // 20.11: Oznacz przeczytane
            const int u = MSG_Utils::getUnreadAPRS();
            MSG_Utils::markAllReadAPRS();
            displayShow("   INFO", "", u > 0 ? "OZNACZONE PRZECZYT." : "BRAK NOWYCH WIAD.", 1500);
            if (Config.notification.ledMessage) messageLed = false;
        #endif
        } else if (menuDisplay == 120) {
            MSG_Utils::deleteFile(0);
            displayShow("   INFO", "", "WIADOMOSCI USUNIETE!", 2000);
            MSG_Utils::loadNumMessages();
            menuDisplay = 12;
        } else if (menuDisplay == 130 || menuDisplay == 131) {
            if (keyDetected) {
                menuDisplay *= 10;
            } else {
                displayShow(" APRS Thu.", "Wysylam:", "Happy #APRSThursday", "from LoRa Tracker 73!", "", "", 2000);
                MSG_Utils::addToOutputBuffer(0, (menuDisplay == 130) ? "APRSPH" : "ANSRVR" , (menuDisplay == 130) ? "HOTG Happy #APRSThursday from LoRa Tracker 73!" : "CQ HOTG Happy #APRSThursday from LoRa Tracker 73!");
                #ifdef HAS_JOYSTICK
                    menuDisplay = 13;
                #endif
            }
        } else if (menuDisplay == 132 || menuDisplay == 133) {
            displayShow(" APRS Thu.", "", (menuDisplay == 132) ? "   Wypisanie z" : "  Zapis przedluzony", (menuDisplay == 132) ? "   APRS Thursday" : "  o kolejne 12 h", "", "", 2000);
            MSG_Utils::addToOutputBuffer(0, "ANSRVR", (menuDisplay == 132) ? "U HOTG" : "K HOTG");
            #ifdef HAS_JOYSTICK
                menuDisplay = 13;
            #endif
        }

        else if (menuDisplay == 210) {
            LoRa_Utils::changeFreq();
            STATION_Utils::saveIndex(1, loraIndex);
            menuDisplay = 21;
        } else if (menuDisplay == 220) {
            displayEcoMode = !displayEcoMode;
            Config.display.ecoMode = displayEcoMode;    // 14.11: zapamietane po restarcie
            Config.writeFile();
            displayShow(" EKRAN", "", displayEcoMode ? "   TRYB ECO -> WL" : "   TRYB ECO -> WYL", 1000);
        } else if (menuDisplay == 221) {
            menuDisplay = 2210;
        } else if (menuDisplay == 222) {
            menuDisplay = 2220 + keyboardLightLevel();
        } else if (menuDisplay == 223) {
            menuDisplay = 2230 + keyboardLightTimer();
        } else if (menuDisplay >= 2220 && menuDisplay <= 2223) {
            setKeyboardLightLevel((uint8_t)(menuDisplay - 2220));
            const char* names[4] = {"WYL", "MALA", "SRED", "MAX"};
            displayShow(" KLAWIATURA", "", "  PODSW. -> " + String(names[menuDisplay - 2220]), 1000);
            #ifdef HAS_JOYSTICK
                menuDisplay = 222;
            #endif
        } else if (menuDisplay >= 2230 && menuDisplay <= 2234) {
            setKeyboardLightTimer((uint8_t)(menuDisplay - 2230));
            const char* names[5] = {"1s", "3s", "5s", "10s", "ZAWSZE"};
            displayShow(" KLAWIATURA", "", "  CZAS -> " + String(names[menuDisplay - 2230]), 1000);
            #ifdef HAS_JOYSTICK
                menuDisplay = 223;
            #endif
        } else if (menuDisplay >= 2210 && menuDisplay <= 2212) {
            switch (menuDisplay) {
                case 2210:  // low
                    #ifdef HAS_TFT
                        screenBrightness = 70;
                    #else
                        screenBrightness = 1;
                    #endif
                    break;
                case 2211:  // mid
                    #ifdef HAS_TFT
                        screenBrightness = 150;
                    #else
                        screenBrightness = 40;
                    #endif
                    break;
                case 2212:  // max
                    screenBrightness = 255;
                    break;
                default:
                    #ifdef HAS_TFT
                        screenBrightness = 255;
                    #else
                        screenBrightness = 1;
                    #endif
                    break;
            }
            #ifdef HAS_TFT
                analogWrite(TFT_BL, screenBrightness);
            #endif
            displayShow("  EKRAN", "", "JASNOSC EKRANU " + MENU_Utils::screenBrightnessAsString(screenBrightness), 1000);
            STATION_Utils::saveIndex(2, screenBrightness);
            #ifdef HAS_JOYSTICK
                menuDisplay = 221;
            #endif
        }

        else if (menuDisplay == 230) {              // Bluetooth: zapis i restart (startuje tylko przy uruchomieniu)
            Config.bluetooth.active = !Config.bluetooth.active;
            Config.writeFile();
            displayShow("BLUETOOTH>", "", Config.bluetooth.active ? "  Bluetooth -> WL" : "  Bluetooth -> WYL", "  Restart...", "", "", 1500);
            ESP.restart();
        } else if (menuDisplay == 240) {            // status: wpisz (aktualny do poprawienia)
            messageText = currentBeacon->status;
            menuDisplay = 2400;
        } else if (menuDisplay == 241) {            // status: nadaj teraz
            if (currentBeacon->status.length()) {
                LoRa_Utils::sendNewPacket(APRSPacketLib::generateStatusPacket(currentBeacon->callsign, APRS_TOCALL, Config.path, currentBeacon->status));
                displayShow("  STATUS", "", "  Status wyslany", 1000);
            } else {
                displayShow("  STATUS", "", "  Brak statusu", 1500);
            }
        #ifdef HAS_TOUCHSCREEN
        } else if (menuDisplay == 280) {                           // Dotyk: wl./wyl. (zapis w NVS)
            TOUCH_Utils::setEnabled(!TOUCH_Utils::enabled());
        } else if (menuDisplay == 281) {                           // kalibracja dotyku (2 celowniki)
            TOUCH_Utils::startCalibration();
        #endif
        } else if (menuDisplay >= 250 && menuDisplay <= 255) {     // Sound: wl./wyl. wybranej pozycji
            bool* vals[6] = {&Config.notification.buzzerActive, &Config.notification.txBeep, &Config.notification.messageRxBeep,
                             &Config.notification.stationBeep, &Config.notification.lowBatteryBeep, &Config.notification.bootUpBeep};
            bool* v = vals[menuDisplay - 250];
            *v = !*v;
            Config.writeFile();
            if (Config.notification.buzzerActive && *v) NOTIFICATION_Utils::testBeep();
        } else if (menuDisplay == 270) {
            #if defined(HAS_AXP192) || defined(HAS_AXP2101)
                displayShow("", "", "    WYLACZAM ...", 2000);
            #else
                displayShow("", "", " GLEBOKI SEN ...", 2000);
            #endif
            POWER_Utils::shutdown();
        }

        else if (menuDisplay == 30) {
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "Loop", "%s", "wrl");
            MSG_Utils::addToOutputBuffer(0, "CA2RXU-15", "wrl");
            #ifdef HAS_JOYSTICK
                menuDisplay = 3;
            #endif
        } else if (menuDisplay == 31) {
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "Loop", "%s", "9M2PJU-4: Hospital");
            MSG_Utils::addToOutputBuffer(0, "9M2PJU-4", "hospital");
            #ifdef HAS_JOYSTICK
                menuDisplay = 3;
            #endif
        } else if (menuDisplay == 32) {
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "Loop", "%s", "9M2PJU-4 : Police");
            MSG_Utils::addToOutputBuffer(0, "9M2PJU-4", "police");
            #ifdef HAS_JOYSTICK
                menuDisplay = 3;
            #endif
        } else if (menuDisplay == 33) {
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "Loop", "%s", "9M2PJU-4: Fire Station");
            MSG_Utils::addToOutputBuffer(0, "9M2PJU-4", "fire_station");
            #ifdef HAS_JOYSTICK
                menuDisplay = 3;
            #endif
        }

        else if (menuDisplay == 50) {
            WINLINK_Utils::login();
            menuDisplay = 500;
        } else if (menuDisplay == 51) {
            MSG_Utils::loadMessagesFromMemory(1);
            if (MSG_Utils::warnNoWLNKMails()) {
                #ifdef HAS_JOYSTICK
                    menuDisplay = 50;
                #else
                    menuDisplay = 51;
                #endif
            } else {
                messagesIterator = 0;           // czytnik od poczatku
                menuDisplay = 50101;
            }
        } else if (menuDisplay == 52) {
            menuDisplay = 50111;
        } else if (menuDisplay == 53) {
            if (winlinkCommentState) {
                winlinkCommentState = false;
                displayShow(" WINLINK>", "", "  KOMENT. WLNK WYL!", 2000);
            } else {
                winlinkCommentState = true;
                displayShow(" WINLINK>", "", "  KOMENT. WLNK WL!", 2000);
            }
        } else if (menuDisplay == 5000) {
            MSG_Utils::addToOutputBuffer(1, "WLNK-1", "L");
        } else if (menuDisplay == 5010) {
            menuDisplay = 50100;
        } else if (menuDisplay == 50100) {
            MSG_Utils::loadMessagesFromMemory(1);
            if (MSG_Utils::warnNoWLNKMails()) {
                menuDisplay = 50100;
            } else {
                messagesIterator = 0;           // czytnik od poczatku
                menuDisplay = 50101;
            }
        } else if (menuDisplay == 50110) {
            menuDisplay = 50111;
        } else if (menuDisplay == 50111) {
            MSG_Utils::deleteFile(1);
            displayShow("   INFO", "", " MAILE USUNIETE!", 2000);
            MSG_Utils::loadNumMessages();
            if (winlinkStatus == 0) {
                #ifdef HAS_JOYSTICK
                    menuDisplay = 50;
                #else
                    menuDisplay = 52;
                #endif
            } else {
                menuDisplay = 50110;
            }

        } else if (menuDisplay >= 5020 && menuDisplay <= 5060 && menuDisplay % 10 == 0) {
            menuDisplay++;
        } else if (menuDisplay >= 5061 && menuDisplay <= 5062) {
            menuDisplay *= 10;
        } else if (menuDisplay == 5063) {
            MSG_Utils::addToOutputBuffer(1, "WLNK-1", "AL");
        } else if (menuDisplay == 5070) {
            MSG_Utils::addToOutputBuffer(1, "WLNK-1", "B");
            menuDisplay = 5;
        } else if (menuDisplay == 5080) {
            menuDisplay = 5081;
        } else if (menuDisplay == 5084) {
            MSG_Utils::addToOutputBuffer(1, "WLNK-1", "/EX");
            winlinkAddressee = "";
            winlinkSubject = "";
            winlinkBody = "";
            menuDisplay = 5080;
        } else if (menuDisplay == 5085) {
            winlinkBody = "";
            menuDisplay = 5083;
        }

        else if (menuDisplay == 60) {
            if (Config.email != "") MSG_Utils::addToOutputBuffer(0, "9M2PJU-4", "posmsg " + String(Config.email));
        } else if (menuDisplay == 61) {
            digipeaterActive = !digipeaterActive;
            displayShow("  DODATKI", "", "     Digipeater", digipeaterActive ? "   Status --> WL" : "   Status --> WYL", "", "", 2000);
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_WARN, "Main", "%s", digipeaterActive ? "Digipeater ON" : "Digipeater OFF");
        } else if (menuDisplay == 62) {
            sosActive = !sosActive;
            displayShow("  DODATKI", "", "       S.O.S.", sosActive ? "   Status --> WL" : "   Status --> WYL", "", "", 2000);
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_WARN, "Main", "S.O.S Mode %s", sosActive ? "ON" : "OFF");
        } else if (menuDisplay == 63) {
            menuDisplay = 630;
        } else if (menuDisplay == 64) {
            #ifdef SCREEN_FLASHLIGHT
                flashlight = true;                  // bialy ekran; dowolny klawisz / kulka / dotyk gasi (flashlightKeyOff)
            #else
            if (Config.notification.ledFlashlight) {
                flashlight = !flashlight;
                displayShow("  DODATKI", "", "     Latarka", flashlight ? "   Status --> WL" : "   Status --> WYL", "", "", 2000);
            } else {
                displayShow("  DODATKI", "", "     Latarka", "WYLACZONE W KONFIG.!", "", "", 2000);
            }
            #endif
        }
        #ifdef HAS_GPSINFO
        else if (menuDisplay == 65) {
            GPSINFO_Utils::enter();                 // 14.11: Dodatki -> Informacje GPS
        }
        #endif
        #ifdef HAS_WIFIBT
        else if (menuDisplay == 66 || menuDisplay == 67) {
            if (menuDisplay == 66 && WiFi.getMode() != WIFI_OFF) {    // 21.11: WiFi zajete (Satelity pobieraja TLE w tle)
                #ifdef HAS_WEBAPP
                    if (WEBAPP_Utils::active()) displayShow("   INFO", "", "  WiFi ZAJETE", "(strona WWW -", " 3x kulka wylacza)", "", 2000);
                    else
                #endif
                displayShow("   INFO", "", "  WiFi ZAJETE", "(pobieranie TLE)", "", "", 1500);
            } else {
                WIFIBT_Utils::enter(menuDisplay == 66 ? WIFIBT_Utils::WIFI : WIFIBT_Utils::BT);    // 15.11: analizator
            }
        }
        #endif
        #if defined(HAS_ISM) && defined(HAS_SPECTRUM)
        else if (menuDisplay == 68) {
            SPECTRUM_Utils::enterIsm();             // 15.11: Dodatki -> Dekoder ISM
        }
        #endif
        #ifdef APPS_IN_EXTRAS                       // 15.11: aplikacje w Dodatkach (wczesniej menu glowne 0/7/8/9)
        #ifdef HAS_MAP
        else if (menuDisplay == 69) {
            MAP_Utils::enter();
        }
        #endif
        #ifdef HAS_POCSAG
        else if (menuDisplay == 70) {
            POCSAG_Utils::enter();
        }
        #endif
        #ifdef HAS_VOICE
        else if (menuDisplay == 71) {
            VOICE_Utils::enter();
        }
        #endif
        #ifdef HAS_SPECTRUM
        else if (menuDisplay == 72) {
            SPECTRUM_Utils::enter();
        }
        #endif
        #ifdef HAS_RADIO70
        else if (menuDisplay == 73) {               // 18.11: Dodatki -> Radio70
            RADIO70_Utils::enter();
        }
        #endif
        #ifdef HAS_SSTV
        else if (menuDisplay == 74) {               // 18.11: Dodatki -> SSTV
            SSTV_Utils::enter();
        }
        #endif
        #ifdef HAS_GAME
        else if (menuDisplay == 75) {               // 20.11: Dodatki -> Wyscigi
            GAME_Utils::enter();
        }
        #endif
        #ifdef HAS_MESH
        else if (menuDisplay == 76) {               // 20.11: Dodatki -> Mesh (Meshtastic + MeshCore)
            MESH_Utils::enter();
        }
        #endif
        #ifdef HAS_SAT
        else if (menuDisplay == 77) {               // 21.11: Dodatki -> Satelity
            SAT_Utils::enter();
        }
        #endif
        #ifdef HAS_APRS2
        else if (menuDisplay == 78) {               // 21.11: Dodatki -> APRS 2m
            APRS2_Utils::enter();
        }
        #endif
        #ifdef HAS_RADIO2M
        else if (menuDisplay == 79) {               // 21.11: Dodatki -> Radio 2m
            RADIO70_Utils::enter2m();
        }
        #endif
        #endif

        else if (menuDisplay == 9000) {
            #if defined(HAS_AXP192) || defined(HAS_AXP2101)
                displayShow("", "", "    WYLACZAM ...", 2000);
            #else
                displayShow("", "", "  GLEBOKI SEN ...", 2000);
            #endif
            POWER_Utils::shutdown();
        } else if (menuDisplay == 9001) {
            #ifdef HAS_WEBAPP                   // 22.11 (uzytkownik): strona WWW w tle - bez restartu, tracker pracuje dalej
                WEBAPP_Utils::menuToggle();         // 23.11: start w tle - bez lagu; okienko stanu na zywo (menu_utils)
                wwwNoteKind   = 2;
                wwwNoteDoneMs = 0;
                menuDisplay = 0;
                displayTime = millis();
            #else
                displayShow("", "", "  START WiFi AP", 2000);
                Config.wifiAP.active = true;
                Config.writeFile();
                ESP.restart();
            #endif
        }
    }


    // WASD = kulka (11.11): W gora, S dol, A wstecz, D dalej; ENTER bez zmian. Tylko poza wpisywaniem tekstu.
    uint8_t wasdKey(uint8_t k) {
        switch (k) {
            case 'w': case 'W': return 181;
            case 's': case 'S': return 182;
            case 'a': case 'A': return 180;
            case 'd': case 'D': return 183;
            default: return k;
        }
    }

    bool trackerTextEntry() {                   // menu CA2RXU, w ktorych klawiatura wpisuje tekst (znak, wiadomosc, Winlink)
        switch (menuDisplay) {
            case 110: case 111: case 630: case 1300: case 1310: case 2400:
            case 5021: case 5031: case 5041: case 5042: case 5051:
            case 50610: case 50611: case 50620: case 5081: case 5082: case 5083:
                return true;
            default:
                return false;
        }
    }

    void processPressedKey(char key) {
        #if defined(TTGO_T_DECK_GPS) || defined(TTGO_T_DECK_PLUS)
            if (key == 0x04) key = '=';             // 14.11: Shift+$ = "=" (klawiatura LilyGO przy Shift wysyla znak - 32,
        #endif                                      // '$' -> 0x04; "=" nie ma na klawiszach, a jest w komendach APRS)
        if (keyLock) {                              // 15.11: blokada klawiatury - dziala tylko B (zdejmuje blokade)
            if (key == 'b' || key == 'B') {
                keyLock       = false;
                keyLockHintMs = 0;
                keyDetected   = true;
                refreshDisplayTime = 0;
                menuTime      = millis();
                if (!displayState) {
                    displayToggle(true);
                    displayTime  = millis();
                    displayState = true;
                }
                logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "Main", "blokada klawiatury: wylaczona");
            } else {
                lockBlocks();
            }
            return;
        }
        #ifdef HAS_TOUCHSCREEN
            if (TOUCH_Utils::calibrating()) {               // kalibracja dotyku: Q / ESC / Backspace przerywa
                if (key == 'q' || key == 'Q' || key == 27 || key == 8) TOUCH_Utils::cancelCalibration();
                return;
            }
        #endif
        if (flashlightKeyOff()) {
            keyDetected = true;
            return;
        }
        keyDetected = true;
        refreshDisplayTime = 0;
        menuTime = millis();
        popupUntilMs = 0;                       // 14.11: klawisz zamyka okienko odebranej wiadomosci
        wwwNoteKind  = 0;                       // 23.11: i okienko stanu WiFi
        /*  181 -> up / 182 -> down / 180 <- back / 183 -> forward / 8 Delete / 13 Enter / 32 Space  / 27 Esc */
        if (!displayState) {
            displayToggle(true);
            displayTime = millis();
            displayState = true;
        }
        #ifdef HAS_NPR
            if (NPR_Utils::isActive()) {                // 24.11: NPR - Q / ESC wyjscie (ekran stoi)
                NPR_Utils::processKey(key);
                return;
            }
        #endif
        #ifdef HAS_STNC
            if (STNC_Utils::isActive()) {               // 23.11: modem STNC - wlasne klawisze (Q wyjscie, B ID, R rozlacz)
                STNC_Utils::processKey(key);
                return;
            }
        #endif
        #ifdef HAS_GAME
            if (GAME_Utils::isActive()) {               // 20.11: Wyscigi - wlasne klawisze
                GAME_Utils::processKey(key);
                return;
            }
        #endif
        #ifdef HAS_MESH
            if (MESH_Utils::isActive()) {               // 20.11: Mesh - wlasne klawisze (mapa wezlow tez przez MESH)
                MESH_Utils::processKey(key);
                return;
            }
        #endif
        #ifdef HAS_RADIO70
            if (RADIO70_Utils::isActive()) {            // 17.11: Radio70 - wlasne klawisze (spacja = nadawanie)
                RADIO70_Utils::processKey(key);
                return;
            }
        #endif
        #ifdef HAS_APRS2
            if (APRS2_Utils::isActive()) {              // 21.11: APRS 2m - wlasne klawisze
                APRS2_Utils::processKey(key);
                return;
            }
        #endif
        #ifdef HAS_SSTV
            if (SSTV_Utils::isActive()) {               // 18.11: SSTV - wlasne klawisze (spacja = nadaj obraz)
                SSTV_Utils::processKey(key);
                return;
            }
        #endif
        #ifdef HAS_SPECTRUM
            if (SPECTRUM_Utils::isActive()) {           // tryb WIDMO: wlasne ekrany i klawisze
                SPECTRUM_Utils::processKey(key);
                return;
            }
        #endif
        #ifdef HAS_POCSAG
            if (POCSAG_Utils::isActive()) {             // tryb POCSAG ma wlasne ekrany i klawisze
                POCSAG_Utils::processKey(key);
                return;
            }
        #endif
        #ifdef HAS_VOICE
            if (VOICE_Utils::screenActive()) {          // ekran VOICE (albo powiadomienie o glosie)
                VOICE_Utils::processKey(key);
                return;
            }
        #endif
        #ifdef HAS_WIFIBT
            if (WIFIBT_Utils::isActive()) {             // 15.11: Analizator WiFi / BT (wlasne klawisze, tez haslo)
                WIFIBT_Utils::processKey(key);
                return;
            }
        #endif
        #ifdef HAS_MAP
            #ifdef HAS_GPSINFO
                if (GPSINFO_Utils::isActive()) {        // Informacje GPS: Q / A / wstecz = powrot
                    GPSINFO_Utils::processKey(key);
                    return;
                }
            #endif
            #ifdef HAS_SAT
                if (SAT_Utils::isActive()) {            // 21.11: Satelity (tez ich mapa ze sladem) - wlasne klawisze
                    SAT_Utils::processKey(key);
                    return;
                }
            #endif
            if (MAP_Utils::isActive()) {                // ekran MAPA: wlasne klawisze (tracker pracuje dalej)
                MAP_Utils::processKey(key);
                return;
            }
            if (menuDisplay == 0 && (key == 'm' || key == 'M')) {     // M jak MAPA (14.11)
                MAP_Utils::enter();
                return;
            }
            if (menuDisplay == 0 && (key == 'n' || key == 'N')) {     // 21.11 (uzytkownik): N = lista stacji LoRa APRS
                MAP_Utils::listEnter();
                return;
            }
        #endif
        #ifdef HAS_GPSINFO
            if (menuDisplay == 0 && (key == 'g' || key == 'G')) {     // 16.11 (uzytkownik): G = Informacje GPS
                GPSINFO_Utils::enter(0);            // wyjscie wraca na ekran glowny
                return;
            }
        #endif
        if (menuDisplay == 9200 || menuDisplay == 9201) {   // INFO ekranu glownego: 21.11 dwie strony
            const bool next = menuDisplay == 9200 && (key == 'd' || key == 'D' || key == 'i' || key == 'I' || key == 13 ||
                                                      key == ' ' || key == (char)183);
            menuDisplay = next ? 9201 : 0;          // strona 1: D / I / ENTER / spacja = strona 2; reszta zamyka
            return;
        }
        if (menuDisplay == 0 && (key == 'i' || key == 'I')) {     // 14.11: I = INFO (objasnienia)
            menuDisplay = 9200;
            return;
        }
        if ((key == 'q' || key == 'Q') && !trackerTextEntry()) {   // 14.11: Q = poprzedni ekran (jak kulka w lewo)
            if (menuDisplay != 0) leftArrow();
            return;
        }
        if (menuDisplay == 0 && (key == 'k' || key == 'K')) {     // 14.11: K = podswietlenie klawiatury (tylko ekran glowny)
            lightShortcut();
            return;
        }
        if (menuDisplay == 0 && (key == 'b' || key == 'B')) {     // 15.11: B = blokada klawiatury (klodka, B zdejmuje)
            keyLock       = true;
            keyLockHintMs = 0;
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "Main", "blokada klawiatury: wlaczona");
            return;
        }
        #ifdef SCREEN_FLASHLIGHT
            if (menuDisplay == 0 && (key == 'l' || key == 'L')) { // 14.11: L = latarka (tylko ekran glowny)
                flashlight = true;
                return;
            }
        #endif
        // skroty TYLKO na ekranie glownym trackera (menuDisplay 0): P = POCSAG, V = VOICE, W = WIDMO
        #ifdef HAS_POCSAG
            if (menuDisplay == 0 && (key == 'p' || key == 'P')) {
                POCSAG_Utils::enter();
                return;
            }
        #endif
        #ifdef HAS_VOICE
            if (menuDisplay == 0 && (key == 'v' || key == 'V')) {
                VOICE_Utils::enter();
                return;
            }
        #endif
        #ifdef HAS_SPECTRUM
            if (menuDisplay == 0 && (key == 'w' || key == 'W')) {     // W jak WIDMO (11.11)
                SPECTRUM_Utils::enter();
                return;
            }
        #endif
        #ifdef HAS_RADIO70
            if (menuDisplay == 0 && (key == 'r' || key == 'R')) {     // 17.11: R = Radio70 (FM 70 cm / PMR)
                RADIO70_Utils::enter();
                return;
            }
        #endif
        #ifdef HAS_GAME
            if (menuDisplay == 0 && (key == 'j' || key == 'J')) {     // 20.11: J = Wyscigi (jazda)
                GAME_Utils::enter();
                return;
            }
        #endif
        #ifdef HAS_MESH
            if (menuDisplay == 0 && (key == 'e' || key == 'E')) {     // 20.11: E = Mesh (Meshtastic + MeshCore)
                MESH_Utils::enter();
                return;
            }
        #endif
        #ifdef HAS_APRS2
            if (menuDisplay == 0 && (key == 'a' || key == 'A')) {     // 21.11: A = APRS 2m (dekoder AX.25)
                APRS2_Utils::enter();
                return;
            }
        #endif
        #ifdef HAS_RADIO2M
            if (menuDisplay == 0 && (key == 'u' || key == 'U')) {     // 21.11: U = Radio 2m (odbior FM, bez nadawania)
                RADIO70_Utils::enter2m();
                return;
            }
        #endif
        #ifdef HAS_SAT
            if (menuDisplay == 0 && (key == 'z' || key == 'Z')) {     // 21.11: Z = Satelity (A wolne: dekoder APRS 2 m)
                SAT_Utils::enter();
                return;
            }
        #endif
        #ifdef HAS_SSTV
            if (menuDisplay == 0 && (key == 's' || key == 'S')) {     // 18.11: S = SSTV (na ekranie glownym S nic nie robil)
                SSTV_Utils::enter();
                return;
            }
        #endif
        #if defined(HAS_SPECTRUM) && defined(HAS_ISM)
            if (menuDisplay == 0 && (key == 't' || key == 'T')) {     // 15.11: T = DEKODER ISM (jak T w WIDMIE)
                SPECTRUM_Utils::enterIsm();
                return;
            }
        #endif
        if (!trackerTextEntry()) {
            uint8_t a = wasdKey((uint8_t)key);
            if (a != (uint8_t)key) {
                if (menuDisplay == 0) {                 // ekran glowny: D = menu (jak kulka w prawo); strzalka w prawo
                    if (a == 183) menuDisplay = 1;      // CA2RXU zmienialaby tu profil znaku, wiec W/S/A nic nie robia
                    return;
                }
                key = (char)a;
            }
        }
        if (menuDisplay == 0 && key == 13) {       // Main Menu
            menuDisplay = 1;
        } else if (menuDisplay == 0 && key == 8) {
            showHumanHeading = !showHumanHeading;
        } else if (key == 27) {                           // ESC = return to Main Menu
            menuDisplay = 0;
            messagesIterator = 0;
            messageCallsign = "";
            messageText = "";
            winlinkMailNumber = "_?";
            winlinkAddressee = "";
            winlinkAlias = "";
            winlinkAliasComplete = "";
            winlinkSubject = "";
            winlinkBody = "";
        #ifdef MENU_MAPA
        } else if (((menuDisplay >= 1 && menuDisplay <= MAIN_MENU_LAST) || menuDisplay == MENU_MAPA) && key == '0') {   // 0 = MAPA
            menuDisplay = MENU_MAPA;
        } else if (menuDisplay == MENU_MAPA && key >= 49 && key <= 48 + MAIN_MENU_LAST) {
            menuDisplay = key - 48;
        #endif
        } else if (menuDisplay >= 1 && menuDisplay <= MAIN_MENU_LAST && key >= 49 && key <= 48 + MAIN_MENU_LAST) { // Menu number select
            menuDisplay = key - 48;
        } else if (menuDisplay == 100 && (key == 'o' || key == 'O')) {   // 17.11 (uzytkownik): O = odpowiedz nadawcy
            if (messagesIterator < (int)loadedAPRSMessages.size()) {
                const String& m = loadedAPRSMessages[messagesIterator];
                messageCallsign = m.substring(0, m.indexOf(","));
                messageCallsign.trim();
                messageCallsign.toUpperCase();
                messageText = "";
                menuDisplay = 111;                          // od razu tresc (Backspace na pustej = zmiana adresata)
            }
        } else if (menuDisplay == 110 && key != 180) {    // Writing Callsign of Message
            if (messageCallsign.length() == 1) messageCallsign.trim();
            if ((key >= 48 && key <= 57) || (key >= 65 && key <= 90) || (key >= 97 && key <= 122) || key == 45) { //only letters + numbers + "-"
                messageCallsign += key;
            } else if (key == 13) {                         // Return Pressed
                messageCallsign.trim();
                if (menuDisplay == 110) menuDisplay = 111;
            } else if (key == 8) {                          // Delete Last Key
                messageCallsign = messageCallsign.substring(0, messageCallsign.length() - 1);
            }
            messageCallsign.toUpperCase();
        } else if ((menuDisplay == 111 || menuDisplay == 1300 || menuDisplay == 1310) && key!= 180) {     // Writting Text of Message
            if (messageText.length() == 1) messageText.trim();
            if (key >= 32 && key <= 126) {
                messageText += key;
            } else if (key == 13 && messageText.length() > 0) {                         // Return Pressed: SENDING MESSAGE
                messageText.trim();
                if (messageText.length() > 67) messageText = messageText.substring(0, 67);
                if (menuDisplay == 111) {
                    MSG_Utils::addToOutputBuffer(0, messageCallsign, messageText);
                    menuDisplay = 11;
                } else if (menuDisplay == 1300 || menuDisplay == 1310) {
                    messageCallsign = (menuDisplay == 1300) ? "APRSPH" : "ANSRVR";
                    String prefix   = (menuDisplay == 1300) ? "HOTG "  : "CQ HOTG ";
                    MSG_Utils::addToOutputBuffer(0, messageCallsign, prefix + messageText);
                    #ifdef HAS_JOYSTICK
                        menuDisplay = 13;
                    #else
                        menuDisplay /= 10;
                    #endif
                }
                messageCallsign = "";
                messageText = "";
            } else if (key == 8) {                          // Delete Last Key
                messageText = messageText.substring(0, messageText.length() - 1);
            }
        } else if (menuDisplay == 260 && key == 13) {
            displayShow("", "", "    RESTART ...", 2000);
            ESP.restart();
        } else if (menuDisplay == 270 && key == 13) {
            #if defined(HAS_AXP192) || defined(HAS_AXP2101)
                displayShow("", "", "    WYLACZAM ...", 2000);
            #else
                displayShow("", "", " GLEBOKI SEN ...", 2000);
            #endif
            POWER_Utils::shutdown();
        } else if ((menuDisplay == 5021 || menuDisplay == 5031 || menuDisplay == 5041 || menuDisplay == 5051) && key >= 48 && key <= 57) {
            winlinkMailNumber = key;
        } else if ((menuDisplay == 5021 || menuDisplay == 5031 || menuDisplay == 5041 || menuDisplay == 5051) && key == 8) {
            winlinkMailNumber = "_?";
        } else if (menuDisplay == 5021 && key == 13 && winlinkMailNumber != "_?") {
            MSG_Utils::addToOutputBuffer(1, "WLNK-1", "R" + winlinkMailNumber);
            winlinkMailNumber = "_?";
            menuDisplay = 5020;
        } else if (menuDisplay == 5031 && key == 13 && winlinkMailNumber != "_?") {
            MSG_Utils::addToOutputBuffer(1, "WLNK-1", "Y" + winlinkMailNumber);
            winlinkMailNumber = "_?";
            menuDisplay = 5083;
        } else if (menuDisplay == 5041 && key == 13 && winlinkMailNumber != "_?") {
            menuDisplay = 5042;
        } else if (menuDisplay == 5042) {
            if (winlinkAddressee.length() == 1) winlinkAddressee.trim();
            if ((key >= 65 && key <=90) || (key >= 97 && key <= 122) || (key >= 48 && key <= 57) || (key == 45) || (key == 46) || (key == 64) || (key == 95)) {
                winlinkAddressee += key;
            } else if (key == 13 && winlinkAddressee.length() > 0) {
                winlinkAddressee.trim();
                MSG_Utils::addToOutputBuffer(1, "WLNK-1", "F" + winlinkMailNumber + " " + winlinkAddressee);
                winlinkMailNumber = "_?";
                winlinkAddressee = "";
                menuDisplay = 5040;
            } else if (key == 8) {
                winlinkAddressee = winlinkAddressee.substring(0, winlinkAddressee.length() - 1);
            } else if (key == 180) {
                menuDisplay = 5041;
                winlinkAddressee = "";
            }
        } else if (menuDisplay == 5051 && key == 13 && winlinkMailNumber !="_?") {
            MSG_Utils::addToOutputBuffer(1, "WLNK-1", "K" + winlinkMailNumber);
            winlinkMailNumber = "_?";
            menuDisplay = 5050;
        } else if (menuDisplay == 50610) {
            if (winlinkAlias.length() == 1) winlinkAlias.trim();
            if ((key >= 65 && key <=90) || (key >= 97 && key <= 122) || (key >= 48 && key <= 57)) {
                winlinkAlias += key;
            } else if (key == 13 && winlinkAlias.length()>= 1) {
                winlinkAlias.trim();
                menuDisplay = 50611;
            } else if (key == 8) {
                winlinkAlias = winlinkAlias.substring(0, winlinkAlias.length() - 1);
            } else if (key == 180) {
                menuDisplay = 5061;
                winlinkAlias = "";
            }
        } else if (menuDisplay == 50611) {
            if (winlinkAliasComplete.length() == 1) winlinkAliasComplete.trim();
            if ((key >= 65 && key <=90) || (key >= 97 && key <= 122) || (key >= 48 && key <= 57) || (key == 45) || (key == 46) || (key == 64) || (key == 95)) {
                winlinkAliasComplete += key;
            } else if (key == 13 && winlinkAliasComplete.length()>= 1) {
                winlinkAliasComplete.trim();
                MSG_Utils::addToOutputBuffer(1, "WLNK-1", "A " + winlinkAlias + "=" + winlinkAliasComplete);
                winlinkAlias = "";
                winlinkAliasComplete = "";
                menuDisplay = 5061;
            } else if (key == 8) {
                winlinkAliasComplete = winlinkAliasComplete.substring(0, winlinkAliasComplete.length() - 1);
            } else if (key == 180) {
                menuDisplay = 50610;
                winlinkAliasComplete = "";
            }
        } else if (menuDisplay == 50620) {
            if (winlinkAlias.length() == 1) winlinkAlias.trim();
            if ((key >= 65 && key <=90) || (key >= 97 && key <= 122) || (key >= 48 && key <= 57)) {
                winlinkAlias += key;
            } else if (key == 13 && winlinkAlias.length()>= 1) {
                winlinkAlias.trim();
                MSG_Utils::addToOutputBuffer(1, "WLNK-1", "A " + winlinkAlias + "=");
                winlinkAlias = "";
                menuDisplay = 5062;
            } else if (key == 8) {
                winlinkAlias = winlinkAlias.substring(0, winlinkAlias.length() - 1);
            } else if (key == 180) {
                menuDisplay = 5062;
                winlinkAlias = "";
            }
        } else if (menuDisplay == 5081) {
            if (winlinkAddressee.length() == 1) winlinkAddressee.trim();
            if ((key >= 65 && key <=90) || (key >= 97 && key <= 122) || (key >= 48 && key <= 57) || (key == 45) || (key == 46) || (key == 64) || (key == 95)) {
                winlinkAddressee += key;
            } else if (key == 13 && winlinkAddressee.length() > 0) {
                winlinkAddressee.trim();
                menuDisplay = 5082;
            } else if (key == 8) {
                winlinkAddressee = winlinkAddressee.substring(0, winlinkAddressee.length() - 1);
            } else if (key == 180) {
                menuDisplay = 5080;
                winlinkAddressee = "";
            }
        } else if (menuDisplay == 5082) {
            if (winlinkSubject.length() == 1) winlinkSubject.trim();
            if ((key >= 65 && key <=90) || (key >= 97 && key <= 122) || (key == 32) || (key >= 48 && key <= 57)) {
                winlinkSubject += key;
            } else if (key == 13 && winlinkSubject.length() > 0) {
                winlinkSubject.trim();
                MSG_Utils::addToOutputBuffer(1, "WLNK-1", "SP " + winlinkAddressee + " " + winlinkSubject);
                menuDisplay = 5083;
            } else if (key == 8) {
                winlinkSubject = winlinkSubject.substring(0, winlinkSubject.length() - 1);
            } else if (key == 180) {
                menuDisplay = 5081;
                winlinkSubject = "";
            }
        } else if (menuDisplay == 5083) {
            if (winlinkBody.length() == 1) winlinkBody.trim();
            if ((key >= 32 && key <=122)) {
                winlinkBody += key;
            } else if (key == 13 && winlinkBody.length() <= 67) {
                winlinkBody.trim();
                MSG_Utils::addToOutputBuffer(1, "WLNK-1", winlinkBody);
                menuDisplay = 5084;
            } else if (key == 8) {
                winlinkBody = winlinkBody.substring(0, winlinkBody.length() - 1);
            } else if (key == 180) {
                winlinkBody = "";
            }
        } else if (menuDisplay == 2400 && key != 180) {     // status: wpisywanie (APRS: do 62 znakow)
            if (key >= 32 && key <= 126) {
                if (messageText.length() < 62) messageText += key;
            } else if (key == 13) {
                messageText.trim();
                currentBeacon->status = messageText;
                Config.writeFile();
                if (messageText.length()) {
                    LoRa_Utils::sendNewPacket(APRSPacketLib::generateStatusPacket(currentBeacon->callsign, APRS_TOCALL, Config.path, messageText));
                    displayShow("  STATUS", "", "  Zapisany i wyslany", 1000);
                } else {
                    displayShow("  STATUS", "", "  Status wyczyszczony", 1000);
                }
                messageText = "";
                menuDisplay = 240;
            } else if (key == 8) {
                messageText = messageText.substring(0, messageText.length() - 1);
            }
        } else if (menuDisplay == 630 && key != 180) {
            if (messageText.length() == 1) messageText.trim();
            if (key >= 32 && key <= 126) {
                messageText += key;
            } else if (key == 13 && messageText.length() > 0) {
                if (!gps.location.isValid() || gps.location.age() > 10000) {   // 14.11: bez fixu nie nadaje (bylo 0/0)
                    displayShow("  DODATKI", "", "    BRAK FIXA GPS", "  Beacon nie wyslany", "", "", 2000);
                    return;
                }
                messageText.trim();
                if (messageText.length() > 67) messageText = messageText.substring(0, 67);
                String packet = APRSPacketLib::generateBase91GPSBeaconPacket(currentBeacon->callsign, APRS_TOCALL, Config.path, currentBeacon->overlay, APRSPacketLib::encodeGPSIntoBase91(gps.location.lat(),gps.location.lng(), gps.course.deg(), gps.speed.knots(), currentBeacon->symbol, Config.sendAltitude, gps.altitude.feet(), sendStandingUpdate));
                packet += messageText;
                displayShow("<<< TX >>>", "", packet,100);
                LoRa_Utils::sendNewPacket(packet);
                messageText = "";
                menuDisplay = 63;
            } else if (key == 8) {
                messageText = messageText.substring(0, messageText.length() - 1);
            }
        }

        else if (key == 181) {  // Arrow Up
            upArrow();
        }
        else if (key == 182) {  // Arrow Down
            downArrow();
        }
        else if (key == 180) {  // Arrow Left
            leftArrow();
        }
        else if (key == 183) {  // Arrow Right
            rightArrow();
        }
        else if (key == 13) {       // ENTER = dalej (jak kulka w prawo), gdy menu nie ma wlasnego ENTER (11.11: tez Plus)
            rightArrow();
        }
        else if (key == 8) {        // Backspace = wstecz (jak kulka w lewo), gdy menu nie ma wlasnego (11.11: tez Plus)
            leftArrow();
        }
    }

    void read() {
        #ifdef HAS_TCA8418_KEYBOARD
            if (keyboardConnected) {
                if (millis() - keyboardTime > 30 * 1000) keyDetected = false;
                char c = TDECKPRO_Keyboard::read();
                if (c != 0) {
                    keyboardTime = millis();
                    processPressedKey(c);
                }
            }
            return;
        #endif
        #if defined(TTGO_T_DECK_GPS) || defined(TTGO_T_DECK_PLUS)
            // Klawiatura T-Decka ma wlasny procesor (ESP32-C3), ktory po resecie startuje dluzej niz tracker czeka
            // (ok. 1 s w i2cScannerForPeripherals). CA2RXU sprawdzal ja tylko raz: gdy nie zdazyla, byla martwa do
            // restartu (5 z 16 startow w logach). Tu szukamy jej dalej co sekunde, az sie zglosi.
            static uint32_t kbdProbeMs  = 0;
            static uint32_t kbdPollMs   = 0;
            uint32_t nowMs = millis();
            if (!keyboardConnected) {
                if (Config.simplifiedTrackerMode || nowMs - kbdProbeMs < 1000) return;
                kbdProbeMs = nowMs;
                Wire.beginTransmission(0x55);
                if (Wire.endTransmission() == 0) {
                    keyboardAddress     = 0x55;
                    keyboardConnected   = true;
                    logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "Main", "T-Deck Keyboard Connected to I2C (po starcie)");
                    kbdLightSent = -1;
                    applyKeyboardLight();
                }
                return;
            }
            applyKeyboardLight();                   // czas podswietlenia (wysyla tylko przy zmianie)
            if (nowMs - kbdPollMs < 10) return;     // co 10 ms wystarczy, mniej ruchu na I2C (dotyk, ES7210)
            kbdPollMs = nowMs;
        #endif
        if (keyboardConnected) {
            uint32_t lastKey = millis() - keyboardTime;
            if (lastKey > 30 * 1000) keyDetected = false;
            if (Wire.requestFrom(keyboardAddress, static_cast<uint8_t>(1)) == 0) kbdErrCount++;
            while (Wire.available()) {
                char c = Wire.read();
                if (c != 0) {
                    //Serial.print(c, DEC); Serial.print(" "); Serial.print(c, HEX); Serial.print(" "); Serial.println(char(c));    // just for debugging
                    keyboardTime = millis();
                    kbdLastKeyMs = keyboardTime;            // podswietlenie od ostatniego klawisza
                    if (c != 'k' && c != 'K') kbdManualOff = false;
                    processPressedKey(c);
                }
            }
        }
    }

    bool anyKeyRaw() {                          // 16.11 (uzytkownik): KONFIG. WWW przez pomylke - klawisz konczy (bez obslugi)
        #if (defined(TTGO_T_DECK_GPS) || defined(TTGO_T_DECK_PLUS)) && defined(BOARD_I2C_SDA)
            static bool wireOk = false;
            if (!wireOk) {                          // tryb WWW startuje przed skanem I2C z setup()
                Wire.begin(BOARD_I2C_SDA, BOARD_I2C_SCL);
                wireOk = true;
            }
            if (Wire.requestFrom((uint8_t)0x55, (uint8_t)1) == 0) return false;
            bool k = false;
            while (Wire.available()) if (Wire.read() != 0) k = true;
            return k;
        #else
            return false;
        #endif
    }

    static void kbdSend(uint8_t cmd, int arg) {
        Wire.beginTransmission(0x55);
        Wire.write(cmd);
        if (arg >= 0) Wire.write((uint8_t)arg);
        Wire.endTransmission();
    }

    static int desiredKeyboardDuty() {
        if (!kbdScreenOn) return 0;
        uint32_t now = millis();
        if (kbdManualUntil) {                       // K: na 3 s (przy "Off" jasnosc Mid)
            if ((int32_t)(kbdManualUntil - now) > 0) return KBD_LIGHT_DUTY[kbdLightLevel ? kbdLightLevel : 2];
            kbdManualUntil = 0;
        }
        if (kbdManualOff || kbdLightLevel == 0) return 0;
        if (kbdTimerIdx >= 4) return KBD_LIGHT_DUTY[kbdLightLevel];             // Always (z ekranem)
        return (now - kbdLastKeyMs < KBD_TIMER_S[kbdTimerIdx] * 1000UL) ? KBD_LIGHT_DUTY[kbdLightLevel] : 0;
    }

    static void applyKeyboardLight() {
        if (!keyboardConnected) return;
        int duty = desiredKeyboardDuty();
        if (duty == kbdLightSent) return;
        kbdSend(0x01, duty);
        kbdLightSent = duty;
    }

    static void saveKeyboardLight() {
        MemOut f;                                   // 23.11: zapis z kontrola
        f.println(kbdLightLevel);
        f.println(kbdTimerIdx);
        f.println(kbdLastLevel);
        f.saveAtomic(SPIFFS, "/kbdLight.txt");
    }

    uint8_t keyboardLightLevel() {
        return kbdLightLevel;
    }

    uint8_t keyboardLightTimer() {
        return kbdTimerIdx;
    }

    void setKeyboardLightLevel(uint8_t level) {
        kbdLightLevel  = level & 3;
        if (kbdLightLevel) kbdLastLevel = kbdLightLevel;
        kbdManualOff   = false;
        kbdLastKeyMs   = millis();
        saveKeyboardLight();
        applyKeyboardLight();
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "Main", "podswietlenie klawiatury: poziom %u (wypelnienie %u)",
                   (unsigned)kbdLightLevel, (unsigned)KBD_LIGHT_DUTY[kbdLightLevel]);
    }

    void setKeyboardLightTimer(uint8_t idx) {
        kbdTimerIdx  = idx > 4 ? 4 : idx;
        kbdLastKeyMs = millis();
        saveKeyboardLight();
        applyKeyboardLight();
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "Main", "podswietlenie klawiatury: czas %s",
                   kbdTimerIdx >= 4 ? "Always" : String(String(KBD_TIMER_S[kbdTimerIdx]) + " s").c_str());
    }

    void keyboardLightFollow(bool screenOn) {
        kbdScreenOn = screenOn;
        applyKeyboardLight();
    }

    // K (14.11, wczesniej L; tylko ekran glowny): jedno K = na stale "podswietlenie 3 s po kazdym klawiszu", drugie K = na stale
    // wylaczone (zapis w /kbdLight.txt, jak ustawienia w menu Display).
    void lightShortcut() {
        kbdManualUntil = 0;
        kbdManualOff   = false;
        if (kbdLightLevel > 0) {
            kbdLastLevel  = kbdLightLevel;
            kbdLightLevel = 0;
        } else {
            kbdLightLevel = kbdLastLevel ? kbdLastLevel : 2;
            kbdTimerIdx   = 1;                      // 3 s
        }
        kbdLastKeyMs = millis();
        saveKeyboardLight();
        applyKeyboardLight();
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "Main", "K: podswietlenie klawiatury %s",
                   kbdLightLevel ? "WLACZONE (3 s po klawiszu)" : "WYLACZONE");
    }

    void setup() {
        if (!Config.simplifiedTrackerMode) {
            if (keyboardAddress != 0x00) keyboardConnected = true;
        }
        File f = SPIFFS.open("/kbdLight.txt", "r");
        if (f) {
            kbdLightLevel = (uint8_t)(f.readStringUntil('\n').toInt() & 3);
            String t = f.readStringUntil('\n');
            t.trim();
            if (t.length()) kbdTimerIdx = (uint8_t)t.toInt() > 4 ? 4 : (uint8_t)t.toInt();
            String l = f.readStringUntil('\n');
            l.trim();
            if (l.length() && (l.toInt() & 3)) kbdLastLevel = (uint8_t)(l.toInt() & 3);
            f.close();
        }
        kbdLastKeyMs = millis();
        applyKeyboardLight();
    }

}