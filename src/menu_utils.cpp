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

#include <APRSPacketLib.h>
#include <TinyGPS++.h>
#include <vector>
#include "notification_utils.h"
#include "webapp_utils.h"            // 22.11: strona WWW w tle (naglowek sam sprawdza HAS_WEBAPP)
#include "custom_characters.h"
#include "station_utils.h"
#include "keyboard_utils.h"
#include "configuration.h"
#include "lora_utils.h"              // 29.11: Konfiguracja -> Moc LoRa (poziomy)
#include "joystick_utils.h"          // 29.11: Konfiguracja -> Kulka
#include "battery_utils.h"
#include "board_pinout.h"
#include "power_utils.h"
#include "menu_utils.h"
#include "msg_utils.h"
#include "gps_utils.h"
#include "wx_utils.h"
#include "display.h"
#include "utils.h"
#include "aprs_comment.h"
#include "info_screen.h"
#ifdef HAS_GPSINFO
    #include "gpsinfo_utils.h"         // 16.11: liczba satelitow ze wszystkich systemow
#endif           // 14.11: strony INFO (klawisz I)
#ifdef HAS_TOUCHSCREEN
    #include "touch_utils.h"
#endif

#if defined(TTGO_T_DECK_PLUS) || defined(TTGO_T_DECK_GPS)
    #define MENU5(x) (x)                    // 14.11: T-Deck - bez wiersza podpowiedzi, piata pozycja menu
#else
    #define MENU5(x) lastLine
#endif

// 20.11: Wiadomosci -> "Czytaj (n)" albo "Czytaj (n, nowe k)"
static String msgReadItem() {
    const int u = MSG_Utils::getUnreadAPRS();
    return "Czytaj (" + String(MSG_Utils::getNumAPRSMessages()) + (u > 0 ? ", nowe " + String(u) : String("")) + ")";
}


extern int                  menuDisplay;
extern Beacon               *currentBeacon;
extern Configuration        Config;
extern TinyGPSPlus          gps;
extern std::vector<String>  loadedAPRSMessages;
extern std::vector<String>  loadedWLNKMails;
extern int                  messagesIterator;
extern uint8_t              loraIndex;
extern uint32_t             menuTime;
#ifdef HAS_TOUCHSCREEN
    extern bool             touchCalibActive;       // display.cpp (14.11)
#endif
extern bool                 symbolAvailable;
extern bool                 keyDetected;
extern bool                 keyboardConnected;
extern String               messageCallsign;
extern String               messageText;
extern bool                 flashlight;
extern bool                 digipeaterActive;
extern bool                 sosActive;
extern bool                 bluetoothActive;
extern bool                 displayEcoMode;
extern bool                 screenBrightness;
extern bool                 disableGPS;
extern bool                 showHumanHeading;
#if defined(TTGO_T_DECK_GPS) || defined(TTGO_T_DECK_PLUS)
extern float                mainCourseDeg;      // 15.11: strzalka kursu na ekranie glownym (display.cpp)
extern String               mainCourseRow;
#endif
extern APRSPacket           lastReceivedPacket;

extern uint8_t              winlinkStatus;
extern String               winlinkMailNumber;
extern String               winlinkAddressee;
extern String               winlinkSubject;
extern String               winlinkBody;
extern String               winlinkAlias;
extern String               winlinkAliasComplete;
extern bool                 winlinkCommentState;

extern bool                 batteryConnected;
extern int                  wxModuleType;
extern bool                 gpsIsActive;

String      freqChangeWarning;
uint8_t     lowBatteryPercent       = 21;
uint32_t    popupUntilMs            = 0;    // 14.11: okienko (np. odebrana wiadomosc) bez blokowania petli - ekran menu czeka
uint8_t     wwwNoteKind             = 0;    // 23.11: okienko stanu WiFi po ENTER (1 = z Konfiguracji, 2 = z KONFIG 3x kulka)
uint32_t    wwwNoteDoneMs           = 0;    //        od kiedy stan koncowy (okienko jeszcze 4 s; klawisz zamyka od razu)

#if defined(TTGO_T_DECK_PLUS) || defined(TTGO_T_DECK_GPS)
    String topHeader1   = "";
    String topHeader1_1 = "";
    String topHeader1_2 = "";
    String topHeader1_3 = "";
    String topHeader2   = "";
#endif


namespace MENU_Utils {

    static int satsShown() {                    // 16.11 (uzytkownik): prawdziwa liczba satelitow (GGA ucina do 12)
        #ifdef HAS_GPSINFO
            return GPSINFO_Utils::satsUsed();
        #else
            return (int)gps.satellites.value();
        #endif
    }

    const String checkBTType() {
        if (Config.bluetooth.useBLE) {
            return "BLE";
        } else {
            return "BT Classic";
        }
    }

    const String checkProcessActive(const bool process) {
        if (process) {
            return "WL";
        } else {
            return "WYL";
        }
    }

    const String kbdLightAsString() {           // podswietlenie klawiatury T-Decka (11.11)
        #if defined(TTGO_T_DECK_GPS) || defined(TTGO_T_DECK_PLUS)
            const char* n[4] = {"Wyl", "Mala", "Sred", "Max"};
            return n[KEYBOARD_Utils::keyboardLightLevel() & 3];
        #else
            return "-";
        #endif
    }

    const String kbdTimerAsString() {           // czas podswietlenia od ostatniego klawisza
        #if defined(TTGO_T_DECK_GPS) || defined(TTGO_T_DECK_PLUS)
            const char* n[5] = {"1s", "3s", "5s", "10s", "Zawsze"};
            uint8_t i = KEYBOARD_Utils::keyboardLightTimer();
            return n[i > 4 ? 4 : i];
        #else
            return "-";
        #endif
    }

    const String screenBrightnessAsString(const uint8_t bright) {
        #ifdef HAS_TFT
            if (bright == 255) {
                return "Max";
            } else if (bright == 70) {
                return "Mala";
            } else {
                return "Sred";
            }
        #else
            if (bright == 255) {
                return "Max";
            } else if (bright == 1) {
                return "Mala";
            } else {
                return "Sred";
            }
        #endif
    }

    // 14.11 (uzytkownik): dekoder pakietow - wiersze po 22 znaki pod naglowkiem (6 miesci sie nad przyciskami).
    // Tekst dzielony na granicy slow; wiersze 5 i 6 w jednej linii displayShow (zawija dokladnie co 22 znaki).
    void wrapRows(const String& text, String rows[], int& n, int maxRows) {
        String line;
        int i = 0, len = text.length();
        while (i < len && n < maxRows) {
            int sp = text.indexOf(' ', i);
            if (sp < 0) sp = len;
            String word = text.substring(i, sp);
            i = sp + 1;
            if (!word.length()) continue;
            if (line.length() && line.length() + 1 + word.length() > 22) {
                rows[n++] = line;
                line = "";
                if (n >= maxRows) return;
            }
            while (word.length() > 22) {
                rows[n++] = word.substring(0, 22);
                word = word.substring(22);
                if (n >= maxRows) return;
            }
            if (line.length()) line += ' ';
            line += word;
        }
        if (line.length() && n < maxRows) rows[n++] = line;
    }

    void showRows(const String& header, String rows[], int n) {
        String l[5];
        for (int k = 0; k < 5 && k < n; k++) l[k] = rows[k].substring(0, 22);
        if (n > 5) {
            while (l[4].length() < 22) l[4] += ' ';
            l[4] += rows[5].substring(0, 22);
        }
        displayShow(header, l[0], l[1], l[2], l[3], l[4]);
    }

    String padForDisplay(const String& text) {      // left-aligned, 9 chars wide (callsign column on screen)
        char buffer[10];
        snprintf(buffer, sizeof(buffer), "%-9s", text.c_str());
        return String(buffer);
    }

    // Winlink (14.11): wszystkie zapisane linie maili zawiniete do szerokosci ekranu - czytnik z przewijaniem
    void wlnkRows(std::vector<String>& rows) {
        rows.clear();
        for (const String& line : loadedWLNKMails) {
            String t = line;
            t.trim();
            while (t.length() > 22) {           // zawijanie po spacjach, bez spacji twarde ciecie
                int cut = t.lastIndexOf(' ', 22);
                if (cut <= 0) cut = 22;
                rows.push_back(t.substring(0, cut));
                t = t.substring(cut);
                t.trim();
            }
            rows.push_back(t);
        }
    }

    int wlnkRowCount() {
        std::vector<String> rows;
        wlnkRows(rows);
        return rows.size();
    }

    #ifdef HAS_WEBAPP
        // 23.11 (uzytkownik: "niech w menu po wlaczeniu od razu wyskakuje info ze laczy"): stan WiFi na zywo - lacze ->
        // nazwa sieci i adres -> siec domowa (szukam / lacze / adres); 4 s po stanie koncowym znika, klawisz zamyka
        bool wwwNoteShow() {
            if (!wwwNoteKind) return false;
            const uint32_t now = millis();
            uint32_t resMs = 0;
            const int8_t r  = WEBAPP_Utils::lastResult(&resMs);
            const int    hs = WEBAPP_Utils::homeState();
            const bool busy = WEBAPP_Utils::starting() ||
                              (r == 1 && WEBAPP_Utils::active() && hs >= 0 && hs <= 2 && now - resMs < 25000);
            if (busy) wwwNoteDoneMs = 0;
            else if (!wwwNoteDoneMs) wwwNoteDoneMs = now;
            if (wwwNoteDoneMs && now - wwwNoteDoneMs > 4000) {
                wwwNoteKind = 0;
                return false;
            }
            const String off = wwwNoteKind == 2 ? "3x kulka = wylacz" : "ENTER = wylacz";
            if (WEBAPP_Utils::starting()) {
                displayShow(" WiFi / WWW", "", "  Lacze WiFi ...", "", "", "", 0);
            } else if (r == 1 && WEBAPP_Utils::active()) {
                String home;
                switch (hs) {
                    case 3:  home = "dom: " + WEBAPP_Utils::lanIP(); break;
                    case 2:  home = "dom: lacze ..."; break;
                    case -1: home = "dom: brak w zasiegu"; break;
                    case -2: home = "dom: blad polaczenia"; break;
                    default: home = "dom: szukam sieci ..."; break;
                }
                displayShow(" STRONA WWW", "WiFi: " + WEBAPP_Utils::ssid(), "http://192.168.4.1", home, "", off, 0);
            } else if (r == 2) {
                displayShow("", "", "  STRONA WWW WYLACZONA", 0);
            } else {
                displayShow("", "", "  BLAD WiFi AP", 0);
            }
            return true;
        }
    #endif

    void showOnScreen() {
        if ((int32_t)(popupUntilMs - millis()) > 0) return;     // okienko jeszcze widoczne
        #ifdef HAS_WEBAPP
            if (wwwNoteShow()) return;          // 23.11: stan WiFi po ENTER
        #endif
        String lastLine;
        uint32_t lastMenuTime = millis() - menuTime;
        #ifdef HAS_TOUCHSCREEN
            if (touchCalibActive) lastMenuTime = 0;     // kalibracja dotyku: stukniecia nie sa klawiszami, menu nie wygasa
        #endif
        if (!(menuDisplay==0) && !(menuDisplay==400) && !(menuDisplay==410) && !(menuDisplay==300) && !(menuDisplay>=500 && menuDisplay<=5100) && lastMenuTime > 30*1000) {
            menuDisplay     = 0;
            messageCallsign = "";
            messageText     = "";
        }
        #if defined(TTGO_T_DECK_PLUS) || defined(TTGO_T_DECK_GPS)
            lastLine = "";                          // 14.11 (uzytkownik): bez podpowiedzi - w jej miejscu piata pozycja menu
        #else
        if (keyDetected) {
            lastLine = "<Wstecz ^/v Wybierz>";
        } else {
            lastLine = "1x=Dol 2x=Wstecz Dl=OK";
        }
        #endif

        #if defined(TTGO_T_DECK_PLUS) || defined(TTGO_T_DECK_GPS)
            topHeader1      = currentBeacon->callsign;
            const auto time_now = now();
            topHeader1_1    = Utils::createDateString(Utils::toLocal(time_now));
            topHeader1_2    = Utils::createTimeString(Utils::toLocal(time_now));
            topHeader1_3    = "";
            topHeader2      = String(gps.location.lat(), 4);
            topHeader2      += " ";
            topHeader2      += String(gps.location.lng(), 4);

            for (int i = topHeader2.length(); i < 19; i++) {
                topHeader2 += " ";
            }
            if (satsShown() <= 9) topHeader2 += " ";
            topHeader2 += "SAT:";
            topHeader2 += String(satsShown());
            if (gps.hdop.hdop() > 5) {
                topHeader2 += "X";
            } else if (gps.hdop.hdop() > 2 && gps.hdop.hdop() < 5) {
                topHeader2 += "-";
            } else if (gps.hdop.hdop() <= 2) {
                topHeader2 += "+";
            }
        #endif

        switch (menuDisplay) { // Graphic Menu is in here!!!!
        #if defined(APPS_IN_EXTRAS) && defined(RADIO70_IN_MAIN) // 17.11: menu glowne 1-7 (7.Radio70); 18.11 Radio70 w Dodatkach
            case 1:
                displayShow("<< MENU >>", "  7.Radio70", "> 1.Wiadomosci", "  2.Konfiguracja", "  3.Raporty", MENU5("  4.Stacje"));
                break;
            case 2:
                displayShow("<< MENU >>", "  1.Wiadomosci", "> 2.Konfiguracja", "  3.Raporty", "  4.Stacje", MENU5("  5.Winlink/Poczta"));
                break;
            case 3:
                displayShow("<< MENU >>", "  2.Konfiguracja", "> 3.Raporty", "  4.Stacje", "  5.Winlink/Poczta", MENU5("  6.Dodatki"));
                break;
            case 4:
                displayShow("<< MENU >>", "  3.Raporty", "> 4.Stacje", "  5.Winlink/Poczta", "  6.Dodatki", MENU5("  7.Radio70"));
                break;
            case 5:
                displayShow("<< MENU >>", "  4.Stacje", "> 5.Winlink/Poczta", "  6.Dodatki", "  7.Radio70", MENU5("  1.Wiadomosci"));
                break;
            case 6:
                displayShow("<< MENU >>", "  5.Winlink/Poczta", "> 6.Dodatki", "  7.Radio70", "  1.Wiadomosci", MENU5("  2.Konfiguracja"));
                break;
            case 7:
                displayShow("<< MENU >>", "  6.Dodatki", "> 7.Radio70", "  1.Wiadomosci", "  2.Konfiguracja", MENU5("  3.Raporty"));
                break;
        #elif defined(APPS_IN_EXTRAS)           // 15.11: menu glowne 1-6 (aplikacje w 6.Dodatki)
            case 1:
                displayShow("<< MENU >>", "  6.Dodatki", "> 1.Wiadomosci", "  2.Konfiguracja", "  3.Raporty", MENU5("  4.Stacje"));
                break;
            case 2:
                displayShow("<< MENU >>", "  1.Wiadomosci", "> 2.Konfiguracja", "  3.Raporty", "  4.Stacje", MENU5("  5.Winlink/Poczta"));
                break;
            case 3:
                displayShow("<< MENU >>", "  2.Konfiguracja", "> 3.Raporty", "  4.Stacje", "  5.Winlink/Poczta", MENU5("  6.Dodatki"));
                break;
            case 4:
                displayShow("<< MENU >>", "  3.Raporty", "> 4.Stacje", "  5.Winlink/Poczta", "  6.Dodatki", MENU5("  1.Wiadomosci"));
                break;
            case 5:
                displayShow("<< MENU >>", "  4.Stacje", "> 5.Winlink/Poczta", "  6.Dodatki", "  1.Wiadomosci", MENU5("  2.Konfiguracja"));
                break;
            case 6:
                displayShow("<< MENU >>", "  5.Winlink/Poczta", "> 6.Dodatki", "  1.Wiadomosci", "  2.Konfiguracja", MENU5("  3.Raporty"));
                break;
        #else
            case 1:     // 1. Messages
                #if defined(HAS_MAP)
                    displayShow("<< MENU >>","  0.Mapa", "> 1.Wiadomosci", "  2.Konfiguracja", "  3.Raporty", MENU5("  4.Stacje"));
                #elif defined(HAS_POCSAG) && defined(HAS_VOICE) && defined(HAS_SPECTRUM)
                    displayShow("<< MENU >>","  9.Widmo", "> 1.Wiadomosci", "  2.Konfiguracja", "  3.Raporty", lastLine);
                #elif defined(HAS_POCSAG) && defined(HAS_VOICE)
                    displayShow("<< MENU >>","  8.Glos", "> 1.Wiadomosci", "  2.Konfiguracja", "  3.Raporty", lastLine);
                #elif defined(HAS_POCSAG)
                    displayShow("<< MENU >>","  7.Pocsag", "> 1.Wiadomosci", "  2.Konfiguracja", "  3.Raporty", lastLine);
                #else
                    displayShow("<< MENU >>","  6.Dodatki", "> 1.Wiadomosci", "  2.Konfiguracja", "  3.Raporty", lastLine);
                #endif
                break;
            case 2:     // 2. Configuration
                displayShow("<< MENU >>", "  1.Wiadomosci", "> 2.Konfiguracja", "  3.Raporty", "  4.Stacje", MENU5("  5.Winlink/Poczta"));
                break;
            case 3:     //3. Reports
                displayShow("<< MENU >>", "  2.Konfiguracja", "> 3.Raporty", "  4.Stacje", "  5.Winlink/Poczta", MENU5("  6.Dodatki"));
                break;
            case 4:     //4. Stations
                displayShow("<< MENU >>", "  3.Raporty", "> 4.Stacje", "  5.Winlink/Poczta", "  6.Dodatki", MENU5("  7.Pocsag"));
                break;
            case 5:     //5. Winlink
                #ifdef HAS_POCSAG
                    displayShow("<< MENU >>", "  4.Stacje", "> 5.Winlink/Poczta", "  6.Dodatki", "  7.Pocsag", MENU5("  8.Glos"));
                #else
                    displayShow("<< MENU >>", "  4.Stacje", "> 5.Winlink/Poczta", "  6.Dodatki", "  1.Wiadomosci", lastLine);
                #endif
                break;
            case 6:     //6. Extras
                #if defined(HAS_POCSAG) && defined(HAS_VOICE)
                    displayShow("<< MENU >>", "  5.Winlink/Poczta", "> 6.Dodatki", "  7.Pocsag", "  8.Glos", MENU5("  9.Widmo"));
                #elif defined(HAS_POCSAG)
                    displayShow("<< MENU >>", "  5.Winlink/Poczta", "> 6.Dodatki", "  7.Pocsag", "  1.Wiadomosci", lastLine);
                #else
                    displayShow("<< MENU >>", "  5.Winlink/Poczta", "> 6.Dodatki", "  1.Wiadomosci", "  2.Konfiguracja", lastLine);
                #endif
                break;
            #ifdef HAS_POCSAG
            case 7:     //7. POCSAG (pager na SX1262)
                #if defined(HAS_VOICE) && defined(HAS_SPECTRUM)
                    displayShow("<< MENU >>", "  6.Dodatki", "> 7.Pocsag", "  8.Glos", "  9.Widmo", MENU5("  0.Mapa"));
                #elif defined(HAS_VOICE)
                    displayShow("<< MENU >>", "  6.Dodatki", "> 7.Pocsag", "  8.Glos", "  1.Wiadomosci", lastLine);
                #else
                    displayShow("<< MENU >>", "  6.Dodatki", "> 7.Pocsag", "  1.Wiadomosci", "  2.Konfiguracja", lastLine);
                #endif
                break;
            #endif
            #ifdef HAS_VOICE
            case 8:     //8. VOICE (wiadomosci glosowe Codec2 przez LoRa APRS)
                #ifdef HAS_SPECTRUM
                    #ifdef HAS_MAP
                        displayShow("<< MENU >>", "  7.Pocsag", "> 8.Glos", "  9.Widmo", "  0.Mapa", MENU5("  1.Wiadomosci"));
                    #else
                        displayShow("<< MENU >>", "  7.Pocsag", "> 8.Glos", "  9.Widmo", "  1.Wiadomosci", lastLine);
                    #endif
                #else
                    displayShow("<< MENU >>", "  7.Pocsag", "> 8.Glos", "  1.Wiadomosci", "  2.Konfiguracja", lastLine);
                #endif
                break;
            #endif
            #ifdef HAS_SPECTRUM
            case 9:     //9. WIDMO (analizator widma, miernik "lis", skaner)
                #ifdef HAS_MAP
                    displayShow("<< MENU >>", "  8.Glos", "> 9.Widmo", "  0.Mapa", "  1.Wiadomosci", MENU5("  2.Konfiguracja"));
                #else
                    displayShow("<< MENU >>", "  8.Glos", "> 9.Widmo", "  1.Wiadomosci", "  2.Konfiguracja", lastLine);
                #endif
                break;
            #endif
            #ifdef HAS_MAP
            case 19:    //0. MAPA (mapa OSM + stacje APRS; tez klawisz M na ekranie glownym)
                displayShow("<< MENU >>", "  9.Widmo", "> 0.Mapa", "  1.Wiadomosci", "  2.Konfiguracja", MENU5("  3.Raporty"));
                break;
            #endif
        #endif

//////////
            case 10:    // 1.Messages ---> Messages Read
                displayShow(" WIADOMOSCI>", "> " + msgReadItem(), "  Napisz", "  Usun", "  APRSThursday", MENU5("  Oznacz przeczytane"));
                break;
            #if defined(TTGO_T_DECK_PLUS) || defined(TTGO_T_DECK_GPS)
            case 14:    // 20.11 (uzytkownik): 1.Wiadomosci ---> Oznacz przeczytane (baner na ekranie glownym znika)
                displayShow(" WIADOMOSCI>", "  " + msgReadItem(), "  Napisz", "  Usun", "  APRSThursday", "> Oznacz przeczytane");
                break;
            #endif
            case 100:   // 1.Messages ---> Messages Read ---> Display Received/Saved APRS Messages
                {
                    MSG_Utils::markReadAPRS(messagesIterator + 1);      // 20.11: wyswietlona = przeczytana
                    String msgSender    = loadedAPRSMessages[messagesIterator].substring(0, loadedAPRSMessages[messagesIterator].indexOf(","));
                    String msgText      = loadedAPRSMessages[messagesIterator].substring(loadedAPRSMessages[messagesIterator].indexOf(",") + 1);

                    #ifdef HAS_TFT
                        #if defined(HELTEC_WIRELESS_TRACKER)
                            displayShow(" WIAD. APRS>", "Od --> " + msgSender, msgText,"                 Dalej=Dol", "", "");
                        #else   // T-Deck
                            displayShow("WIAD. APRS>", "Od --> " + msgSender, msgText,"O=odpowiedz  Dalej=Dol", "", "");
                        #endif
                    #else
                        displayShow(" WIAD. APRS>", "Od --> " + msgSender, msgText, "", "", "           Dalej=Dol");
                    #endif
                }
                break;
            case 11:    // 1.Messages ---> Messages Write
                displayShow(" WIADOMOSCI>", "  " + msgReadItem(), "> Napisz", "  Usun", "  APRSThursday", MENU5("  Oznacz przeczytane"));
                break;
            case 110:   // 1.Messages ---> Messages Write ---> Write
                if (keyDetected || keyboardConnected) {
                    #ifdef HAS_TFT
                        #if defined(HELTEC_WIRELESS_TRACKER)
                            displayShow("NOWA WIAD.>", "", "ZNAK = " + String(messageCallsign), "", "", "<Wstecz             Enter>");
                        #else   //  T-DECK
                            displayShow("NOWA WIAD.>", "", "ZNAK = " + String(messageCallsign), "", "", "<Wstecz         Enter>");
                        #endif
                    #else
                        displayShow("NOWA WIAD.>", "", "ZNAK = " + String(messageCallsign), "", "", "<Wstecz        Enter>");
                    #endif
                } else {
                    displayShow("NOWA WIAD.>", "", "Brak klawiatury", "Nie mozna pisac", "", "1x = Wstecz");
                }
                break;
            case 111:
                if (messageText.length() <= 67) {
                    #ifdef HAS_TFT
                        #if defined(HELTEC_WIRELESS_TRACKER)
                            if (messageText.length() < 10) {
                                displayShow("NOWA WIAD.>", "ZNAK -> " + messageCallsign, "WIAD -> " + messageText, "<Wstecz    (0" + String(messageText.length()) + ")     Enter>", "", "");
                            } else {
                                displayShow("NOWA WIAD.>", "ZNAK -> " + messageCallsign, "WIAD -> " + messageText, "<Wstecz    (" + String(messageText.length()) + ")     Enter>", "", "");
                            }
                        #else   // T-Deck
                            if (messageText.length() < 10) {
                                displayShow("NOWA WIAD.>", "ZNAK -> " + messageCallsign, "WIAD -> " + messageText, "<Wstecz  (0" + String(messageText.length()) + ")   Enter>", "", "");
                            } else {
                                displayShow("NOWA WIAD.>", "ZNAK -> " + messageCallsign, "WIAD -> " + messageText, "<Wstecz  (" + String(messageText.length()) + ")   Enter>", "", "");
                            }
                        #endif
                    #else
                        if (messageText.length() < 10) {
                            displayShow("NOWA WIAD.>", "ZNAK -> " + messageCallsign, "WIAD -> " + messageText, "", "", "<Wstecz (0" + String(messageText.length()) + ")   Enter>");
                        } else {
                            displayShow("NOWA WIAD.>", "ZNAK -> " + messageCallsign, "WIAD -> " + messageText, "", "", "<Wstecz (" + String(messageText.length()) + ")   Enter>");
                        }
                    #endif
                } else {
                    #ifdef HAS_TFT
                        #if defined(HELTEC_WIRELESS_TRACKER)
                            displayShow("NOWA WIAD.>", "  -- ZA DLUGA WIAD. --", " -> " + messageText, "<Wstecz (" + String(messageText.length()) + ")",  "", "");
                        #else   // T-Deck
                            displayShow("NOWA WIAD.>", "  -- ZA DLUGA WIAD. --", " -> " + messageText, "<Wstecz (" + String(messageText.length()) + ")", "", "");
                        #endif
                    #else
                        displayShow("NOWA WIAD.>", "-- ZA DLUGA WIAD. --", " -> " + messageText, "", "", "<Wstecz (" + String(messageText.length()) + ")");
                    #endif
                }
                break;
            case 12:    // 1.Messages ---> Messages Delete
                displayShow(" WIADOMOSCI>", "  " + msgReadItem(), "  Napisz", "> Usun", "  APRSThursday", MENU5("  Oznacz przeczytane"));
                break;
            case 120:   // 1.Messages ---> Messages Delete ---> Delete: ALL
                displayShow("USUN WIAD.", "", "  USUNAC WIAD. APRS?", "", "", " Potwierdz: dlugo/'>'");
                break;
            case 13:    // 1.Messages ---> APRSThursday
                displayShow(" WIADOMOSCI>", "  " + msgReadItem(), "  Napisz", "  Usun", "> APRSThursday", MENU5("  Oznacz przeczytane"));
                break;
            case 130:   // 1.Messages ---> APRSThursday ---> Delete: ALL
                displayShow(" APRS Thu.", "> Zamelduj sie", "  Dolacz", "  Wypisz sie", "  Przedluz +12h", lastLine);
                break;
            case 1300:
                if (messageText.length() <= 67) {
                    #ifdef HAS_TFT
                        #if defined(HELTEC_WIRELESS_TRACKER)
                            if (messageText.length() < 10) {
                                displayShow("NOWA WIAD.>", "    - APRSThursday -", "WIAD -> " + messageText, "<Wstecz    (0" + String(messageText.length()) + ")     Enter>", "", "");
                            } else {
                                displayShow("NOWA WIAD.>", "    - APRSThursday -", "WIAD -> " + messageText, "<Wstecz    (" + String(messageText.length()) + ")     Enter>", "", "");
                            }
                        #else   // T-Deck
                            if (messageText.length() < 10) {
                                displayShow("NOWA WIAD.>", "    - APRSThursday -", "WIAD -> " + messageText, "<Wstecz  (0" + String(messageText.length()) + ")   Enter>", "", "");
                            } else {
                                displayShow("NOWA WIAD.>", "    - APRSThursday -", "WIAD -> " + messageText, "<Wstecz  (" + String(messageText.length()) + ")   Enter>", "", "");
                            }
                        #endif
                    #else
                        if (messageText.length() < 10) {
                            displayShow("NOWA WIAD.>", "  - APRSThursday -", "WIAD -> " + messageText, "", "", "<Wstecz (0" + String(messageText.length()) + ")   Enter>");
                        } else {
                            displayShow("NOWA WIAD.>", "  - APRSThursday -", "WIAD -> " + messageText, "", "", "<Wstecz (" + String(messageText.length()) + ")   Enter>");
                        }
                    #endif
                } else {
                    #ifdef HAS_TFT
                        #if defined(HELTEC_WIRELESS_TRACKER)
                            displayShow("NOWA WIAD.>", "  -- ZA DLUGA WIAD. --", " -> " + messageText, "<Wstecz (" + String(messageText.length()) + ")",  "", "");
                        #else   // T-Deck
                            displayShow("NOWA WIAD.>", "  -- ZA DLUGA WIAD. --", " -> " + messageText, "<Wstecz (" + String(messageText.length()) + ")", "", "");
                        #endif
                    #else
                        displayShow("NOWA WIAD.>", "-- ZA DLUGA WIAD. --", " -> " + messageText, "", "", "<Wstecz (" + String(messageText.length()) + ")");
                    #endif
                }
                break;
            case 131:   // 1.Messages ---> APRSThursday ---> Delete: ALL
                displayShow(" APRS Thu.", "  Zamelduj sie", "> Dolacz", "  Wypisz sie", "  Przedluz +12h", lastLine);
                break;
            case 1310:
                if (messageText.length() <= 67) {
                    #ifdef HAS_TFT
                        #if defined(HELTEC_WIRELESS_TRACKER)
                            if (messageText.length() < 10) {
                                displayShow("NOWA WIAD.>", "    - APRSThursday -", "WIAD -> " + messageText, "<Wstecz    (0" + String(messageText.length()) + ")     Enter>", "", "");
                            } else {
                                displayShow("NOWA WIAD.>", "    - APRSThursday -", "WIAD -> " + messageText, "<Wstecz    (" + String(messageText.length()) + ")     Enter>", "", "");
                            }
                        #else   // T-Deck
                            if (messageText.length() < 10) {
                                displayShow("NOWA WIAD.>", "    - APRSThursday -", "WIAD -> " + messageText, "<Wstecz  (0" + String(messageText.length()) + ")   Enter>", "", "");
                            } else {
                                displayShow("NOWA WIAD.>", "    - APRSThursday -", "WIAD -> " + messageText, "<Wstecz  (" + String(messageText.length()) + ")   Enter>", "", "");
                            }
                        #endif
                    #else
                        if (messageText.length() < 10) {
                            displayShow("NOWA WIAD.>", "  - APRSThursday -", "WIAD -> " + messageText, "", "", "<Wstecz (0" + String(messageText.length()) + ")   Enter>");
                        } else {
                            displayShow("NOWA WIAD.>", "  - APRSThursday -", "WIAD -> " + messageText, "", "", "<Wstecz (" + String(messageText.length()) + ")   Enter>");
                        }
                    #endif
                } else {
                    #ifdef HAS_TFT
                        #if defined(HELTEC_WIRELESS_TRACKER)
                            displayShow("NOWA WIAD.>", "  -- ZA DLUGA WIAD. --", " -> " + messageText, "<Wstecz (" + String(messageText.length()) + ")",  "", "");
                        #else   // T-Deck
                            displayShow("NOWA WIAD.>", "  -- ZA DLUGA WIAD. --", " -> " + messageText, "<Wstecz (" + String(messageText.length()) + ")", "", "");
                        #endif
                    #else
                        displayShow("NOWA WIAD.>", "-- ZA DLUGA WIAD. --", " -> " + messageText, "", "", "<Wstecz (" + String(messageText.length()) + ")");
                    #endif
                }
                break;
            case 132:   // 1.Messages ---> APRSThursday ---> Delete: ALL
                displayShow(" APRS Thu.", "  Zamelduj sie", "  Dolacz", "> Wypisz sie", "  Przedluz +12h", lastLine);
                break;
            case 133:   // 1.Messages ---> APRSThursday ---> Delete: ALL
                displayShow(" APRS Thu.", "  Zamelduj sie", "  Dolacz", "  Wypisz sie", "> Przedluz +12h", lastLine);
                break;

//////////
        #ifdef HAS_TOUCHSCREEN         // 14.11: + Dotyk (wl./wyl., kalibracja) + Moje ramki (echo przez digi)
            case 20:    // 2.Configuration ---> Callsign / Freq / Display / BT / Status / Sound / Reboot / Off / Dotyk / Moje ramki
            case 21:
            case 22:
            case 23:
            case 24:
            case 25:
            case 26:
            case 27:
            case 28:
            case 29:
            #ifdef HAS_WEBAPP
            case 2901:                  // 22.11: + WiFi / strona WWW jako 12. pozycja
            case 2902:                  // 29.11: + Moc LoRa jako 13. pozycja
            case 2903:                  // 29.11: + Kulka jako 14. pozycja
            #endif
            case 2900: {                // 15.11: + Czas (UTC / PL) jako 11. pozycja
                auto item = [](int k) -> String {
                    switch (k) {
                        case 0:  return "Zmien znak ";
                        case 1:  return "Zmien czestotliwosc";
                        case 2:  return "Ekran";
                        case 3:  return checkBTType() + " (" + checkProcessActive(bluetoothActive) + ")";
                        case 4:  return "Status";
                        case 5:  return "Dzwiek";
                        case 6:  return "Restart";
                        case 7:  return "Wylacz";
                        case 8:  return "Dotyk";
                        case 9:  return "Echo ramek     (" + checkProcessActive(MSG_Utils::ownShown()) + ")";
                        #ifdef HAS_WEBAPP
                        case 10: return "Czas           (" + String(Utils::tzName()) + ")";
                        case 11: return String(WEBAPP_Utils::starting() ? "WiFi / WWW   (lacze)" :
                                               WEBAPP_Utils::active() ? "WiFi / WWW     (wl.)" : "WiFi / WWW    (wyl.)");   // 20 znakow - bez zawijania
                        case 12: return "Moc LoRa    (" + String(Config.loraTypes[loraIndex].power) + " dBm)";       // 29.11: 20 znakow
                        default: return String(JOYSTICK_Utils::typingOnly() ? "Kulka  (tylko pis.)" : "Kulka       (zawsze)");
                        #else
                        default: return "Czas           (" + String(Utils::tzName()) + ")";
                        #endif
                    }
                };
                #ifdef HAS_WEBAPP
                    const int n = 14;
                #else
                    const int n = 11;
                #endif
                int cur = menuDisplay == 2900 ? 10 : menuDisplay == 2901 ? 11 : menuDisplay == 2902 ? 12 : menuDisplay == 2903 ? 13 : menuDisplay - 20;
                displayShow(" KONFIG>", "  " + item((cur + n - 1) % n), "> " + item(cur), "  " + item((cur + 1) % n),
                            "  " + item((cur + 2) % n), MENU5("  " + item((cur + 3) % n)));
                break;
            }
        #else
            case 20:    // 2.Configuration ---> Callsign
                displayShow(" KONFIG>", "  Wylacz", "> Zmien znak ", "  Zmien czestotliwosc", "  Ekran",lastLine);
                break;
            case 21:    // 2.Configuration ---> Change Freq
                displayShow(" KONFIG>", "  Zmien znak ", "> Zmien czestotliwosc", "  Ekran", "  " + checkBTType() + " (" + checkProcessActive(bluetoothActive) + ")",lastLine);
                break;
            case 22:    // 2.Configuration ---> Display
                displayShow(" KONFIG>", "  Zmien czestotliwosc", "> Ekran", "  " + checkBTType() + " (" + checkProcessActive(bluetoothActive) + ")", "  Status",lastLine);
                break;
            case 23:    // 2.Configuration ---> Bluetooth
                displayShow(" KONFIG>", "  Ekran",  "> " + checkBTType() + " (" + checkProcessActive(bluetoothActive) + ")", "  Status", "  Dzwiek", lastLine);
                break;
            case 24:    // 2.Configuration ---> Status
                displayShow(" KONFIG>", "  " + checkBTType() + " (" + checkProcessActive(bluetoothActive) + ")", "> Status","  Dzwiek", "  Restart",lastLine);
                break;
            case 25:    // 2.Configuration ---> Sound (14.11: zamiast Notifications)
                displayShow(" KONFIG>", "  Status", "> Dzwiek", "  Restart", "  Wylacz",lastLine);
                break;
            case 26:    // 2.Configuration ---> Reboot
                displayShow(" KONFIG>", "  Dzwiek", "> Restart", "  Wylacz", "  Zmien znak",lastLine);
                break;
            case 27:    // 2.Configuration ---> Power Off
                displayShow(" KONFIG>", "  Restart", "> Wylacz", "  Zmien znak", "  Zmien czestotliwosc",lastLine);
                break;
        #endif


            case 200:   // 2.Configuration ---> Change Callsign
                displayShow(" ZNAK>", "","  Potwierdz zmiane?","","","<Wstecz      Wybierz>");
                break;

            case 210:   // 2.Configuration ---> Change Frequency
                switch (loraIndex) {
                    case 0: freqChangeWarning = "      EU --> PL"; break;
                    case 1: freqChangeWarning = "      PL --> UK"; break;
                    case 2: freqChangeWarning = "      UK --> US"; break;
                    case 3: freqChangeWarning = "      US --> EU"; break;
                }
                displayShow("CZEST. LORA>", "","   Potwierdz zmiane?", freqChangeWarning, "", "<Wstecz      Wybierz>");
                break;

            case 220:   // 2.Configuration ---> Display ---> ECO Mode / Brightness / Keyb light / Keyb timer
            case 221:
            case 222:
            case 223: {
                String o[4] = {"  Tryb ECO    (" + checkProcessActive(displayEcoMode) + ")",
                               "  Jasnosc     (" + screenBrightnessAsString(screenBrightness) + ")",
                               "  Podsw.klaw. (" + kbdLightAsString() + ")",
                               "  Czas podsw. (" + kbdTimerAsString() + ")"};
                o[menuDisplay - 220].setCharAt(0, '>');
                displayShow(" EKRAN>", o[0], o[1], o[2], o[3], lastLine);
                break;
            }
            case 2220:  // Keyb light: Off / Low / Mid / Max
            case 2221:
            case 2222:
            case 2223: {
                String o[4] = {"  Wyl", "  Mala", "  Srednia", "  Max"};
                o[menuDisplay - 2220].setCharAt(0, '>');
                displayShow("PODSW. KLAW.", o[0], o[1], o[2], o[3], lastLine);
                break;
            }
            case 2230:  // Keyb timer: 1/3/5/10 s od ostatniego klawisza albo Always
            case 2231:
            case 2232:
            case 2233:
            case 2234: {
                String o[5] = {"  1 s", "  3 s", "  5 s", "  10 s", "  Zawsze"};
                o[menuDisplay - 2230].setCharAt(0, '>');
                displayShow("CZAS PODSW.", o[0], o[1], o[2], o[3], o[4]);
                break;
            }
            case 2210:   // 2.Configuration ---> Display ---> Brightness: MIN
                displayShow("JASNOSC", "", "> Mala", "  Srednia","  Max",lastLine);
                break;
            case 2211:   // 2.Configuration ---> Display ---> Brightness: MID
                displayShow("JASNOSC", "", "  Mala", "> Srednia","  Max",lastLine);
                break;
            case 2212:   // 2.Configuration ---> Display ---> Brightness: MAX
                displayShow("JASNOSC", "", "  Mala", "  Srednia","> Max",lastLine);
                break;

            #ifdef HAS_TOUCHSCREEN
            case 29000: // 15.11: 2.Configuration ---> Czas ---> UTC / PL (ENTER / kulka w prawo = wybierz)
            case 29001:
                displayShow(" CZAS>", String("Teraz: ") + (Utils::timePL() ? "PL (CET/CEST)" : "UTC"),
                            String(menuDisplay == 29000 ? "> " : "  ") + "UTC",
                            String(menuDisplay == 29001 ? "> " : "  ") + "PL (zima/lato auto)", "", lastLine);
                break;
            #ifdef HAS_WEBAPP
            case 29020: // 29.11: 2.Configuration ---> Moc LoRa ---> poziomy (ENTER / kulka w prawo = wybierz, * = obecna)
            case 29021:
            case 29022:
            case 29023:
            case 29024: {
                static const char* mw[LoRa_Utils::MOC_POZIOMOW] = {"10 mW", "25 mW", "50 mW", "100 mW", "160 mW"};
                String o[LoRa_Utils::MOC_POZIOMOW];
                for (int i = 0; i < LoRa_Utils::MOC_POZIOMOW; i++) {
                    const int p = LoRa_Utils::MOC_POZIOMY[i];
                    o[i] = String(menuDisplay - 29020 == i ? "> " : "  ") + String(p) + " dBm (" + mw[i] + ")" +
                           (p == Config.loraTypes[loraIndex].power ? " *" : "");
                }
                const char* typ = loraIndex == 0 ? "EU" : loraIndex == 1 ? "PL" : loraIndex == 2 ? "UK" : "US";
                displayShow(String(" MOC LORA ") + typ + ">", o[0], o[1], o[2], o[3], o[4]);
                break;
            }
            case 29030: // 29.11 (uzytkownik): 2.Configuration ---> Kulka ---> Zawsze / Tylko pisanie (* = obecne)
            case 29031: {
                const bool on = JOYSTICK_Utils::typingOnly();
                displayShow(" KULKA>", String(menuDisplay == 29030 ? "> " : "  ") + "Zawsze" + (on ? "" : " *"),
                            String(menuDisplay == 29031 ? "> " : "  ") + "Tylko pisanie" + (on ? " *" : ""),
                            "", "Tylko pisanie: ruch", "przy tekscie, klik zaw.");
                break;
            }
            #endif
            case 280:   // 2.Configuration ---> Dotyk ---> wl./wyl.
            case 281:   // 2.Configuration ---> Dotyk ---> kalibracja
                displayShow(" DOTYK>", String(menuDisplay == 280 ? "> " : "  ") + "Dotyk bez mapy (" + checkProcessActive(TOUCH_Utils::enabled()) + ")",
                            String(menuDisplay == 281 ? "> " : "  ") + "Kalibracja", "", "", lastLine);
                break;
            #endif
            case 230:   // 14.11: zmiana dopiero klawiszem (ENTER / kulka w prawo), zapis i restart - Bluetooth startuje tylko przy uruchomieniu
                displayShow("BLUETOOTH>", "", String("  Teraz: ") + (Config.bluetooth.active ? "WL" : "WYL"),
                            Config.bluetooth.active ? "> Wylacz + restart" : "> Wlacz + restart", "", lastLine);
                break;

            case 240:    // 2.Configuration ---> Status (14.11: wpisanie i nadanie)
            case 241: {
                String now = currentBeacon->status.length() ? currentBeacon->status.substring(0, 17) : String("(brak)");
                displayShow(" STATUS>", "Teraz: " + now, menuDisplay == 240 ? "> Napisz" : "  Napisz",
                            menuDisplay == 241 ? "> Wyslij teraz" : "  Wyslij teraz", "", lastLine);
                break;
            }
            case 2400:   // 2.Configuration ---> Status ---> Write
                displayShow("STATUS>", messageText.length() ? messageText : String("_"), "", "ENTER = zapisz+wyslij",
                            "<Wstecz  (" + String(messageText.length()) + "/62)", "");     // tekst do 3 wierszy, nad przyciskami
                break;

            case 250:    // 2.Configuration ---> Sound (14.11: dzwieki trackera przez glosnik)
            case 251:
            case 252:
            case 253:
            case 254:
            case 255: {
                const char* names[6] = {"Dzwieki", "Przy nadaniu", "Wiadomosc", "Nowa stacja", "Slaba bateria", "Przy starcie"};
                const bool vals[6] = {Config.notification.buzzerActive, Config.notification.txBeep, Config.notification.messageRxBeep,
                                      Config.notification.stationBeep, Config.notification.lowBatteryBeep, Config.notification.bootUpBeep};
                int sel = menuDisplay - 250;
                #if defined(TTGO_T_DECK_PLUS) || defined(TTGO_T_DECK_GPS)
                    const int rows = 5;                 // 14.11: bez podpowiedzi - 5 pozycji
                #else
                    const int rows = 4;
                #endif
                int first = sel - 1 < 0 ? 0 : (sel - 1 > 6 - rows ? 6 - rows : sel - 1);
                String o[5];
                for (int i = 0; i < rows; i++) {
                    int k = first + i;
                    o[i] = String(k == sel ? "> " : "  ") + names[k] + " (" + (vals[k] ? "WL" : "WYL") + ")";
                }
                displayShow(" DZWIEK>", o[0], o[1], o[2], o[3], rows == 5 ? o[4] : lastLine);
                break;
            }

            case 260:   // 2.Configuration ---> Reboot
                if (keyDetected) {
                    displayShow(" RESTART?", "","Potwierdz restart...","","","<Wstecz Enter=OK");
                } else {
                    displayShow(" RESTART?", "brak klawiatury"," Uzyj przycisku RST","aby zrestartowac","",lastLine);
                }
                break;
            case 270:   // 2.Configuration ---> Power Off
                displayShow("WYLACZYC?", "","Potwierdz wylaczenie","","","<Wstecz Enter/>=OK");
                break;

//////////
            case 30:     // 3. Reports : Wx Report
                displayShow(" RAPORTY >","> 1.Pogoda (Wx)", "  2.Szpital QTH", "  3.Policja QTH", "  4.Straz pozarna QTH", lastLine);
                break;
            case 31:     // 3. Reports : Nearest Hospital
                displayShow(" RAPORTY >","  1.Pogoda (Wx)", "> 2.Szpital QTH", "  3.Policja QTH", "  4.Straz pozarna QTH", lastLine);
                break;
            case 32:     // 3. Reports : Nearest Police Station
                displayShow(" RAPORTY >","  1.Pogoda (Wx)", "  2.Szpital QTH", "> 3.Policja QTH", "  4.Straz pozarna QTH", lastLine);
                break;
            case 33:     // 3. Reports : Nearest Fire Station
                displayShow(" RAPORTY >","  1.Pogoda (Wx)", "  2.Szpital QTH", "  3.Policja QTH", "> 4.Straz pozarna QTH", lastLine);
                break;

            case 300:
                // waiting for Report
                break;

//////////
            case 40:    //4.Stations ---> Packet Decoder
                displayShow(" STACJE>", "", "> Dekoder pakietow", "  Stacje w poblizu", "", "<Wstecz");
                break;
            case 41:    //4.Stations ---> Near By Stations
                displayShow(" STACJE>", "", "  Dekoder pakietow", "> Stacje w poblizu", "", "<Wstecz");
                break;

            case 400: {  //4.Stations ---> Packet Decoder
                // 14.11 (uzytkownik): + czytelny komentarz z ramki (pogoda, PHG, radio...); RSSI/SNR w naglowku
                const APRSPacket& p = lastReceivedPacket;
                if (p.sender != currentBeacon->callsign || MSG_Utils::ownShown()) {     // Moje ramki WL: tez wlasne
                    String head = padForDisplay(p.sender) + p.symbol + " " + String(p.rssi) + "/" + String(p.snr, 1);
                    String rows[6];
                    int n = 0;
                    String pathRow = p.path.length() ? String(p.path.length() > 16 ? "P:" : "PATH: ") + p.path : String("PATH: bezposrednio");
                    APRS_COMMENT::Weather wx;
                    String wxData;
                    bool wxPos  = p.type == 0 && APRS_COMMENT::parseWeather(p.payload, p.symbol, p.course, p.speed, wx);
                    bool wxNoPos = !wxPos && p.type == 6 && APRS_COMMENT::positionlessWeather(p.payload, wxData) &&
                                   APRS_COMMENT::parseWeather(wxData, "_", 0, 0, wx);
                    String dRow;
                    if (p.type == 0 || p.type == 4) {
                        double distanceKm = TinyGPSPlus::distanceBetween(gps.location.lat(), gps.location.lng(), p.latitude, p.longitude) / 1000.0;
                        double courseTo   = TinyGPSPlus::courseTo(gps.location.lat(), gps.location.lng(), p.latitude, p.longitude);
                        dRow = gps.location.isValid() ? "D:" + String(distanceKm) + "km    " + String(courseTo, 0) : String("D: brak pozycji GPS");
                    }
                    if (wxPos || wxNoPos) {                     // stacja pogodowa: pogoda zamiast kursu/predkosci (to byl wiatr)
                        String t;
                        if (wx.tempC > -900) t += String(wx.tempC, 1) + "C";
                        if (wx.hum >= 0) t += String(t.length() ? " " : "") + String(wx.hum) + "%";
                        if (wx.hPa > 0) t += String(t.length() ? " " : "") + String(wx.hPa, 1) + "hPa";
                        rows[n++] = t.length() ? t : String("-------POGODA-------");
                        String w = APRS_COMMENT::windText(wx);
                        if (w.length()) rows[n++] = "wiatr " + w;
                        String r;
                        if (wx.rain1hMm >= 0) r += "1h:" + String(wx.rain1hMm, 1);
                        if (wx.rain24hMm >= 0) r += String(r.length() ? " " : "") + "24h:" + String(wx.rain24hMm, 1);
                        if (r.length()) rows[n++] = "opad " + r + "mm";
                        else if (wx.rainMidMm >= 0) rows[n++] = "opad od 0:00 " + String(wx.rainMidMm, 1) + "mm";
                        if (dRow.length()) rows[n++] = dRow;
                        rows[n++] = pathRow;
                        wrapRows(wx.rest, rows, n, 6);
                    } else if (p.type == 0 || p.type == 4) {    // gps and Mic-E gps
                        char bufferCourseSpeedAltitude[24];
                        sprintf(bufferCourseSpeedAltitude, "A=%04dm %3dkm/h %3d", p.altitude, p.speed, p.course);
                        rows[n++] = "GPS " + String(p.latitude, 3) + " " + String(p.longitude, 3);
                        rows[n++] = String(bufferCourseSpeedAltitude);
                        rows[n++] = dRow;
                        rows[n++] = pathRow;
                        wrapRows(APRS_COMMENT::readable(p.payload, p.symbol, p.type, p.course, p.speed, false), rows, n, 6);
                    } else if (p.type == 1) {                   // message
                        rows[n++] = "ADRESAT: " + p.addressee;
                        wrapRows("WIAD: " + p.payload, rows, n, 6);
                    } else if (p.type == 2) {                   // status
                        rows[n++] = "-------STATUS-------";
                        wrapRows(p.payload, rows, n, 6);
                    } else if (p.type == 3) {                   // telemetry
                        rows[n++] = "-----TELEMETRIA-----";
                        wrapRows(p.payload, rows, n, 6);
                    } else if (p.type == 5) {                   // object: nazwa + czytelny komentarz
                        rows[n++] = "OBIEKT: " + p.payload.substring(0, 9);
                        int ps = 17;                            // nazwa (9) + '*'/'_' + czas (7)
                        if ((int)p.payload.length() > ps + 13) {
                            bool unc = isDigit(p.payload[ps]);
                            String sym = p.payload.substring(ps + (unc ? 18 : 9), ps + (unc ? 19 : 10));
                            wrapRows(APRS_COMMENT::readable(p.payload.substring(ps + (unc ? 19 : 13)), sym, 5, 0, 0), rows, n, 6);
                        }
                    } else {                                    // inny pakiet: dane ramki
                        rows[n++] = "-----INNY PAKIET----";
                        int c = p.payload.indexOf(':');
                        wrapRows(c >= 0 ? p.payload.substring(c + 1) : p.payload, rows, n, 6);
                    }
                    showRows(head, rows, n);
                }
                break;
            }
            case 410:    //4.Stations ---> Near By Stations
                if (STATION_Utils::getNearStation(0).length() == 0) {     // 14.11: pusta lista - dlaczego
                    displayShow(" W POBLIZU>", "", gps.location.isValid() ? "  (brak stacji)" : "  (czekam na GPS)", "", "", "<Wstecz");
                } else {
                    displayShow(" W POBLIZU>", STATION_Utils::getNearStation(0), STATION_Utils::getNearStation(1), STATION_Utils::getNearStation(2), STATION_Utils::getNearStation(3), "<Wstecz");
                }
                break;

//////////
            case 50:    // 5.Winlink MENU
                if (winlinkStatus == 5) {
                    menuDisplay = 5000;
                } else {
                    displayShow(" WINLINK>", "> Zaloguj" , "  Czytaj zapisane(" + String(MSG_Utils::getNumWLNKMails()) + ")", "  Usun zapisane", "  Koment. WLNK (" + checkProcessActive(winlinkCommentState) + ")" , lastLine);
                }
                break;
            case 51:    // 5.Winlink
                displayShow(" WINLINK>", "  Zaloguj" , "> Czytaj zapisane(" + String(MSG_Utils::getNumWLNKMails()) + ")", "  Usun zapisane", "  Koment. WLNK (" + checkProcessActive(winlinkCommentState) + ")" , lastLine);
                break;
            case 52:    // 5.Winlink
                displayShow(" WINLINK>", "  Zaloguj" , "  Czytaj zapisane(" + String(MSG_Utils::getNumWLNKMails()) + ")", "> Usun zapisane", "  Koment. WLNK (" + checkProcessActive(winlinkCommentState) + ")" , lastLine);
                break;
            case 53:    // 5.Winlink
                displayShow(" WINLINK>", "  Zaloguj" , "  Czytaj zapisane(" + String(MSG_Utils::getNumWLNKMails()) + ")", "  Usun zapisane", "> Koment. WLNK (" + checkProcessActive(winlinkCommentState) + ")" , lastLine);
                break;

            case 500:    // 5.Winlink ---> Login
                displayShow(" WINLINK>", "" , "Logowanie ...", "Wyzwanie -> czekam", "" , "");
                break;
            case 501:    // 5.Winlink ---> Login
                displayShow(" WINLINK>", "" , "Logowanie ...", "Wyzwanie -> wyslane", "" , "");
                break;
            case 502:    // 5.Winlink ---> Login
                displayShow(" WINLINK>", "" , "Logowanie ...", "Wyzwanie -> ack ...", "" , "");
                break;

            case 5000:   // WINLINK: List Pend. Mail //
                displayShow("WLNK MENU>", "  Napisz mail" , "> Oczekujace maile", "  Pobrane maile", "  Czytaj mail   (R#)", MENU5("  Odpowiedz     (Y#)"));
                break;

            case 5010:    // WINLINK: Downloaded Mails //
                displayShow("WLNK MENU>", "  Oczekujace maile", "> Pobrane maile", "  Czytaj mail   (R#)", "  Odpowiedz     (Y#)", MENU5("  Przekaz mail  (F#)"));
                break;
            case 50100:    // WINLINK: Downloaded Mails //
                displayShow(" WINLINK>", "" , "> Czytaj zapisane(" + String(MSG_Utils::getNumWLNKMails()) + ")", "  Usun zapisane", "" , lastLine);
                break;
            case 50101:    // WINLINK: czytanie maili (14.11): wszystkie linie zawiniete, gora/dol przewija, za koncem wyjscie
                {
                    std::vector<String> rows;
                    wlnkRows(rows);
                    int n = rows.size(), first = messagesIterator;
                    if (first >= n) first = n > 0 ? n - 1 : 0;
                    String r[5];
                    for (int i = 0; i < 5; i++) r[i] = first + i < n ? rows[first + i] : String("");
                    int last = first + 5 < n ? first + 5 : n;
                    displayShow("MAIL " + String(n ? first + 1 : 0) + "-" + String(last) + "/" + String(n), r[0], r[1], r[2], r[3], r[4]);
                }
                break;
            case 50110:    // WINLINK: Downloaded Mails //
                displayShow(" WINLINK>", "" , "  Czytaj zapisane(" + String(MSG_Utils::getNumWLNKMails()) + ")", "> Usun zapisane", "" , lastLine);
                break;
            case 50111:    // WINLINK: Downloaded Mails //
                displayShow("WLNK USUN>", "", "  USUNAC WSZYSTKIE?", "", "", " Potwierdz: dlugo/'>'");
                break;

            case 5020:    // WINLINK: Read Mail //
                displayShow("WLNK MENU>", "  Pobrane maile", "> Czytaj mail   (R#)", "  Odpowiedz     (Y#)", "  Przekaz mail  (F#)", MENU5("  Usun mail     (K#)"));
                break;
            case 5021:
                displayShow("WLNK CZYTAJ>", "", "    CZYTAJ MAIL NR " + winlinkMailNumber, "", "", "<Wstecz        Enter>");
                break;

            case 5030:    // WINLINK: Reply Mail //
                displayShow("WLNK MENU>", "  Czytaj mail   (R#)", "> Odpowiedz     (Y#)", "  Przekaz mail  (F#)", "  Usun mail     (K#)", MENU5("  Menu aliasow"));
                break;
            case 5031:
                displayShow("WLNK ODPOWIEDZ", "", "   ODPOWIEDZ NR " + winlinkMailNumber , "", "", "<Wstecz        Enter>");
                break;

            case 5040:    // WINLINK: Foward Mail //
                displayShow("WLNK MENU>", "  Odpowiedz     (Y#)", "> Przekaz mail  (F#)", "  Usun mail     (K#)", "  Menu aliasow", MENU5("  Wyloguj"));
                break;
            case 5041:    // WINLINK: Forward Mail //
                displayShow("WLNK PRZEKAZ>", "", "  PRZEKAZ MAIL NR " + winlinkMailNumber , "", "", "<Wstecz        Enter>");
                break;
            case 5042:    // WINLINK: Forward Mail //
                displayShow("WLNK PRZEKAZ>", "  PRZEKAZ MAIL NR " + winlinkMailNumber , "Do = " + winlinkAddressee, "", "", "<Wstecz        Enter>");
                break;

            case 5050:    // WINLINK: Delete Mail //
                displayShow("WLNK MENU>", "  Przekaz mail  (F#)", "> Usun mail     (K#)", "  Menu aliasow", "  Wyloguj", MENU5("  Napisz mail"));
                break;
            case 5051:    // WINLINK: Delete Mail //
                displayShow("WLNK USUN>", "", "   USUN MAIL NR "  + winlinkMailNumber, "", "", "<Wstecz        Enter>");
                break;

            case 5060:    // WINLINK: Alias Menu //
                displayShow("WLNK MENU>", "  Usun mail     (K#)", "> Menu aliasow", "  Wyloguj", "  Napisz mail", MENU5("  Oczekujace maile"));
                break;
            case 5061:    // WINLINK: Alias Menu : Create Alias //
                displayShow("WLNK ALIAS", "> Utworz alias" , "  Usun alias ", "  Lista aliasow", "", lastLine);
                break;
            case 50610:   // WINLINK: Alias Menu : Create Alias //
                displayShow("WLNK ALIAS", "", "Alias do utworzenia", "     -> " + winlinkAlias, "", "<Wstecz        Enter>");
                break;
            case 50611:   // WINLINK: Alias Menu : Create Alias //
                displayShow("WLNK ALIAS", "", "      " + winlinkAlias + " =", winlinkAliasComplete, "", "<Wstecz        Enter>");
                break;
            case 5062:    // WINLINK: Alias Menu : Delete Alias //
                displayShow("WLNK ALIAS", "  Utworz alias" , "> Usun alias ", "  Lista aliasow", "", lastLine);
                break;
            case 50620:   // WINLINK: Alias Menu : Delete Alias //
                displayShow("WLNK ALIAS", "Alias do usuniecia", "", "     -> " + winlinkAlias, "", "<Wstecz        Enter>");
                break;
            case 5063:    // WINLINK: Alias Menu : List Alias//
                displayShow("WLNK ALIAS", "  Utworz alias" , "  Usun alias ", "> Lista aliasow", "", lastLine);
                break;

            case 5070:    // WINLINK: Log Out MAIL //
                displayShow("WLNK MENU>", "  Menu aliasow", "> Wyloguj", "  Napisz mail", "  Oczekujace maile", MENU5("  Pobrane maile"));
                break;

            case 5080:    // WINLINK: WRITE MAIL //
                displayShow("WLNK MENU>", "  Wyloguj", "> Napisz mail", "  Oczekujace maile", "  Pobrane maile", MENU5("  Czytaj mail   (R#)"));
                break;
            case 5081:    // WINLINK: WRITE MAIL: Addressee //
                #ifdef HAS_TFT
                    #if defined(HELTEC_WIRELESS_TRACKER)
                        displayShow("WLNK POCZTA>", "   --- Adresat ---", "-> " + winlinkAddressee, "<Wstecz             Enter>", "", "");
                    #else   // T-Deck?
                        displayShow("WLNK POCZTA>", "   --- Adresat ---", "-> " + winlinkAddressee, "<Wstecz         Enter>", "", "");
                    #endif
                #else
                    displayShow("WLNK POCZTA>", "--- Adresat ---", "-> " + winlinkAddressee, "", "", "<Wstecz        Enter>");
                #endif
                break;
            case 5082:    // WINLINK: WRITE MAIL: Subject //
                #ifdef HAS_TFT
                    #if defined(HELTEC_WIRELESS_TRACKER)
                        displayShow("WLNK POCZTA>", "   --- Temat ---", "-> " + winlinkSubject, "<Wstecz             Enter>", "", "");
                    #else   // T-Deck?
                        displayShow("WLNK POCZTA>", "   --- Temat ---", "-> " + winlinkSubject, "<Wstecz         Enter>", "", "");
                    #endif
                #else
                    displayShow("WLNK POCZTA>", "--- Temat ---", "-> " + winlinkSubject, "", "", "<Wstecz        Enter>");
                #endif
                break;
            case 5083:    // WINLINK: WRITE MAIL: Body //
                if (winlinkBody.length() <= 67) {
                    #ifdef HAS_TFT
                        #if defined(HELTEC_WIRELESS_TRACKER)
                            displayShow("WLNK POCZTA>", "-- Tresc (dlugosc =" + String(winlinkBody.length()) + ")", "-> " + winlinkBody, "<Wyczysc            Enter>", "", "");
                        #else   // T-Deck
                            displayShow("WLNK POCZTA>", "-- Tresc (dlugosc =" + String(winlinkBody.length()) + ")", "-> " + winlinkBody, "<Wyczysc        Enter>", "", "");
                        #endif
                    #else
                        displayShow("WLNK POCZTA>", "-- Tresc (dlugosc =" + String(winlinkBody.length()) + ")", "-> " + winlinkBody, "", "", "<Wyczysc       Enter>");
                    #endif
                } else {
                    #ifdef HAS_TFT
                        #if defined(HELTEC_WIRELESS_TRACKER)
                            displayShow("WLNK POCZTA>", "-- Za dluga tresc = " + String(winlinkBody.length()), "-> " + winlinkBody, "<Wyczysc", "", "");
                        #else   // T-Deck
                            displayShow("WLNK POCZTA>", "-- Za dluga tresc = " + String(winlinkBody.length()), "-> " + winlinkBody, "<Wyczysc", "", "");
                        #endif
                    #else
                        displayShow("WLNK POCZTA>", "-- Za dluga tresc = " + String(winlinkBody.length()), "-> " + winlinkBody, "", "", "<Wyczysc");
                    #endif
                }
                break;
            case 5084:    // WINLINK: WRITE MAIL: End Mail? //
                displayShow("WLNK POCZTA>", "", "> Zakoncz mail", "  Jeszcze 1 linia", "", "    Gora/Dol Wybierz>");
                break;
            case 5085:    // WINLINK: WRITE MAIL: One More Line(Body) //
                displayShow("WLNK POCZTA>", "", "  Zakoncz mail", "> Jeszcze 1 linia", "", "    Gora/Dol Wybierz>");
                break;

                // validar winlinkStatus = 0
                // check si no esta logeado o si

//////////
            case 60:    // 6. Extras ---> Send Email with GPS info / Digipeater / S.O.S. / Beacon + Comment / Flashlight
            case 61:
            case 62:
            case 63:
            case 64:
            #ifdef HAS_GPSINFO
            case 65:    // 14.11: Informacje GPS
            #endif
            #ifdef HAS_WIFIBT
            case 66:    // 15.11: Analizator WiFi
            case 67:    // 15.11: Analizator BT
            #endif
            #if defined(HAS_ISM) && defined(APPS_IN_EXTRAS)
            case 68:    // 15.11: Dekoder ISM
            case 69:    // MAPA
            case 70:    // POCSAG
            case 71:    // GLOS
            case 72:    // WIDMO
            #endif
            #if defined(HAS_RADIO70) && defined(HAS_ISM) && defined(APPS_IN_EXTRAS)
            case 73:    // 18.11 (uzytkownik): Radio70 z menu glownego do Dodatkow
            #endif
            #if defined(HAS_SSTV) && defined(HAS_RADIO70) && defined(HAS_ISM) && defined(APPS_IN_EXTRAS)
            case 74:    // 18.11 (uzytkownik): SSTV
            #endif
            #if defined(HAS_GAME) && defined(HAS_SSTV) && defined(HAS_RADIO70) && defined(HAS_ISM) && defined(APPS_IN_EXTRAS)
            case 75:    // 20.11 (uzytkownik): Wyscigi
            #endif
            #if defined(HAS_MESH) && defined(HAS_GAME) && defined(HAS_SSTV) && defined(HAS_RADIO70) && defined(HAS_ISM) && defined(APPS_IN_EXTRAS)
            case 76:    // 20.11 (uzytkownik): Mesh - Meshtastic + MeshCore
            #endif
            #if defined(HAS_SAT) && defined(HAS_MESH) && defined(HAS_GAME) && defined(HAS_SSTV) && defined(HAS_RADIO70) && defined(HAS_ISM) && defined(APPS_IN_EXTRAS)
            case 77:    // 21.11 (uzytkownik): Satelity - przeloty, Doppler, SSTV
            #endif
            #if defined(HAS_APRS2) && defined(HAS_SAT) && defined(APPS_IN_EXTRAS)
            case 78:    // 21.11 (uzytkownik): APRS 2m - dekoder AX.25
            #endif
            #if defined(HAS_RADIO2M) && defined(HAS_APRS2) && defined(HAS_SAT) && defined(APPS_IN_EXTRAS)
            case 79:    // 21.11 (uzytkownik): Radio 2m - odbior FM (bez nadawania)
            #endif
            {
                #if defined(HAS_GPSINFO) && defined(HAS_WIFIBT) && defined(HAS_ISM) && defined(APPS_IN_EXTRAS) && defined(HAS_RADIO70) && defined(HAS_SSTV) && defined(HAS_GAME) && defined(HAS_MESH) && defined(HAS_SAT) && defined(HAS_APRS2) && defined(HAS_RADIO2M)
                    const int n = 20;
                #elif defined(HAS_GPSINFO) && defined(HAS_WIFIBT) && defined(HAS_ISM) && defined(APPS_IN_EXTRAS) && defined(HAS_RADIO70) && defined(HAS_SSTV) && defined(HAS_GAME) && defined(HAS_MESH) && defined(HAS_SAT) && defined(HAS_APRS2)
                    const int n = 19;
                #elif defined(HAS_GPSINFO) && defined(HAS_WIFIBT) && defined(HAS_ISM) && defined(APPS_IN_EXTRAS) && defined(HAS_RADIO70) && defined(HAS_SSTV) && defined(HAS_GAME) && defined(HAS_MESH) && defined(HAS_SAT)
                    const int n = 18;
                #elif defined(HAS_GPSINFO) && defined(HAS_WIFIBT) && defined(HAS_ISM) && defined(APPS_IN_EXTRAS) && defined(HAS_RADIO70) && defined(HAS_SSTV) && defined(HAS_GAME) && defined(HAS_MESH)
                    const int n = 17;
                #elif defined(HAS_GPSINFO) && defined(HAS_WIFIBT) && defined(HAS_ISM) && defined(APPS_IN_EXTRAS) && defined(HAS_RADIO70) && defined(HAS_SSTV) && defined(HAS_GAME)
                    const int n = 16;
                #elif defined(HAS_GPSINFO) && defined(HAS_WIFIBT) && defined(HAS_ISM) && defined(APPS_IN_EXTRAS) && defined(HAS_RADIO70) && defined(HAS_SSTV)
                    const int n = 15;
                #elif defined(HAS_GPSINFO) && defined(HAS_WIFIBT) && defined(HAS_ISM) && defined(APPS_IN_EXTRAS) && defined(HAS_RADIO70)
                    const int n = 14;
                #elif defined(HAS_GPSINFO) && defined(HAS_WIFIBT) && defined(HAS_ISM) && defined(APPS_IN_EXTRAS)
                    const int n = 13;
                #elif defined(HAS_GPSINFO) && defined(HAS_WIFIBT)
                    const int n = 8;
                #elif defined(HAS_GPSINFO)
                    const int n = 6;
                #else
                    const int n = 5;
                #endif
                auto item = [](int k) -> String {
                    switch (k) {
                        case 0:  return "Wyslij e-mail(GPS)";
                        case 1:  return "Digipeater    (" + checkProcessActive(digipeaterActive) + ")";
                        case 2:  return "S.O.S.        (" + checkProcessActive(sosActive) + ")";
                        case 3:  return "Beacon+komentarz";
                        case 4:  return "Latarka       (" + checkProcessActive(flashlight) + ")";
                        case 6:  return "Analizator WiFi";
                        case 7:  return "Analizator BT";
                        case 8:  return "Dekoder ISM";
                        case 9:  return "Mapa";
                        case 10: return "Pocsag";
                        case 11: return "Glos";
                        case 12: return "Widmo";
                        case 13: return "Radio70 (FM 70 cm)";
                        case 14: return "SSTV (obrazy)";
                        case 15: return "Wyscigi (radio)";
                        case 16: return "Mesh (MT+MeshCore)";
                        case 17: return "Satelity (SSTV)";
                        case 18: return "APRS 2m (AX.25)";
                        case 19: return "Radio 2m (odbior)";
                        default: return "Informacje GPS";
                    }
                };
                int cur = menuDisplay - 60;
                displayShow(" DODATKI>", "  " + item((cur + n - 1) % n), "> " + item(cur), "  " + item((cur + 1) % n),
                            "  " + item((cur + 2) % n), MENU5("  " + item((cur + 3) % n)));
                break;
            }

            case 630:
                if (keyDetected) {
                    if (messageText.length() <= 67) {
                        String lengthStr = (messageText.length() < 10) ? "0" + String(messageText.length()) : String(messageText.length());
                        displayShow(" KOMENTARZ>", "Wyslij ten komentarz", "w nast. beaconie GPS:", messageText, "", "<Wstecz (" + lengthStr + ")   Enter>");
                    } else {
                        displayShow(" KOMENTARZ>", "Za dlugi komentarz! ", "Za dlugi komentarz:" + messageText, "", "", "<Wstecz (" + String(messageText.length()) + ")>");
                    }
                } else {
                    displayShow(" KOMENTARZ>", "Brak klawiatury", "", "", "", lastLine);
                }
                break;

//////////
            case 9200:  // 14.11: INFO ekranu glownego (klawisz I)
                INFO_Screen::show(INFO_Screen::INFO_MAIN);
                break;
            case 9201:  // 21.11: INFO ekranu glownego, strona 2 (menu, dotyk, konfiguracja)
                INFO_Screen::show(INFO_Screen::INFO_MAIN2);
                break;
            case 9000:  //  9. multiPress Menu ---> Turn ON WiFi AP
            case 9001: {
                #ifdef HAS_WEBAPP               // 22.11: strona WWW w tle (wlacz / wylacz, siec i adres gdy dziala)
                    const bool ww = WEBAPP_Utils::active();
                    displayShow(" KONFIG>", String(menuDisplay == 9000 ? "> " : "  ") + "Wylacz tracker",
                                String(menuDisplay == 9001 ? "> " : "  ") + (ww ? "Strona WWW: wylacz" :
                                    WEBAPP_Utils::starting() ? "Strona WWW: lacze" : "Strona WWW: wlacz"),
                                ww ? "  WiFi " + WEBAPP_Utils::ssid() : String(""),
                                ww ? "  " + (WEBAPP_Utils::lanIP().length() ? WEBAPP_Utils::lanIP() : String("192.168.4.1")) : String(""),
                                lastLine);
                #else
                    displayShow(" KONFIG>", String(menuDisplay == 9000 ? "> " : "  ") + "Wylacz tracker",
                                String(menuDisplay == 9001 ? "> " : "  ") + "Konfig. WiFi AP", "", "", lastLine);
                #endif
                break;
            }


//////////
            case 0:       ///////////// MAIN MENU //////////////
                String hdopState, firstRowMainMenu, secondRowMainMenu, thirdRowMainMenu, fourthRowMainMenu, fifthRowMainMenu, sixthRowMainMenu;
                #if defined(TTGO_T_DECK_GPS) || defined(TTGO_T_DECK_PLUS)
                    mainCourseDeg = -1.0f;          // 15.11: strzalka kursu tylko gdy wiersz z kursem i ruch
                #endif

                firstRowMainMenu = currentBeacon->callsign;
                if (Config.display.showSymbol) {
                    firstRowMainMenu = padForDisplay(firstRowMainMenu);
                    if (!symbolAvailable) {
                        firstRowMainMenu += currentBeacon->symbol;
                    }
                }

                if (disableGPS) {
                    secondRowMainMenu = "";
                    thirdRowMainMenu = "    LoRa APRS TNC";
                    fourthRowMainMenu = "";
                } else {
                    const auto time_now = now();
                    secondRowMainMenu = Utils::createDateString(Utils::toLocal(time_now)) + "   " + Utils::createTimeString(Utils::toLocal(time_now));
                    if (time_now % 10 < 5 && gps.satellites.value() == 0) {     // 16.11 (uzytkownik): bez GPS jak dotad;
                        thirdRowMainMenu = "CZEKAM NA GPS:";                     // z GPS tylko lokator (wspolrzedne sa wyzej)
                    } else {
                        thirdRowMainMenu = String(Utils::getMaidenheadLocator(gps.location.lat(), gps.location.lng(), 8));
                        thirdRowMainMenu += " LoRa[";
                        switch (loraIndex) {
                            case 0: thirdRowMainMenu += "Eu]"; break;
                            case 1: thirdRowMainMenu += "PL]"; break;
                            case 2: thirdRowMainMenu += "UK]"; break;
                            case 3: thirdRowMainMenu += "US]"; break;
                        }
                    }

                    for (int i = thirdRowMainMenu.length(); i < 18; i++) {
                        thirdRowMainMenu += " ";
                    }

                    if (gps.hdop.hdop() > 5) {
                        hdopState = "X";
                    } else if (gps.hdop.hdop() > 2 && gps.hdop.hdop() < 5) {
                        hdopState = "-";
                    } else if (gps.hdop.hdop() <= 2) {
                        hdopState = "+";
                    }

                    const int sv = satsShown();                     // 16.11: prawdziwa liczba (GGA ucina do 12)
                    if (sv <= 9) thirdRowMainMenu += " ";
                    if (gpsIsActive) {
                        thirdRowMainMenu += String(sv);
                        thirdRowMainMenu += hdopState;
                    } else {
                        thirdRowMainMenu += "--";
                    }

                    String fourthRowAlt = String(gps.altitude.meters(),0);
                    fourthRowAlt.trim();
                    for (int a = fourthRowAlt.length(); a < 4; a++) {
                        fourthRowAlt = " " + fourthRowAlt;
                    }
                    String fourthRowSpeed = String(gps.speed.kmph(),0);
                    fourthRowSpeed.trim();
                    for (int b = fourthRowSpeed.length(); b < 3; b++) {
                        fourthRowSpeed = " " + fourthRowSpeed;
                    }
                    String fourthRowCourse = String(gps.course.deg(),0);
                    if (fourthRowSpeed == "  0") {
                        fourthRowCourse = "---";
                    } else {
                        fourthRowCourse.trim();
                        for (int c = fourthRowCourse.length(); c < 3; c++) {
                            fourthRowCourse = "0" + fourthRowCourse;
                        }
                    }
                    fourthRowMainMenu = "A=";
                    fourthRowMainMenu += fourthRowAlt;
                    fourthRowMainMenu += "m  ";
                    fourthRowMainMenu += fourthRowSpeed;
                    fourthRowMainMenu += "km/h  ";
                    fourthRowMainMenu += fourthRowCourse;
                    #if defined(TTGO_T_DECK_GPS) || defined(TTGO_T_DECK_PLUS)
                        mainCourseRow = fourthRowMainMenu;      // 15.11: strzalka za stopniami (display.cpp)
                        if (fourthRowCourse != "---") mainCourseDeg = (float)gps.course.deg();
                    #endif
                    if (Config.telemetry.active && (time_now % 10 < 5) && wxModuleType != 0) {
                        fourthRowMainMenu = WX_Utils::readDataSensor(1);
                    }
                    if (MSG_Utils::getNumWLNKMails() > 0) {
                        fourthRowMainMenu = "** WLNK MAIL: ";
                        fourthRowMainMenu += String(MSG_Utils::getNumWLNKMails());
                        fourthRowMainMenu += " **";
                    }
                    if (MSG_Utils::getUnreadAPRS() > 0) {        // 20.11: tylko nieprzeczytane (Wiadomosci -> Oznacz przeczytane)
                        fourthRowMainMenu = "*** NOWE WIAD.: ";
                        fourthRowMainMenu += String(MSG_Utils::getUnreadAPRS());
                        fourthRowMainMenu += " ***";
                    }
                    if (!gpsIsActive) {
                        fourthRowMainMenu = "*** GPS  SLEEPING ***";
                    }
                }

                if (showHumanHeading) {
                    fifthRowMainMenu = GPS_Utils::getCardinalDirection(gps.course.deg());
                } else {
                    fifthRowMainMenu = "OSTATNI Rx = ";
                    fifthRowMainMenu += MSG_Utils::getLastHeardTracker();
                }

                if (batteryConnected) {
                    String batteryVoltage = BATTERY_Utils::getBatteryInfoVoltage();
                    #if defined(TTGO_T_Beam_V0_7) || defined(TTGO_LORA32_V2_1_GPS) || defined(TTGO_LORA32_V2_1_915_GPS) || defined(TTGO_LORA32_V2_1_TNC) || defined(TTGO_LORA32_V2_1_915_TNC) || defined(HELTEC_V2_GPS) || defined(HELTEC_V2_GPS_915) || defined(HELTEC_V2_TNC) || defined(HELTEC_V3_GPS) || defined(HELTEC_V3_TNC) || defined(HELTEC_V3_2_GPS) || defined(HELTEC_V3_2_TNC) || defined(HELTEC_WIRELESS_TRACKER) || defined(HELTEC_WSL_V3_GPS_DISPLAY) || defined(HELTEC_WSL_V3_TNC) || defined(TTGO_T_DECK_GPS) || defined(TTGO_T_DECK_PLUS) || defined(TTGO_T_DECK_PRO) || defined(LIGHTTRACKER_PLUS_1_0) || defined(TTGO_LORA32_T3S3_V1_2_GPS) || defined(TTGO_T_BEAM_1W) || defined(Hydra_1W_LoRa_E22_400M30S_GPS)
                        sixthRowMainMenu = "Bateria: ";
                        sixthRowMainMenu += batteryVoltage;
                        sixthRowMainMenu += "V   ";
                        sixthRowMainMenu += BATTERY_Utils::getPercentVoltageBattery(batteryVoltage.toFloat());
                        sixthRowMainMenu += "%";
                    #endif
                    #if defined(HAS_AXP192) || defined(HAS_AXP2101)
                        String batteryCharge = POWER_Utils::getBatteryInfoCurrent();
                        #ifdef HAS_AXP192
                            if (batteryCharge.toInt() == 0) {
                                sixthRowMainMenu = "Bateria pelna ";
                                sixthRowMainMenu += batteryVoltage;
                                sixthRowMainMenu += "V";
                            } else if (batteryCharge.toInt() > 0) {
                                sixthRowMainMenu = "Bat: ";
                                sixthRowMainMenu += batteryVoltage;
                                sixthRowMainMenu += "V (laduje)";
                            } else {
                                sixthRowMainMenu = "Bateria ";
                                sixthRowMainMenu += batteryVoltage;
                                sixthRowMainMenu += "V ";
                                sixthRowMainMenu += batteryCharge;
                                sixthRowMainMenu += "mA";
                            }
                        #endif
                        #ifdef HAS_AXP2101
                            if (Config.notification.lowBatteryBeep && !POWER_Utils::isCharging() && batteryCharge.toInt() < lowBatteryPercent) {
                                lowBatteryPercent = batteryCharge.toInt();
                                NOTIFICATION_Utils::lowBatteryBeep();
                                if (batteryCharge.toInt() < 6) {
                                    NOTIFICATION_Utils::lowBatteryBeep();
                                }
                            }
                            if (POWER_Utils::isCharging()) {
                                lowBatteryPercent = 21;
                            }
                            if (POWER_Utils::isCharging() && batteryCharge != "100") {
                                sixthRowMainMenu = "Bat: ";
                                sixthRowMainMenu += String(batteryVoltage);
                                sixthRowMainMenu += "V (laduje)";
                            } else if (!POWER_Utils::isCharging() && batteryCharge == "100") {
                                sixthRowMainMenu = "Bateria pelna ";
                                sixthRowMainMenu += String(batteryVoltage);
                                sixthRowMainMenu += "V";
                            } else {
                                sixthRowMainMenu = "Bateria  ";
                                sixthRowMainMenu += String(batteryVoltage);
                                sixthRowMainMenu += "V   ";
                                sixthRowMainMenu += batteryCharge;
                                sixthRowMainMenu += "%";
                            }
                        #endif
                    #endif
                } else {
                    sixthRowMainMenu = "Brak baterii";
                }
                displayShow(firstRowMainMenu,
                            secondRowMainMenu,
                            thirdRowMainMenu,
                            fourthRowMainMenu,
                            fifthRowMainMenu,
                            sixthRowMainMenu);
                break;
        }
    }

}