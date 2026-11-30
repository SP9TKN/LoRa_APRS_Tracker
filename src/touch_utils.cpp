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

#include "configuration.h"
#include "board_pinout.h"
#include "button_utils.h"
#include "touch_utils.h"
#ifdef HAS_GAME
    #include "game_utils.h"     // 20.11: Wyscigi
#endif
#ifdef HAS_MESH
    #include "mesh_utils.h"     // 20.11: Mesh
#ifdef HAS_APRS2
    #include "aprs2_utils.h"    // 21.11: APRS 2m
#endif
#endif
#ifdef HAS_SAT
    #include "sat_utils.h"      // 21.11: Satelity
#endif
#include "keyboard_utils.h"     // 15.11: blokada klawiatury (dotyk tez)
#include "display.h"            // touchCalibScreen (kalibracja dotyku), wiersze menu
#ifdef HAS_GPSINFO
    #include "gpsinfo_utils.h"
#endif
#ifdef HAS_WIFIBT
    #include "wifibt_utils.h"           // 15.11: Dodatki -> Analizator WiFi / BT
#endif
#include "joystick_utils.h"     // menu dotykiem: przeciagniecie = ruch kulki

extern bool flashlight;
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

#ifdef HAS_TOUCHSCREEN

    #define TOUCH_MODULES_GT911
    #include <TouchLib.h>
    #include <Preferences.h>
    #include <logger.h>
    extern logging::Logger  logger;
    extern bool             touchCalibActive;       // display.cpp: ekrany trackera wstrzymane w czasie kalibracji
    extern int              menuDisplay;

    extern Configuration    Config;
    extern uint8_t          touchModuleAddress;

    TouchLib    touch(Wire, BOARD_I2C_SDA, BOARD_I2C_SCL, 0x00);

    void (*lastCalledAction)() = nullptr;       // keep track of last calledAction from Touch

    extern      bool            sendUpdate;

    int16_t     xCalibratedMin  = 5;
    int16_t     xCalibratedMax  = 314;
    int16_t     yCalibratedMin  = 6;
    int16_t     yCalibratedMax  = 233;

    int16_t     xValueMax       = 320;
    int16_t     yValueMax       = 240;

    int         touchDebounce   = 300;
    uint32_t    lastTouchTime   = 0;

    int16_t     xlastValue      = 0;
    int16_t     ylastValue      = 0;

    extern int menuDisplay;
    extern uint32_t refreshDisplayTime;
    extern uint32_t menuTime;
    extern bool     displayState;
    extern uint32_t displayTime;
    extern uint32_t popupUntilMs;

    // Dotyk: tylko KROTKIE stukniecie (puszczone < 0,6 s) i tylko na ekranie glownym. Wczesniej kazde muskniecie
    // dolnej krawedzi ekranu (kciuk przy kulce) przelaczalo menu ("Menu" = wejdz/wyjdz, "Exit" = wyjdz),
    // wiec menu otwarte kulka zamykalo sie samo.
    bool        touchDown       = false;
    uint32_t    touchStartMs    = 0;
    uint32_t    touchSeenMs     = 0;
    uint32_t    touchPollMs     = 0;
    uint16_t    touchX          = 0;
    uint16_t    touchY          = 0;


    namespace TOUCH_Utils {

        void setup();
        uint32_t touchProbeMs = 0;

        void sendBeaconFromTouch() {
            if (menuDisplay == 0) sendUpdate = true;                // beacon tylko z ekranu glownego
        }

        void enterMenuFromTouch() {
            if (menuDisplay == 0) BUTTON_Utils::doublePress1();     // tylko wejscie, nigdy wyjscie
        }

        void exitFromTouch() {
            if (menuDisplay == 0) return;                           // wyjscie tylko z menu
            menuDisplay = 0;
            refreshDisplayTime = 0;
        }

        TouchButton touchButtons_0[] = {
            {30,  110,   0,  28, "Send",    1, sendBeaconFromTouch},    // Button Send  //drawButton(30,  210, 80, 28, "Send", 1);
            {125, 205,   0,  28, "Menu",    0, enterMenuFromTouch},     // Button Menu  //drawButton(125, 210, 80, 28, "Menu", 0);
            {210, 305,   0,  28, "Exit",    2, exitFromTouch}           // Button Exit  //drawButton(210, 210, 95, 28, "Exit", 2);
        };


        bool touchButtonPressed(int touchX, int touchY, int Xmin, int Xmax, int Ymin, int Ymax) {
            return (touchX >= (Xmin - 5) && touchX <= (Xmax + 5) && touchY >= (Ymin - 5) && touchY <= (Ymax + 5));
        }

        void checkLiveButtons(uint16_t x, uint16_t y) {
            for (int i = 0; i < sizeof(touchButtons_0) / sizeof(touchButtons_0[0]); i++) {
                if (touchButtonPressed(x, y, touchButtons_0[i].Xmin, touchButtons_0[i].Xmax, touchButtons_0[i].Ymin, touchButtons_0[i].Ymax)) {

                    if (touchButtons_0[i].action != nullptr) {
                        Serial.println(touchButtons_0[i].label + " pressed");
                        touchButtons_0[i].action();
                        lastCalledAction = touchButtons_0[i].action;
                    }
                }
            }
        }

        bool otherScreen() {
            #ifdef HAS_GAME
                if (GAME_Utils::isActive()) return true;
            #endif
            #ifdef HAS_MESH
                if (MESH_Utils::isActive()) return true;
            #endif
            #ifdef HAS_APRS2
                if (APRS2_Utils::isActive()) return true;
            #endif
            #ifdef HAS_SAT
                if (SAT_Utils::isActive()) return true;
            #endif
            #ifdef HAS_RADIO70
                if (RADIO70_Utils::isActive()) return true;
            #endif
            #ifdef HAS_SSTV
                if (SSTV_Utils::isActive()) return true;
            #endif
            #ifdef HAS_SPECTRUM
                if (SPECTRUM_Utils::isActive()) return true;
            #endif
            #ifdef HAS_POCSAG
                if (POCSAG_Utils::isActive()) return true;
            #endif
            #ifdef HAS_VOICE
                if (VOICE_Utils::screenActive()) return true;
            #endif
            #ifdef HAS_MAP
                if (MAP_Utils::isActive()) return true;
            #endif
            #ifdef HAS_GPSINFO
                if (GPSINFO_Utils::isActive()) return true;
            #endif
            #ifdef HAS_WIFIBT
                if (WIFIBT_Utils::isActive()) return true;
            #endif
            return false;
        }

        // ---------------------------------------------------------- 14.11: wl./wyl. i kalibracja (NVS "dotyk")
        bool        touchOn = true;
        bool        webEv   = false;        // 22.11: zdarzenie ze strony WWW (dziala tez przy wylaczonym dotyku)
        uint8_t     calStep = 0;                    // 0 brak, 1 = pierwszy celownik, 2 = drugi
        int16_t     calRaw[2][2];
        int16_t     lastRawX = 0, lastRawY = 0;     // surowy punkt GT911 (x, y) ostatniego dotkniecia
        const int16_t CAL_X[2] = {30, 290}, CAL_Y[2] = {40, 200};      // celowniki w ukladzie ekranu

        bool enabled() { return touchOn; }
        bool calibrating() { return calStep != 0; }

        void loadSettings() {
            Preferences pr;
            pr.begin("dotyk", true);
            touchOn = pr.getBool("on", true);
            int16_t a = pr.getShort("xmin", xCalibratedMin), b = pr.getShort("xmax", xCalibratedMax);
            int16_t c = pr.getShort("ymin", yCalibratedMin), d = pr.getShort("ymax", yCalibratedMax);
            pr.end();
            if (b - a >= 150 && b - a <= 500 && d - c >= 120 && d - c <= 400) {
                xCalibratedMin = a; xCalibratedMax = b; yCalibratedMin = c; yCalibratedMax = d;
            }
        }

        void setEnabled(bool on) {
            touchOn = on;
            Preferences pr;
            pr.begin("dotyk", false);
            pr.putBool("on", on);
            pr.end();
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "DOTYK", "dotyk bez mapy %s", on ? "wlaczony" : "wylaczony");
        }

        void calDraw() {
            if (calStep) touchCalibScreen(CAL_X[calStep - 1], CAL_Y[calStep - 1], "KALIBRACJA DOTYKU " + String(calStep) + "/2",
                                          "Stuknij srodek celownika  (Q przerywa)");
        }

        void calEnd(const String& msg) {
            touchCalibScreen(-1, -1, msg, "");
            delay(1800);
            calStep = 0;
            touchCalibActive = false;
            refreshDisplayTime = 0;                 // menu Dotyk od razu
            menuTime = millis();                    // i bez wygasania menu zaraz po kalibracji
        }

        void startCalibration() {
            calStep = 1;
            touchCalibActive = true;
            calDraw();
        }

        void cancelCalibration() {
            calEnd("Kalibracja przerwana");
        }

        void calPoint(int16_t px, int16_t py) {     // surowe x, y GT911 przy puszczeniu palca
            calRaw[calStep - 1][0] = px;
            calRaw[calStep - 1][1] = py;
            if (calStep == 1) {
                calStep = 2;
                calDraw();
                return;
            }
            // ekran x = map(surowe y, xMin, xMax, 0, 320); y dotyku = map(surowe x, yMin, yMax, 0, 240) = 240 - y ekranu
            float dpy = calRaw[1][1] - calRaw[0][1], dpx = calRaw[1][0] - calRaw[0][0];
            if (fabsf(dpy) < 80 || fabsf(dpx) < 60) {
                calEnd("Kalibracja nieudana");
                return;
            }
            float sx = (CAL_X[1] - CAL_X[0]) / dpy, sy = ((240 - CAL_Y[1]) - (240 - CAL_Y[0])) / dpx;
            float xMin = calRaw[0][1] - CAL_X[0] / sx, yMin = calRaw[0][0] - (240 - CAL_Y[0]) / sy;
            float xMax = xMin + 320.0f / sx, yMax = yMin + 240.0f / sy;
            if (!(xMax - xMin >= 150 && xMax - xMin <= 500 && yMax - yMin >= 120 && yMax - yMin <= 400)) {
                calEnd("Kalibracja nieudana");
                return;
            }
            xCalibratedMin = (int16_t)lroundf(xMin); xCalibratedMax = (int16_t)lroundf(xMax);
            yCalibratedMin = (int16_t)lroundf(yMin); yCalibratedMax = (int16_t)lroundf(yMax);
            Preferences pr;
            pr.begin("dotyk", false);
            pr.putShort("xmin", xCalibratedMin); pr.putShort("xmax", xCalibratedMax);
            pr.putShort("ymin", yCalibratedMin); pr.putShort("ymax", yCalibratedMax);
            pr.end();
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "DOTYK", "kalibracja: x %d..%d, y %d..%d",
                       xCalibratedMin, xCalibratedMax, yCalibratedMin, yCalibratedMax);
            calEnd("Kalibracja zapisana");
        }

        // ---------------------------------------------------------- 14.11: dotyk jak kulka (uzytkownik)
        // Przeciagniecie palcem w gore / dol / lewo / prawo = jeden ruch kulki w te strone (ta sama funkcja co kulka:
        // w menu gora/dol = pozycja, lewo = wstecz, prawo = dalej; na ekranie glownym prawo = menu; WIDMO / POCSAG / GLOS
        // jak ich kulka). DWUKLIK = zatwierdz (jak kulka w prawo). Pojedyncze stukniecie nic nie robi; przyciski
        // Wyslij / Menu / Wyjdz jak dotad. Konfiguracja -> Dotyk -> "Dotyk bez mapy" wylacza to wszystko; mapa ma swoj
        // dotyk zawsze, latarke stukniecie gasi zawsze.
        // Gesty licza w ukladzie ekranu: dotyk CA2RXU ma os Y odwrocona (y ekranu = 240 - y).
        const int16_t   MENU_BOTTOM = 200;          // nizej przyciski Wyslij / Menu / Wyjdz
        const int16_t   SWIPE_MIN   = 30;           // przeciagniecie: co najmniej tyle px w glownym kierunku
        int16_t     gStartX = 0, gStartY = 0, gLastX = 0, gLastY = 0;
        bool        gDrag = false, gConsumed = false, gMap = false, pinchOn = false;
        uint32_t    gTapMs = 0;
        int16_t     gTapX = 0, gTapY = 0;

        void trackballStep(uint8_t d) {             // 0 gora, 1 dol, 2 lewo, 3 prawo - jak jeden ruch kulki
            JOYSTICK_Utils::direction(d);
            menuTime = millis();                    // menu obslugiwane dotykiem nie wygasa po 30 s
            refreshDisplayTime = 0;
        }

        bool consumeTouch() {                       // latarka / zgaszony ekran / okienko: dotyk tylko to konczy
            #ifdef SCREEN_FLASHLIGHT
                if (flashlight) {
                    flashlight = false;             // 14.11: dotyk gasi latarke z ekranu (zawsze)
                    return true;
                }
            #endif
            if (!touchOn && !webEv) return false;
            if (!displayState) {                    // ekran zgaszony (ECO): dotyk tylko budzi, bez Wyslij/Menu
                displayToggle(true);
                displayTime = millis();
                displayState = true;
                return true;
            }
            if ((int32_t)(popupUntilMs - millis()) > 0) {      // okienko odebranej wiadomosci: dotyk je zamyka
                popupUntilMs = 0;
                refreshDisplayTime = 0;
                return true;
            }
            return false;
        }

        void releaseTap(uint16_t x, uint16_t y, uint32_t durMs) {     // stukniecie poza mapa (x, y w ukladzie dotyku)
            if (consumeTouch()) return;
            if ((!touchOn && !webEv) || durMs >= 600 || calStep) return;
            if (menuDisplay == 9200 || menuDisplay == 9201) {  // INFO ekranu glownego: stukniecie = strona 2 / zamyka
                menuDisplay = menuDisplay == 9200 ? 9201 : 0;
                refreshDisplayTime = 0;
                return;
            }
            int16_t sy = 240 - (int16_t)y;
            if (!otherScreen() && sy >= MENU_BOTTOM) {      // pasek przyciskow (tylko ekran glowny i menu)
                gTapMs = 0;
                checkLiveButtons(x, y);             // Wyslij i Menu tylko na ekranie glownym, Wyjdz tylko w menu (11.11)
                return;
            }
            uint32_t now = millis();
            if (gTapMs && now - gTapMs < 450 && abs((int)x - gTapX) < 30 && abs(sy - gTapY) < 30) {
                gTapMs = 0;
                trackballStep(3);                   // dwuklik = zatwierdz (jak kulka w prawo)
                return;
            }
            gTapMs = now;                           // pojedyncze stukniecie: nic (czeka na drugie)
            gTapX = x;
            gTapY = sy;
        }

        void gestureDown(int16_t x, int16_t y) {    // y ekranu
            gStartX = gLastX = x;
            gStartY = gLastY = y;
            gDrag = false;
            gConsumed = flashlight || ((touchOn || webEv) && (!displayState || (int32_t)(popupUntilMs - millis()) > 0));
        }

        void gestureMove(int16_t x, int16_t y) {
            gLastX = x;
            gLastY = y;
            if (abs(x - gStartX) > 12 || abs(y - gStartY) > 12) gDrag = true;     // wiekszy ruch: juz nie stukniecie
        }

        void gestureUp(uint32_t durMs) {
            if (gConsumed) {
                consumeTouch();
                return;
            }
            if (!gDrag) {
                releaseTap(gStartX, 240 - gStartY, durMs);
                return;
            }
            gTapMs = 0;
            if ((!touchOn && !webEv) || calStep || (!otherScreen() && gStartY >= MENU_BOTTOM)) return;     // nie z przyciskow
            int dx = gLastX - gStartX, dy = gLastY - gStartY;
            if (abs(dx) * 2 > abs(dy) * 3 && abs(dx) >= SWIPE_MIN) {
                trackballStep(dx > 0 ? 3 : 2);      // w prawo = dalej, w lewo = wstecz
            } else if (abs(dy) * 2 > abs(dx) * 3 && abs(dy) >= SWIPE_MIN) {
                trackballStep(dy > 0 ? 1 : 0);      // w dol / w gore = jak kulka w dol / w gore
            }                                       // na ukos: nic
        }

        // GT911 czytany wprost: bit 7 rejestru 0x814E = nowa ramka. TouchLib::read() czyscil rejestr przy kazdym odczycie
        // i nie patrzyl na ten bit, wiec "brak nowej ramki" wygladal jak puszczenie - puszczenie liczylismy dopiero po
        // 150 ms ciszy i szybki dwuklik zlewal sie w jedno dotkniecie. Teraz ramka bez punktow = puszczone od razu.
        // 14.11: do 2 punktow (zoom palcami na mapie): punkt 1 od 0x814F, punkt 2 od 0x8157 (po 8 bajtow)
        int8_t gtRead(int16_t* rx, int16_t* ry, uint8_t& np) {  // 1 = dotyk, 0 = puszczone, -1 = brak nowej ramki
            uint8_t b[17];
            Wire.beginTransmission(touchModuleAddress);
            Wire.write((uint8_t)0x81);
            Wire.write((uint8_t)0x4E);
            if (Wire.endTransmission() != 0) return -1;
            if (Wire.requestFrom(touchModuleAddress, (uint8_t)17) != 17) return -1;
            for (int i = 0; i < 17; i++) b[i] = Wire.read();
            if (!(b[0] & 0x80)) return -1;
            Wire.beginTransmission(touchModuleAddress);     // potwierdzenie ramki (jak TouchLib)
            Wire.write((uint8_t)0x81);
            Wire.write((uint8_t)0x4E);
            Wire.write((uint8_t)0x00);
            Wire.endTransmission();
            np = b[0] & 0x0F;
            if (np == 0) return 0;
            rx[0] = b[2] | (b[3] << 8);
            ry[0] = b[4] | (b[5] << 8);
            if (np >= 2) {
                rx[1] = b[10] | (b[11] << 8);
                ry[1] = b[12] | (b[13] << 8);
            }
            return 1;
        }

        void pointerDown(int16_t x, int16_t y) {    // uklad dotyku
            #ifdef HAS_MAP
                gMap = MAP_Utils::isActive();
                if (gMap) {
                    MAP_Utils::touchEvent(0, x, y);
                    return;
                }
            #endif
            gestureDown(x, 240 - y);
        }

        void pointerMove(int16_t x, int16_t y) {
            #ifdef HAS_MAP
                if (gMap) {
                    if (MAP_Utils::isActive()) MAP_Utils::touchEvent(1, x, y);     // mapa: przesuwanie palcem
                    return;
                }
            #endif
            gestureMove(x, 240 - y);
        }

        void pointerUp(uint32_t durMs) {
            #ifdef HAS_MAP
                if (gMap) {
                    if (MAP_Utils::isActive()) MAP_Utils::touchEvent(2, touchX, touchY, durMs);
                    return;
                }
            #endif
            gestureUp(durMs);
        }

        #ifdef HAS_WEBAPP
            void webPointer(uint8_t e, int16_t x, int16_t y) {     // 22.11 strona WWW: 0 dol, 1 ruch, 2 gora (uklad ekranu)
                static uint32_t downMs = 0;
                static bool     isDown = false;
                const int16_t tx = constrain(x, 0, 319), ty = constrain(240 - y, 0, 239);    // uklad dotyku
                if (e == 0) {
                    if (KEYBOARD_Utils::keyLocked()) {
                        KEYBOARD_Utils::lockBlocks();               // jak prawdziwy dotyk: klodka
                        return;
                    }
                    if (!displayState) {                            // zgaszony ekran: strona od razu dziala (bez budzenia)
                        displayToggle(true);
                        displayTime = millis();
                        displayState = true;
                    }
                    webEv = true;
                    isDown = true;
                    downMs = millis();
                    touchX = tx;
                    touchY = ty;
                    pointerDown(tx, ty);
                    webEv = false;
                } else if (isDown) {
                    webEv = true;
                    touchX = tx;
                    touchY = ty;
                    if (e == 1) pointerMove(tx, ty);
                    else {
                        isDown = false;
                        pointerUp(millis() - downMs);
                    }
                    webEv = false;
                }
            }
        #endif

        #ifdef DEV_DIAG
            void diagGesture(int16_t x1, int16_t y1, int16_t x2, int16_t y2, uint32_t durMs) {     // uklad ekranu
                if (KEYBOARD_Utils::lockBlocks()) return;  // 15.11: blokada (jak prawdziwy dotyk)
                gMap = false;                       // wylaczony dotyk w menu sprawdzaja same gesty (jak prawdziwy dotyk)
                gestureDown(x1, y1);
                if (x2 != x1 || y2 != y1) {
                    for (int k = 1; k <= 8; k++) gestureMove(x1 + (x2 - x1) * k / 8, y1 + (y2 - y1) * k / 8);
                }
                gestureUp(durMs);
            }
            void diagTap(uint16_t x, uint16_t y) { diagGesture(x, 240 - y, x, 240 - y, 120); }    // #U poza mapa (y dotyku)
            void diagSwipe(int16_t x1, int16_t y1, int16_t x2, int16_t y2) { diagGesture(x1, y1, x2, y2, 400); }   // #G poza mapa
            void diagTapRaw(int16_t px, int16_t py) {   // #UR: surowy punkt GT911 (test kalibracji)
                if (calStep) calPoint(px, py);
                else diagTap(map(py, xCalibratedMin, xCalibratedMax, 0, xValueMax), map(px, yCalibratedMin, yCalibratedMax, 0, yValueMax));
            }
        #endif

        void loop() {
            uint32_t now = millis();
            if (touchModuleAddress == 0x00) return; // brak dotyku: bez zapytan I2C (szukanie w petli blokowalo ~1 s, 11.11)
            if (now - touchPollMs < 25) return;     // GT911 co 25 ms: mniej ruchu na I2C wspolnym z klawiatura
            touchPollMs = now;
            int16_t rx[2] = {0, 0}, ry[2] = {0, 0};
            uint8_t np = 0;
            int8_t r = gtRead(rx, ry, np);
            if (KEYBOARD_Utils::keyLocked() && !calStep) {     // 15.11: blokada klawiatury - dotyk nic nie robi
                if (r == 1) KEYBOARD_Utils::lockBlocks();       // (klodka na czerwono)
                touchDown = false;                              // po zdjeciu blokady dotyk od nowego dotkniecia
                #ifdef HAS_MAP
                    if (pinchOn) {
                        MAP_Utils::pinch(2, 0, 0, 0, 0);
                        pinchOn = false;
                    }
                #endif
                return;
            }
            if (r == 1) {
                int16_t x = constrain(map(ry[0], xCalibratedMin, xCalibratedMax, 0, xValueMax), 0, xValueMax - 1);  // x i y zamienione: ekran obrocony
                int16_t y = constrain(map(rx[0], yCalibratedMin, yCalibratedMax, 0, yValueMax), 0, yValueMax - 1);
                touchSeenMs = now;
                if (!touchDown) {
                    touchDown = true;
                    touchStartMs = now;
                    lastRawX = rx[0];
                    lastRawY = ry[0];
                    touchX = x;
                    touchY = y;
                    if (!calStep) pointerDown(x, y);
                } else if (!calStep) {
                    #ifdef HAS_MAP
                        if (gMap && np >= 2) {      // 14.11: dwa palce na mapie = zoom (uklad ekranu: y = 240 - y dotyku)
                            int16_t x2 = constrain(map(ry[1], xCalibratedMin, xCalibratedMax, 0, xValueMax), 0, xValueMax - 1);
                            int16_t y2 = constrain(map(rx[1], yCalibratedMin, yCalibratedMax, 0, yValueMax), 0, yValueMax - 1);
                            MAP_Utils::pinch(pinchOn ? 1 : 0, x, 240 - y, x2, 240 - y2);
                            pinchOn = true;
                        } else if (gMap && pinchOn) {
                            MAP_Utils::pinch(2, 0, 0, 0, 0);    // drugi palec puszczony: koniec zoomu
                            pinchOn = false;
                        } else
                    #endif
                    pointerMove(x, y);
                }
            } else if (touchDown && (r == 0 || now - touchSeenMs > 150)) {     // puszczone: ramka bez punktow (albo cisza)
                touchDown = false;
                lastTouchTime = now;
                #ifdef HAS_MAP
                    if (pinchOn) {
                        MAP_Utils::pinch(2, 0, 0, 0, 0);
                        pinchOn = false;
                    }
                #endif
                if (calStep) {
                    calPoint(lastRawX, lastRawY);   // kalibracja: punkt celownika
                    return;
                }
                pointerUp(touchSeenMs - touchStartMs);
            }
        }

        void setup() {
            loadSettings();                         // 14.11: wl./wyl. i kalibracja z NVS
            if (!Config.simplifiedTrackerMode) {
                if (touchModuleAddress != 0x00) {
                    if (touchModuleAddress == 0x14) {
                        touch = TouchLib(Wire, BOARD_I2C_SDA, BOARD_I2C_SCL, GT911_SLAVE_ADDRESS2);
                        touch.init();
                    } else if (touchModuleAddress == 0x5d) {
                        touch = TouchLib(Wire, BOARD_I2C_SDA, BOARD_I2C_SCL, GT911_SLAVE_ADDRESS1);
                        touch.init();
                    } else {
                        Serial.println("No Touch Module Address found");
                    }
                }
            }
        }

    }

#endif