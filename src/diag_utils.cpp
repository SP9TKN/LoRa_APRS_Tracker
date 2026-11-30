/* DIAG: polecenia testowe przez USB (tylko wersja z -D DEV_DIAG) - SP9TKN 2026. Opis polecen: diag_utils.h
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 */

#include <esp_heap_caps.h>
#include <esp_core_dump.h>      // 20.11: #RESET - czy jest zrzut po bledzie programu
#include <Arduino.h>
#include "board_pinout.h"

#ifdef DEV_DIAG

#include <RadioLib.h>
#include <SPIFFS.h>
#include <logger.h>
#include "diag_utils.h"
#include "webapp_utils.h"            // 22.11: strona WWW w tle (naglowek sam sprawdza HAS_WEBAPP)
#include "configuration.h"
#include "display.h"
#include "keyboard_utils.h"
#include "lora_utils.h"
#include "msg_utils.h"
#ifdef HAS_MAP
    #include "map_utils.h"
    #ifdef HAS_ROUTES
        #include "route_utils.h"            // 29.11: #TR...
    #endif
#endif
#include "sonde_txgen.h"
#include "modem_test.h"             // 23.11: #MDM... test modemu na stole
#ifdef HAS_STNC
    #include "stnc_utils.h"         // 23.11: #STNC... modem STNC (NPRv2)
#endif
#ifdef HAS_NPR
    #include "npr_utils.h"          // 24.11: #NPR...
#endif
#include "station_utils.h"
#include "pocsag_utils.h"
#ifdef HAS_GPSINFO
    #include "gpsinfo_utils.h"
#endif
#ifdef HAS_WIFIBT
    #include "wifibt_utils.h"           // 15.11: Dodatki -> Analizator WiFi / BT
#endif
#include "gpscfg_utils.h"
#include "touch_utils.h"
#include "joystick_utils.h"
#ifdef HAS_SPECTRUM
    #include "spectrum_utils.h"
#endif
#ifdef HAS_RADIO70
    #include "radio70_utils.h"
#endif
#ifdef HAS_GAME
    #include "game_utils.h"
#endif
#ifdef HAS_MESH
    #include "mesh_utils.h"     // 20.11: #MESH...
#ifdef HAS_APRS2
    #include "aprs2_utils.h"    // 21.11: #A2...
#endif
#endif
#ifdef HAS_SAT
    #include "sat_utils.h"      // 21.11: #SAT...
#endif
#ifdef HAS_SSTV
    #include "sstv_utils.h"
#endif
#include <TinyGPS++.h>
#ifdef HAS_VOICE
    #include "voice_utils.h"
#endif

#ifndef RADIO_TCXO_VOLTAGE
    #define RADIO_TCXO_VOLTAGE  1.8
#endif

extern SX1262           radio;
extern logging::Logger  logger;
extern int              menuDisplay;
extern bool             operationDone;
extern bool             transmitFlag;
extern TinyGPSPlus      gps;
extern uint8_t          loraIndex;
extern String           versionDate;
extern Configuration    Config;

#ifdef HAS_TFT
    uint16_t* displayFrameBuffer(int& w, int& h);      // display.cpp
#endif

bool diagDryTx = false;                         // "#D 1": pakiety tylko do logu, radio nie nadaje (testy SOS/statusu/digi)

// 20.11: z LoRa_APRS_Tracker.cpp (powod restartu) i display.cpp (#BL)
extern uint8_t  bootReason, badReason;
extern bool     cdBoot;                         // 22.11: zrzut sprawdzony przy starcie (#I bez czytania flasha)
extern uint32_t cdSizeBoot;
extern String   badAt;
#include "save_core.h"
extern uint16_t bootNo, badBoot, badCount;
extern uint8_t  bootHist[8];
void displayToggle(bool toggle);

namespace DIAG_Utils {

    String  line;

    // "#P <pakiet>": pakiet jak odebrany przez LoRa (caly tor odbioru: dekoder, stacje, mapa, okienko, digi)
    void injectPacket(const String& p) {
        ReceivedLoRaPacket r;
        r.text      = String("\x3c\xff\x01") + p;
        r.rssi      = -80;
        r.snr       = 9.0f;
        r.freqError = 0;
        MSG_Utils::checkReceivedMessage(r);
        Serial.printf("#PKT ok\n");
    }

    bool writeAll(const uint8_t* p, size_t n) {         // USB bez czekania (setTxTimeoutMs(0)): dopychanie kawalkami
        uint32_t t0 = millis();
        size_t off = 0;
        while (off < n) {
            size_t k = Serial.write(p + off, n - off > 512 ? 512 : n - off);
            off += k;
            if (!k) {
                if (millis() - t0 > 8000) return false;
                delay(1);
            }
        }
        return true;
    }

    void screenshot() {
        #ifdef HAS_TFT
            int w = 0, h = 0;
            uint16_t* fb = displayFrameBuffer(w, h);
            if (!fb || w <= 0 || h <= 0) {
                Serial.print("#SHOT 0 0\n");
                return;
            }
            Serial.printf("#SHOT %d %d\n", w, h);
            writeAll((const uint8_t*)fb, (size_t)w * h * 2);
            Serial.print("\n#END\n");
        #else
            Serial.print("#SHOT 0 0\n");
        #endif
    }

    char keyOf(const String& t) {
        if (t == "UP")    return (char)181;
        if (t == "DOWN")  return (char)182;
        if (t == "LEFT")  return (char)180;
        if (t == "RIGHT") return (char)183;
        if (t == "ENTER") return (char)13;
        if (t == "BKSP")  return (char)8;
        if (t == "ESC")   return (char)27;
        if (t == "SPACE") return ' ';
        if (t == "SH$")   return (char)4;       // Shift+$ z klawiatury T-Decka ('$' - 32)
        if (t.length() == 1) return t[0];
        return 0;
    }

    void keys(const String& s) {
        int i = 0;
        while (i < (int)s.length()) {
            int j = s.indexOf(' ', i);
            if (j < 0) j = s.length();
            String tok = s.substring(i, j);
            i = j + 1;
            char k = tok.length() ? keyOf(tok) : 0;
            if (k) KEYBOARD_Utils::processPressedKey(k);
        }
    }

    void typeText(const String& s) {
        for (unsigned int i = 0; i < s.length(); i++) KEYBOARD_Utils::processPressedKey(s[i]);
    }

    void appendFile(const String& arg) {
        int p = arg.indexOf('|');
        if (p < 1) return;
        File f = SPIFFS.open(arg.substring(0, p), FILE_APPEND);
        if (f) {
            f.println(arg.substring(p + 1));
            f.close();
        }
        MSG_Utils::loadNumMessages();
        Serial.printf("#FILE %s ok\n", arg.substring(0, p).c_str());
    }

    // ramki testowe radiosondy (sonde_txgen.h): drugi T-Deck w WIDMO -> SONDA na tej samej czestotliwosci
    void sondeTx(const String& arg) {
        int a = arg.indexOf(' '), b = arg.indexOf(' ', a + 1);
        String type = arg.substring(0, a);
        uint32_t hz = strtoul(arg.substring(a + 1, b > 0 ? b : arg.length()).c_str(), nullptr, 10);
        int n = b > 0 ? arg.substring(b + 1).toInt() : 8;
        if (n < 1) n = 1;
        if (n > 60) n = 60;
        if (hz < 150000000UL || hz > 960000000UL) {
            Serial.print("#TX zla czestotliwosc\n");
            return;
        }
        SONDE::TXGEN::Tx t;
        for (int k = 0; k < n; k++) {
            uint32_t t0 = millis();
            const uint32_t tow = 3 * 86400UL + 45296UL + k;                  // GPS: tydzien 2445, sroda 12:34:56 + k
            if (type == "RS41")     SONDE::TXGEN::rs41(t, (uint16_t)(100 + k), 2445, tow * 1000UL);
            else if (type == "M20") SONDE::TXGEN::m20(t, (uint8_t)k, 2445, tow);
            else if (type == "M10") SONDE::TXGEN::m10(t, (uint8_t)k, 2445, tow * 1000UL);
            else if (type == "DFM") SONDE::TXGEN::dfm(t, 2026, 11, 14, 11, 22, (uint8_t)(k % 60));
            else {
                Serial.print("#TX nieznany typ\n");
                return;
            }
            if (k == 0) {
                int16_t st = radio.beginFSK(hz / 1000000.0f, t.kbps, t.devKhz, 58.6f, -9, 32, RADIO_TCXO_VOLTAGE);
                if (st != RADIOLIB_ERR_NONE) {
                    Serial.printf("#TX blad radia %d\n", (int)st);
                    break;
                }
                radio.setDio2AsRfSwitch(true);
                radio.setDataShaping(RADIOLIB_SHAPING_0_5);
                radio.setCRC(0);
                radio.setWhitening(false);
            }
            radio.setSyncWord(t.sync, 8);
            radio.fixedPacketLengthMode(t.len);
            int16_t st = radio.transmit(t.data, t.len);
            Serial.printf("#TX %s %d/%d %u B stan %d\n", type.c_str(), k + 1, n, (unsigned)t.len, (int)st);
            while (millis() - t0 < 1000) delay(5);
        }
        LoRa_Utils::setup();                    // z powrotem LoRa APRS
        operationDone = true;
        transmitFlag  = true;
        Serial.print("#TX koniec\n");
    }

    const char* screenName() {                  // ekran zajmujacy urzadzenie ("-" = ekran glowny) - #I i test modemu
        const char* ekr = "-";
        #ifdef HAS_NPR
            if (NPR_Utils::isActive()) return "NPR";
        #endif
        #ifdef HAS_STNC
            if (STNC_Utils::isActive()) return "STNC";
        #endif
        #ifdef HAS_SPECTRUM
            if (SPECTRUM_Utils::isActive()) ekr = "WIDMO";
        #endif
        #ifdef HAS_POCSAG
            if (POCSAG_Utils::isActive()) ekr = "POCSAG";
        #endif
        #ifdef HAS_RADIO70
            if (RADIO70_Utils::isActive()) ekr = RADIO70_Utils::is2m() ? "RADIO2M" : "RADIO70";
        #endif
        #ifdef HAS_SSTV
            if (SSTV_Utils::isActive()) ekr = "SSTV";
        #endif
        #ifdef HAS_VOICE
            if (VOICE_Utils::screenActive()) ekr = "GLOS";
        #endif
        #ifdef HAS_MAP
            if (MAP_Utils::isActive()) ekr = "MAPA";
        #endif
        #ifdef HAS_GPSINFO
            if (GPSINFO_Utils::isActive()) ekr = "GPS";
        #endif
        #ifdef HAS_WIFIBT
            if (WIFIBT_Utils::isActive()) ekr = "WIFIBT";
        #endif
        #ifdef HAS_GAME
            if (GAME_Utils::isActive()) ekr = "GRA";        // 20.11: gra i MESH tez zajmuja ekran (testy nie wchodza)
        #endif
        #ifdef HAS_MESH
            if (MESH_Utils::isActive()) ekr = "MESH";
        #endif
        #ifdef HAS_SAT
            if (SAT_Utils::isActive()) ekr = "SAT";
        #endif
        #ifdef HAS_APRS2
            if (APRS2_Utils::isActive()) ekr = "APRS2";
        #endif
        return ekr;
    }

    void loop() {
        while (Serial.available()) {
            char ch = (char)Serial.read();
            if (ch == '\r') continue;
            if (ch != '\n') {
                if (line.length() < 240) line += ch;
                continue;
            }
            String l = line;
            line = "";
            l.trim();
            if (!l.startsWith("#")) continue;
            if (!l.startsWith("#R70UP ")) logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "DIAG", "%s", l.c_str());
            if (l.startsWith("#V ")) {
                #ifdef HAS_VOICE
                    VOICE_Utils::serialCommand(l);
                #endif
            } else if (l == "#R2MON") {              // 21.11: Radio 2m (test)
                #ifdef HAS_RADIO2M
                    RADIO70_Utils::enter2m();
                #endif
            } else if (l.startsWith("#R70")) {       // 17.11: Radio70 (stan, czestotliwosc, plik testowy, nagranie)
                #ifdef HAS_RADIO70
                    RADIO70_Utils::serialCommand(l);
                #endif
            } else if (l.startsWith("#MSGREAD")) {   // 20.11: wiadomosci APRS: ile / nieprzeczytanych; "#MSGREAD n" ustawia
                if (l.length() > 9) MSG_Utils::setReadAPRS(l.substring(9).toInt());
                Serial.printf("#MSGREAD wszystkich=%d nieprzeczytanych=%d\n", MSG_Utils::getNumAPRSMessages(),
                              MSG_Utils::getUnreadAPRS());
            } else if (l.startsWith("#SAT")) {       // 21.11: Satelity (stan, TLE, czas, QTH)
                #ifdef HAS_SAT
                    SAT_Utils::serialCommand(l);
                #endif
            } else if (l.startsWith("#A2")) {        // 21.11: APRS 2m (stan, wejscie, AFSK w petli)
                #ifdef HAS_APRS2
                    APRS2_Utils::serialCommand(l);
                #endif
            } else if (l.startsWith("#MESH")) {      // 20.11: Mesh (stan, wejscie, ramki testowe)
                #ifdef HAS_MESH
                    MESH_Utils::serialCommand(l);
                #endif
            } else if (l.startsWith("#GAME")) {      // 20.11: Wyscigi (stan, wejscie, autopilot)
                #ifdef HAS_GAME
                    GAME_Utils::serialCommand(l);
                #endif
            } else if (l.startsWith("#NPR")) {       // 24.11: NPR (NPR-70 / NPRv2)
                #ifdef HAS_NPR
                    NPR_Utils::serialCommand(l);
                #endif
            } else if (l.startsWith("#STNC")) {      // 23.11: modem STNC (T-Deck <-> NPRv2)
                #ifdef HAS_STNC
                    STNC_Utils::serialCommand(l);
                #endif
            } else if (l.startsWith("#MDM")) {       // 23.11: test modemu na stole (GFSK 300/100/50 kb/s, LoRa PL)
                MODEM_TEST::serialCommand(l, screenName());
            } else if (l.startsWith("#SSTV")) {      // 18.11: SSTV (stan, nadawanie, petla zwrotna koder -> dekoder)
                #ifdef HAS_SSTV
                    SSTV_Utils::serialCommand(l);
                #endif
            } else if (l == "#LORAST") {               // 20.11: liczniki odbioru LoRa
                LoRa_Utils::diagStats();
            } else if (l.startsWith("#LORANF")) {      // 20.11: szum na kanale LoRa (#LORANF ms)
                LoRa_Utils::diagNoise((uint32_t)l.substring(7).toInt() > 0 ? (uint32_t)l.substring(7).toInt() : 3000);
            } else if (l.startsWith("#BL ")) {         // 20.11: podswietlenie ekranu 0/1 (czy ekran zakloca odbior)
                displayToggle(l.substring(4).toInt() != 0);
            } else if (l == "#CDCLR") {                // 20.11: skasuj zrzut po bledzie (stary, z poprzedniej wersji)
                Serial.printf("#CDCLR %d\n", (int)esp_core_dump_image_erase());
                cdBoot = false;
                cdSizeBoot = 0;
            } else if (l.startsWith("#SAVECORE ")) {   // 22.11: rdzen zapisow w tle (0 = stary, tylko test zawisu)
                g_saveCore = (uint8_t)constrain(l.substring(10).toInt(), 0, 1);
                Serial.printf("#SAVECORE %u\n", (unsigned)g_saveCore);
            #ifdef HAS_WEBAPP
            } else if (l == "#WWW") {                  // 22.11: strona WWW w tle - stan
                Serial.println(WEBAPP_Utils::diag());
            } else if (l == "#WWWON") {
                const bool ok = WEBAPP_Utils::start();
                Serial.printf("#WWWON %d %s\n", ok ? 1 : 0, WEBAPP_Utils::ssid().c_str());
            } else if (l.startsWith("#WWWSSTV ")) {  // 22.11: test powiadomienia strony o odebranym obrazie SSTV
                WEBAPP_Utils::sstvNew(l.substring(9), "test_" + l.substring(9));
                Serial.printf("#WWWSSTV %s klienci=%d\n", l.substring(9).c_str(), WEBAPP_Utils::clients());
            } else if (l == "#WWWOFF") {
                WEBAPP_Utils::stop();
                Serial.print("#WWWOFF\n");
            #endif
            } else if (l == "#S") {
                screenshot();
            } else if (l == "#W") {                    // ekran startowy jeszcze raz i od razu zrzut
                startupScreen(loraIndex, versionDate);
                screenshot();
            } else if (l == "#GPSDB") {                // zrzut bazy satelitow teraz (w tle)
                GPSCFG_Utils::pollDump();
                Serial.print("#GPSDB zapytanie\n");
            } else if (l == "#GPSST") {
                Serial.printf("#GPSST %s\n", GPSCFG_Utils::status().c_str());
            } else if (l == "#NEAR") {                 // lista "W poblizu" (4 najblizsze)
                for (int k = 0; k < 4; k++) Serial.printf("#NEAR %d %s\n", k, STATION_Utils::getNearStation(k).c_str());
            #ifdef HAS_MAP
            #ifdef HAS_ROUTES
            } else if (l.startsWith("#TR")) {           // 29.11: TRASY (#TRL lista, #TRF plik KML, #TRDEMO, #TRP, #TRREC, #TRSTAT)
                ROUTE_Utils::diagCmd(l);
            #endif
            } else if (l.startsWith("#MAPAGE ")) {     // #MAPAGE min [znak]: stacje starsze o min minut
                int sp = l.indexOf(' ', 8);
                MAP_Utils::diagAge(l.substring(8, sp < 0 ? l.length() : sp).toInt(), sp < 0 ? String("") : l.substring(sp + 1));
            } else if (l.startsWith("#MAPVIEW ")) {    // 21.11: widok mapy (lat lon mpp) z zapisem
                double a = 52.0, b = 19.0;
                float c = 2048.0f;
                sscanf(l.c_str() + 9, "%lf %lf %f", &a, &b, &c);
                MAP_Utils::diagView(a, b, c);
                Serial.printf("#MAPVIEW %.4f %.4f %.0f\n", a, b, c);
            } else if (l.startsWith("#MAPDEMO ")) {    // 16.11: slad pokazowy + predkosc/kurs na pasku (#MAPDEMO -1 = koniec)
                int sp = l.indexOf(' ', 9);
                MAP_Utils::diagDemo(l.substring(9, sp < 0 ? l.length() : sp).toInt(), sp < 0 ? 0 : l.substring(sp + 1).toInt());
                Serial.print("#MAPDEMO ok\n");
            } else if (l.startsWith("#MAPSTT ")) {     // 17.11: czas zapisu listy n stacji (#MAPSTT n hist ramka)
                int a = 30, b = 6, c = 90;
                sscanf(l.c_str() + 8, "%d %d %d", &a, &b, &c);
                MAP_Utils::diagSaveTime(a, b, c);
            } else if (l.startsWith("#MAPTRK ")) {     // 17.11: kolor mojego sladu (hex RGB565) - zrzuty do wyboru
                MAP_Utils::setTrackColor((uint16_t)strtol(l.substring(8).c_str(), nullptr, 16));
                Serial.printf("#MAPTRK %s\n", l.substring(8).c_str());
            } else if (l.startsWith("#MAPDIM ")) {     // 16.11: przygaszenie mapy pod stacjami (zrzuty A/B)
                MAP_Utils::setDim(l.substring(8).toInt() != 0);
                Serial.printf("#MAPDIM %d\n", l.substring(8).toInt() != 0 ? 1 : 0);
            } else if (l == "#MAPSAVE") {
                MAP_Utils::diagSave();
            } else if (l.startsWith("#PZ ")) {         // zoom palcami krokami: #PZ ev x1 y1 x2 y2 (ev 0/1/2, uklad ekranu)
                int v[5];
                if (sscanf(l.c_str() + 4, "%d %d %d %d %d", &v[0], &v[1], &v[2], &v[3], &v[4]) == 5) {
                    if (v[0] == 0) MAP_Utils::touchEvent(0, v[1], 240 - v[2]);
                    MAP_Utils::pinch(v[0], v[1], v[2], v[3], v[4]);
                    if (v[0] == 2) MAP_Utils::touchEvent(2, v[1], 240 - v[2], 600);
                }
                Serial.printf("#PZ %d\n", v[0]);
            } else if (l.startsWith("#PINCH ")) {      // zoom dwoma palcami: start x1 y1 x2 y2, koniec x1 y1 x2 y2
                int v[8];
                if (sscanf(l.c_str() + 7, "%d %d %d %d %d %d %d %d", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &v[6], &v[7]) == 8) {
                    MAP_Utils::touchEvent(0, v[0], 240 - v[1]);
                    for (int k = 0; k <= 10; k++) {
                        MAP_Utils::pinch(k ? 1 : 0, v[0] + (v[4] - v[0]) * k / 10, v[1] + (v[5] - v[1]) * k / 10,
                                         v[2] + (v[6] - v[2]) * k / 10, v[3] + (v[7] - v[3]) * k / 10);
                        delay(45);
                    }
                    MAP_Utils::pinch(2, 0, 0, 0, 0);
                    MAP_Utils::touchEvent(2, v[4], 240 - v[5], 600);
                }
            #endif
            } else if (l.startsWith("#K ")) {
                keys(l.substring(3));
            #ifdef HAS_JOYSTICK
            } else if (l.startsWith("#JOYST")) {        // 29.11: tryb kulki (Konfiguracja -> Kulka)
                Serial.println(JOYSTICK_Utils::diagState());
            } else if (l.startsWith("#JPIS ")) {        // 29.11: Kulka "tylko pisanie" 1/0 (jak z Konfiguracji)
                JOYSTICK_Utils::setTypingOnly(l[6] == '1');
                Serial.println(JOYSTICK_Utils::diagState());
            #endif
            } else if (l.startsWith("#J ")) {          // kulka: #J U/D/L/R (kolejka jak z przerwania, nie klawisz 180-183)
                const char* dirs = "UDLR";
                const char* p = strchr(dirs, l.length() > 3 ? l[3] : 'X');
                #ifdef HAS_JOYSTICK
                    if (p && *p) JOYSTICK_Utils::diagDir((uint8_t)(p - dirs));
                #endif
                Serial.printf("#JOY %c\n", (p && *p) ? *p : '?');
            } else if (l.startsWith("#T ")) {
                typeText(l.substring(3));
            } else if (l.startsWith("#F ")) {
                appendFile(l.substring(3));
            } else if (l.startsWith("#R ")) {
                sondeTx(l.substring(3));
            } else if (l.startsWith("#N ")) {          // zdanie NMEA do GPS (test pozycji bez anteny)
                String n = l.substring(3);
                for (unsigned int i = 0; i < n.length(); i++) gps.encode(n[i]);
                gps.encode('\r');
                gps.encode('\n');
                #ifdef HAS_GPSINFO
                    for (unsigned int i = 0; i < n.length(); i++) GPSINFO_Utils::feed(n[i]);
                    GPSINFO_Utils::feed('\n');
                #endif
                Serial.printf("#GPS fix %d\n", gps.location.isValid() ? 1 : 0);     // bez lat(): nie kasuje "nowej pozycji" dla beaconu
            } else if (l.startsWith("#UR ")) {         // surowy punkt GT911 (kalibracja dotyku)
                int px = 0, py = 0;
                #ifdef HAS_TOUCHSCREEN
                    if (sscanf(l.c_str() + 4, "%d %d", &px, &py) == 2) TOUCH_Utils::diagTapRaw(px, py);
                #endif
                Serial.printf("#TOUCHRAW %d %d\n", px, py);
            } else if (l.startsWith("#U ") || l.startsWith("#G ")) {  // dotyk w ukladzie ekranu: #U x y = stukniecie,
                int v[4] = {0, 0, 0, 0};                             // #G x1 y1 x2 y2 = przeciagniecie palcem
                int nv = sscanf(l.c_str() + 3, "%d %d %d %d", &v[0], &v[1], &v[2], &v[3]);
                #ifdef HAS_MAP                                       // surowy dotyk CA2RXU: os Y odwrocona (240 - y)
                    if (l[1] == 'U' && nv >= 2 && !MAP_Utils::isActive()) {
                        #ifdef HAS_TOUCHSCREEN
                            TOUCH_Utils::diagTap(v[0], 240 - v[1]);      // poza mapa: jak prawdziwe puszczenie palca
                        #endif
                    } else if (l[1] == 'G' && nv >= 4 && !MAP_Utils::isActive()) {
                        #ifdef HAS_TOUCHSCREEN
                            TOUCH_Utils::diagSwipe(v[0], v[1], v[2], v[3]);     // poza mapa: przeciagniecie (menu)
                        #endif
                    } else if (l[1] == 'U' && nv >= 2) {
                        MAP_Utils::touchEvent(0, v[0], 240 - v[1]);
                        MAP_Utils::touchEvent(2, v[0], 240 - v[1], 150);
                    } else if (l[1] == 'G' && nv >= 4) {
                        MAP_Utils::touchEvent(0, v[0], 240 - v[1]);
                        for (int k = 1; k <= 8; k++) {
                            MAP_Utils::touchEvent(1, v[0] + (v[2] - v[0]) * k / 8, 240 - (v[1] + (v[3] - v[1]) * k / 8));
                            MAP_Utils::loop();
                            delay(30);
                        }
                        MAP_Utils::touchEvent(2, v[2], 240 - v[3], 500);
                    }
                #endif
                Serial.printf("#TOUCHSIM %d\n", nv);
            } else if (l.startsWith("#H ")) {          // pomiar lisa bez radia: kratka heatmapy (test rysowania)
                #ifdef HAS_MAP
                    double la = 0, lo = 0;
                    float r = 0;
                    if (sscanf(l.c_str() + 3, "%lf %lf %f", &la, &lo, &r) == 3) MAP_Utils::foxAdd(la, lo, r);
                #endif
                Serial.print("#HEAT ok\n");
            } else if (l.startsWith("#P ")) {
                injectPacket(l.substring(3));
            } else if (l.startsWith("#D ")) {
                diagDryTx = l.substring(3).toInt() != 0;
                Serial.printf("#DRY %d\n", diagDryTx ? 1 : 0);
            } else if (l.startsWith("#FMTX ")) {     // 17.11: proby FM (hz ton dewiacja s moc [tryb p1 p2 p3]) - WIDMO, 70 cm
                #ifdef HAS_SPECTRUM
                    unsigned long hz = 433450000UL;
                    int tone = 1000, dev = 2500, sec = 3, pwr = -9, mode = 0, p1 = 0, p2 = 0, p3 = -1;
                    sscanf(l.c_str() + 6, "%lu %d %d %d %d %d %d %d %d", &hz, &tone, &dev, &sec, &pwr, &mode, &p1, &p2, &p3);
                    SPECTRUM_Utils::diagFmTx((uint32_t)hz, tone, dev, sec, pwr, mode, p1, p2, p3);
                #endif
            } else if (l.startsWith("#FMRX ")) {     // 17.11: proby odbioru FM (hz tryb ms p1 p2) -> #FMRXD hex
                #ifdef HAS_SPECTRUM
                    unsigned long hz = 433450000UL;
                    int mode = 0, ms = 1000, p1 = -1, p2 = 0;
                    sscanf(l.c_str() + 6, "%lu %d %d %d %d", &hz, &mode, &ms, &p1, &p2);
                    SPECTRUM_Utils::diagFmRx((uint32_t)hz, mode, ms, p1, p2);
                #endif
            } else if (l.startsWith("#FRDIFF ")) {   // 17.11: rejestry zmieniane przez SetRfFrequency w nadawaniu
                #ifdef HAS_SPECTRUM
                    unsigned long h1 = 433450000UL, h2 = 433550000UL;
                    unsigned ad = 0x0880;
                    int n = 128;
                    sscanf(l.c_str() + 8, "%lu %lu %x %d", &h1, &h2, &ad, &n);
                    SPECTRUM_Utils::diagRegDiff((uint32_t)h1, (uint32_t)h2, (uint16_t)ad, n);
                #endif
            } else if (l.startsWith("#FREG ")) {     // 17.11: odczyt rejestrow SX1262 (adres hex, ile)
                #ifdef HAS_SPECTRUM
                    unsigned ad = 0x088B;
                    int n = 4;
                    sscanf(l.c_str() + 6, "%x %d", &ad, &n);
                    SPECTRUM_Utils::diagRegRead((uint16_t)ad, n);
                #endif
            } else if (l.startsWith("#FSKT ")) {     // 17.11: ramka Ecowitt / Fine Offset (hex po AA 2D D4) do dekoderow
                #ifdef HAS_SPECTRUM
                    SPECTRUM_Utils::diagFskTest(l.substring(6));
                #endif
            } else if (l == "#ISM") {                  // 15.11: stan dekodera ISM
                #ifdef HAS_SPECTRUM
                    SPECTRUM_Utils::diagIsm();
                #endif
            } else if (l.startsWith("#ISMADT ")) {     // 15.11: prog paczki ISM w polowie dB szum-szczyt (A/B)
                #ifdef HAS_SPECTRUM
                    SPECTRUM_Utils::diagIsmAdaptive(l.substring(8).toInt());
                #endif
            } else if (l.startsWith("#ISMSET ")) {     // 15.11 noc: przelaczniki A/B czulosci dekodera ISM
                #ifdef HAS_SPECTRUM
                    const int sp = l.indexOf(' ', 8);
                    if (sp > 8) SPECTRUM_Utils::diagIsmSet(l.substring(8, sp).c_str(), l.substring(sp + 1).toInt());
                #endif
            } else if (l.startsWith("#ISMSUW ")) {     // 15.11 noc: suwak SKAN w nagraniu tylko w ciszy (A/B)
                #ifdef HAS_SPECTRUM
                    SPECTRUM_Utils::diagIsmSlideSafe(l.substring(8).toInt());
                #endif
            } else if (l.startsWith("#ISMKOL ")) {     // 15.11 noc: drugie ciecie paczek z kolizja dwoch nadajnikow (A/B)
                #ifdef HAS_SPECTRUM
                    SPECTRUM_Utils::diagIsmCollide(l.substring(8).toInt());
                #endif
            } else if (l.startsWith("#ISMGL ")) {      // 15.11: prog scalania krotkich odcinkow ISM (A/B)
                #ifdef HAS_SPECTRUM
                    SPECTRUM_Utils::diagIsmGlitch(l.substring(7).toInt());
                #endif
            } else if (l.startsWith("#RTLBENCH")) {    // 16.11: ostatnia dluga paczka ponownie (prio / PSRAM)
                #ifdef HAS_SPECTRUM
                    SPECTRUM_Utils::diagRtlBench();
                #endif
            } else if (l.startsWith("#RTLPROF")) {     // 16.11 noc: czas kazdego dekodera rtl_433 na ESP32
                #ifdef HAS_SPECTRUM
                    SPECTRUM_Utils::diagRtlProf();
                #endif
            } else if (l.startsWith("#ISMRAW ")) {     // 15.11: surowe impulsy paczek ISM (analiza nieznanych)
                #ifdef HAS_SPECTRUM
                    SPECTRUM_Utils::diagIsmRaw(l.substring(8).toInt() != 0);
                #endif
            } else if (l.startsWith("#ISMAGE ")) {     // 15.11: postarzenie listy ISM o N minut
                #ifdef HAS_SPECTRUM
                    SPECTRUM_Utils::diagIsmAge(l.substring(8).toInt());
                #endif
            } else if (l.startsWith("#ISMFILL ")) {    // 15.11: lista ISM sztucznie do n wpisow
                #ifdef HAS_SPECTRUM
                    SPECTRUM_Utils::diagIsmFill(l.substring(9).toInt());
                #endif
            } else if (l == "#ISMSAVE") {              // 15.11: zapis listy ISM od razu
                #ifdef HAS_SPECTRUM
                    SPECTRUM_Utils::diagIsmSave();
                #endif
            } else if (l.startsWith("#OOK ")) {        // 15.11: proba OOK na SX1262 (WIDMO musi byc otwarte)
                #ifdef HAS_SPECTRUM
                    SPECTRUM_Utils::diagOok(l.substring(5));
                #endif
            } else if (l.startsWith("#Q ")) {          // pozycja sondy bez radia: #Q lat lon alt (test mapy sondy)
                double la = 0, lo = 0;
                float a = 0;
                #ifdef HAS_SPECTRUM
                    if (sscanf(l.c_str() + 3, "%lf %lf %f", &la, &lo, &a) == 3) SPECTRUM_Utils::diagSonde(la, lo, a);
                #endif
            } else if (l == "#B") {                    // restart (test zapisu polowania)
                Serial.print("#RESTART\n");
                Serial.flush();
                delay(100);
                ESP.restart();
            } else if (l == "#WB" || l == "#WBL" || l == "#WF" || l.startsWith("#WS ") || l.startsWith("#WN ")) {
                #ifdef HAS_WIFIBT                       // 15.11: analizator WiFi / BT: stan, lista, wybor po nazwie, lokalizator
                    WIFIBT_Utils::diagCmd(l);
                #endif
            } else if (l == "#AP") {                   // 15.11: jak menu 3x kulka -> Konfig. WiFi AP (test wyjscia restartem)
                Config.wifiAP.active = true;
                Config.writeFile();
                Serial.print("#AP restart\n");
                Serial.flush();
                delay(100);
                ESP.restart();
            } else if (l == "#I") {
                const char* ekr = screenName();
                Serial.printf("#INFO menu=%d heap=%u psram=%u ekran=%s blok=%u min=%u\n", menuDisplay, (unsigned)ESP.getFreeHeap(),
                              (unsigned)ESP.getFreePsram(), ekr,         // 21.11: najwiekszy wolny blok RAM i minimum od startu
                              (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
                              (unsigned)ESP.getMinFreeHeap());
                {                                       // 20.11: powod restartu (1 wl., 3 programowy, 4 blad, 5-7 watchdog,
                                                            // 9 spadek napiecia, 12 restart USB) i zrzut po bledzie
                    // 22.11: zrzut z pamieci startu (odczyt flasha tutaj = ryzyko zawisu przy blokadzie flasha)
                    Serial.printf("#RESET start=%u powod=%u ostatni_zly=%u przy_starcie=%u zlych=%u zrzut=%u B czas_pracy=%lu s "
                                  "historia=%u,%u,%u,%u,%u,%u,%u,%u straznik=%s zapis_rdzen=%u\n",
                                  (unsigned)bootNo, (unsigned)bootReason, (unsigned)badReason, (unsigned)badBoot,
                                  (unsigned)badCount, cdBoot ? (unsigned)cdSizeBoot : 0U, (unsigned long)(millis() / 1000),
                                  bootHist[0], bootHist[1], bootHist[2], bootHist[3], bootHist[4], bootHist[5], bootHist[6],
                                  bootHist[7], badAt.c_str(), (unsigned)g_saveCore);
                }
                #ifdef HAS_MAP
                    MAP_Utils::diagInfo();
                #endif
            }
        }
    }

}

#endif
