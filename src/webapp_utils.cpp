/* Strona WWW T-Decka w tle (SP9TKN 2026) - This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 *
 * 22.11 (uzytkownik): "ekran www ma miec pelna obsluge t decka, tak jak jest to na ekranie. ale zamiast szarego pola
 * z skrotami, zrob ladne buttony (skroty tez niech tam beda) panel administracyjny AP tez niech tam trafi".
 *
 * - WiFi AP wlaczany z menu KONFIG (3x kulka) BEZ restartu: tracker i moduly pracuja dalej, strona jest podgladem.
 * - "/" = aplikacja (data_embed/app.html), "/konfig" = dawny panel konfiguracji, "/ws" = WebSocket.
 * - Obraz: bufor ekranu (320x240 RGB565, PSRAM) porownywany z kopia tego, co juz wyslane; zmienione pasy po 16 linii
 *   jako prostokat [1][x][y][w][h][kod][dane], kod 1 = RLE (UI kompresuje sie kilka razy), 0 = surowe.
 * - Pasek skrotow: znaki 6x8 narysowane w dolnej czesci ekranu (TFTCANVAS_Utils::hintText) -> przyciski na stronie;
 *   ekran glowny / menu (rysowane bez plotna) - stale skroty; ekran INFO modulu -> dymki z opisem klawiszy.
 * - Wejscia ze strony (zadanie async_tcp) -> kolejka -> petla glowna (ta sama droga co klawiatura / kulka / dotyk).
 */

#include "board_pinout.h"

#ifdef HAS_WEBAPP

#include <Arduino.h>
#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include <Preferences.h>
#include <ArduinoJson.h>
#include <esp_heap_caps.h>
#include <logger.h>
#include "configuration.h"
#include "webapp_utils.h"
#include "web_utils.h"
#include "tft_canvas_utils.h"
#include "keyboard_utils.h"
#include "joystick_utils.h"
#include "button_utils.h"
#include "touch_utils.h"
#include "battery_utils.h"
#include "info_screen.h"
#include "display.h"
#ifdef HAS_MAP
    #include "map_utils.h"
#endif
#ifdef HAS_SPECTRUM
    #include "spectrum_utils.h"
#endif
#ifdef HAS_POCSAG
    #include "pocsag_utils.h"
#endif
#ifdef HAS_VOICE
    #include "voice_utils.h"
#endif
#ifdef HAS_GPSINFO
    #include "gpsinfo_utils.h"
#endif
#ifdef HAS_WIFIBT
    #include "wifibt_utils.h"
#endif
#ifdef HAS_RADIO70
    #include "radio70_utils.h"
#endif
#ifdef HAS_SSTV
    #include "sstv_utils.h"
#endif
#ifdef HAS_GAME
    #include "game_utils.h"
#endif
#ifdef HAS_STNC
    #include "stnc_utils.h"
#endif
#ifdef HAS_NPR
    #include "npr_utils.h"
#endif
#ifdef HAS_MESH
    #include "mesh_utils.h"
#endif
#ifdef HAS_SAT
    #include "sat_utils.h"
#endif
#ifdef HAS_APRS2
    #include "aprs2_utils.h"
#endif

extern Configuration        Config;
extern logging::Logger      logger;
extern Beacon*              currentBeacon;
extern int                  menuDisplay;
extern bool                 displayState;
extern uint32_t             displayTime;
uint32_t displayFramePushes();              // display.cpp: licznik wyslan obrazu na TFT
extern volatile int g_wifiDynRx, g_wifiBaWin;   // 30.11: wifi_init_wrap.cpp - bufory RX WiFi naprawde ustawione

namespace WEBAPP_Utils {

    namespace {

        const int       W = 320, H = 240, BAND = 16;
        const size_t    PKT_CAP = 64 * 1024;            // wiadomosc z obrazem (PSRAM)
        const int       MAX_CLIENTS = 3;
        const uint32_t  TICK_MS = 70;                   // porownanie obrazu co 70 ms (gdy ktos patrzy)
        const uint32_t  TICK_R70_MS = 1500;             // silnik Radio70 odbiera: kazda wysylka WiFi = luka ~3-5 ms w probkach
        const uint32_t  IDLE_OFF_MS = 15UL * 60 * 1000; // bez podgladu 15 min = WiFi wylaczone (bateria)

        struct InEv { uint8_t t; uint8_t a; int16_t x, y; };    // t: 1 klawisz, 2 kulka, 3 klik kulki, 4 dotyk

        AsyncWebSocket  ws("/ws");
        bool            on          = false;
        bool            startReq    = false;
        volatile bool   startBusy   = false;            // 23.11: start w tle (menu bez lagu, od razu "lacze")
        volatile int8_t lastRes     = 0;                // ostatnia zmiana z menu: 1 wlaczone, -1 blad, 2 wylaczone
        volatile uint32_t lastResMs = 0;
        QueueHandle_t   inQ         = nullptr;
        uint16_t*       shadow      = nullptr;          // to, co juz wyslane (PSRAM)
        uint16_t*       lin         = nullptr;          // prostokat liniowo
        uint8_t*        pkt         = nullptr;          // wiadomosc
        volatile bool   needFull    = false;            // nowy podglad / prosba strony: caly ekran
        volatile bool   needAll     = false;            // nowy podglad: pasek, INFO i stan od nowa
        uint32_t        tickMs = 0, stanMs = 0, cleanMs = 0, idleMs = 0, batMs = 0;
        uint32_t        hintGenSent = 0xFFFFFFFF;
        String          hintSent, infoSent, stanSent, apName;
        int16_t         barSent     = -1;
        String          batTxt;
        uint32_t        statFrames = 0, statBytes = 0, statRaw = 0, statDrop = 0, statIn = 0;
        uint32_t        pushSeen    = 0xFFFFFFFF;       // licznik odswiezen ekranu przy ostatnim porownaniu
        // 30.11 (uzytkownik: "w trybie radio 70 panel www nie dzialal"): silnik radia (Radio70 / Radio 2m / SSTV / APRS 2m)
        // + WiFi strony zjadaly RAM zdolny do DMA (bufory WiFi); "wolny RAM wewnetrzny" liczy tez pamiec RTC (8 KB, bez DMA),
        // wiec przy ~8 KB "wolnego" DMA bylo ~0 -> stos sieci martwy (zadnej odpowiedzi, nawet ARP) mimo "polaczony",
        // a wylaczenie takiego WiFi = Guru Meditation w ieee80211_output_do. Straznik liczy RAM DMA; bez restartu WiFi.
        const size_t    RAM_SEND    = 6000;             // ponizej (DMA): zadnych wysylek z petli (obraz, pasek, INFO, stan);
                                                        // dane obrazu i kopie wiadomosci w PSRAM - wysylka bierze malo
        const size_t    RAM_CRASH   = 2048;             // ponizej (DMA): stos sieci podejrzany (tylko diagnostyka)
        bool            netSuspect  = false;
        size_t          minSeen     = 0;
        size_t          statRamMin  = 0xFFFFFFFF;        // najmniej RAM DMA przy wlaczonej stronie

        size_t dmaFree() { return heap_caps_get_free_size(MALLOC_CAP_DMA); }

        // 30.11 (pomiar w Radio70: zaladowanie strony -> RAM DMA min 9 KB, /trasy 3 KB, drugi podglad 1,9 KB): przydzialy
        // serwera WWW (zapytania, naglowki, odpowiedzi, kopie wiadomosci) ponizej progu malloc szly do RAM wewnetrznej.
        // Przy silniku radia prog 256 B - serwer w PSRAM; poza nim 4096 jak dotad (GLOS i reszta bez zmian szybkosci).
        int             mallocLimit = 4096;

        void limitSet(int v) {
            #if defined(BOARD_HAS_PSRAM) && defined(TTGO_T_DECK_PLUS)
                heap_caps_malloc_extmem_enable(v);
            #endif
            mallocLimit = v;
        }
        bool ramOk() { return dmaFree() >= RAM_SEND; }

        // ---------- siec domowa (AP+STA): zapisane sieci (Analizator WiFi / Satelity, NVS "wifibt") - strona tez w LAN
        TaskHandle_t    staTask     = nullptr;
        volatile int    staState    = 0;            // 0 nic, 1 szukam, 2 lacze, 3 polaczony, -1 brak sieci, -2 blad, -3 utracona
        String          staSsid, hostName;
        uint32_t        staLostMs   = 0;
        uint32_t        staTryMs    = 0;            // ostatnia proba sieci domowej (ponowienie co 5 min)
        String          sstvQ[8];                   // 22.11: odebrane obrazy SSTV do powiadomienia strony (JSON);
                                                    // 23.11: czekaja tez na zamknieta strone (autozapis po otwarciu)
        int             sstvN       = 0;

        void staJob(void*) {
            staState = 1;
            String sv[8], pv[8];
            {
                Preferences p;
                p.begin("wifibt", true);
                for (int k = 0; k < 8; k++) {
                    sv[k] = p.getString(("s" + String(k)).c_str(), "");
                    pv[k] = p.getString(("p" + String(k)).c_str(), "");
                }
                p.end();
            }
            int n = 0;
            for (int t = 0; t < 3 && on; t++) {      // 22.11: pierwszy skan zaraz po starcie AP bywa nieudany (-2 / 0)
                n = WiFi.scanNetworks();
                if (n > 0) break;
                WiFi.scanDelete();
                delay(1500);
            }
            int best = -1000, bk = -1;
            for (int i = 0; i < n; i++) {
                const String s = WiFi.SSID(i);
                for (int k = 0; k < 8; k++) {
                    if (sv[k].length() && sv[k] == s && WiFi.RSSI(i) > best) {
                        best = WiFi.RSSI(i);
                        bk = k;
                    }
                }
            }
            WiFi.scanDelete();
            if (bk < 0 || !on) {
                staState = -1;
                if (on) WiFi.mode(WIFI_AP);         // bez STA: bez ponawiania polaczenia (skoki kanalu psuja AP)
            } else {
                staSsid  = sv[bk];
                staState = 2;
                WiFi.begin(sv[bk].c_str(), pv[bk].length() ? pv[bk].c_str() : nullptr);
                const uint32_t t0 = millis();
                while (on && millis() - t0 < 15000 && WiFi.status() != WL_CONNECTED) delay(200);
                if (on && WiFi.status() == WL_CONNECTED) {
                    staState  = 3;
                    staLostMs = 0;
                    // 26.11: router jest dalej niz telefon przy AP - 11 dBm dawalo 10-70 % strat i podglad co ~5 s;
                    // oszczedzanie WiFi (modem sleep) dokladalo 0,3-1 s opoznienia - wylaczone, ale tylko bez Bluetooth
                    // (ESP32 przy WiFi + BT wymaga oszczedzania)
                    WiFi.setTxPower(WIFI_POWER_17dBm);
                    if (!btStarted()) WiFi.setSleep(false);
                    logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "WWW", "siec domowa %s: http://%s",
                               staSsid.c_str(), WiFi.localIP().toString().c_str());
                } else {
                    staState = -2;
                    if (on) {
                        WiFi.disconnect();
                        WiFi.mode(WIFI_AP);
                    }
                }
            }
            for (int k = 0; k < 8; k++) pv[k] = "";
            staTask = nullptr;
            vTaskDelete(nullptr);
        }

        void put16(uint8_t* p, uint16_t v) { p[0] = v & 0xFF; p[1] = v >> 8; }

        String esc(const String& s) {
            String o;
            o.reserve(s.length() + 8);
            for (unsigned i = 0; i < s.length(); i++) {
                const char c = s[i];
                if (c == '"' || c == '\\') { o += '\\'; o += c; }
                else if ((uint8_t)c < 32) o += ' ';
                else o += c;
            }
            return o;
        }

        // ---------- ktory ekran
        const char* screenName() {
            #ifdef HAS_NPR
                if (NPR_Utils::isActive()) return "NPR";
            #endif
            #ifdef HAS_STNC
                if (STNC_Utils::isActive()) return "Modem STNC";
            #endif
            #ifdef HAS_APRS2
                if (APRS2_Utils::isActive()) return "APRS 2m";
            #endif
            #ifdef HAS_SSTV
                if (SSTV_Utils::isActive()) return "SSTV";
            #endif
            #ifdef HAS_RADIO70
                if (RADIO70_Utils::isActive()) return "Radio70 / Radio 2m";
            #endif
            #ifdef HAS_GAME
                if (GAME_Utils::isActive()) return "Wyścigi";
            #endif
            #ifdef HAS_MESH
                if (MESH_Utils::isActive()) return "MESH";
            #endif
            #ifdef HAS_SAT
                if (SAT_Utils::isActive()) return "Satelity";
            #endif
            #ifdef HAS_SPECTRUM
                if (SPECTRUM_Utils::isActive()) return "Widmo";
            #endif
            #ifdef HAS_POCSAG
                if (POCSAG_Utils::isActive()) return "POCSAG";
            #endif
            #ifdef HAS_VOICE
                if (VOICE_Utils::screenActive()) return "Głos";
            #endif
            #ifdef HAS_WIFIBT
                if (WIFIBT_Utils::isActive()) return "Analizator WiFi / BT";
            #endif
            #ifdef HAS_GPSINFO
                if (GPSINFO_Utils::isActive()) return "Informacje GPS";
            #endif
            #ifdef HAS_MAP
                if (MAP_Utils::isActive()) {                // 29.11: Trasy / Nawigacja / Odtwarzanie
                    const char* m = MAP_Utils::modeName();
                    return m ? m : "Mapa / stacje LoRa";
                }
            #endif
            if (menuDisplay == 0) return "Ekran główny";
            if (menuDisplay == 9200 || menuDisplay == 9201) return "INFO";
            return "Menu";
        }

        bool r70Busy() {                        // silnik Radio70 (APRS 2m, Radio70, SSTV) - podglad rzadziej
            #ifdef HAS_RADIO70
                return RADIO70_Utils::isActive() || RADIO70_Utils::extActive();
            #else
                return false;
            #endif
        }

        bool moduleScreen() { return strcmp(screenName(), "Ekran główny") && strcmp(screenName(), "INFO") && strcmp(screenName(), "Menu"); }

        int infoPagesFor(INFO_Screen::Page* p) {       // strony INFO do dymkow (opis klawiszy)
            using namespace INFO_Screen;
            #ifdef HAS_APRS2
                if (APRS2_Utils::isActive()) { p[0] = INFO_APRS2; return 1; }
            #endif
            #ifdef HAS_SSTV
                if (SSTV_Utils::isActive()) { p[0] = INFO_SSTV; return 1; }
            #endif
            #ifdef HAS_RADIO70
                if (RADIO70_Utils::isActive()) return 0;
            #endif
            #ifdef HAS_GAME
                if (GAME_Utils::isActive()) return 0;
            #endif
            #ifdef HAS_MESH
                if (MESH_Utils::isActive()) { p[0] = INFO_MESH; return 1; }
            #endif
            #ifdef HAS_SAT
                if (SAT_Utils::isActive()) { p[0] = INFO_SAT; return 1; }
            #endif
            #ifdef HAS_SPECTRUM
                if (SPECTRUM_Utils::isActive()) { p[0] = INFO_WIDMO; p[1] = INFO_ISM; return 2; }
            #endif
            #ifdef HAS_POCSAG
                if (POCSAG_Utils::isActive()) { p[0] = INFO_POCSAG; return 1; }
            #endif
            #ifdef HAS_VOICE
                if (VOICE_Utils::screenActive()) { p[0] = INFO_GLOS; return 1; }
            #endif
            #ifdef HAS_WIFIBT
                if (WIFIBT_Utils::isActive()) { p[0] = INFO_WIFI; p[1] = INFO_BT; return 2; }
            #endif
            #ifdef HAS_GPSINFO
                if (GPSINFO_Utils::isActive()) { p[0] = INFO_GPS; return 1; }
            #endif
            #ifdef HAS_MAP
                if (MAP_Utils::isActive()) { p[0] = (Page)MAP_Utils::infoPageNow(); return 1; }     // 29.11: + TRASY / NAWIGACJA
            #endif
            if (menuDisplay == 0) { p[0] = INFO_MAIN; return 1; }
            return 0;
        }

        // ---------- wejscia ze strony (zadanie async_tcp) -> kolejka
        void onWs(AsyncWebSocket* server, AsyncWebSocketClient* c, AwsEventType type, void* arg, uint8_t* data, size_t len) {
            if (type == WS_EVT_CONNECT) {
                // 23.11 (uzytkownik: "przy polaczeniu AP nie chcialo mnie polaczyc ponownie"): bylo odrzucanie NOWEGO
                // podgladu przy 3 otwartych (np. zawieszona karta w telefonie + komputer). Teraz nowy zawsze wchodzi,
                // a petla (cleanupClients co 1 s) zamyka NAJSTARSZY ponad limit. Martwe polaczenia zamyka biblioteka
                // (5 s bez ACK).
                c->setCloseClientOnQueueFull(false);    // pelna kolejka = pominiety kawalek (dosylamy calosc), nie zerwanie
                needFull = true;
                needAll  = true;
                return;
            }
            if (type != WS_EVT_DATA) return;
            const AwsFrameInfo* fi = (const AwsFrameInfo*)arg;
            if (!fi->final || fi->index != 0 || fi->len != len || fi->opcode != WS_TEXT || len > 160) return;
            JsonDocument d;
            if (deserializeJson(d, (const char*)data, len)) return;
            const char* t = d["t"] | "";
            InEv e = {0, 0, 0, 0};
            if (!strcmp(t, "k"))        { e.t = 1; e.a = (uint8_t)(d["k"] | 0); if (!e.a) return; }
            else if (!strcmp(t, "j"))   { e.t = 2; e.a = (uint8_t)(d["d"] | 0); if (e.a > 3) return; }
            else if (!strcmp(t, "b"))   { e.t = 3; e.a = (uint8_t)(d["n"] | 1); }
            else if (!strcmp(t, "tp"))  { e.t = 4; e.a = (uint8_t)(d["e"] | 0); e.x = d["x"] | 0; e.y = d["y"] | 0; if (e.a > 2) return; }
            else if (!strcmp(t, "full")) { needFull = true; needAll = true; return; }
            else return;
            if (inQ) xQueueSend(inQ, &e, 0);
        }

        void handleInput() {
            InEv e;
            for (int n = 0; n < 8 && inQ && xQueueReceive(inQ, &e, 0) == pdTRUE; n++) {
                statIn++;
                idleMs = millis();
                switch (e.t) {
                    case 1: KEYBOARD_Utils::processPressedKey((char)e.a); break;    // jak klawiatura (budzi ekran sama)
                    case 2:
                        if (!displayState) { displayToggle(true); displayTime = millis(); displayState = true; }
                        JOYSTICK_Utils::direction(e.a);                             // jak kulka (blokada sprawdzana tam)
                        break;
                    case 3:
                        if (!displayState) { displayToggle(true); displayTime = millis(); displayState = true; }
                        if (!KEYBOARD_Utils::keyLocked()) BUTTON_Utils::webClick(e.a);
                        else KEYBOARD_Utils::lockBlocks();
                        break;
                    case 4: TOUCH_Utils::webPointer(e.a, e.x, e.y); break;
                }
            }
        }

        // ---------- obraz
        size_t rle(const uint16_t* p, int n, uint8_t* out, size_t cap) {    // 0..127 = n+1 pikseli dosl., 128..255 = n-126 x piksel
            size_t o = 0;
            int i = 0;
            while (i < n) {
                int r = 1;
                while (i + r < n && r < 129 && p[i + r] == p[i]) r++;
                if (r >= 2) {
                    if (o + 3 > cap) return 0;
                    out[o++] = (uint8_t)(126 + r);
                    memcpy(out + o, &p[i], 2);
                    o += 2;
                    i += r;
                    continue;
                }
                const int s = i;
                int L = 0;
                while (i < n && L < 128) {
                    if (L > 0 && i + 2 < n && p[i] == p[i + 1] && p[i] == p[i + 2]) break;     // dalej powtorzenie
                    i++;
                    L++;
                }
                if (o + 1 + (size_t)L * 2 > cap) return 0;
                out[o++] = (uint8_t)(L - 1);
                memcpy(out + o, &p[s], (size_t)L * 2);
                o += (size_t)L * 2;
            }
            return o;
        }

        // Kopie wiadomosci WebSocket (wektor w bibliotece) do PSRAM: przy APRS 2m + WiFi zostaje ~18 KB RAM wewnetrznego,
        // a male kawalki (< 4 KB) szlyby tam. Prog malloc() -> PSRAM tylko na czas kopiowania wiadomosci (22.11).
        AsyncWebSocket::SendStatus sendBin(const uint8_t* p, size_t n) {
            heap_caps_malloc_extmem_enable(32);
            const AsyncWebSocket::SendStatus st = ws.binaryAll(p, n);
            heap_caps_malloc_extmem_enable(mallocLimit);
            return st;
        }

        AsyncWebSocket::SendStatus sendTxt(const String& m) {
            heap_caps_malloc_extmem_enable(32);
            const AsyncWebSocket::SendStatus st = ws.textAll(m);
            heap_caps_malloc_extmem_enable(mallocLimit);
            return st;
        }

        size_t putRect(const uint16_t* fb, int x, int y, int w, int h, uint8_t* o) {    // [x][y][w][h][kod][dlugosc u32][dane]
            int n = 0;
            for (int r = 0; r < h; r++) {       // najpierw do kopii, z kopii do wiadomosci = wyslane to samo co w kopii
                uint16_t* sh = shadow + (y + r) * W + x;
                memcpy(sh, fb + (y + r) * W + x, (size_t)w * 2);
                memcpy(lin + n, sh, (size_t)w * 2);
                n += w;
            }
            put16(o, x);
            put16(o + 2, y);
            put16(o + 4, w);
            put16(o + 6, h);
            size_t len = rle(lin, n, o + 13, (size_t)n * 2);
            if (len) o[8] = 1;
            else {
                o[8] = 0;                       // RLE wieksze niz surowe (obraz, mapa): surowe
                memcpy(o + 13, lin, (size_t)n * 2);
                len = (size_t)n * 2;
            }
            o[9]  = len & 0xFF;
            o[10] = (len >> 8) & 0xFF;
            o[11] = (len >> 16) & 0xFF;
            o[12] = 0;
            statRaw += (size_t)n * 2;
            return 13 + len;
        }

        void stream() {                         // jedna wiadomosc na cykl: [2][liczba][prostokaty...]
            const uint16_t* fb = TFTCANVAS_Utils::frame();
            if (!fb || !shadow) return;
            const uint32_t gp = displayFramePushes();
            if (!needFull && gp == pushSeen) return;                              // ekran nie byl odswiezany: bez porownania
            if (!ramOk()) return;                                                 // malo RAM: obraz poczeka
            if (!ws.availableForWriteAll()) return;                               // podglad jeszcze nie odebral
            bool rest = false;                                                    // zostalo cos na nastepny cykl
            if (needFull) {
                needFull = false;
                for (int i = 0; i < W * H; i++) shadow[i] = (uint16_t)~fb[i];     // wszystko "inne" = caly ekran
            }
            size_t off = 2;
            int n = 0;
            for (int by = 0; by < H; by += BAND) {
                int x0 = W, x1 = -1, r0 = -1, r1 = -1;
                for (int r = by; r < by + BAND; r++) {
                    const uint32_t* a = (const uint32_t*)(fb + r * W);
                    const uint32_t* b = (const uint32_t*)(shadow + r * W);
                    int k0 = 0;
                    while (k0 < W / 2 && a[k0] == b[k0]) k0++;
                    if (k0 == W / 2) continue;
                    int k1 = W / 2 - 1;
                    while (k1 > k0 && a[k1] == b[k1]) k1--;
                    if (k0 * 2 < x0) x0 = k0 * 2;
                    if (k1 * 2 + 1 > x1) x1 = k1 * 2 + 1;
                    if (r0 < 0) r0 = r;
                    r1 = r;
                }
                if (r0 < 0) continue;
                const int w = x1 - x0 + 1, h = r1 - r0 + 1;
                if (off + 13 + (size_t)w * h * 2 > PKT_CAP || n >= 250) {        // reszta w nastepnym cyklu
                    rest = true;
                    break;
                }
                off += putRect(fb, x0, r0, w, h, pkt + off);
                n++;
            }
            if (!rest) pushSeen = gp;
            if (!n) return;
            pkt[0] = 2;
            pkt[1] = (uint8_t)n;
            const AsyncWebSocket::SendStatus st = sendBin(pkt, off);
            statFrames++;
            statBytes += off;
            if (st != AsyncWebSocket::ENQUEUED) {       // ktorys podglad nie dostal: dosylamy caly ekran
                statDrop++;
                needFull = true;
            }
        }

        // ---------- pasek skrotow, INFO, stan
        void sendHint() {
            int16_t bar = 0;
            String lines;
            if (moduleScreen()) lines = TFTCANVAS_Utils::hintText(bar);
            else if (menuDisplay == 0) lines = "";      // ekran glowny: przyciski z INFO (strona)
            else if (menuDisplay == 9200 || menuDisplay == 9201) lines = "D strona 2  Q zamknij";
            else lines = "W/S wybor  D/ENTER dalej  A/Q wstecz";
            if (!needAll && lines == hintSent && bar == barSent) return;
            String m = "{\"t\":\"hint\",\"bar\":" + String((int)bar) + ",\"l\":[";
            int s = 0, k = 0;
            while (s <= (int)lines.length() && lines.length()) {
                int e = lines.indexOf('\n', s);
                if (e < 0) e = lines.length();
                if (k++) m += ',';
                m += "\"" + esc(lines.substring(s, e)) + "\"";
                s = e + 1;
            }
            m += "]}";
            if (sendTxt(m) == AsyncWebSocket::ENQUEUED) {
                hintSent = lines;
                barSent  = bar;
            }
        }

        void sendInfo() {
            INFO_Screen::Page p[2];
            const int np = infoPagesFor(p);
            String key = String(np);
            for (int i = 0; i < np; i++) key += "," + String((int)p[i]);
            if (!needAll && key == infoSent) return;
            String m = "{\"t\":\"info\",\"p\":[";
            for (int i = 0; i < np; i++) {
                const char* title;
                const char* const* lines;
                uint8_t n;
                if (!INFO_Screen::page(p[i], title, lines, n)) continue;
                if (i) m += ',';
                m += "[\"" + esc(title) + "\",[";
                for (uint8_t j = 0; j < n; j++) {
                    if (j) m += ',';
                    m += "\"" + esc(lines[j]) + "\"";
                }
                m += "]]";
            }
            m += "]}";
            if (sendTxt(m) == AsyncWebSocket::ENQUEUED) infoSent = key;
        }

        void sendStan() {
            if (millis() - batMs > 10000 || !batTxt.length()) {
                batMs = millis();
                const float v = BATTERY_Utils::readBatteryVoltage();
                batTxt = v > 2.5f ? String(v, 2) + " V" : "";
            }
            const String m = "{\"t\":\"stan\",\"znak\":\"" + esc(currentBeacon ? currentBeacon->callsign : String("T-Deck")) +
                             "\",\"ekran\":\"" + esc(screenName()) + "\",\"bat\":\"" + batTxt + "\",\"kl\":" + String((int)ws.count()) +
                             ",\"lan\":\"" + lanIP() + "\",\"r70\":" + String(r70Busy() ? 1 : 0) + "}";
            if (!needAll && m == stanSent) return;
            if (sendTxt(m) == AsyncWebSocket::ENQUEUED) stanSent = m;
        }

    }

    bool active()   { return on; }
    int  clients()  { return on ? (int)ws.count() : 0; }
    String ssid()   { return apName; }
    String homeSsid() { return staState == 3 ? staSsid : String(""); }

    void sstvNew(const String& n, const String& f) {    // 22.11 (uzytkownik): odebrany SSTV od razu na komputer (strona)
        if (sstvN >= 8) {                       // najstarszy wypada (obraz zostaje w T-Decku - zakladka Pliki)
            for (int i = 1; i < 8; i++) sstvQ[i - 1] = sstvQ[i];
            sstvN = 7;
        }
        sstvQ[sstvN++] = "{\"t\":\"sstv\",\"n\":\"" + esc(n) + "\",\"f\":\"" + esc(f) + "\"}";
    }

    void staAdopt() {                           // 22.11: Satelity polaczyly sie z siecia domowa (TLE) - strona ja przejmuje
        if (!on || WiFi.status() != WL_CONNECTED) return;
        staSsid   = WiFi.SSID();
        staState  = 3;
        staLostMs = 0;
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "WWW", "siec domowa %s (po TLE): http://%s", staSsid.c_str(),
                   WiFi.localIP().toString().c_str());
    }

    String lanIP()  { return (on && staState == 3 && WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : String(""); }
    void requestStart() { startReq = true; }

    bool start() {
        if (on) return true;
        if (!inQ) inQ = xQueueCreate(32, sizeof(InEv));
        if (!shadow) shadow = (uint16_t*)heap_caps_malloc((size_t)W * H * 2, MALLOC_CAP_SPIRAM);
        if (!lin) lin = (uint16_t*)heap_caps_malloc((size_t)W * BAND * 2, MALLOC_CAP_SPIRAM);
        if (!pkt) pkt = (uint8_t*)heap_caps_malloc(PKT_CAP, MALLOC_CAP_SPIRAM);
        if (!inQ || !shadow || !lin || !pkt) {
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_ERROR, "WWW", "brak pamieci");
            return false;
        }
        const uint32_t h0 = ESP.getFreeHeap();
        // 30.11: prog malloc() -> PSRAM 4 KB juz przy starcie WiFi (jak po kazdej wysylce - sendBin/sendTxt). Przy progu
        // ze startu programu (100 KB) pierwsze wlaczenie strony bralo 57 KB RAM wewnetrznej (33 KB zostawalo po wylaczeniu),
        // potem silnik radia (Radio70 / APRS 2m / SSTV) nie mial zapasu.
        limitSet(4096);
        WiFi.persistent(false);                 // bez zapisu do NVS WiFi (flash)
        if (!WiFi.mode(WIFI_MODE_APSTA)) {      // AP (zawsze) + STA (siec domowa, jesli zapisana i w zasiegu)
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_ERROR, "WWW", "WiFi nie wystartowal");
            return false;
        }
        String cs = currentBeacon ? currentBeacon->callsign : String("T-Deck");
        cs.replace(" ", "");
        apName = "TDeck-" + cs;                 // dwa T-Decki obok siebie = dwie sieci
        hostName = apName;
        hostName.toLowerCase();                 // nazwa w routerze (DHCP); bez mDNS - 22.11 RAM
        WiFi.setHostname(hostName.c_str());
        const String& pw = Config.wifiAP.password;
        // 23.11: do 8 stacji (domyslnie Arduino 4: telefon po zmianie adresu MAC + komputer + tablet = koniec miejsc,
        // stare skojarzenie znika dopiero po 5 min ciszy)
        if (!WiFi.softAP(apName.c_str(), pw.length() ? pw.c_str() : nullptr, 1, 0, 8)) {
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_ERROR, "WWW", "softAP nie wystartowal (haslo min. 8 znakow?)");
            WiFi.mode(WIFI_OFF);
            return false;
        }
        WiFi.setTxPower(WIFI_POWER_11dBm);      // telefon obok: wystarczy, mniej zaklocen dla odbiornika i baterii
        static bool wsInit = false;
        if (!wsInit) {
            ws.onEvent(onWs);
            wsInit = true;
        }
        WEB_Utils::setupApp(&ws);
        idleMs   = millis();                    // 23.11: przed "on" (start w osobnym zadaniu - petla nie moze zobaczyc
        needFull = true;                        // starego idleMs i od razu wylaczyc WiFi)
        needAll  = true;
        hintGenSent = 0xFFFFFFFF;
        staState = 0;
        staTryMs = millis();
        netSuspect = false;                     // 30.11: straznik RAM od tego miejsca (WiFi juz zajelo swoje)
        minSeen  = heap_caps_get_minimum_free_size(MALLOC_CAP_DMA);
        on       = true;
        if (!staTask && xTaskCreatePinnedToCore(staJob, "wwwsta", 6144, nullptr, 1, &staTask, 1) != pdPASS) {
            staTask = nullptr;                  // bez sieci domowej - sam AP
            WiFi.mode(WIFI_AP);
        }
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "WWW", "start %s 192.168.4.1, RAM %u -> %u", apName.c_str(),
                   (unsigned)h0, (unsigned)ESP.getFreeHeap());
        return true;
    }

    void stop() {
        if (!on) return;
        on = false;
        ws.closeAll();                          // serwer HTTP zostaje (ponowny bind portu 80 nie wychodzil - TIME_WAIT)
        staState = 0;
        for (int i = 0; i < 40 && staTask; i++) delay(50);     // zadanie STA konczy sie samo (sprawdza "on")
        WiFi.disconnect(true);
        WiFi.softAPdisconnect(true);
        WiFi.mode(WIFI_OFF);
        limitSet(4096);                         // 30.11: jak po kazdej wysylce (bez progu 256 z silnika radia)
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "WWW", "stop, RAM %u", (unsigned)ESP.getFreeHeap());
    }

    bool toggle() {
        if (on) stop();
        else start();
        return on;
    }

    // 23.11 (uzytkownik: "niech nie bedzie lagu przy zalaczaniu, niech w menu po wlaczeniu od razu wyskakuje info ze
    // laczy"): start WiFi w osobnym zadaniu - menu rysuje sie dalej i pokazuje "lacze"; wylaczenie od razu.
    namespace {
        void upJob(void*) {
            const bool ok = start();
            lastRes   = ok ? 1 : -1;
            lastResMs = millis();
            startBusy = false;
            vTaskDelete(nullptr);
        }
    }

    bool starting() { return startBusy; }

    void menuToggle() {
        if (startBusy) return;                  // start trwa (drugi ENTER nic nie psuje)
        if (on) {
            stop();
            lastRes   = 2;
            lastResMs = millis();
            return;
        }
        startBusy = true;
        if (xTaskCreatePinnedToCore(upJob, "wwwup", 8192, nullptr, 1, nullptr, 1) != pdPASS) {
            const bool ok = start();            // brak pamieci na zadanie: jak dotad (z lagiem)
            lastRes   = ok ? 1 : -1;
            lastResMs = millis();
            startBusy = false;
        }
    }

    int8_t lastResult(uint32_t* ms) {
        if (ms) *ms = lastResMs;
        return lastRes;
    }

    int homeState() { return on ? (int)staState : 0; }

    void loop() {
        if (startReq) {
            startReq = false;
            start();
        }
        if (!on) return;
        const uint32_t now = millis();
        {                                       // 30.11: straznik RAM DMA (opis przy RAM_CRASH)
            const size_t fr = dmaFree();
            const size_t mf = heap_caps_get_minimum_free_size(MALLOC_CAP_DMA);
            if (fr < statRamMin) statRamMin = fr;
            if (mf < minSeen) {                 // nowe minimum od startu (spadek miedzy obiegami petli)
                minSeen = mf;
                if (mf < statRamMin) statRamMin = mf;
                if (mf < RAM_CRASH) netSuspect = true;
            }
            if (fr < RAM_CRASH) netSuspect = true;
            const int lim = r70Busy() ? 256 : 4096;     // 30.11: opis przy mallocLimit
            if (lim != mallocLimit) limitSet(lim);
        }
        handleInput();
        #ifdef HAS_SSTV
            SSTV_Utils::webPoll();              // strona uzyla karty SD: stan ekranu od nowa
        #endif
        if (now - cleanMs > 1000) {
            cleanMs = now;
            ws.cleanupClients(MAX_CLIENTS);
            if (staState < 0 && !staTask && now - staTryMs > 5UL * 60 * 1000 && WiFi.softAPgetStationNum() == 0 &&
                WiFi.getMode() == WIFI_MODE_AP && !r70Busy()) {   // 22.11: brak sieci domowej - nowa proba co 5 min (gdy nikt nie wisi na AP)
                staTryMs = now;
                if (WiFi.mode(WIFI_MODE_APSTA) &&
                    xTaskCreatePinnedToCore(staJob, "wwwsta", 6144, nullptr, 1, &staTask, 1) != pdPASS) {
                    staTask = nullptr;
                    WiFi.mode(WIFI_AP);
                }
            }
            if (staState == 3) {                // siec domowa zniknela na minute: sam AP (ponowienie jak wyzej)
                if (WiFi.status() == WL_CONNECTED) staLostMs = 0;
                else if (!staLostMs) staLostMs = now;
                else if (now - staLostMs > 60000) {
                    WiFi.disconnect();
                    WiFi.mode(WIFI_AP);
                    WiFi.setTxPower(WIFI_POWER_11dBm);      // 26.11: sam AP - telefon obok, jak przy starcie
                    staState = -3;
                    logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "WWW", "siec domowa utracona - sam AP");
                }
            }
            if (ws.count() > 0 || WiFi.softAPgetStationNum() > 0) idleMs = now;
            else if (now - idleMs > IDLE_OFF_MS) {
                logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "WWW", "15 min bez podgladu - wylaczam WiFi");
                stop();
                return;
            }
        }
        if (ws.count() == 0) return;
        const uint32_t tick = r70Busy() ? TICK_R70_MS : TICK_MS;
        if (now - tickMs < tick) return;
        tickMs = now;
        const bool all = needAll;
        stream();
        if (ws.availableForWriteAll() && ramOk()) {     // 30.11: tekst tez dopiero przy zapasie RAM
            const uint32_t g = TFTCANVAS_Utils::hintGen();
            if (all || g != hintGenSent || now - stanMs > 1000) {
                hintGenSent = g;
                sendHint();
            }
            sendInfo();
            while (sstvN > 0 && sendTxt(sstvQ[0]) == AsyncWebSocket::ENQUEUED) {   // powiadomienia o obrazach SSTV
                for (int i = 1; i < sstvN; i++) sstvQ[i - 1] = sstvQ[i];
                sstvN--;
            }
            if (all || now - stanMs > 1000) {
                stanMs = now;
                sendStan();
            }
            if (all) needAll = false;
        }
    }

    // ---------- zakladka WiFi (22.11 uzytkownik: "jesli sie nie da daj osobna zakladke obok config do wifi"): wspolna
    // lista 8 sieci (NVS "wifibt" - ta sama co w Satelitach i Analizatorze WiFi). Hasla nigdy nie wracaja na strone.
    namespace {
        void staKick() {                        // proba sieci domowej teraz (po dodaniu sieci / "Polacz teraz")
            if (!on || staTask || staState == 3) return;
            staTryMs = millis();
            if (WiFi.getMode() == WIFI_MODE_AP) WiFi.mode(WIFI_MODE_APSTA);
            if (xTaskCreatePinnedToCore(staJob, "wwwsta", 6144, nullptr, 1, &staTask, 1) != pdPASS) staTask = nullptr;
        }

        String param(AsyncWebServerRequest* r, const char* n) {
            if (r->hasParam(n, true)) return r->getParam(n, true)->value();
            if (r->hasParam(n)) return r->getParam(n)->value();
            return String("");
        }
    }

    void routes(AsyncWebServer& server) {
        server.on("/wifi-stan", HTTP_GET, [](AsyncWebServerRequest* r) {
            Preferences p;
            p.begin("wifibt", true);
            String j = "{\"ap\":\"" + esc(apName) + "\",\"lan\":\"" + lanIP() + "\",\"siec\":\"" +
                       esc(staState == 3 ? staSsid : String("")) + "\",\"sta\":" + String(staState) + ",\"sieci\":[";
            bool first = true;
            for (int k = 0; k < 8; k++) {
                const String s = p.getString(("s" + String(k)).c_str(), "");
                if (!s.length()) continue;
                if (!first) j += ',';
                first = false;
                j += "{\"s\":\"" + esc(s) + "\",\"h\":" + String(p.getString(("p" + String(k)).c_str(), "").length() ? 1 : 0) + "}";
            }
            p.end();
            j += "]}";
            r->send(200, "application/json", j);
        });
        server.on("/wifi-dodaj", HTTP_POST, [](AsyncWebServerRequest* r) {
            const String s = param(r, "s"), pw = param(r, "p");
            if (!s.length() || s.length() > 32 || pw.length() > 63 || (pw.length() && pw.length() < 8)) {
                r->send(200, "text/plain", "zla nazwa albo haslo (WPA: 8-63 znaki, puste = siec otwarta)");
                return;
            }
            Preferences p;
            p.begin("wifibt", false);
            int slot = -1;
            for (int k = 0; k < 8 && slot < 0; k++) if (p.getString(("s" + String(k)).c_str(), "") == s) slot = k;      // ta sama: nowe haslo
            for (int k = 0; k < 8 && slot < 0; k++) if (!p.getString(("s" + String(k)).c_str(), "").length()) slot = k;  // wolne miejsce
            if (slot < 0) {                     // pelna lista: jak Satelity - kolejno najstarsza
                slot = p.getUChar("pn", 0) % 8;
                p.putUChar("pn", (slot + 1) % 8);
            }
            p.putString(("s" + String(slot)).c_str(), s);
            p.putString(("p" + String(slot)).c_str(), pw);
            p.end();
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "WWW", "siec WiFi zapisana ze strony: %s", s.c_str());
            staKick();
            r->send(200, "text/plain", "zapisano " + s + (staState == 3 ? "" : " - lacze..."));
        });
        server.on("/wifi-usun", HTTP_POST, [](AsyncWebServerRequest* r) {
            const String s = param(r, "s");
            Preferences p;
            p.begin("wifibt", false);
            bool ok = false;
            for (int k = 0; k < 8; k++) {
                if (s.length() && p.getString(("s" + String(k)).c_str(), "") == s) {
                    p.remove(("s" + String(k)).c_str());
                    p.remove(("p" + String(k)).c_str());
                    ok = true;
                }
            }
            p.end();
            r->send(200, "text/plain", ok ? "usunieto " + s : String("nie ma takiej sieci"));
        });
        server.on("/wifi-polacz", HTTP_POST, [](AsyncWebServerRequest* r) {
            if (staState == 3) {
                r->send(200, "text/plain", "juz w sieci " + staSsid + " (" + lanIP() + ")");
                return;
            }
            if (staTask) {
                r->send(200, "text/plain", "laczenie trwa...");
                return;
            }
            staKick();
            r->send(200, "text/plain", "szukam zapisanej sieci...");
        });
        server.on("/wifi-szukaj", HTTP_GET, [](AsyncWebServerRequest* r) {   // skan w tle: start, potem ?wynik=1 co 1 s
            if (staTask) {
                r->send(200, "application/json", "{\"stan\":\"zajete\"}");
                return;
            }
            const int n = WiFi.scanComplete();
            if (n == WIFI_SCAN_RUNNING) {
                r->send(200, "application/json", "{\"stan\":\"szukam\"}");
                return;
            }
            if (r->hasParam("wynik")) {
                if (n < 0) {
                    r->send(200, "application/json", "{\"stan\":\"blad\"}");
                    return;
                }
                String j = "{\"stan\":\"gotowe\",\"sieci\":[";
                String seen = "\n";
                bool first = true;
                for (int i = 0; i < n; i++) {   // kazda nazwa raz (najsilniejsza - wyniki sa od najsilniejszej)
                    const String s = WiFi.SSID(i);
                    if (!s.length() || seen.indexOf("\n" + s + "\n") >= 0) continue;
                    seen += s + "\n";
                    if (!first) j += ',';
                    first = false;
                    j += "{\"s\":\"" + esc(s) + "\",\"r\":" + String(WiFi.RSSI(i)) + ",\"z\":" +
                         String(WiFi.encryptionType(i) == WIFI_AUTH_OPEN ? 0 : 1) + ",\"k\":" + String(WiFi.channel(i)) + "}";
                }
                j += "]}";
                WiFi.scanDelete();
                r->send(200, "application/json", j);
                return;
            }
            if (WiFi.getMode() == WIFI_MODE_AP) WiFi.mode(WIFI_MODE_APSTA);
            WiFi.scanDelete();
            WiFi.scanNetworks(true);
            r->send(200, "application/json", "{\"stan\":\"szukam\"}");
        });
    }

    String diag() {
        char b[420];
        snprintf(b, sizeof(b), "#WWW on=%d ssid=%s klienci=%d stacje_wifi=%d sta=%d lan=%s kanal=%d kawalki=%lu bajty=%lu surowe=%lu "
                 "pominiete=%lu wejscia=%lu heap=%u blok=%u dma=%u dma_blok=%u dma_min_www=%u dma_min=%u podejrzany=%d zadania=%u",
                 on ? 1 : 0, apName.c_str(), clients(), on ? (int)WiFi.softAPgetStationNum() : 0, staState, lanIP().c_str(),
                 on ? (int)WiFi.channel() : 0, (unsigned long)statFrames, (unsigned long)statBytes, (unsigned long)statRaw,
                 (unsigned long)statDrop, (unsigned long)statIn, (unsigned)ESP.getFreeHeap(),
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
                 (unsigned)dmaFree(), (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_DMA),
                 (unsigned)(statRamMin == (size_t)0xFFFFFFFF ? 0 : statRamMin),
                 (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_DMA), netSuspect ? 1 : 0, (unsigned)uxTaskGetNumberOfTasks());
        String o(b);
        o += " wifi_rx=" + String((int)g_wifiDynRx) + " ba_win=" + String((int)g_wifiBaWin);
        // 30.11: ktore znane zadania istnieja (tez skasowane, czekajace na sprzatniecie przez IDLE)
        static const char* const NAMES[] = {"ism", "ismsave", "ton", "tonwb", "r70", "r70nr", "r70mic", "glos", "gra_dzw", "a2save",
                                            "stsave", "meshsave", "sygnal", "wwwsta", "wwwup", "async_tcp", "npr", "nprfr", "nprfs",
                                            "nprfu", "nprtx", "nprtxp", "tle", "testbt", "testwifi", "ble", "ll", "mesh_adv",
                                            "nimble_host", "uart_rx", "btController", "BTC_TASK", "BTU_TASK", "hciT", "wifi",
                                            "tiT", "sys_evt", "arduino_events", "esp_timer", "Tmr Svc", "loopTask", "IDLE",
                                            "ipc0", "ipc1", "pthread"};
        o += " lista=";
        for (const char* n : NAMES) if (xTaskGetHandle(n)) { o += n; o += ','; }
        return o;
    }

}

#endif
