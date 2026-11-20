/* WYSCIGI: auta z gory na drogach z mapy trackera, gra przez radio ISM 433 (SX1262 GFSK) - SP9TKN 2026
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 *
 * 20.11 (uzytkownik: "wyscigi samochodow z gory z wykorzystaniem transmisji radiowej", "multiplayer a lacze radio",
 * pasmo: ISM 433, 10 mW). Plansza = drogi z mapy trackera wokol mojej pozycji GPS (bez GPS: srodek ostatniego widoku
 * mapy), 2 m/px, 2 x 2 km, jezdnie pogrubione. Punkty kontrolne na drogach, okrazenia, meta.
 * Radio: GFSK 50 kbit/s, 434,300 MHz, 10 dBm. Gwiazda: zakladajacy co 100 ms (3-4 auta: 140 ms) nadaje stan wszystkich
 * aut i wywoluje jednego gracza, ten od razu odpowiada swoim stanem - nikt nie nadaje naraz. Kazdy T-Deck liczy ruch
 * swojego auta, cudze auta miedzy paczkami sa przewidywane. Licznik czasu nadawania (okno 60 s) pilnuje < 10 %.
 * Sterowanie (uzytkownik: "lewo prawo ad, a i k gaz hamulec, spacja reczny", "nie sterujemy kulka w samochodach"):
 * A / D skret (kazde nacisniecie skreca przez ~0,15 s - kolejne nacisniecia daja plynny skret, klawiatura T-Decka nie
 * zglasza puszczenia klawisza), I gaz / K hamulec (stopnie 0-4, auto trzyma wybrany), SPACJA reczny (mocne hamowanie
 * i poslizg), R na ostatni punkt kontrolny. Kulka tylko w menu.
 */

#include "game_utils.h"

#ifdef HAS_GAME

#include <RadioLib.h>
#include <logger.h>
#include <Preferences.h>
#include <driver/i2s.h>
#include <esp_heap_caps.h>
#include <esp_system.h>
#include "tft_canvas_utils.h"
#include "lora_utils.h"
#include "map_utils.h"
#include "notification_utils.h"
#include "configuration.h"

#ifndef RADIO_TCXO_VOLTAGE
    #define RADIO_TCXO_VOLTAGE  1.8     // jak lora_utils.cpp (T-Deck Plus: 1,8 V)
#endif

extern SX1262           radio;
extern logging::Logger  logger;
extern int              menuDisplay;
extern bool             operationDone;
extern bool             transmitFlag;
extern Beacon*          currentBeacon;
void displayWake();                                 // display.cpp: SLPOUT + DISPON
void displayNop();                                  // display.cpp: NOP ST7789 (pierwszy zapis po radiu)

namespace GAME_Utils {

    // ------------------------------------------------------------------ stale

    const float     RF_MHZ  = 434.300f;             // ISM 433,05-434,79 MHz: 10 mW e.r.p., < 10 % czasu nadawania
    const int8_t    RF_DBM  = 10;
    const float     RF_KBPS = 50.0f, RF_DEV = 25.0f, RF_BW = 117.3f;
    const uint8_t   VER     = 1;
    const int       BW = 1024, BH = 1024;           // plansza w PSRAM (2 MB)
    const float     MPP = 2.0f;                     // metry na piksel planszy
    const int       HUD = 14, VW = 320, VH = 240 - HUD;
    const int       MAXP = 4, MAXCP = 8, CP_R = 30;
    const float     VMAX = 125.0f, ACC = 85.0f, BRK = 260.0f, COAST = 70.0f;      // px/s, px/s^2
    const float     LVL[5] = {0.0f, 0.4f, 0.65f, 0.85f, 1.0f};                   // stopnie gazu
    const float     VF[5]   = {1.0f, 0.65f, 0.38f, 0.18f, 0.0f};                 // droga, polna, trawa, woda, poza
    const float     GRIP[5] = {9.0f, 5.0f, 3.5f, 2.0f, 2.0f};                    // jak szybko ruch idzie za autem
    const float     STEER_RATE = 2.6f;                                            // rad/s w czasie skretu (A/D)
    const uint32_t  STEER_MS = 150, HB_MS = 600;                                  // skret na nacisniecie, reczny
    // kolory planszy (RGB565) - teren rozpoznawany po kolorze piksela pod autem
    const uint16_t  C_GRASS = 0x2384, C_ASPH = 0x6B6D, C_MAIN = 0x94B2, C_DIRT = 0x9A86, C_WATER = 0x1A3F;
    // grubosc [px] i kolor klas linii mapy: jezioro rzeka brzeg kolej woj. kraj. ekspr. autostr. granica powiat. ulica
    // polna sciezka chodnik (0 = pominieta)
    const uint8_t   WCLS[14] = {4, 5, 3, 0, 18, 20, 22, 24, 0, 15, 12, 9, 5, 0};
    const uint16_t  CCLS[14] = {C_WATER, C_WATER, C_WATER, 0, C_MAIN, C_MAIN, C_MAIN, C_MAIN, 0, C_ASPH, C_ASPH, C_DIRT,
                                C_DIRT, 0};
    const uint16_t  CAR_COL[MAXP] = {0xF800, 0x051F, 0xFFE0, 0xF81F};             // czerwony, niebieski, zolty, fiolet

    inline uint16_t sw16(uint16_t c) { return (uint16_t)((c >> 8) | (c << 8)); }  // bufor sprite: bajty zamienione

    // ------------------------------------------------------------------ stan

    enum St : uint8_t { ST_MENU, ST_HOST, ST_SEARCH, ST_JOINED, ST_COUNT, ST_RACE, ST_RESULT };
    enum Mode : uint8_t { M_SOLO, M_HOST, M_CLIENT };

    struct Car {
        bool     used = false, bot = false;
        char     call[11] = "";
        float    x = 0, y = 0, h = 0, m = 0, spd = 0;   // pozycja, kierunek auta, kierunek ruchu (poslizg), px/s
        uint8_t  lap = 0, cpn = 1, last = 0;            // okrazenia ukonczone, nastepny i ostatni zaliczony punkt
        uint32_t fin = 0;                               // czas mety [ms od startu], 0 = jedzie
        uint32_t rxMs = 0;                              // ostatnia paczka (auta z radia)
        float    dx = 0, dy = 0;                        // wygladzona pozycja do rysowania (auta z radia)
        uint8_t  lvl = 4;                               // gaz (boty)
    };

    bool        active = false, startReq = false;
    St          st = ST_MENU;
    Mode        mode = M_SOLO;
    int         menuSel = 0;
    uint8_t     laps = 3;
    uint16_t*   big = nullptr;
    bool        trackOk = false;                        // plansza narysowana dla tLat/tLon
    bool        fromMap = false;                        // drogi z mapy (false = tor zastepczy)
    double      tLat = 0, tLon = 0;
    uint8_t     ncp = 6;
    int16_t     cpX[MAXCP], cpY[MAXCP];
    Car         car[MAXP];
    int         me = 0;
    uint8_t     lvl = 4;                                // moj gaz (I wiecej, K mniej / hamulec)
    int8_t      steerDir = 0;                           // A = -1, D = +1
    uint32_t    steerUntil = 0, hbUntil = 0;            // skret trwa do / reczny trzyma do
    uint16_t    gameId = 0;
    uint32_t    startAt = 0, raceT0 = 0, endMs = 0, firstFinMs = 0;
    uint32_t    stepMs = 0, lastTxMs = 0, lastLobMs = 0, lastJoinMs = 0, lastHostRx = 0, cpuPrev = 80;
    uint8_t     pollIdx = 0;
    bool        autoMe = false;                         // DEV_DIAG #GAMEAUTO: autopilot mojego auta (testy)
    String      note;
    uint32_t    noteMs = 0;
    uint32_t    frames = 0, fpsMs = 0, fps = 0;

    // trasa (menu): moja pozycja GPS albo miasto z mapy (M zmienia); bez GPS najblizsze miasto srodka ostatniej mapy
    MAP_Utils::GameTown towns[8];
    int         nTowns = 0, place = 0;
    bool        gpsBase = false;
    double      baseLat = 0, baseLon = 0;
    char        placeName[17] = "";
    int  placeCount();                                  // definicje przy toMenu()
    void placePick(double& la, double& lo, String& nm);

    struct Found {                                      // wyscigi uslyszane przy "Dolacz"
        uint16_t game;
        char     host[11];
        uint8_t  np, laps, state, ncp;
        int32_t  lat, lon;
        int16_t  cp[MAXCP][2];
        uint32_t ms;
    };
    Found       found[4];
    int         nFound = 0, fSel = 0;

    // ------------------------------------------------------------------ paczki radiowe

    struct __attribute__((packed)) PHdr { char m0, m1; uint8_t ver, type; uint16_t game; };
    struct __attribute__((packed)) PCar { uint8_t slot; int16_t x, y; uint8_t hdg, spd, lapcp; uint16_t fin; };
    struct __attribute__((packed)) PPl { uint8_t slot; char call[10]; };
    struct __attribute__((packed)) PLob {
        PHdr     h;
        int32_t  lat, lon;                              // srodek planszy [1e-6 st.]
        uint8_t  laps, ncp;
        int16_t  cp[MAXCP][2];
        uint8_t  state;                                 // 0 poczekalnia, 1 odliczanie
        uint16_t startIn;                               // ms do startu (odliczanie)
        uint8_t  np;
        PPl      pl[MAXP];
        char     place[16];                             // nazwa trasy (miasto)
    };
    struct __attribute__((packed)) PJoin { PHdr h; char call[10]; };
    struct __attribute__((packed)) PHost { PHdr h; int32_t tRace; uint8_t poll, n; PCar c[MAXP]; };   // poll 0xFE = koniec
    struct __attribute__((packed)) PCli { PHdr h; PCar c; };

    bool        rfOn = false;
    uint32_t    txN = 0, rxOk = 0, rxBad = 0, rxOther = 0;
    uint32_t    airMs[60];                              // us nadawania w kazdej sekundzie (okno 60 s)
    uint32_t    airSec = 0;

    // ------------------------------------------------------------------ pomocnicze

    inline float wrapPi(float a) {
        while (a > PI) a -= TWO_PI;
        while (a < -PI) a += TWO_PI;
        return a;
    }

    inline float angDiff(float a, float b) { return wrapPi(a - b); }

    Adafruit_GFX& g() { return TFTCANVAS_Utils::gfx(); }

    void txt(int x, int y, const String& s, uint16_t col) {    // mala czcionka 6x8, y = gora
        TFTCANVAS_Utils::fontSmall();
        g().setTextColor(col);
        g().setCursor(x, y);
        g().print(s);
    }

    void txtN(int x, int baseline, const String& s, uint16_t col) {   // FreeMonoBold9pt, y = linia bazowa
        TFTCANVAS_Utils::fontNormal();
        g().setTextColor(col);
        g().setCursor(x, baseline);
        g().print(s);
    }

    void say(const String& s) {
        note = s;
        noteMs = millis();
    }

    String myCall() {
        String c = currentBeacon ? currentBeacon->callsign : String("GRACZ");
        c.trim();
        if (!c.length()) c = "GRACZ";
        return c.substring(0, 10);
    }

    String tstr(uint32_t ms) {                          // m:ss.d
        char b[16];
        snprintf(b, sizeof(b), "%lu:%02lu.%lu", (unsigned long)(ms / 60000), (unsigned long)(ms / 1000 % 60),
                 (unsigned long)(ms / 100 % 10));
        return String(b);
    }

    uint32_t raceMs() { return (st == ST_RACE || st == ST_RESULT) && millis() > raceT0 ? millis() - raceT0 : 0; }

    // ------------------------------------------------------------------ dzwiek: silnik, opony, zderzenia, sygnaly
    // 20.11 (uzytkownik: "dodaj silnik"): zadanie w tle (rdzen 0) liczy probki 16 kHz i pisze na glosnik I2S (bufory DMA
    // wygladzaja przerwy petli). Petla glowna podaje tylko obroty, gaz, poslizg i zdarzenia.
    const float     SND_VOL[4] = {0.0f, 0.35f, 0.65f, 1.0f};
    volatile bool   sndRun = false, sndDone = true;
    volatile float  sndHz = 0, sndThr = 0, sndSkid = 0, sndThudAmp = 0;
    volatile uint32_t sndThud = 0, sndBeepSeq = 0;
    volatile uint16_t sndBeepHz = 0, sndBeepMs = 0;
    volatile uint8_t sndVol = 2;                        // V w menu: 0 wyl., 1-3
    bool            sndOn = false;

    void sndTask(void*) {
        static int16_t buf[2 * 256];
        float ph = 0, sub = 0, lp = 0, th = 0, thudEnv = 0, beepPh = 0, beepInc = 0, hz = 0, thr = 0, skid = 0;
        float bx1 = 0, bx2 = 0, by1 = 0, by2 = 0;      // pasmowy 1,8 kHz (pisk opon)
        uint32_t rnd = 0x1234567u, lastThud = sndThud, lastBeep = sndBeepSeq, beepLeft = 0;
        while (sndRun) {
            if (sndThud != lastThud) {
                lastThud = sndThud;
                thudEnv = sndThudAmp;
            }
            if (sndBeepSeq != lastBeep) {
                lastBeep = sndBeepSeq;
                beepLeft = (uint32_t)sndBeepMs * 16;
                beepInc = sndBeepHz / 16000.0f;
            }
            const float vol = SND_VOL[sndVol & 3];
            for (int i = 0; i < 256; i++) {
                hz += (sndHz - hz) * 0.002f;            // obroty plynnie (bez skokow przy zmianie biegu w polowie probki)
                thr += (sndThr - thr) * 0.003f;
                skid += (sndSkid - skid) * 0.004f;
                rnd = rnd * 1664525u + 1013904223u;
                const float wn = (float)(int32_t)rnd / 2147483648.0f;      // szum -1..1
                float out = 0.0f;
                if (hz > 1.0f) {                        // silnik: pila + subharmoniczna + szum zaplonu
                    ph += hz / 16000.0f;
                    if (ph >= 1.0f) ph -= 1.0f;
                    sub += hz / 32000.0f;
                    if (sub >= 1.0f) sub -= 1.0f;
                    const float e = 0.55f * (2.0f * ph - 1.0f) + 0.30f * (sub < 0.5f ? 1.0f : -1.0f) +
                                    (0.10f + 0.25f * thr) * wn * (ph < 0.3f ? 1.0f : 0.3f);
                    lp += (0.10f + 0.25f * thr) * (e - lp);                     // jasniej przy gazie
                    out += lp * (0.30f + 0.50f * thr);
                }
                if (skid > 0.01f) {                     // pisk: szum przez pasmowy 1,8 kHz (Q 4)
                    const float y = 0.0751f * wn - 0.0751f * bx2 + 1.4066f * by1 - 0.8498f * by2;
                    bx2 = bx1;
                    bx1 = wn;
                    by2 = by1;
                    by1 = y;
                    out += skid * 1.6f * y;
                }
                if (thudEnv > 0.002f) {                 // zderzenie: niski szum z zanikiem ~0,1 s
                    th += 0.06f * (wn - th);
                    out += thudEnv * 2.2f * th;
                    thudEnv *= 0.9993f;
                }
                if (beepLeft) {                         // sygnaly (odliczanie, punkty, meta)
                    beepPh += beepInc;
                    if (beepPh >= 1.0f) beepPh -= 1.0f;
                    out += 0.45f * sinf(6.2831853f * beepPh);
                    beepLeft--;
                }
                int v = (int)(out * vol * 20000.0f);
                if (v > 32000) v = 32000;
                if (v < -32000) v = -32000;
                buf[2 * i] = buf[2 * i + 1] = (int16_t)v;
            }
            size_t w = 0;
            i2s_write(SPK_I2S_PORT, buf, sizeof(buf), &w, portMAX_DELAY);
        }
        i2s_zero_dma_buffer(SPK_I2S_PORT);
        sndDone = true;
        vTaskDelete(nullptr);
    }

    bool sndStart() {
        #ifdef QUIET_SOUNDS
            return false;                               // wersja nocna: cisza
        #endif
        if (sndOn) return true;
        NOTIFICATION_Utils::speakerWaitFree(600);
        i2s_config_t c = {};
        c.mode                  = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX);
        c.sample_rate           = 16000;
        c.bits_per_sample       = I2S_BITS_PER_SAMPLE_16BIT;
        c.channel_format        = I2S_CHANNEL_FMT_RIGHT_LEFT;
        c.communication_format  = I2S_COMM_FORMAT_STAND_I2S;
        c.intr_alloc_flags      = 0;
        c.dma_buf_count         = 8;
        c.dma_buf_len           = 256;
        c.use_apll              = false;
        c.tx_desc_auto_clear    = true;
        if (i2s_driver_install(SPK_I2S_PORT, &c, 0, nullptr) != ESP_OK) return false;
        i2s_pin_config_t p = {};
        p.mck_io_num    = I2S_PIN_NO_CHANGE;
        p.bck_io_num    = DAC_I2S_BCK;
        p.ws_io_num     = DAC_I2S_WS;
        p.data_out_num  = DAC_I2S_DOUT;
        p.data_in_num   = I2S_PIN_NO_CHANGE;
        if (i2s_set_pin(SPK_I2S_PORT, &p) != ESP_OK) {
            i2s_driver_uninstall(SPK_I2S_PORT);
            return false;
        }
        sndRun = true;
        sndDone = false;
        if (xTaskCreatePinnedToCore(sndTask, "gra_dzw", 4096, nullptr, 2, nullptr, 0) != pdPASS) {
            sndRun = false;
            sndDone = true;
            i2s_driver_uninstall(SPK_I2S_PORT);
            return false;
        }
        sndOn = true;
        return true;
    }

    void sndStop() {
        if (!sndOn) return;
        sndRun = false;
        const uint32_t t0 = millis();
        while (!sndDone && millis() - t0 < 300) delay(2);
        i2s_driver_uninstall(SPK_I2S_PORT);
        sndOn = false;
    }

    void beep(int hz, int ms) {
        if (sndOn) {                                    // przez zadanie dzwieku (glosnik zajety przez gre)
            sndBeepHz = (uint16_t)hz;
            sndBeepMs = (uint16_t)ms;
            sndBeepSeq = sndBeepSeq + 1;
        } else {
            NOTIFICATION_Utils::playTone(hz, (uint8_t)(ms > 250 ? 250 : ms));
        }
    }

    void thud(float amp) {                              // huk zderzenia (0..1)
        sndThudAmp = amp > 1.0f ? 1.0f : amp;
        sndThud = sndThud + 1;
    }

    // ------------------------------------------------------------------ teren

    uint16_t sGrass, sAsph, sMain, sDirt, sWater;

    void colInit() {
        sGrass = sw16(C_GRASS);
        sAsph  = sw16(C_ASPH);
        sMain  = sw16(C_MAIN);
        sDirt  = sw16(C_DIRT);
        sWater = sw16(C_WATER);
    }

    int terrain(int x, int y) {                         // 0 droga, 1 polna, 2 trawa, 3 woda, 4 poza plansza
        if (!big || x < 0 || y < 0 || x >= BW || y >= BH) return 4;
        const uint16_t v = big[(size_t)y * BW + x];
        if (v == sAsph || v == sMain || v == 0xFFFF || v == 0x0000) return 0;     // biale/czarne = linia startu
        if (v == sDirt) return 1;
        if (v == sWater) return 3;
        return 2;
    }

    // ------------------------------------------------------------------ plansza i punkty kontrolne

    void fillGrass() {
        for (size_t i = 0, n = (size_t)BW * BH; i < n; i++) big[i] = sGrass;
    }

    void roadDot(int cx, int cy, int r, uint16_t col) {             // kolko jezdni (tor zastepczy)
        for (int y = -r; y <= r; y++)
            for (int x = -r; x <= r; x++)
                if (x * x + y * y <= r * r && cx + x >= 0 && cy + y >= 0 && cx + x < BW && cy + y < BH)
                    big[(size_t)(cy + y) * BW + cx + x] = col;
    }

    void ovalTrack() {                                  // brak drog z mapy: owalny tor wokol srodka
        for (int i = 0; i < 720; i++) {
            const float a = i * TWO_PI / 720.0f;
            roadDot(BW / 2 + (int)(340.0f * cosf(a)), BH / 2 + (int)(230.0f * sinf(a)), 11, sAsph);
        }
    }

    float roadShare() {                                 // udzial drogi w srodku planszy (700 x 700, co 4 px)
        int n = 0, r = 0;
        for (int y = BH / 2 - 350; y < BH / 2 + 350; y += 4)
            for (int x = BW / 2 - 350; x < BW / 2 + 350; x += 4) {
                n++;
                if (terrain(x, y) == 0) r++;
            }
        return n ? (float)r / n : 0.0f;
    }

    bool nearestRoad(int& x, int& y, int maxR) {        // najblizszy piksel drogi (spirala kwadratow)
        if (terrain(x, y) == 0) return true;
        for (int r = 2; r <= maxR; r += 2)
            for (int k = -r; k <= r; k += 2) {
                const int px[4] = {x + k, x + k, x - r, x + r}, py[4] = {y - r, y + r, y + k, y + k};
                for (int j = 0; j < 4; j++)
                    if (terrain(px[j], py[j]) == 0) {
                        x = px[j];
                        y = py[j];
                        return true;
                    }
            }
        return false;
    }

    void makeCheckpoints() {                            // zakladajacy: punkty na drogach wokol srodka, w kolko
        ncp = 6;
        const float base = (esp_random() % 628) / 100.0f;
        for (int k = 0; k < ncp; k++) {
            const float a = base + k * TWO_PI / ncp + ((int)(esp_random() % 40) - 20) / 100.0f;
            const float r = 300.0f + (esp_random() % 80);
            int x = BW / 2 + (int)(r * cosf(a)), y = BH / 2 + (int)(r * sinf(a));
            if (!fromMap) {                             // owal: punkt wprost na torze
                x = BW / 2 + (int)(340.0f * cosf(a));
                y = BH / 2 + (int)(230.0f * sinf(a));
            }
            nearestRoad(x, y, 250);
            cpX[k] = (int16_t)constrain(x, 40, BW - 40);
            cpY[k] = (int16_t)constrain(y, 40, BH - 40);
        }
    }

    void startLine() {                                  // szachownica w punkcie 0, w poprzek kierunku do punktu 1
        const float a = atan2f(cpY[1] - cpY[0], cpX[1] - cpX[0]) + HALF_PI;
        for (int i = -5; i <= 5; i++)
            for (int j = 0; j < 2; j++) {
                const uint16_t col = ((i + j) & 1) ? 0xFFFF : 0x0000;
                const int cx = cpX[0] + (int)(i * 4 * cosf(a) + (j * 4 - 2) * cosf(a - HALF_PI));
                const int cy = cpY[0] + (int)(i * 4 * sinf(a) + (j * 4 - 2) * sinf(a - HALF_PI));
                for (int y = -2; y < 2; y++)
                    for (int x = -2; x < 2; x++)
                        if (cx + x >= 0 && cy + y >= 0 && cx + x < BW && cy + y < BH && terrain(cx + x, cy + y) == 0)
                            big[(size_t)(cy + y) * BW + cx + x] = col;
            }
    }

    void loadingScreen(const String& s) {
        TFTCANVAS_Utils::clear();
        txtN(10, 110, s, 0xFFFF);
        txt(10, 130, "plansza 2 x 2 km z drog mapy trackera", 0x8410);
        TFTCANVAS_Utils::push();
    }

    bool buildTrack(bool host) {                        // plansza dla tLat/tLon (zakladajacy: tez punkty kontrolne)
        if (!big) return false;
        loadingScreen("Rysuje plansze...");
        const uint32_t t0 = millis();
        fillGrass();
        fromMap = MAP_Utils::renderForGame(big, BW, BH, tLat, tLon, MPP, WCLS, CCLS);
        const float share = roadShare();
        if (!fromMap || share < 0.01f) {                // bez mapy albo prawie bez drog: owal
            fillGrass();
            ovalTrack();
            fromMap = false;
        }
        if (host) makeCheckpoints();
        startLine();
        trackOk = true;
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "GRA", "plansza %.5f %.5f %s, drogi %.1f%%, %u ms", tLat, tLon,
                   fromMap ? "z mapy" : "owal (brak drog)", share * 100.0f, (unsigned)(millis() - t0));
        return true;
    }

    void gridCars() {                                   // ustawienie na starcie: za punktem 0, przodem do punktu 1
        const float a = atan2f(cpY[1] - cpY[0], cpX[1] - cpX[0]);
        for (int i = 0; i < MAXP; i++) {
            Car& c = car[i];
            const float back = 26.0f + 18.0f * (i / 2), side = (i & 1) ? 8.0f : -8.0f;
            c.x = cpX[0] - back * cosf(a) + side * cosf(a + HALF_PI);
            c.y = cpY[0] - back * sinf(a) + side * sinf(a + HALF_PI);
            c.h = c.m = a;
            c.spd = 0;
            c.lap = 0;
            c.cpn = 1;
            c.last = 0;
            c.fin = 0;
            c.dx = c.x;
            c.dy = c.y;
            c.lvl = 4;
        }
        lvl = 4;
        steerDir = 0;
        steerUntil = hbUntil = 0;
    }

    // ------------------------------------------------------------------ radio

    void airRoll() {
        const uint32_t s = millis() / 1000;
        if (s - airSec > 60) {
            memset(airMs, 0, sizeof(airMs));
            airSec = s;
        }
        while (airSec < s) {
            airSec++;
            airMs[airSec % 60] = 0;
        }
    }

    float airPct() {                                    // % czasu nadawania w ostatnich 60 s
        airRoll();
        uint32_t sum = 0;
        for (int i = 0; i < 60; i++) sum += airMs[i];
        return sum / 600000.0f;
    }

    bool rfStart() {
        if (rfOn) return true;
        const int16_t s = radio.beginFSK(RF_MHZ, RF_KBPS, RF_DEV, RF_BW, RF_DBM, 32, RADIO_TCXO_VOLTAGE);
        if (s != RADIOLIB_ERR_NONE) {
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_ERROR, "GRA", "radio GFSK blad %d", (int)s);
            LoRa_Utils::setup();
            return false;
        }
        radio.setDio2AsRfSwitch(true);
        radio.setRxBoostedGainMode(true);
        uint8_t sync[4] = {0x57, 0x59, 0x53, 0x43};     // "WYSC"
        radio.setSyncWord(sync, 4);
        radio.setCRC(2);
        radio.setDataShaping(RADIOLIB_SHAPING_0_5);
        radio.setWhitening(true);
        radio.startReceive();
        rfOn = true;
        memset(airMs, 0, sizeof(airMs));
        airSec = millis() / 1000;
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "GRA", "radio GFSK %.3f MHz %d dBm (LoRa APRS wstrzymany)",
                   RF_MHZ, (int)RF_DBM);
        return true;
    }

    void rfStop() {
        if (!rfOn) return;
        radio.standby();
        rfOn = false;
    }

    void rfSend(const void* p, size_t n) {
        if (!rfOn) return;
        radio.transmit((const uint8_t*)p, n);
        const uint32_t us = (uint32_t)((32 + 32 + 8 + 8 * n + 16) * 1000000.0f / (RF_KBPS * 1000.0f));   // czas w eterze
        airRoll();
        airMs[airSec % 60] += us;
        txN++;
        radio.startReceive();
    }

    int rfRecv(uint8_t* buf, int cap) {
        if (!rfOn || digitalRead(RADIO_DIO1_PIN) != HIGH) return 0;
        const uint32_t irq = radio.getIrqFlags();
        if (!(irq & RADIOLIB_SX126X_IRQ_RX_DONE)) {
            radio.clearIrqStatus(RADIOLIB_SX126X_IRQ_ALL);
            return 0;
        }
        size_t n = radio.getPacketLength();
        if (n > (size_t)cap) n = cap;
        const int16_t s = radio.readData(buf, n);
        radio.startReceive();
        if (s != RADIOLIB_ERR_NONE || n < sizeof(PHdr)) {
            rxBad++;
            return 0;
        }
        rxOk++;
        return (int)n;
    }

    void hdrFill(PHdr& h, char type) {
        h.m0 = 'W';
        h.m1 = 'Y';
        h.ver = VER;
        h.type = (uint8_t)type;
        h.game = gameId;
    }

    void carPack(PCar& p, const Car& c, int slot) {
        p.slot = (uint8_t)slot;
        p.x = (int16_t)lroundf(c.x);
        p.y = (int16_t)lroundf(c.y);
        float a = c.h;
        while (a < 0) a += TWO_PI;
        while (a >= TWO_PI) a -= TWO_PI;
        p.hdg = (uint8_t)(a * 256.0f / TWO_PI);
        p.spd = (uint8_t)constrain((int)c.spd, 0, 255);
        p.lapcp = (uint8_t)((c.lap << 4) | (c.cpn & 15));
        p.fin = c.fin ? (uint16_t)constrain((int)(c.fin / 100), 1, 65535) : 0;
    }

    void carTake(const PCar& p) {                       // stan cudzego auta z paczki
        if (p.slot >= MAXP || p.slot == me) return;
        Car& c = car[p.slot];
        const bool first = !c.rxMs;
        c.used = true;
        c.x = p.x;
        c.y = p.y;
        c.h = c.m = p.hdg * TWO_PI / 256.0f;
        c.spd = p.spd;
        c.lap = p.lapcp >> 4;
        c.cpn = p.lapcp & 15;
        if (p.fin && !c.fin) c.fin = (uint32_t)p.fin * 100;
        c.rxMs = millis();
        if (first) {
            c.dx = c.x;
            c.dy = c.y;
        }
    }

    int players() {
        int n = 0;
        for (int i = 0; i < MAXP; i++) if (car[i].used) n++;
        return n;
    }

    void sendLobby(uint8_t state) {
        PLob p;
        memset(&p, 0, sizeof(p));
        hdrFill(p.h, 'L');
        p.lat = (int32_t)lround(tLat * 1e6);
        p.lon = (int32_t)lround(tLon * 1e6);
        p.laps = laps;
        p.ncp = ncp;
        for (int k = 0; k < MAXCP; k++) {
            p.cp[k][0] = cpX[k];
            p.cp[k][1] = cpY[k];
        }
        p.state = state;
        p.startIn = state ? (uint16_t)(startAt > millis() ? startAt - millis() : 0) : 0;
        memcpy(p.place, placeName, sizeof(p.place));
        for (int i = 0; i < MAXP; i++)
            if (car[i].used) {
                p.pl[p.np].slot = (uint8_t)i;
                memcpy(p.pl[p.np].call, car[i].call, 10);
                p.np++;
            }
        rfSend(&p, sizeof(p));
    }

    void sendJoin() {
        PJoin p;
        memset(&p, 0, sizeof(p));
        hdrFill(p.h, 'J');
        p.h.game = gameId;
        const String c = myCall();
        memcpy(p.call, c.c_str(), c.length() < 10 ? c.length() : 10);
        rfSend(&p, sizeof(p));
    }

    void sendHost(uint8_t poll) {
        PHost p;
        memset(&p, 0, sizeof(p));
        hdrFill(p.h, 'H');
        p.tRace = (int32_t)(millis() - raceT0);
        p.poll = poll;
        for (int i = 0; i < MAXP; i++)
            if (car[i].used) carPack(p.c[p.n++], car[i], i);
        rfSend(&p, sizeof(PHdr) + 6 + p.n * sizeof(PCar));
    }

    void sendCli() {
        PCli p;
        hdrFill(p.h, 'C');
        carPack(p.c, car[me], me);
        rfSend(&p, sizeof(p));
    }

    // ------------------------------------------------------------------ wyscig: ruch, punkty, kolejnosc

    void stepCar(Car& c, float dt, uint8_t level, bool hb = false) {
        const int t = terrain((int)c.x, (int)c.y);
        const float target = (c.fin || hb ? 0.0f : LVL[level]) * VMAX * VF[t];
        if (c.spd < target) c.spd = fminf(target, c.spd + ACC * dt);
        else c.spd = fmaxf(target, c.spd - (level == 0 || c.fin ? BRK : (hb ? 200.0f : COAST)) * dt);
        const float grip = hb ? 1.2f : GRIP[t];                     // reczny: tyl puszcza - poslizg
        c.m += angDiff(c.h, c.m) * fminf(1.0f, grip * dt);          // poslizg: ruch goni kierunek auta
        float nx = c.x + cosf(c.m) * c.spd * dt, ny = c.y + sinf(c.m) * c.spd * dt;
        if (nx < 8 || ny < 8 || nx > BW - 8 || ny > BH - 8) {        // brzeg planszy
            nx = constrain(nx, 8.0f, (float)(BW - 8));
            ny = constrain(ny, 8.0f, (float)(BH - 8));
            c.spd *= 0.3f;
        }
        c.x = nx;
        c.y = ny;
    }

    void autoSteer(Car& c, float dt) {                  // bot / autopilot: kierunek blisko celu, ale po drodze
        const float tgt = atan2f(cpY[c.cpn] - c.y, cpX[c.cpn] - c.x);
        const float dist = hypotf(cpY[c.cpn] - c.y, cpX[c.cpn] - c.x);
        float best = c.h, bestScore = -1e9f;
        for (int k = -4; k <= 4 && dist > 120.0f; k++) {
            const float a = c.h + k * 0.2618f;          // co 15 st.
            int run = 0;
            for (int s = 6; s <= 72; s += 6) {
                if (terrain((int)(c.x + cosf(a) * s), (int)(c.y + sinf(a) * s)) > 1) break;
                run = s;
            }
            const float score = run - fabsf(angDiff(tgt, a)) * 38.0f;
            if (score > bestScore) {
                bestScore = score;
                best = a;
            }
        }
        if (dist <= 120.0f) best = tgt;                 // ostatnie 120 px: prosto na punkt
        const float d = angDiff(best, c.h);
        c.h = wrapPi(c.h + constrain(d, -3.2f * dt, 3.2f * dt));
        c.lvl = fabsf(angDiff(tgt, c.h)) > 1.2f ? 3 : 4;
    }

    // 20.11 (uzytkownik: "auta niech sie zderzaja"): auta jak krazki (srednica 13 px). Kazdy T-Deck liczy zderzenia SWOJEGO
    // auta (i botow) z pozycja cudzego z radia - drugi T-Deck robi to samo ze swojej strony, wiec odbijaja sie oba.
    // Rozsuniecie o nakladanie, odbicie wzdluz normalnej (rowne masy, sprezystosc 0,4), strata 15 % predkosci;
    // kierunek ruchu zmienia sie, kierunek auta nie - auto chwile sunie bokiem, az przyczepnosc je wyprostuje.
    const float CAR_R = 6.5f;

    void collide() {
        for (int i = 0; i < MAXP; i++)
            for (int j = i + 1; j < MAXP; j++) {
                Car& A = car[i];
                Car& B = car[j];
                if (!A.used || !B.used || A.fin || B.fin) continue;
                const bool la = i == me || A.bot, lb = j == me || B.bot;    // liczone tutaj
                if (!la && !lb) continue;
                const float ax = la ? A.x : A.dx, ay = la ? A.y : A.dy, bx = lb ? B.x : B.dx, by = lb ? B.y : B.dy;
                const float dx = ax - bx, dy = ay - by, d2 = dx * dx + dy * dy, D = 2.0f * CAR_R;
                if (d2 >= D * D || d2 < 1e-4f) continue;
                const float d = sqrtf(d2), nx = dx / d, ny = dy / d, over = D - d;
                if (la && lb) {
                    A.x += nx * over * 0.5f;
                    A.y += ny * over * 0.5f;
                    B.x -= nx * over * 0.5f;
                    B.y -= ny * over * 0.5f;
                } else if (la) {
                    A.x += nx * over;
                    A.y += ny * over;
                } else {
                    B.x -= nx * over;
                    B.y -= ny * over;
                }
                float avx = cosf(A.m) * A.spd, avy = sinf(A.m) * A.spd, bvx = cosf(B.m) * B.spd, bvy = sinf(B.m) * B.spd;
                const float vn = (avx - bvx) * nx + (avy - bvy) * ny;
                if (vn >= 0.0f) continue;               // juz sie oddalaja
                const float jimp = -1.4f * vn * 0.5f;
                if (la) {
                    avx += jimp * nx;
                    avy += jimp * ny;
                    A.spd = 0.85f * sqrtf(avx * avx + avy * avy);
                    A.m = atan2f(avy, avx);
                }
                if (lb) {
                    bvx -= jimp * nx;
                    bvy -= jimp * ny;
                    B.spd = 0.85f * sqrtf(bvx * bvx + bvy * bvy);
                    B.m = atan2f(bvy, bvx);
                }
                if ((i == me || j == me) && -vn > 10.0f) thud(-vn / 90.0f);
            }
    }

    void checkCp(int i) {
        Car& c = car[i];
        if (c.fin || c.cpn >= ncp) return;
        const float dx = c.x - cpX[c.cpn], dy = c.y - cpY[c.cpn];
        if (dx * dx + dy * dy > (float)(CP_R * CP_R)) return;
        const bool mine = i == me;
        c.last = c.cpn;
        if (c.cpn == 0) {
            c.lap++;
            if (c.lap >= laps) {
                c.fin = raceMs() ? raceMs() : 1;
                if (!firstFinMs) firstFinMs = millis();
                if (mine) {
                    beep(1568, 120);
                    say("META! " + tstr(c.fin));
                }
            } else if (mine) {
                beep(1320, 90);
                say("Okrazenie " + String(c.lap + 1) + "/" + String(laps));
            }
        } else if (mine) {
            beep(1046, 40);
        }
        c.cpn = (uint8_t)((c.cpn + 1) % ncp);
    }

    int progress(const Car& c) { return c.lap * ncp + (c.cpn + ncp - 1) % ncp; }

    float distNext(const Car& c) {
        const float dx = c.x - cpX[c.cpn % ncp], dy = c.y - cpY[c.cpn % ncp];
        return sqrtf(dx * dx + dy * dy);
    }

    bool ahead(int a, int b) {                          // auto a przed b
        const Car& A = car[a];
        const Car& B = car[b];
        if (A.fin || B.fin) {
            if (A.fin && B.fin) return A.fin < B.fin;
            return A.fin != 0;
        }
        if (progress(A) != progress(B)) return progress(A) > progress(B);
        return distNext(A) < distNext(B);
    }

    int order(int* o) {                                 // kolejnosc aut (indeksy), zwraca liczbe aut
        int n = 0;
        for (int i = 0; i < MAXP; i++) if (car[i].used) o[n++] = i;
        for (int a = 0; a < n; a++)
            for (int b = a + 1; b < n; b++)
                if (ahead(o[b], o[a])) {
                    const int t = o[a];
                    o[a] = o[b];
                    o[b] = t;
                }
        return n;
    }

    void resetToCp() {                                  // R: na ostatni zaliczony punkt, przodem do nastepnego
        Car& c = car[me];
        c.x = cpX[c.last];
        c.y = cpY[c.last];
        c.h = c.m = atan2f(cpY[c.cpn] - c.y, cpX[c.cpn] - c.x);
        c.spd = 0;
        say("Na punkt " + String(c.last));
    }

    // ------------------------------------------------------------------ ekran

    void drawCar(float sx, float sy, float h, uint16_t col, bool mine) {
        const float c = cosf(h), s = sinf(h);
        int16_t X[4], Y[4];
        const float FX[4] = {8, 8, -8, -8}, FY[4] = {-4.5f, 4.5f, 4.5f, -4.5f};
        for (int k = 0; k < 4; k++) {
            X[k] = (int16_t)lroundf(sx + FX[k] * c - FY[k] * s);
            Y[k] = (int16_t)lroundf(sy + FX[k] * s + FY[k] * c);
        }
        g().fillTriangle(X[0], Y[0], X[1], Y[1], X[2], Y[2], col);
        g().fillTriangle(X[0], Y[0], X[2], Y[2], X[3], Y[3], col);
        const int16_t wx0 = (int16_t)lroundf(sx + 4 * c + 3.5f * s), wy0 = (int16_t)lroundf(sy + 4 * s - 3.5f * c);
        const int16_t wx1 = (int16_t)lroundf(sx + 4 * c - 3.5f * s), wy1 = (int16_t)lroundf(sy + 4 * s + 3.5f * c);
        g().drawLine(wx0, wy0, wx1, wy1, 0x0000);       // szyba z przodu
        if (mine)
            for (int k = 0; k < 4; k++) g().drawLine(X[k], Y[k], X[(k + 1) & 3], Y[(k + 1) & 3], 0xFFFF);
    }

    void edgeArrow(int sx, int sy) {                    // punkt poza ekranem: zolta strzalka przy krawedzi
        const float cx = VW / 2.0f, cy = HUD + VH / 2.0f;
        const float a = atan2f(sy - cy, sx - cx);
        const float ex = cx + cosf(a) * (VW / 2.0f - 12), ey = cy + sinf(a) * (VH / 2.0f - 12);
        const int16_t x0 = (int16_t)(ex + cosf(a) * 9), y0 = (int16_t)(ey + sinf(a) * 9);
        const int16_t x1 = (int16_t)(ex + cosf(a + 2.5f) * 8), y1 = (int16_t)(ey + sinf(a + 2.5f) * 8);
        const int16_t x2 = (int16_t)(ex + cosf(a - 2.5f) * 8), y2 = (int16_t)(ey + sinf(a - 2.5f) * 8);
        g().fillTriangle(x0, y0, x1, y1, x2, y2, 0xFFE0);
    }

    void drawRace() {
        uint16_t* fb = TFTCANVAS_Utils::frame();
        if (!fb || !big) return;
        const Car& my = car[me];
        int cx = (int)my.x - VW / 2, cy = (int)my.y - VH / 2;
        cx = constrain(cx, 0, BW - VW);
        cy = constrain(cy, 0, BH - VH);
        for (int r = 0; r < VH; r++) memcpy(fb + (HUD + r) * 320, big + (size_t)(cy + r) * BW + cx, VW * 2);
        for (int k = 0; k < ncp; k++) {                 // punkty kontrolne
            const int sx = cpX[k] - cx, sy = cpY[k] - cy + HUD;
            const bool next = k == my.cpn && !my.fin;
            if (sx > -CP_R && sx < VW + CP_R && sy > HUD - CP_R && sy < 240 + CP_R) {
                const uint16_t col = next ? 0xFFE0 : (k == 0 ? 0xFFFF : 0x8410);
                g().drawCircle(sx, sy, CP_R, col);
                if (next) g().drawCircle(sx, sy, CP_R - 1, col);
                txt(sx - 2, sy - 3, String(k), col);
            } else if (next) {
                edgeArrow(sx, sy);
            }
        }
        for (int pass = 0; pass < 2; pass++)            // najpierw cudze, na wierzchu moje
            for (int i = 0; i < MAXP; i++) {
                if (!car[i].used || (pass == 0) == (i == me)) continue;
                const Car& c = car[i];
                const float px = (i == me || c.bot) ? c.x : c.dx, py = (i == me || c.bot) ? c.y : c.dy;
                const float sx = px - cx, sy = py - cy + HUD;
                if (sx < -12 || sx > VW + 12 || sy < HUD - 12 || sy > 252) continue;
                drawCar(sx, sy, c.h, CAR_COL[i], i == me);
                if (i != me) {
                    String nm = String(c.call);
                    const int d = nm.indexOf('-');
                    txt((int)sx - 9, (int)sy - 16, (d > 0 ? nm.substring(d) : nm.substring(0, 6)), CAR_COL[i]);
                }
            }
        // pasek u gory: okrazenie, punkt, czas, miejsce, gaz
        g().fillRect(0, 0, 320, HUD, 0x0000);
        int o[MAXP];
        const int n = order(o);
        int pos = 1;
        for (int k = 0; k < n; k++) if (o[k] == me) pos = k + 1;
        String s = "OKR " + String(my.fin ? laps : my.lap + 1) + "/" + String(laps) + "  PKT " + String(my.cpn) + "/" +
                   String(ncp) + "  " + tstr(my.fin ? my.fin : raceMs()) + "  MIEJSCE " + String(pos) + "/" + String(n);
        txt(2, 3, s, 0xFFFF);
        for (int k = 0; k < 4; k++)
            g().fillRect(292 + k * 7, 3, 5, 8, k < lvl ? (lvl == 4 ? 0x07E0 : 0xFFE0) : 0x4208);
        if (st == ST_COUNT) {                           // odliczanie
            const int left = (int)(startAt > millis() ? (startAt - millis() + 999) / 1000 : 0);
            TFTCANVAS_Utils::fontHuge();
            g().setTextColor(0xFFE0);
            g().setCursor(144, 140);
            g().print(String(left));
        }
        if (note.length() && millis() - noteMs < 2500) {
            g().fillRect(0, 224, 320, 16, 0x0000);
            txt(4, 228, note, 0xFFE0);
        }
        if (rfOn && millis() - noteMs >= 2500) {        // stan lacza
            const uint32_t age = mode == M_CLIENT ? millis() - lastHostRx : 0;
            if (mode == M_CLIENT && age > 1500) txt(4, 228, "brak lacznosci z zakladajacym " + String(age / 1000) + " s", 0xF800);
        }
    }

    void drawMenu() {
        TFTCANVAS_Utils::clear();
        g().fillRect(0, 0, 320, 18, 0x0410);
        txtN(4, 14, "WYSCIGI", 0xFFFF);
        txt(110, 6, "radio ISM 434,300 MHz 10 mW", 0xFFFF);
        const char* items[3] = {"T  Trening (z 2 rywalami komputera)", "Z  Zaloz wyscig przez radio",
                                "D  Dolacz do wyscigu"};
        for (int i = 0; i < 3; i++) {
            const int y = 34 + i * 24;
            if (i == menuSel) g().fillRect(0, y - 4, 320, 20, 0x0410);
            txt(10, y + 2, items[i], 0xFFFF);
        }
        txt(10, 116, "Okrazenia: " + String(laps) + "   (K mniej, L wiecej)", 0xFFE0);
        double la, lo;
        String nm;
        placePick(la, lo, nm);
        const int pi = place - (gpsBase ? 1 : 0);
        txt(10, 132, "Trasa: " + nm + (pi >= 0 && pi < nTowns ? " (" + String(towns[pi].km, 0) + " km)" : String("")) +
            (placeCount() > 1 ? "   M = inna" : ""), 0xBDF7);
        txt(10, 100, String("Dzwiek: ") + (sndVol ? String(sndVol) + "/3" : String("wylaczony")) +
            (sndOn || !sndVol ? "   (V zmienia)" : "   (glosnik zajety)"), 0xFFE0);
        txt(10, 148, "A / D = skret w lewo / w prawo", 0x8410);
        txt(10, 160, "I = gaz, K = hamulec (5 stopni, auto trzyma)", 0x8410);
        txt(10, 172, "SPACJA = reczny (poslizg), R = na ostatni punkt", 0x8410);
        txt(10, 184, "Po trawie i polnych wolniej. Q = wyjscie.", 0x8410);
        g().fillRect(0, 216, 320, 24, 0x39E7);
        txt(4, 220, "W/S wybor  ENTER / kulka w prawo = dalej", 0xFFFF);
        txt(4, 230, "Q wyjscie (tracker LoRa APRS wraca)", 0xFFFF);
    }

    void drawLobby() {
        TFTCANVAS_Utils::clear();
        g().fillRect(0, 0, 320, 18, 0x0410);
        if (st == ST_HOST) {
            txtN(4, 14, mode == M_SOLO ? "TRENING" : "WYSCIG - POCZEKALNIA", 0xFFFF);
        } else if (st == ST_SEARCH) {
            txtN(4, 14, "SZUKAM WYSCIGOW...", 0xFFFF);
        } else {
            txtN(4, 14, "DOLACZAM...", 0xFFFF);
        }
        int y = 30;
        if (st == ST_SEARCH) {
            if (!nFound) txt(10, y, "Nikt nie zaklada wyscigu (ISM 434,300 MHz).", 0x8410);
            for (int i = 0; i < nFound; i++) {
                if (i == fSel) g().fillRect(0, y - 3, 320, 14, 0x0410);
                txt(10, y, String(found[i].host) + "  graczy " + String(found[i].np) + "  okr " + String(found[i].laps) +
                    (found[i].state ? "  (juz startuje)" : ""), 0xFFFF);
                y += 16;
            }
            g().fillRect(0, 216, 320, 24, 0x39E7);
            txt(4, 220, "W/S wybor  ENTER dolacz", 0xFFFF);
            txt(4, 230, "Q wstecz", 0xFFFF);
            return;
        }
        txt(10, y, (fromMap ? "Trasa: " + String(placeName) : String("Tor zastepczy (brak drog w mapie)")) + ", okrazenia " +
            String(laps) + ", punkty " + String(ncp), 0xBDF7);
        y += 16;
        txt(10, y, "Gracze:", 0xFFE0);
        y += 12;
        for (int i = 0; i < MAXP; i++) {
            if (!car[i].used) continue;
            g().fillRect(10, y, 8, 8, CAR_COL[i]);
            txt(24, y, String(i + 1) + "  " + String(car[i].call) + (i == me ? "  (ty)" : (car[i].bot ? "  (komputer)" : "")),
                0xFFFF);
            y += 13;
        }
        g().fillRect(0, 216, 320, 24, 0x39E7);
        if (st == ST_HOST) {
            txt(4, 220, mode == M_SOLO ? "SPACJA start" : "SPACJA start (czekam na graczy D na innych T-Deckach)", 0xFFFF);
            txt(4, 230, "Q wstecz", 0xFFFF);
        } else {
            txt(4, 220, me > 0 ? "Jestes graczem " + String(me + 1) + ". Czekam na start." : String("Zglaszam sie..."), 0xFFFF);
            txt(4, 230, "Q wstecz", 0xFFFF);
        }
    }

    void drawResult() {
        TFTCANVAS_Utils::clear();
        g().fillRect(0, 0, 320, 18, 0x0410);
        txtN(4, 14, "WYNIKI", 0xFFFF);
        int o[MAXP];
        const int n = order(o);
        for (int k = 0; k < n; k++) {
            const Car& c = car[o[k]];
            const int y = 34 + k * 22;
            g().fillRect(10, y + 2, 10, 10, CAR_COL[o[k]]);
            txtN(28, y + 13, String(k + 1) + ". " + String(c.call), o[k] == me ? 0xFFE0 : 0xFFFF);
            txt(214, y + 4, c.fin ? tstr(c.fin) : "okr " + String(c.lap) + ", pkt " + String(progress(c) % ncp), 0xFFFF);
        }
        g().fillRect(0, 216, 320, 24, 0x39E7);
        txt(4, 220, mode == M_CLIENT ? "Czekam na nastepny wyscig zakladajacego" : "SPACJA nowy wyscig na tej samej trasie",
            0xFFFF);
        txt(4, 230, "Q wstecz", 0xFFFF);
    }

    void present() {                                    // bufor -> ekran
        static uint32_t fullMs = 0;
        if (millis() - fullMs > 5000) {                 // co 5 s pelny obraz ze stanem ST7789 od nowa
            fullMs = millis();
            TFTCANVAS_Utils::push();
            return;
        }
        displayNop();                                   // zbocze zegara po radiu "zjada" NOP
        TFTCANVAS_Utils::pushRegion(0, 0, 320, 240);
    }

    // ------------------------------------------------------------------ przejscia

    void loadPlaces() {                                 // moja pozycja GPS + miasta w poblizu (z mapy)
        gpsBase = MAP_Utils::gameCenter(baseLat, baseLon);
        nTowns = MAP_Utils::nearTowns(baseLat, baseLon, 30.0f, towns, 8);
        place = 0;
    }

    int placeCount() { return (gpsBase ? 1 : 0) + nTowns; }

    void placePick(double& la, double& lo, String& nm) {
        if (gpsBase && place == 0) {
            la = baseLat;
            lo = baseLon;
            nm = "moja pozycja";
            return;
        }
        const int i = place - (gpsBase ? 1 : 0);
        if (i >= 0 && i < nTowns) {
            la = towns[i].lat;
            lo = towns[i].lon;
            nm = towns[i].name;
            return;
        }
        la = baseLat;                                   // bez miast w mapie: srodek ostatniej mapy
        lo = baseLon;
        nm = "srodek mapy";
    }

    void toMenu() {
        rfStop();
        st = ST_MENU;
        mode = M_SOLO;
        for (int i = 0; i < MAXP; i++) car[i] = Car();
        me = 0;
        nFound = 0;
    }

    bool beginHost(bool solo) {
        mode = solo ? M_SOLO : M_HOST;
        String nm;
        placePick(tLat, tLon, nm);                      // trasa z menu (M zmienia)
        tLat = lround(tLat * 1e6) / 1e6;                // jak w paczce do graczy - ta sama plansza u wszystkich
        tLon = lround(tLon * 1e6) / 1e6;
        snprintf(placeName, sizeof(placeName), "%.16s", nm.c_str());
        for (int i = 0; i < MAXP; i++) car[i] = Car();
        me = 0;
        car[0].used = true;
        snprintf(car[0].call, 11, "%.10s", myCall().c_str());
        if (!buildTrack(true)) return false;
        if (solo) {
            const char* names[2] = {"KOMPUTER-1", "KOMPUTER-2"};
            for (int i = 1; i <= 2; i++) {
                car[i].used = true;
                car[i].bot = true;
                snprintf(car[i].call, 11, "%.10s", names[i - 1]);
            }
        } else {
            gameId = (uint16_t)(esp_random() | 1);
            if (!rfStart()) {
                say("Radio nie ruszylo");
                mode = M_SOLO;
                return false;
            }
        }
        gridCars();
        st = ST_HOST;
        lastLobMs = 0;
        return true;
    }

    void beginCountdown() {
        startAt = millis() + 4000;
        firstFinMs = 0;
        gridCars();
        st = ST_COUNT;
        beep(880, 120);
    }

    void beginSearch() {
        mode = M_CLIENT;
        nFound = 0;
        fSel = 0;
        for (int i = 0; i < MAXP; i++) car[i] = Car();
        me = 0;
        if (!rfStart()) {
            say("Radio nie ruszylo");
            toMenu();
            return;
        }
        st = ST_SEARCH;
    }

    void endRace() {                                    // zakladajacy: koniec dla wszystkich
        st = ST_RESULT;
        endMs = millis();
        beep(988, 150);
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "GRA", "koniec wyscigu, %d aut, nadawanie %.1f%%", players(),
                   airPct());
    }

    // ------------------------------------------------------------------ obsluga paczek

    void onPacket(const uint8_t* b, int n) {
        const PHdr* h = (const PHdr*)b;
        if (h->m0 != 'W' || h->m1 != 'Y' || h->ver != VER) {
            rxOther++;
            return;
        }
        const uint32_t now = millis();
        if (mode == M_HOST) {
            if (h->game != gameId) return;
            if (h->type == 'J' && n >= (int)sizeof(PJoin) && st == ST_HOST) {
                const PJoin* p = (const PJoin*)b;
                char call[11];
                memcpy(call, p->call, 10);
                call[10] = 0;
                for (int i = 0; i < MAXP; i++) if (car[i].used && !strncmp(car[i].call, call, 10)) return;   // juz jest
                for (int i = 1; i < MAXP; i++)
                    if (!car[i].used) {
                        car[i] = Car();
                        car[i].used = true;
                        snprintf(car[i].call, 11, "%.10s", call);
                        car[i].rxMs = now;
                        gridCars();
                        beep(1200, 60);
                        say(String(call) + " dolaczyl");
                        lastLobMs = 0;                  // od razu poczekalnia z nowym graczem
                        break;
                    }
            } else if (h->type == 'C' && n >= (int)sizeof(PCli) && (st == ST_RACE || st == ST_COUNT || st == ST_RESULT)) {
                const PCli* p = (const PCli*)b;
                if (p->c.slot < MAXP && car[p->c.slot].used) carTake(p->c);
            }
            return;
        }
        if (mode != M_CLIENT) return;
        if (h->type == 'L' && n >= (int)sizeof(PLob)) {
            const PLob* p = (const PLob*)b;
            if (st == ST_SEARCH) {                      // lista wyscigow
                int k = 0;
                while (k < nFound && found[k].game != h->game) k++;
                if (k == nFound) {
                    if (nFound >= 4) return;
                    nFound++;
                }
                Found& f = found[k];
                f.game = h->game;
                memcpy(f.host, p->pl[0].call, 10);
                f.host[10] = 0;
                f.np = p->np;
                f.laps = p->laps;
                f.state = p->state;
                f.ncp = p->ncp;
                f.lat = p->lat;
                f.lon = p->lon;
                memcpy(f.cp, p->cp, sizeof(f.cp));
                f.ms = now;
                return;
            }
            if (h->game != gameId || (st != ST_JOINED && st != ST_RESULT)) return;
            lastHostRx = now;
            const String mine = myCall();
            int slot = -1;
            for (int i = 0; i < p->np && i < MAXP; i++) {
                char call[11];
                memcpy(call, p->pl[i].call, 10);
                call[10] = 0;
                const int s = p->pl[i].slot;
                if (s >= MAXP) continue;
                car[s].used = true;
                snprintf(car[s].call, 11, "%.10s", call);
                if (!strncmp(call, mine.c_str(), 10)) slot = s;
            }
            memcpy(placeName, p->place, 16);
            placeName[16] = 0;
            if (slot > 0 && me != slot) {
                me = slot;
                laps = p->laps;
                ncp = p->ncp > MAXCP ? MAXCP : p->ncp;
                for (int k = 0; k < MAXCP; k++) {
                    cpX[k] = p->cp[k][0];
                    cpY[k] = p->cp[k][1];
                }
                const double la = p->lat * 1e-6, lo = p->lon * 1e-6;
                if (!trackOk || fabs(la - tLat) > 1e-6 || fabs(lo - tLon) > 1e-6) {
                    tLat = la;
                    tLon = lo;
                    buildTrack(false);
                    radio.startReceive();
                }
                gridCars();
                beep(1200, 60);
            }
            if (p->state == 1 && me > 0 && trackOk) {   // odliczanie
                startAt = now + p->startIn - 8;
                firstFinMs = 0;
                gridCars();
                st = ST_COUNT;
            }
        } else if (h->type == 'H' && h->game == gameId && n >= (int)(sizeof(PHdr) + 6)) {
            const PHost* p = (const PHost*)b;
            lastHostRx = now;
            const int cnt = p->n > MAXP ? MAXP : p->n;
            if (n < (int)(sizeof(PHdr) + 6 + cnt * sizeof(PCar))) return;
            for (int k = 0; k < cnt; k++) carTake(p->c[k]);
            if (st == ST_COUNT || st == ST_RACE) {      // zegar wyscigu od zakladajacego
                const uint32_t t0 = now - (uint32_t)p->tRace - 4;
                if (st == ST_COUNT && p->tRace >= 0) st = ST_RACE;
                if (st == ST_RACE) raceT0 = (raceT0 == 0 || (int32_t)(t0 - raceT0) > 40 || (int32_t)(raceT0 - t0) > 40)
                                            ? t0 : raceT0;
            }
            if (p->poll == me && me > 0 && (st == ST_RACE || st == ST_COUNT)) sendCli();
            if (p->poll == 0xFE && st != ST_RESULT) {
                st = ST_RESULT;
                endMs = now;
                beep(988, 150);
            }
        }
    }

    void radioService() {
        uint8_t b[128];
        for (int k = 0; k < 4; k++) {
            const int n = rfRecv(b, sizeof(b));
            if (n <= 0) break;
            onPacket(b, n);
        }
        if (!rfOn) return;
        const uint32_t now = millis();
        if (mode == M_HOST) {
            if (st == ST_HOST && now - lastLobMs > 700) {
                lastLobMs = now;
                sendLobby(0);
            } else if (st == ST_COUNT && now - lastLobMs > 250) {
                lastLobMs = now;
                sendLobby(1);
            } else if (st == ST_RACE || st == ST_COUNT) {
                const uint32_t period = players() <= 2 ? 100 : 140;
                if (now - lastTxMs >= period && airPct() < 9.5f) {
                    lastTxMs = now;
                    uint8_t poll = 0xFF;                // wywolanie kolejnego gracza (po kolei)
                    for (int k = 1; k <= MAXP; k++) {
                        const int i = (pollIdx + k) % MAXP;
                        if (i != 0 && car[i].used) {
                            poll = (uint8_t)i;
                            pollIdx = (uint8_t)i;
                            break;
                        }
                    }
                    if (st == ST_RACE) sendHost(poll);
                }
            } else if (st == ST_RESULT && now - endMs < 3000 && now - lastTxMs >= 300) {
                lastTxMs = now;
                sendHost(0xFE);                         // koniec + wyniki dla wszystkich
            }
        } else if (mode == M_CLIENT) {
            if (st == ST_JOINED && me == 0 && now - lastJoinMs > 600 + (esp_random() % 250)) {
                lastJoinMs = now;
                sendJoin();
            }
        }
    }

    // ------------------------------------------------------------------ petla

    void physics() {
        const uint32_t now = millis();
        if (!stepMs) stepMs = now;
        int steps = 0;
        while ((int32_t)(now - stepMs) >= 20 && steps < 10) {
            stepMs += 20;
            steps++;
            const float dt = 0.02f;
            if (st != ST_RACE) continue;
            for (int i = 0; i < MAXP; i++) {
                Car& c = car[i];
                if (!c.used) continue;
                if (i == me) {
                    if (autoMe) {
                        autoSteer(c, dt);
                    } else if ((int32_t)(steerUntil - now) > 0 && steerDir) {     // A / D: skret (wolniej w miejscu)
                        const float k = 0.45f + 0.55f * fminf(1.0f, c.spd / 60.0f);
                        c.h = wrapPi(c.h + steerDir * STEER_RATE * k * dt);
                    }
                    stepCar(c, dt, autoMe ? c.lvl : lvl, !autoMe && (int32_t)(hbUntil - now) > 0);
                    checkCp(i);
                } else if (c.bot) {
                    autoSteer(c, dt);
                    stepCar(c, dt, c.lvl);
                    checkCp(i);
                } else {                                // auto z radia: przewidywanie miedzy paczkami (do 0,4 s)
                    const float age = fminf(0.4f, (now - c.rxMs) / 1000.0f);
                    const float tx = c.x + cosf(c.m) * c.spd * age, ty = c.y + sinf(c.m) * c.spd * age;
                    c.dx += (tx - c.dx) * 0.35f;
                    c.dy += (ty - c.dy) * 0.35f;
                }
            }
            collide();
        }
        if (steps >= 10) stepMs = now;
    }

    void sndUpdate() {                                  // obroty, gaz i poslizg mojego auta -> zadanie dzwieku
        if (!sndOn) return;
        if (st != ST_RACE && st != ST_COUNT) {          // menu, poczekalnia, wyniki: silnik zgaszony
            sndHz = 0;
            sndThr = 0;
            sndSkid = 0;
            return;
        }
        const Car& c = car[me];
        static const float GEAR[6] = {0.0f, 0.18f, 0.36f, 0.56f, 0.78f, 1.01f};   // progi predkosci 5 biegow
        const float v = fminf(1.0f, c.spd / VMAX);
        int g = 1;
        while (g < 5 && v > GEAR[g]) g++;
        const float frac = (v - GEAR[g - 1]) / (GEAR[g] - GEAR[g - 1]);
        const float rpm = (g == 1 ? 1000.0f : 2400.0f) + frac * (g == 1 ? 4600.0f : 3600.0f);
        sndHz = st == ST_COUNT ? 1000.0f / 20.0f : rpm / 20.0f;    // zaplon (6 cyl.) = obroty / 20 [Hz]
        const bool gas = lvl > 0 && !c.fin && c.spd < LVL[lvl] * VMAX * 0.97f;
        sndThr = st == ST_COUNT ? 0.15f : (gas ? 1.0f : (lvl > 0 ? 0.45f : 0.1f));
        const float slip = fabsf(angDiff(c.h, c.m));
        const bool hb = (int32_t)(hbUntil - millis()) > 0;
        sndSkid = (st == ST_RACE && c.spd > 25.0f && (slip > 0.22f || hb)) ? fminf(1.0f, slip * 1.4f + (hb ? 0.45f : 0.0f))
                                                                              : 0.0f;
    }

    void raceRules() {
        const uint32_t now = millis();
        if (st == ST_COUNT && (int32_t)(now - startAt) >= 0) {     // koniec odliczania (klient: zegar poprawia 'H')
            raceT0 = startAt;
            st = ST_RACE;
            stepMs = now;
            beep(1568, 200);
            say("START!");
        }
        if (st != ST_RACE) return;
        if (mode == M_CLIENT) {
            if (now - lastHostRx > 10000) {
                st = ST_RESULT;
                endMs = now;
                say("Utracona lacznosc z zakladajacym");
            }
            return;
        }
        bool all = true;
        for (int i = 0; i < MAXP; i++) {
            if (!car[i].used || car[i].fin) continue;
            if (mode == M_HOST && i != 0 && now - car[i].rxMs > 8000) continue;   // bez lacznosci: nie czekamy
            all = false;
        }
        if (all || (firstFinMs && now - firstFinMs > 40000)) endRace();
    }

    void loop() {
        if (!active) return;
        if (startReq) {
            startReq = false;
            if (!big) big = (uint16_t*)heap_caps_malloc((size_t)BW * BH * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
            if (!big) {
                logger.log(logging::LoggerLevel::LOGGER_LEVEL_ERROR, "GRA", "brak PSRAM na plansze");
                active = false;
                menuDisplay = 0;
                return;
            }
            colInit();
            {
                Preferences pr;
                pr.begin("gra", true);
                laps   = (uint8_t)constrain((int)pr.getUChar("okr", 3), 1, 9);
                sndVol = (uint8_t)(pr.getUChar("vol", 2) & 3);
                pr.end();
            }
            sndStart();
            cpuPrev = getCpuFrequencyMhz();
            if (cpuPrev < 240) setCpuFrequencyMhz(240);
            trackOk = false;
            toMenu();
            loadPlaces();
            TFTCANVAS_Utils::invalidate();
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "GRA", "Wyscigi wlaczone (LoRa APRS wstrzymany)");
        }
        radioService();
        physics();
        raceRules();
        sndUpdate();
        switch (st) {
            case ST_MENU:   drawMenu(); break;
            case ST_HOST:
            case ST_SEARCH:
            case ST_JOINED: drawLobby(); break;
            case ST_RESULT: drawResult(); break;
            default:        drawRace(); break;
        }
        present();
        radioService();                                 // paczki, ktore przyszly w czasie wysylki obrazu
        frames++;
        if (millis() - fpsMs >= 1000) {
            fps = frames;
            frames = 0;
            fpsMs = millis();
        }
        if (st == ST_SEARCH)                            // wyscigi niesluchane od 6 s znikaja z listy
            for (int i = 0; i < nFound; i++)
                if (millis() - found[i].ms > 6000) {
                    found[i] = found[nFound - 1];
                    nFound--;
                    i--;
                }
    }

    // ------------------------------------------------------------------ klawisze

    void processKey(char key) {
        if (!active || startReq) return;
        const uint8_t k = (uint8_t)key;
        const bool back = k == 'q' || k == 'Q' || k == 27 || k == 8;
        switch (st) {
            case ST_MENU:
                if (back || k == 180) {
                    exit();
                    return;
                }
                if (k == 181 || k == 'w' || k == 'W') menuSel = (menuSel + 2) % 3;
                else if (k == 182 || k == 's' || k == 'S') menuSel = (menuSel + 1) % 3;
                else if (k == 'l' || k == 'L') laps = laps < 9 ? laps + 1 : 9;
                else if ((k == 'm' || k == 'M') && placeCount() > 1) place = (place + 1) % placeCount();
                else if (k == 'v' || k == 'V') {
                    sndVol = (uint8_t)((sndVol + 1) & 3);
                    beep(880, 80);
                }
                else if (k == 'k' || k == 'K') laps = laps > 1 ? laps - 1 : 1;
                else {
                    int pick = -1;
                    if (k == 13 || k == 183) pick = menuSel;
                    if (k == 't' || k == 'T') pick = 0;
                    if (k == 'z' || k == 'Z') pick = 1;
                    if (k == 'd' || k == 'D') pick = 2;
                    if (pick == 0 || pick == 1) beginHost(pick == 0);
                    else if (pick == 2) beginSearch();
                }
                return;
            case ST_HOST:
                if (back || k == 180) toMenu();
                else if (k == ' ' || k == 13) beginCountdown();
                return;
            case ST_SEARCH:
                if (back || k == 180) toMenu();
                else if ((k == 181 || k == 'w' || k == 'W') && nFound) fSel = (fSel + nFound - 1) % nFound;
                else if ((k == 182 || k == 's' || k == 'S') && nFound) fSel = (fSel + 1) % nFound;
                else if ((k == 13 || k == 183) && nFound && fSel < nFound) {
                    gameId = found[fSel].game;
                    laps = found[fSel].laps;
                    me = 0;
                    trackOk = false;
                    lastJoinMs = 0;
                    lastHostRx = millis();
                    st = ST_JOINED;
                    sendJoin();
                }
                return;
            case ST_JOINED:
                if (back || k == 180) toMenu();
                return;
            case ST_RESULT:
                if (back || k == 180) {
                    toMenu();
                } else if ((k == ' ' || k == 13) && mode != M_CLIENT) {
                    for (int i = 0; i < MAXP; i++) car[i].rxMs = millis();
                    gridCars();
                    st = ST_HOST;
                    lastLobMs = 0;
                }
                return;
            default:                                    // odliczanie / wyscig
                if (back) {
                    toMenu();
                    return;
                }
                if (st != ST_RACE) return;
                switch (k) {                            // kulka (180-183) w wyscigu nic nie robi
                    case 'a': case 'A': steerDir = -1; steerUntil = millis() + STEER_MS; break;
                    case 'd': case 'D': steerDir = 1;  steerUntil = millis() + STEER_MS; break;
                    case 'i': case 'I': lvl = lvl < 4 ? lvl + 1 : 4; break;
                    case 'k': case 'K': lvl = lvl > 0 ? lvl - 1 : 0; break;
                    case ' ': hbUntil = millis() + HB_MS; break;
                    case 'r': case 'R': resetToCp(); break;
                    default: break;
                }
                return;
        }
    }

    void joystick(char key) { processKey(key); }        // kulka: juz w petli glownej (kolejka joystick_utils)

    // ------------------------------------------------------------------ wejscie / wyjscie

    bool isActive() { return active; }

    void enter() {
        if (active) return;
        active   = true;
        startReq = true;                                // start w nastepnym obiegu petli (jak Radio70 / SSTV)
        menuSel  = 0;
        menuDisplay = 0;
    }

    void saveSettings() {
        Preferences pr;
        pr.begin("gra", false);
        pr.putUChar("okr", laps);
        pr.putUChar("vol", sndVol);
        pr.end();
    }

    void exit() {
        if (!active) return;
        saveSettings();
        sndStop();
        rfStop();
        if (big) {
            heap_caps_free(big);
            big = nullptr;
        }
        trackOk = false;
        if (cpuPrev && cpuPrev < 240) setCpuFrequencyMhz(cpuPrev);
        radio.standby();
        LoRa_Utils::setup();                            // radio z powrotem w LoRa APRS
        displayWake();
        operationDone = true;
        transmitFlag  = true;
        active      = false;
        startReq    = false;
        menuDisplay = 0;
        TFTCANVAS_Utils::invalidate();
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "GRA", "Wyscigi wylaczone (wyslane %lu, odebrane %lu, bledne %lu)",
                   (unsigned long)txN, (unsigned long)rxOk, (unsigned long)rxBad);
    }

    // ------------------------------------------------------------------ test przez USB (DEV_DIAG)

    void serialCommand(const String& l) {
        if (l == "#GAMEON") {
            enter();
        } else if (l == "#GAMEOFF") {
            exit();
        } else if (l.startsWith("#GAMEAUTO ")) {
            autoMe = l.substring(10).toInt() != 0;
            Serial.printf("#GAMEAUTO %d\n", autoMe ? 1 : 0);
        } else if (l == "#GAME") {
            const Car& c = car[me];
            Serial.printf("#GAME akt=%d stan=%u tryb=%u ja=%d graczy=%d plansza=%d mapa=%d %.5f %.5f gra=%04X okr=%u/%u pkt=%u "
                          "meta=%lu x=%.0f y=%.0f h=%.2f v=%.0f gaz=%u teren=%d czas=%lu fps=%lu tx=%lu rx=%lu zle=%lu obce=%lu "
                          "eter=%.1f%% host_rx=%lu ms zderz=%lu dzwiek=%d/%u hz=%.0f\n",
                          active ? 1 : 0, (unsigned)st, (unsigned)mode, me, players(), trackOk ? 1 : 0, fromMap ? 1 : 0, tLat,
                          tLon, (unsigned)gameId, (unsigned)c.lap, (unsigned)laps, (unsigned)c.cpn, (unsigned long)c.fin, c.x,
                          c.y, c.h, c.spd, (unsigned)lvl, terrain((int)c.x, (int)c.y), (unsigned long)raceMs(),
                          (unsigned long)fps, (unsigned long)txN, (unsigned long)rxOk, (unsigned long)rxBad,
                          (unsigned long)rxOther, airPct(), (unsigned long)(mode == M_CLIENT ? millis() - lastHostRx : 0),
                          (unsigned long)sndThud, sndOn ? 1 : 0, (unsigned)sndVol, (float)sndHz);
            for (int i = 0; i < MAXP; i++)
                if (car[i].used)
                    Serial.printf("#GAMECAR %d %s bot=%d x=%.0f y=%.0f okr=%u pkt=%u meta=%lu wiek=%lu ms\n", i, car[i].call,
                                  car[i].bot ? 1 : 0, car[i].x, car[i].y, (unsigned)car[i].lap, (unsigned)car[i].cpn,
                                  (unsigned long)car[i].fin, (unsigned long)(car[i].rxMs ? millis() - car[i].rxMs : 0));
            for (int i = 0; i < nFound; i++)
                Serial.printf("#GAMEFOUND %04X %s graczy=%u\n", (unsigned)found[i].game, found[i].host, (unsigned)found[i].np);
        }
    }

}

#endif
