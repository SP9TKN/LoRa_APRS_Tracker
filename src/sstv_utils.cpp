/* SSTV - odbior i nadawanie obrazow SSTV (T-Deck Plus) - SP9TKN 2026
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 *
 * 18.11 (uzytkownik: "zrob SSTV tez w dodatkach - SSTV z trailmate", "a nadawanie SSTV?"):
 *  - DEKODER: DSP z PicoSSTV (Jonathan P Dawson, MIT) w lib/sstv, wziety z trail-mate (vicliu624, MIT). Skladanie linii
 *    (kolejnosc kanalow, YUV dla PD / Robot, rozpoznanie parzystej linii Robot 36) jak sstv::core::Receiver z trail-mate.
 *    Tryb rozpoznawany po dlugosci linii (jak w trail-mate, bez VIS) - pierwsze 2-3 linie obrazu ida na synchronizacje.
 *  - ODBIOR: fonia 16 kHz z silnika Radio70 (RADIO70_Utils::ext*): odbiornik FM na SX1262 (zbocze filtra) albo mikrofon
 *    T-Decka (przy glosniku innego radia). Kazda probka = 1/16000 s (luki w odbiorze uzupelnia silnik).
 *  - NADAWANIE: Martin M1, Scottie S1, Robot 36, PD90 z naglowkiem VIS (czasy jak MMSSTV / QSSTV, kolor Robot/PD jak
 *    MMSSTV: Y 16-235), przez nadajnik FM Radio70 (ton -> preemfaza -> ogranicznik -> 3 kHz -> PLL, jak mowa).
 *    W czasie nadawania szyna SPI jest u nadajnika: ekran stoi (obraz nadawany + czas konca).
 */

#include "sstv_utils.h"
#include "webapp_utils.h"            // 22.11: strona WWW w tle (naglowek sam sprawdza HAS_WEBAPP)

#ifdef HAS_SSTV

#include <Preferences.h>
#include <esp_heap_caps.h>
#include <TimeLib.h>
#include <TinyGPS++.h>
#include <logger.h>
#include <Adafruit_GFX.h>
#include <Fonts/FreeMonoBold12pt7b.h>
#include <Fonts/FreeMonoBold24pt7b.h>
#include "sstv/decode_sstv.h"
#include "radio70_utils.h"
#ifdef HAS_APRS2
    #include "aprs2_utils.h"                // 21.11: dekoder APRS w tle (ramki po obrazach SSTV)
#endif
#ifdef HAS_SAT
    #include "sat_utils.h"
#endif
#include "tft_canvas_utils.h"
#include "configuration.h"
#include "info_screen.h"
#include "utils.h"
#include <SD.h>
#include <SPIFFS.h>
#include "fs_check.h"                     // 23.11: zapis pliku z kontrola rozmiaru (SPIFFS ucina koncowke)
#include <vector>
#include <deque>
#include <mutex>
#include <memory>
#include <algorithm>
#include <ESPAsyncWebServer.h>
#include "img_converters.h"                         // esp32-camera (SDK): koder JPG (zapis odebranych)
#include "esp_jpg_decode.h"                         // dekoder JPG z ROM ESP32-S3 (TJpgDec) - pliki z karty / WWW

extern Configuration    Config;
extern uint8_t          myBeaconsIndex;
extern TinyGPSPlus      gps;
extern logging::Logger  logger;
extern int              menuDisplay;

namespace SSTV_Utils {

    // ------------------------------------------------------------------ stale

    const uint32_t  F_MIN = 430000000UL, F_MAX = 447000000UL, F_DEF = 433400000UL;     // 433,400 = SSTV FM (IARU R1)
    const uint32_t  F_STEP = 12500;
    const int       FS = 16000;                             // probkowanie toru audio Radio70
    enum TxMode : uint8_t { TX_M1, TX_S1, TX_R36, TX_PD90, TXM_N };
    const char*     TXM_NAME[TXM_N]  = {"Martin M1", "Scottie S1", "Robot 36", "PD90"};
    const char*     TXM_SHORT[TXM_N] = {"M1", "S1", "R36", "PD90"};
    const uint8_t   TXM_VIS[TXM_N]   = {44, 60, 8, 99};
    const uint16_t  TXM_SEC[TXM_N]   = {115, 110, 37, 91};  // czas z VIS
    const int       IMG_W = 320, TX_H = 256, RX_MAXH = 496;
    const float     TX_AMP = 0.42f;                         // poziom tonu: po preemfazie 2300 Hz ~0,9 (bez ogranicznika)

    // ekran
    const int       TOP_H = 18, HELP_Y = 216, AREA_W = 248;
    const uint16_t  C_TOP = 0x0410, C_TX = 0xF800, C_BG = 0x0000, C_AREA = 0x2104, C_DIM = 0x8410, C_HELP = 0x39E7;

    // ------------------------------------------------------------------ ustawienia (NVS "sstv")

    uint32_t        freqHz = F_DEF;
    uint8_t         wIdx   = 1;                             // jak Radio70: 1 = 12,5 kHz, 2 = 25 kHz
    int8_t          pwrDbm = 10;
    uint8_t         vol    = 3;
    uint8_t         src    = 0;                             // 0 = odbiornik Radio70, 1 = mikrofon
    uint8_t         txm    = TX_M1;
    uint8_t         imgSel = 0;                             // 0 = plansza z moim znakiem, 1 = moj obraz (plik), 2 = odebrany
                                                            // z nakladka (uzytkownik: "odpowiedz moim obrazem albo z nakladka")
    String          myPath;                                 // wybrany plik: "S/sstv/x.jpg" (karta) albo "F/sstvtx_x.jpg" (pamiec)
    int16_t         sqDbm  = -96;                           // 18.11: blokada szumow (jak Radio70), -130 = otwarta
    bool            loaded = false;

    // ------------------------------------------------------------------ stan

    bool            active   = false;
    bool            startReq = false;
    enum Scr : uint8_t { SCR_MAIN, SCR_FREQ, SCR_INFO, SCR_GAL, SCR_MEM };     // 20.11: SCR_MEM = pamieci Radio70
    Scr             screen   = SCR_MAIN;
    bool textEntry() { return screen == SCR_FREQ; }                                // 29.11: Kulka "tylko pisanie"
    bool            fullView = false;
    String          freqBuf;
    String          msg;
    uint32_t        msgMs    = 0;
    uint32_t        topMs    = 0;
    bool            txOn     = false;
    bool            txFromMic = false;
    uint32_t        txStartMs = 0;
    uint32_t        enterMs  = 0;
    volatile char   joyQ[8];
    volatile uint8_t joyH = 0, joyT = 0;

    // odbior
    c_sstv_decoder* dec      = nullptr;
    uint8_t         line[IMG_W][4];
    e_mode          curMode  = martin_m1;
    uint16_t        lastY    = 0;
    bool            haveLine = false;
    uint16_t*       rxImg    = nullptr;                     // PSRAM 320 x RX_MAXH (RGB565)
    uint16_t        rxH      = 256;                         // wiersze obrazu (natywne; PD = 2 na linie)
    uint16_t        rxDone   = 0;                           // wiersze gotowe
    bool            rxHas    = false;
    enum RxSt : uint8_t { RS_WAIT, RS_IMAGE, RS_DONE };
    RxSt            rxSt     = RS_WAIT;
    e_mode          rxMode   = martin_m1;
    int             peak     = 0, peakShown = 0;
    float           sigMax   = -130.0f;                     // najsilniejszy RSSI w biezacym obrazie (odbiornik)
    uint32_t        lossMs   = 0;                           // od kiedy RSSI spadl (zanik nosnej)
    uint32_t        nImages  = 0;
    uint32_t        lastSampleMs = 0;

    // nadawanie
    uint16_t*       txImg    = nullptr;                     // PSRAM 320 x 256 (RGB565)
    float           sinTab[1024];
    bool            sinOk    = false;
    uint16_t*       myImg    = nullptr;                     // wybrany moj obraz 320 x 256 (PSRAM)
    uint16_t*       rxSel    = nullptr;                     // odebrany do odpowiedzi z nakladka 320 x 256
    uint16_t*       pvImg    = nullptr;                     // podglad w galerii 320 x 256
    bool            myOk     = false, rxSelOk = false;
    uint32_t        txTotalN = 0;                           // probki calego nadania (odliczanie, pasek)
    int             txShownSec = -1, txShownW = 0;
    bool            sdOk     = false;
    bool            jpgSwap  = true;                        // esp32-camera: RGB565 bajt starszy pierwszy (#SSTVJPG sprawdza)

    // VIS w odbiorze: czestotliwosc z dekodera usredniona do 2 kHz (0,5 ms)
    uint32_t        sampN    = 0;
    int32_t         fAcc     = 0;
    uint8_t         fCnt     = 0;
    uint8_t         visSt    = 0;
    uint32_t        visLead  = 0, visLow = 0, visTS = 0;
    uint8_t         visGap   = 0;                           // probki przejsciowe (1500-1800 Hz) po naglowku 1900 Hz
    int16_t         visBuf[640];
    int             visN     = 0;
    int             visLast  = -1;
    uint32_t        visCount = 0;

    // ------------------------------------------------------------------ pomocnicze

    inline uint16_t rgb565(int r, int g, int b) {
        r = r < 0 ? 0 : (r > 255 ? 255 : r);
        g = g < 0 ? 0 : (g > 255 ? 255 : g);
        b = b < 0 ? 0 : (b > 255 ? 255 : b);
        return (uint16_t)(((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3));
    }

    String mhz(uint32_t hz) {
        char b[16];
        snprintf(b, sizeof(b), "%u.%05u", (unsigned)(hz / 1000000UL), (unsigned)((hz % 1000000UL) / 10UL));
        return String(b);
    }

    uint32_t bgSeen = 0;                            // 21.11: ramki APRS z dekodera w tle (napis na pasku)

    void note(const String& s) {
        msg   = s;
        msgMs = millis();
    }

    String msgOr(const String& def) {
        return (msg.length() && millis() - msgMs < 4000) ? msg : def;
    }

    bool isPd(e_mode m)   { return m == pd_50 || m == pd_90 || m == pd_120 || m == pd_180; }

    const char* modeName(e_mode m) {
        static const char* const N[] = {"Martin M1", "Martin M2", "Scottie S1", "Scottie S2", "Scottie DX", "PD50", "PD90",
                                        "PD120", "PD180", "SC2-60", "SC2-120", "SC2-180", "Robot 24", "Robot 36", "Robot 72",
                                        "BW8", "BW12"};
        return (unsigned)m < sizeof(N) / sizeof(N[0]) ? N[m] : "?";
    }

    uint16_t nativeH(e_mode m) {                    // wiersze obrazu w buforze (PD: linia = 2 wiersze)
        const uint16_t h = dec->get_modes()[m].max_height;
        const uint16_t n = isPd(m) ? (uint16_t)(h * 2) : h;
        return n > RX_MAXH ? (uint16_t)RX_MAXH : n;
    }

    uint16_t logicalH(e_mode m) {                   // wysokosc do proporcji ekranu (PD120/180: 640x496 -> 320x248)
        return (m == pd_120 || m == pd_180) ? (uint16_t)(nativeH(m) / 2) : nativeH(m);
    }

    void loadSettings() {
        Preferences p;
        if (!p.begin("sstv", true)) return;
        freqHz = p.getUInt("f", F_DEF);
        wIdx   = p.getUChar("w", 1);
        pwrDbm = p.getChar("p", 10);
        vol    = p.getUChar("v", 3);
        src    = p.getUChar("src", 0);
        txm    = p.getUChar("tm", TX_M1);
        imgSel = p.getUChar("img2", 0);
        myPath = p.getString("my", "");
        sqDbm  = p.getShort("sq", -96);
        p.end();
        if (freqHz < F_MIN || freqHz > F_MAX) freqHz = F_DEF;
        if (wIdx != 1 && wIdx != 2) wIdx = 1;
        if (pwrDbm < -9 || pwrDbm > 22) pwrDbm = 10;
        if (vol > 10) vol = 3;
        if (src > 1) src = 0;
        if (txm >= TXM_N) txm = TX_M1;
        if (imgSel > 2) imgSel = 0;
        if (sqDbm < -130 || sqDbm > -40) sqDbm = -96;
    }

    // 21.11 SATELITY -> S: odbior z satelity. Czestotliwosc / szerokosc / zrodlo / SQL tylko w RAM (kopia przywracana
    // po wyjsciu, bez zapisu do NVS); co 0,5 s strojenie z poprawka Dopplera, w pasku satelita, elewacja, Doppler.
    bool     satMode = false;
    uint32_t satHz = 0, satTuned = 0, satTickMs = 0, satNoteMs = 0;
    uint8_t  satW = 2;
    uint32_t bkF = 0;
    uint8_t  bkW = 1, bkSrc = 0;
    int16_t  bkSq = -96;

    void saveSettings() {
        if (satMode) return;                        // nastawy SSTV uzytkownika bez zmian
        Preferences p;
        if (!p.begin("sstv", false)) return;
        p.putUInt("f", freqHz);
        p.putUChar("w", wIdx);
        p.putChar("p", pwrDbm);
        p.putUChar("v", vol);
        p.putUChar("src", src);
        p.putUChar("tm", txm);
        p.putUChar("img2", imgSel);
        p.putString("my", myPath);
        p.putShort("sq", sqDbm);
        p.end();
    }

    String locator6(double lat, double lon) {       // lokator QTH (Maidenhead), 6 znakow
        lon += 180.0;
        lat += 90.0;
        char b[7];
        b[0] = (char)('A' + (int)(lon / 20));
        b[1] = (char)('A' + (int)(lat / 10));
        b[2] = (char)('0' + (int)fmod(lon / 2, 10));
        b[3] = (char)('0' + (int)fmod(lat, 10));
        b[4] = (char)('a' + (int)fmod(lon * 12, 24));
        b[5] = (char)('a' + (int)fmod(lat * 24, 24));
        b[6] = 0;
        return String(b);
    }

    // ------------------------------------------------------------------ ekran: geometria obrazu

    Adafruit_GFX& g() { return TFTCANVAS_Utils::gfx(); }

    void txt(int x, int y, const String& t, uint16_t col, int font) {  // font 0: y = gora (6x8), 1: linia bazowa
        if (font == 0) TFTCANVAS_Utils::fontSmall();
        else TFTCANVAS_Utils::fontNormal();
        g().setTextColor(col);
        g().setCursor(x, y);
        g().print(t);
    }

    struct Geo { int x0, y0, w, h; };

    Geo geo() {                                     // obszar obrazu na ekranie dla biezacego obrazu
        const int lh = rxHas || rxSt == RS_IMAGE ? logicalH(rxMode) : 256;
        Geo r;
        if (fullView) {
            float s = 240.0f / (float)lh;
            if (s > 1.0f) s = 1.0f;
            r.w = (int)(IMG_W * s + 0.5f);
            r.h = (int)(lh * s + 0.5f);
            if (r.w > 320) r.w = 320;
            r.x0 = (320 - r.w) / 2;
            r.y0 = (240 - r.h) / 2;
        } else {
            const float sw = (float)AREA_W / IMG_W, sh = (float)(HELP_Y - TOP_H) / (float)lh;
            const float s = sw < sh ? sw : sh;
            r.w = (int)(IMG_W * s + 0.5f);
            r.h = (int)(lh * s + 0.5f);
            r.x0 = 0;
            r.y0 = TOP_H;
        }
        return r;
    }

    inline void fbPut(uint16_t* fb, int x, int y, uint16_t c) {    // bufor ekranu ma bajty zamienione (jak TFT_eSprite)
        fb[y * 320 + x] = (uint16_t)((c >> 8) | (c << 8));
    }

    void drawImgRow(const Geo& G, int j) {          // wiersz ekranu j obszaru obrazu z bufora rxImg
        uint16_t* fb = TFTCANVAS_Utils::frame();
        if (!fb || j < 0 || j >= G.h) return;
        const int y = G.y0 + j;
        if (y < 0 || y >= 240) return;
        const bool have = rxHas || rxSt == RS_IMAGE;
        const int rn = (int)((long)j * rxH / G.h);
        if (!have || rn >= (int)rxDone) {
            for (int x = 0; x < G.w; x++) fbPut(fb, G.x0 + x, y, C_AREA);
            return;
        }
        const uint16_t* row = rxImg + rn * IMG_W;
        for (int x = 0; x < G.w; x++) fbPut(fb, G.x0 + x, y, row[(x * IMG_W) / G.w]);
    }

    void drawImgArea() {
        const Geo G = geo();
        if (fullView) g().fillRect(0, 0, 320, 240, C_BG);
        else g().fillRect(0, TOP_H, AREA_W + 2, HELP_Y - TOP_H, C_BG);
        for (int j = 0; j < G.h; j++) drawImgRow(G, j);
        if (!(rxHas || rxSt == RS_IMAGE)) {
            txt(G.x0 + 14, G.y0 + G.h / 2 - 20, "czekam na obraz", 0xFFFF, 1);
            txt(G.x0 + 14, G.y0 + G.h / 2 - 4, src ? "mikrofon: T-Deck przy glosniku" : "odbiornik FM " + mhz(freqHz), C_DIM, 0);
            txt(G.x0 + 14, G.y0 + G.h / 2 + 8, "SPACJA = nadaj " + String(imgSel == 0 ? "plansze" : (imgSel == 1 ? "moj obraz"
                : "odebrany z nakladka")), C_DIM, 0);
            #ifdef HAS_SAT
                if (satMode) {                      // 21.11: odbior z satelity (elewacja / Doppler na zywo w pasku nizej)
                    txt(G.x0 + 14, G.y0 + G.h / 2 + 24, "ODBIOR Z SATELITY - Doppler sam", 0x07FF, 0);
                    txt(G.x0 + 14, G.y0 + G.h / 2 + 36, "stroi odbiornik (el. i Hz nizej)", 0x07FF, 0);
                }
            #endif
        }
    }

    // ------------------------------------------------------------------ ekran: paski

    void drawTop() {                                // stan, linia, tryb, poziom dzwieku, RSSI (odswiezany sam)
        if (fullView) return;
        g().fillRect(0, 0, 320, TOP_H, txOn ? C_TX : C_TOP);
        String s = "SSTV ";
        if (txOn) {
            s += "NADAJE " + String(TXM_NAME[txm]);
        } else if (rxSt == RS_IMAGE) {
            s += String(rxDone) + "/" + String(rxH) + " " + modeName(rxMode);
        } else if (dec && dec->get_state() == confirm_sync) {
            s += "SYNC...";
        } else if (rxSt == RS_DONE) {
            s += "OBRAZ " + String(modeName(rxMode));
        } else {
            s += "czekam";
        }
        txt(4, 14, s.substring(0, 23), 0xFFFF, 1);
        if (!txOn) {                                // odbiornik: sila sygnalu (RSSI -110..-40 dBm); mikrofon: poziom dzwieku
            const int x0 = 262, w = 54;
            g().drawRect(x0, 3, w, 12, 0xFFFF);
            int lv;
            uint16_t col = 0x07E0;
            int sqx = -1;
            if (src == 0) {                         // zielony = blokada otwarta, szary = zamknieta; zolta kreska = prog SQL
                const float r = RADIO70_Utils::extRssi();
                lv = (int)((r + 110.0f) * (w - 2) / 70.0f);
                col = RADIO70_Utils::extSqOpen() ? 0x07E0 : 0x4208;
                if (sqDbm > -130) {
                    sqx = x0 + 1 + (int)((sqDbm + 110.0f) * (w - 2) / 70.0f);
                    if (sqx < x0 + 1) sqx = x0 + 1;
                    if (sqx > x0 + w - 2) sqx = x0 + w - 2;
                }
            } else {
                lv = (int)(peakShown * (long)(w - 2) / 16000);
                if (lv > (w - 2) * 9 / 10) col = 0xF800;   // za glosno (obciete)
            }
            if (lv > w - 2) lv = w - 2;
            if (lv > 0) g().fillRect(x0 + 1, 4, lv, 10, col);
            if (sqx >= 0) g().drawFastVLine(sqx, 2, 14, 0xFFE0);
        }
    }

    void drawSide() {                               // prawa kolumna: ustawienia (zmieniaja sie tylko z klawisza)
        if (fullView) return;
        const int x = AREA_W + 4;
        g().fillRect(AREA_W + 2, TOP_H, 320 - AREA_W - 2, HELP_Y - TOP_H, C_BG);
        int y = TOP_H + 4;
        auto L = [&](const String& t, uint16_t c) {
            txt(x, y, t, c, 0);
            y += 11;
        };
        L(src ? "MIKROFON" : "ODBIORNIK", 0x07E0);
        if (!src) {
            L(mhz(freqHz).substring(0, 11), 0xFFFF);
            L(wIdx == 2 ? "25 kHz" : "12,5 kHz", C_DIM);
            L(sqDbm <= -130 ? String("SQL otw.") : "SQL " + String(sqDbm), 0xFFFF);
        }
        y += 6;
        L("NADAWANIE:", 0xFFE0);
        L(TXM_NAME[txm], 0xFFFF);
        L(String(TXM_SEC[txm]) + " s", C_DIM);
        L("moc " + String(pwrDbm) + "dBm", 0xFFFF);
        L("obraz:", C_DIM);
        L(imgSel == 0 ? "plansza" : (imgSel == 1 ? "moj obraz" : "odebr.+nakl"), 0xFFFF);
        y += 6;
        L("glosnik " + String(vol), C_DIM);
        if (nImages) L("obrazow " + String(nImages), C_DIM);
    }

    void drawHelp() {
        if (fullView) return;
        g().fillRect(0, HELP_Y, 320, 240 - HELP_Y, C_HELP);
        txt(2, HELP_Y + 2, msgOr("SPACJA nadaj T tryb N obraz M moje G galeria Z zrodlo").substring(0, 53), 0xFFFF, 0);
        txt(2, HELP_Y + 13, "W/S kanal F MHz O/P moc H/J gl. A/D SQL X V C I Q", 0xFFFF, 0);
    }

    void drawMain() {
        TFTCANVAS_Utils::clear();
        drawTop();
        drawImgArea();
        drawSide();
        drawHelp();
    }

    void drawFreq() {
        TFTCANVAS_Utils::clear();
        g().fillRect(0, 0, 320, TOP_H, C_TOP);
        txt(4, 14, "SSTV: CZESTOTLIWOSC", 0xFFFF, 1);
        txt(10, 80, "MHz: " + freqBuf + "_", 0xFFFF, 1);
        txt(10, 110, "430-447 MHz, np. 433.400 (SSTV FM)", C_DIM, 0);
        txt(10, 122, "cyfry z sym, kropka; ENTER = ustaw, Q = anuluj", C_DIM, 0);
        txt(10, 140, "M = pamieci (PMR 1-16, M1-M20 jak w Radio70)", 0xFFE0, 0);
    }

    int memSel = 0;                                 // 20.11: wybor na liscie pamieci Radio70

    void drawMem() {                                // 20.11: pamieci Radio70 (te same co w Radio70 > M)
        TFTCANVAS_Utils::clear();
        g().fillRect(0, 0, 320, TOP_H, C_TOP);
        txt(4, 14, "SSTV: PAMIECI RADIO70", 0xFFFF, 1);
        const int N = RADIO70_Utils::memCount(), ROWS = 10, RH = 19;
        if (memSel < 0 || memSel >= N) memSel = 0;
        int top = memSel - ROWS / 2;
        if (top > N - ROWS) top = N - ROWS;
        if (top < 0) top = 0;
        for (int i = 0; i < ROWS && top + i < N; i++) {
            const int k = top + i, y = TOP_H + 2 + i * RH;
            uint32_t hz = 0;
            uint8_t w = 1;
            String nm;
            const bool has = RADIO70_Utils::memEntry(k, hz, w, nm);
            if (k == memSel) g().fillRect(0, y, 320, RH - 1, 0x0410);
            txt(6, y + 14, nm, 0xFFE0, 1);
            txt(92, y + 14, has ? mhz(hz) : String("---"), has ? 0xFFFF : C_DIM, 1);
            if (has && (hz < F_MIN || hz > F_MAX)) txt(236, y + 14, "poza", C_DIM, 1);
        }
        g().fillRect(0, HELP_Y, 320, 240 - HELP_Y, C_HELP);
        txt(2, HELP_Y + 2, msgOr("W/S wybor  ENTER ustaw czestotliwosc"), 0xFFFF, 0);
        txt(2, HELP_Y + 13, "Q powrot do wpisywania MHz", 0xFFFF, 0);
    }

    // nadawanie: duze odliczanie (prawa kolumna), licznik linii i JEDEN czerwony pasek = biezaca linia na podgladzie
    // (uzytkownik 18.11: "daj jeden czerwony pasek zgodnie z tym jak zwykle nadaje sie sstv", "a co z odliczaniem?")
    const int TXC_X0 = AREA_W + 2, TXC_X1 = 320, TXC_Y0 = TOP_H + 14, TXC_Y1 = TOP_H + 38;
    const int TXL_Y0 = TOP_H + 55, TXL_Y1 = TOP_H + 65;     // licznik linii (prawa kolumna)
    const int PV_W = 247, PV_H = 198;                       // podglad nadawanego obrazu
    int       txMarkJ = -1, txShownLine = -1;               // czerwony pasek (wiersz podgladu)

    void drawTxCount(int sec) {
        g().fillRect(TXC_X0, TXC_Y0, TXC_X1 - TXC_X0, TXC_Y1 - TXC_Y0, C_BG);
        TFTCANVAS_Utils::fontBig();
        g().setTextColor(0xFFE0);
        g().setCursor(TXC_X0 + 2, TXC_Y0 + 19);
        g().print(sec >= 100 ? String(sec) : String(sec) + "s");
    }

    void drawTx() {                                 // ekran nadawania
        TFTCANVAS_Utils::clear();
        g().fillRect(0, 0, 320, TOP_H, C_TX);
        txt(4, 14, "SSTV NADAJE " + String(TXM_NAME[txm]), 0xFFFF, 1);
        uint16_t* fb = TFTCANVAS_Utils::frame();
        const int w = 247, h = 198;                 // podglad nadawanego obrazu (320x256 -> 247x198)
        if (fb && txImg)
            for (int j = 0; j < h; j++)
                for (int x = 0; x < w; x++) fbPut(fb, x, TOP_H + j, txImg[((j * TX_H) / h) * IMG_W + (x * IMG_W) / w]);
        const int x = AREA_W + 4;
        txt(x, TOP_H + 4, "pozostalo", C_DIM, 0);
        drawTxCount(TXM_SEC[txm]);
        txt(x, TOP_H + 44, "linia", C_DIM, 0);
        txt(x, TXL_Y0, "VIS", 0xFFFF, 0);
        if (timeStatus() != timeNotSet) {
            const time_t e = Utils::toLocal(now() + TXM_SEC[txm]);
            char b[16];
            snprintf(b, sizeof(b), "%02d:%02d:%02d", hour(e), minute(e), second(e));
            txt(x, TOP_H + 74, "koniec ok.", C_DIM, 0);
            txt(x, TOP_H + 85, b, 0xFFFF, 0);
        }
        txt(x, TOP_H + 104, mhz(freqHz).substring(0, 11), 0xFFFF, 0);
        txt(x, TOP_H + 115, "moc " + String(pwrDbm) + "dBm", 0xFFFF, 0);
        txt(x, TOP_H + 134, imgSel == 0 ? "plansza" : (imgSel == 1 ? "moj obraz" : "z nakladka"), C_DIM, 0);
        txMarkJ = -1;
        txShownLine = -1;
        g().fillRect(0, HELP_Y, 320, 240 - HELP_Y, C_HELP);
        txt(2, HELP_Y + 2, "SPACJA / Q = przerwij nadawanie", 0xFFFF, 0);
        txt(2, HELP_Y + 13, "czerwony pasek = nadawana linia obrazu", 0xFFFF, 0);
        txShownSec = TXM_SEC[txm];
        txShownW = 0;
    }

    void drawGal();

    void redrawAll() {                              // pelny obraz (przy odbiorze z radia: luka ~40 ms w fonii)
        switch (screen) {
            case SCR_FREQ: drawFreq(); break;
            case SCR_MEM:  drawMem(); break;
            case SCR_INFO: INFO_Screen::show(INFO_Screen::INFO_SSTV, false); break;   // wysylka nizej (semafor szyny)
            case SCR_GAL:  drawGal(); break;
            default:       if (txOn) drawTx(); else drawMain(); break;
        }
        if (active && !startReq) RADIO70_Utils::extPushAll();
        else TFTCANVAS_Utils::push();
    }

    void sendRows(int y0, int y1) {                 // czesc ekranu (bez luk w fonii przy odbiorze z radia)
        if (y1 > 240) y1 = 240;
        if (y0 < 0) y0 = 0;
        if (y1 > y0) RADIO70_Utils::extRows(y0, y1);
    }

    // ------------------------------------------------------------------ odbior: skladanie obrazu

    void rowDone(uint16_t row) {                    // wiersz rxImg gotowy -> wiersze ekranu (proporcjonalnie)
        if (row + 1 > rxDone) rxDone = (uint16_t)(row + 1);
        if (screen != SCR_MAIN || txOn) return;
        const Geo G = geo();
        const int j0 = (int)(((long)row * G.h + rxH - 1) / rxH);
        const int j1 = (int)(((long)(row + 1) * G.h + rxH - 1) / rxH) - 1;
        for (int j = j0; j <= j1; j++) drawImgRow(G, j);
        if (j1 >= j0) sendRows(G.y0 + j0, G.y0 + j1 + 1);
    }

    void renderRow(uint16_t row, unsigned ch, bool yuv, unsigned cr = 1, unsigned cb = 2) {
        if (row >= rxH || !rxImg) return;
        const unsigned nw = dec->get_modes()[curMode].width;
        uint16_t* out = rxImg + (uint32_t)row * IMG_W;
        for (unsigned x = 0; x < (unsigned)IMG_W; x++) {
            unsigned sx = x * nw / IMG_W;
            if (sx > (unsigned)IMG_W - 1) sx = IMG_W - 1;
            const uint8_t* p = line[sx];
            uint16_t c;
            if (yuv) {
                // 19.11: YCbCr w zakresie studyjnym BT.601 (Y 16-235, Cb/Cr 16-240) - tak nadaje T-Deck (chanVal) i MMSSTV.
                // Bylo przeliczenie pelnozakresowe (JPEG): PD90 / Robot 36 z kontrastem i nasyceniem ~12 % mniejszym
                // (czern 12 zamiast 0, biel 233 zamiast 255; pomiar planszy przez radio).
                const int rr = p[cr] - 128, bb = p[cb] - 128, yy = 298 * (p[ch] - 16);
                c = rgb565((yy + 409 * rr + 128) >> 8, (yy - 100 * bb - 208 * rr + 128) >> 8, (yy + 516 * bb + 128) >> 8);
            } else if (curMode == bw8 || curMode == bw12) {
                c = rgb565(p[0], p[0], p[0]);
            } else {
                c = rgb565(p[0], p[1], p[2]);
            }
            out[x] = c;
        }
        rowDone(row);
    }

    void renderLine(uint16_t y) {
        const uint16_t maxh = dec->get_modes()[curMode].max_height;
        if (y >= maxh) return;
        if (isPd(curMode)) {
            renderRow((uint16_t)(y * 2), 0, true);
            renderRow((uint16_t)(y * 2 + 1), 3, true);
        } else if (curMode == robot24 || curMode == robot72) {
            renderRow(y, 0, true);
        } else if (curMode == robot36) {
            unsigned high = 0;
            for (unsigned x = 0; x < 40; x++)
                if (line[x][3] > 128) high++;
            const bool redFirst = (high < 20 && y % 2 == 0) || (high > 20 && y % 2 == 1);
            renderRow(y, 0, true, redFirst ? 1 : 2, redFirst ? 2 : 1);
        } else {
            renderRow(y, 0, false);
        }
    }

    void newImage(e_mode m) {
        curMode = m;
        rxMode  = m;
        rxH     = nativeH(m);
        rxDone  = 0;
        rxSt    = RS_IMAGE;
        sigMax  = -130.0f;
        lossMs  = 0;
        memset(line, 0, sizeof(line));
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "SSTV", "obraz: %s", modeName(m));
        if (screen == SCR_MAIN && !txOn) {          // obszar obrazu od nowa (proporcje nowego trybu)
            drawImgArea();
            sendRows(fullView ? 0 : TOP_H, fullView ? 240 : HELP_Y);
        }
    }

    void saveRx();

    void imageDone() {
        if (rxSt != RS_IMAGE) return;
        rxSt  = RS_DONE;
        rxHas = true;
        nImages++;
        RADIO70_Utils::extBeep(1760, 150);          // 18.11: sygnal - przyszedl obraz
        saveRx();                                   // karta /sstv/odebrane albo pamiec T-Decka (+ do odpowiedzi z nakladka)
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "SSTV", "obraz gotowy: %s, %u wierszy", modeName(rxMode),
                   (unsigned)rxDone);
        #ifdef DEV_DIAG
            Serial.printf("#SSTVIMG %s %u/%u\n", modeName(rxMode), (unsigned)rxDone, (unsigned)rxH);
        #endif
    }

    void pixel(uint16_t y, uint16_t x, uint8_t ch, uint8_t v) {
        const e_mode m = dec->get_mode();
        if (!haveLine || m != curMode || y < lastY) {
            if (haveLine && rxSt == RS_IMAGE && rxDone > rxH / 2) imageDone();     // poprzedni prawie caly
            newImage(m);
            haveLine = true;
            lastY = y;
        }
        if (y != lastY) {
            renderLine(lastY);
            for (auto& p : line) {
                p[0] = 0;
                if (curMode != robot36) p[1] = p[2] = p[3] = 0;
            }
            lastY = y;
        }
        const s_sstv_mode& gm = dec->get_modes()[curMode];
        if (y >= gm.max_height) {
            imageDone();
            return;
        }
        if (x < gm.width && x < IMG_W && ch < 4) line[x][ch] = v;
    }

    // 18.11 VIS: naglowek 1900 Hz 300 ms / 1200 10 ms / 1900 300 ms, bit startu 1200 30 ms, 7 bitow (1100 = 1, 1300 = 0)
    // od najmlodszego, parzystosc (parzysta), stop 1200 30 ms. Po stopie dekoder startuje od linii 0 (force_start) -
    // bez czekania 2-3 linii na potwierdzenie (Scottie: synchronizacja w srodku linii - od wirtualnej sprzed linii 0).
    bool visMode(int code, e_mode& m, float& offMs) {
        offMs = 0;
        switch (code) {
            case 44: m = martin_m1; return true;
            case 40: m = martin_m2; return true;
            case 60: m = scottie_s1; offMs = -(138.240f + 1.5f); return true;
            case 56: m = scottie_s2; offMs = -(88.064f + 1.5f); return true;
            case 76: m = scottie_dx; offMs = -(345.6f + 1.5f); return true;
            case 93: m = pd_50; return true;
            case 99: m = pd_90; return true;
            case 95: m = pd_120; return true;
            case 96: m = pd_180; return true;
            case 8:  m = robot36; return true;
            case 12: m = robot72; return true;
            case 4:  m = robot24; return true;
            case 2:  m = bw8; return true;
            case 6:  m = bw12; return true;
            default: return false;
        }
    }

    void visEval() {
        auto mean = [](int a, int b) -> int {       // srednia z bufora (indeksy co 0,5 ms od poczatku bitu startu)
            long s = 0;
            int n = 0;
            for (int i = a; i < b && i < 640; i++) {
                s += visBuf[i];
                n++;
            }
            return n ? (int)(s / n) : 0;
        };
        const int st = mean(10, 50), sp = mean(550, 590);
        #ifdef DEV_DIAG
            Serial.printf("#SSTVVISD start=%d stop=%d bity", st, sp);
            for (int k = 0; k < 8; k++) Serial.printf(" %d", mean(2 * (30 * (k + 1) + 6), 2 * (30 * (k + 2) - 6)));
            Serial.print("\n");
        #endif
        if (st < 1100 || st > 1300 || sp < 1100 || sp > 1300) return;
        int code = 0, ones = 0;
        for (int k = 0; k < 8; k++) {
            const int f = mean(2 * (30 * (k + 1) + 6), 2 * (30 * (k + 2) - 6));
            if (f < 1050 || f > 1350) return;
            const int bit = f < 1200 ? 1 : 0;
            ones += bit;
            if (k < 7) code |= bit << k;
        }
        if (ones & 1) return;                       // parzystosc zla
        e_mode m = martin_m1;
        float off = 0.0f;
        if (!visMode(code, m, off)) {
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "SSTV", "VIS %d - tryb nieobslugiwany", code);
            return;
        }
        const uint32_t t0 = visTS + 4800;           // koniec bitu stopu (300 ms po poczatku bitu startu)
        const int32_t sync0 = (int32_t)t0 + (int32_t)lroundf(off * 16.0f) + 18;    // + ~1,1 ms jak wykrycie synchronizacji
        int32_t since = (int32_t)(sampN - (uint32_t)sync0);
        if (since < 0) since = 0;
        dec->force_start(m, (uint32_t)since);
        visLast = code;
        visCount++;
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "SSTV", "VIS %d: %s", code, modeName(m));
        #ifdef DEV_DIAG
            Serial.printf("#SSTVVIS %d %s\n", code, modeName(m));
        #endif
    }

    void visFeed(int16_t fq) {                      // co probke 16 kHz (czestotliwosc z dekodera, wygladzona)
        sampN++;
        fAcc += fq;
        if (++fCnt < 8) return;
        const int f = (int)(fAcc / 8);
        fAcc = 0;
        fCnt = 0;
        const bool n19 = f > 1800 && f < 2000;
        switch (visSt) {
            case 0:
                if (n19) {
                    visLead++;
                    visGap = 0;
                } else if (visLead >= 400 && f >= 1500 && visGap < 4) {
                    visGap++;                           // zbocze 1900 -> 1200 Hz po wygladzeniu: 1-2 probki posrednie
                } else {
                    if (visLead >= 400 && f < 1500) {   // >= 200 ms naglowka 1900 Hz i spadek: przerwa albo bit startu
                        visSt = 1;
                        visLow = 1;
                        visTS = sampN - 8u * (1u + visGap);
                        visBuf[0] = (int16_t)f;
                    }
                    visLead = 0;
                    visGap = 0;
                }
                break;
            case 1:
                if (f < 1500) {
                    if (visLow < 640) visBuf[visLow] = (int16_t)f;
                    if (++visLow >= 40) {           // 20 ms nisko = bit startu (przerwa trwa 10 ms)
                        visSt = 2;
                        visN = (int)visLow;
                    }
                } else {
                    visSt = 0;
                    visLead = n19 ? 1 : 0;          // byla przerwa miedzy naglowkami
                }
                break;
            default:
                if (visN < 640) visBuf[visN] = (int16_t)f;
                if (++visN >= 606) {                // 303 ms od poczatku bitu startu
                    visEval();
                    visSt = 0;
                    visLead = 0;
                }
                break;
        }
    }

    void feed(const int16_t* s, int n) {
        for (int i = 0; i < n; i++) {
            const int a = s[i] < 0 ? -s[i] : s[i];
            if (a > peak) peak = a;
            uint16_t y = 0, x = 0;
            uint8_t ch = 0, val = 0;
            int16_t fq = 0;
            if (dec->decode_audio(s[i], y, x, ch, val, fq)) pixel(y, x, ch, val);
            visFeed(fq);
            if (haveLine && dec->get_state() == detect_sync) {     // koniec obrazu albo zgubiona synchronizacja
                const uint16_t maxh = dec->get_modes()[curMode].max_height;
                if (lastY + 1 >= maxh) {
                    renderLine(lastY);
                    imageDone();
                } else if (rxSt == RS_IMAGE) {
                    renderLine(lastY);
                    if (rxDone > rxH * 3 / 4) imageDone();         // wiekszosc obrazu jest - zostaje jako odebrany
                    else rxSt = rxHas ? RS_DONE : RS_WAIT;
                }
                haveLine = false;
            }
        }
    }

    void resetDecoder() {
        if (!dec) return;
        *dec = c_sstv_decoder((float)FS);
        dec->set_timeout_seconds(3);                // 3 s bez synchronizacji linii = koniec obrazu
        haveLine = false;
        lastY    = 0;
        memset(line, 0, sizeof(line));
        if (rxSt == RS_IMAGE) rxSt = rxHas ? RS_DONE : RS_WAIT;
    }

    // ------------------------------------------------------------------ nadawanie: plansza i obraz

    class Canvas16 : public Adafruit_GFX {          // rysowanie do bufora w PSRAM (RGB565 bez zamiany bajtow)
      public:
        Canvas16(uint16_t* b) : Adafruit_GFX(IMG_W, TX_H), buf(b) {}
        void drawPixel(int16_t x, int16_t y, uint16_t c) override {
            if (x < 0 || y < 0 || x >= IMG_W || y >= TX_H) return;
            buf[y * IMG_W + x] = c;
        }
        void fillRect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t c) override {
            for (int16_t j = y; j < y + h; j++)
                for (int16_t i = x; i < x + w; i++) drawPixel(i, j, c);
        }
      private:
        uint16_t* buf;
    };

    void centered(Canvas16& c, const String& t, int y, const GFXfont* f, uint16_t col) {
        c.setFont(f);
        c.setTextSize(1);
        int16_t bx, by;
        uint16_t bw, bh;
        c.getTextBounds(t, 0, y, &bx, &by, &bw, &bh);
        c.setTextColor(col);
        c.setCursor((IMG_W - (int)bw) / 2 - bx, y);
        c.print(t);
    }

    void makeCard() {                               // plansza: pasy kolorow, moj znak, czas, lokator, szarosci
        Canvas16 c(txImg);
        static const uint16_t BARS[8] = {0xFFFF, 0xFFE0, 0x07FF, 0x07E0, 0xF81F, 0xF800, 0x001F, 0x0000};
        for (int i = 0; i < 8; i++) c.fillRect(i * 40, 0, 40, 64, BARS[i]);
        c.fillRect(0, 64, IMG_W, 112, 0x0010);
        String call = Config.beacons[myBeaconsIndex].callsign;
        call.toUpperCase();
        centered(c, call, 110, &FreeMonoBold24pt7b, 0xFFFF);
        centered(c, "SSTV z T-Decka", 136, &FreeMonoBold12pt7b, 0xFFE0);
        String l2;
        if (timeStatus() != timeNotSet) {
            const time_t t = Utils::toLocal(now());
            char b[32];
            snprintf(b, sizeof(b), "%04d-%02d-%02d %02d:%02d %s", year(t), month(t), day(t), hour(t), minute(t),
                     Utils::tzName());
            l2 = b;
        }
        if (gps.location.isValid()) l2 += (l2.length() ? "  " : "") + locator6(gps.location.lat(), gps.location.lng());
        if (l2.length()) centered(c, l2, 162, nullptr, 0xFFFF);
        for (int i = 0; i < 16; i++) {              // 16 stopni szarosci
            const int v = i * 255 / 15;
            c.fillRect(i * 20, 176, 20, 32, rgb565(v, v, v));
        }
        for (int x = 0; x < IMG_W; x++) {           // przejscia R / G / B
            const int v = x * 255 / (IMG_W - 1);
            for (int y = 208; y < 224; y++) c.drawPixel(x, y, rgb565(v, 0, 0));
            for (int y = 224; y < 240; y++) c.drawPixel(x, y, rgb565(0, v, 0));
            for (int y = 240; y < 256; y++) c.drawPixel(x, y, rgb565(0, 0, v));
        }
    }

    void fitInto(const uint16_t* src, int sw, int sh, uint16_t* out, bool crop) {     // -> 320 x 256 (kadr 5:4 ze srodka)
        int x0 = 0, y0 = 0, cw = sw, ch = sh;
        if (crop) {
            if ((long)sw * TX_H > (long)sh * IMG_W) {
                cw = (int)((long)sh * IMG_W / TX_H);
                x0 = (sw - cw) / 2;
            } else {
                ch = (int)((long)sw * TX_H / IMG_W);
                y0 = (sh - ch) / 2;
            }
        }
        for (int ty = 0; ty < TX_H; ty++) {
            const uint16_t* row = src + (size_t)(y0 + (int)((long)ty * ch / TX_H)) * sw;
            uint16_t* o = out + ty * IMG_W;
            for (int tx = 0; tx < IMG_W; tx++) o[tx] = row[x0 + (int)((long)tx * cw / IMG_W)];
        }
    }

    void overlay(uint16_t* img) {                   // odpowiedz z nakladka: przyciemniony pas, "de ZNAK 595", czas
        for (int y = 212; y < TX_H; y++)
            for (int x = 0; x < IMG_W; x++) {
                const uint16_t c = img[y * IMG_W + x];
                img[y * IMG_W + x] = (uint16_t)(((((c >> 11) & 31) * 3 / 10) << 11) | ((((c >> 5) & 63) * 3 / 10) << 5) |
                                                ((c & 31) * 3 / 10));
            }
        Canvas16 c(img);
        String call = Config.beacons[myBeaconsIndex].callsign;
        call.toUpperCase();
        centered(c, "de " + call + "  595", 236, &FreeMonoBold12pt7b, 0xFFE0);
        if (timeStatus() != timeNotSet) {
            const time_t t = Utils::toLocal(now());
            char b[32];
            snprintf(b, sizeof(b), "%04d-%02d-%02d %02d:%02d %s", year(t), month(t), day(t), hour(t), minute(t), Utils::tzName());
            centered(c, b, 248, nullptr, 0xFFFF);
        }
    }

    void prepareTx() {                              // obraz do nadania w txImg (320 x 256)
        if (imgSel == 1 && myOk) {
            memcpy(txImg, myImg, (size_t)IMG_W * TX_H * 2);
        } else if (imgSel == 2 && (rxSelOk || rxHas)) {
            if (!rxSelOk) {
                fitInto(rxImg, IMG_W, rxH, rxSel, false);
                rxSelOk = true;
            }
            memcpy(txImg, rxSel, (size_t)IMG_W * TX_H * 2);
            overlay(txImg);
        } else {
            makeCard();
        }
    }

    // ------------------------------------------------------------------ nadawanie: koder (rdzen 0, zadanie radia)
    // Czas w polmikrosekundach (1 probka 16 kHz = 125): calkowite granice odcinkow, bez dryfu i bez double na rdzeniu 0.

    struct Gen {
        uint8_t  mode;
        uint32_t n;                                 // numer probki
        uint32_t segStart, segEnd;                  // polmikrosekundy
        uint8_t  stage;                             // 0 = VIS, 1 = wstep (Scottie), 2 = linie, 3 = koniec
        int      part, lineNo;
        float    f;                                 // ton (Hz) albo < 0 = skan
        int8_t   chan;                              // 0 R 1 G 2 B 3 Y 4 V (R-Y) 5 U (B-Y)
        int      row, row2;                         // wiersz (i drugi do sredniej chrominancji)
        uint32_t dur;
        uint32_t phase;                             // faza DDS
    };
    Gen gen;

    const int LINES[TXM_N] = {256, 256, 240, 128};  // PD90: pary linii

    inline void rgbAt(int row, int x, int& r, int& g8, int& b) {
        const uint16_t c = txImg[row * IMG_W + x];
        r  = ((c >> 11) & 31) * 255 / 31;
        g8 = ((c >> 5) & 63) * 255 / 63;
        b  = (c & 31) * 255 / 31;
    }

    inline float chanVal(int8_t ch, int row, int row2, int x) {     // wartosc 0-255 kanalu w punkcie
        int r, g8, b;
        rgbAt(row, x, r, g8, b);
        switch (ch) {
            case 0: return (float)r;
            case 1: return (float)g8;
            case 2: return (float)b;
            case 3: return 16.0f + (65.738f * r + 129.057f * g8 + 25.064f * b) / 256.0f;
            default: {                              // chrominancja: srednia dwoch wierszy (Robot 36 / PD)
                int r2, g2, b2;
                rgbAt(row2, x, r2, g2, b2);
                const float rr = 0.5f * (r + r2), gg = 0.5f * (g8 + g2), bb = 0.5f * (b + b2);
                if (ch == 4) return 128.0f + (112.439f * rr - 94.154f * gg - 18.285f * bb) / 256.0f;
                return 128.0f + (-37.945f * rr - 74.494f * gg + 112.439f * bb) / 256.0f;
            }
        }
    }

    inline void tone(float f, uint32_t durH) {
        gen.f = f;
        gen.chan = -1;
        gen.dur = durH;
    }

    inline void scan(int8_t ch, int row, int row2, uint32_t durH) {
        gen.f = -1.0f;
        gen.chan = ch;
        gen.row = row;
        gen.row2 = row2;
        gen.dur = durH;
    }

    int srcRow(int r) {                             // wiersz txImg dla wiersza trybu (Robot 36: 240 z 256)
        return gen.mode == TX_R36 ? (r * TX_H) / 240 : r;
    }

    bool linePart(int L, int p) {                   // odcinek p linii L; false = koniec linii
        switch (gen.mode) {
            case TX_M1:                             // sync 4,862 / 0,572 / G / 0,572 / B / 0,572 / R / 0,572 ms
                switch (p) {
                    case 0: tone(1200, 9724); return true;
                    case 1: tone(1500, 1144); return true;
                    case 2: scan(1, L, L, 292864); return true;
                    case 3: tone(1500, 1144); return true;
                    case 4: scan(2, L, L, 292864); return true;
                    case 5: tone(1500, 1144); return true;
                    case 6: scan(0, L, L, 292864); return true;
                    case 7: tone(1500, 1144); return true;
                    default: return false;
                }
            case TX_S1:                             // 1,5 / G / 1,5 / B / sync 9 / 1,5 / R ms
                switch (p) {
                    case 0: tone(1500, 3000); return true;
                    case 1: scan(1, L, L, 276480); return true;
                    case 2: tone(1500, 3000); return true;
                    case 3: scan(2, L, L, 276480); return true;
                    case 4: tone(1200, 18000); return true;
                    case 5: tone(1500, 3000); return true;
                    case 6: scan(0, L, L, 276480); return true;
                    default: return false;
                }
            case TX_R36: {                          // sync 9 / 3 / Y 88 / sep 4,5 (1500 parz., 2300 nieparz.) / 1,5 / R-Y lub B-Y 44
                const int r = srcRow(L), e = srcRow(L & ~1), o = srcRow(L | 1);
                switch (p) {
                    case 0: tone(1200, 18000); return true;
                    case 1: tone(1500, 6000); return true;
                    case 2: scan(3, r, r, 176000); return true;
                    case 3: tone((L & 1) ? 2300 : 1500, 9000); return true;
                    case 4: tone(1900, 3000); return true;
                    case 5: scan((L & 1) ? 5 : 4, e, o, 88000); return true;
                    default: return false;
                }
            }
            default: {                              // PD90: sync 20 / 2,08 / Y1 / R-Y / B-Y / Y2 po 170,24 ms
                const int r1 = 2 * L, r2 = 2 * L + 1;
                switch (p) {
                    case 0: tone(1200, 40000); return true;
                    case 1: tone(1500, 4160); return true;
                    case 2: scan(3, r1, r1, 340480); return true;
                    case 3: scan(4, r1, r2, 340480); return true;
                    case 4: scan(5, r1, r2, 340480); return true;
                    case 5: scan(3, r2, r2, 340480); return true;
                    default: return false;
                }
            }
        }
    }

    bool visPart(int p) {                           // VIS: 1900 300 / 1200 10 / 1900 300 / start 1200 30 / 7 bitow / parzystosc / stop
        const uint8_t v = TXM_VIS[gen.mode];
        if (p == 0 || p == 2) { tone(1900, 600000); return true; }
        if (p == 1) { tone(1200, 20000); return true; }
        if (p == 3 || p == 12) { tone(1200, 60000); return true; }
        if (p >= 4 && p <= 10) { tone(((v >> (p - 4)) & 1) ? 1100 : 1300, 60000); return true; }
        if (p == 11) { tone((__builtin_popcount(v) & 1) ? 1100 : 1300, 60000); return true; }     // parzystosc (even)
        return false;
    }

    bool nextSeg() {
        gen.segStart = gen.segEnd;
        for (;;) {
            if (gen.stage == 0) {
                if (visPart(gen.part)) break;
                gen.stage = gen.mode == TX_S1 ? 1 : 2;
                gen.part = 0;
                gen.lineNo = 0;
                continue;
            }
            if (gen.stage == 1) {                   // Scottie: jednorazowy sync 9 ms przed pierwsza linia
                if (gen.part == 0) { tone(1200, 18000); break; }
                gen.stage = 2;
                gen.part = 0;
                continue;
            }
            if (gen.stage == 2) {
                if (gen.lineNo >= LINES[gen.mode]) { gen.stage = 3; return false; }
                if (linePart(gen.lineNo, gen.part)) break;
                gen.lineNo++;
                gen.part = 0;
                continue;
            }
            return false;
        }
        gen.part++;
        gen.segEnd = gen.segStart + gen.dur;
        return true;
    }

    void genInit(uint8_t mode) {
        memset(&gen, 0, sizeof(gen));
        gen.mode  = mode;
        gen.stage = 0;
        gen.part  = 0;
        gen.segEnd = 0;
        nextSeg();
    }

    float genNext(void*) {                          // probka audio (-1..1) przy 16 kHz; NAN = koniec obrazu
        const uint32_t t = gen.n * 125U;            // polmikrosekundy
        while (t >= gen.segEnd)
            if (!nextSeg()) return NAN;
        float f = gen.f;
        if (gen.chan >= 0) {
            int x = (int)(((t - gen.segStart) * (uint32_t)IMG_W) / gen.dur);    // < 340480 * 320 < 2^32
            if (x > IMG_W - 1) x = IMG_W - 1;
            float v = chanVal(gen.chan, gen.row, gen.row2, x);
            v = v < 0 ? 0 : (v > 255 ? 255 : v);
            f = 1500.0f + v * (800.0f / 255.0f);
        }
        gen.phase += (uint32_t)(f * 268435.456f);   // 2^32 / 16000
        gen.n++;
        return TX_AMP * sinTab[gen.phase >> 22];
    }

    uint32_t genQuiet(void*) {                      // us stalego tonu do konca odcinka (0 = piksele) - kawalki ekranu w TX
        if (gen.chan >= 0 || gen.stage >= 3) return 0;
        const uint32_t t = gen.n * 125U;
        return t < gen.segEnd ? (gen.segEnd - t) / 2 : 0;
    }

    uint32_t genTotal(uint8_t mode) {               // probki calego nadania (VIS + linie)
        genInit(mode);
        while (nextSeg()) {}
        const uint32_t tot = gen.segStart / 125U;
        genInit(mode);
        return tot;
    }

    // ------------------------------------------------------------------ pliki: karta SD, pamiec T-Decka, JPG / BMP
    // 18.11 (uzytkownik: wgrywanie "karta oraz panel www", galeria odebranych). Karta na wspolnej szynie SPI: przy
    // odbiorze z radia szyna z RADIO70_Utils::extBusTake (luka w fonii), w galerii radio stoi. Po karcie stan ST7789
    // od nowa (pierwszy zapis po innym trybie SPI ginie - jak w Radio70).

    const char* RX_DIR = "/sstv/odebrane";
    const char* TX_DIR = "/sstv";
    const int   FS_RX_MAX = 6;                      // pamiec T-Decka: 6 ostatnich odebranych
    uint32_t    sdTriedMs = 0;
    bool        sdTried = false;
    uint32_t    rxSeq = 0;

    bool sdBegin() {                                // wolac z wolna szyna
        if (sdOk) return true;
        if (sdTried && millis() - sdTriedMs < 10000) return false;
        sdTried = true;
        sdTriedMs = millis();
        sdOk = SD.begin(BOARD_SDCARD_CS, SPI, 20000000, "/sd", 5, false);
        if (sdOk) {
            if (!SD.exists(TX_DIR)) SD.mkdir(TX_DIR);
            if (!SD.exists(RX_DIR)) SD.mkdir(RX_DIR);
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "SSTV", "karta SD %lu MB", (unsigned long)(SD.cardSize() >> 20));
        }
        return sdOk;
    }

    bool fsBusTake() { return RADIO70_Utils::extBusTake(500); }
    void fsBusGive() {
        TFTCANVAS_Utils::invalidate();
        RADIO70_Utils::extBusGive();
    }

    File openPath(const String& p, const char* m) {    // "S..." karta, "F..." pamiec T-Decka
        if (p.startsWith("S")) return sdBegin() ? SD.open(p.substring(1), m) : File();
        return SPIFFS.open(p.substring(1), m);
    }

    String baseName(const String& p) {
        const int i = p.lastIndexOf('/');
        return i >= 0 ? p.substring(i + 1) : p;
    }

    bool jpgInfo(File& f, int& w, int& h, bool& prog) {    // wymiary z naglowka SOF (i czy progresywny)
        f.seek(0);
        if (f.read() != 0xFF || f.read() != 0xD8) return false;
        for (int guard = 0; guard < 400 && f.available(); guard++) {
            int c = f.read();
            if (c != 0xFF) continue;
            int m;
            do { m = f.read(); } while (m == 0xFF);
            if (m < 0) return false;
            if (m == 0xD8 || m == 0x01 || (m >= 0xD0 && m <= 0xD7)) continue;
            const int l1 = f.read(), l2 = f.read();
            if (l1 < 0 || l2 < 0) return false;
            const int len = (l1 << 8) | l2;
            if (m >= 0xC0 && m <= 0xCF && m != 0xC4 && m != 0xC8 && m != 0xCC) {
                f.read();
                const int h1 = f.read(), h2 = f.read(), w1 = f.read(), w2 = f.read();
                h = (h1 << 8) | h2;
                w = (w1 << 8) | w2;
                prog = (m == 0xC2 || m == 0xC6 || m == 0xCA || m == 0xCE);
                return true;
            }
            f.seek(f.position() + len - 2);
        }
        return false;
    }

    struct JCtx { File* f; uint16_t* mid; int w, h; };

    size_t jpgRead(void* arg, size_t index, uint8_t* buf, size_t len) {
        File* f = ((JCtx*)arg)->f;
        if (!buf) {
            f->seek(index + len);
            return len;
        }
        if ((size_t)f->position() != index) f->seek(index);
        return f->read(buf, len);
    }

    bool jpgWrite(void* arg, uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint8_t* data) {
        if (!data) return true;                     // poczatek / koniec obrazu
        JCtx* j = (JCtx*)arg;
        for (int yy = 0; yy < h; yy++) {
            const int oy = y + yy;
            if (oy >= j->h) break;
            const uint8_t* p = data + (size_t)yy * w * 3;
            uint16_t* o = j->mid + (size_t)oy * j->w;
            for (int xx = 0; xx < w; xx++, p += 3) {
                const int ox = x + xx;
                if (ox < j->w) o[ox] = rgb565(p[0], p[1], p[2]);
            }
        }
        return true;
    }

    bool loadJpg(File& f, uint16_t* out, bool crop, String& err) {
        int w = 0, h = 0;
        bool prog = false;
        if (!jpgInfo(f, w, h, prog) || w <= 0 || h <= 0) {
            err = "to nie jest JPG";
            return false;
        }
        if (prog) {
            err = "JPG progresywny - zapisz jako zwykly";
            return false;
        }
        int sc = 0;                                 // dekoder zmniejsza 1/2/4/8 (do >= 320 x 256)
        while (sc < 3 && (w >> (sc + 1)) >= IMG_W && (h >> (sc + 1)) >= TX_H) sc++;
        const int ow = (w + (1 << sc) - 1) >> sc, oh = (h + (1 << sc) - 1) >> sc;
        uint16_t* mid = (uint16_t*)heap_caps_malloc((size_t)ow * oh * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!mid) {
            err = "za malo pamieci";
            return false;
        }
        memset(mid, 0, (size_t)ow * oh * 2);
        JCtx j = {&f, mid, ow, oh};
        f.seek(0);
        const esp_err_t e = esp_jpg_decode(f.size(), (jpg_scale_t)sc, jpgRead, jpgWrite, &j);
        if (e != ESP_OK) {
            free(mid);
            err = "blad dekodowania JPG";
            return false;
        }
        fitInto(mid, ow, oh, out, crop);
        free(mid);
        return true;
    }

    inline uint32_t rd32(const uint8_t* p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }

    bool loadBmp(File& f, uint16_t* out, bool crop, String& err) {   // BMP 24 / 32 bit bez kompresji
        uint8_t hd[54];
        f.seek(0);
        if (f.read(hd, 54) != 54 || hd[0] != 'B' || hd[1] != 'M') {
            err = "to nie jest BMP";
            return false;
        }
        const uint32_t off = rd32(hd + 10);
        const int32_t w = (int32_t)rd32(hd + 18);
        int32_t h = (int32_t)rd32(hd + 22);
        const int bpp = hd[28] | (hd[29] << 8);
        const uint32_t comp = rd32(hd + 30);
        const bool topDown = h < 0;
        if (h < 0) h = -h;
        if (w <= 0 || h <= 0 || (bpp != 24 && bpp != 32) || (comp != 0 && comp != 3)) {
            err = "BMP: tylko 24/32 bit";
            return false;
        }
        const uint32_t stride = ((uint32_t)w * (bpp / 8) + 3) & ~3u;
        int x0 = 0, y0 = 0, cw = w, ch = h;
        if (crop) {
            if ((long)w * TX_H > (long)h * IMG_W) {
                cw = (int)((long)h * IMG_W / TX_H);
                x0 = (w - cw) / 2;
            } else {
                ch = (int)((long)w * TX_H / IMG_W);
                y0 = (h - ch) / 2;
            }
        }
        uint8_t* row = (uint8_t*)heap_caps_malloc(stride, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!row) {
            err = "za malo pamieci";
            return false;
        }
        for (int ty = 0; ty < TX_H; ty++) {
            const int sy = y0 + (int)((long)ty * ch / TX_H);
            const int fr = topDown ? sy : (h - 1 - sy);
            f.seek(off + (uint32_t)fr * stride);
            f.read(row, stride);
            for (int tx = 0; tx < IMG_W; tx++) {
                const uint8_t* p = row + (size_t)(x0 + (int)((long)tx * cw / IMG_W)) * (bpp / 8);
                out[ty * IMG_W + tx] = rgb565(p[2], p[1], p[0]);
            }
        }
        free(row);
        return true;
    }

    bool loadImage(const String& p, uint16_t* out, bool crop, String& err) {
        File f = openPath(p, "r");
        if (!f) {
            err = "nie mozna otworzyc";
            return false;
        }
        String l = p;
        l.toLowerCase();
        const bool ok = l.endsWith(".bmp") ? loadBmp(f, out, crop, err) : loadJpg(f, out, crop, err);
        f.close();
        return ok;
    }

    size_t jpgOut(void* arg, size_t index, const void* data, size_t len) {
        (void)index;
        return ((File*)arg)->write((const uint8_t*)data, len);
    }

    struct JpgBuf {                                 // 23.11: JPG najpierw do PSRAM, potem zapis z kontrola (fs_check.h)
        uint8_t* b = nullptr;
        size_t   len = 0, cap = 0;
        bool     over = false;
        ~JpgBuf() { heap_caps_free(b); }
    };

    size_t jpgOutBuf(void* arg, size_t index, const void* data, size_t len) {
        (void)index;
        JpgBuf& o = *(JpgBuf*)arg;
        if (o.len + len > o.cap) {
            size_t nc = o.cap ? o.cap * 2 : 65536;
            while (nc < o.len + len) nc *= 2;
            uint8_t* nb = nc <= 1048576 ? (uint8_t*)heap_caps_realloc(o.b, nc, MALLOC_CAP_SPIRAM) : nullptr;
            if (!nb) {
                o.over = true;
                return 0;
            }
            o.b = nb;
            o.cap = nc;
        }
        memcpy(o.b + o.len, data, len);
        o.len += len;
        return len;
    }

    bool encodeJpg(const uint16_t* img, int w, int h, JpgBuf& out) {
        uint16_t* tmp = (uint16_t*)heap_caps_malloc((size_t)w * h * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!tmp) return false;
        for (int i = 0; i < w * h; i++) tmp[i] = jpgSwap ? (uint16_t)((img[i] >> 8) | (img[i] << 8)) : img[i];
        const bool ok = fmt2jpg_cb((uint8_t*)tmp, (size_t)w * h * 2, (uint16_t)w, (uint16_t)h, PIXFORMAT_RGB565, 85, jpgOutBuf, &out);
        free(tmp);
        return ok && !out.over && out.len > 0;
    }

    bool writeJpg(File& f, const uint16_t* img, int w, int h) {
        uint16_t* tmp = (uint16_t*)heap_caps_malloc((size_t)w * h * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!tmp) return false;
        for (int i = 0; i < w * h; i++) tmp[i] = jpgSwap ? (uint16_t)((img[i] >> 8) | (img[i] << 8)) : img[i];
        const bool ok = fmt2jpg_cb((uint8_t*)tmp, (size_t)w * h * 2, (uint16_t)w, (uint16_t)h, PIXFORMAT_RGB565, 85, jpgOut, &f);
        free(tmp);
        return ok;
    }

    const char* modeShort(e_mode m) {
        static const char* const N[] = {"M1", "M2", "S1", "S2", "SDX", "PD50", "PD90", "PD120", "PD180", "SC60", "SC120",
                                        "SC180", "R24", "R36", "R72", "BW8", "BW12"};
        return (unsigned)m < sizeof(N) / sizeof(N[0]) ? N[m] : "X";
    }

    void fsRxPrune() {                              // 23.11: pamiec T-Decka - FS_RX_MAX najnowszych odebranych (numer w nazwie)
        std::vector<std::pair<uint32_t, String>> v;
        File root = SPIFFS.open("/");
        if (!root) return;
        File e = root.openNextFile();
        while (e) {
            const String p = e.path();
            if (p.startsWith("/sstvrx_")) v.push_back({(uint32_t)strtoul(p.c_str() + 8, nullptr, 10), p});
            e.close();
            e = root.openNextFile();
        }
        root.close();
        if ((int)v.size() <= FS_RX_MAX) return;
        std::sort(v.begin(), v.end(), [](const std::pair<uint32_t, String>& a, const std::pair<uint32_t, String>& b) {
            return a.first > b.first;
        });
        for (size_t i = FS_RX_MAX; i < v.size(); i++) SPIFFS.remove(v[i].second);
    }

    void saveRx() {                                 // odebrany obraz: JPG na karcie (/sstv/odebrane) albo w pamieci T-Decka
        if (!rxImg || !rxSel) return;
        const int lh = logicalH(rxMode);
        const int step = lh ? rxH / lh : 1;
        uint16_t* img = (uint16_t*)heap_caps_malloc((size_t)IMG_W * lh * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!img) return;
        for (int r = 0; r < lh; r++) memcpy(img + r * IMG_W, rxImg + (size_t)(r * step) * IMG_W, IMG_W * 2);
        fitInto(img, IMG_W, lh, rxSel, false);      // ostatni odebrany = do odpowiedzi z nakladka
        rxSelOk = true;
        // 23.11 (uzytkownik: "SSTV odebrane - numeruj zdjecia data i godzina, a jesli jej nie ma to numerkami. Zawsze
        // inne"): numer (NVS "sstv"/"rxs") rosnie przy KAZDYM zapisie - karta i pamiec, tez po restarcie (wczesniej bez
        // czasu nazwa z sekund od startu = mogla sie powtorzyc i nadpisac obraz). Z czasem: data i godzina, bez: numer.
        rxSeq++;
        {
            Preferences p;
            if (p.begin("sstv", false)) {
                p.putUInt("rxs", rxSeq);
                p.end();
            }
        }
        const bool hasTime = timeStatus() != timeNotSet;
        const time_t lt = hasTime ? Utils::toLocal(now()) : 0;
        char base[40];
        if (hasTime) snprintf(base, sizeof(base), "%02d%02d%02d_%02d%02d%02d_%s", year(lt) % 100, month(lt), day(lt), hour(lt),
                              minute(lt), second(lt), modeShort(rxMode));
        else snprintf(base, sizeof(base), "nr%05lu_%s", (unsigned long)rxSeq, modeShort(rxMode));
        String name = String(base) + ".jpg";        // nazwa pliku (karta) / do zapisu na komputerze (strona WWW)
        String webName;                             // dla /sstv-file?k=rx
        bool ok = false;
        String where;
        JpgBuf jb;
        const bool enc = encodeJpg(img, IMG_W, lh, jb);
        int tries = 0;
        if (enc && fsBusTake()) {
            if (sdBegin()) {
                String path = String(RX_DIR) + "/" + name;
                for (int k = 2; k < 100 && SD.exists(path); k++) {      // zawsze inna nazwa (np. zegar cofniety)
                    name = String(base) + "_" + String(k) + ".jpg";
                    path = String(RX_DIR) + "/" + name;
                }
                ok = fsWriteChecked(SD, path, jb.b, jb.len, 3, &tries);
                if (ok) {
                    where = "karta";
                    webName = name;
                }
            }
            fsBusGive();
        }
        if (!ok && SPIFFS.totalBytes() - SPIFFS.usedBytes() > 90000) {   // bez karty: pamiec T-Decka (bez szyny SPI)
            // pamiec: numer na poczatku (kolejnosc, sprzatanie 6 najnowszych), potem data i godzina - nazwa max 31 znakow
            char fn[40];
            if (hasTime) snprintf(fn, sizeof(fn), "/sstvrx_%05lu_%02d%02d%02d_%02d%02d.jpg", (unsigned long)rxSeq, year(lt) % 100,
                                  month(lt), day(lt), hour(lt), minute(lt));
            else snprintf(fn, sizeof(fn), "/sstvrx_%05lu.jpg", (unsigned long)rxSeq);
            ok = enc && strlen(fn) <= 31 && fsWriteChecked(SPIFFS, fn, jb.b, jb.len, 3, &tries);
            if (ok) {
                where = "pamiec";
                webName = fn + 8;                   // po "/sstvrx_" (jak lista /sstv-list)
            }
            fsRxPrune();
        }
        free(img);
        #ifdef HAS_WEBAPP
            if (ok) WEBAPP_Utils::sstvNew(webName, name);
        #endif
        note(ok ? "zapisano obraz (" + where + ")" : String("obraz bez zapisu (brak miejsca)"));
        if (screen == SCR_MAIN && !txOn && !fullView) {
            drawHelp();
            sendRows(HELP_Y, 240);
        }
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "SSTV", "zapis %s: %s %s (%u B, prob %d)", name.c_str(),
                   ok ? where.c_str() : "NIE", webName.c_str(), (unsigned)jb.len, tries);
    }

    // ------------------------------------------------------------------ galeria: moje obrazy (M) / odebrane (G)

    struct GItem { String path; uint32_t size; };
    std::vector<GItem> gal;
    uint8_t     galKind = 0;                        // 0 = moje obrazy (do nadania), 1 = odebrane
    int         galSel = 0;
    bool        galPv = false;
    String      galErr;
    uint32_t    galDelMs = 0;

    bool imgFile(const String& n, bool rx) {
        String l = n;
        l.toLowerCase();
        if (rx) return l.endsWith(".jpg");
        return l.endsWith(".jpg") || l.endsWith(".jpeg") || l.endsWith(".bmp");
    }

    void galBuild() {
        gal.clear();
        if (sdBegin()) {
            File d = SD.open(galKind ? RX_DIR : TX_DIR);
            if (d && d.isDirectory()) {
                File e = d.openNextFile();
                while (e) {
                    if (!e.isDirectory() && imgFile(e.name(), galKind)) gal.push_back({"S" + String(e.path()), (uint32_t)e.size()});
                    e.close();
                    e = d.openNextFile();
                }
            }
            if (d) d.close();
        }
        File root = SPIFFS.open("/");
        if (root) {
            File e = root.openNextFile();
            while (e) {
                const String p = e.path();
                if (p.startsWith(galKind ? "/sstvrx_" : "/sstvtx_")) gal.push_back({"F" + p, (uint32_t)e.size()});
                e.close();
                e = root.openNextFile();
            }
            root.close();
        }
        std::sort(gal.begin(), gal.end(), [](const GItem& a, const GItem& b) {
            return galKind ? baseName(a.path) > baseName(b.path) : baseName(a.path) < baseName(b.path);
        });
        if (galSel >= (int)gal.size()) galSel = gal.empty() ? 0 : (int)gal.size() - 1;
    }

    void galLoad() {
        galPv = false;
        galErr = "";
        if (gal.empty()) return;
        String err;
        galPv = loadImage(gal[galSel].path, pvImg, galKind == 0, err);
        if (!galPv) galErr = err;
    }

    void drawGal() {
        TFTCANVAS_Utils::clear();
        g().fillRect(0, 0, 320, TOP_H, C_TOP);
        String t = galKind ? "ODEBRANE " : "MOJE OBRAZY ";
        t += gal.empty() ? String("(brak)") : String(galSel + 1) + "/" + String(gal.size());
        txt(4, 14, t, 0xFFFF, 1);
        uint16_t* fb = TFTCANVAS_Utils::frame();
        const int w = 247, h = 198;
        if (galPv && fb) {
            for (int j = 0; j < h; j++)
                for (int x = 0; x < w; x++) fbPut(fb, x, TOP_H + j, pvImg[((j * TX_H) / h) * IMG_W + (x * IMG_W) / w]);
        } else {
            g().fillRect(0, TOP_H, w, h, C_AREA);
            txt(8, 90, gal.empty() ? String(galKind ? "brak odebranych obrazow" : "brak plikow") : galErr, 0xFFFF, 0);
            if (gal.empty() && !galKind) {
                txt(8, 108, "karta: folder /sstv (JPG, BMP)", C_DIM, 0);
                txt(8, 120, "panel WWW: 192.168.4.1/sstv", C_DIM, 0);
            }
        }
        const int x = AREA_W + 4;
        int y = TOP_H + 4;
        if (!gal.empty()) {
            const String n = baseName(gal[galSel].path);
            for (int i = 0; i < (int)n.length() && y < TOP_H + 60; i += 11, y += 11) txt(x, y, n.substring(i, i + 11), 0xFFFF, 0);
            y += 4;
            txt(x, y, gal[galSel].path.startsWith("S") ? "karta" : "pamiec", C_DIM, 0);
            txt(x, y + 11, String((gal[galSel].size + 512) / 1024) + " KB", C_DIM, 0);
        }
        txt(x, HELP_Y - 24, sdOk ? "karta: jest" : "karta: brak", C_DIM, 0);
        g().fillRect(0, HELP_Y, 320, 240 - HELP_Y, C_HELP);
        txt(2, HELP_Y + 2, galKind ? "A/D wybor  ENTER = odpowiedz z nakladka" : "A/D wybor  ENTER = nadawaj ten obraz", 0xFFFF, 0);
        txt(2, HELP_Y + 13, msgOr("K kasuj (2x)  Q powrot"), 0xFFFF, 0);
    }

    bool sourceStart();

    void galOpen(uint8_t kind) {
        RADIO70_Utils::extEnd();                    // galeria: radio stoi (szyna wolna dla karty)
        galKind = kind;
        galSel = 0;
        galDelMs = 0;
        screen = SCR_GAL;
        TFTCANVAS_Utils::invalidate();
        galBuild();
        galLoad();
        drawGal();
        TFTCANVAS_Utils::push();
    }

    void galClose() {
        screen = SCR_MAIN;
        TFTCANVAS_Utils::invalidate();
        resetDecoder();
        if (!sourceStart()) note(src ? "blad mikrofonu" : "blad odbiornika");
        redrawAll();
    }

    void keyGal(char k) {
        switch (k) {
            // 23.11 (uzytkownik: "wybor zdjec w moje obrazy niech chodzi na A/D nie na W/S"): A/D (obie galerie - ten sam
            // ekran); kulka gora/dol tez, kulka w lewo = powrot, w prawo = wybierz (bez zmian)
            case 'a': case 'A': case (char)181:
                if (!gal.empty()) {
                    galSel = (galSel + (int)gal.size() - 1) % (int)gal.size();
                    galLoad();
                }
                break;
            case 'd': case 'D': case (char)182:
                if (!gal.empty()) {
                    galSel = (galSel + 1) % (int)gal.size();
                    galLoad();
                }
                break;
            case 13: case (char)183:
                if (galPv) {
                    if (galKind == 0) {
                        memcpy(myImg, pvImg, (size_t)IMG_W * TX_H * 2);
                        myOk = true;
                        myPath = gal[galSel].path;
                        imgSel = 1;
                        note("do nadania: " + baseName(myPath));
                    } else {
                        memcpy(rxSel, pvImg, (size_t)IMG_W * TX_H * 2);
                        rxSelOk = true;
                        imgSel = 2;
                        note("odpowiedz z nakladka: " + baseName(gal[galSel].path));
                    }
                    galClose();
                    return;
                }
                break;
            case 'k': case 'K':
                if (gal.empty()) break;
                if (galDelMs && millis() - galDelMs < 3000) {
                    const String p = gal[galSel].path;
                    if (p.startsWith("S")) SD.remove(p.substring(1));
                    else SPIFFS.remove(p.substring(1));
                    if (p == myPath) {
                        myPath = "";
                        myOk = false;
                        if (imgSel == 1) imgSel = 0;
                    }
                    galDelMs = 0;
                    note("usunieto " + baseName(p));
                    galBuild();
                    galLoad();
                } else {
                    galDelMs = millis();
                    note("K jeszcze raz = kasuj ten obraz");
                }
                break;
            case 'q': case 'Q': case 27: case 8: case (char)180:
                galClose();
                return;
            default:
                return;
        }
        drawGal();
        TFTCANVAS_Utils::push();
    }

    // ------------------------------------------------------------------ zrodlo (odbiornik / mikrofon) i nadawanie

    bool sourceStart() {
        const bool ok = RADIO70_Utils::extBegin(freqHz, wIdx, pwrDbm, vol, src);
        RADIO70_Utils::extSetSql(sqDbm);
        return ok;
    }

    void startTx() {
        if (txOn) return;
        prepareTx();
        if (src == 1) {                             // nadawanie zawsze przez nadajnik: na czas TX odbiornik zamiast mikrofonu
            RADIO70_Utils::extEnd();
            const bool okTx = RADIO70_Utils::extBegin(freqHz, wIdx, pwrDbm, vol, 0);
            RADIO70_Utils::extSetSql(sqDbm);
            if (!okTx) {
                RADIO70_Utils::extBegin(freqHz, wIdx, pwrDbm, vol, 1);
                note("blad nadajnika");
                redrawAll();
                return;
            }
            txFromMic = true;
        }
        txOn = true;
        txTotalN = genTotal(txm);
        drawTx();
        RADIO70_Utils::extPushAll();
        genInit(txm);
        if (!RADIO70_Utils::extTx(genNext, nullptr, genQuiet)) {
            txOn = false;
            note("nadawanie nie ruszylo");
            redrawAll();
            return;
        }
        txStartMs = millis();
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "SSTV", "nadawanie %s, %s, %.5f MHz, %d dBm", TXM_NAME[txm],
                   imgSel == 0 ? "plansza" : (imgSel == 1 ? "moj obraz" : "odebrany z nakladka"), freqHz / 1e6, (int)pwrDbm);
    }

    void txFinished() {
        txOn = false;
        const bool full = RADIO70_Utils::extTxDone();
        const uint32_t s = (millis() - txStartMs) / 1000;
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "SSTV", "nadawanie %s po %u s", full ? "zakonczone" : "przerwane",
                   (unsigned)s);
        #ifdef DEV_DIAG
            Serial.printf("#SSTVTXEND %d %u s\n", full ? 1 : 0, (unsigned)s);
        #endif
        if (txFromMic) {
            RADIO70_Utils::extEnd();
            RADIO70_Utils::extBegin(freqHz, wIdx, pwrDbm, vol, 1);
            txFromMic = false;
        }
        resetDecoder();                             // wlasny sygnal w odbiorniku nie zostaje w dekoderze
        note(full ? "wyslano obraz" : "nadawanie przerwane");
        redrawAll();
        RADIO70_Utils::extBeep(880, 300);           // 18.11: sygnal - koniec nadawania
    }

    // ------------------------------------------------------------------ klawisze

    bool isActive() {
        return active;
    }

    void joystick(char key) {
        const uint8_t n = (uint8_t)((joyH + 1) & 7);
        if (n != joyT) {
            joyQ[joyH] = key;
            joyH = n;
        }
    }

    bool sideDirty = false, helpDirty = false;      // 20.11: kolumna ustawien / dolny pasek do narysowania w loop()

    void retune() {
        RADIO70_Utils::extTune(freqHz, wIdx);
        sideDirty = true;
    }

    void keyFreq(char c) {
        if (c == 13) {
            const double v = freqBuf.toDouble();
            if (v >= 430.0 && v <= 447.0) {
                freqHz = (uint32_t)llround(v * 1e6);
                RADIO70_Utils::extTune(freqHz, wIdx);
            } else {
                note("zla czestotliwosc (430-447 MHz)");
            }
            screen = SCR_MAIN;
            redrawAll();
            return;
        }
        if (c == 'q' || c == 'Q' || c == 27 || (c == 8 && !freqBuf.length())) {
            screen = SCR_MAIN;
            redrawAll();
            return;
        }
        if (c == 'm' || c == 'M') {                 // 20.11: pamieci Radio70
            screen = SCR_MEM;
            redrawAll();
            return;
        }
        if (c == 8) {
            freqBuf.remove(freqBuf.length() - 1);
        } else if (((c >= '0' && c <= '9') || c == '.' || c == ',') && freqBuf.length() < 10) {
            freqBuf += (c == ',') ? '.' : c;
        }
        redrawAll();
    }

    void keyMem(char c) {                           // 20.11: lista pamieci Radio70
        const int N = RADIO70_Utils::memCount();
        switch (c) {
            case 'w': case 'W': case (char)181: memSel = (memSel + N - 1) % N; break;
            case 's': case 'S': case (char)182: memSel = (memSel + 1) % N; break;
            case 13: case 'd': case 'D': case (char)183: {
                uint32_t hz = 0;
                uint8_t w = 1;
                String nm;
                if (!RADIO70_Utils::memEntry(memSel, hz, w, nm)) {
                    note(nm + ": pusta pozycja");
                    break;
                }
                if (hz < F_MIN || hz > F_MAX) {
                    note(nm + ": poza 430-447 MHz");
                    break;
                }
                freqHz = hz;
                wIdx   = (w == 2 || w == 4 || w == 5) ? 2 : 1;      // SSTV: 12,5 albo 25 kHz (15/20 -> 25, 6,25/9 -> 12,5)
                RADIO70_Utils::extTune(freqHz, wIdx);
                note(nm + " " + mhz(freqHz) + " MHz");
                screen = SCR_MAIN;
                break;
            }
            case 'q': case 'Q': case 27: case 8: case 'a': case 'A': case (char)180:
                screen = SCR_FREQ;
                break;
            default:
                return;
        }
        redrawAll();
    }

    void processKey(char key) {
        if (!active) return;
        if (startReq) {
            if (key == 'q' || key == 'Q' || key == 27 || key == 8) exit();
            return;
        }
        if (txOn) {                                 // w czasie nadawania: tylko przerwanie
            if (key == ' ' || key == 'q' || key == 'Q' || key == 27 || key == 8) RADIO70_Utils::extTxStop();
            return;
        }
        if (screen == SCR_INFO) {
            screen = SCR_MAIN;
            redrawAll();
            return;
        }
        if (screen == SCR_FREQ) {
            keyFreq(key);
            return;
        }
        if (screen == SCR_MEM) {
            keyMem(key);
            return;
        }
        if (screen == SCR_GAL) {
            keyGal(key);
            return;
        }
        switch (key) {
            case ' ': startTx(); return;
            case 'm': case 'M': galOpen(0); return;     // 18.11: moje obrazy (karta /sstv, panel WWW)
            case 'g': case 'G': galOpen(1); return;     // 18.11: galeria odebranych
            case 'q': case 'Q': case 27: case 8: exit(); return;
            case 't': case 'T': txm = (uint8_t)((txm + 1) % TXM_N); break;
            case 'n': case 'N':                     // plansza -> moj obraz -> odebrany z nakladka (tylko dostepne)
                for (int k = 0; k < 3; k++) {
                    imgSel = (uint8_t)((imgSel + 1) % 3);
                    if (imgSel == 0 || (imgSel == 1 && myOk) || (imgSel == 2 && (rxSelOk || rxHas))) break;
                }
                note(imgSel == 0 ? "nadam: plansze" : (imgSel == 1 ? "nadam: moj obraz" : "nadam: odebrany z nakladka"));
                helpDirty = true;
                break;
            case 'z': case 'Z':
                RADIO70_Utils::extEnd();
                src = (uint8_t)(src ^ 1);
                resetDecoder();
                TFTCANVAS_Utils::invalidate();      // po ruchu radia na szynie (szyna wolna, PRZED startem zrodla)
                if (!sourceStart()) note(src ? "blad mikrofonu" : "blad odbiornika");
                redrawAll();
                return;
            case 'w': case 'W': case (char)181:
                if (freqHz + F_STEP <= F_MAX) freqHz += F_STEP;
                retune();
                return;
            case 's': case 'S': case (char)182:
                if (freqHz - F_STEP >= F_MIN) freqHz -= F_STEP;
                retune();
                return;
            case 'f': case 'F':
                freqBuf = "";
                screen = SCR_FREQ;
                redrawAll();
                return;
            case 'x': case 'X':
                wIdx = wIdx == 1 ? 2 : 1;
                retune();
                return;
            case 'o': case 'O': if (pwrDbm > -9) pwrDbm--; RADIO70_Utils::extSetPwr(pwrDbm); break;
            case 'p': case 'P': if (pwrDbm < 22) pwrDbm++; RADIO70_Utils::extSetPwr(pwrDbm); break;
            case 'h': case 'H': if (vol > 0) vol--; RADIO70_Utils::extSetVol(vol); break;
            case 'd': case 'D':                     // 21.11 (uzytkownik): SQL A wyzej / D nizej jak w APRS 2m (K/L tez)
            case 'k': case 'K':                     // 18.11: SQL nizej (-130 = otwarta) / wyzej
                if (sqDbm > -130) sqDbm--;
                RADIO70_Utils::extSetSql(sqDbm);
                topMs = 0;                          // 20.11: kreska SQL na pasku przy najblizszym odswiezeniu (bez rysowania
                break;                              // w trakcie wysylki)
            case 'a': case 'A':
            case 'l': case 'L':
                if (sqDbm < -40) sqDbm++;
                RADIO70_Utils::extSetSql(sqDbm);
                topMs = 0;
                break;
            case 'j': case 'J': if (vol < 10) vol++; RADIO70_Utils::extSetVol(vol); break;
            case 'v': case 'V': case (char)183:
                fullView = !fullView;
                redrawAll();
                return;
            case 'c': case 'C':
                rxHas = false;
                rxSt = RS_WAIT;
                rxDone = 0;
                resetDecoder();
                drawImgArea();
                drawTop();
                sendRows(0, HELP_Y);
                return;
            case 'i': case 'I':
                screen = SCR_INFO;
                redrawAll();
                return;
            case (char)180: exit(); return;
            default: return;
        }
        sideDirty = true;                           // ustawienie z prawej kolumny (20.11: rysuje loop() przy wolnej wysylce)
    }

    // ------------------------------------------------------------------ wejscie / wyjscie / petla

    void enterSat(uint32_t hz, uint8_t w) {
        if (active) return;
        satMode = true;
        satHz = hz;
        satW = (w == 1 || w == 2) ? w : 2;
        enter();
    }

    void enter() {
        if (active) return;
        enterMs     = millis();
        active      = true;
        startReq    = true;                         // start w nastepnym obiegu petli (jak Radio70)
        screen      = SCR_MAIN;
        fullView    = false;
        txOn        = false;
        msg         = "";
        menuDisplay = 0;
    }

    void start() {
        startReq = false;
        if (!loaded) {
            loadSettings();
            loaded = true;
        }
        if (satMode) {                              // odbior z satelity: kopia nastaw, potem czestotliwosc satelity
            bkF = freqHz;
            bkW = wIdx;
            bkSrc = src;
            bkSq = sqDbm;
            freqHz = satHz;
            wIdx = satW;
            src = 0;
            sqDbm = -130;                           // sygnal slaby i zmienny: blokada otwarta
            satTuned = satHz;
            satTickMs = satNoteMs = 0;
        }
        if (!rxImg) rxImg = (uint16_t*)heap_caps_malloc((size_t)IMG_W * RX_MAXH * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!txImg) txImg = (uint16_t*)heap_caps_malloc((size_t)IMG_W * TX_H * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!dec) dec = new c_sstv_decoder((float)FS);
        const size_t isz = (size_t)IMG_W * TX_H * 2;
        if (!myImg) myImg = (uint16_t*)heap_caps_malloc(isz, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!rxSel) rxSel = (uint16_t*)heap_caps_malloc(isz, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!pvImg) pvImg = (uint16_t*)heap_caps_malloc(isz, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!rxImg || !txImg || !dec || !myImg || !rxSel || !pvImg) {
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_ERROR, "SSTV", "brak pamieci");
            active = false;
            return;
        }
        if (!sinOk) {
            for (int i = 0; i < 1024; i++) sinTab[i] = sinf(6.2831853f * i / 1024.0f);
            sinOk = true;
        }
        resetDecoder();
        {
            Preferences p;
            if (p.begin("sstv", true)) {
                rxSeq = p.getUInt("rxs", 0);
                p.end();
            }
        }
        if (!myOk && myPath.length()) {             // wybrany moj obraz (szyna wolna: radio jeszcze w LoRa)
            String e;
            myOk = loadImage(myPath, myImg, true, e);
            if (!myOk) {
                logger.log(logging::LoggerLevel::LOGGER_LEVEL_WARN, "SSTV", "moj obraz %s: %s", myPath.c_str(), e.c_str());
                if (imgSel == 1) imgSel = 0;
            }
        } else if (imgSel == 1 && !myOk) {
            imgSel = 0;
        }
        TFTCANVAS_Utils::invalidate();              // szyna wolna: radio jeszcze w LoRa
        drawMain();
        TFTCANVAS_Utils::push();
        #ifdef HAS_APRS2                            // 21.11: dekoder APRS w tle na tej samej fonii (do modulu APRS 2m)
            #ifdef HAS_SAT
                APRS2_Utils::bgBegin(satMode ? APRS2_Utils::SRC_SAT : APRS2_Utils::SRC_SSTV, satMode ? SAT_Utils::trackName() : "SSTV");
            #else
                APRS2_Utils::bgBegin(APRS2_Utils::SRC_SSTV, "SSTV");
            #endif
            bgSeen = 0;
        #endif
        if (!sourceStart()) {
            note(src ? "blad mikrofonu" : "blad odbiornika");
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_ERROR, "SSTV", "zrodlo nie ruszylo");
        }
        topMs = millis();
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "SSTV", "SSTV wlaczone (%s, %.5f MHz)", src ? "mikrofon" : "odbiornik",
                   freqHz / 1e6);
        #ifdef DEV_DIAG
            Serial.printf("#SSTVSTART %lu ms od klawisza\n", (unsigned long)(millis() - enterMs));
        #endif
    }

    void exit() {
        if (!active) return;
        if (startReq) {
            startReq = false;
            active   = false;
            menuDisplay = 0;
            if (satMode) {                          // 20.11: Q przed startem - tryb satelity nie zostaje na nastepne wejscie
                satMode = false;
                #ifdef HAS_SAT
                    SAT_Utils::trackEnd();
                    SAT_Utils::resumeDetail();
                #endif
            }
            return;
        }
        if (txOn) {
            RADIO70_Utils::extTxStop();
            const uint32_t t0 = millis();
            while (RADIO70_Utils::extTxBusy() && millis() - t0 < 500) delay(5);
            txOn = false;
        }
        RADIO70_Utils::extEnd();
        #ifdef HAS_APRS2
            APRS2_Utils::bgEnd();
        #endif
        txFromMic = false;
        saveSettings();
        const bool wasSat = satMode;
        (void)wasSat;
        if (satMode) {                              // przywrocenie nastaw uzytkownika (w RAM)
            freqHz = bkF;
            wIdx = bkW;
            src = bkSrc;
            sqDbm = bkSq;
            satMode = false;
            #ifdef HAS_SAT
                SAT_Utils::trackEnd();
            #endif
        }
        active      = false;
        menuDisplay = 0;
        TFTCANVAS_Utils::invalidate();
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "SSTV", "SSTV wylaczone");
        #ifdef HAS_SAT
            if (wasSat) SAT_Utils::resumeDetail();  // 20.11: powrot do szczegolow satelity (nie na ekran glowny)
        #endif
    }

    void loop() {
        if (!active) return;
        if (startReq) {
            start();
            return;
        }
        while (joyT != joyH) {
            const char k = joyQ[joyT];
            joyT = (uint8_t)((joyT + 1) & 7);
            processKey(k);
            if (!active) return;
        }
        #ifdef HAS_SAT
            if (satMode && !txOn && millis() - satTickMs > 500) {     // Doppler: strojenie co 0,5 s (zmiana >= 250 Hz)
                satTickMs = millis();
                uint32_t hz;
                if (SAT_Utils::trackHz(hz)) {
                    if (labs((long)hz - (long)satTuned) >= 500) {   // 21.11: miekko (bez przycinania), od 500 Hz
                        RADIO70_Utils::extTuneDoppler(hz);
                        satTuned = hz;
                    }
                    if (freqHz / 100 != hz / 100) {      // 21.11 (uzytkownik): czestotliwosc na ekranie zmienia sie na zywo
                        freqHz = hz;
                        sideDirty = true;
                    }
                    if (millis() - satNoteMs > 2500) {
                        satNoteMs = millis();
                        note(SAT_Utils::trackText());
                        helpDirty = true;           // pasek dolny z elewacja / Dopplerem
                    }
                }
            }
        #endif
        if (txOn) {                                 // nadawanie: odliczanie i pasek (kawalki ekranu w stalych tonach)
            if (!RADIO70_Utils::extTxBusy()) {
                txFinished();
                return;
            }
            if (millis() - topMs > 200) {
                topMs = millis();
                const uint32_t n = gen.n;
                const uint32_t left = n < txTotalN ? txTotalN - n : 0;
                const int sec = (int)((left + FS - 1) / FS);
                if (sec != txShownSec) {
                    txShownSec = sec;
                    drawTxCount(sec);
                    RADIO70_Utils::extRect(TXC_X0, TXC_X1, TXC_Y0, TXC_Y1);
                }
                (void)txShownW;
                // znacznik nadawanej linii na podgladzie (czerwony pas 2 px) + licznik linii
                const int ln = gen.stage == 2 ? gen.lineNo : -1;
                if (ln != txShownLine && txImg) {
                    txShownLine = ln;
                    const int lines = (txm == TX_R36) ? 240 : 256;
                    const int row = (txm == TX_PD90) ? 2 * ln : ln;
                    uint16_t* fb = TFTCANVAS_Utils::frame();
                    int j = ln >= 0 ? row * PV_H / lines : -1;
                    if (j > PV_H - 2) j = PV_H - 2;
                    if (fb && j != txMarkJ) {       // przesuniecie paska: stare wiersze z obrazu, nowe na czerwono -
                        int y0 = TOP_H + PV_H, y1 = TOP_H;  // jeden prostokat obejmujacy oba polozenia (zawsze 2 px)
                        if (txMarkJ >= 0) {
                            for (int jj = txMarkJ; jj < txMarkJ + 2 && jj < PV_H; jj++)
                                for (int xx = 0; xx < PV_W; xx++)
                                    fbPut(fb, xx, TOP_H + jj, txImg[((jj * TX_H) / PV_H) * IMG_W + (xx * IMG_W) / PV_W]);
                            y0 = TOP_H + txMarkJ;
                            y1 = TOP_H + txMarkJ + 2;
                        }
                        if (j >= 0) {
                            g().fillRect(0, TOP_H + j, PV_W, 2, 0xF800);
                            if (TOP_H + j < y0) y0 = TOP_H + j;
                            if (TOP_H + j + 2 > y1) y1 = TOP_H + j + 2;
                        }
                        if (y1 > y0) RADIO70_Utils::extRect(0, PV_W, y0, y1);
                        txMarkJ = j;
                    }
                    g().fillRect(AREA_W + 4, TXL_Y0, 320 - AREA_W - 4, TXL_Y1 - TXL_Y0, C_BG);
                    txt(AREA_W + 4, TXL_Y0, ln >= 0 ? String(ln + 1) + "/" + String(txm == TX_PD90 ? 128 : lines) : String("VIS"), 0xFFFF, 0);
                    RADIO70_Utils::extRect(AREA_W + 4, 320, TXL_Y0, TXL_Y1);
                }

            }
            return;
        }
        if (screen == SCR_GAL) return;              // galeria: radio stoi
        static int16_t buf[1024];
        int total = 0;
        while (total < 24000) {                     // do ~1,5 s zaleglosci na obieg (dekoder ~2 us/probke)
            const int n = RADIO70_Utils::extRead(buf, 1024);
            if (n <= 0) break;
            feed(buf, n);
            #ifdef HAS_APRS2
                APRS2_Utils::bgFeed(buf, n);
            #endif
            total += n;
        }
        if (total) lastSampleMs = millis();
        #ifdef HAS_APRS2
            if (APRS2_Utils::bgFrames() != bgSeen) {    // 21.11: ramka APRS w tle - na pasku (lista: modul APRS 2m, A)
                bgSeen = APRS2_Utils::bgFrames();
                note("APRS: " + APRS2_Utils::bgLast());
                helpDirty = true;
            }
        #endif
        if (src == 0 && rxSt == RS_IMAGE) {         // zanik nosnej w trakcie obrazu: koniec od razu (bez wierszy z szumu
            const float r = RADIO70_Utils::extRssi();   // i bez czekania 3 s na limit dekodera)
            if (r > sigMax) sigMax = r;
            if (sigMax > -90.0f && r < sigMax - 20.0f && r < -92.0f) {
                if (!lossMs) lossMs = millis();
                else if (millis() - lossMs > 250) {
                    // 19.11: najpierw zaleglosc z odczepu (do ~1 s) do dekodera - zamkniecie od razu gubilo ostatnie wiersze
                    // (S1 253/256 przez radio); obraz mogl sie przy tym dokonczyc sam (rxSt != RS_IMAGE)
                    for (int k = 0; k < 24; k++) {
                        const int n = RADIO70_Utils::extRead(buf, 1024);
                        if (n <= 0) break;
                        feed(buf, n);
                        #ifdef HAS_APRS2
                            APRS2_Utils::bgFeed(buf, n);
                        #endif
                    }
                    if (rxSt != RS_IMAGE) {
                        lossMs = 0;
                        return;
                    }
                    if (rxDone > rxH * 3 / 4) imageDone();
                    else rxSt = rxHas ? RS_DONE : RS_WAIT;
                    logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "SSTV", "zanik nosnej: koniec obrazu (%u/%u)",
                               (unsigned)rxDone, (unsigned)rxH);
                    resetDecoder();
                    lossMs = 0;
                }
            } else {
                lossMs = 0;
            }
        }
        if (msg.length() && millis() - msgMs > 4000 && screen == SCR_MAIN) {
            msg = "";
            helpDirty = true;
        }
        // 20.11: kolumna ustawien i dolny pasek po klawiszu - rysowanie dopiero, gdy zadanie radia nic nie wysyla z bufora
        // (inaczej wiersze w polowie narysowane), wysylka od razu przez szyne (droga pelnego obrazu)
        if ((sideDirty || helpDirty) && screen == SCR_MAIN && !fullView && RADIO70_Utils::extRowsIdle()) {
            if (sideDirty) {
                sideDirty = false;
                drawSide();
                RADIO70_Utils::extPushRect(AREA_W + 2, 320, TOP_H, HELP_Y);
            }
            if (helpDirty) {
                helpDirty = false;
                drawHelp();
                RADIO70_Utils::extPushRect(0, 320, HELP_Y, 240);
            }
        } else if (screen != SCR_MAIN || fullView) {
            sideDirty = helpDirty = false;          // inny ekran / caly obraz: i tak pelne przerysowanie przy powrocie
        }
        if (screen == SCR_MAIN && millis() - topMs > 400 && RADIO70_Utils::extRowsIdle()) {
            topMs = millis();
            peakShown = peak;
            peak = 0;
            drawTop();
            sendRows(0, TOP_H);
        }
    }

    // ------------------------------------------------------------------ test przez USB (DEV_DIAG)

    void loopback(uint8_t mode, float noise) {      // koder -> dekoder bez radia (zgodnosc nadawania z odbiorem)
        prepareTx();
        genInit(mode);
        resetDecoder();
        rxHas = false;
        rxSt  = RS_WAIT;
        uint32_t rnd = 12345, n = 0, tGen = 0, tFeed = 0;
        static int16_t b[256];
        const uint32_t t0 = millis();
        bool end = false;
        while (!end) {
            int k = 0;
            const uint32_t g0 = micros();
            for (; k < 256; k++) {
                const float v = genNext(nullptr);
                if (v != v) {
                    end = true;
                    break;
                }
                rnd = rnd * 1664525u + 1013904223u;
                const float nz = noise * (float)((int32_t)rnd >> 16) / 32768.0f;
                float s = (v / TX_AMP) * 12000.0f + nz * 12000.0f;
                s = s > 32000.0f ? 32000.0f : (s < -32000.0f ? -32000.0f : s);
                b[k] = (int16_t)s;
            }
            const uint32_t f0 = micros();
            tGen += f0 - g0;
            feed(b, k);
            tFeed += micros() - f0;
            n += (uint32_t)k;
            if ((n & 0xFFFF) < 256) delay(1);       // watchdog / USB
        }
        for (int k = 0; k < 256; k++) b[k] = 0;
        for (int r = 0; r < 260; r++) feed(b, 256); // ~4 s ciszy: dekoder konczy obraz po 3 s bez synchronizacji
        Serial.printf("#SSTVLOOP tryb_nad=%s probek=%lu czas=%lu ms gen=%.2f us/p dekoder=%.2f us/p odebrany=%s wierszy=%u/%u "
                      "obrazow=%lu\n", TXM_NAME[mode], (unsigned long)n, (unsigned long)(millis() - t0),
                      n ? (double)tGen / n : 0.0, n ? (double)tFeed / n : 0.0, rxHas ? modeName(rxMode) : "-",
                      (unsigned)rxDone, (unsigned)rxH, (unsigned long)nImages);
        redrawAll();
    }

    // ------------------------------------------------------------------ panel WWW (tryb WiFi AP): /sstv

    const char SSTV_HTML[] PROGMEM = R"rawliteral(<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>SSTV - obrazy</title><style>body{font-family:sans-serif;background:#111;color:#eee;margin:16px;max-width:520px}
button,input{font-size:16px}.b{padding:10px 14px;margin:4px 0;background:#0a6;color:#fff;border:0;border-radius:6px}
.d{background:#a33;color:#fff;border:0;border-radius:4px;padding:4px 8px;margin-left:8px}canvas{border:1px solid #555;width:320px;max-width:100%}
.r{padding:6px 0;border-bottom:1px solid #333}a{color:#6cf}</style></head><body>
<h2>SSTV - obrazy do nadania</h2>
<p>Wybierz zdjecie: przegladarka przytnie je do 320x256 (proporcje 5:4) i wysle do T-Decka jako JPG.
Na T-Decku: SSTV, klawisz M = moje obrazy, A/D = wybor, ENTER = wybierz, SPACJA = nadaj.</p>
<input type="file" id="f" accept="image/*"><br><br><canvas id="c" width="320" height="256"></canvas><br>
<input id="n" placeholder="nazwa (litery, cyfry)" maxlength="18"> <button class="b" id="u">Wyslij do T-Decka</button>
<div id="s"></div><h3>Na T-Decku</h3><div id="l">...</div><p><a href="/">&larr; konfiguracja</a></p>
<script>
var c=document.getElementById('c'),x=c.getContext('2d'),ok=false;x.fillStyle='#222';x.fillRect(0,0,320,256);
document.getElementById('f').onchange=function(e){var fl=e.target.files[0];if(!fl)return;var im=new Image();im.onload=function(){
var W=im.width,H=im.height,a=320/256,sw=W,sh=H,sx=0,sy=0;if(W/H>a){sw=H*a;sx=(W-sw)/2}else{sh=W/a;sy=(H-sh)/2}
x.drawImage(im,sx,sy,sw,sh,0,0,320,256);ok=true;var n=document.getElementById('n');
if(!n.value)n.value=fl.name.replace(/\.[^.]+$/,'').replace(/[^A-Za-z0-9_-]/g,'').slice(0,18)};im.src=URL.createObjectURL(fl)};
document.getElementById('u').onclick=function(){if(!ok){alert('Najpierw wybierz zdjecie');return}
c.toBlob(function(b){var n=document.getElementById('n').value.replace(/[^A-Za-z0-9_-]/g,'')||'obraz',s=document.getElementById('s');
s.textContent='wysylam ('+Math.round(b.size/1024)+' KB)...';fetch('/sstv-upload?name='+encodeURIComponent(n),{method:'POST',body:b})
.then(function(r){return r.text()}).then(function(t){s.textContent=t;lista()}).catch(function(e){s.textContent='blad: '+e})},'image/jpeg',0.9)};
function lista(){fetch('/sstv-list').then(function(r){return r.json()}).then(function(j){var h='';
j.files.forEach(function(f){h+='<div class="r">'+f.n+' ('+Math.round(f.s/1024)+' KB, '+f.w+')<button class="d" onclick="del(\''+f.n+'\')">usun</button></div>'});
if(!j.files.length)h='<div class="r">brak</div>';h+='<p>zapis: '+j.where+', wolne '+j.free+' KB</p>';document.getElementById('l').innerHTML=h})}
function del(n){if(confirm('Usunac '+n+'?'))fetch('/sstv-del?name='+encodeURIComponent(n),{method:'POST'}).then(function(){lista()})}
lista();
</script></body></html>)rawliteral";
    File        upF;                            // (stary tryb: nieuzywane, zostawione dla zgodnosci nazw)
    String      upMsg, upName;
    bool        upSd = false;

    String cleanName(const String& s) {
        String o;
        for (unsigned i = 0; i < s.length() && o.length() < 18; i++) {
            const char c = s[i];
            if (isalnum((unsigned char)c) || c == '_' || c == '-') o += c;
        }
        return o.length() ? o : String("obraz");
    }

    // 22.11: pliki dla strony WWW przez ZLECENIA. Karta SD jest na szynie SPI ekranu i radia - z zadania serwera
    // (async_tcp) dostep do niej zawieszal serwer (test 22.11: /sstv-list = koniec odpowiedzi do restartu). Teraz serwer
    // tylko dopisuje zlecenie i czeka (RESPONSE_TRY_AGAIN, co ~0,5 s), a plikami zajmuje sie petla glowna jak galeria:
    // przy odbiorze radia szyna z RADIO70_Utils::extBusTake (luka w fonii), na ekranie Radio70 karta niedostepna.
    struct WebJob {
        uint8_t       type = 0;                 // 1 lista, 2 odczyt, 3 zapis, 4 usuniecie
        bool          rx   = false;
        String        name;
        uint8_t*      data = nullptr;           // PSRAM: wynik albo dane do zapisu
        size_t        len  = 0;
        volatile bool done = false;
        ~WebJob() { free(data); }
        void setText(const String& t) {
            free(data);
            data = (uint8_t*)heap_caps_malloc(t.length() + 1, MALLOC_CAP_SPIRAM);
            len  = data ? t.length() : 0;
            if (data) memcpy(data, t.c_str(), len);
        }
    };
    std::mutex                              webJobLock;
    std::deque<std::shared_ptr<WebJob>>     webJobs;

    bool webJobAdd(const std::shared_ptr<WebJob>& j) {
        std::lock_guard<std::mutex> g(webJobLock);
        if (webJobs.size() >= 16) return false;
        webJobs.push_back(j);
        return true;
    }

    AsyncWebServerResponse* webJobResponse(AsyncWebServerRequest* r, const char* ct, std::shared_ptr<WebJob> j) {
        return r->beginChunkedResponse(ct, [j](uint8_t* out, size_t maxLen, size_t index) -> size_t {
            if (!j->done) return RESPONSE_TRY_AGAIN;            // petla glowna jeszcze nie zrobila
            if (index >= j->len) return 0;
            const size_t c = (j->len - index) < maxLen ? (j->len - index) : maxLen;
            memcpy(out, j->data + index, c);
            return c;
        });
    }

    bool webName(const String& n) { return n.length() && n.indexOf('/') < 0 && n.indexOf("..") < 0 && imgFile(n, false); }

    bool sdMaybe() { return sdOk || !sdTried || millis() - sdTriedMs >= 10000; }    // sdBegin() siegnie do szyny

    void runWebJob(WebJob& j) {                 // petla glowna
        bool ext = false, bus = false, sd = false;
        if (sdMaybe()) {
            if (RADIO70_Utils::isActive() && !RADIO70_Utils::extActive()) bus = false;     // ekran Radio70: szyna jego
            else if (RADIO70_Utils::extActive()) bus = ext = fsBusTake();                  // odbior SSTV / APRS 2m
            else bus = true;
            sd = bus && sdBegin();
        }
        const String fsPre = j.rx ? "/sstvrx_" : "/sstvtx_";
        const String sdDir = j.rx ? RX_DIR : TX_DIR;
        if (j.type == 1) {
            String s = "{\"files\":[";
            bool first = true;
            auto add = [&](const String& n, uint32_t sz, const char* w) {
                if (!first) s += ",";
                first = false;
                s += "{\"n\":\"" + n + "\",\"s\":" + String(sz) + ",\"w\":\"" + w + "\"}";
            };
            if (sd) {
                File d = SD.open(sdDir);
                if (d && d.isDirectory()) {
                    File e = d.openNextFile();
                    while (e) {
                        if (!e.isDirectory() && imgFile(e.name(), j.rx)) add(e.name(), (uint32_t)e.size(), "karta");
                        e.close();
                        e = d.openNextFile();
                    }
                }
                if (d) d.close();
            }
            File root = SPIFFS.open("/");
            if (root) {
                File e = root.openNextFile();
                while (e) {
                    const String p = e.path();
                    if (p.startsWith(fsPre)) add(p.substring(8), (uint32_t)e.size(), "pamiec");
                    e.close();
                    e = root.openNextFile();
                }
                root.close();
            }
            const uint32_t freeKb = sd ? (uint32_t)((SD.totalBytes() - SD.usedBytes()) >> 10)
                                       : (uint32_t)((SPIFFS.totalBytes() - SPIFFS.usedBytes()) >> 10);
            s += "],\"free\":" + String(freeKb) + ",\"where\":\"" + String(sd ? (j.rx ? "karta /sstv/odebrane" : "karta /sstv") : "pamiec T-Decka") +
                 "\",\"karta\":\"" + String(sd ? "jest" : (bus || !sdMaybe() ? "brak" : "zajeta")) + "\"}";
            j.setText(s);
        } else if (j.type == 2) {
            File f;
            if (SPIFFS.exists(fsPre + j.name)) f = SPIFFS.open(fsPre + j.name, "r");
            else if (sd) f = SD.open(sdDir + "/" + j.name, "r");
            if (f) {
                const size_t n = f.size();
                j.data = (n && n < 600000) ? (uint8_t*)heap_caps_malloc(n, MALLOC_CAP_SPIRAM) : nullptr;
                j.len  = (j.data && f.read(j.data, n) == n) ? n : 0;
                f.close();
            }
        } else if (j.type == 3) {
            bool ok = false;
            String where;
            if (sd) {                               // 23.11: zapis z kontrola rozmiaru (fs_check.h)
                ok = fsWriteChecked(SD, sdDir + "/" + j.name + ".jpg", j.data, j.len);
                where = "karta /sstv";
            }
            if (!ok && SPIFFS.totalBytes() - SPIFFS.usedBytes() > j.len + 20000) {
                ok = fsWriteChecked(SPIFFS, fsPre + j.name + ".jpg", j.data, j.len);
                where = "pamiec T-Decka";
            }
            const String msg = ok ? "zapisano " + j.name + ".jpg (" + where + ")"
                                  : String(sd || bus ? "brak miejsca w pamieci T-Decka (wloz karte microSD)"
                                                     : "karta niedostepna (Radio70 / nadawanie), brak miejsca w pamieci T-Decka");
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "SSTV", "WWW: %s", msg.c_str());
            j.setText(msg);
        } else if (j.type == 4) {
            bool ok = false;
            if (SPIFFS.exists(fsPre + j.name)) ok = SPIFFS.remove(fsPre + j.name);
            else if (sd && SD.exists(sdDir + "/" + j.name)) ok = SD.remove(sdDir + "/" + j.name);
            j.setText(ok ? "usunieto " + j.name : String(sd || !sdMaybe() ? "nie usunieto" : "nie usunieto (karta niedostepna - Radio70)"));
        }
        if (ext) fsBusGive();                   // ekran od nowa + szyna z powrotem do radia
        else if (sd) TFTCANVAS_Utils::invalidate();     // pierwszy zapis do ekranu po karcie ginie
        j.done = true;
    }

    void webRoutes(AsyncWebServer& server) {
        server.on("/sstv", HTTP_GET, [](AsyncWebServerRequest* r) { r->send(200, "text/html", SSTV_HTML); });
        server.on("/sstv-list", HTTP_GET, [](AsyncWebServerRequest* r) {   // k=rx: odebrane (22.11)
            auto j = std::make_shared<WebJob>();
            j->type = 1;
            j->rx   = r->hasParam("k") && r->getParam("k")->value() == "rx";
            if (!webJobAdd(j)) { r->send(503, "text/plain", "T-Deck zajety"); return; }
            r->send(webJobResponse(r, "application/json", j));
        });
        server.on("/sstv-file", HTTP_GET, [](AsyncWebServerRequest* r) {   // 22.11: obraz (podglad, dl=1 pobranie)
            auto j = std::make_shared<WebJob>();
            j->type = 2;
            j->rx   = r->hasParam("k") && r->getParam("k")->value() == "rx";
            j->name = r->hasParam("n") ? r->getParam("n")->value() : String("");
            if (!webName(j->name)) { r->send(400, "text/plain", "zla nazwa"); return; }
            if (!webJobAdd(j)) { r->send(503, "text/plain", "T-Deck zajety"); return; }
            String lo = j->name;
            lo.toLowerCase();
            AsyncWebServerResponse* resp = webJobResponse(r, lo.endsWith(".bmp") ? "image/bmp" : "image/jpeg", j);
            if (r->hasParam("dl")) resp->addHeader("Content-Disposition", "attachment; filename=\"" + j->name + "\"");
            resp->addHeader("Cache-Control", "no-cache");
            r->send(resp);
        });
        server.on("/sstv-upload", HTTP_POST, [](AsyncWebServerRequest* r) {
                uint32_t* h = (uint32_t*)r->_tempObject;            // [odebrane][calosc][dane] z PSRAM (zwalnia serwer)
                if (!h || h[0] != h[1]) { r->send(200, "text/plain", "blad: niepelne dane (max 600 KB)"); return; }
                auto j = std::make_shared<WebJob>();
                j->type = 3;
                j->name = cleanName(r->hasParam("name") ? r->getParam("name")->value() : String("obraz"));
                j->data = (uint8_t*)heap_caps_malloc(h[1], MALLOC_CAP_SPIRAM);
                if (!j->data) { r->send(200, "text/plain", "blad: brak pamieci"); return; }
                memcpy(j->data, (uint8_t*)(h + 2), h[1]);
                j->len = h[1];
                if (!webJobAdd(j)) { r->send(200, "text/plain", "T-Deck zajety - sprobuj za chwile"); return; }
                r->send(webJobResponse(r, "text/plain", j));
            }, nullptr,
            [](AsyncWebServerRequest* r, uint8_t* data, size_t len, size_t index, size_t total) {
                if (index == 0) {                               // dane do PSRAM - plik zapisze petla glowna
                    free(r->_tempObject);
                    r->_tempObject = (total && total <= 600000) ? heap_caps_malloc(total + 8, MALLOC_CAP_SPIRAM) : nullptr;
                    if (r->_tempObject) {
                        ((uint32_t*)r->_tempObject)[0] = 0;
                        ((uint32_t*)r->_tempObject)[1] = total;
                    }
                }
                uint32_t* h = (uint32_t*)r->_tempObject;
                if (!h || index + len > h[1]) return;
                memcpy((uint8_t*)(h + 2) + index, data, len);
                h[0] += len;
            });
        server.on("/sstv-del", HTTP_POST, [](AsyncWebServerRequest* r) {
            auto j = std::make_shared<WebJob>();
            j->type = 4;
            j->rx   = r->hasParam("k") && r->getParam("k")->value() == "rx";     // 22.11: odebrane
            j->name = r->hasParam("name") ? r->getParam("name")->value() : String("");
            if (!webName(j->name)) { r->send(200, "text/plain", "zla nazwa"); return; }
            if (!webJobAdd(j)) { r->send(200, "text/plain", "T-Deck zajety"); return; }
            r->send(webJobResponse(r, "text/plain", j));
        });
    }

    void webPoll() {                            // 22.11: petla glowna (strona WWW / tryb KONFIG): jedno zlecenie na przebieg
        std::shared_ptr<WebJob> j;
        {
            std::lock_guard<std::mutex> g(webJobLock);
            if (!webJobs.empty()) {
                j = webJobs.front();
                webJobs.pop_front();
            }
        }
        if (j) runWebJob(*j);
    }

    void serialCommand(const String& l) {
        if (l == "#SSTV") {
            Serial.printf("#SSTV akt=%d zr=%u f=%lu w=%u moc=%d stan=%u tryb=%s wiersze=%u/%u obrazow=%lu tx=%d txm=%s img=%u "
                          "poziom=%d rssi=%.1f zgubione=%lu vis=%lu/%d kawalki_tx=%lu karta=%d\n", active ? 1 : 0,
                          (unsigned)src, (unsigned long)freqHz,
                          (unsigned)wIdx, (int)pwrDbm, (unsigned)rxSt, modeName(rxMode), (unsigned)rxDone, (unsigned)rxH,
                          (unsigned long)nImages, txOn ? 1 : 0, TXM_SHORT[txm], (unsigned)imgSel, peakShown,
                          (double)RADIO70_Utils::extRssi(), (unsigned long)RADIO70_Utils::extOverruns(), (unsigned long)visCount,
                          visLast, (unsigned long)RADIO70_Utils::extTxPieces(), sdOk ? 1 : 0);
            Serial.printf("#SSTVMIC probki=%lu mikrofon=%d\n", (unsigned long)RADIO70_Utils::extTapCount(),
                          RADIO70_Utils::extMicOk() ? 1 : 0);
        } else if (l == "#SSTVON") {
            enter();
            Serial.print("#SSTV wlaczone\n");
        } else if (l == "#SSTVOFF") {
            exit();
            Serial.print("#SSTV wylaczone\n");
        } else if (l.startsWith("#SSTVF ")) {       // hz [w 1/2]
            unsigned long hz = 0;
            int w = -1;
            sscanf(l.c_str() + 7, "%lu %d", &hz, &w);
            if (hz >= F_MIN && hz <= F_MAX) freqHz = hz;
            if (w == 1 || w == 2) wIdx = (uint8_t)w;
            if (active) retune();
            Serial.printf("#SSTVF %lu %u\n", (unsigned long)freqHz, (unsigned)wIdx);
        } else if (l.startsWith("#SSTVP ")) {
            const int p = l.substring(7).toInt();
            if (p >= -9 && p <= 22) pwrDbm = (int8_t)p;
            RADIO70_Utils::extSetPwr(pwrDbm);
            Serial.printf("#SSTVP %d\n", (int)pwrDbm);
        } else if (l.startsWith("#SSTVV ")) {
            const int v = l.substring(7).toInt();
            if (v >= 0 && v <= 10) vol = (uint8_t)v;
            RADIO70_Utils::extSetVol(vol);
            Serial.printf("#SSTVV %u\n", (unsigned)vol);
        } else if (l.startsWith("#SSTVSRC ")) {
            const int s = l.substring(9).toInt();
            if (active && (s == 0 || s == 1) && s != src && !txOn) processKey('z');
            Serial.printf("#SSTVSRC %u\n", (unsigned)src);
        } else if (l.startsWith("#SSTVTX ")) {      // tryb 0-3 [obraz 0 plansza / 1 moj / 2 odebrany z nakladka]
            int m = 0, im = -1;
            sscanf(l.c_str() + 8, "%d %d", &m, &im);
            if (m >= 0 && m < TXM_N) txm = (uint8_t)m;
            if (im >= 0 && im <= 2) imgSel = (uint8_t)im;
            if (active && !txOn) startTx();
            Serial.printf("#SSTVTX %s %d\n", TXM_NAME[txm], txOn ? 1 : 0);
        } else if (l.startsWith("#SSTVJPG")) {      // test: plansza -> JPG (pamiec) -> dekoder -> kolory pasow
            if (l.length() > 9) jpgSwap = l.substring(9).toInt() != 0;
            if (!txImg || !pvImg) return;
            makeCard();
            File f = SPIFFS.open("/sstvtest.jpg", FILE_WRITE);
            const bool okE = f && writeJpg(f, txImg, IMG_W, TX_H);
            const size_t sz = f ? f.size() : 0;
            if (f) f.close();
            String err;
            const bool okD = okE && loadImage("F/sstvtest.jpg", pvImg, false, err);
            SPIFFS.remove("/sstvtest.jpg");
            auto px = [](const uint16_t* b, int x, int y) {
                const uint16_t c = b[y * IMG_W + x];
                return String(((c >> 11) & 31) * 255 / 31) + "," + String(((c >> 5) & 63) * 255 / 63) + "," + String((c & 31) * 255 / 31);
            };
            Serial.printf("#SSTVJPG zamiana=%d koder=%d %u B dekoder=%d %s | bialy %s zolty %s czerwony %s niebieski %s | wzor %s %s %s %s\n",
                          jpgSwap ? 1 : 0, okE ? 1 : 0, (unsigned)sz, okD ? 1 : 0, err.c_str(), px(pvImg, 20, 30).c_str(),
                          px(pvImg, 60, 30).c_str(), px(pvImg, 220, 30).c_str(), px(pvImg, 260, 30).c_str(),
                          px(txImg, 20, 30).c_str(), px(txImg, 60, 30).c_str(), px(txImg, 220, 30).c_str(), px(txImg, 260, 30).c_str());
        } else if (l.startsWith("#SSTVGAL ")) {     // 0 = moje obrazy, 1 = odebrane, 9 = zamknij
            const int k = l.substring(9).toInt();
            if (active && !txOn) {
                if (k == 9 && screen == SCR_GAL) galClose();
                else if (k == 0 || k == 1) galOpen((uint8_t)k);
            }
            Serial.printf("#SSTVGAL %d plikow=%u karta=%d wybrany=%d podglad=%d %s\n", (int)galKind, (unsigned)gal.size(),
                          sdOk ? 1 : 0, galSel, galPv ? 1 : 0, galErr.c_str());
        } else if (l == "#SSTVSTOP") {
            RADIO70_Utils::extTxStop();
            Serial.print("#SSTVSTOP\n");
        } else if (l.startsWith("#SSTVLOOP ")) {    // tryb 0-3 [szum 0..1]
            int m = 0;
            float nz = 0;
            sscanf(l.c_str() + 10, "%d %f", &m, &nz);
            if (active && !txOn && m >= 0 && m < TXM_N) loopback((uint8_t)m, nz);
            else Serial.print("#SSTVLOOP blad\n");
        } else if (l == "#SSTVDUMP") {              // odebrany obraz 320 x rxH (RGB565 hex, wiersz po wierszu)
            if (!rxImg) return;
            Serial.printf("#SSTVDUMP %u %u\n", (unsigned)IMG_W, (unsigned)rxH);
            char hx[IMG_W * 4 + 16];
            for (int r = 0; r < rxH; r++) {
                int p = snprintf(hx, sizeof(hx), "#D%03d ", r);
                for (int x = 0; x < IMG_W; x++) p += snprintf(hx + p, sizeof(hx) - p, "%04X", rxImg[r * IMG_W + x]);
                hx[p++] = '\n';
                hx[p] = 0;
                Serial.print(hx);
                if ((r & 7) == 7) delay(2);
            }
            Serial.print("#SSTVDUMPEND\n");
        }
    }

}

#endif
