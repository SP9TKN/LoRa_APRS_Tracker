/* ANALIZATOR WiFi i BT (15.11, uzytkownik) - opis w include/wifibt_utils.h.
 *
 * WiFi: skan Arduino (asynchroniczny, co ~2 s) do listy i wykresu kanalow; miernik i "ruch" = tryb nasluchu
 * (promiscuous): miernik liczy ramki nadane przez wybrany punkt dostepowy (adres nadawcy = BSSID), ruch skacze po
 * kanalach 1-13 co 250 ms i liczy ramki (bez czytania tresci); ramki deauth/disassoc = alarm. Test polaczenia w
 * osobnym zadaniu (tracker nie stoi). Hasla zapamietywane po udanym polaczeniu (NVS "wifibt", 8 ostatnich sieci).
 * BT: NimBLE (ten sam co BLE trackera dla APRSdroid - jesli juz dziala, tylko dokladamy skanowanie), skan ciagly
 * z duplikatami (RSSI na biezaco), bez przechowywania wynikow w NimBLE (setMaxResults(0)); tablica urzadzen w PSRAM.
 * Tekst na ekranie bez polskich znakow (czcionka ich nie ma), nazwy UTF-8 zamieniane na ASCII.
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 */

#include "board_pinout.h"
#include "wifibt_utils.h"
#include "webapp_utils.h"            // 22.11: strona WWW w tle (naglowek sam sprawdza HAS_WEBAPP)
#include "display.h"                 // 22.11: komunikat "dziala strona WWW"

#ifdef HAS_WIFIBT

#include <WiFi.h>
#include <esp_wifi.h>
#include <NimBLEDevice.h>
#include <Preferences.h>
#include <TinyGPS++.h>
#include <logger.h>
#include <driver/i2s.h>
#include <math.h>
#include <stdarg.h>
#include "ping/ping_sock.h"
#include "lwip/ip_addr.h"
#include "tft_canvas_utils.h"
#include "info_screen.h"
#include "notification_utils.h"

extern TinyGPSPlus          gps;
extern logging::Logger      logger;
extern int                  menuDisplay;
extern uint32_t             menuTime;
extern uint32_t             refreshDisplayTime;

namespace WIFIBT_Utils {

    // ================================================================== wspolne

    enum View : uint8_t { V_WLIST, V_WCHAN, V_WMETER, V_WLOAD, V_WPASS, V_WTEST,
                          V_BLIST, V_BDETAIL, V_BTRACK, V_BCONN };

    bool        active   = false;
    uint8_t     mode     = WIFI;
    View        view     = V_WLIST;
    bool textEntry() { return view == V_WPASS; }                                   // 29.11: Kulka "tylko pisanie"
    bool        infoOn   = false;
    volatile bool dirty  = true;
    uint32_t    drawMs   = 0;
    String      statusMsg;
    uint32_t    statusMs = 0;
    uint8_t     sndMode  = 0;           // dzwiek miernika: 0 BIP, 1 TON, 2 wyl. (NVS)
    bool        alarmSnd = true;        // alarmy (deauth, lokalizator) dzwiekiem
    Preferences prefs;

    const uint16_t C_BAR = 0x0410, C_DIM = 0x8C51, C_GRID = 0x4208, C_WARN = 0xFD20, C_SELBG = 0x21AA,
                   C_RED = 0xF800, C_GREEN = 0x07E0, C_YEL = 0xFFE0, C_TXT2 = 0xBDF7, C_FOOT = 0x2104;

    Adafruit_GFX& g() { return TFTCANVAS_Utils::gfx(); }

    void small(int x, int y, const String& t, uint16_t col) {      // 6x8, y = gora
        TFTCANVAS_Utils::fontSmall();
        g().setTextWrap(false);
        g().setTextColor(col);
        g().setCursor(x, y);
        g().print(t);
    }

    int big(int x, int baseline, const String& t, uint16_t col) {   // FreeMonoBold 9 pt (11 px na znak)
        TFTCANVAS_Utils::fontNormal();
        g().setTextWrap(false);
        g().setTextColor(col);
        g().setCursor(x, baseline);
        g().print(t);
        return g().getCursorX();
    }

    int huge(int x, int baseline, const String& t, uint16_t col) {  // FreeMonoBold 24 pt
        TFTCANVAS_Utils::fontHuge();
        g().setTextWrap(false);
        g().setTextColor(col);
        g().setCursor(x, baseline);
        g().print(t);
        return g().getCursorX();
    }

    void header(const String& title, const String& right, uint16_t rightCol = 0xFFFF) {
        g().fillRect(0, 0, 320, 18, C_BAR);
        big(4, 14, title, 0xFFFF);
        if (right.length()) small(316 - 6 * right.length(), 6, right, rightCol);
    }

    void scrollBar(int y0, int rows, int count, int top, int sel) {    // 17.11: pasek przewijania jak w dekoderze ISM
        if (count <= 0) return;
        const int by = y0 - 2, bh = rows * 10 - 1;
        g().fillRect(315, by, 4, bh, 0x2945);
        int th = count > rows ? bh * rows / count : bh;
        if (th < 8) th = 8;
        int ty = count > rows ? by + (bh - th) * top / (count - rows) : by;
        g().fillRect(315, ty, 4, th, count > rows ? 0xFFFF : C_DIM);
        if (count > rows) {
            String pos = String((sel >= 0 ? sel : top) + 1) + "/" + String(count);
            small(313 - 6 * pos.length(), 20, pos, C_TXT2);
        }
    }

    void footer(const String& t) {
        g().fillRect(0, 226, 320, 14, C_FOOT);
        bool st = statusMsg.length() && millis() - statusMs < 3000;
        small(3, 229, st ? statusMsg : t, st ? C_YEL : C_TXT2);
    }

    void setStatus(const String& s) {
        statusMsg = s;
        statusMs  = millis();
        dirty     = true;
    }

    uint16_t rssiColor(int r) {
        if (r >= -60) return C_GREEN;
        if (r >= -70) return 0xAFE5;
        if (r >= -80) return C_YEL;
        if (r >= -90) return C_WARN;
        return C_RED;
    }

    void rssiBar(int x, int y, int w, int h, int r) {              // -100 .. -30 dBm
        int f = (r + 100) * w / 70;
        if (f < 1) f = 1;
        if (f > w) f = w;
        g().fillRect(x, y, w, h, C_GRID);
        g().fillRect(x, y, f, h, rssiColor(r));
    }

    String ago(uint32_t ms) {
        uint32_t s = ms / 1000;
        if (s < 60) return String(s) + "s";
        if (s < 3600) return String(s / 60) + "m";
        return String(s / 3600) + "h";
    }

    char foldLatin(uint16_t cp) {               // znaki UTF-8 (Latin-1 + polskie) -> ASCII
        switch (cp) {
            case 0x104: return 'A'; case 0x105: return 'a'; case 0x106: return 'C'; case 0x107: return 'c';
            case 0x118: return 'E'; case 0x119: return 'e'; case 0x141: return 'L'; case 0x142: return 'l';
            case 0x143: return 'N'; case 0x144: return 'n'; case 0x15A: return 'S'; case 0x15B: return 's';
            case 0x179: case 0x17B: return 'Z'; case 0x17A: case 0x17C: return 'z';
        }
        if (cp >= 0xC0 && cp <= 0xC5) return 'A';
        if (cp == 0xC7) return 'C';
        if (cp >= 0xC8 && cp <= 0xCB) return 'E';
        if (cp >= 0xCC && cp <= 0xCF) return 'I';
        if (cp == 0xD1) return 'N';
        if ((cp >= 0xD2 && cp <= 0xD6) || cp == 0xD8) return 'O';
        if (cp >= 0xD9 && cp <= 0xDC) return 'U';
        if (cp == 0xDF) return 's';
        if (cp >= 0xE0 && cp <= 0xE5) return 'a';
        if (cp == 0xE7) return 'c';
        if (cp >= 0xE8 && cp <= 0xEB) return 'e';
        if (cp >= 0xEC && cp <= 0xEF) return 'i';
        if (cp == 0xF1) return 'n';
        if ((cp >= 0xF2 && cp <= 0xF6) || cp == 0xF8) return 'o';
        if (cp >= 0xF9 && cp <= 0xFC) return 'u';
        if (cp == 0xFD || cp == 0xFF) return 'y';
        return '?';
    }

    String ascii(const char* s, int n, int maxLen) {     // n bajtow (albo do 0), wynik do maxLen znakow
        String o;
        int i = 0;
        while (i < n && s[i] && (int)o.length() < maxLen) {
            uint8_t c = (uint8_t)s[i];
            if (c < 0x80) {
                o += (c >= 32 && c < 127) ? (char)c : '?';
                i++;
                continue;
            }
            if ((c & 0xE0) == 0xC0 && i + 1 < n && ((uint8_t)s[i + 1] & 0xC0) == 0x80) {
                o += foldLatin(((c & 0x1F) << 6) | ((uint8_t)s[i + 1] & 0x3F));
                i += 2;
                continue;
            }
            o += '?';
            i++;
            while (i < n && ((uint8_t)s[i] & 0xC0) == 0x80) i++;
        }
        return o;
    }

    String fit(const String& s, int n) {        // przytnij do n znakow
        return (int)s.length() <= n ? s : s.substring(0, n);
    }

    String padL(const String& s, int n) {       // wyrownaj do prawej
        String o = s;
        while ((int)o.length() < n) o = " " + o;
        return o;
    }

    void* pcalloc(size_t n) {                   // PSRAM, a gdy go brak - zwykla pamiec
        void* p = heap_caps_calloc(1, n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        return p ? p : calloc(1, n);
    }

    bool gpsFix(double& la, double& lo) {
        if (!gps.location.isValid() || gps.location.age() > 5000) return false;
        la = gps.location.lat();
        lo = gps.location.lng();
        return true;
    }

    float distM(double la1, double lo1, double la2, double lo2) {
        double p1 = la1 * DEG_TO_RAD, p2 = la2 * DEG_TO_RAD, dp = p2 - p1, dl = (lo2 - lo1) * DEG_TO_RAD;
        double a = sin(dp / 2) * sin(dp / 2) + cos(p1) * cos(p2) * sin(dl / 2) * sin(dl / 2);
        return (float)(2.0 * 6371000.0 * atan2(sqrt(a), sqrt(1.0 - a)));
    }

    String km(float m) {
        if (m < 1000.0f) return String((int)lroundf(m)) + " m";
        String s = String(m / 1000.0f, 1);
        s.replace('.', ',');
        return s + " km";
    }

    String dec1(float v) {
        String s = String(v, 1);
        s.replace('.', ',');
        return s;
    }

    // ------------------------------------------------------------------ dzwiek miernika (jak w WIDMIE: BIP / TON)

    volatile float  toneHz   = 0;
    volatile bool   toneRun  = false;
    volatile bool   toneDone = true;
    uint32_t        beepAt   = 0;

    void toneTask(void*) {
        i2s_config_t c = {};
        c.mode                  = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX);
        c.sample_rate           = 16000;
        c.bits_per_sample       = I2S_BITS_PER_SAMPLE_16BIT;
        c.channel_format        = I2S_CHANNEL_FMT_RIGHT_LEFT;
        c.communication_format  = I2S_COMM_FORMAT_STAND_I2S;
        c.dma_buf_count         = 4;
        c.dma_buf_len           = 256;
        c.tx_desc_auto_clear    = true;
        if (i2s_driver_install(SPK_I2S_PORT, &c, 0, nullptr) != ESP_OK) {      // glosnik zajety
            toneDone = true;
            vTaskDelete(nullptr);
            return;
        }
        i2s_pin_config_t p = {};
        p.mck_io_num    = I2S_PIN_NO_CHANGE;
        p.bck_io_num    = DAC_I2S_BCK;
        p.ws_io_num     = DAC_I2S_WS;
        p.data_out_num  = DAC_I2S_DOUT;
        p.data_in_num   = I2S_PIN_NO_CHANGE;
        i2s_set_pin(SPK_I2S_PORT, &p);
        static int16_t buf[2 * 256];
        float ph = 0.0f, amp = 0.0f, f = 0.0f;
        size_t w = 0;
        while (toneRun) {
            float want = toneHz;
            float target = want > 0.0f ? 7000.0f : 0.0f;
            if (want > 0.0f) f = want;
            const float dph = 6.2831853f * f / 16000.0f;
            for (int i = 0; i < 256; i++) {
                amp += (target - amp) * 0.01f;      // bez trzaskow przy wl./wyl.
                ph += dph;
                if (ph > 6.2831853f) ph -= 6.2831853f;
                int16_t s = (int16_t)(amp * sinf(ph));
                buf[2 * i]     = s;
                buf[2 * i + 1] = s;
            }
            i2s_write(SPK_I2S_PORT, buf, sizeof(buf), &w, portMAX_DELAY);
        }
        memset(buf, 0, sizeof(buf));
        i2s_write(SPK_I2S_PORT, buf, sizeof(buf), &w, portMAX_DELAY);
        vTaskDelay(pdMS_TO_TICKS(40));
        i2s_driver_uninstall(SPK_I2S_PORT);
        toneDone = true;
        vTaskDelete(nullptr);
    }

    void toneStart() {
        if (!toneDone || sndMode == 2) return;
        NOTIFICATION_Utils::speakerWaitFree(600);
        toneHz   = 0;
        toneRun  = true;
        toneDone = false;
        if (xTaskCreatePinnedToCore(toneTask, "tonwb", 4096, nullptr, 2, nullptr, 0) != pdPASS) {
            toneRun  = false;
            toneDone = true;
        }
    }

    void toneStop(bool wait) {
        toneRun = false;
        toneHz  = 0;
        if (wait) {
            uint32_t t0 = millis();
            while (!toneDone && millis() - t0 < 500) delay(5);
        }
    }

    void toneFor(float rssi, bool fresh) {       // BIP: szybciej = silniej; TON: wyzej = silniej (co 3 dB)
        uint32_t now = millis();
        if (!fresh || sndMode == 2) {
            toneHz = 0;
            return;
        }
        if (sndMode == 0) {
            float iv = 900.0f - (rssi + 95.0f) * 13.0f;
            if (iv < 70.0f) iv = 70.0f;
            if (iv > 1000.0f) iv = 1000.0f;
            if (now - beepAt >= (uint32_t)iv) beepAt = now;
            toneHz = (now - beepAt < 40) ? 1000.0f : 0.0f;
        } else {
            int st = (int)((rssi + 100.0f) / 3.0f);
            if (st < 0) st = 0;
            if (st > 30) st = 30;
            toneHz = 400.0f * powf(2.0f, st / 12.0f);
        }
    }

    const char* sndName() { return sndMode == 0 ? "BIP" : (sndMode == 1 ? "TON" : "wyl."); }

    void alarmBeep() {                          // alarm (deauth, lokalizator): krotka seria, gdy glosnik wolny
        if (!alarmSnd || !toneDone) return;
        NOTIFICATION_Utils::playTone(1800, 180);
    }

    // ------------------------------------------------------------------ historia miernika (30 s co 250 ms)

    const int   HIST_N = 120;
    int8_t      hist[HIST_N];
    int         histHead = 0;
    uint32_t    histMs   = 0;
    float       mShow    = -127.0f;             // wygladzony poziom
    int8_t      mBest    = -127;

    void histReset() {
        memset(hist, -127, sizeof(hist));
        histHead = 0;
        histMs   = 0;
        mShow    = -127.0f;
        mBest    = -127;
    }

    void histPush(int8_t v) {
        hist[histHead] = v;
        histHead = (histHead + 1) % HIST_N;
    }

    void drawMeterCore(float shown, bool fresh, int yNum) {     // duza liczba, pasek, wykres 30 s
        uint16_t col = fresh ? rssiColor((int)shown) : C_DIM;
        if (fresh) {
            int x = huge(10, yNum, String((int)lroundf(shown)), col);
            big(x + 6, yNum, "dBm", col);
            if (mBest > -127) small(196, yNum - 26, "najmocniej " + String(mBest) + " dBm", C_DIM);
        } else {
            int x = huge(10, yNum, "---", C_DIM);
            big(x + 6, yNum, "brak sygnalu", C_DIM);
        }
        // pasek -100 .. -30 dBm z podzialka
        const int bx = 10, by = yNum + 8, bw = 300, bh = 12;
        g().fillRect(bx, by, bw, bh, C_GRID);
        if (fresh) {
            int f = (int)((shown + 100.0f) * bw / 70.0f);
            if (f < 1) f = 1;
            if (f > bw) f = bw;
            g().fillRect(bx, by, f, bh, col);
        }
        for (int d = -100; d <= -30; d += 10) {
            int x = bx + (d + 100) * bw / 70;
            g().drawFastVLine(x, by + bh, 3, C_DIM);
            if (d > -100 && d < -30) small(x - 9, by + bh + 4, String(d), C_DIM);
        }
        // wykres 30 s
        const int gx = 10, gy = by + bh + 16, gw = 300, gh = 210 - gy;
        if (gh < 20) return;
        g().drawRect(gx - 1, gy - 1, gw + 2, gh + 2, C_GRID);
        for (int d = -90; d <= -40; d += 10) {
            int y = gy + (int)((-30 - d) * gh / 70);
            for (int x = gx; x < gx + gw; x += 4) g().drawPixel(x, y, C_GRID);
        }
        int px = -1, py = -1;
        for (int i = 0; i < HIST_N; i++) {
            int8_t v = hist[(histHead + i) % HIST_N];
            int x = gx + i * gw / HIST_N;
            if (v <= -127) {
                px = -1;
                continue;
            }
            int vv = v < -100 ? -100 : (v > -30 ? -30 : v);
            int y = gy + (-30 - vv) * gh / 70;
            if (px >= 0) g().drawLine(px, py, x, y, rssiColor(v));
            else g().drawPixel(x, y, rssiColor(v));
            px = x;
            py = y;
        }
        small(gx + 2, gy + 2, "30 s", C_DIM);
    }

    // ------------------------------------------------------------------ zadanie testu (WiFi i BT): wiersze wyniku

    const int   TL_N = 16;
    char        tl[TL_N][54];
    volatile int  tlN    = 0;
    volatile bool tStop  = false;
    volatile bool tDone  = true;
    volatile uint8_t tPhase = 0;                // 0 -, 1 laczenie, 2 testy, 3 na zywo, 4 koniec

    void tline(const char* fmt, ...) {
        char b[54];
        va_list ap;
        va_start(ap, fmt);
        vsnprintf(b, sizeof(b), fmt, ap);
        va_end(ap);
        if (tlN >= TL_N) {
            memmove(tl[0], tl[1], (TL_N - 1) * sizeof(tl[0]));
            tlN = TL_N - 1;
        }
        memcpy(tl[tlN], b, sizeof(b));
        tlN = tlN + 1;
        dirty = true;
    }

    void tlast(const char* fmt, ...) {          // nadpisz ostatni wiersz (np. "pobieranie..." -> wynik)
        char b[54];
        va_list ap;
        va_start(ap, fmt);
        vsnprintf(b, sizeof(b), fmt, ap);
        va_end(ap);
        if (tlN > 0) memcpy(tl[tlN - 1], b, sizeof(b));
        dirty = true;
    }

    void drawLines(int y0) {
        int n = tlN;
        for (int i = 0; i < n && y0 + i * 10 < 166; i++) {
            const char* s = tl[i];
            uint16_t c = 0xFFFF;
            if (strstr(s, "BLAD") || strstr(s, "brak") || strstr(s, "nie ") || strstr(s, "zerwane")) c = C_WARN;
            if (s[0] == ' ') c = C_TXT2;
            small(4, y0 + i * 10, s, c);
        }
    }

    // ================================================================== WiFi

    struct Ap {
        uint8_t  bssid[6];
        char     ssid[33];
        int8_t   rssi;
        uint8_t  ch, sec, second, phy;          // phy: 1 b, 2 g, 4 n
        uint32_t seenMs;
    };

    const int   AP_MAX = 80;
    Ap*         aps    = nullptr;
    int         apN    = 0;
    int         apOrd[AP_MAX];
    int         apOrdN = 0;
    uint8_t     selB[6];
    bool        selBValid = false;
    int         listTop   = 0;
    bool        wifiOn    = false;
    bool        scanRun   = false;
    uint32_t    scanStartMs = 0, nextScanMs = 0, scanDurMs = 0, scanCount = 0;

    const char* secName(uint8_t s) {
        switch (s) {
            case 0: return "otw.";
            case 1: return "WEP";
            case 2: return "WPA";
            case 3: return "WPA2";
            case 4: return "WPA2";
            case 5: return "WPA2-E";
            case 6: return "WPA3";
            case 7: return "WPA2/3";
            case 8: return "WAPI";
            default: return "?";
        }
    }

    String stdName(const Ap& a) {
        String s = (a.phy & 4) ? "n" : ((a.phy & 2) ? "g" : "b");
        if (a.second) s += "40";
        return s;
    }

    String apName(const Ap& a, int n) {
        if (!a.ssid[0]) return "<ukryta>";
        return ascii(a.ssid, 32, n);
    }

    String macStr(const uint8_t* m, bool reversed) {     // reversed: m[5] pierwszy (adres BLE natywny)
        char b[18];
        if (reversed) snprintf(b, sizeof(b), "%02X:%02X:%02X:%02X:%02X:%02X", m[5], m[4], m[3], m[2], m[1], m[0]);
        else snprintf(b, sizeof(b), "%02X:%02X:%02X:%02X:%02X:%02X", m[0], m[1], m[2], m[3], m[4], m[5]);
        return String(b);
    }

    bool apStale(const Ap& a, uint32_t now) { return now - a.seenMs > 9000; }

    void sortAps() {
        uint32_t now = millis();
        apOrdN = 0;
        for (int i = 0; i < apN; i++) apOrd[apOrdN++] = i;
        auto key = [&](int i) { return (int)aps[i].rssi - (apStale(aps[i], now) ? 100 : 0); };
        for (int i = 1; i < apOrdN; i++) {
            int v = apOrd[i], k = key(v), j = i - 1;
            while (j >= 0 && key(apOrd[j]) < k) {
                apOrd[j + 1] = apOrd[j];
                j--;
            }
            apOrd[j + 1] = v;
        }
    }

    int selPos() {                              // pozycja wybranej sieci na posortowanej liscie
        if (!selBValid) return apOrdN ? 0 : -1;
        for (int i = 0; i < apOrdN; i++) if (!memcmp(aps[apOrd[i]].bssid, selB, 6)) return i;
        return apOrdN ? 0 : -1;
    }

    Ap* selAp() {
        int p = selPos();
        return p < 0 ? nullptr : &aps[apOrd[p]];
    }

    void selMove(int d) {
        if (!apOrdN) return;
        int p = selPos() + d;
        if (p < 0) p = 0;
        if (p >= apOrdN) p = apOrdN - 1;
        memcpy(selB, aps[apOrd[p]].bssid, 6);
        selBValid = true;
    }

    void scanStop() {
        if (scanRun) esp_wifi_scan_stop();
        scanRun = false;
        WiFi.scanDelete();
    }

    void scanMerge(int n) {
        uint32_t now = millis();
        for (int i = 0; i < n; i++) {
            wifi_ap_record_t* r = (wifi_ap_record_t*)WiFi.getScanInfoByIndex(i);
            if (!r) continue;
            int k = -1;
            for (int j = 0; j < apN; j++) if (!memcmp(aps[j].bssid, r->bssid, 6)) { k = j; break; }
            if (k < 0) {
                if (apN < AP_MAX) {
                    k = apN++;
                } else {                        // pelno: zastap najdawniej slyszana
                    k = 0;
                    for (int j = 1; j < apN; j++) if (aps[j].seenMs < aps[k].seenMs) k = j;
                }
                memset(&aps[k], 0, sizeof(Ap));
                memcpy(aps[k].bssid, r->bssid, 6);
            }
            Ap& a = aps[k];
            memcpy(a.ssid, r->ssid, 32);
            a.ssid[32] = 0;
            a.rssi   = r->rssi;
            a.ch     = r->primary;
            a.sec    = (uint8_t)r->authmode;
            a.second = (uint8_t)r->second;
            a.phy    = (r->phy_11b ? 1 : 0) | (r->phy_11g ? 2 : 0) | (r->phy_11n ? 4 : 0);
            a.seenMs = now;
        }
        for (int j = 0; j < apN; ) {           // nieslyszane od 60 s znikaja
            if (now - aps[j].seenMs > 60000) aps[j] = aps[--apN];
            else j++;
        }
        sortAps();
    }

    void scanTick(uint32_t now) {
        if (scanRun) {
            int16_t r = WiFi.scanComplete();
            if (r >= 0) {
                scanMerge(r);
                WiFi.scanDelete();
                scanRun    = false;
                scanDurMs  = now - scanStartMs;
                scanCount++;
                nextScanMs = now + 400;
                dirty = true;
            } else if (r == WIFI_SCAN_FAILED || now - scanStartMs > 10000) {
                scanStop();
                nextScanMs = now + 1000;
            }
            return;
        }
        if ((int32_t)(now - nextScanMs) >= 0) {
            if (WiFi.scanNetworks(true, true, false, 130) == WIFI_SCAN_FAILED) {     // limit Arduino = 20 x 130 ms
                nextScanMs = now + 1000;
                return;
            }
            scanRun     = true;
            scanStartMs = now;
        }
    }

    // ------------------------------------------------------------------ nasluch (miernik / ruch)

    enum PromMode : uint8_t { PM_OFF, PM_METER, PM_LOAD };
    volatile uint8_t  promMode = PM_OFF;
    uint8_t           mBssid[6];
    volatile int8_t   mRssi = -127;
    volatile uint32_t mMs   = 0;
    volatile uint32_t mCnt  = 0;
    uint32_t          mCnt0 = 0, mRateMs = 0;
    float             mRate = 0;
    uint8_t           mCh   = 1;
    volatile uint8_t  curCh = 1;
    volatile uint32_t ldF[15], ldB[15], ldD[15], ldX[15];      // ramki: wszystkie, beacony, dane, deauth/disassoc
    float             rF[15], rB[15], rD[15], rX[15];          // ramki/s z ostatniego cyklu
    uint32_t          totX[15];                                // deauth od wejscia
    uint32_t          hopMs = 0, cycleMs = 0, cycleStart = 0, xAlarmMs = 0, xBeepMs = 0;
    uint8_t           xAlarmCh = 0;
    float             xAlarmRate = 0;

    void promCb(void* buf, wifi_promiscuous_pkt_type_t type) {
        const wifi_promiscuous_pkt_t* p = (const wifi_promiscuous_pkt_t*)buf;
        int len = p->rx_ctrl.sig_len;
        if (len < 24) return;
        const uint8_t* f = p->payload;
        if (promMode == PM_METER) {
            if (!memcmp(f + 10, mBssid, 6)) {               // nadawca = wybrany punkt dostepowy
                mRssi = p->rx_ctrl.rssi;
                mMs   = millis();
                mCnt  = mCnt + 1;
            }
            return;
        }
        if (promMode != PM_LOAD) return;
        uint8_t ch = curCh;
        if (ch > 14) return;
        uint8_t ft = (f[0] >> 2) & 3, st = f[0] >> 4;
        ldF[ch]++;
        if (ft == 0 && st == 8) ldB[ch]++;
        if (ft == 2) ldD[ch]++;
        if (ft == 0 && (st == 12 || st == 10)) ldX[ch]++;
    }

    void promOn(uint8_t pm, uint8_t ch) {
        scanStop();
        promMode = PM_OFF;
        esp_wifi_set_promiscuous(false);
        wifi_promiscuous_filter_t flt = {};
        flt.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT | WIFI_PROMIS_FILTER_MASK_DATA;
        esp_wifi_set_promiscuous_filter(&flt);
        esp_wifi_set_promiscuous_rx_cb(&promCb);
        curCh = ch;
        esp_wifi_set_promiscuous(true);
        esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);
        promMode = pm;
    }

    void promOff() {
        if (promMode == PM_OFF) return;
        promMode = PM_OFF;
        esp_wifi_set_promiscuous(false);
        esp_wifi_set_promiscuous_rx_cb(nullptr);
    }

    void loadReset() {
        for (int i = 0; i < 15; i++) {
            ldF[i] = ldB[i] = ldD[i] = ldX[i] = 0;
            rF[i] = rB[i] = rD[i] = rX[i] = 0;
            totX[i] = 0;
        }
        cycleMs = 0;
        xAlarmMs = 0;
        xAlarmCh = 0;
    }

    void loadTick(uint32_t now) {               // co 250 ms nastepny kanal 1..13
        if (now - hopMs < 250) return;
        uint8_t c = curCh;
        float dt = (now - hopMs) / 1000.0f;
        if (hopMs && dt > 0.05f) {
            rF[c] = ldF[c] / dt;
            rB[c] = ldB[c] / dt;
            rD[c] = ldD[c] / dt;
            rX[c] = ldX[c] / dt;
            totX[c] += ldX[c];
            if (ldX[c] >= 5) {                  // >= 20 ramek deauth/s na kanale = podejrzenie ataku
                xAlarmMs   = now;
                xAlarmCh   = c;
                xAlarmRate = rX[c];
                if (now - xBeepMs > 5000) {
                    xBeepMs = now;
                    alarmBeep();
                }
            }
        }
        uint8_t n = c >= 13 ? 1 : c + 1;
        if (n == 1) {
            if (cycleStart) cycleMs = now - cycleStart;
            cycleStart = now;
        }
        ldF[n] = ldB[n] = ldD[n] = ldX[n] = 0;
        curCh = n;
        esp_wifi_set_channel(n, WIFI_SECOND_CHAN_NONE);
        hopMs = now;
        dirty = true;
    }

    // ------------------------------------------------------------------ test polaczenia WiFi

    char        tSsid[33];
    char        tPass[65];
    uint8_t     tBssid[6];
    uint8_t     tCh = 0;
    uint8_t     tSec = 0;
    bool        pwLoaded = false;
    volatile uint32_t evAssocMs = 0, evIpMs = 0;
    volatile int      evReason = 0, evDisc = 0;
    volatile int8_t   liveRssi = 0;
    volatile uint32_t liveSent = 0, liveOk = 0, liveLast = 0;
    volatile bool     liveLastOk = false;
    wifi_event_id_t   evId = 0;

    String pwFind(const char* ssid) {
        String r;
        prefs.begin("wifibt", true);
        for (int i = 0; i < 8; i++) {
            if (prefs.getString(("s" + String(i)).c_str(), "") == String(ssid)) {
                r = prefs.getString(("p" + String(i)).c_str(), "");
                break;
            }
        }
        prefs.end();
        return r;
    }

    void pwSave(const char* ssid, const char* pass) {
        prefs.begin("wifibt", false);
        int slot = -1;
        for (int i = 0; i < 8; i++) {
            if (prefs.getString(("s" + String(i)).c_str(), "") == String(ssid)) { slot = i; break; }
        }
        if (slot < 0) {
            slot = prefs.getUChar("pn", 0) % 8;
            prefs.putUChar("pn", (slot + 1) % 8);
        }
        prefs.putString(("s" + String(slot)).c_str(), ssid);
        prefs.putString(("p" + String(slot)).c_str(), pass);
        prefs.end();
    }

    const char* reasonText(int r) {
        switch (r) {
            case 2: case 15: case 202: case 204: return "zle haslo?";
            case 201: return "nie znaleziono sieci";
            case 203: return "punkt dostepowy odmowil";
            case 200: return "utracony sygnal";
            case 205: return "blad polaczenia";
            case 8: case 3: return "rozlaczony przez punkt dostepowy";
            default: return "";
        }
    }

    struct PingAcc {
        SemaphoreHandle_t done;
        uint32_t ok, sum, mn, mx;
    };

    void pingOk(esp_ping_handle_t h, void* a) {
        PingAcc* p = (PingAcc*)a;
        uint32_t t = 0;
        esp_ping_get_profile(h, ESP_PING_PROF_TIMEGAP, &t, sizeof(t));
        p->ok++;
        p->sum += t;
        if (t < p->mn) p->mn = t;
        if (t > p->mx) p->mx = t;
    }

    void pingTo(esp_ping_handle_t, void*) {}

    void pingEnd(esp_ping_handle_t, void* a) {
        xSemaphoreGive(((PingAcc*)a)->done);
    }

    bool ping(IPAddress ip, int n, uint32_t timeoutMs, PingAcc& acc) {
        acc.ok = acc.sum = acc.mx = 0;
        acc.mn = 0xFFFFFFFF;
        acc.done = xSemaphoreCreateBinary();
        if (!acc.done) return false;
        esp_ping_config_t cfg = ESP_PING_DEFAULT_CONFIG();
        ip_addr_t t;
        IP_ADDR4(&t, ip[0], ip[1], ip[2], ip[3]);
        cfg.target_addr     = t;
        cfg.count           = n;
        cfg.interval_ms     = 200;
        cfg.timeout_ms      = timeoutMs;
        cfg.task_stack_size = 3072;
        esp_ping_callbacks_t cb = {};
        cb.cb_args         = &acc;
        cb.on_ping_success = pingOk;
        cb.on_ping_timeout = pingTo;
        cb.on_ping_end     = pingEnd;
        esp_ping_handle_t h = nullptr;
        if (esp_ping_new_session(&cfg, &cb, &h) != ESP_OK) {
            vSemaphoreDelete(acc.done);
            return false;
        }
        esp_ping_start(h);
        bool fin = xSemaphoreTake(acc.done, pdMS_TO_TICKS(n * (timeoutMs + 300) + 2000)) == pdTRUE;
        esp_ping_stop(h);
        esp_ping_delete_session(h);
        vSemaphoreDelete(acc.done);
        return fin;
    }

    void pingLine(const char* what, int n, PingAcc& a) {
        if (a.ok) tline("ping %s: %u ms (min %u, max %u), %u/%d", what, (unsigned)(a.sum / a.ok), (unsigned)a.mn,
                        (unsigned)a.mx, (unsigned)a.ok, n);
        else tline("ping %s: brak odpowiedzi (0/%d)", what, n);
    }

    bool download(const char* host, const char* path, uint32_t& bytes, uint32_t& ms) {
        WiFiClient c;
        bytes = 0;
        ms = 0;
        if (!c.connect(host, 80, 4000)) return false;
        c.printf("GET %s HTTP/1.1\r\nHost: %s\r\nUser-Agent: T-Deck\r\nConnection: close\r\n\r\n", path, host);
        uint32_t t0 = millis();
        String hdr;
        bool hdrDone = false;
        while (!hdrDone && millis() - t0 < 5000 && !tStop) {        // naglowki
            while (c.available()) {
                char ch = c.read();
                if (hdr.length() < 400) hdr += ch;
                if (hdr.endsWith("\r\n\r\n")) {
                    hdrDone = true;
                    break;
                }
            }
            if (!hdrDone) {
                if (!c.connected()) break;
                delay(2);
            }
        }
        if (!hdrDone || hdr.indexOf(" 200") < 0 || hdr.indexOf(" 200") > 12) {
            c.stop();
            return false;
        }
        static uint8_t buf[2048];
        uint32_t tb = millis();
        while (bytes < 3000000 && millis() - tb < 6000 && !tStop) {
            int a = c.available();
            if (a > 0) {
                int n = c.read(buf, a > (int)sizeof(buf) ? sizeof(buf) : a);
                if (n > 0) bytes += n;
            } else {
                if (!c.connected()) break;
                delay(1);
            }
        }
        ms = millis() - tb;
        c.stop();
        return bytes > 20000;
    }

    void wifiEvent(arduino_event_id_t ev, arduino_event_info_t info) {
        if (ev == ARDUINO_EVENT_WIFI_STA_CONNECTED) evAssocMs = millis();
        else if (ev == ARDUINO_EVENT_WIFI_STA_GOT_IP) evIpMs = millis();
        else if (ev == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) {
            evReason = info.wifi_sta_disconnected.reason;
            evDisc   = evDisc + 1;
        }
    }

    void wifiTestTask(void*) {
        tlN = 0;
        tPhase = 1;
        liveSent = liveOk = liveLast = 0;
        liveLastOk = false;
        tline("Lacze z: %s", ascii(tSsid, 32, 40).c_str());
        tline(" kanal %d, %s", tCh, secName(tSec));
        WiFi.setAutoReconnect(false);
        WiFi.disconnect();                      // stare zdarzenie "rozlaczono" nie moze zepsuc tego testu
        delay(200);
        evAssocMs = evIpMs = 0;
        evReason = 0;
        evDisc = 0;
        uint32_t t0 = millis();
        WiFi.begin(tSsid, tPass[0] ? tPass : nullptr, tCh, tBssid, true);
        bool ok = false;
        while (!tStop) {
            if (evIpMs && WiFi.status() == WL_CONNECTED) {
                ok = true;
                break;
            }
            int er = evReason;                  // szybki koniec tylko przy pewnych bledach (8/3 = nasze rozlaczenie)
            if (evDisc && !evIpMs && (er == 2 || er == 15 || er == 200 || (er >= 201 && er <= 205))) break;
            if (millis() - t0 > 20000) {
                evReason = -1;
                break;
            }
            delay(50);
        }
        if (!ok) {
            if (!tStop) {
                if (evReason == -1) tline("BLAD: brak polaczenia w 20 s");
                else tline("BLAD: nie polaczono (%s kod %d)", reasonText(evReason), evReason);
                if (evAssocMs) tline(" (polaczenie radiowe bylo, adresu IP nie dostal)");
            }
            WiFi.disconnect();
            tPhase = 4;
            tDone = true;
            dirty = true;
            vTaskDelete(nullptr);
            return;
        }
        pwSave(tSsid, tPass);                   // haslo dobre: zapamietaj (8 ostatnich sieci)
        tlN = 0;
        tline("POLACZONO z %s", ascii(tSsid, 32, 38).c_str());
        tline("czas: radio %s s, adres IP po %s s", dec1((evAssocMs - t0) / 1000.0f).c_str(),
              dec1((evIpMs - t0) / 1000.0f).c_str());
        IPAddress ip = WiFi.localIP(), gw = WiFi.gatewayIP(), dns = WiFi.dnsIP(0), mask = WiFi.subnetMask();
        int pre = 0;
        for (int i = 0; i < 4; i++) for (int b = 7; b >= 0; b--) if (mask[i] & (1 << b)) pre++;
        tline("IP %s/%d", ip.toString().c_str(), pre);
        tline("brama %s  DNS %s", gw.toString().c_str(), dns.toString().c_str());
        wifi_ap_record_t ap;
        if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
            tline("kanal %d%s  sygnal %d dBm  802.11%s", ap.primary, ap.second ? " (40 MHz)" : "", ap.rssi,
                  ap.phy_11n ? "n" : (ap.phy_11g ? "g" : "b"));
        }
        tPhase = 2;
        PingAcc a;
        if ((uint32_t)gw != 0 && !tStop) {
            ping(gw, 5, 1000, a);
            pingLine("brama", 5, a);
        }
        bool net = false;
        if (!tStop) {
            IPAddress r;
            uint32_t td = millis();
            bool dok = WiFi.hostByName("www.google.com", r) == 1;
            if (dok) tline("DNS (google.com): %u ms", (unsigned)(millis() - td));
            else tline("DNS: brak odpowiedzi");
            net = dok;
        }
        if (!tStop) {
            ping(IPAddress(1, 1, 1, 1), 5, 1000, a);
            pingLine("internet 1.1.1.1", 5, a);
            if (a.ok) net = true;
        }
        if (!tStop) {
            tline("pobieranie (do 6 s / 3 MB)...");
            uint32_t bytes = 0, ms = 0;
            bool dl = download("speedtest.tele2.net", "/10MB.zip", bytes, ms);
            if (!dl && !tStop) dl = download("proof.ovh.net", "/files/10Mb.dat", bytes, ms);
            if (dl && ms) {
                float mbps = bytes * 8.0f / (ms * 1000.0f);
                tlast("pobieranie: %s Mbit/s (%s MB w %s s)", dec1(mbps).c_str(), dec1(bytes / 1000000.0f).c_str(),
                      dec1(ms / 1000.0f).c_str());
                net = true;
            } else if (!tStop) {
                tlast("pobieranie: nie udalo sie");
            }
        }
        if (!tStop) tline(net ? "INTERNET: dziala" : "INTERNET: brak (siec lokalna bez dostepu?)");
        tPhase = 3;                             // na zywo: sygnal i ping bramy co 1 s
        while (!tStop) {
            uint32_t ts = millis();
            if (WiFi.status() != WL_CONNECTED) {
                tline("polaczenie zerwane (%s kod %d)", reasonText(evReason), evReason);
                tPhase = 4;
                break;
            }
            liveRssi = WiFi.RSSI();
            if ((uint32_t)gw != 0) {
                ping(gw, 1, 900, a);
                liveSent = liveSent + 1;
                liveLastOk = a.ok > 0;
                if (a.ok) {
                    liveOk = liveOk + 1;
                    liveLast = a.sum;
                }
            }
            dirty = true;
            while (!tStop && millis() - ts < 1000) delay(20);
        }
        WiFi.disconnect();
        tDone = true;
        dirty = true;
        vTaskDelete(nullptr);
    }

    void wifiTestStart() {
        if (!tDone) return;
        scanStop();
        promOff();
        tStop = false;
        tDone = false;
        tlN = 0;
        view = V_WTEST;
        if (xTaskCreatePinnedToCore(wifiTestTask, "testwifi", 6144, nullptr, 1, nullptr, 1) != pdPASS) {
            tDone = true;
            tline("BLAD: brak pamieci na test");
        }
        dirty = true;
    }

    void wifiStart() {
        WiFi.persistent(false);                 // hasla nie trafiaja do NVS WiFi (wlasna lista w "wifibt")
        if (!WiFi.mode(WIFI_STA)) {
            setStatus("WiFi nie wystartowal");
            return;
        }
        wifi_country_t c = {};
        memcpy(c.cc, "PL", 3);
        c.schan        = 1;
        c.nchan        = 13;
        c.max_tx_power = 20;
        c.policy       = WIFI_COUNTRY_POLICY_MANUAL;
        esp_wifi_set_country(&c);
        WiFi.disconnect();
        if (!evId) evId = WiFi.onEvent(wifiEvent);
        wifiOn     = true;
        scanRun    = false;
        nextScanMs = millis();
    }

    void wifiStopAll() {
        promOff();
        scanStop();
        if (evId) {
            WiFi.removeEvent(evId);
            evId = 0;
        }
        WiFi.disconnect();
        delay(50);
        WiFi.scanDelete();
        WiFi.mode(WIFI_OFF);
        wifiOn = false;
    }

    // ================================================================== Bluetooth LE

    enum : uint8_t { SP_MESH = 1, SP_KISS = 2, SP_NUS = 4, SP_IBEACON = 8, SP_EDDY = 16 };
    enum : uint8_t { T_NONE, T_AIRTAG, T_FINDMY, T_AIRPODS, T_APPLEFM, T_SMARTTAG, T_TILE, T_CHIPOLO, T_FMDN };

    struct Ble {
        uint8_t  addr[6];           // natywnie: addr[5] = pierwszy bajt adresu
        uint8_t  atype;
        char     name[24];
        uint16_t company;           // 0xFFFF = brak
        uint8_t  appleType, appleLen, appleStat, msType;
        uint16_t uuid[6];
        uint8_t  uuidN;
        uint8_t  special;
        uint16_t appearance;
        int8_t   txPower;           // 127 = brak
        uint8_t  conn;
        int8_t   rssi;
        uint8_t  tracker;
        bool     pos0, alarmed;
        uint32_t firstMs, lastMs, cnt;
        double   la0, lo0;
        float    dist;
    };

    const int       BLE_MAX = 160;
    Ble*            bles = nullptr;
    Ble*            snap = nullptr;         // kopia do rysowania
    volatile int    bleN = 0;
    int             snapN = 0;
    int             bOrd[BLE_MAX];
    int             bOrdN = 0;
    portMUX_TYPE    bleMux = portMUX_INITIALIZER_UNLOCKED;
    volatile bool   bleRun = false;
    bool            bleOwn = false;
    uint8_t         selA[6];
    bool            selAValid = false;
    int             bTop = 0;
    uint32_t        bleTickMs = 0, bleRestartMs = 0;
    uint32_t        bSelLast = 0;           // ostatnia ramka wybranego (miernik)
    int             trackN = 0, trackAlarm = 0, nearN = 0;     // 17.11: nearN = Find My przy wlascicielu

    // 128-bitowe UUID (kolejnosc bajtow jak w ramce: od najmlodszego)
    const uint8_t U_MESH[16] = {0xfd, 0xea, 0x73, 0xe2, 0xca, 0x5d, 0xa8, 0x9f, 0x1f, 0x46, 0xa8, 0x15, 0x18, 0xb2, 0xa1, 0x6b};
    const uint8_t U_NUS[16]  = {0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0, 0x93, 0xf3, 0xa3, 0xb5, 0x01, 0x00, 0x40, 0x6e};
    const uint8_t U_KISS[16] = {0xbb, 0x68, 0x1f, 0x96, 0xb0, 0x01, 0x49, 0xae, 0xc9, 0x46, 0x2a, 0xba, 0x01, 0x00, 0x00, 0x00};

    uint8_t special128(const uint8_t* u) {
        if (!memcmp(u, U_MESH, 16)) return SP_MESH;
        if (!memcmp(u, U_KISS, 16)) return SP_KISS;
        if (!memcmp(u, U_NUS, 16)) return SP_NUS;
        return 0;
    }

    const char* companyName(uint16_t id) {
        switch (id) {
            case 0x004C: return "Apple";
            case 0x0006: return "Microsoft";
            case 0x0075: return "Samsung";
            case 0x00E0: return "Google";
            case 0x0087: return "Garmin";
            case 0x009E: return "Bose";
            case 0x012D: return "Sony";
            case 0x0059: return "Nordic";
            case 0x02E5: return "Espressif";
            case 0x038F: return "Xiaomi";
            case 0x027D: return "Huawei";
            case 0x0157: return "Huami";
            case 0x0171: return "Amazon";
            case 0x006B: return "Polar";
            case 0x0499: return "Ruuvi";
            case 0x05A7: return "Sonos";
            case 0x000A: case 0x001D: return "Qualcomm";
            case 0x000F: return "Broadcom";
            case 0x000D: return "TI";
            case 0x0002: return "Intel";
            case 0x0046: return "MediaTek";
            case 0x0131: return "Cypress";
            case 0x0078: return "Nike";
            default: return nullptr;
        }
    }

    const char* uuidCompany(uint16_t u) {
        switch (u) {
            case 0xFD5A: return "Samsung";
            case 0xFEED: case 0xFEEC: return "Tile";
            case 0xFE33: return "Chipolo";
            case 0xFE95: return "Xiaomi";
            case 0xFE2C: case 0xFE9F: return "Google";
            default: return nullptr;
        }
    }

    String uuidName(uint16_t u) {
        switch (u) {
            case 0x1800: return "dostep (GAP)";
            case 0x1801: return "atrybuty (GATT)";
            case 0x180A: return "info o urzadzeniu";
            case 0x180F: return "bateria";
            case 0x180D: return "puls";
            case 0x1812: return "HID (klaw./mysz)";
            case 0x1816: return "rower: predkosc/kadencja";
            case 0x1818: return "rower: moc";
            case 0x181A: return "czujniki srodowiska";
            case 0x1809: return "termometr";
            case 0x1810: return "cisnienie krwi";
            case 0x181B: case 0x181D: return "waga";
            case 0x1826: return "sprzet fitness";
            case 0x1805: return "czas";
            case 0x1802: return "alarm natychm.";
            case 0x1803: return "utrata polaczenia";
            case 0x1804: return "moc nadawania";
            case 0xFEAA: return "Eddystone";
            case 0xFD5A: return "SmartTag";
            case 0xFEED: case 0xFEEC: return "Tile";
            case 0xFE33: return "Chipolo";
            case 0xFE2C: return "Fast Pair";
            case 0xFE95: return "Xiaomi MiBeacon";
            case 0xFE9F: return "Google";
            default: {
                char b[8];
                snprintf(b, sizeof(b), "%04X", u);
                return String(b);
            }
        }
    }

    const char* trackerName(uint8_t t) {
        switch (t) {
            case T_AIRTAG:   return "AirTag";
            case T_FINDMY:   return "lokalizator Find My";
            case T_AIRPODS:  return "AirPods (Find My)";
            case T_APPLEFM:  return "Apple Find My";
            case T_SMARTTAG: return "Samsung SmartTag";
            case T_TILE:     return "Tile";
            case T_CHIPOLO:  return "Chipolo";
            case T_FMDN:     return "lokalizator Google";
            default:         return "";
        }
    }

    String bleCompany(const Ble& b) {
        const char* c = b.company != 0xFFFF ? companyName(b.company) : nullptr;
        if (c) return c;
        for (int i = 0; i < b.uuidN; i++) {
            c = uuidCompany(b.uuid[i]);
            if (c) return c;
        }
        if (b.tracker == T_SMARTTAG) return "Samsung";
        if (b.tracker == T_FMDN) return "Google";
        return "";
    }

    bool hasUuid(const Ble& b, uint16_t u) {
        for (int i = 0; i < b.uuidN; i++) if (b.uuid[i] == u) return true;
        return false;
    }

    String bleType(const Ble& b) {
        if (b.tracker) return trackerName(b.tracker);
        if (b.special & SP_MESH) return "Meshtastic";
        if (b.special & SP_KISS) return "TNC APRS (KISS)";
        if (b.special & SP_IBEACON) return "iBeacon";
        if (b.company == 0x004C) {
            switch (b.appleType) {
                case 0x07: return "sluchawki Apple";
                case 0x10: return "Apple (iPhone/Mac)";
                case 0x0C: return "Apple Handoff";
                case 0x09: case 0x0A: return "Apple AirPlay";
                case 0x0F: return "Apple Nearby";
                case 0x05: return "Apple AirDrop";
                case 0x12: return "Find My przy wlasc.";     // 17.11: lokalizator przy wlascicielu (bez alarmu)
                default:   return "Apple";
            }
        }
        if (b.company == 0x0006 && b.msType == 0x01) return "komputer Windows";
        if (b.company == 0x0006 && b.msType == 0x03) return "Windows Swift Pair";
        if (hasUuid(b, 0x180D)) return "pulsometr";
        if (hasUuid(b, 0x1812)) return "klawiatura/mysz";
        if (hasUuid(b, 0x1816) || hasUuid(b, 0x1818)) return "czujnik roweru";
        if (hasUuid(b, 0x181A)) return "czujnik srodowiska";
        if (hasUuid(b, 0x1809)) return "termometr";
        if (hasUuid(b, 0x1810)) return "cisnieniomierz";
        if (hasUuid(b, 0x181B) || hasUuid(b, 0x181D)) return "waga";
        if (hasUuid(b, 0x1826)) return "sprzet fitness";
        if (hasUuid(b, 0xFE2C)) return "Fast Pair (sluchawki?)";
        if (hasUuid(b, 0xFE95)) return "Xiaomi MiBeacon";
        if (b.special & SP_EDDY) return "Eddystone";
        if (b.special & SP_NUS) return "UART (Nordic)";
        if (b.appearance) {
            switch (b.appearance >> 6) {
                case 1:  return "telefon";
                case 2:  return "komputer";
                case 3:  return "zegarek";
                case 5:  return "wyswietlacz";
                case 6:  return "pilot";
                case 8:  return "znacznik";
                case 9:  return "brelok";
                case 10: return "odtwarzacz";
                case 12: return "termometr";
                case 13: return "pulsometr";
                case 15: return "klawiatura/mysz";
                case 17: return "czujnik biegu";
                case 18: return "czujnik roweru";
                case 49: return "pulsoksymetr";
                case 81: return "waga";
                default: break;
            }
        }
        return "";
    }

    String bleLabel(const Ble& b, int n) {      // nazwa, a bez nazwy typ albo producent albo koncowka adresu
        if (b.name[0]) return ascii(b.name, 23, n);
        String t = bleType(b);
        if (t.length()) return fit(t, n);
        String c = bleCompany(b);
        if (c.length()) return fit("(" + c + ")", n);
        char m[12];
        snprintf(m, sizeof(m), "..%02X:%02X:%02X", b.addr[2], b.addr[1], b.addr[0]);
        return String(m);
    }

    const char* addrKind(const Ble& b) {
        if (b.atype == 0) return "publiczny";
        uint8_t top = b.addr[5] & 0xC0;
        if (top == 0xC0) return "losowy staly";
        if (top == 0x40) return "losowy zmienny";
        return "losowy jednorazowy";
    }

    void addUuid(Ble& t, uint16_t u) {
        for (int i = 0; i < t.uuidN; i++) if (t.uuid[i] == u) return;
        if (t.uuidN < 6) t.uuid[t.uuidN++] = u;
    }

    void parseAdv(const uint8_t* p, size_t len, Ble& t) {
        size_t i = 0;
        while (i + 1 < len) {
            uint8_t l = p[i];
            if (l == 0 || i + 1 + l > len) break;
            uint8_t ty = p[i + 1];
            const uint8_t* d = p + i + 2;
            int dl = l - 1;
            switch (ty) {
                case 0x08: case 0x09: {
                    int n = dl < 23 ? dl : 23;
                    if (ty == 0x09 || !t.name[0]) {
                        memcpy(t.name, d, n);
                        t.name[n] = 0;
                    }
                    break;
                }
                case 0x02: case 0x03:
                    for (int k = 0; k + 1 < dl; k += 2) addUuid(t, d[k] | (d[k + 1] << 8));
                    break;
                case 0x06: case 0x07:
                    for (int k = 0; k + 15 < dl; k += 16) t.special |= special128(d + k);
                    break;
                case 0x16:
                    if (dl >= 2) {
                        uint16_t u = d[0] | (d[1] << 8);
                        addUuid(t, u);
                        if (u == 0xFEAA) {
                            t.special |= SP_EDDY;
                            if (dl >= 3 && (d[2] == 0x40 || d[2] == 0x41)) t.tracker = T_FMDN;
                        }
                    }
                    break;
                case 0x0A:
                    if (dl >= 1) t.txPower = (int8_t)d[0];
                    break;
                case 0x19:
                    if (dl >= 2) t.appearance = d[0] | (d[1] << 8);
                    break;
                case 0xFF:
                    if (dl >= 2) {
                        t.company = d[0] | (d[1] << 8);
                        if (t.company == 0x004C && dl >= 3) {
                            t.appleType = d[2];
                            t.appleLen  = dl >= 4 ? d[3] : 0;
                            t.appleStat = dl >= 5 ? d[4] : 0;
                            if (t.appleType == 0x02 && t.appleLen == 0x15) t.special |= SP_IBEACON;
                        }
                        if (t.company == 0x0006 && dl >= 3) t.msType = d[2];
                    }
                    break;
            }
            i += 1 + l;
        }
        // lokalizatory
        if (t.company == 0x004C && t.appleType == 0x12 && t.appleLen == 0x19) {     // Find My, z dala od wlasciciela
            switch (t.appleStat & 0x30) {
                case 0x10: t.tracker = T_AIRTAG; break;
                case 0x20: t.tracker = T_FINDMY; break;
                case 0x30: t.tracker = T_AIRPODS; break;
                default:   t.tracker = T_APPLEFM; break;
            }
        }
        if (hasUuid(t, 0xFD5A)) t.tracker = T_SMARTTAG;
        if (hasUuid(t, 0xFEED) || hasUuid(t, 0xFEEC)) t.tracker = T_TILE;
        if (hasUuid(t, 0xFE33)) t.tracker = T_CHIPOLO;
    }

    class ScanCb : public NimBLEAdvertisedDeviceCallbacks {
        void onResult(NimBLEAdvertisedDevice* d) override {
            if (!bleRun || !bles) return;
            Ble t;
            memset(&t, 0, sizeof(t));
            t.company = 0xFFFF;
            t.txPower = 127;
            NimBLEAddress a = d->getAddress();
            memcpy(t.addr, a.getNative(), 6);
            t.atype = d->getAddressType();
            t.rssi  = (int8_t)d->getRSSI();
            t.conn  = d->isConnectable() ? 1 : 0;
            parseAdv(d->getPayload(), d->getPayloadLength(), t);
            uint32_t now = millis();
            portENTER_CRITICAL(&bleMux);
            int k = -1;
            for (int i = 0; i < bleN; i++) if (!memcmp(bles[i].addr, t.addr, 6)) { k = i; break; }
            if (k < 0) {
                if (bleN < BLE_MAX) {
                    k = bleN;
                    bleN = bleN + 1;
                } else {                        // pelno: zastap najdawniej slyszane (nie lokalizator)
                    k = -1;
                    for (int i = 0; i < bleN; i++) {
                        if (bles[i].tracker) continue;
                        if (k < 0 || bles[i].lastMs < bles[k].lastMs) k = i;
                    }
                }
                if (k >= 0) {
                    bles[k] = t;
                    bles[k].firstMs = now;
                    bles[k].lastMs  = now;
                    bles[k].cnt     = 1;
                }
            } else {
                Ble& b = bles[k];
                b.rssi   = t.rssi;
                b.lastMs = now;
                b.cnt++;
                b.atype  = t.atype;
                if (t.name[0]) memcpy(b.name, t.name, sizeof(b.name));
                if (t.company != 0xFFFF) {
                    b.company   = t.company;
                    b.appleType = t.appleType;
                    b.appleLen  = t.appleLen;
                    b.appleStat = t.appleStat;
                    b.msType    = t.msType;
                }
                for (int i = 0; i < t.uuidN; i++) addUuid(b, t.uuid[i]);
                b.special |= t.special;
                if (t.appearance) b.appearance = t.appearance;
                if (t.txPower != 127) b.txPower = t.txPower;
                if (t.conn) b.conn = 1;
                if (t.tracker) b.tracker = t.tracker;
            }
            portEXIT_CRITICAL(&bleMux);
        }
    };

    ScanCb scanCb;

    void bleScanStart() {
        NimBLEScan* sc = NimBLEDevice::getScan();
        sc->setAdvertisedDeviceCallbacks(&scanCb, true);
        sc->setActiveScan(true);                // odpowiedzi na skan = nazwy urzadzen
        sc->setInterval(100);
        sc->setWindow(90);
        sc->setDuplicateFilter(false);          // kazda ramka = biezacy RSSI
        sc->setMaxResults(0);                   // wyniki tylko przez callback (bez listy w NimBLE)
        sc->start(0, nullptr, false);
        bleRestartMs = millis();
    }

    void bleStart() {
        bleOwn = !NimBLEDevice::getInitialized();
        if (bleOwn) NimBLEDevice::init("");
        bleRun = true;
        bleScanStart();
    }

    void bleStopAll() {
        bleRun = false;
        if (NimBLEDevice::getInitialized()) {
            NimBLEScan* sc = NimBLEDevice::getScan();
            sc->stop();
            delay(50);
            sc->setAdvertisedDeviceCallbacks(nullptr);
            sc->clearResults();
            if (bleOwn) NimBLEDevice::deinit(true);
        }
        bleOwn = false;
    }

    void bleSnapshot() {                        // kopia tablicy do rysowania + porzadek wg sygnalu
        uint32_t now = millis();
        portENTER_CRITICAL(&bleMux);
        snapN = bleN;
        memcpy(snap, bles, sizeof(Ble) * snapN);
        portEXIT_CRITICAL(&bleMux);
        bOrdN = 0;
        trackN = trackAlarm = nearN = 0;
        for (int i = 0; i < snapN; i++) {
            if (snap[i].tracker) {
                trackN++;
                if (snap[i].alarmed) trackAlarm++;
            } else if (snap[i].company == 0x004C && snap[i].appleType == 0x12) {
                nearN++;                        // 17.11 (uzytkownik: "AirTag na liscie, a lokalizatory 0"): krotka ramka
            }                                   // Find My = AirTag / akcesorium PRZY wlascicielu (alarm tylko z dala)
            if (now - snap[i].lastMs > 60000) continue;      // na liscie tylko slyszane w ostatniej minucie
            bOrd[bOrdN++] = i;
        }
        auto key = [&](int i) { return (int)snap[i].rssi - (now - snap[i].lastMs > 10000 ? 100 : 0); };
        for (int i = 1; i < bOrdN; i++) {
            int v = bOrd[i], k = key(v), j = i - 1;
            while (j >= 0 && key(bOrd[j]) < k) {
                bOrd[j + 1] = bOrd[j];
                j--;
            }
            bOrd[j + 1] = v;
        }
    }

    int bSelPos() {
        if (!selAValid) return bOrdN ? 0 : -1;
        for (int i = 0; i < bOrdN; i++) if (!memcmp(snap[bOrd[i]].addr, selA, 6)) return i;
        return -1;
    }

    const Ble* bSel() {                         // wybrane urzadzenie (tez spoza listy - np. lokalizator)
        if (!selAValid) return bOrdN ? &snap[bOrd[0]] : nullptr;
        for (int i = 0; i < snapN; i++) if (!memcmp(snap[i].addr, selA, 6)) return &snap[i];
        return nullptr;
    }

    void bSelMove(int d) {
        if (!bOrdN) return;
        int p = bSelPos();
        if (p < 0) p = 0;
        else p += d;
        if (p < 0) p = 0;
        if (p >= bOrdN) p = bOrdN - 1;
        memcpy(selA, snap[bOrd[p]].addr, 6);
        selAValid = true;
    }

    // lokalizatory: lista (snapshot) - ktore sa w snap
    int  tOrd[BLE_MAX];
    int  tOrdN = 0;
    int  tSelPos = 0;

    void trackList() {
        uint32_t now = millis();
        tOrdN = 0;
        for (int i = 0; i < snapN; i++) if (snap[i].tracker) tOrd[tOrdN++] = i;
        auto key = [&](int i) { return (snap[i].alarmed ? 1000 : 0) + (int)snap[i].rssi - (now - snap[i].lastMs > 60000 ? 200 : 0); };
        for (int i = 1; i < tOrdN; i++) {
            int v = tOrd[i], k = key(v), j = i - 1;
            while (j >= 0 && key(tOrd[j]) < k) {
                tOrd[j + 1] = tOrd[j];
                j--;
            }
            tOrd[j + 1] = v;
        }
        if (tSelPos >= tOrdN) tSelPos = tOrdN ? tOrdN - 1 : 0;
    }

    void bleTick(uint32_t now) {                // co 2 s: sprzatanie, pozycja lokalizatorow, alarm
        if (now - bleTickMs < 2000) return;
        bleTickMs = now;
        double la = 0, lo = 0;
        bool fix = gpsFix(la, lo);
        int newAlarm = -1;
        portENTER_CRITICAL(&bleMux);
        for (int i = 0; i < bleN; ) {
            Ble& b = bles[i];
            uint32_t age = now - b.lastMs;
            if ((!b.tracker && age > 90000) || (b.tracker && age > 1800000)) {
                bles[i] = bles[bleN - 1];
                bleN = bleN - 1;
                continue;
            }
            if (b.tracker && fix && age < 60000) {
                if (!b.pos0) {
                    b.la0 = la;
                    b.lo0 = lo;
                    b.pos0 = true;
                } else {
                    float d = distM(b.la0, b.lo0, la, lo);
                    if (d > b.dist) b.dist = d;
                }
            }
            if (b.tracker && !b.alarmed && b.pos0 && now - b.firstMs >= 600000 && b.dist >= 500.0f && age < 60000) {
                b.alarmed = true;
                newAlarm = i;
            }
            i++;
        }
        uint8_t nt = newAlarm >= 0 ? bles[newAlarm].tracker : 0;
        portEXIT_CRITICAL(&bleMux);
        if (newAlarm >= 0) {
            setStatus(String("UWAGA: ") + trackerName(nt) + " jedzie z Toba!");
            alarmBeep();
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_WARN, "BT", "lokalizator jedzie z nami: %s", trackerName(nt));
        }
        // skan przerwany (np. przez polaczenie) - wznow
        if (bleRun && tDone && now - bleRestartMs > 3000 && !NimBLEDevice::getScan()->isScanning()) bleScanStart();
    }

    // ------------------------------------------------------------------ polaczenie BLE (odczyt)

    uint8_t     cAddr[6];
    uint8_t     cType = 0;
    char        cLabel[30];

    String attStr(const NimBLEAttValue& v) {
        char b[48];
        int n = v.size() < sizeof(b) - 1 ? v.size() : sizeof(b) - 1;
        memcpy(b, v.data(), n);
        b[n] = 0;
        return ascii(b, n, 40);
    }

    String remoteUuid(const NimBLEUUID& u) {
        if (u.bitSize() == 16) return uuidName(u.getNative()->u16.value);
        if (u.bitSize() == 128) {
            uint8_t s = special128(u.getNative()->u128.value);
            if (s == SP_MESH) return "Meshtastic";
            if (s == SP_KISS) return "APRS KISS";
            if (s == SP_NUS) return "UART (Nordic)";
            return "128-bit " + String(u.toString().c_str()).substring(0, 8);
        }
        return "32-bit";
    }

    String readChr(NimBLEClient* c, uint16_t svc, uint16_t chr) {
        NimBLERemoteService* s = c->getService(NimBLEUUID(svc));
        if (!s) return "";
        NimBLERemoteCharacteristic* ch = s->getCharacteristic(NimBLEUUID(chr));
        if (!ch || !ch->canRead()) return "";
        NimBLEAttValue v = ch->readValue();
        if (chr == 0x2A19) return v.size() ? String((int)v.data()[0]) + "%" : "";
        return attStr(v);
    }

    void bleConnTask(void*) {
        tlN = 0;
        tPhase = 1;
        tline("Lacze z: %s", cLabel);
        NimBLEScan* sc = NimBLEDevice::getScan();
        sc->stop();
        delay(100);
        NimBLEClient* c = NimBLEDevice::createClient();
        bool ok = false;
        if (c) {
            c->setConnectTimeout(8);
            uint64_t v = 0;
            for (int i = 5; i >= 0; i--) v = (v << 8) | cAddr[i];
            NimBLEAddress a(v, cType);
            uint32_t t0 = millis();
            ok = !tStop && c->connect(a, true);
            if (ok) {
                tline("POLACZONO w %s s", dec1((millis() - t0) / 1000.0f).c_str());
                tPhase = 2;
                std::vector<NimBLERemoteService*>* sv = c->getServices(true);
                int n = sv ? (int)sv->size() : 0;
                String l;
                for (int i = 0; i < n && !tStop; i++) {
                    String u = remoteUuid((*sv)[i]->getUUID());
                    if (l.length() + u.length() + 2 > 50) {
                        tline(" %s", l.c_str());
                        l = "";
                    }
                    l += (l.length() ? ", " : "") + u;
                }
                tline("uslugi (%d):", n);
                if (l.length()) tline(" %s", l.c_str());
                struct { uint16_t s, c; const char* what; } R[] = {
                    {0x1800, 0x2A00, "nazwa"}, {0x180A, 0x2A29, "producent"}, {0x180A, 0x2A24, "model"},
                    {0x180A, 0x2A26, "firmware"}, {0x180A, 0x2A27, "sprzet"}, {0x180A, 0x2A28, "oprogramowanie"},
                    {0x180F, 0x2A19, "bateria"}};
                int got = 0;
                for (auto& r : R) {
                    if (tStop || !c->isConnected()) break;
                    String v = readChr(c, r.s, r.c);
                    if (v.length()) {
                        tline("%s: %s", r.what, v.c_str());
                        got++;
                    }
                }
                if (!got && !tStop) tline(" (brak danych do odczytu bez parowania)");
                c->disconnect();
            } else if (!tStop) {
                tline("BLAD: nie polaczono");
                tline(" urzadzenie nie przyjmuje polaczen, wymaga");
                tline(" parowania albo jest za daleko");
            }
            NimBLEDevice::deleteClient(c);
        } else {
            tline("BLAD: brak pamieci na polaczenie");
        }
        tPhase = 4;
        tDone = true;
        dirty = true;
        vTaskDelete(nullptr);
    }

    void bleConnStart(const Ble& b) {
        if (!tDone) return;
        memcpy(cAddr, b.addr, 6);
        cType = b.atype;
        String l = bleLabel(b, 28);
        strncpy(cLabel, l.c_str(), sizeof(cLabel) - 1);
        cLabel[sizeof(cLabel) - 1] = 0;
        tStop = false;
        tDone = false;
        tlN = 0;
        view = V_BCONN;
        if (xTaskCreatePinnedToCore(bleConnTask, "testbt", 6144, nullptr, 1, nullptr, 1) != pdPASS) {
            tDone = true;
            tline("BLAD: brak pamieci na test");
        }
        dirty = true;
    }

    // ================================================================== ekrany WiFi

    void drawWList() {
        uint32_t now = millis();
        sortAps();
        header("WiFi  " + String(apN) + " sieci", scanCount ? "skan " + dec1(scanDurMs / 1000.0f) + " s" : "skanuje...");
        small(4, 20, "SIEC", C_DIM);
        small(112, 20, "KAN dBm", C_DIM);
        small(206, 20, "ZABEZP. STD", C_DIM);
        const int ROWS = 19, Y0 = 31;
        int sp = selPos();
        if (sp >= 0) {
            if (sp < listTop) listTop = sp;
            if (sp >= listTop + ROWS) listTop = sp - ROWS + 1;
        }
        if (listTop > apOrdN - ROWS) listTop = apOrdN > ROWS ? apOrdN - ROWS : 0;
        if (listTop < 0) listTop = 0;
        for (int r = 0; r < ROWS && listTop + r < apOrdN; r++) {
            const Ap& a = aps[apOrd[listTop + r]];
            int y = Y0 + r * 10;
            bool st = apStale(a, now);
            if (listTop + r == sp) g().fillRect(0, y - 1, 320, 10, C_SELBG);
            uint16_t c = st ? C_DIM : 0xFFFF;
            small(4, y, apName(a, 17), a.ssid[0] ? c : C_DIM);
            small(112, y, padL(String(a.ch), 2), c);
            small(130, y, String(a.rssi), st ? C_DIM : rssiColor(a.rssi));
            rssiBar(154, y + 1, 46, 6, st ? -100 : a.rssi);
            small(206, y, secName(a.sec), a.sec == 0 ? C_WARN : c);
            small(250, y, stdName(a), c);
            if (st) small(280, y, ago(now - a.seenMs), C_DIM);
        }
        scrollBar(Y0, ROWS, apOrdN, listTop, sp);
        if (!apOrdN) small(60, 110, scanCount ? "nie slychac zadnej sieci 2,4 GHz" : "szukam sieci...", C_DIM);
        footer("ENT miernik P test K kanaly O ruch I info Q wyjdz");
    }

    void drawWChan() {
        uint32_t now = millis();
        sortAps();
        header("KANALY WiFi 2,4 GHz", String(apN) + " sieci");
        const int x0 = 26, unit = 18, yTop = 24, yBot = 190;
        auto xOf = [&](float ch) { return x0 + (int)((ch + 1.0f) * unit); };
        auto yOf = [&](float r) { return yTop + (int)((-30.0f - r) * (yBot - yTop) / 70.0f); };
        for (int d = -40; d >= -100; d -= 10) {
            int y = yOf(d);
            for (int x = x0; x < 316; x += 3) g().drawPixel(x, y, C_GRID);
            small(2, y - 3, String(d), C_DIM);
        }
        for (int ch = 1; ch <= 13; ch++) {
            int x = xOf(ch);
            g().drawFastVLine(x, yBot, 3, C_DIM);
            small(x - (ch >= 10 ? 6 : 3), yBot + 5, String(ch), (ch == 1 || ch == 6 || ch == 11) ? 0xFFFF : C_DIM);
        }
        static const uint16_t PAL[8] = {0x07FF, 0xFFE0, 0xF81F, 0x07E0, 0xFD20, 0x841F, 0xFBEF, 0xAFE5};
        // od najslabszej (pod spodem) do najsilniejszej
        int drawn = 0;
        for (int k = apOrdN - 1; k >= 0; k--) {
            const Ap& a = aps[apOrd[k]];
            if (apStale(a, now) || a.ch < 1 || a.ch > 14) continue;
            float c = a.ch, hw = 2.0f;
            if (a.second == 1) { c += 2.0f; hw = 4.0f; }        // HT40 powyzej
            else if (a.second == 2) { c -= 2.0f; hw = 4.0f; }   // HT40 ponizej
            uint16_t col = PAL[apOrd[k] % 8];
            int px = -1, py = -1;
            for (float d = -hw; d <= hw + 0.01f; d += 0.25f) {
                float v = -100.0f + (a.rssi + 100.0f) * (1.0f - (d / hw) * (d / hw));
                int x = xOf(c + d), y = yOf(v);
                if (px >= 0) g().drawLine(px, py, x, y, col);
                px = x;
                py = y;
            }
            drawn++;
        }
        // podpisy: 8 najsilniejszych, bez nakladania
        int16_t bx[8][2];
        int bn = 0;
        for (int k = 0; k < apOrdN && bn < 8; k++) {
            const Ap& a = aps[apOrd[k]];
            if (apStale(a, now)) continue;
            float c = a.ch + (a.second == 1 ? 2.0f : (a.second == 2 ? -2.0f : 0.0f));
            String s = apName(a, 9);
            int w = 6 * s.length(), x = xOf(c) - w / 2, y = yOf(a.rssi) - 10;
            if (x < x0) x = x0;
            if (x + w > 318) x = 318 - w;
            if (y < yTop) y = yTop;
            bool clash = false;
            for (int i = 0; i < bn; i++) if (abs(bx[i][1] - y) < 9 && x < bx[i][0] + 60 && x + w > bx[i][0]) clash = true;
            if (clash) continue;
            small(x, y, s, PAL[apOrd[k] % 8]);
            bx[bn][0] = x;
            bx[bn][1] = y;
            bn++;
        }
        // zajetosc kanalow: suma mocy sieci (mW) wazona nakladaniem sie (20 MHz = +-2 kanaly)
        float load[15] = {0};
        int cnt[15] = {0};
        for (int k = 0; k < apOrdN; k++) {
            const Ap& a = aps[apOrd[k]];
            if (apStale(a, now) || a.ch < 1 || a.ch > 13) continue;
            cnt[a.ch]++;
            float pw = powf(10.0f, a.rssi / 10.0f);
            float c = a.ch + (a.second == 1 ? 2.0f : (a.second == 2 ? -2.0f : 0.0f)), hw = a.second ? 4.0f : 2.0f;
            for (int ch = 1; ch <= 13; ch++) {
                float ov = 1.0f - fabsf(ch - c) / (hw + 2.0f);
                if (ov > 0) load[ch] += pw * ov;
            }
        }
        int best = 1, best3 = 1;
        for (int ch = 1; ch <= 13; ch++) if (load[ch] < load[best]) best = ch;
        const int T3[3] = {1, 6, 11};
        for (int i = 0; i < 3; i++) if (load[T3[i]] < load[best3]) best3 = T3[i];
        small(4, 206, "sieci: kan.1: " + String(cnt[1]) + "  kan.6: " + String(cnt[6]) + "  kan.11: " + String(cnt[11]) +
                      "  inne: " + String(drawn - cnt[1] - cnt[6] - cnt[11]), C_TXT2);
        small(4, 216, "najmniej zajety: kan. " + String(best3) + " (z 1/6/11), " + String(best) + " (wszystkie)", C_GREEN);
        footer("Q / kulka w lewo wstecz   I info");
    }

    void drawWMeter() {
        uint32_t now = millis();
        Ap* a = selAp();
        header("MIERNIK WiFi", "kanal " + String(mCh));
        if (a) {
            big(4, 36, apName(*a, 26), 0xFFFF);
            small(4, 42, macStr(a->bssid, false) + "  " + secName(a->sec) + "  802.11" + stdName(*a), C_DIM);
        }
        bool fresh = mMs && now - mMs < 3000;
        drawMeterCore(mShow, fresh, 92);
        small(4, 212, "ramek/s " + dec1(mRate) + "   dzwiek " + sndName(), C_TXT2);
        footer("T dzwiek  W/S inna siec  P test  Q wstecz  I info");
    }

    void drawWLoad() {
        uint32_t now = millis();
        header("RUCH NA KANALACH", cycleMs ? "cykl " + dec1(cycleMs / 1000.0f) + " s" : "pomiar...");
        bool alarm = xAlarmMs && now - xAlarmMs < 15000;
        if (alarm) {
            g().fillRect(0, 19, 320, 11, C_RED);
            small(3, 21, "UWAGA: deauth na kan. " + String(xAlarmCh) + " (" + String((int)xAlarmRate) + "/s) - mozliwy atak", 0xFFFF);
        }
        const int yb = 170, hmax = 132;
        int maxCh = 1;
        float lmax = log10f(2001.0f);
        for (int ch = 1; ch <= 13; ch++) {
            int x = 14 + (ch - 1) * 23;
            float f = rF[ch];
            if (f > rF[maxCh]) maxCh = ch;
            int h = (int)(log10f(1.0f + f) / lmax * hmax);
            if (h > hmax) h = hmax;
            int hb = f > 0 ? (int)(h * rB[ch] / f) : 0;
            g().fillRect(x, yb - h, 19, h - hb, C_GREEN);           // dane i reszta
            g().fillRect(x, yb - hb, 19, hb, C_DIM);                // beacony
            if (ch == curCh) g().drawRect(x - 1, yb - hmax - 1, 21, hmax + 2, C_GRID);
            String v = f >= 1000 ? dec1(f / 1000.0f) + "k" : String((int)lroundf(f));
            small(x + 10 - 3 * v.length(), yb - h - 9, v, 0xFFFF);
            if (rX[ch] >= 1.0f) small(x + 4, yb - h - 18, "X" + String((int)rX[ch]), C_RED);
            small(x + (ch >= 10 ? 4 : 7), yb + 3, String(ch), (ch == 1 || ch == 6 || ch == 11) ? 0xFFFF : C_DIM);
        }
        int nets = 0;
        for (int i = 0; i < apN; i++) if (aps[i].ch == maxCh) nets++;      // z listy (w czasie nasluchu skan stoi)
        small(4, 184, "ramek/s (zielone dane, szare beacony), X = deauth/s", C_DIM);
        small(4, 196, "najwiecej ruchu: kan. " + String(maxCh) + " (" + String((int)rF[maxCh]) + " ramek/s, " +
                      String(nets) + " sieci)", C_TXT2);
        uint32_t tx = 0;
        for (int ch = 1; ch <= 13; ch++) tx += totX[ch];
        small(4, 206, "ramki rozlaczajace (deauth) od wejscia: " + String(tx), tx ? C_WARN : C_TXT2);
        small(4, 216, String("dzwiek alarmu: ") + (alarmSnd ? "wl." : "wyl."), C_DIM);
        footer("T dzwiek alarmu  Q / kulka w lewo wstecz  I info");
    }

    void drawWPass() {
        header("TEST WiFi - HASLO", "");
        big(4, 40, ascii(tSsid, 32, 27), 0xFFFF);
        small(4, 48, "kanal " + String(tCh) + ", " + secName(tSec), C_DIM);
        String p = String(tPass);
        small(4, 70, "haslo (" + String(p.length()) + " zn.):", C_TXT2);
        String shown = p + "_";
        for (int l = 0; l < 4; l++) {
            String part = shown.substring(min((int)shown.length(), l * 26), min((int)shown.length(), (l + 1) * 26));
            if (!part.length()) break;
            big(4, 98 + l * 18, part, 0xFFFF);
        }
        if (pwLoaded) small(4, 176, "zapamietane haslo - ENTER, zeby uzyc", C_GREEN);
        small(4, 190, "Alt + klawisz = cyfry i znaki, Shift = wielkie", C_DIM);
        small(4, 200, "Haslo zapisze sie po udanym polaczeniu.", C_DIM);
        footer("ENTER polacz  Backspace usun  kulka w lewo anuluj");
    }

    void drawTestCommon(const char* title) {
        bool live = tPhase == 3;
        header(title, tDone ? (tPhase == 4 ? "koniec" : "") : (live ? "na zywo" : "test..."), live ? C_GREEN : 0xFFFF);
        drawLines(22);
    }

    void drawWTest() {
        drawTestCommon("TEST WiFi");
        if (tPhase == 3) {
            int r = liveRssi;
            g().drawFastHLine(0, 170, 320, C_GRID);
            int x = big(4, 190, String(r) + " dBm", rssiColor(r));
            rssiBar(x + 8, 180, 316 - x - 8, 10, r);
            uint32_t s = liveSent, o = liveOk;
            String pl = s ? "ping bramy " + (liveLastOk ? String((unsigned)liveLast) + " ms" : String("brak")) +
                            "  straty " + String((unsigned)((s - o) * 100 / s)) + "% (" + String((unsigned)s) + ")" : "ping bramy...";
            small(4, 200, pl, liveLastOk ? C_TXT2 : C_WARN);
            small(4, 212, "chodz z T-Deckiem: sygnal i ping na zywo", C_DIM);
        } else if (!tDone) {
            small(4, 212, "czekaj...", C_DIM);
        }
        footer("R powtorz  Q rozlacz i wstecz  I info");
    }

    // ================================================================== ekrany BT

    void drawBList() {
        uint32_t now = millis();
        header("BLUETOOTH LE  " + String(bOrdN) + " urz.", trackAlarm ? "ALARM lokalizator!" : "lokalizatory: " + String(trackN + nearN),
               trackAlarm ? C_RED : 0xFFFF);
        small(4, 20, "NAZWA / TYP", C_DIM);
        small(130, 20, "PRODUCENT", C_DIM);
        small(190, 20, "dBm", C_DIM);
        const int ROWS = 19, Y0 = 31;
        int sp = bSelPos();
        if (sp >= 0) {
            if (sp < bTop) bTop = sp;
            if (sp >= bTop + ROWS) bTop = sp - ROWS + 1;
        }
        if (bTop > bOrdN - ROWS) bTop = bOrdN > ROWS ? bOrdN - ROWS : 0;
        if (bTop < 0) bTop = 0;
        for (int r = 0; r < ROWS && bTop + r < bOrdN; r++) {
            const Ble& b = snap[bOrd[bTop + r]];
            int y = Y0 + r * 10;
            bool st = now - b.lastMs > 10000;
            if (bTop + r == sp) g().fillRect(0, y - 1, 320, 10, C_SELBG);
            uint16_t c = st ? C_DIM : (b.tracker ? C_WARN : 0xFFFF);
            small(4, y, bleLabel(b, 20), b.name[0] ? c : (st ? C_DIM : C_TXT2));
            small(130, y, fit(bleCompany(b), 9), st ? C_DIM : C_TXT2);
            small(190, y, String(b.rssi), st ? C_DIM : rssiColor(b.rssi));
            rssiBar(212, y + 1, 40, 6, st ? -100 : b.rssi);
            small(258, y, ago(now - b.lastMs), C_DIM);
            if (b.conn) small(288, y, "P", C_DIM);
            if (b.tracker) small(300, y, "L", b.alarmed ? C_RED : C_WARN);
            else if (b.company == 0x004C && b.appleType == 0x12) small(300, y, "l", C_DIM);   // 17.11: Find My przy wlasc.
        }
        scrollBar(Y0, ROWS, bOrdN, bTop, sp);
        if (!bOrdN) small(70, 110, "szukam urzadzen Bluetooth LE...", C_DIM);
        footer("ENT szczegoly L lokalizatory P polacz I info Q");
    }

    void drawBDetail() {
        uint32_t now = millis();
        const Ble* b = bSel();
        header("BT: " + (b ? bleLabel(*b, 22) : String("-")), "");
        if (!b) {
            small(4, 40, "urzadzenie zniknelo z listy", C_DIM);
            footer("Q / kulka w lewo wstecz");
            return;
        }
        small(4, 22, macStr(b->addr, true) + "  (" + addrKind(*b) + ")", C_TXT2);
        String typ = bleType(*b), pr = bleCompany(*b);
        String l2 = (pr.length() ? "producent: " + pr : String("producent: ?"));
        if (b->company != 0xFFFF && !companyName(b->company)) {
            char h[12];
            snprintf(h, sizeof(h), " (id %04X)", b->company);
            l2 += h;
        }
        if (typ.length()) l2 += "  typ: " + typ;
        small(4, 32, fit(l2, 53), b->tracker ? C_WARN : 0xFFFF);
        String us;
        for (int i = 0; i < b->uuidN; i++) us += (i ? ", " : "") + uuidName(b->uuid[i]);
        if (b->special & SP_MESH) us += String(us.length() ? ", " : "") + "Meshtastic";
        if (b->special & SP_KISS) us += String(us.length() ? ", " : "") + "APRS KISS";
        if (b->special & SP_NUS) us += String(us.length() ? ", " : "") + "UART";
        small(4, 42, fit("uslugi: " + (us.length() ? us : String("-")), 53), C_TXT2);
        float span = (b->lastMs - b->firstMs) / 1000.0f;
        String l4 = String("polaczenia: ") + (b->conn ? "tak" : "nie");
        if (b->txPower != 127) l4 += "  moc nad. " + String(b->txPower) + " dBm";
        if (span > 2.0f) l4 += "  ramek/s " + dec1(b->cnt / span);
        small(4, 52, fit(l4, 53), C_TXT2);
        bool fresh = now - b->lastMs < 3000;
        drawMeterCore(mShow, fresh, 98);
        String l5;
        if (b->tracker) {
            l5 = "lokalizator: z Toba od " + ago(now - b->firstMs);
            if (b->pos0) l5 += ", " + km(b->dist);
            if (b->alarmed) l5 += "  ALARM";
        } else {
            l5 = "widziany od " + ago(now - b->firstMs) + ", ostatnio " + ago(now - b->lastMs) + " temu";
        }
        small(4, 212, fit(l5 + "  dzwiek " + sndName(), 53), b->alarmed ? C_RED : C_TXT2);
        footer("T dzwiek  W/S inne  P polacz  Q wstecz  I info");
    }

    void drawBTrack() {
        uint32_t now = millis();
        trackList();
        header("LOKALIZATORY", String(tOrdN) + (nearN ? " +" + String(nearN) + " przy wlasc." : String("")) +
               (trackAlarm ? "  ALARM!" : ""), trackAlarm ? C_RED : 0xFFFF);
        small(4, 20, "TYP", C_DIM);
        small(118, 20, "dBm  Z TOBA  DROGA", C_DIM);
        for (int r = 0; r < 14 && r < tOrdN; r++) {
            const Ble& b = snap[tOrd[r]];
            int y = 31 + r * 10;
            bool gone = now - b.lastMs > 60000;
            if (r == tSelPos) g().fillRect(0, y - 1, 320, 10, C_SELBG);
            uint16_t c = gone ? C_DIM : (b.alarmed ? C_RED : 0xFFFF);
            small(4, y, fit(trackerName(b.tracker), 18), c);
            small(118, y, gone ? String("---") : String(b.rssi), gone ? C_DIM : rssiColor(b.rssi));
            small(148, y, ago(now - b.firstMs), c);
            small(190, y, b.pos0 ? km(b.dist) : String("bez GPS"), c);
            if (b.alarmed) small(250, y, "JEDZIE!", C_RED);
            else if (gone) small(250, y, "brak " + ago(now - b.lastMs), C_DIM);
        }
        if (!tOrdN) small(40, 70, "brak lokalizatorow w poblizu", C_GREEN);
        small(4, 176, "AirTag i inne Find My (z dala od wlasciciela),", C_DIM);
        small(4, 186, "SmartTag, Tile, Chipolo, Google. ALARM: ten sam", C_DIM);
        small(4, 196, "lokalizator z Toba ponad 10 min i 500 m (GPS).", C_DIM);
        double la, lo;
        small(4, 208, gpsFix(la, lo) ? "GPS: jest" : "GPS: brak - droga nie liczona, alarm nie zadziala", gpsFix(la, lo) ? C_GREEN : C_WARN);
        footer("ENT szukaj (miernik)  Q / kulka w lewo wstecz  I info");
    }

    void drawBConn() {
        drawTestCommon("POLACZENIE BT");
        if (!tDone) small(4, 212, "czekaj (do 8 s)...", C_DIM);
        footer("R powtorz  Q wstecz  I info");
    }

    // ================================================================== rysowanie, petla, klawisze

    void draw() {
        if (mode == BT) bleSnapshot();
        TFTCANVAS_Utils::clear();
        switch (view) {
            case V_WLIST:   drawWList(); break;
            case V_WCHAN:   drawWChan(); break;
            case V_WMETER:  drawWMeter(); break;
            case V_WLOAD:   drawWLoad(); break;
            case V_WPASS:   drawWPass(); break;
            case V_WTEST:   drawWTest(); break;
            case V_BLIST:   drawBList(); break;
            case V_BDETAIL: drawBDetail(); break;
            case V_BTRACK:  drawBTrack(); break;
            case V_BCONN:   drawBConn(); break;
        }
        TFTCANVAS_Utils::push();
        dirty  = false;
        drawMs = millis();
    }

    bool meterView() { return view == V_WMETER || view == V_BDETAIL; }

    void meterTick(uint32_t now) {              // wygladzanie, historia, dzwiek
        float r = -127.0f;
        bool fresh = false;
        if (view == V_WMETER) {
            fresh = mMs && now - mMs < 3000;
            r = mRssi;
            if (now - mRateMs >= 1000) {
                uint32_t c = mCnt;
                mRate   = (c - mCnt0) * 1000.0f / (now - mRateMs);
                mCnt0   = c;
                mRateMs = now;
            }
            static uint32_t lastM = 0;
            if (mMs != lastM) {
                lastM = mMs;
                mShow = mShow < -120.0f ? r : mShow + (r - mShow) * 0.35f;
                if ((int8_t)r > mBest) mBest = (int8_t)r;
            }
        } else {
            portENTER_CRITICAL(&bleMux);
            int k = -1;
            for (int i = 0; i < bleN; i++) if (!memcmp(bles[i].addr, selA, 6)) { k = i; break; }
            uint32_t lm = k >= 0 ? bles[k].lastMs : 0;
            int8_t rr = k >= 0 ? bles[k].rssi : -127;
            portEXIT_CRITICAL(&bleMux);
            fresh = k >= 0 && now - lm < 3000;
            if (k >= 0 && lm != bSelLast) {
                bSelLast = lm;
                mShow = mShow < -120.0f ? rr : mShow + (rr - mShow) * 0.35f;
                if (rr > mBest) mBest = rr;
            }
        }
        if (now - histMs >= 250) {
            histMs = now;
            histPush(fresh ? (int8_t)lroundf(mShow) : -127);
        }
        if (sndMode != 2) {
            if (toneDone) toneStart();
            toneFor(mShow, fresh);
        }
    }

    void loop() {
        if (!active) return;
        uint32_t now = millis();
        if (mode == WIFI && wifiOn) {
            if ((view == V_WLIST || view == V_WCHAN) && tDone) scanTick(now);
            if (view == V_WLOAD) loadTick(now);
        }
        if (mode == BT) bleTick(now);
        if (meterView()) meterTick(now);
        else if (!toneDone) toneStop(false);
        if (infoOn) return;
        uint32_t iv = meterView() ? 200 : (dirty ? 250 : 1000);
        if (now - drawMs >= iv) draw();
    }

    // ------------------------------------------------------------------ przejscia miedzy ekranami

    void toWList() {
        promOff();
        view = V_WLIST;
        nextScanMs = millis();
    }

    void toWMeter() {
        Ap* a = selAp();
        if (!a) {
            setStatus("brak wybranej sieci");
            return;
        }
        memcpy(selB, a->bssid, 6);
        selBValid = true;
        memcpy(mBssid, a->bssid, 6);
        mCh  = a->ch;
        mMs  = 0;
        mCnt = mCnt0 = 0;
        mRateMs = millis();
        mRate = 0;
        histReset();
        promOn(PM_METER, mCh);
        view = V_WMETER;
    }

    void toWTestOrPass() {
        Ap* a = selAp();
        if (!a) {
            setStatus("brak wybranej sieci");
            return;
        }
        if (!a->ssid[0]) {
            setStatus("siec ukryta - nie znam nazwy");
            return;
        }
        if (a->sec == 5) {
            setStatus("WPA2-Enterprise - nieobslugiwane");
            return;
        }
        memcpy(tSsid, a->ssid, 33);
        memcpy(tBssid, a->bssid, 6);
        tCh  = a->ch;
        tSec = a->sec;
        memset(tPass, 0, sizeof(tPass));
        pwLoaded = false;
        if (a->sec == 0) {                      // siec otwarta: od razu test
            wifiTestStart();
            return;
        }
        String p = pwFind(tSsid);
        if (p.length()) {
            strncpy(tPass, p.c_str(), sizeof(tPass) - 1);
            pwLoaded = true;
        }
        promOff();
        scanStop();
        view = V_WPASS;
    }

    void toBDetail(const uint8_t* addr) {
        memcpy(selA, addr, 6);
        selAValid = true;
        histReset();
        bSelLast = 0;
        view = V_BDETAIL;
    }

    void testStop() {                           // Q z ekranu testu: zadanie konczy sie samo
        tStop = true;
    }

    void passKey(uint8_t k) {
        size_t n = strlen(tPass);
        if (k == 13) {
            wifiTestStart();
        } else if (k == 8) {
            if (n) tPass[n - 1] = 0;
            pwLoaded = false;
        } else if (k == 180 || k == 27) {
            toWList();
        } else if (k >= 32 && k < 127 && n < sizeof(tPass) - 1) {
            tPass[n] = (char)k;
            tPass[n + 1] = 0;
            pwLoaded = false;
        }
        dirty = true;
    }

    void processKey(char key) {
        uint8_t k = (uint8_t)key;
        menuTime = millis();
        if (infoOn) {
            infoOn = false;
            dirty  = true;
            TFTCANVAS_Utils::invalidate();
            return;
        }
        if (view == V_WPASS) {
            passKey(k);
            return;
        }
        if (k == 'i' || k == 'I' || k == '?') {
            infoOn = true;
            INFO_Screen::show(mode == WIFI ? INFO_Screen::INFO_WIFI : INFO_Screen::INFO_BT);
            return;
        }
        bool up   = k == 181 || k == 'w' || k == 'W';
        bool down = k == 182 || k == 's' || k == 'S';
        bool back = k == 180 || k == 'a' || k == 'A' || k == 'q' || k == 'Q' || k == 8 || k == 27;
        bool ok   = k == 183 || k == 'd' || k == 'D' || k == 13;
        bool snd  = k == 't' || k == 'T';
        bool test = k == 'p' || k == 'P';
        switch (view) {
            case V_WLIST:
                if (up) selMove(-1);
                else if (down) selMove(1);
                else if (back) { exit(); return; }
                else if (ok) toWMeter();
                else if (test) toWTestOrPass();
                else if (k == 'k' || k == 'K') view = V_WCHAN;
                else if (k == 'o' || k == 'O') {
                    loadReset();
                    hopMs = 0;
                    cycleStart = 0;
                    promOn(PM_LOAD, 1);
                    view = V_WLOAD;
                }
                break;
            case V_WCHAN:
                if (back) view = V_WLIST;
                break;
            case V_WMETER:
                if (back) toWList();
                else if (snd) {
                    sndMode = (sndMode + 1) % 3;
                    if (sndMode == 2) toneStop(false);
                    prefs.begin("wifibt", false);
                    prefs.putUChar("snd", sndMode);
                    prefs.end();
                    setStatus(String("dzwiek: ") + sndName());
                } else if (up || down) {
                    selMove(up ? -1 : 1);
                    toWMeter();
                } else if (test) {
                    promOff();
                    toWTestOrPass();
                }
                break;
            case V_WLOAD:
                if (back) toWList();
                else if (snd) {
                    alarmSnd = !alarmSnd;
                    setStatus(String("dzwiek alarmu: ") + (alarmSnd ? "wl." : "wyl."));
                }
                break;
            case V_WTEST:
                if (back) {
                    testStop();
                    view = V_WLIST;
                    setStatus(tDone ? "rozlaczono" : "koncze test...");
                } else if (k == 'r' || k == 'R') {
                    if (tDone) wifiTestStart();
                    else setStatus("test jeszcze trwa - Q, potem R");
                }
                break;
            case V_BLIST: {
                if (up) bSelMove(-1);
                else if (down) bSelMove(1);
                else if (back) { exit(); return; }
                else if (ok || test) {
                    int p = bSelPos();
                    if (p < 0) p = 0;
                    if (bOrdN) {
                        const Ble& b = snap[bOrd[p]];
                        if (ok) toBDetail(b.addr);
                        else bleConnStart(b);
                    }
                } else if (k == 'l' || k == 'L') {
                    tSelPos = 0;
                    view = V_BTRACK;
                }
                break;
            }
            case V_BDETAIL: {
                if (back) view = V_BLIST;
                else if (snd) {
                    sndMode = (sndMode + 1) % 3;
                    if (sndMode == 2) toneStop(false);
                    prefs.begin("wifibt", false);
                    prefs.putUChar("snd", sndMode);
                    prefs.end();
                    setStatus(String("dzwiek: ") + sndName());
                } else if (up || down) {
                    bSelMove(up ? -1 : 1);
                    toBDetail(selA);
                } else if (test) {
                    const Ble* b = bSel();
                    if (b) {
                        Ble c = *b;
                        bleConnStart(c);
                    }
                }
                break;
            }
            case V_BTRACK:
                trackList();
                if (up && tSelPos > 0) tSelPos--;
                else if (down && tSelPos + 1 < tOrdN) tSelPos++;
                else if (back) view = V_BLIST;
                else if (ok && tOrdN) toBDetail(snap[tOrd[tSelPos]].addr);
                break;
            case V_BCONN:
                if (back) {
                    testStop();
                    view = V_BLIST;
                } else if (k == 'r' || k == 'R') {
                    const Ble* b = nullptr;
                    for (int i = 0; i < snapN; i++) if (!memcmp(snap[i].addr, cAddr, 6)) b = &snap[i];
                    if (tDone && b) {
                        Ble c = *b;
                        bleConnStart(c);
                    }
                }
                break;
            default:
                break;
        }
        dirty = true;
    }

    void joystick(char key) { processKey(key); }
    void buttonClick()      { processKey((char)182); }
    void buttonDouble()     { processKey((char)180); }
    void buttonLong()       { processKey((char)13); }

    // ------------------------------------------------------------------ wejscie / wyjscie

    bool isActive() { return active; }

    void enter(uint8_t m) {
        if (active) return;
        #ifdef HAS_WEBAPP
            if (m == WIFI && WEBAPP_Utils::active()) {      // 22.11: skaner skacze po kanalach - AP strony by padl
                displayShow(" ANALIZATOR WiFi", "dziala strona WWW -", "wylacz ja: 3x kulka", 2500);
                return;
            }
        #endif
        mode = m;
        aps  = (Ap*)pcalloc(sizeof(Ap) * AP_MAX);
        bles = (Ble*)pcalloc(sizeof(Ble) * BLE_MAX);
        snap = (Ble*)pcalloc(sizeof(Ble) * BLE_MAX);
        if (!aps || !bles || !snap) {
            free(aps);
            free(bles);
            free(snap);
            aps = nullptr;
            bles = snap = nullptr;
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_ERROR, "WIFIBT", "brak pamieci");
            return;
        }
        apN = 0;
        bleN = 0;
        snapN = bOrdN = apOrdN = 0;
        selBValid = selAValid = false;
        listTop = bTop = 0;
        scanCount = 0;
        tlN = 0;
        tStop = false;
        tDone = true;
        tPhase = 0;
        infoOn = false;
        statusMsg = "";
        prefs.begin("wifibt", true);
        sndMode = prefs.getUChar("snd", 0) % 3;
        prefs.end();
        uint32_t h0 = ESP.getFreeHeap();
        active = true;
        if (m == WIFI) {
            view = V_WLIST;
            wifiStart();
        } else {
            view = V_BLIST;
            bleStart();
        }
        dirty = true;
        drawMs = 0;
        TFTCANVAS_Utils::invalidate();
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "WIFIBT", "start %s, RAM %u -> %u", m == WIFI ? "WiFi" : "BT",
                   (unsigned)h0, (unsigned)ESP.getFreeHeap());
    }

    void exit() {
        if (!active) return;
        toneStop(true);
        if (!tDone) {
            tStop = true;
            uint32_t t0 = millis();
            while (!tDone && millis() - t0 < 12000) delay(20);
        }
        if (mode == WIFI) wifiStopAll();
        else bleStopAll();
        delay(20);
        free(aps);
        free(bles);
        free(snap);
        aps = nullptr;
        bles = snap = nullptr;
        apN = 0;
        bleN = 0;
        active = false;
        TFTCANVAS_Utils::invalidate();
        menuDisplay        = mode == WIFI ? 66 : 67;
        menuTime           = millis();
        refreshDisplayTime = 0;
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "WIFIBT", "koniec, RAM %u", (unsigned)ESP.getFreeHeap());
    }

    void diagCmd(const String& l) {
        if (l == "#WB") {
            Serial.print(diagState() + "\n");
            return;
        }
        if (!active) {
            Serial.print("#WB nieaktywny\n");
            return;
        }
        if (l == "#WBL") {
            if (mode == WIFI) {
                sortAps();
                for (int i = 0; i < apOrdN && i < 40; i++) {
                    const Ap& a = aps[apOrd[i]];
                    Serial.printf("#WBL %d %s ch=%d rssi=%d sec=%d\n", i, apName(a, 32).c_str(), a.ch, a.rssi, a.sec);
                }
            } else {
                bleSnapshot();
                for (int i = 0; i < bOrdN && i < 60; i++) {
                    const Ble& b = snap[bOrd[i]];
                    Serial.printf("#WBL %d %s | %s | %s rssi=%d conn=%d trk=%d\n", i, bleLabel(b, 23).c_str(),
                                  bleCompany(b).c_str(), bleType(b).c_str(), b.rssi, b.conn, b.tracker);
                }
            }
            Serial.print("#WBL koniec\n");
            return;
        }
        if (l.startsWith("#WS ") && mode == WIFI) {
            String n = l.substring(4);
            sortAps();
            for (int i = 0; i < apOrdN; i++) {
                if (apName(aps[apOrd[i]], 32) == n) {
                    memcpy(selB, aps[apOrd[i]].bssid, 6);
                    selBValid = true;
                    dirty = true;
                    Serial.printf("#WS ok kan=%d sec=%d\n", aps[apOrd[i]].ch, aps[apOrd[i]].sec);
                    return;
                }
            }
            Serial.print("#WS brak\n");
            return;
        }
        if (l.startsWith("#WN ") && mode == BT) {
            String n = l.substring(4);
            bleSnapshot();
            for (int i = 0; i < bOrdN; i++) {
                if (bleLabel(snap[bOrd[i]], 23) == n) {
                    memcpy(selA, snap[bOrd[i]].addr, 6);
                    selAValid = true;
                    dirty = true;
                    Serial.printf("#WN ok conn=%d\n", snap[bOrd[i]].conn);
                    return;
                }
            }
            Serial.print("#WN brak\n");
            return;
        }
        if (l == "#WF" && mode == BT) {         // AirTag "jadacy z nami" od 11 min, 670 m (test alarmu i ekranu)
            double la, lo;
            if (!gpsFix(la, lo)) {
                Serial.print("#WF brak GPS\n");
                return;
            }
            Ble t;
            memset(&t, 0, sizeof(t));
            const uint8_t a[6] = {0x11, 0x22, 0x33, 0x44, 0x55, 0xC6};
            memcpy(t.addr, a, 6);
            t.atype = 1;
            t.company = 0x004C;
            t.appleType = 0x12;
            t.appleLen = 0x19;
            t.appleStat = 0x10;
            t.tracker = T_AIRTAG;
            t.txPower = 127;
            t.rssi = -62;
            t.firstMs = millis() - 660000;
            t.lastMs = millis();
            t.cnt = 600;
            t.pos0 = true;
            t.la0 = la - 0.006;
            t.lo0 = lo;
            portENTER_CRITICAL(&bleMux);
            if (bleN < BLE_MAX) {
                bles[bleN] = t;
                bleN = bleN + 1;
            }
            portEXIT_CRITICAL(&bleMux);
            Serial.print("#WF ok\n");
            return;
        }
        Serial.print("#WB ?\n");
    }

    String diagState() {
        const char* vn[] = {"WLIST", "WCHAN", "WMETER", "WLOAD", "WPASS", "WTEST", "BLIST", "BDETAIL", "BTRACK", "BCONN"};
        int tot = 0;
        for (int ch = 1; ch <= 13; ch++) tot += (int)rF[ch];
        return String("#WB aktywny=") + (active ? 1 : 0) + " tryb=" + (mode == WIFI ? "WIFI" : "BT") + " widok=" + vn[view] +
               " sieci=" + apN + " skanow=" + scanCount + " skan_ms=" + scanDurMs + " miernik_rssi=" + (int)mRssi +
               " ramek_s=" + dec1(mRate) + " ruch=" + tot + " bt=" + (int)bleN + " lok=" + trackN +
               " test=" + (int)tPhase + "/" + (tDone ? 1 : 0) + " linii=" + (int)tlN + " dzwiek=" + sndMode +
               " heap=" + ESP.getFreeHeap() + " psram=" + ESP.getFreePsram();
    }

}

#else

namespace WIFIBT_Utils {
    void   enter(uint8_t) {}
    void   exit() {}
    bool   isActive() { return false; }
    void   loop() {}
    void   processKey(char) {}
    void   joystick(char) {}
    void   buttonClick() {}
    void   buttonDouble() {}
    void   buttonLong() {}
    String diagState() { return "#WB brak"; }
    void   diagCmd(const String&) {}
}

#endif
