/* Ekrany POCSAG na kolorowym TFT (T-Deck Plus 320x240) - SP9TKN 2026
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 */

#include <Adafruit_GFX.h>   // poza #if: wyszukiwarka bibliotek PlatformIO nie widzi makr z board_pinout.h
#include "board_pinout.h"

#if defined(HAS_TFT) && (defined(HAS_POCSAG) || defined(HAS_VOICE))

#include <esp_heap_caps.h>
#include <Fonts/FreeMonoBold9pt7b.h>
#include <Fonts/FreeMonoBold12pt7b.h>
#include <Fonts/FreeMonoBold24pt7b.h>
#include "tft_canvas_utils.h"

uint16_t* displayFrameBuffer(int& w, int& h);           // display.cpp: bufor sprite TFT_eSPI 320x240
void displayPushFrame();
void displayPushRegion(int x, int y, int w, int h);
void displayRecover();

namespace {

    const int       CANVAS_W    = 320;
    const int       CANVAS_H    = 240;
    const uint16_t  COL_BG      = 0x0000;   // czarne tlo jak ekrany CA2RXU
    const uint16_t  COL_TEXT    = 0xFFFF;   // tresc
    const uint16_t  COL_SMALL   = 0xBDF7;   // drobny opis (jasnoszary)
    const uint16_t  COL_ONBAR   = 0xFFFF;   // napis na kolorowym pasku

    // 22.11 strona WWW: znaki 6x8 w dolnej czesci ekranu (szary pasek skrotow modulow) - z nich przyciski na stronie.
    // Znak zapamietany z pozycja; nowy znak w tym miejscu albo zamalowanie prostokatem = stary znika.
    struct HGlyph { int16_t x; uint8_t y, w, h; char c; };
    const int           HINT_Y0  = 196;     // znaki od tej wysokosci (pasek zwykle 216-239, w analizatorze 226)
    const int           HINT_MAX = 400;
    HGlyph*             hg       = nullptr; // PSRAM
    HGlyph*             hgTmp    = nullptr;
    int                 hgN      = 0;
    volatile uint32_t   hgGen    = 0;       // zmiana zawartosci paska
    int16_t             hBar     = 0;       // gora tla paska (prostokat na cala szerokosc do dolu), 0 = brak

    void hintDrop(int16_t x, int16_t y, int w, int h) {      // znaki pod nowym znakiem
        int j = 0;
        for (int i = 0; i < hgN; i++) {
            const HGlyph& q = hg[i];
            if (!(q.x < x + w && x < q.x + q.w && q.y < y + h && y < q.y + q.h)) hg[j++] = q;
        }
        if (j != hgN) { hgN = j; hgGen++; }
    }

    void hintPut(int16_t x, int16_t y, char c, uint8_t sx, uint8_t sy) {
        if (!hg) return;
        const int w = 6 * sx, h = 8 * sy;
        hintDrop(x, y, w, h);
        if (hgN < HINT_MAX) {
            hg[hgN++] = {x, (uint8_t)y, (uint8_t)w, (uint8_t)h, c};
            hgGen++;
        }
    }

    void hintFill(int16_t x, int16_t y, int16_t w, int16_t h) {     // zamalowany prostokat (po przycieciu do ekranu)
        if (y + h <= HINT_Y0) return;       // wiekszosc rysowania: nad paskiem
        if (x == 0 && w >= 320 && y + h >= 240) {
            const int16_t b = y >= HINT_Y0 ? y : 0;
            if (b != hBar) { hBar = b; hgGen++; }
        }
        if (!hg || !hgN) return;
        int j = 0;
        for (int i = 0; i < hgN; i++) {
            const HGlyph& q = hg[i];
            const int cx = q.x + q.w / 2, cy = q.y + q.h / 2;
            if (!(cx >= x && cx < x + w && cy >= y && cy < y + h)) hg[j++] = q;
        }
        if (j != hgN) { hgN = j; hgGen++; }
    }

    // rysowanie jak Adafruit GFX prosto w buforze sprite CA2RXU (RGB565, bajty zamienione jak w TFT_eSprite)
    class Canvas565 : public Adafruit_GFX {
      public:
        Canvas565(int16_t w, int16_t h, uint16_t* frame) : Adafruit_GFX(w, h), buf(frame) {}

        uint16_t* buffer() { return buf; }

        size_t write(uint8_t c) override {  // 22.11: znak paska skrotow dla strony WWW
            const int16_t x = cursor_x, y = cursor_y;
            inText = true;
            const size_t r = Adafruit_GFX::write(c);
            inText = false;
            if (!gfxFont && c >= 32 && c < 127 && y >= HINT_Y0 && y < 240 && x >= 0 && x < _width) {
                if (c != ' ') hintPut(x, y, (char)c, textsize_x, textsize_y);
                else if (textbgcolor != textcolor && hg) hintDrop(x, y, 6 * textsize_x, 8 * textsize_y);   // spacja z tlem
            }
            return r;
        }

        void drawPixel(int16_t x, int16_t y, uint16_t color) override {
            if (!buf || x < 0 || y < 0 || x >= _width || y >= _height) return;
            buf[(int32_t)y * _width + x] = swap(color);
        }

        void fillScreen(uint16_t color) override {
            if (!buf) return;
            uint16_t c = swap(color);
            for (int32_t i = 0, n = (int32_t)_width * _height; i < n; i++) buf[i] = c;
            if (hgN || hBar) { hgN = 0; hBar = 0; hgGen++; }
        }

        void fillRect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color) override {
            if (!buf) return;
            if (x < 0) { w += x; x = 0; }
            if (y < 0) { h += y; y = 0; }
            if (x + w > _width) w = _width - x;
            if (y + h > _height) h = _height - y;
            if (w <= 0 || h <= 0) return;
            if (!inText) hintFill(x, y, w, h);
            uint16_t c = swap(color);
            for (int16_t r = 0; r < h; r++) {
                uint16_t* p = buf + (int32_t)(y + r) * _width + x;
                for (int16_t k = 0; k < w; k++) p[k] = c;
            }
        }

        void drawFastHLine(int16_t x, int16_t y, int16_t w, uint16_t color) override {
            fillRect(x, y, w, 1, color);
        }

        void drawFastVLine(int16_t x, int16_t y, int16_t h, uint16_t color) override {
            fillRect(x, y, 1, h, color);
        }

      private:
        uint16_t* buf = nullptr;
        bool      inText = false;           // piksele znaku (drawChar) nie kasuja zapamietanych znakow

        static uint16_t swap(uint16_t c) { return (uint16_t)((c >> 8) | (c << 8)); }
    };

    Canvas565*  canvas  = nullptr;
    bool        small   = true;

    Canvas565& cv() {
        if (!canvas) {
            int w = 0, h = 0;
            uint16_t* frame = displayFrameBuffer(w, h);
            if (w != CANVAS_W || h != CANVAS_H) frame = nullptr;    // sprite nie powstal: nic nie rysuj
            canvas = new Canvas565(CANVAS_W, CANVAS_H, frame);
            canvas->setTextWrap(false);
            hg    = (HGlyph*)heap_caps_malloc(sizeof(HGlyph) * HINT_MAX, MALLOC_CAP_SPIRAM);   // 22.11 pasek dla WWW
            hgTmp = (HGlyph*)heap_caps_malloc(sizeof(HGlyph) * HINT_MAX, MALLOC_CAP_SPIRAM);
            if (!hgTmp) { free(hg); hg = nullptr; }
        }
        return *canvas;
    }

}

namespace TFTCANVAS_Utils {

    Adafruit_GFX& gfx()     { return cv(); }
    uint16_t* frame()       { return cv().buffer(); }
    int  width()            { return CANVAS_W; }
    int  height()           { return CANVAS_H; }
    void clear()            { cv().fillScreen(COL_BG); }
    void invalidate()       { displayRecover(); }     // wejscie/wyjscie z POCSAG: stan TFT od nowa
    void setBusyService(void (*service)()) { (void)service; }

    void push(bool forceFull) {
        (void)forceFull;
        if (cv().buffer()) displayPushFrame();
    }

    void fontSmall()    { cv().setFont(nullptr); cv().setTextSize(1); small = true; }
    void fontNormal()   { cv().setFont(&FreeMonoBold9pt7b); cv().setTextSize(1); small = false; }
    void fontBig()      { cv().setFont(&FreeMonoBold12pt7b); cv().setTextSize(1); small = false; }
    void fontHuge()     { cv().setFont(&FreeMonoBold24pt7b); cv().setTextSize(1); small = false; }

    void pushRegion(int x, int y, int w, int h) {
        if (cv().buffer()) displayPushRegion(x, y, w, h);
    }

    uint32_t hintGen()  { cv(); return hgGen; }

    String hintText(int16_t& barY) {        // linie paska (od gory paska albo od y 217), rozdzielone '\n'
        cv();
        barY = hBar;
        String out;
        if (!hg || !hgN) return out;
        const int y0 = hBar ? hBar : 217;
        int n = 0;
        for (int i = 0; i < hgN; i++) if (hg[i].y >= y0) hgTmp[n++] = hg[i];
        for (int i = 1; i < n; i++) {       // wstawianie: wg y, potem x (do 400 znakow, tylko przy zmianie)
            const HGlyph v = hgTmp[i];
            int j = i - 1;
            while (j >= 0 && (hgTmp[j].y > v.y || (hgTmp[j].y == v.y && hgTmp[j].x > v.x))) { hgTmp[j + 1] = hgTmp[j]; j--; }
            hgTmp[j + 1] = v;
        }
        for (int i = 0; i < n; i++) {
            if (i > 0) {
                const HGlyph& p = hgTmp[i - 1];
                if (hgTmp[i].y != p.y) out += '\n';
                else {
                    const int gap = hgTmp[i].x - (p.x + p.w);
                    if (gap >= p.w / 2) for (int s = 0, k = (gap + p.w / 2) / p.w; s < (k < 1 ? 1 : k > 8 ? 8 : k); s++) out += ' ';
                }
            }
            out += hgTmp[i].c;
        }
        return out;
    }

    void textAt(int x, int baseline, const String& text, bool inverted) {
        cv().setTextColor(inverted ? COL_ONBAR : (small ? COL_SMALL : COL_TEXT));
        cv().setCursor(x, baseline);
        cv().print(text);
    }

    void bar(int y, int h, const String& text, bool smallFont) {
        cv().fillRect(0, y, CANVAS_W, h, 0xC8A2);
        if (smallFont) {
            fontSmall();
            textAt(3, y + (h - 8) / 2, text, true);
        } else {
            fontNormal();
            textAt(3, y + h - 6, text, true);
        }
    }

}

#endif
