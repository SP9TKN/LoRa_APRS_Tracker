/* Ekrany POCSAG na kolorowym TFT (T-Deck Plus 320x240) - SP9TKN 2026
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 */

#include <Adafruit_GFX.h>   // poza #if: wyszukiwarka bibliotek PlatformIO nie widzi makr z board_pinout.h
#include "board_pinout.h"

#if defined(HAS_TFT) && (defined(HAS_POCSAG) || defined(HAS_VOICE))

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

    // rysowanie jak Adafruit GFX prosto w buforze sprite CA2RXU (RGB565, bajty zamienione jak w TFT_eSprite)
    class Canvas565 : public Adafruit_GFX {
      public:
        Canvas565(int16_t w, int16_t h, uint16_t* frame) : Adafruit_GFX(w, h), buf(frame) {}

        uint16_t* buffer() { return buf; }

        void drawPixel(int16_t x, int16_t y, uint16_t color) override {
            if (!buf || x < 0 || y < 0 || x >= _width || y >= _height) return;
            buf[(int32_t)y * _width + x] = swap(color);
        }

        void fillScreen(uint16_t color) override {
            if (!buf) return;
            uint16_t c = swap(color);
            for (int32_t i = 0, n = (int32_t)_width * _height; i < n; i++) buf[i] = c;
        }

        void fillRect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color) override {
            if (!buf) return;
            if (x < 0) { w += x; x = 0; }
            if (y < 0) { h += y; y = 0; }
            if (x + w > _width) w = _width - x;
            if (y + h > _height) h = _height - y;
            if (w <= 0 || h <= 0) return;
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
