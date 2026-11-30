/* Ekrany POCSAG na kolorowym TFT (T-Deck Plus 320x240) - SP9TKN 2026
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 *
 * To samo API co EPAPER_Utils (T-Deck Pro), wiec ekrany POCSAG rysuja sie jednym kodem.
 * Rysuje we wspolnym buforze sprite 320x240 z display.cpp, wysylanym na ekran w calosci (ok. 30 ms).
 */

#ifndef TFT_CANVAS_UTILS_H_
#define TFT_CANVAS_UTILS_H_

#include <Arduino.h>
#include "board_pinout.h"

#if defined(HAS_TFT) && (defined(HAS_POCSAG) || defined(HAS_VOICE))

#include <Adafruit_GFX.h>

namespace TFTCANVAS_Utils {

    Adafruit_GFX& gfx();                    // bufor ekranu (rysowanie jak Adafruit GFX)
    int  width();
    int  height();
    void clear();                           // tlo
    void push(bool forceFull = false);      // bufor -> ekran
    void setBusyService(void (*service)()); // zgodnosc z e-papierem (TFT nie blokuje)
    void invalidate();
    uint16_t* frame();                      // 14.11: bufor 320x240 RGB565 (bajty zamienione) - podglad zoomu mapy

    void fontSmall();                       // 6x8 (53 znaki w linii)
    void fontNormal();                      // FreeMonoBold9pt (28 znakow, linia 16 px)
    void fontBig();                         // FreeMonoBold12pt
    void fontHuge();                        // FreeMonoBold24pt (odliczanie nagrywania)
    void pushRegion(int x, int y, int w, int h);    // tylko prostokat bufora -> ekran (malo SPI)
    void textAt(int x, int baseline, const String& text, bool inverted = false);
    uint32_t hintGen();                     // 22.11 strona WWW: licznik zmian paska skrotow (znaki 6x8 na dole)
    String hintText(int16_t& barY);         // linie paska ('\n'), barY = gora tla paska (0 = brak)
    void bar(int y, int h, const String& text, bool smallFont = false);

}

#endif

#endif
