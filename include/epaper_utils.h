/* E-papier T-Deck Pro (GDEQ031T10 240x320) - SP9TKN 2026
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 */

#ifndef EPAPER_UTILS_H_
#define EPAPER_UTILS_H_

#include <Arduino.h>
#include "board_pinout.h"

#ifdef HAS_EPAPER

#include <Adafruit_GFX.h>

namespace EPAPER_Utils {

    Adafruit_GFX& gfx();                    // bufor ekranu (rysowanie jak Adafruit GFX)
    int  width();
    int  height();
    void clear();                           // bialy bufor
    void push(bool forceFull = false);      // wyslij bufor na ekran (czesciowe odswiezenie, pelne co kilkanascie)
    void setBusyService(void (*service)()); // wolane w trakcie odswiezania (obsluga radia)
    void invalidate();                      // nastepne displayShow narysuje sie od nowa

    // pomocnicze do ekranow wlasnych (POCSAG)
    void fontSmall();                       // 6x8 (40 znakow w linii)
    void fontNormal();                      // FreeMonoBold9pt (21 znakow, linia 18 px)
    void fontBig();                         // FreeMonoBold12pt (17 znakow)
    void textAt(int x, int baseline, const String& text, bool inverted = false);
    void bar(int y, int h, const String& text, bool smallFont = false);   // czarny pasek z bialym napisem

}

#endif

#endif
