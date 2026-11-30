/* Graficzne symbole APRS (aprs.fi / hessu, https://github.com/hessu/aprs-symbols) - SP9TKN 2026
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 *
 * 21.11 (uzytkownik: "dla lora i aprs 2m chce miec ladne graficzne symbole ... lista stacji moze je miec i ekran
 * informacyjny szczegoly stacji tez"): ikona 24x24 (szczegoly) albo 12x12 (listy, zmniejszona w locie) wprost na tle
 * ekranu z przezroczystoscia ("nie chce tych bialych obwodek") - czarne kontury rozjasnione w danych do szarosci.
 * Nakladka (L&, L#, I&, cyfra/litera zamiast tablicy) skladana na symbolu z tablicy alternatywnej jak na aprs.fi.
 */

#ifndef APRS_SYM_H_
#define APRS_SYM_H_

#include <stdint.h>

namespace APRS_SYM {

    // tab: '/', '\\', nakladka 0-9 A-Z (albo a-j z formatu skompresowanego = 0-9); code: '!'..'~'
    bool render24(char tab, char code, uint16_t* c576, uint8_t* a576);    // RGB565 (zwykla kolejnosc) + alfa 0-255
    void shrink12(const uint16_t* c576, const uint8_t* a576, uint16_t* c144, uint8_t* a144);   // 2x2 srednia z waga alfy
    void describe(char tab, char code, char* out, int n);       // opis po polsku (ASCII), "" = nieznany

    #ifdef ARDUINO
    bool draw(int x, int y, char tab, char code, int size);     // na plotnie TFTCANVAS (size 24 albo 12), false = brak
    #endif

}

#endif
