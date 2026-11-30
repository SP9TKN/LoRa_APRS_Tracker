/* Graficzne symbole APRS (aprs.fi / hessu) na T-Decku - SP9TKN 2026, opis w aprs_sym.h
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 */

#include <string.h>
#include <stdio.h>
#include "aprs_sym.h"
#include "aprs_sym_data.h"
#ifdef ARDUINO
    #include <Arduino.h>
    #include "board_pinout.h"
    #include "tft_canvas_utils.h"
#else
    #define pgm_read_word(a) (*(const uint16_t*)(a))
    #define pgm_read_byte(a) (*(const uint8_t*)(a))
#endif

namespace APRS_SYM {

    // nazwy po polsku (ASCII - czcionki ekranu bez polskich liter); "" = symbol nieuzywany / do ustalenia
    static const char* const N0[] = {     // tablica glowna "/"
        "policja", "", "digipeater", "telefon", "DX cluster", "bramka HF", "maly samolot", "stacja satelitarna",
        "wozek inwalidzki", "skuter sniezny", "Czerwony Krzyz", "harcerze", "dom", "X", "czerwona kropka", "znacznik 0",
        "znacznik 1", "znacznik 2", "znacznik 3", "znacznik 4", "znacznik 5", "znacznik 6", "znacznik 7", "znacznik 8",
        "znacznik 9", "ogien", "biwak", "motocykl", "lokomotywa", "samochod", "serwer plikow", "prognoza huraganu",
        "punkt pomocy", "BBS", "kajak", "", "wydarzenie", "traktor", "kwadrat lokatora", "hotel",
        "TCP/IP", "", "szkola", "komputer", "MacAPRS", "stacja NTS", "balon", "policja",
        "", "kamper", "wahadlowiec", "SSTV", "autobus", "ATV", "stacja NWS", "smiglowiec",
        "jacht", "WinAPRS", "pieszy", "namiernik (DF)", "poczta", "duzy samolot", "stacja pogodowa", "antena satelitarna",
        "karetka", "rower", "punkt dowodzenia", "straz pozarna", "kon", "woz strazacki", "szybowiec", "szpital",
        "wyspa (IOTA)", "jeep", "ciezarowka", "laptop", "przemiennik Mic-E", "wezel", "centrum kryzysowe", "pies",
        "kwadrat lokatora", "przemiennik", "motorowka", "parking TIR", "TIR", "furgonetka", "woda", "xAPRS",
        "antena Yagi", "", "", "", "", ""};
    static const char* const N1[] = {     // tablica alternatywna "\" (tez z nakladka)
        "alarm", "", "digipeater", "bank", "elektrownia", "bramka", "wypadek", "pochmurno",
        "pozar (satelita)", "snieg", "kosciol", "harcerki", "dom (HF)", "nieznany", "punkt docelowy", "kolko (IRLP/Echolink)",
        "", "", "", "", "", "", "", "wezel sieci",
        "stacja paliw", "grad", "park", "ostrzezenie", "", "pojazd", "informacja", "huragan",
        "skrzynka", "zamiec", "straz przybrzezna", "mzawka", "dym", "marznacy deszcz", "przelotny snieg", "zamglenie",
        "przelotny deszcz", "blyskawice", "radio Kenwood", "latarnia morska", "MARS", "boja", "rakieta", "parking",
        "trzesienie ziemi", "restauracja", "satelita", "burza", "slonecznie", "VORTAC", "stacja NWS", "apteka",
        "radio", "", "chmura", "GPS", "", "samolot", "stacja pogodowa", "deszcz",
        "ARES / WinLink", "burza piaskowa", "obrona cywilna", "spot DX", "deszcz ze sniegiem", "lej kondensacyjny",
        "flagi sztormowe", "sklep", "punkt (POI)", "roboty drogowe", "terenowy (SUV)", "obszar", "tablica z liczba",
        "trojkat", "male kolko", "czesciowe zachmurzenie",
        "", "toalety", "lodz", "tornado", "ciezarowka", "furgonetka", "powodz", "przeszkoda",
        "Skywarn", "schronienie", "mgla", "", "", ""};
    static_assert(sizeof(N0) / sizeof(N0[0]) == 94 && sizeof(N1) / sizeof(N1[0]) == 94, "94 symbole w tablicy");

    static char overlayOf(char tab) {           // znak nakladki (0 = zwykla tablica)
        if ((tab >= '0' && tab <= '9') || (tab >= 'A' && tab <= 'Z')) return tab;
        if (tab >= 'a' && tab <= 'j') return (char)('0' + (tab - 'a'));     // format skompresowany: cyfry jako a-j
        return 0;
    }

    static int tableOf(char tab) {              // 0 "/", 1 "\" i nakladki, -1 = bledna tablica
        if (tab == '/') return 0;
        if (tab == '\\' || overlayOf(tab)) return 1;
        return -1;
    }

    static inline uint16_t rd16(const uint16_t* a, int i) { return pgm_read_word(a + i); }
    static inline uint8_t  rd8(const uint8_t* a, int i)   { return pgm_read_byte(a + i); }

    static inline void rgbOf(uint16_t c, int& r, int& g, int& b) {    // RGB565 -> 0-255
        r = ((c >> 11) & 31) * 255 / 31;
        g = ((c >> 5) & 63) * 255 / 63;
        b = (c & 31) * 255 / 31;
    }

    static inline uint16_t c565(int r, int g, int b) {
        return (uint16_t)(((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3));
    }

    bool render24(char tab, char code, uint16_t* out, uint8_t* al) {
        const int t = tableOf(tab);
        if (t < 0 || code < '!' || code > '~') return false;
        const int id = t * 94 + (code - '!');
        int p = rd16(APRS_SYM_OFF, id);
        const uint8_t h = rd8(APRS_SYM_DAT, p++);
        const int nc = (h & 15) + 1;
        uint16_t pal[16];
        uint8_t  pa[16];
        for (int i = 0; i < 16; i++) {
            pal[i] = 0;
            pa[i]  = 0;
        }
        for (int i = 0; i < nc; i++, p += 3) {
            pal[i] = (uint16_t)(rd8(APRS_SYM_DAT, p) | (rd8(APRS_SYM_DAT, p + 1) << 8));
            pa[i]  = rd8(APRS_SYM_DAT, p + 2);
        }
        if (h & 0x80) {                         // RLE: (dlugosc-1)<<4 | indeks
            int k = 0;
            while (k < 576) {
                const uint8_t b = rd8(APRS_SYM_DAT, p++);
                int run = (b >> 4) + 1;
                const int i = b & 15;
                while (run-- > 0 && k < 576) {
                    out[k]  = pal[i];
                    al[k++] = pa[i];
                }
            }
        } else {                                // 4 bity na piksel
            for (int k = 0; k < 576; k += 2) {
                const uint8_t b = rd8(APRS_SYM_DAT, p++);
                out[k]     = pal[b >> 4];
                al[k]      = pa[b >> 4];
                out[k + 1] = pal[b & 15];
                al[k + 1]  = pa[b & 15];
            }
        }
        const char ov = overlayOf(tab);
        if (ov) {                               // nakladka nad symbolem: jasny znak z polprzezroczystym cieniem
            const int oi = ov <= '9' ? ov - '0' : 10 + (ov - 'A');
            int q = rd16(APRS_OVL_OFF, oi);
            const int x0 = rd8(APRS_OVL_DAT, q), y0 = rd8(APRS_OVL_DAT, q + 1), w = rd8(APRS_OVL_DAT, q + 2),
                      gh = rd8(APRS_OVL_DAT, q + 3);
            q += 4;
            for (int y = 0; y < gh; y++)
                for (int x = 0; x < w; x++) {
                    const uint8_t v = rd8(APRS_OVL_DAT, q++);
                    const int ao = (v & 15) * 17;
                    if (!ao || x0 + x >= 24 || y0 + y >= 24) continue;
                    const int l = (v >> 4) * 17, k = (y0 + y) * 24 + x0 + x;
                    const int ab = al[k], aout = ao + ab * (255 - ao) / 255;     // "nad": alfa wypadkowa
                    if (aout <= 0) continue;
                    int r, g, b;
                    rgbOf(out[k], r, g, b);
                    const int wb = ab * (255 - ao) / 255;
                    r = (l * ao + r * wb) / aout;
                    g = (l * ao + g * wb) / aout;
                    b = (l * ao + b * wb) / aout;
                    out[k] = c565(r, g, b);
                    al[k]  = (uint8_t)(aout > 255 ? 255 : aout);
                }
        }
        return true;
    }

    void shrink12(const uint16_t* in, const uint8_t* ai, uint16_t* out, uint8_t* ao) {
        for (int y = 0; y < 12; y++)
            for (int x = 0; x < 12; x++) {
                int r = 0, g = 0, b = 0, a = 0;
                for (int k = 0; k < 4; k++) {
                    const int i = (2 * y + (k >> 1)) * 24 + 2 * x + (k & 1);
                    int pr, pg, pb;
                    rgbOf(in[i], pr, pg, pb);
                    r += pr * ai[i];
                    g += pg * ai[i];
                    b += pb * ai[i];
                    a += ai[i];
                }
                const int o = y * 12 + x;
                ao[o]  = (uint8_t)((a + 2) >> 2);
                out[o] = a ? c565(r / a, g / a, b / a) : 0;
            }
    }

    void describe(char tab, char code, char* out, int n) {
        if (n <= 0) return;
        out[0] = 0;
        const int t = tableOf(tab);
        if (t < 0 || code < '!' || code > '~') return;
        const char ov = overlayOf(tab);
        const char* base = (t == 0 ? N0 : N1)[code - '!'];
        if (ov && code == '&') {                // bramki: I = iGate, R = tylko odbior, T/2 = TX 1/2 hop, L = LoRa
            const char* s = ov == 'I' ? "iGate" : ov == 'R' ? "iGate (tylko odbior)" : ov == 'T' ? "iGate TX (1 hop)" :
                            ov == '2' ? "iGate TX (2 hop)" : ov == 'L' ? "iGate LoRa" : nullptr;
            if (s) {
                snprintf(out, n, "%s", s);
                return;
            }
        }
        if (ov == 'L' && (code == '#' || code == '_')) {    // LoRa: digi L#, stacja pogodowa L_
            snprintf(out, n, "%s", code == '#' ? "digi LoRa" : "stacja pogodowa LoRa");
            return;
        }
        if (ov == '1' && code == '#') {         // WIDE1-1 (digi wypelniajacy)
            snprintf(out, n, "%s", "digi WIDE1 (wypelniajacy)");
            return;
        }
        snprintf(out, n, "%s", base);           // inna nakladka: nazwa symbolu (znak nakladki widac w kodzie obok)
    }

    #if defined(ARDUINO) && defined(HAS_TFT) && (defined(HAS_POCSAG) || defined(HAS_VOICE))
    bool draw(int x, int y, char tab, char code, int size) {
        static uint16_t big[576], small[144];
        static uint8_t  bigA[576], smallA[144];
        if (!render24(tab, code, big, bigA)) return false;
        uint16_t* fb = TFTCANVAS_Utils::frame();
        if (!fb) return false;
        const int W = TFTCANVAS_Utils::width(), H = TFTCANVAS_Utils::height();
        const bool s12 = size < 24;
        if (s12) shrink12(big, bigA, small, smallA);
        const int n = s12 ? 12 : 24;
        const uint16_t* src = s12 ? small : big;
        const uint8_t*  sa  = s12 ? smallA : bigA;
        for (int j = 0; j < n; j++) {
            const int yy = y + j;
            if (yy < 0 || yy >= H) continue;
            for (int i = 0; i < n; i++) {
                const int xx = x + i, a = sa[j * n + i];
                if (xx < 0 || xx >= W || !a) continue;
                uint16_t& d = fb[yy * W + xx];          // bufor sprite: bajty zamienione
                uint16_t c = src[j * n + i];
                if (a < 250) {                          // brzeg: mieszanie z tlem (wiersz podswietlony, naglowek)
                    const uint16_t bg = (uint16_t)((d >> 8) | (d << 8));
                    int r, g, b, br, bgg, bb;
                    rgbOf(c, r, g, b);
                    rgbOf(bg, br, bgg, bb);
                    c = c565((r * a + br * (255 - a)) / 255, (g * a + bgg * (255 - a)) / 255, (b * a + bb * (255 - a)) / 255);
                }
                d = (uint16_t)((c >> 8) | (c << 8));
            }
        }
        return true;
    }
    #elif defined(ARDUINO)
    bool draw(int, int, char, char, int) { return false; }
    #endif

}
