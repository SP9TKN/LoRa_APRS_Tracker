/* MAPA: mapa wektorowa z partycji "mapa" (dane OSM, plik mapa.bin z narzedzia buduj_mape.py) i stacje APRS
 * odebrane przez LoRa - SP9TKN 2026, T-Deck Plus.
 *
 * Mapa nie przejmuje radia: tracker dalej odbiera i nadaje APRS, mapa tylko rysuje ekran (jak ekran GLOS).
 * Partycja "mapa" (0x400000, 4 MB) jest za partycjami ustawien - wgranie mapy i nowej tablicy partycji nie
 * rusza NVS ani SPIFFS (ustawienia zostaja).
 *
 * Format mapy "TDMAP01": naglowek 64 B, dla 2 poziomow (przeglad / szczegoly) siatka kafli z indeksem, w kaflu
 * rekordy: linia (klasa < 0x80, n, punkty u16 x/y w ulamku kafla) albo miejscowosc (0x80|klasa, x, y, nazwa).
 * Dane: (c) OpenStreetMap contributors, ODbL.
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 */

#include <Arduino.h>
#include "board_pinout.h"

#ifdef HAS_MAP

#include <esp_partition.h>
#include <TinyGPS++.h>
#include <logger.h>
#include <TimeLib.h>
#include <Preferences.h>
#include <SPIFFS.h>
#include <esp_system.h>
#include <esp_heap_caps.h>
#include "map_utils.h"
#include "aprs_comment.h"
#include "info_screen.h"           // 14.11: strony INFO (klawisz I)
#include "tft_canvas_utils.h"
#include "display.h"
#include "keyboard_utils.h"
#include "utils.h"                  // 15.11: czas UTC / PL
#include "board_pinout.h"
#ifdef HAS_GPSINFO
    #include "gpsinfo_utils.h"         // 17.11: satelity w pasku mapy
#endif

extern TinyGPSPlus      gps;
extern logging::Logger  logger;
extern int              menuDisplay;
extern uint32_t         menuTime;
extern uint32_t         refreshDisplayTime;
extern uint32_t         popupUntilMs;

namespace MAP_Utils {

    bool        active  = false;
    bool        dirty   = false;
    bool        infoOn  = false;        // 14.11: strona INFO (I)
    bool        detailOn = false;       // 17.11: P = wszystko o wybranej stacji (pelny ekran)
    bool        askClear = false;       // 14.11: K = "czyscic moj slad i moje ramki?" ENTER tak, Backspace nie
    uint32_t    lastDrawMs = 0;
    String      statusMsg, statusShown;
    uint32_t    statusMs = 0;

    Adafruit_GFX& g() { return TFTCANVAS_Utils::gfx(); }

    void txt(int x, int y, const String& s, uint16_t col) {     // mala czcionka 6x8, y = gora
        TFTCANVAS_Utils::fontSmall();
        g().setTextColor(col);
        g().setCursor(x, y);
        g().print(s);
    }

    void txtHalo(int x, int y, const String& s, uint16_t col) { // 16.11: napis z czarna obwodka (stacje czytelne na drogach)
        TFTCANVAS_Utils::fontSmall();
        g().setTextColor(0x0000);
        static const int8_t DX[4] = {-1, 1, 0, 0}, DY[4] = {0, 0, -1, 1};
        for (int k = 0; k < 4; k++) {
            g().setCursor(x + DX[k], y + DY[k]);
            g().print(s);
        }
        g().setTextColor(col);
        g().setCursor(x, y);
        g().print(s);
    }

    void txt2(int x, int y, const String& s, uint16_t col) {    // 16.11: cyfry na 2 wiersze (12x16), y = gora
        TFTCANVAS_Utils::fontSmall();
        g().setTextSize(2);
        g().setTextColor(col);
        g().setCursor(x, y);
        g().print(s);
        g().setTextSize(1);
    }

    void* bigAlloc(size_t n) {          // 14.11: duze bufory (slad, kratki, sonda) w PSRAM; bez PSRAM nullptr
        #ifdef BOARD_HAS_PSRAM
            if (psramFound()) return heap_caps_malloc(n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        #endif
        return nullptr;
    }

    // ------------------------------------------------------------------ plik mapy (mmap partycji)

    struct __attribute__((packed)) LevelHdr {
        int32_t  dlat, dlon;            // rozmiar kafla [1e-5 st.]
        uint16_t nx, ny;
        uint32_t idx;                   // przesuniecie indeksu (nx*ny+1) x u32
    };
    struct __attribute__((packed)) MapHdr {
        char     magic[8];
        uint32_t total, crc;
        int32_t  lat0, lon0;            // naroznik SW siatki [1e-5 st.]
        LevelHdr lv[2];
        uint32_t attr, built;
    };

    struct __attribute__((packed)) Level2Hdr {        // TDMAP02 (14.11): drogi lokalne regionu, wlasna siatka
        int32_t  lat0, lon0, dlat, dlon;              // [1e-5 st.]
        uint16_t nx, ny;
        uint32_t idx;
    };

    const uint8_t*  mapBase  = nullptr;
    MapHdr          hdr;
    Level2Hdr       lv2;
    bool            hasLv2   = false;
    uint32_t        hdrLen   = 64;
    int8_t          mapState = -1;      // -1 nie sprawdzana, 0 brak / uszkodzona, 1 dobra
    String          mapErr;

    inline uint16_t rd16(const uint8_t* p) { return (uint16_t)(p[0] | (p[1] << 8)); }       // bajtami: flash bez wyrownania
    inline uint32_t rd32(const uint8_t* p) {
        return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
    }

    uint32_t crc32(const uint8_t* p, uint32_t n) {     // CRC-32 jak zlib (wielomian 0xEDB88320)
        static uint32_t tab[256];
        static bool tabOk = false;
        if (!tabOk) {
            for (uint32_t i = 0; i < 256; i++) {
                uint32_t c = i;
                for (int k = 0; k < 8; k++) c = (c & 1) ? 0xEDB88320UL ^ (c >> 1) : c >> 1;
                tab[i] = c;
            }
            tabOk = true;
        }
        uint32_t c = 0xFFFFFFFFUL;
        while (n--) c = tab[(c ^ *p++) & 0xFF] ^ (c >> 8);
        return c ^ 0xFFFFFFFFUL;
    }

    void openMap() {
        if (mapState >= 0) return;
        mapState = 0;
        const esp_partition_t* part = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, (esp_partition_subtype_t)0x40, "mapa");
        if (!part) {
            mapErr = "Brak partycji mapy (wgraj nowa tablice partycji)";
            return;
        }
        if (esp_partition_read(part, 0, &hdr, sizeof(hdr)) != ESP_OK ||
            (memcmp(hdr.magic, "TDMAP01", 8) != 0 && memcmp(hdr.magic, "TDMAP02", 8) != 0)) {
            mapErr = "Brak mapy: wgraj mapa.bin pod adres 0x400000";
            return;
        }
        hasLv2 = memcmp(hdr.magic, "TDMAP02", 8) == 0;              // 14.11: + drogi lokalne regionu
        hdrLen = hasLv2 ? 128 : sizeof(hdr);
        if (hasLv2 && esp_partition_read(part, sizeof(hdr), &lv2, sizeof(lv2)) != ESP_OK) {
            mapErr = "Mapa uszkodzona (naglowek)";
            return;
        }
        if (hdr.total < hdrLen || hdr.total > part->size) {
            mapErr = "Mapa uszkodzona (rozmiar)";
            return;
        }
        const void* ptr = nullptr;
        spi_flash_mmap_handle_t h;
        if (esp_partition_mmap(part, 0, hdr.total, SPI_FLASH_MMAP_DATA, &ptr, &h) != ESP_OK) {
            mapErr = "Mapa: blad mapowania pamieci";
            return;
        }
        uint32_t t0 = millis();
        // 14.11: CRC calej mapy (do 12 MB = kilka sekund) tylko raz po wgraniu - wynik zapamietany w NVS
        Preferences pr;
        pr.begin("mapa", true);
        const bool known = pr.getUInt("crcOk", 0) == hdr.crc && pr.getUInt("crcB", 0) == hdr.built &&
                           pr.getUInt("crcT", 0) == hdr.total;
        pr.end();
        if (!known) {
            TFTCANVAS_Utils::clear();
            txt(10, 100, "Sprawdzam mape (tylko raz po wgraniu)...", 0xFFFF);
            TFTCANVAS_Utils::push();
            uint32_t c = crc32((const uint8_t*)ptr + hdrLen, hdr.total - hdrLen);
            if (c != hdr.crc) {
                spi_flash_munmap(h);
                mapErr = "Mapa uszkodzona (CRC) - wgraj ponownie";
                logger.log(logging::LoggerLevel::LOGGER_LEVEL_ERROR, "MAPA", "CRC %08X, w naglowku %08X", (unsigned)c, (unsigned)hdr.crc);
                return;
            }
            pr.begin("mapa", false);
            pr.putUInt("crcOk", hdr.crc);
            pr.putUInt("crcB", hdr.built);
            pr.putUInt("crcT", hdr.total);
            pr.end();
        }
        mapBase  = (const uint8_t*)ptr;
        mapState = 1;
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "MAPA", "mapa %u B%s, CRC %s (%u ms)", (unsigned)hdr.total,
                   hasLv2 ? " + drogi lokalne" : "", known ? "sprawdzone wczesniej" : "OK", (unsigned)(millis() - t0));
    }

    // ------------------------------------------------------------------ widok

    const int   MAP_H = 216, CX = 160, CY = 118;    // obszar mapy 0..215 (pod paskiem stacji 0..21)
    int         sel = -1;               // wybrana stacja (N/B, dotyk), -1 = brak
    int topH() { return 22; }           // pasek gorny: 2 wiersze (uzytkownik 14.11)
    double      cLat = 52.0, cLon = 19.0;
    float       mpp  = 2048.0f;                     // metry na piksel (2 ... 4096, co 2x)
    bool        follow = true;                      // srodek na mojej pozycji
    float       kx = 1, ky = 1;                     // piksele na stopien
    bool        viewLoaded = false;

    void setScale() {
        ky = 111132.0f / mpp;
        kx = 111320.0f * cosf((float)cLat * DEG_TO_RAD) / mpp;
    }

    bool ownPos(double& lat, double& lon) {
        if (!gps.location.isValid() || gps.location.age() > 30000) return false;
        lat = gps.location.lat();
        lon = gps.location.lng();
        return !(lat == 0.0 && lon == 0.0);
    }

    // obcinanie do obszaru mapy (Cohen-Sutherland): dlugie linie poza ekranem nie sa rysowane piksel po pikselu
    inline uint8_t outCode(float x, float y) {
        uint8_t c = 0;
        if (x < 0) c |= 1; else if (x > 319) c |= 2;
        if (y < 0) c |= 4; else if (y > MAP_H - 1) c |= 8;
        return c;
    }

    int         dashN = 0;                          // faza kreskowania (ciagla wzdluz linii)

    void dashLine(int x0, int y0, int x1, int y1, uint16_t col, uint8_t on, uint8_t per) {   // on pikseli z per
        int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1, dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1, err = dx + dy;
        while (true) {
            if ((dashN++ % per) < on) g().drawPixel(x0, y0, col);
            if (x0 == x1 && y0 == y1) break;
            int e2 = 2 * err;
            if (e2 >= dy) { err += dy; x0 += sx; }
            if (e2 <= dx) { err += dx; y0 += sy; }
        }
    }

    void line(float x0, float y0, float x1, float y1, uint16_t col, uint8_t w, uint8_t dash = 0) {
        uint8_t c0 = outCode(x0, y0), c1 = outCode(x1, y1);
        for (int it = 0; it < 6 && (c0 | c1); it++) {
            if (c0 & c1) return;
            uint8_t c = c0 ? c0 : c1;
            float x, y;
            if (c & 8)      { x = x0 + (x1 - x0) * (MAP_H - 1 - y0) / (y1 - y0); y = MAP_H - 1; }
            else if (c & 4) { x = x0 + (x1 - x0) * (0 - y0) / (y1 - y0); y = 0; }
            else if (c & 2) { y = y0 + (y1 - y0) * (319 - x0) / (x1 - x0); x = 319; }
            else            { y = y0 + (y1 - y0) * (0 - x0) / (x1 - x0); x = 0; }
            if (c == c0) { x0 = x; y0 = y; c0 = outCode(x0, y0); }
            else         { x1 = x; y1 = y; c1 = outCode(x1, y1); }
        }
        if (c0 | c1) return;
        int ix0 = (int)lroundf(x0), iy0 = (int)lroundf(y0), ix1 = (int)lroundf(x1), iy1 = (int)lroundf(y1);
        if (dash) {                                     // 1 kolej 4/7, 2 polna 3/5, 3 sciezka 1/3
            static const uint8_t ON[4] = {1, 4, 3, 1}, PER[4] = {1, 7, 5, 3};
            dashLine(ix0, iy0, ix1, iy1, col, ON[dash & 3], PER[dash & 3]);
            return;
        }
        if (w <= 1) {
            g().drawLine(ix0, iy0, ix1, iy1, col);
            return;
        }
        const bool hor = abs(ix1 - ix0) > abs(iy1 - iy0);     // 16.11: dowolna grubosc (moj slad 2-3 px + obwodka)
        for (int k = -((w - 1) / 2); k <= w / 2; k++) {
            if (hor) g().drawLine(ix0, iy0 + k, ix1, iy1 + k, col);
            else g().drawLine(ix0 + k, iy0, ix1 + k, iy1, col);
        }
    }

    // klasy linii (kolejnosc = kolejnosc rysowania); 9-13 = poziom 2 TDMAP02 (drogi lokalne regionu, pod poziomem 1)
    //                          jezioro rzeka   brzeg   kolej   woj.    kraj.    ekspr.  autostr. granica powiat. ulica   polna   sciezka chodnik
    const uint16_t  LCOL[14] = {0x1A9F, 0x2B3F, 0x5EDF, 0x8410, 0xCE59, 0xFE60,  0xFC60, 0xF8A0, 0xC81F, 0xA514, 0x6B4D, 0x9A66, 0x5ACB, 0x4228};
    const float     LMAX[14] = {1e9f,   600.0f, 1e9f,   130.0f, 130.0f, 1100.0f, 1e9f,   1e9f,   1e9f,   130.0f, 16.0f,  16.0f,  8.0f,   16.0f};
    const uint8_t   LW[14]   = {1, 1, 1, 1, 1, 1, 2, 2, 1, 1, 1, 1, 1, 1};
    const uint8_t   LDASH[14] = {0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 2, 3, 3};     // 1 kolej, 2 polna, 3 sciezka/chodnik
    // 16.11 (uzytkownik: "stacje mogly by mocniej swiecic niz sama mapa"): drogi, rzeki i nazwy miejscowosci
    // przygaszone do ok. 70 %, stacje i moj slad w pelnej jasnosci (#MAPDIM 0/1 w wersji testowej)
    // 17.11 (uzytkownik): kontrast samej mapy H / J co 5 % (20-200 %, zapamietany); stacje, slady i moj slad zawsze 100 %
    bool            mapDim = true;
    int             mapLevel = 70;
    // 17.11 (uzytkownik: "rob tryb dzienny"): T na mapie = jasne tlo i wlasna paleta (wyrazna w sloncu); osobny kontrast
    // (H slabiej / J mocniej: w dzien linie jasniejsze / ciemniejsze). Stacje, slady i moj slad bez zmian (czarne obwodki).
    bool            mapDay = false;
    int             mapLevelD = 100;
    const uint16_t  DAY_BG = 0xFFFF;
    //                          jezioro rzeka   brzeg   kolej   woj.    kraj.   ekspr.  autostr. granica powiat. ulica  polna   sciezka chodnik
    const uint16_t  LCOL_D[14] = {0x1A9F, 0x2B3F, 0x3A9F, 0x4208, 0xCC60, 0xF320, 0xF8A0, 0xC000, 0xC81F, 0x7BEF, 0xA534, 0x9A66, 0x630C, 0xAD55};
    const uint16_t  PCOL_N[4] = {0xFFFF, 0xEF7D, 0xC618, 0x8C51};   // miejscowosci w nocy (miasto >= 100 tys. ... wies)
    const uint16_t  PCOL_D[4] = {0x0000, 0x2104, 0x4208, 0x6B4D};   // i w dzien
    uint16_t scaleC(uint16_t c, int pct) {          // jasnosc koloru w %, powyzej 100 rozjasnia (do pelnego kanalu)
        if (pct == 100) return c;
        int r = (c >> 11) & 31, gg = (c >> 5) & 63, b = c & 31;
        r  = r * pct / 100;  if (r > 31) r = 31;
        gg = gg * pct / 100; if (gg > 63) gg = 63;
        b  = b * pct / 100;  if (b > 31) b = 31;
        return (uint16_t)((r << 11) | (gg << 5) | b);
    }
    uint16_t dayAdj(uint16_t c, int pct) {          // dzien: ponizej 100 % blizej bieli (slabiej), powyzej ciemniej (mocniej)
        if (pct == 100) return c;
        int r = (c >> 11) & 31, gg = (c >> 5) & 63, b = c & 31;
        if (pct > 100) {
            r = r * 100 / pct; gg = gg * 100 / pct; b = b * 100 / pct;
        } else {
            r += (31 - r) * (100 - pct) / 100; gg += (63 - gg) * (100 - pct) / 100; b += (31 - b) * (100 - pct) / 100;
        }
        return (uint16_t)((r << 11) | (gg << 5) | b);
    }
    uint16_t dimC(uint16_t c) { return !mapDim ? c : (mapDay ? dayAdj(c, mapLevelD) : scaleC(c, mapLevel)); }
    uint16_t fgC() { return mapDay ? 0x0000 : 0xFFFF; }            // krzyz mojej pozycji, podzialka, ramka wybranej stacji
    const float     LV2_MAX = 32.0f;                    // drogi lokalne rysowane od 32 m/px w dol
    // miejscowosci: miasto >= 100 tys., miasto, miasteczko, wies
    const float     PMAX[4] = {1e9f, 2100.0f, 520.0f, 70.0f};

    struct Place {
        int16_t        x, y;
        uint8_t        cls, len;
        const uint8_t* name;
    };
    const int   PL_MAX = 180;
    Place       pl[PL_MAX];
    int         plN = 0;

    struct Rect { int16_t x0, y0, x1, y1; };
    const int   RC_MAX = 90;
    Rect        rc[RC_MAX];
    int         rcN = 0;

    bool takeRect(int x0, int y0, int x1, int y1) {     // miejsce na napis wolne? (zajmuje je)
        if (x0 < 0 || x1 > 319 || y0 < topH() || y1 > MAP_H - 1) return false;
        for (int i = 0; i < rcN; i++)
            if (x0 <= rc[i].x1 && x1 >= rc[i].x0 && y0 <= rc[i].y1 && y1 >= rc[i].y0) return false;
        if (rcN < RC_MAX) rc[rcN++] = {(int16_t)x0, (int16_t)y0, (int16_t)x1, (int16_t)y1};
        return true;
    }

    void drawLevel(uint32_t idxOff, double lat0, double lon0, double dlat, double dlon, int nx, int ny) {
        const double latMax = cLat + CY / ky, latMin = cLat - (MAP_H - CY) / ky;
        const double lonMin = cLon - CX / kx, lonMax = cLon + (320 - CX) / kx;
        int ty0 = (int)floor((latMin - lat0) / dlat), ty1 = (int)floor((latMax - lat0) / dlat);
        int tx0 = (int)floor((lonMin - lon0) / dlon), tx1 = (int)floor((lonMax - lon0) / dlon);
        if (ty1 < 0 || tx1 < 0 || ty0 >= ny || tx0 >= nx) return;
        if (ty0 < 0) ty0 = 0;
        if (tx0 < 0) tx0 = 0;
        if (ty1 >= ny) ty1 = ny - 1;
        if (tx1 >= nx) tx1 = nx - 1;
        const uint8_t* idx = mapBase + idxOff;
        for (int ty = ty0; ty <= ty1; ty++) {
            for (int tx = tx0; tx <= tx1; tx++) {
                uint32_t t = (uint32_t)ty * nx + tx;
                uint32_t a = rd32(idx + 4 * t), b = rd32(idx + 4 * (t + 1));
                if (a >= b || b > hdr.total) continue;
                const uint8_t* p = mapBase + a;
                const uint8_t* e = mapBase + b;
                const float sx0 = CX + (float)((lon0 + tx * dlon - cLon) * kx), fx = (float)(dlon * kx / 65535.0);
                const float sy0 = CY - (float)((lat0 + ty * dlat - cLat) * ky), fy = (float)(dlat * ky / 65535.0);
                while (p < e) {
                    uint8_t c = p[0];
                    if (c & 0x80) {                     // miejscowosc (zbierana, rysowana po liniach)
                        uint8_t cls = c & 0x7F, len = p[5];
                        if (cls < 4 && mpp <= PMAX[cls] && plN < PL_MAX) {
                            float x = sx0 + rd16(p + 1) * fx, y = sy0 - rd16(p + 3) * fy;
                            if (x >= 0 && x < 320 && y >= 22 && y < MAP_H) pl[plN++] = {(int16_t)x, (int16_t)y, cls, len, p + 6};
                        }
                        p += 6 + len;
                        continue;
                    }
                    uint16_t n = rd16(p + 1);
                    const uint8_t* q = p + 3;
                    p = q + 4 * (uint32_t)n;
                    if (c > 13 || mpp > LMAX[c] || p > e) continue;
                    float px = sx0 + rd16(q) * fx, py = sy0 - rd16(q + 2) * fy;
                    int lx = (int)px, ly = (int)py;
                    dashN = 0;
                    for (uint16_t i = 1; i < n; i++) {
                        q += 4;
                        float x = sx0 + rd16(q) * fx, y = sy0 - rd16(q + 2) * fy;
                        if ((int)x == lx && (int)y == ly && i + 1 < n) continue;     // ten sam piksel: pomin
                        line(px, py, x, y, dimC(mapDay ? LCOL_D[c] : LCOL[c]), LW[c], LDASH[c]);
                        px = x; py = y; lx = (int)x; ly = (int)y;
                    }
                }
            }
        }
    }

    // ------------------------------------------------------------------ 20.11: plansza gry WYSCIGI (game_utils)

    // gruba linia (promien r px) do bufora W x H; kolor juz z zamienionymi bajtami jak bufor sprite
    void gThick(uint16_t* buf, int W, int H, float x0, float y0, float x1, float y1, float r, uint16_t col) {
        int bx0 = (int)floorf(fminf(x0, x1) - r), bx1 = (int)ceilf(fmaxf(x0, x1) + r);
        int by0 = (int)floorf(fminf(y0, y1) - r), by1 = (int)ceilf(fmaxf(y0, y1) + r);
        if (bx1 < 0 || by1 < 0 || bx0 >= W || by0 >= H) return;
        if (bx0 < 0) bx0 = 0;
        if (by0 < 0) by0 = 0;
        if (bx1 >= W) bx1 = W - 1;
        if (by1 >= H) by1 = H - 1;
        const float dx = x1 - x0, dy = y1 - y0, L2 = dx * dx + dy * dy, r2 = r * r;
        for (int y = by0; y <= by1; y++) {
            uint16_t* row = buf + (size_t)y * W;
            const float py = y + 0.5f - y0;
            for (int x = bx0; x <= bx1; x++) {
                const float px = x + 0.5f - x0;
                float t = L2 > 0.0f ? (px * dx + py * dy) / L2 : 0.0f;
                if (t < 0.0f) t = 0.0f;
                else if (t > 1.0f) t = 1.0f;
                const float ex = px - t * dx, ey = py - t * dy;
                if (ex * ex + ey * ey <= r2) row[x] = col;
            }
        }
    }

    // drogi i wody mapy do bufora gry: srodek lat/lon, m_pp metrow na piksel, grubosc [px] i kolor (RGB565) kazdej klasy
    // (grubosc 0 = klasa pominieta); kolejnosc: wody, polne/sciezki, ulice i powiatowe, wojewodzkie/krajowe, ekspresowe
    bool renderForGame(uint16_t* buf, int W, int H, double lat, double lon, float m_pp, const uint8_t* wcls,
                       const uint16_t* ccls) {
        openMap();
        if (mapState != 1 || !buf || !mapBase) return false;
        const double kyg = 111132.0 / m_pp, kxg = 111320.0 * cos(lat * DEG_TO_RAD) / m_pp;
        const double latMax = lat + (H / 2.0) / kyg, latMin = lat - (H / 2.0) / kyg;
        const double lonMin = lon - (W / 2.0) / kxg, lonMax = lon + (W / 2.0) / kxg;
        static const uint8_t PASS[5][3] = {{0, 1, 2}, {11, 12, 13}, {9, 10, 255}, {4, 5, 255}, {6, 7, 255}};
        for (int pass = 0; pass < 5; pass++) {
            for (int lvl = 0; lvl < 2; lvl++) {
                uint32_t idxOff;
                double la0, lo0, dla, dlo;
                int nx, ny;
                if (lvl == 0) {                         // drogi lokalne regionu (TDMAP02)
                    if (!hasLv2) continue;
                    idxOff = lv2.idx;
                    la0 = lv2.lat0 * 1e-5;
                    lo0 = lv2.lon0 * 1e-5;
                    dla = lv2.dlat * 1e-5;
                    dlo = lv2.dlon * 1e-5;
                    nx = lv2.nx;
                    ny = lv2.ny;
                } else {                                // drogi glowne, dokladny poziom
                    const LevelHdr& L = hdr.lv[1];
                    idxOff = L.idx;
                    la0 = hdr.lat0 * 1e-5;
                    lo0 = hdr.lon0 * 1e-5;
                    dla = L.dlat * 1e-5;
                    dlo = L.dlon * 1e-5;
                    nx = L.nx;
                    ny = L.ny;
                }
                int ty0 = (int)floor((latMin - la0) / dla), ty1 = (int)floor((latMax - la0) / dla);
                int tx0 = (int)floor((lonMin - lo0) / dlo), tx1 = (int)floor((lonMax - lo0) / dlo);
                if (ty1 < 0 || tx1 < 0 || ty0 >= ny || tx0 >= nx) continue;
                if (ty0 < 0) ty0 = 0;
                if (tx0 < 0) tx0 = 0;
                if (ty1 >= ny) ty1 = ny - 1;
                if (tx1 >= nx) tx1 = nx - 1;
                const uint8_t* idx = mapBase + idxOff;
                for (int ty = ty0; ty <= ty1; ty++) {
                    for (int tx = tx0; tx <= tx1; tx++) {
                        const uint32_t t = (uint32_t)ty * nx + tx;
                        const uint32_t a = rd32(idx + 4 * t), b = rd32(idx + 4 * (t + 1));
                        if (a >= b || b > hdr.total) continue;
                        const uint8_t* p = mapBase + a;
                        const uint8_t* e = mapBase + b;
                        const double sx0 = W / 2.0 + (lo0 + tx * dlo - lon) * kxg, fx = dlo * kxg / 65535.0;
                        const double sy0 = H / 2.0 - (la0 + ty * dla - lat) * kyg, fy = dla * kyg / 65535.0;
                        while (p < e) {
                            const uint8_t c = p[0];
                            if (c & 0x80) {             // miejscowosc - w grze bez napisow
                                p += 6 + p[5];
                                continue;
                            }
                            const uint16_t n = rd16(p + 1);
                            const uint8_t* q = p + 3;
                            p = q + 4 * (uint32_t)n;
                            if (p > e || c > 13 || !wcls[c]) continue;
                            if (PASS[pass][0] != c && PASS[pass][1] != c && PASS[pass][2] != c) continue;
                            const float r = wcls[c] * 0.5f;
                            const uint16_t col = (uint16_t)((ccls[c] >> 8) | (ccls[c] << 8));
                            float px = (float)(sx0 + rd16(q) * fx), py = (float)(sy0 - rd16(q + 2) * fy);
                            for (uint16_t i = 1; i < n; i++) {
                                q += 4;
                                const float x = (float)(sx0 + rd16(q) * fx), y = (float)(sy0 - rd16(q + 2) * fy);
                                gThick(buf, W, H, px, py, x, y, r, col);
                                px = x;
                                py = y;
                            }
                        }
                    }
                }
            }
        }
        return true;
    }

    bool gameCenter(double& lat, double& lon) {     // true = moja pozycja GPS; false = srodek ostatniego widoku mapy
        if (ownPos(lat, lon)) return true;
        if (viewLoaded) {
            lat = cLat;
            lon = cLon;
            return false;
        }
        Preferences pr;
        pr.begin("mapa", true);
        lat = pr.getDouble("lat", 52.0);
        lon = pr.getDouble("lon", 19.0);
        pr.end();
        return false;
    }

    int nearTowns(double lat, double lon, float radiusKm, GameTown* out, int maxN) {     // 20.11: trasy gry w miastach
        openMap();
        if (mapState != 1 || !mapBase || maxN <= 0) return 0;
        int n = 0;
        const double kLon = 111.320 * cos(lat * DEG_TO_RAD), dLat = radiusKm / 111.132, dLon = radiusKm / kLon;
        for (int lvl = 0; lvl < 2; lvl++) {
            const LevelHdr& L = hdr.lv[lvl];
            const double la0 = hdr.lat0 * 1e-5, lo0 = hdr.lon0 * 1e-5, dla = L.dlat * 1e-5, dlo = L.dlon * 1e-5;
            int ty0 = (int)floor((lat - dLat - la0) / dla), ty1 = (int)floor((lat + dLat - la0) / dla);
            int tx0 = (int)floor((lon - dLon - lo0) / dlo), tx1 = (int)floor((lon + dLon - lo0) / dlo);
            if (ty1 < 0 || tx1 < 0 || ty0 >= L.ny || tx0 >= L.nx) continue;
            if (ty0 < 0) ty0 = 0;
            if (tx0 < 0) tx0 = 0;
            if (ty1 >= L.ny) ty1 = L.ny - 1;
            if (tx1 >= L.nx) tx1 = L.nx - 1;
            const uint8_t* idx = mapBase + L.idx;
            for (int ty = ty0; ty <= ty1; ty++)
                for (int tx = tx0; tx <= tx1; tx++) {
                    const uint32_t t = (uint32_t)ty * L.nx + tx;
                    const uint32_t a = rd32(idx + 4 * t), b = rd32(idx + 4 * (t + 1));
                    if (a >= b || b > hdr.total) continue;
                    const uint8_t* p = mapBase + a;
                    const uint8_t* e = mapBase + b;
                    while (p < e) {
                        const uint8_t c = p[0];
                        if (!(c & 0x80)) {              // linia: pomin
                            p += 3 + 4 * (uint32_t)rd16(p + 1);
                            continue;
                        }
                        const uint8_t cls = c & 0x7F, len = p[5];
                        if (cls <= 2 && p + 6 + len <= e) {
                            const double plat = la0 + (ty + rd16(p + 3) / 65535.0) * dla;
                            const double plon = lo0 + (tx + rd16(p + 1) / 65535.0) * dlo;
                            const double dy = (plat - lat) * 111.132, dx = (plon - lon) * kLon;
                            const float km = (float)sqrt(dx * dx + dy * dy);
                            char nm[24];
                            const int m = len < 23 ? len : 23;
                            memcpy(nm, p + 6, m);
                            nm[m] = 0;
                            bool dup = false;
                            for (int i = 0; i < n; i++) if (!strcmp(out[i].name, nm)) dup = true;
                            if (!dup && km <= radiusKm && (n < maxN || km < out[n - 1].km)) {
                                int i = n < maxN ? n++ : n - 1;     // wstawienie od najblizszego
                                while (i > 0 && out[i - 1].km > km) {
                                    out[i] = out[i - 1];
                                    i--;
                                }
                                out[i].lat = plat;
                                out[i].lon = plon;
                                out[i].km = km;
                                out[i].cls = cls;
                                memcpy(out[i].name, nm, sizeof(nm));
                            }
                        }
                        p += 6 + len;
                    }
                }
        }
        return n;
    }

    void drawMapData() {
        if (hasLv2 && mpp <= LV2_MAX)                   // drogi lokalne regionu pod drogami glownymi
            drawLevel(lv2.idx, lv2.lat0 * 1e-5, lv2.lon0 * 1e-5, lv2.dlat * 1e-5, lv2.dlon * 1e-5, lv2.nx, lv2.ny);
        const LevelHdr& L = hdr.lv[mpp <= 128.0f ? 1 : 0];
        drawLevel(L.idx, hdr.lat0 * 1e-5, hdr.lon0 * 1e-5, L.dlat * 1e-5, L.dlon * 1e-5, L.nx, L.ny);
    }

    // ------------------------------------------------------------------ stacje APRS

    // 14.11 (uzytkownik): 100 stacji (PSRAM; bez PSRAM 40), stacja, punkt sladu i kropka mojej ramki znikaja 1 h po
    // ostatniej ramce (jak aprs.fi); wszystko przezywa wylaczenie (/stacje.bin, /slad.bin, /ramki.bin). Wiek: z czasu GPS
    // (UTC ramki), a bez niego z CZASU PRACY - zegar sekund wlaczenia, ktory po restarcie liczy dalej od zapisanej
    // wartosci (przerwa w zasilaniu sie nie liczy). Zapis: stacje przepisywane, slad i kropki dopisywane (malo pisania).
    const int       ST_MAX = 100, ST_MAX_RAM = 40, HIST = 40, HIST_V2 = 12;
    const uint32_t  ST_TTL_S = 3600;
    const char*     ST_FILE = "/stacje.bin";
    const char*     ST_TMP  = "/stacje.tmp";
    struct Station {
        char     call[10];
        float    lat, lon;
        uint32_t op;                    // czas pracy ostatniej ramki [s]
        int16_t  rssi, course, speed;
        bool     digi;                  // odebrana przez digipeater (w sciezce jest "*")
        char     via[10];               // ostatni digi ze znakiem (bez WIDE)
        char     comment[64];           // opis stacji (komentarz z ramki APRS)
        uint8_t  hN, hPos;
        float    hLat[HIST], hLon[HIST];
        uint32_t utc;                   // czas ostatniej ramki (UTC z GPS, 0 = nieznany)
        uint32_t hOp[HIST];             // 17.11: czas pracy kazdej pozycji sladu [s] (slady stacji z ostatnich 15 min)
        uint32_t firstOp, firstUtc;     // 17.11: pierwsza ramka (ekran P)
        uint16_t cnt;                   // 17.11: ramek z pozycja
        int16_t  snr10, alt;            // 17.11: SNR x10 [dB], wysokosc [m]
        char     raw[180];              // 17.11: ostatnia ramka w calosci (ekran P: sciezka i wszystko)
    };
    struct StationV2 {                  // /stacje.bin ver 2 (do 16.11) - wczytanie po aktualizacji
        char     call[10];
        float    lat, lon;
        uint32_t op;
        int16_t  rssi, course, speed;
        bool     digi;
        char     via[10];
        char     comment[64];
        uint8_t  hN, hPos;
        float    hLat[HIST_V2], hLon[HIST_V2];
        uint32_t utc;
    };
    Station*    st = nullptr;
    int         stN = 0, stCap = 0;
    bool        stDirty = false;        // lista zmieniona od ostatniego zapisu
    uint32_t    stSaveMs = 0, stTickMs = 0;

    uint32_t    opBase = 0;             // czas pracy z poprzednich wlaczen [s] (NVS mapa/op)
    uint32_t    opSavedMs = 0;

    uint32_t opNow() { return opBase + millis() / 1000; }

    void opLoad() {
        Preferences p;
        p.begin("mapa", true);
        opBase = p.getUInt("op", 0);
        mapLevel = p.getUChar("kontr", 70);         // 17.11: kontrast mapy (H / J)
        if (mapLevel < 20 || mapLevel > 200) mapLevel = 70;
        mapLevelD = p.getUChar("kontrD", 100);      // 17.11: tryb dzienny (T) i jego kontrast
        if (mapLevelD < 20 || mapLevelD > 200) mapLevelD = 100;
        mapDay = p.getBool("dzien", false);
        p.end();
    }

    void mapLevelSave() {
        Preferences p;
        p.begin("mapa", false);
        p.putUChar("kontr", (uint8_t)mapLevel);
        p.putUChar("kontrD", (uint8_t)mapLevelD);
        p.putBool("dzien", mapDay);
        p.end();
    }

    void opSave() {
        Preferences p;
        p.begin("mapa", false);
        p.putUInt("op", opNow());
        p.end();
        opSavedMs = millis();
    }

    bool clockOk() {                    // zegar ustawiony z GPS (data, nie tylko godzina)
        return timeStatus() != timeNotSet && year() >= 2026 && year() < 2080;
    }

    uint32_t ageOf(uint32_t op, uint32_t utc) {     // sekundy od zdarzenia: z GPS albo z czasu pracy
        if (utc && clockOk()) {
            uint32_t t = (uint32_t)now();
            return t > utc ? t - utc : 0;
        }
        uint32_t o = opNow();
        return o > op ? o - op : 0;
    }

    uint32_t stAge(const Station& s) { return ageOf(s.op, s.utc); }

    struct StHdr { char magic[4]; uint16_t ver, size, n, pad; };

    // 17.11 (uzytkownik: "czy dzisiejsze poprawki nie zamula tdecka"): stacja w RAM ma 788 B (historia 40 pozycji
    // z czasem, cala ramka), a lista jest przepisywana co 5 min w petli glownej - zapis flasha zatrzymuje oba rdzenie
    // (100 stacji = ~80 KB = ponad 1,5 s). Plik ver 4 zwarty: stale pola + tylko zajeta historia + ramka swojej dlugosci
    // (typowo ~250 B/stacje), zapis paczkami 2 KB.
    struct StRec {
        char     call[10];
        float    lat, lon;
        uint32_t op, utc, firstOp, firstUtc;
        int16_t  rssi, course, speed, snr10, alt;
        uint16_t cnt;
        bool     digi;
        char     via[10];
        char     comment[64];
        uint8_t  hN, rawLen;
    };

    // 17.11: zmierzone na TKN-6 - SPIFFS pisze ok. 50 ms/KB + ok. 0,35 s stale (30 stacji = 0,77 s, 100 = 1,6 s), a
    // zapis byl w petli glownej (ekran i klawisze staly - tak bylo tez przed 17.11). Teraz petla tylko sklada obraz pliku
    // w PSRAM (ms), a pisze zadanie "stsave" na rdzeniu 0 paczkami 2 KB z przerwami (jak lista ISM). Wylaczenie z menu
    // i restart: zapis od razu (po zakonczeniu ewentualnego zapisu w tle).
    const size_t    ST_IMG_MAX = sizeof(StHdr) + ST_MAX * (sizeof(StRec) + HIST * 12 + 180);
    uint8_t*        stImg = nullptr;
    size_t          stImgLen = 0;
    volatile bool   stSaving = false;

    size_t stBuild(uint8_t* out) {                  // obraz pliku ver 4
        size_t wl = 0;
        auto put = [&](const void* p, size_t n) {
            memcpy(out + wl, p, n);
            wl += n;
        };
        StHdr h = {{'T', 'D', 'S', 'T'}, 4, (uint16_t)sizeof(StRec), (uint16_t)stN, 0};
        put(&h, sizeof(h));
        for (int i = 0; i < stN; i++) {
            const Station& s = st[i];
            StRec r;
            memset(&r, 0, sizeof(r));
            memcpy(r.call, s.call, sizeof(r.call));
            r.lat = s.lat; r.lon = s.lon; r.op = s.op; r.utc = s.utc; r.firstOp = s.firstOp; r.firstUtc = s.firstUtc;
            r.rssi = s.rssi; r.course = s.course; r.speed = s.speed; r.snr10 = s.snr10; r.alt = s.alt; r.cnt = s.cnt;
            r.digi = s.digi;
            memcpy(r.via, s.via, sizeof(r.via));
            memcpy(r.comment, s.comment, sizeof(r.comment));
            r.hN = s.hN <= HIST ? s.hN : 0;
            r.rawLen = (uint8_t)strnlen(s.raw, sizeof(s.raw) - 1);
            put(&r, sizeof(r));
            for (int j = 0; j < r.hN; j++) {            // historia od najstarszej
                const int k = (s.hPos - r.hN + j + HIST) % HIST;
                put(&s.hLat[k], 4);
                put(&s.hLon[k], 4);
                put(&s.hOp[k], 4);
            }
            put(s.raw, r.rawLen);
        }
        return wl;
    }

    bool stWrite(const uint8_t* img, size_t n, bool slow) {    // slow = w tle: paczki 2 KB, 8 ms przerwy (ekran, klawisze)
        File f = SPIFFS.open(ST_TMP, FILE_WRITE);
        if (!f) return false;
        bool ok = true;
        for (size_t o = 0; o < n && ok; o += 2048) {
            const size_t c = n - o < 2048 ? n - o : 2048;
            ok = f.write(img + o, c) == c;
            if (slow) vTaskDelay(pdMS_TO_TICKS(8));
        }
        f.close();
        if (!ok) {
            SPIFFS.remove(ST_TMP);
            return false;
        }
        SPIFFS.remove(ST_FILE);
        return SPIFFS.rename(ST_TMP, ST_FILE);
    }

    void stSaveTaskFn(void*) {
        if (!stWrite(stImg, stImgLen, true)) stDirty = true;    // nastepna proba za 5 min / przy wylaczeniu
        stSaving = false;
        vTaskDelete(nullptr);
    }

    void saveStations(bool background = false) {
        if (!st) return;
        if (stSaving) {
            if (background) return;                  // poprzedni zapis jeszcze trwa - zmiany pojda nastepnym razem
            const uint32_t t0 = millis();
            while (stSaving && millis() - t0 < 8000) delay(5);
        }
        if (!stImg) stImg = (uint8_t*)bigAlloc(ST_IMG_MAX);
        if (!stImg) return;
        stImgLen = stBuild(stImg);
        stDirty  = false;
        stSaveMs = millis();
        stSaving = true;
        if (background && xTaskCreatePinnedToCore(stSaveTaskFn, "stsave", 4096, nullptr, 1, nullptr, 0) == pdPASS) return;
        if (!stWrite(stImg, stImgLen, false)) stDirty = true;
        stSaving = false;
    }

    void loadStations() {
        const char* path = SPIFFS.exists(ST_FILE) ? ST_FILE : (SPIFFS.exists(ST_TMP) ? ST_TMP : nullptr);
        if (!path) return;
        File f = SPIFFS.open(path, FILE_READ);
        if (!f) return;
        StHdr h;
        if (f.read((uint8_t*)&h, sizeof(h)) != sizeof(h) || memcmp(h.magic, "TDST", 4) != 0 ||
            !((h.ver == 4 && h.size == sizeof(StRec)) || (h.ver == 3 && h.size == sizeof(Station)) ||
              (h.ver == 2 && h.size == sizeof(StationV2)))) {
            f.close();
            return;
        }
        for (int k = 0; k < h.n && stN < stCap; k++) {
            Station s;
            if (h.ver == 2) {
                StationV2 o;
                if (f.read((uint8_t*)&o, sizeof(o)) != sizeof(o)) break;
                memset(&s, 0, sizeof(s));
                memcpy(s.call, o.call, sizeof(s.call));
                s.lat = o.lat; s.lon = o.lon; s.op = o.op;
                s.rssi = o.rssi; s.course = o.course; s.speed = o.speed;
                s.digi = o.digi;
                memcpy(s.via, o.via, sizeof(s.via));
                memcpy(s.comment, o.comment, sizeof(s.comment));
                s.utc = o.utc;
                s.firstOp = o.op; s.firstUtc = o.utc; s.cnt = 1;
                uint8_t n = (o.hN <= HIST_V2 && o.hPos < HIST_V2) ? o.hN : 0;
                for (int j = 0; j < n; j++) {           // stara historia od najstarszej, bez czasu (nie jest juz slad z 15 min)
                    int kk = (o.hPos - n + j + HIST_V2) % HIST_V2;
                    s.hLat[j] = o.hLat[kk];
                    s.hLon[j] = o.hLon[kk];
                }
                s.hN = n;
                s.hPos = n % HIST;
            } else if (h.ver == 4) {                    // 17.11: zwarty (stale pola + zajeta historia + ramka)
                StRec r;
                if (f.read((uint8_t*)&r, sizeof(r)) != sizeof(r) || r.hN > HIST || r.rawLen >= sizeof(s.raw)) break;
                memset(&s, 0, sizeof(s));
                memcpy(s.call, r.call, sizeof(s.call));
                s.lat = r.lat; s.lon = r.lon; s.op = r.op; s.utc = r.utc; s.firstOp = r.firstOp; s.firstUtc = r.firstUtc;
                s.rssi = r.rssi; s.course = r.course; s.speed = r.speed; s.snr10 = r.snr10; s.alt = r.alt; s.cnt = r.cnt;
                s.digi = r.digi;
                memcpy(s.via, r.via, sizeof(s.via));
                memcpy(s.comment, r.comment, sizeof(s.comment));
                bool ok = true;
                for (int j = 0; j < r.hN && ok; j++) {
                    ok = f.read((uint8_t*)&s.hLat[j], 4) == 4 && f.read((uint8_t*)&s.hLon[j], 4) == 4 &&
                         f.read((uint8_t*)&s.hOp[j], 4) == 4;
                }
                if (!ok || (r.rawLen && f.read((uint8_t*)s.raw, r.rawLen) != r.rawLen)) break;
                s.raw[r.rawLen] = 0;
                s.hN   = r.hN;
                s.hPos = r.hN % HIST;
            } else if (f.read((uint8_t*)&s, sizeof(s)) != sizeof(s)) {
                break;
            }
            s.raw[sizeof(s.raw) - 1] = 0;
            s.call[sizeof(s.call) - 1] = 0;
            s.via[sizeof(s.via) - 1] = 0;
            s.comment[sizeof(s.comment) - 1] = 0;
            if (!s.call[0] || ageOf(s.op, s.utc) > ST_TTL_S) continue;     // ponad 1 h od ostatniej ramki: nie wraca
            if (s.hN > HIST || s.hPos >= HIST) s.hN = s.hPos = 0;
            st[stN++] = s;
        }
        f.close();
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "MAPA", "stacje z pamieci: %d", stN);
    }

    bool stAlloc() {                    // lista stacji (wczytanie zapisanych w begin())
        if (st) return true;
        st = (Station*)bigAlloc(ST_MAX * sizeof(Station));
        stCap = st ? ST_MAX : 0;
        if (!st) {
            st = (Station*)malloc(ST_MAX_RAM * sizeof(Station));
            stCap = st ? ST_MAX_RAM : 0;
        }
        if (!st) return false;
        memset(st, 0, stCap * sizeof(Station));
        return true;
    }

    void expireStations() {             // 1 h od ostatniej ramki: stacja znika
        if (!st) return;
        bool clk = clockOk();
        uint32_t t = clk ? (uint32_t)now() : 0;
        for (int i = 0; i < stN; ) {
            Station& s = st[i];
            if (clk && !s.utc) s.utc = t - ageOf(s.op, 0);         // ramka sprzed ustawienia zegara: czas z wieku
            if (stAge(s) > ST_TTL_S) {
                int last = stN - 1;
                if (sel == i) sel = -1;
                else if (sel == last) sel = i;
                if (i != last) st[i] = st[last];
                stN--;
                stDirty = true;
                dirty   = true;
            } else {
                i++;
            }
        }
    }

    void setComment(Station& s, const String& text) {      // opis: tylko drukowalne ASCII, do 63 znakow
        String c = text;
        c.trim();
        uint8_t n = 0;
        for (unsigned int k = 0; k < c.length() && n < sizeof(s.comment) - 1; k++) {
            char ch = c[k];
            if (ch >= 0x20 && ch < 0x7F) s.comment[n++] = ch;
        }
        s.comment[n] = 0;
        #ifdef DEV_DIAG
            Serial.printf("#MAPKOM %s | %s\n", s.call, s.comment);
        #endif
    }

    void stationText(const String& call, const String& text) {    // pogoda z ramki bez pozycji: opis stacji z mapy
        if (!stAlloc()) return;
        for (int i = 0; i < stN; i++) {
            if (call == st[i].call) {
                setComment(st[i], text);
                stDirty = true;
                return;
            }
        }
    }

    void addStation(const APRSPacket& p, const String& raw) {
        if (p.latitude == 0.0f && p.longitude == 0.0f) return;
        if (fabsf(p.latitude) > 90.0f || fabsf(p.longitude) > 180.0f || !p.sender.length()) return;
        if (!stAlloc()) return;
        expireStations();
        int i = -1;
        for (int k = 0; k < stN; k++) if (p.sender == st[k].call) i = k;
        if (i < 0) {
            if (stN < stCap) {
                i = stN++;
            } else {                    // pelna lista: najdawniej slyszana wypada
                i = 0;
                for (int k = 1; k < stN; k++) if (stAge(st[k]) > stAge(st[i])) i = k;
                if (sel == i) sel = -1;
            }
            memset(&st[i], 0, sizeof(Station));
            strncpy(st[i].call, p.sender.c_str(), sizeof(st[i].call) - 1);
            st[i].firstOp  = opNow();
            st[i].firstUtc = clockOk() ? (uint32_t)now() : 0;
        } else {                        // slad: poprzednia pozycja, gdy przesuniecie > 30 m
            float dn = (p.latitude - st[i].lat) * 111132.0f;
            float de = (p.longitude - st[i].lon) * 111320.0f * cosf(p.latitude * DEG_TO_RAD);
            if (dn * dn + de * de > 900.0f) {
                st[i].hLat[st[i].hPos] = st[i].lat;
                st[i].hLon[st[i].hPos] = st[i].lon;
                st[i].hOp[st[i].hPos]  = st[i].op;      // 17.11: kiedy stacja tam byla (slad z 15 min)
                st[i].hPos = (st[i].hPos + 1) % HIST;
                if (st[i].hN < HIST) st[i].hN++;
            }
        }
        st[i].lat    = p.latitude;
        st[i].lon    = p.longitude;
        st[i].op     = opNow();
        st[i].utc    = clockOk() ? (uint32_t)now() : 0;
        stDirty      = true;
        st[i].rssi   = (int16_t)p.rssi;
        st[i].course = (int16_t)p.course;
        st[i].speed  = (int16_t)p.speed;
        st[i].snr10  = (int16_t)lroundf(p.snr * 10.0f);         // 17.11: do ekranu P
        st[i].alt    = (int16_t)constrain(p.altitude, -999, 30000);
        if (st[i].cnt < 65535) st[i].cnt++;
        {
            uint8_t n = 0;                                      // ostatnia ramka: tylko drukowalne ASCII
            for (unsigned int k = 0; k < raw.length() && n < sizeof(st[i].raw) - 1; k++) {
                char ch = raw[k];
                if (ch >= 0x20 && ch < 0x7F) st[i].raw[n++] = ch;
            }
            st[i].raw[n] = 0;
        }
        // 14.11 (uzytkownik): opis czytelnie - pogoda (stacje WX), kurs/predkosc, wysokosc, PHG, bez telemetrii i kodow radia
        setComment(st[i], APRS_COMMENT::readable(p.payload, p.symbol, p.type, p.course, p.speed));
        st[i].digi   = false;
        st[i].via[0] = 0;
        int start = 0;
        while (start < (int)p.path.length()) {
            int c = p.path.indexOf(',', start);
            if (c < 0) c = p.path.length();
            String tok = p.path.substring(start, c);
            if (tok.endsWith("*")) {
                st[i].digi = true;
                tok.remove(tok.length() - 1);
                if (!tok.startsWith("WIDE") && !tok.startsWith("TRACE") && !tok.startsWith("RELAY"))
                    strncpy(st[i].via, tok.c_str(), sizeof(st[i].via) - 1);
            }
            start = c + 1;
        }
        dirty = true;
    }

    String agoS(uint32_t s) {
        if (s < 60) return String(s) + " s";
        if (s < 3600) return String(s / 60) + " min";
        return String(s / 3600) + " h";
    }

    String ago(uint32_t ms) {
        uint32_t s = (millis() - ms) / 1000;
        if (s < 60) return String(s) + " s";
        if (s < 3600) return String(s / 60) + " min";
        return String(s / 3600) + " h";
    }

    void distAz(double la1, double lo1, double la2, double lo2, double& d, double& az) {
        const double r = M_PI / 180.0;
        double p1 = la1 * r, p2 = la2 * r, dl = (lo2 - lo1) * r;
        double a = sin((p2 - p1) / 2) * sin((p2 - p1) / 2) + cos(p1) * cos(p2) * sin(dl / 2) * sin(dl / 2);
        d  = 2.0 * 6371000.0 * atan2(sqrt(a), sqrt(1.0 - a));
        az = atan2(sin(dl) * cos(p2), cos(p1) * sin(p2) - sin(p1) * cos(p2) * cos(dl)) / r;
        if (az < 0) az += 360.0;
    }

    String km(double m) {
        if (m < 1000.0) return String((int)lround(m)) + " m";
        if (m < 10000.0) return String(m / 1000.0, 1) + " km";
        return String((int)lround(m / 1000.0)) + " km";
    }

    uint16_t stColor(const Station& s) {
        if (stAge(s) > 1800) return 0xBDF7;                     // > 30 min (albo sprzed restartu bez zegara): szara
        return s.digi ? 0xFFE0 : 0x07E0;                         // przez digi: zolta, bezposrednio: zielona
    }

    // ------------------------------------------------------------------ wlasny slad (14.11)
    //
    // Co 2 s pozycja GPS; nowy punkt, gdy odjechalem >= 10 m. Bufor kolowy 10000 punktow (PSRAM, bez PSRAM 1000).
    // Zostaje, az uzytkownik go wyczysci (K na mapie, z pytaniem) - tez po wylaczeniu (/slad1.bin, /slad2.bin).

    // 17.11 (uzytkownik: KML ma zapisywac tez predkosc): punkt 24 B - wysokosc [m] (INT16_MIN brak), predkosc x10 [km/h]
    // i kurs x10 [st.] (0xFFFF brak), satelity (0 brak), HDOP x10 (255 brak). Stary punkt 16 B = TrkPtV1 (przepisywany).
    struct TrkPt { int32_t la, lo; uint32_t op, utc; int16_t alt; uint16_t spd10, crs; uint8_t sats, hdop10; };
    struct TrkPtV1 { int32_t la, lo; uint32_t op, utc; };    // [1e-6 st.], czas pracy, UTC z GPS
    TrkPt fromV1(const TrkPtV1& o) {
        TrkPt p = {o.la, o.lo, o.op, o.utc, INT16_MIN, 0xFFFF, 0xFFFF, 0, 255};
        return p;
    }
    TrkPt*      trk = nullptr;
    int         trkCap = 0, trkN = 0, trkHead = 0;      // najstarszy = (trkHead - trkN + trkCap) % trkCap
    int         trkUnsaved = 0;                          // ostatnie punkty jeszcze nie dopisane do pliku
    uint32_t    trkMs = 0;
    const char* TRK_FILE = "/slad.bin";

    bool trkAlloc() {
        if (trk) return true;
        trk = (TrkPt*)bigAlloc(10000 * sizeof(TrkPt));
        trkCap = trk ? 10000 : 0;
        if (!trk) {
            trk = (TrkPt*)malloc(1000 * sizeof(TrkPt));
            trkCap = trk ? 1000 : 0;
        }
        return trk != nullptr;
    }

    void trkPush(const TrkPt& p) {
        trk[trkHead] = p;
        trkHead = (trkHead + 1) % trkCap;
        if (trkN < trkCap) trkN++;
    }

    void trackTick() {
        uint32_t nowMs = millis();
        if (nowMs - trkMs < 2000) return;
        trkMs = nowMs;
        if (!gps.location.isValid() || gps.location.age() > 3000) return;
        double la = gps.location.lat(), lo = gps.location.lng();
        if ((la == 0.0 && lo == 0.0) || !(la > -85.0 && la < 85.0)) return;
        if (!trkAlloc()) return;
        int32_t ila = (int32_t)lround(la * 1e6), ilo = (int32_t)lround(lo * 1e6);
        if (trkN) {
            const TrkPt& p = trk[(trkHead + trkCap - 1) % trkCap];
            float dn = (ila - p.la) * 0.111132f, de = (ilo - p.lo) * 0.111320f * cosf((float)la * DEG_TO_RAD);   // [m]
            if (dn * dn + de * de < 100.0f) return;
        }
        TrkPt q = {ila, ilo, opNow(), clockOk() ? (uint32_t)now() : 0, INT16_MIN, 0xFFFF, 0xFFFF, 0, 255};
        if (gps.altitude.isValid()) q.alt = (int16_t)constrain(lround(gps.altitude.meters()), -999L, 30000L);
        if (gps.speed.isValid()) q.spd10 = (uint16_t)constrain(lround(gps.speed.kmph() * 10.0), 0L, 65000L);
        if (gps.course.isValid()) q.crs = (uint16_t)(lround(gps.course.deg() * 10.0) % 3600);
        #ifdef HAS_GPSINFO
            q.sats = (uint8_t)constrain(GPSINFO_Utils::satsUsed(), 0, 250);
        #else
            if (gps.satellites.isValid()) q.sats = (uint8_t)min((int)gps.satellites.value(), 250);
        #endif
        if (gps.hdop.isValid()) q.hdop10 = (uint8_t)constrain(lround(gps.hdop.hdop() * 10.0), 0L, 254L);
        trkPush(q);
        trkUnsaved++;
        if (active) dirty = true;
    }

    // ------------------------------------------------------------------ moje ramki na sladzie (14.11, uzytkownik)
    //
    // Kropka w miejscu, gdzie wyszla moja ramka z pozycja: zielona = uslyszalem jej powtorzenie przez digi (echo),
    // biala = bez echa. Stukniecie: godzina nadania i digi. Zostaja do wyczyszczenia (K); 2000 kropek w PSRAM (bez PSRAM
    // 200); do /ramki.bin dopisywana po minucie (koniec okna echa).

    struct TxPt { int32_t la, lo; uint32_t op, utc; char digi[10]; uint8_t echoes, saved; };
    TxPt*       txp = nullptr;
    int         txCap = 0, txN = 0, txHead = 0;     // najstarsza = (txHead - txN + txCap) % txCap
    int         selTx = -1;                         // wybrana kropka (indeks w buforze)
    const char* TX_FILE = "/ramki.bin";

    bool txAlloc() {
        if (txp) return true;
        txp = (TxPt*)bigAlloc(2000 * sizeof(TxPt));
        txCap = txp ? 2000 : 0;
        if (!txp) {
            txp = (TxPt*)malloc(200 * sizeof(TxPt));
            txCap = txp ? 200 : 0;
        }
        return txp != nullptr;
    }

    void txPush(const TxPt& t) {
        if (selTx == txHead) selTx = -1;
        txp[txHead] = t;
        txHead = (txHead + 1) % txCap;
        if (txN < txCap) txN++;
    }

    void ownTx() {                      // lora_utils: wlasna ramka z pozycja wlasnie wychodzi
        if (!gps.location.isValid() || !txAlloc()) return;
        TxPt t;
        memset(&t, 0, sizeof(t));
        t.la  = (int32_t)lround(gps.location.lat() * 1e6);
        t.lo  = (int32_t)lround(gps.location.lng() * 1e6);
        t.op  = opNow();
        t.utc = clockOk() ? (uint32_t)now() : 0;
        txPush(t);
        dirty = true;
        #ifdef DEV_DIAG
            Serial.printf("#MOJA ramka %d\n", txN);
        #endif
    }

    void ownEcho(const APRSPacket& p) {     // moja ramka wrocila przez digi: ostatnia kropka (do 60 s) zielona
        if (!txp || !txN || p.path.indexOf('*') < 0) return;
        TxPt& t = txp[(txHead - 1 + txCap) % txCap];
        if (ageOf(t.op, t.utc) > 60) return;
        String via, prev;                   // digi: ostatni ZNAK* (albo znak przed WIDEn*), bez WIDE/TRACE/RELAY
        int start = 0;
        while (start < (int)p.path.length()) {
            int c = p.path.indexOf(',', start);
            if (c < 0) c = p.path.length();
            String tok = p.path.substring(start, c);
            bool used = tok.endsWith("*");
            if (used) tok.remove(tok.length() - 1);
            bool alias = tok.startsWith("WIDE") || tok.startsWith("TRACE") || tok.startsWith("RELAY") || tok.startsWith("qA");
            if (used) via = alias ? (prev.length() ? prev : String("WIDE")) : tok;
            if (!alias) prev = tok;
            start = c + 1;
        }
        if (!t.echoes) strncpy(t.digi, via.c_str(), sizeof(t.digi) - 1);
        t.digi[sizeof(t.digi) - 1] = 0;
        if (t.echoes < 255) t.echoes++;
        dirty = true;
        #ifdef DEV_DIAG
            Serial.printf("#ECHO %s x%d\n", t.digi, t.echoes);
        #endif
    }

    // ------------------------------------------------------------------ zapis i start (14.11)
    //
    // Stacje: /stacje.bin (przepisywany, znikaja po 1 h). Moj slad i moje ramki zostaja, az je wyczyszcze (K na mapie):
    // slad w dwoch plikach po 5000 punktow na zmiane (pelny = drugi od nowa, bez przepisywania calosci),
    // ramki w /ramki.bin (dopisywane po minucie - koniec okna echa; ponad 64 KB = przepisanie).

    const int       SEG_N = 5000;
    const char*     SEG_FILE[2] = {"/sladA.bin", "/sladB.bin"};      // 17.11: punkty 24 B (SegHdr ver 2)
    const char*     SEG_V1[2]   = {"/slad1.bin", "/slad2.bin"};      // 15.11-16.11: punkty 16 B - przepisywane raz
    const char*     OLD_TRK_FILE = "/slad.bin";             // poprzednia wersja (1 plik) - wczytany raz i usuniety
    struct SegHdr { char magic[4]; uint16_t ver, size; uint32_t seq; };
    struct TrHdr { char magic[4]; uint16_t ver, size; };
    int             segCur = 0, segCount = 0;               // biezacy plik sladu i liczba punktow w nim
    uint32_t        segSeq = 0;

    bool segStart(int s) {              // nowy plik sladu (drugi zostaje)
        File f = SPIFFS.open(SEG_FILE[s], FILE_WRITE);
        if (!f) return false;
        SegHdr h = {{'T', 'D', 'T', 'S'}, 2, (uint16_t)sizeof(TrkPt), ++segSeq};
        f.write((const uint8_t*)&h, sizeof(h));
        f.close();
        segCur   = s;
        segCount = 0;
        return true;
    }

    void trackSave() {                  // nowe punkty na koniec biezacego pliku; pelny = drugi plik od nowa
        if (!trk || !trkUnsaved) return;
        int k = trkN - (trkUnsaved < trkN ? trkUnsaved : trkN);
        while (k < trkN) {
            if (segCount >= SEG_N || !SPIFFS.exists(SEG_FILE[segCur])) {
                if (!segStart(segCount >= SEG_N ? 1 - segCur : segCur)) return;
            }
            File f = SPIFFS.open(SEG_FILE[segCur], FILE_APPEND);
            if (!f) return;
            while (k < trkN && segCount < SEG_N) {
                f.write((const uint8_t*)&trk[(trkHead - trkN + k + trkCap) % trkCap], sizeof(TrkPt));
                k++;
                segCount++;
            }
            f.close();
        }
        trkUnsaved = 0;
    }

    // dwa pliki sladu od starszego; cur = pliki w biezacym formacie (stad biezacy plik i numeracja)
    int loadSegFiles(const char* const* files, uint16_t ver, size_t rec, bool cur) {
        int n = 0;
        SegHdr h[2];
        bool ok[2] = {false, false};
        for (int s = 0; s < 2; s++) {
            if (!SPIFFS.exists(files[s])) continue;
            File f = SPIFFS.open(files[s], FILE_READ);
            if (f && f.read((uint8_t*)&h[s], sizeof(SegHdr)) == sizeof(SegHdr) && memcmp(h[s].magic, "TDTS", 4) == 0 &&
                h[s].ver == ver && h[s].size == rec) ok[s] = true;
            if (f) f.close();
        }
        int order[2] = {0, 1};
        if (ok[0] && ok[1] && h[1].seq < h[0].seq) {
            order[0] = 1;
            order[1] = 0;
        }
        for (int i = 0; i < 2; i++) {
            int s = order[i];
            if (!ok[s]) continue;
            File f = SPIFFS.open(files[s], FILE_READ);
            if (!f) continue;
            f.seek(sizeof(SegHdr));
            uint8_t b[sizeof(TrkPt)];
            int c = 0;
            while (f.read(b, rec) == rec) {
                TrkPt p;
                if (rec == sizeof(TrkPt)) {
                    memcpy(&p, b, sizeof(p));
                } else {
                    TrkPtV1 o;
                    memcpy(&o, b, sizeof(o));
                    p = fromV1(o);
                }
                trkPush(p);
                c++;
            }
            f.close();
            n += c;
            if (cur) {
                segCur   = s;                   // biezacy = nowszy
                segCount = c;
                if (h[s].seq > segSeq) segSeq = h[s].seq;
            }
        }
        return n;
    }

    int loadTrack() {                   // pliki sladu (+ jednorazowo starsze formaty, usuwane dopiero po zapisie)
        int n = loadSegFiles(SEG_FILE, 2, sizeof(TrkPt), true);
        if (!n && (SPIFFS.exists(SEG_V1[0]) || SPIFFS.exists(SEG_V1[1]))) {
            // 17.11: slad z punktami 16 B - przepisanie do nowych plikow OD RAZU; stare pliki usuwane dopiero, gdy
            // zapis sie udal (lekcja z 15.11: wylaczenie zasilania przed zapisem nie moze zgubic sladu)
            n = loadSegFiles(SEG_V1, 1, sizeof(TrkPtV1), false);
            trkUnsaved = trkN;
            trackSave();
            if (!trkUnsaved) for (int s = 0; s < 2; s++) SPIFFS.remove(SEG_V1[s]);
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "MAPA", "slad przepisany do nowego formatu: %d pkt%s", n,
                       trkUnsaved ? " (NIEUDANY zapis - stare pliki zostaja)" : "");
        }
        // 15.11: stary plik (wersja z 14.11 po poludniu) - przepisanie do nowych plikow OD RAZU, usuniecie dopiero po
        // udanym zapisie (wczesniej usuwany przy starcie, a nowe pliki powstawaly po minucie: wylaczenie zasilania
        // w tej minucie = slad stracony - tak zginelo 29 punktow na TKN-6). Gdy nowe pliki juz sa = migracja byla.
        if (SPIFFS.exists(OLD_TRK_FILE)) {
            if (!n) {
                File f = SPIFFS.open(OLD_TRK_FILE, FILE_READ);
                TrHdr th;
                if (f && f.read((uint8_t*)&th, sizeof(th)) == sizeof(th) && memcmp(th.magic, "TDTR", 4) == 0 && th.size == sizeof(TrkPtV1)) {
                    TrkPtV1 o;
                    while (f.read((uint8_t*)&o, sizeof(o)) == sizeof(o)) {
                        trkPush(fromV1(o));
                        trkUnsaved++;
                        n++;
                    }
                }
                if (f) f.close();
                trackSave();
            }
            if (!trkUnsaved) SPIFFS.remove(OLD_TRK_FILE);
        }
        return n;
    }

    void dotsSave(bool all, bool rewrite) {     // kropki po oknie echa (60 s); all = tez swieze (wylaczenie)
        if (!txp) return;
        if (!rewrite && SPIFFS.exists(TX_FILE)) {
            File g = SPIFFS.open(TX_FILE, FILE_READ);
            if (g && g.size() > 65536) rewrite = true;
            if (g) g.close();
        }
        File f;
        for (int k = 0; k < txN; k++) {
            TxPt& t = txp[(txHead - txN + k + txCap) % txCap];
            if (!rewrite && (t.saved || (!all && ageOf(t.op, t.utc) <= 60))) continue;
            if (!f) {
                bool fresh = rewrite || !SPIFFS.exists(TX_FILE);
                f = SPIFFS.open(TX_FILE, fresh ? FILE_WRITE : FILE_APPEND);
                if (!f) return;
                if (fresh) {
                    TrHdr h = {{'T', 'D', 'T', 'X'}, 1, (uint16_t)sizeof(TxPt)};
                    f.write((const uint8_t*)&h, sizeof(h));
                }
            }
            t.saved = 1;
            f.write((const uint8_t*)&t, sizeof(TxPt));
        }
        if (f) f.close();
    }

    int loadDots() {
        if (!SPIFFS.exists(TX_FILE)) return 0;
        File f = SPIFFS.open(TX_FILE, FILE_READ);
        if (!f) return 0;
        TrHdr h;
        int n = 0;
        if (f.read((uint8_t*)&h, sizeof(h)) == sizeof(h) && memcmp(h.magic, "TDTX", 4) == 0 && h.ver == 1 && h.size == sizeof(TxPt)) {
            TxPt t;
            while (f.read((uint8_t*)&t, sizeof(t)) == sizeof(t)) {
                t.saved = 1;
                t.digi[sizeof(t.digi) - 1] = 0;
                txPush(t);
                n++;
            }
        }
        f.close();
        return n;
    }

    void clearMine() {                  // K na mapie (po potwierdzeniu): moj slad i moje ramki, tez pliki
        trkN = trkHead = trkUnsaved = 0;
        txN = txHead = 0;
        selTx = -1;
        for (int s = 0; s < 2; s++) {
            SPIFFS.remove(SEG_FILE[s]);
            SPIFFS.remove(SEG_V1[s]);
        }
        SPIFFS.remove(OLD_TRK_FILE);
        SPIFFS.remove(TX_FILE);
        segCur = segCount = 0;
        statusMsg = "Moj slad i moje ramki wyczyszczone";
        dirty = true;
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "MAPA", "moje dane wyczyszczone (slad i moje ramki)");
    }

    void heatFlush();

    void saveAll() {                    // wylaczenie z menu, ESP.restart(): wszystko od razu
        #ifdef DEV_DIAG
            Serial.print("#SHUT mapa start\n");
            Serial.flush();
        #endif
        if (st && stDirty) saveStations();
        trackSave();
        dotsSave(true, false);
        opSave();
        heatFlush();                    // 15.11: kratki lisa zbierane w tle przez miernik
        #ifdef DEV_DIAG
            Serial.print("#SHUT mapa koniec\n");
            Serial.flush();
        #endif
    }

    void begin() {                      // setup(): zegar czasu pracy, stacje, slad i kropki z SPIFFS
        opLoad();
        if (stAlloc()) loadStations();
        int tn = trkAlloc() ? loadTrack() : 0;
        int xn = txAlloc() ? loadDots() : 0;
        esp_register_shutdown_handler(saveAll);
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "MAPA", "z pamieci: slad %d pkt, moje ramki %d, czas pracy %u s", tn, xn, (unsigned)opBase);
    }

    uint32_t    trailSaveMs = 0;

    void stationsTick(bool busy) {      // z petli glownej: co 10 s znikanie stacji po 1 h, zapisy (nie w GLOS/WIDMO/POCSAG)
        uint32_t m = millis();
        if (m - stTickMs < 10000) return;
        stTickMs = m;
        if (!stAlloc()) return;
        expireStations();
        if (busy) return;
        if (m - trailSaveMs >= 60000) {               // moj slad i ramki: co minute dopisywane tylko nowe (malo pisania)
            trailSaveMs = m;
            trackSave();
            dotsSave(false, false);
        }
        // 14.11 (uzytkownik, oszczednosc flasha): lista stacji przepisywana najwyzej co 5 min (bylo co minute);
        // wylaczenie z menu i restart zapisuja od razu (saveAll)
        if (stDirty && m - stSaveMs >= 300000) saveStations(true);      // 17.11: w tle
        if (m - opSavedMs >= 300000) opSave();        // czas pracy co 5 min (tez gdy nic sie nie dzieje)
    }

    void drawTxDots() {
        if (!txp || !txN) return;
        const int start = (txHead - txN + txCap) % txCap;
        for (int k = 0; k < txN; k++) {
            int idx = (start + k) % txCap;
            const TxPt& t = txp[idx];
            int x = (int)lroundf(CX + (float)((t.lo * 1e-6 - cLon) * kx)), y = (int)lroundf(CY - (float)((t.la * 1e-6 - cLat) * ky));
            if (x < -4 || x > 323 || y < topH() - 4 || y > MAP_H + 3) continue;
            g().fillCircle(x, y, 3, 0x0000);                        // obwodka (widac na limonkowym sladzie)
            g().fillCircle(x, y, 2, t.echoes ? 0x07E0 : 0xFFFF);    // zielona = echo przez digi, biala = bez echa
            if (idx == selTx) g().drawCircle(x, y, 6, 0xFFFF);
        }
    }

    // 16.11 (uzytkownik: "kolor mojej linii zlewa sie z czerwonym autostrady", "na duzym oddaleniu kreska znika"):
    // zielony jak przycisk "Wyslij" z ekranu glownego (zieleni nie ma w palecie mapy, byl fiolet 0xF81F 1 px),
    // 2 px z bliska, 3 px od 30 m/px, pod spodem czarna obwodka (oddziela od drog).
    uint16_t trkCol = 0xAFE5;                  // 17.11 (uzytkownik wybral ze zrzutow): limonka - jasna, nie myli sie ze stacjami
    #ifdef DEV_DIAG
        int diagKmh = -1, diagCrs = 0, diagDemoN = 0;   // 16.11 #MAPDEMO: pokazowy slad + predkosc/kurs (zrzuty bez GPS)
    #endif
    void drawTrack() {
        if (trkN < 2) return;
        const int start = (trkHead - trkN + trkCap) % trkCap;
        const uint8_t w = mpp < 30.0f ? 2 : 3;
        for (int pass = 0; pass < 2; pass++) {          // 0 obwodka, 1 slad
            float px = 0, py = 0;
            int lx = 0, ly = 0;
            for (int i = 0; i < trkN; i++) {
                const TrkPt& p = trk[(start + i) % trkCap];
                float x = CX + (float)((p.lo * 1e-6 - cLon) * kx), y = CY - (float)((p.la * 1e-6 - cLat) * ky);
                if (i && (int)x == lx && (int)y == ly && i + 1 < trkN) continue;
                if (i) {                                // odcinek > 1 km = przerwa w GPS (budynek, jazda): bez kreski
                    const TrkPt& q = trk[(start + i - 1) % trkCap];
                    float dn = (p.la - q.la) * 0.111132f, de = (p.lo - q.lo) * 0.0711f;     // [m], cos(50 st.) ~ 0,64
                    if (dn * dn + de * de < 1.0e6f) line(px, py, x, y, pass ? trkCol : 0x0000, pass ? w : w + 2);
                }
                px = x; py = y; lx = (int)x; ly = (int)y;
            }
        }
    }

    int trackExportBegin() {                    // 16.11 (uzytkownik): KML przejechanej trasy z panelu WWW
        if (!trk) {                             // tryb WWW: MAP_Utils::begin() nie bylo - slad prosto z plikow
            if (!trkAlloc()) return 0;
            loadTrack();
        }
        return trkN;
    }

    bool trackExportPoint(int i, TrackPoint& o) {   // i od najstarszego (17.11: z predkoscia, kursem, wysokoscia...)
        if (!trk || i < 0 || i >= trkN) return false;
        const TrkPt& p = trk[((trkHead - trkN + trkCap) % trkCap + i) % trkCap];
        o.la = p.la; o.lo = p.lo; o.utc = p.utc;
        o.alt = p.alt; o.spd10 = p.spd10; o.crs = p.crs;
        o.sats = p.sats; o.hdop10 = p.hdop10;
        return true;
    }

    void setTrackColor(uint16_t c) {
        trkCol = c;
        if (active) dirty = true;
    }

    void setDim(bool on) {
        mapDim = on;
        if (active) dirty = true;
    }

    void courseArrow(int cx, int cy, float deg, uint16_t col) {     // 16.11: strzalka kursu (gora = polnoc)
        const float a = deg * DEG_TO_RAD, s = sinf(a), c = cosf(a);
        const int tx = cx + (int)lroundf(7 * s), ty = cy - (int)lroundf(7 * c);   // grot
        const int bx = cx - (int)lroundf(7 * s), by = cy + (int)lroundf(7 * c);   // ogon
        const int hx = cx + (int)lroundf(1 * s), hy = cy - (int)lroundf(1 * c);   // podstawa grotu
        const int px = (int)lroundf(5 * c), py = (int)lroundf(5 * s);            // w poprzek
        g().fillTriangle(tx, ty, hx + px, hy + py, hx - px, hy - py, col);
        g().drawLine(bx, by, hx, hy, col);
        g().drawLine(bx + (int)lroundf(c), by + (int)lroundf(s), hx + (int)lroundf(c), hy + (int)lroundf(s), col);
    }

    String satText() {                          // 17.11: satelity jak na ekranie glownym (+ / - / X = HDOP)
        #ifdef HAS_GPSINFO
            int sv = GPSINFO_Utils::satsUsed();
        #else
            int sv = gps.satellites.isValid() ? (int)gps.satellites.value() : 0;
        #endif
        const double h = gps.hdop.isValid() ? gps.hdop.hdop() : 99.0;
        return String(sv) + (h > 5 ? "X" : (h > 2 ? "-" : "+"));
    }

    // 16.11 (uzytkownik): pasek gorny mapy po prawej - predkosc (cyfry na 2 wiersze, km/h malym w dolnym wierszu),
    // kurs (cyfry na 2 wiersze, stopnie, strzalka), godzina z PL/UTC i pod nia data
    void drawClockSpeed() {
        const String tm = Utils::clockTimeStr(), dt = Utils::createDateString(Utils::toLocal(now()));
        txt(317 - 6 * (int)tm.length(), 2, tm, 0xFFFF);
        txt(317 - 6 * (int)dt.length(), 12, dt, 0xBDF7);
        bool fix = gps.location.isValid() && gps.location.age() < 3000 && gps.speed.isValid();
        int kmh = fix ? (int)lroundf(gps.speed.kmph()) : -1;
        float crs = gps.course.deg();
        #ifdef DEV_DIAG
            if (diagKmh >= 0) {                 // #MAPDEMO: predkosc i kurs do zrzutu bez GPS
                fix = true;
                kmh = diagKmh;
                crs = (float)diagCrs;
            }
        #endif
        String v = kmh < 0 ? String("--") : String(kmh > 999 ? 999 : kmh);
        txt2(125 + 36 - 12 * (int)v.length(), 3, v, 0xFFFF);            // 3 cyfry do x 161
        txt(163, 12, "km/h", 0xBDF7);
        if (fix && kmh > 3) {                                           // kurs tylko w ruchu (na postoju losowy)
            const int deg = ((int)lroundf(crs)) % 360;
            String c = String(deg);
            txt2(193 + 36 - 12 * (int)c.length(), 3, c, 0xFFFF);
            g().drawCircle(232, 4, 2, 0xFFFF);                          // znak stopnia
            courseArrow(244, 11, (float)deg, 0x07FF);
        } else {
            txt2(193, 3, "---", 0x8410);
        }
    }

    // ------------------------------------------------------------------ SONDA na mapie (14.11): SONDA -> M
    //
    // Dekoder (WIDMO, ekran SONDA) podaje kazda pozycje; slad co >= 5 m (20000 punktow w PSRAM; gdy pelny, co drugi
    // punkt - zostaje caly lot), znacznik = balon. Pasek gorny: teksty z WIDMO (typ, numer, wysokosc, odleglosc...).

    struct SdPt { int32_t la, lo, alt; };               // [1e-6 st.], [m]
    SdPt*       sdTrk = nullptr;
    int         sdCap = 0, sdN = 0;
    bool        sonde = false, followSonde = false, sdHave = false;
    double      sdLat = 0, sdLon = 0;
    float       sdAlt = 0;
    String      sdTop1, sdTop2;

    void sondeReset() {
        sdN    = 0;
        sdHave = false;
        if (active) dirty = true;
    }

    void sondePoint(double lat, double lon, float alt) {
        if (!(lat > -85.0 && lat < 85.0 && lon > -180.0 && lon < 180.0) || (lat == 0.0 && lon == 0.0)) return;
        sdLat  = lat;
        sdLon  = lon;
        sdAlt  = alt;
        sdHave = true;
        if (!sdTrk) {
            sdTrk = (SdPt*)bigAlloc(20000 * sizeof(SdPt));
            sdCap = sdTrk ? 20000 : 0;
            if (!sdTrk) {
                sdTrk = (SdPt*)malloc(500 * sizeof(SdPt));
                sdCap = sdTrk ? 500 : 0;
            }
        }
        if (sdTrk) {
            int32_t ila = (int32_t)lround(lat * 1e6), ilo = (int32_t)lround(lon * 1e6);
            bool add = sdN == 0;
            if (!add) {
                const SdPt& p = sdTrk[sdN - 1];
                float dn = (ila - p.la) * 0.111132f, de = (ilo - p.lo) * 0.111320f * cosf((float)lat * DEG_TO_RAD);
                add = dn * dn + de * de >= 25.0f;
            }
            if (add) {
                if (sdN >= sdCap) {
                    for (int k = 0; k < sdN / 2; k++) sdTrk[k] = sdTrk[2 * k];
                    sdN /= 2;
                }
                sdTrk[sdN++] = {ila, ilo, (int32_t)lroundf(alt)};
            }
        }
        if (active && sonde) dirty = true;
    }

    void sondeText(const String& l1, const String& l2) {
        sdTop1 = l1;
        sdTop2 = l2;
    }

    void drawSondeLayer() {
        float px = 0, py = 0;
        int lx = 0, ly = 0;
        for (int i = 0; i < sdN; i++) {
            float x = CX + (float)((sdTrk[i].lo * 1e-6 - cLon) * kx), y = CY - (float)((sdTrk[i].la * 1e-6 - cLat) * ky);
            if (i && (int)x == lx && (int)y == ly && i + 1 < sdN) continue;
            if (i) line(px, py, x, y, 0x07FF, 1);
            px = x; py = y; lx = (int)x; ly = (int)y;
        }
        if (!sdHave) return;
        int x = (int)lroundf(CX + (float)((sdLon - cLon) * kx)), y = (int)lroundf(CY - (float)((sdLat - cLat) * ky));
        g().fillCircle(x, y - 9, 5, 0x07FF);            // balon, linka, ladunek; (x, y) = pozycja sondy
        g().drawCircle(x, y - 9, 5, 0x0000);
        g().drawFastVLine(x, y - 4, 4, 0xFFFF);
        g().fillRect(x - 2, y - 1, 5, 4, 0xFFFF);
    }

    const char* const C8[8] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"};

    // ------------------------------------------------------------------ LIS: heatmapa (14.11, WIDMO -> miernik -> M)
    //
    // Miernik WIDMO co sekunde podaje najmocniejszy odczyt (tylko gdy lis nadaje, czyli ponad blokada) i pozycje GPS -
    // 15.11: przez CALY czas pracy miernika, takze gdy mapa jest zamknieta (kratki zbieraja sie w tle).
    // Kratka ~11 m (0,0001 st. szerokosci x 0,00015 st. dlugosci) pamieta NAJMOCNIEJSZY odczyt (lis nadajacy roznymi
    // mocami: zostaje najwyzszy). 15.11 (uzytkownik: "sygnal w kratkach ma byc staly"): kolor ze STALEJ skali co 10 dB
    // (wczesniej skala od najslabszej do najmocniejszej kratki - kolory starych kratek zmienialy sie z nowymi pomiarami).
    // Kratki zostaja (plik /lis.bin, tez po wylaczeniu i zmianie czestotliwosci), az K je skasuje (z pytaniem).

    struct HeatCell {
        int16_t  y, x;                  // kratka wzgledem pierwszej kratki polowania
        int8_t   r;                     // najmocniejszy odczyt [dBm]
        uint8_t  n;                     // liczba pomiarow (do 255)
    };
    const int       HEAT_CAP_PS = 20000, HEAT_CAP_INT = 1500;  // 120 KB w PSRAM (bez PSRAM 9 KB)
    int             heatCap  = 0;
    const double    HEAT_DLAT = 0.0001, HEAT_DLON = 0.00015;
    const int       HEAT_NB = 9;                // <-110, -110..-101, ..., -50..-41, >=-40 dBm
    const uint16_t  HEAT_COL[HEAT_NB] = {0x781F, 0x001F, 0x041F, 0x07FF, 0x07E0, 0xAFE0, 0xFFE0, 0xFD20, 0xF800};
    HeatCell*       heat     = nullptr; // przydzielane przy pierwszym pomiarze, zostaje do wylaczenia
    int             heatN    = 0;
    int             heatBest = -1;
    int32_t         heatY0   = 0, heatX0 = 0;
    uint32_t        heatHz   = 0;
    bool            heatFull = false;
    bool            fox      = false;   // mapa otwarta z miernika (warstwa lisa)
    float           foxLvl   = -140.0f;
    int             foxSql   = -120;
    // zapis polowania (14.11): /lis.bin = naglowek + kratki dopisywane (nowe albo mocniejsze); po starcie odtwarzane
    struct __attribute__((packed)) HeatFileHdr {
        char     magic[4];
        uint32_t hz;
        int32_t  y0, x0;
    };
    const char*     HEAT_FILE = "/lis.bin";
    bool            heatFileChecked = false;
    int16_t         heatPend[64];
    int             heatPendN = 0;
    uint32_t        heatFlushMs = 0;

    double heatLat(const HeatCell& c) { return (heatY0 + c.y + 0.5) * HEAT_DLAT; }
    double heatLon(const HeatCell& c) { return (heatX0 + c.x + 0.5) * HEAT_DLON; }

    int heatBucket(int r) {                             // 15.11: skala stala - kolor kratki zalezy tylko od jej dBm
        if (r < -110) return 0;
        int b = (r + 120) / 10;                         // -110..-101 = 1 ... -50..-41 = 7, >= -40 = 8
        return b >= HEAT_NB ? HEAT_NB - 1 : b;
    }

    bool heatAlloc() {
        if (heat) return true;
        heat    = (HeatCell*)bigAlloc(HEAT_CAP_PS * sizeof(HeatCell));
        heatCap = heat ? HEAT_CAP_PS : 0;
        if (!heat) {
            heat    = (HeatCell*)malloc(HEAT_CAP_INT * sizeof(HeatCell));
            heatCap = heat ? HEAT_CAP_INT : 0;
        }
        return heat != nullptr;
    }

    void heatFileNew() {                                // plik polowania od nowa: naglowek (czestotliwosc, poczatek siatki)
        heatPendN = 0;
        File f = SPIFFS.open(HEAT_FILE, FILE_WRITE);
        if (!f) return;
        HeatFileHdr h;
        memcpy(h.magic, "LIS1", 4);
        h.hz = heatHz;
        h.y0 = heatY0;
        h.x0 = heatX0;
        f.write((const uint8_t*)&h, sizeof(h));
        f.close();
    }

    void heatFlush() {                                  // dopisanie zmienionych kratek (co 10 s i przy wyjsciu)
        heatFlushMs = millis();
        if (!heatPendN || !heat) return;
        File f = SPIFFS.open(HEAT_FILE, FILE_APPEND);
        if (!f) {
            heatPendN = 0;
            return;
        }
        for (int k = 0; k < heatPendN; k++) f.write((const uint8_t*)&heat[heatPend[k]], sizeof(HeatCell));
        size_t sz = f.size();
        f.close();
        heatPendN = 0;
        if (sz > 120000) {                              // plik urosl: od nowa (naglowek + wszystkie kratki)
            heatFileNew();
            File g2 = SPIFFS.open(HEAT_FILE, FILE_APPEND);
            if (g2) {
                for (int i = 0; i < heatN; i++) g2.write((const uint8_t*)&heat[i], sizeof(HeatCell));
                g2.close();
            }
        }
    }

    void heatMark(int i) {
        if (heatPendN >= (int)(sizeof(heatPend) / sizeof(heatPend[0]))) heatFlush();
        heatPend[heatPendN++] = (int16_t)i;
    }

    void heatLoad() {                                   // raz po starcie: ostatnie polowanie z pliku
        heatFileChecked = true;
        File f = SPIFFS.open(HEAT_FILE, FILE_READ);
        if (!f) return;
        HeatFileHdr h;
        if (f.read((uint8_t*)&h, sizeof(h)) != sizeof(h) || memcmp(h.magic, "LIS1", 4) != 0 || !heatAlloc()) {
            f.close();
            return;
        }
        heatHz   = h.hz;
        heatY0   = h.y0;
        heatX0   = h.x0;
        heatN    = 0;
        heatBest = -1;
        heatFull = false;
        HeatCell c;
        while (f.read((uint8_t*)&c, sizeof(c)) == sizeof(c)) {
            int i = 0;
            while (i < heatN && !(heat[i].y == c.y && heat[i].x == c.x)) i++;
            if (i == heatN) {
                if (heatN >= heatCap) break;
                heat[heatN++] = c;
            } else if (c.r > heat[i].r) {
                heat[i].r = c.r;
            }
            if (heatBest < 0 || heat[i].r > heat[heatBest].r) heatBest = i;
        }
        f.close();
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "MAPA", "polowanie z pliku: %.4f MHz, kratek %d", heatHz / 1e6, heatN);
    }

    void foxReset() {
        heatN     = 0;
        heatBest  = -1;
        heatFull  = false;
        heatPendN = 0;
        SPIFFS.remove(HEAT_FILE);
        dirty = true;
    }

    void foxTick() {                                    // 15.11: miernik bez mapy - zapis co 10 s jak przy mapie
        if (heatPendN && millis() - heatFlushMs > 10000) heatFlush();
    }

    void foxSave() {
        heatFlush();
    }

    int foxCells() {
        if (!heatFileChecked) heatLoad();               // po starcie: liczba z pliku, zanim przyjdzie pomiar
        return heatN;
    }

    void foxLevel(float dbm, int sql) {
        foxLvl = dbm;
        foxSql = sql;
    }

    void foxAdd(double lat, double lon, float dbm) {
        if (!heatFileChecked) heatLoad();
        if (!heatAlloc()) {
            statusMsg = "Brak pamieci na kratki lisa";
            return;
        }
        int32_t yy = (int32_t)floor(lat / HEAT_DLAT), xx = (int32_t)floor(lon / HEAT_DLON);
        if (!heatN) {
            heatY0 = yy;
            heatX0 = xx;
            heatFileNew();                              // plik nowego polowania (poczatek siatki w naglowku)
        }
        int32_t dy = yy - heatY0, dx = xx - heatX0;
        if (dy < -32000 || dy > 32000 || dx < -32000 || dx > 32000) return;     // ponad ~350 km od poczatku
        int r = (int)lroundf(dbm);
        if (r < -128) r = -128;
        if (r > 127) r = 127;
        int i = 0;
        while (i < heatN && !(heat[i].y == dy && heat[i].x == dx)) i++;
        if (i == heatN) {
            if (heatN >= heatCap) {
                if (!heatFull) statusMsg = "Pamiec lisa pelna (" + String(heatCap) + " kratek): nowe miejsca pominiete";
                heatFull = true;
                return;
            }
            heat[i].y = (int16_t)dy;
            heat[i].x = (int16_t)dx;
            heat[i].r = (int8_t)r;
            heat[i].n = 0;
            heatN++;
            heatMark(i);
        }
        if (r > heat[i].r) {
            heat[i].r = (int8_t)r;
            heatMark(i);
        }
        if (heat[i].n < 255) heat[i].n++;
        if (heatBest < 0 || heat[i].r > heat[heatBest].r) heatBest = i;
        dirty = true;
        #ifdef DEV_DIAG
            Serial.printf("#FOX %.6f %.6f %d dBm, kratek %d, max %d\n", lat, lon, r, heatN, heat[heatBest].r);
        #endif
    }

    void drawHeat() {
        if (!heat || !heatN) return;
        int w = (int)ceilf((float)(HEAT_DLON * kx)), h = (int)ceilf((float)(HEAT_DLAT * ky));
        if (w < 3) w = 3;                               // oddalona mapa: kratka jako kropka 3x3
        if (h < 3) h = 3;
        for (int b = 0; b < HEAT_NB; b++)               // od slabych do mocnych: mocne na wierzchu
            for (int i = 0; i < heatN; i++) {
                const HeatCell& c = heat[i];
                if (heatBucket(c.r) != b) continue;
                int x = (int)lroundf(CX + (float)((heatLon(c) - cLon) * kx)) - w / 2;
                int y = (int)lroundf(CY - (float)((heatLat(c) - cLat) * ky)) - h / 2;
                if (x + w < 0 || x > 319 || y + h < topH() || y > MAP_H - 1) continue;
                g().fillRect(x, y, w, h, HEAT_COL[b]);
            }
        if (heatBest >= 0) {                            // najmocniejsze miejsce: bialy romb z czerwonym srodkiem
            const HeatCell& c = heat[heatBest];
            int x = (int)lroundf(CX + (float)((heatLon(c) - cLon) * kx)), y = (int)lroundf(CY - (float)((heatLat(c) - cLat) * ky));
            for (int k = 0; k <= 6; k++) {
                g().drawFastHLine(x - (6 - k), y - k, 2 * (6 - k) + 1, 0xFFFF);
                g().drawFastHLine(x - (6 - k), y + k, 2 * (6 - k) + 1, 0xFFFF);
            }
            for (int k = 0; k <= 4; k++) {
                g().drawFastHLine(x - (4 - k), y - k, 2 * (4 - k) + 1, 0xF800);
                g().drawFastHLine(x - (4 - k), y + k, 2 * (4 - k) + 1, 0xF800);
            }
        }
    }

    // ------------------------------------------------------------------ rysowanie

    void drawScale() {                                          // podzialka 1-2-5 x 10^n, ok. 60-120 px
        float m = 80.0f * mpp, p10 = powf(10.0f, floorf(log10f(m))), n = m / p10;
        float nice = (n < 1.5f ? 1.0f : (n < 3.5f ? 2.0f : (n < 7.5f ? 5.0f : 10.0f))) * p10;
        int px = (int)lroundf(nice / mpp);
        const int x0 = 6, y0 = MAP_H - 8;
        g().drawFastHLine(x0, y0, px, fgC());
        g().drawFastVLine(x0, y0 - 3, 4, fgC());
        g().drawFastVLine(x0 + px, y0 - 3, 4, fgC());
        txt(x0 + px + 4, y0 - 4, nice >= 1000.0f ? String((int)(nice / 1000.0f)) + " km" : String((int)nice) + " m", fgC());
    }

    void drawBottom() {
        g().fillRect(0, MAP_H, 320, 240 - MAP_H, 0x39E7);
        if (sonde) {
            String a = statusMsg.length() ? statusMsg : String("Z-/X+ zoom  kulka/WASD przesun  C ja  ENTER sonda");
            txt(2, MAP_H + 2, a.substring(0, 53), 0xFFFF);
            String b = "Q wroc do SONDY  slad sondy " + String(sdN) + " pkt" +
                       (followSonde ? "  sledze sonde" : (follow ? "  sledze mnie" : ""));
            txt(2, MAP_H + 13, b.substring(0, 53), 0xFFFF);
            return;
        }
        if (fox) {
            String a = statusMsg.length() ? statusMsg : String("Z-/X+ zoom kulka/WASD przesun C ja K kasuj Q miernik");
            txt(2, MAP_H + 2, a.substring(0, 53), 0xFFFF);
            // 15.11: legenda stalej skali (co 10 dB)
            txt(2, MAP_H + 13, "<-110", 0xFFFF);
            const int x = 2 + 5 * 6 + 3;
            for (int b = 0; b < HEAT_NB; b++) g().fillRect(x + b * 11, MAP_H + 13, 11, 8, HEAT_COL[b]);
            txt(x + HEAT_NB * 11 + 3, MAP_H + 13, ">-40 dBm, co 10 dB, romb=max", 0xFFFF);
            return;
        }
        String a = statusMsg.length() ? statusMsg : String("Z/X zoom WASD przesun C ja N/B stacje I info") +
                                                    (follow ? " sledze" : "");
        txt(2, MAP_H + 2, a.substring(0, 53), 0xFFFF);
        String b = "ENT opis P szczeg. H/J kontr. T dzien K czysc Q";
        txt(2, MAP_H + 13, b.substring(0, 53), 0xFFFF);
    }

    void draw() {
        lastDrawMs = millis();
        dirty = false;
        if (statusMsg != statusShown) {
            statusShown = statusMsg;
            statusMs    = lastDrawMs;
        }
        double myLat = 0, myLon = 0;
        const bool me = ownPos(myLat, myLon);
        if (sonde && followSonde && sdHave) {
            cLat = sdLat;
            cLon = sdLon;
        } else if (follow && me) {
            cLat = myLat;
            cLon = myLon;
        }
        setScale();
        TFTCANVAS_Utils::clear();
        if (mapDay) g().fillRect(0, 0, 320, MAP_H, DAY_BG);      // 17.11: tryb dzienny - jasne tlo
        plN = 0;
        rc[0] = {(int16_t)(320 - 18 * 6 - 2), (int16_t)(MAP_H - 12), 319, (int16_t)(MAP_H - 1)}; // napisy omijaja (c) OSM
        rc[1] = {0, (int16_t)(MAP_H - 14), 150, (int16_t)(MAP_H - 1)};                // i podzialke
        rcN = 2;
        openMap();
        if (mapState == 1) {
            drawMapData();
        } else {
            txt(10, 100, mapErr, 0xFD20);
            txt(10, 112, "Stacje i Twoja pozycja sa pokazywane bez mapy.", 0xBDF7);
            for (int r = 1; r <= 3; r++) g().drawCircle(CX, CY, r * 30, 0x2104);      // pierscienie zamiast mapy
        }
        if (fox) drawHeat();
        drawTrack();
        drawTxDots();
        if (sonde) drawSondeLayer();
        // stacje: miejsca na znaki zajmowane przed nazwami miejscowosci
        static int sx[ST_MAX], sy[ST_MAX];             // static: 100 stacji nie na stosie petli
        static bool slab[ST_MAX];
        expireStations();
        for (int i = 0; i < stN; i++) {
            sx[i] = (int)lroundf(CX + (float)((st[i].lon - cLon) * kx));
            sy[i] = (int)lroundf(CY - (float)((st[i].lat - cLat) * ky));
            int w = strlen(st[i].call) * 6;
            slab[i] = takeRect(sx[i] + 5, sy[i] - 4, sx[i] + 5 + w, sy[i] + 4);
        }
        for (int k = 0; k < 4; k++)                     // miejscowosci: najpierw wieksze
            for (int i = 0; i < plN; i++) {
                const Place& q = pl[i];
                if (q.cls != k) continue;
                uint16_t col = dimC(mapDay ? PCOL_D[k] : PCOL_N[k]);
                if (k <= 1) g().fillCircle(q.x, q.y, 2, col);
                else g().fillRect(q.x - 1, q.y - 1, k == 2 ? 3 : 2, k == 2 ? 3 : 2, col);
                char nm[26];
                uint8_t n = q.len < 25 ? q.len : 25;
                for (uint8_t j = 0; j < n; j++) nm[j] = (char)q.name[j];
                nm[n] = 0;
                int w = n * 6;
                if (takeRect(q.x + 4, q.y - 4, q.x + 4 + w, q.y + 4)) txt(q.x + 4, q.y - 4, nm, col);
                else if (takeRect(q.x - 4 - w, q.y - 4, q.x - 4, q.y + 4)) txt(q.x - 4 - w, q.y - 4, nm, col);
            }
        for (int i = 0; i < stN; i++) {                 // slady i stacje na wierzchu
            const Station& s = st[i];
            uint16_t col = stColor(s);
            float px = sx[i], py = sy[i];
            const uint16_t tc = scaleC(col, 70);         // 17.11 (uzytkownik): slady stacji ruchomych z ostatnich 15 min
            for (int h = 0; h < s.hN; h++) {
                int k = (s.hPos + HIST - 1 - h) % HIST;
                if (!s.hOp[k] || ageOf(s.hOp[k], 0) > 900) break;
                float x = CX + (float)((s.hLon[k] - cLon) * kx), y = CY - (float)((s.hLat[k] - cLat) * ky);
                line(px, py, x, y, tc, 2);
                px = x; py = y;
            }
            if (sx[i] < -10 || sx[i] > 330 || sy[i] < 12 || sy[i] > MAP_H + 10) continue;
            g().fillCircle(sx[i], sy[i], 4, 0x0000);    // 16.11 (uzytkownik: "stacje mocniej niz mapa"): obwodka
            g().fillCircle(sx[i], sy[i], 3, col);
            if (i == sel) g().drawCircle(sx[i], sy[i], 6, fgC());
            if (slab[i]) txtHalo(sx[i] + 5, sy[i] - 4, s.call, col);
        }
        if (me) {                                       // moja pozycja: krzyz w kole, kreska kursu w ruchu
            int x = (int)lroundf(CX + (float)((myLon - cLon) * kx)), y = (int)lroundf(CY - (float)((myLat - cLat) * ky));
            g().drawCircle(x, y, 5, fgC());
            g().drawFastHLine(x - 8, y, 17, fgC());
            g().drawFastVLine(x, y - 8, 17, fgC());
            if (gps.speed.isValid() && gps.speed.kmph() > 3.0) {
                float a = gps.course.deg() * DEG_TO_RAD;
                g().drawLine(x, y, x + (int)(16 * sinf(a)), y - (int)(16 * cosf(a)), 0x07FF);
            }
        }
        drawScale();
        if (mapState == 1) txt(320 - 18 * 6, MAP_H - 10, "(c) OpenStreetMap", 0x6B4D);
        // pasek gorny: wybrana stacja (odleglosc, kierunek, RSSI, opis) albo stan mapy
        g().fillRect(0, 0, 320, topH(), askClear ? 0xA000 : 0x0410);
        if (askClear) {                                 // 14.11: K - pytanie
            txt(3, 2, fox ? "SKASOWAC KRATKI LISA (NOWE POLOWANIE)?" : "CZYSCIC MOJ SLAD I MOJE RAMKI?", 0xFFFF);
            txt(3, 12, "ENTER = tak      Backspace = nie", 0xFFE0);
        } else if (sel >= 0 && sel < stN) {
            const Station& s = st[sel];
            // 2 wiersze: znak, odleglosc, kierunek, RSSI, wiek / bezposrednio albo digi + opis stacji
            String l1 = String(s.call);
            if (me) {
                double d, az;
                distAz(myLat, myLon, s.lat, s.lon, d, az);
                l1 += " " + km(d) + " az " + String((int)lround(az)) + " " + C8[((int)lround(az / 45.0)) % 8];
            } else {
                l1 += " (bez GPS)";
            }
            l1 += " RSSI " + String(s.rssi) + " " + agoS(stAge(s));
            String l2 = s.digi ? "digi " + String(s.via[0] ? s.via : "WIDE") + ": " : String("bezp.: ");
            l2 += s.comment[0] ? String(s.comment) : String("(brak opisu)");
            txt(3, 2, l1.substring(0, 52), 0xFFFF);
            txt(3, 12, l2.substring(0, 52), 0xFFE0);
        } else if (selTx >= 0 && txp) {                // 14.11: moja ramka: kiedy wyszla i czy wrocila przez digi
            const TxPt& t = txp[selTx];
            uint32_t age = ageOf(t.op, t.utc);
            String l1 = "MOJA RAMKA";
            if (t.utc) {
                char b[16];
                const time_t lt = Utils::toLocal((time_t)t.utc);
                snprintf(b, sizeof(b), " %02d:%02d:%02d %s", hour(lt), minute(lt), second(lt), Utils::tzName());
                l1 += b;
            }
            l1 += " (" + agoS(age) + " temu)";
            String l2 = "bez echa przez digi";
            if (t.echoes) {
                l2 = "echo przez digi ";
                l2 += t.digi[0] ? t.digi : "WIDE";
                if (t.echoes > 1) l2 += " (x" + String(t.echoes) + ")";
            }
            txt(3, 2, l1.substring(0, 52), 0xFFFF);
            txt(3, 12, l2.substring(0, 52), t.echoes ? 0x07E0 : 0xBDF7);
        } else if (sonde) {
            txt(3, 2, (sdTop1.length() ? sdTop1 : String("SONDA: czekam na pozycje")).substring(0, 52), 0xFFFF);
            txt(3, 12, sdTop2.substring(0, 52), 0xFFE0);
        } else if (fox) {
            String l1 = "LIS " + String(heatHz / 1000000.0, 4) + " MHz  teraz " + String((int)lroundf(foxLvl)) +
                        " dBm  SQL " + String(foxSql);
            String l2;
            if (!me) {
                l2 = "brak GPS: pomiary nie sa zapisywane";
            } else if (heatBest < 0) {
                l2 = "kratek 0: czekam na sygnal lisa (ponad SQL)";
            } else {
                const HeatCell& c = heat[heatBest];
                double d, az;
                distAz(myLat, myLon, heatLat(c), heatLon(c), d, az);
                l2 = "max " + String(c.r) + " dBm " + km(d) + " az " + String((int)lround(az)) + " " +
                     C8[((int)lround(az / 45.0)) % 8] + "  kratek " + String(heatN);
            }
            txt(3, 2, l1.substring(0, 52), 0xFFFF);
            txt(3, 12, l2.substring(0, 52), 0xFFE0);
        } else {
            txt(3, 2, "stacje: " + String(stN) + " sat: " + satText(), 0xFFFF);   // 17.11: bez MAPA, satelity
            txt(3, 12, me ? "Ty: " + String(myLat, 4) + " " + String(myLon, 4) : String("brak wlasnego GPS"), 0xBDF7);
            drawClockSpeed();
        }
        drawBottom();
        TFTCANVAS_Utils::push();
        #ifdef DEV_DIAG
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "MAPA", "rysowanie %u ms, %.0f m/px, poziom %d, stacji %d",
                       (unsigned)(millis() - lastDrawMs), mpp, mpp <= 128.0f ? 1 : 0, stN);
        #endif
    }

    // ------------------------------------------------------------------ klawisze

    void pan(int dx, int dy) {
        follow      = false;
        followSonde = false;
        setScale();
        cLon += dx * 80.0 / kx;
        cLat -= dy * 54.0 / ky;
        if (cLat > 85.0) cLat = 85.0;
        if (cLat < -85.0) cLat = -85.0;
    }

    void selectNext(int dir) {
        if (!stN) {
            statusMsg = "Brak odebranych stacji z pozycja";
            return;
        }
        int order[ST_MAX];                              // od najswiezszej
        for (int i = 0; i < stN; i++) order[i] = i;
        for (int a = 0; a < stN; a++)
            for (int b = a + 1; b < stN; b++)
                if (stAge(st[order[b]]) < stAge(st[order[a]])) {
                    int t = order[a];
                    order[a] = order[b];
                    order[b] = t;
                }
        int pos = -1;
        for (int i = 0; i < stN; i++) if (order[i] == sel) pos = i;
        pos = pos < 0 ? (dir > 0 ? 0 : stN - 1) : (pos + dir + stN) % stN;
        sel    = order[pos];
        selTx  = -1;
        follow = false;
        followSonde = false;
        cLat   = st[sel].lat;
        cLon   = st[sel].lon;
    }

    bool modal() { return infoOn || askClear || detailOn; }

    // 17.11 (uzytkownik: "szerszy zakres informacji na szczegolowym ekranie razem ze sciezka i wszystkimi mozliwymi
    // informacjami ... pod klawiszem p"): pelny ekran wybranej stacji z jej ostatniej ramki (zapisanej w calosci).
    void wrapTo(const String& text, int width, String out[], int& n, int maxN) {
        int i = 0, len = text.length();
        String line;
        while (i < len && n < maxN) {
            int sp = text.indexOf(' ', i);
            if (sp < 0) sp = len;
            String w = text.substring(i, sp);
            i = sp + 1;
            if (!w.length()) continue;
            if (line.length() && (int)(line.length() + 1 + w.length()) > width) {
                out[n++] = line;
                line = "";
                if (n >= maxN) return;
            }
            while ((int)w.length() > width) {           // dlugie bez spacji (sciezka, ramka): ciecie co szerokosc
                if (line.length()) {
                    out[n++] = line;
                    line = "";
                    if (n >= maxN) return;
                }
                out[n++] = w.substring(0, width);
                w = w.substring(width);
                if (n >= maxN) return;
            }
            if (line.length()) line += ' ';
            line += w;
        }
        if (line.length() && n < maxN) out[n++] = line;
    }

    String clockOf(uint32_t utc) {              // godzina zdarzenia (PL / UTC wg Konfiguracja > Czas)
        if (!utc) return "";
        const time_t lt = Utils::toLocal((time_t)utc);
        char b[12];
        snprintf(b, sizeof(b), "%02d:%02d:%02d", hour(lt), minute(lt), second(lt));
        return String(b) + " " + Utils::tzName();
    }

    void drawStationDetail() {
        if (sel < 0 || sel >= stN) {
            detailOn = false;
            return;
        }
        const Station& s = st[sel];
        const bool have = s.raw[0] != 0;
        APRSPacket q;
        if (have) q = APRSPacketLib::processReceivedPacket(String(s.raw), s.rssi, s.snr10 / 10.0f, 0);
        g().fillRect(0, 0, 320, 240, 0x0000);
        g().fillRect(0, 0, 320, 22, 0x0410);
        txt(3, 2, String(s.call) + (have ? "   symbol " + q.overlay + q.symbol : String("")), 0xFFFF);
        const uint32_t age = stAge(s);
        txt(3, 12, "ostatnia ramka " + (s.utc ? clockOf(s.utc) + ", " : String("")) + agoS(age) + " temu", 0xBDF7);
        String R[24];
        int n = 0;
        R[n++] = "Pozycja " + String(s.lat, 5) + " " + String(s.lon, 5) + "  QTH " +
                 String(Utils::getMaidenheadLocator(s.lat, s.lon, 6));
        double mla, mlo;
        if (ownPos(mla, mlo)) {
            double d, az;
            distAz(mla, mlo, s.lat, s.lon, d, az);
            R[n++] = "Odleglosc " + km(d) + ", azymut " + String((int)lround(az)) + " " + C8[((int)lround(az / 45.0)) % 8];
        } else {
            R[n++] = "Odleglosc: brak wlasnej pozycji GPS";
        }
        String m = s.alt ? "Wysokosc " + String(s.alt) + " m   " : String("");
        if (s.speed > 0) m += "jedzie " + String(s.speed) + " km/h, kurs " + String(s.course) + " " +
                             C8[((int)lround(s.course / 45.0)) % 8];
        else m += "stoi (bez predkosci w ramce)";
        R[n++] = m;
        R[n++] = s.digi ? "Odbior przez digi " + String(s.via[0] ? s.via : "(WIDE - digi nie wpisal znaku)")
                        : String("Odbior bezposrednio");
        if (have) wrapTo("Sciezka: " + q.tocall + (q.path.length() ? "," + q.path : String("")), 52, R, n, 24);
        R[n++] = "RSSI " + String(s.rssi) + " dBm  SNR " + String(s.snr10 / 10.0f, 1) + " dB  ramek z pozycja: " + String(s.cnt);
        R[n++] = "Pierwsza ramka " + (s.firstUtc ? clockOf(s.firstUtc) + ", " : String("")) +
                 agoS(ageOf(s.firstOp, s.firstUtc)) + " temu";
        int tr = 0;
        for (int h = 0; h < s.hN; h++) {
            int k = (s.hPos + HIST - 1 - h) % HIST;
            if (!s.hOp[k] || ageOf(s.hOp[k], 0) > 900) break;
            tr++;
        }
        R[n++] = "Slad: " + String(s.hN) + " poprz. pozycji, z ostatnich 15 min: " + String(tr);
        if (have && q.miceType.length()) R[n++] = "Mic-E: " + q.miceType;
        const String c = have ? APRS_COMMENT::readable(q.payload, q.symbol, q.type, q.course, q.speed, false) : String(s.comment);
        if (c.length()) wrapTo("Opis: " + c, 52, R, n, 24);
        if (have) wrapTo("Ramka: " + String(s.raw), 52, R, n, 24);
        else R[n++] = "(pelna ramka bedzie po nastepnym odbiorze tej stacji)";
        for (int r = 0; r < n && r < 20; r++) txt(3, 25 + r * 10, R[r], r < 4 ? 0xFFFF : 0xDEFB);
        g().fillRect(0, 228, 320, 12, 0x39E7);
        txt(2, 230, "dowolny klawisz / stukniecie = powrot do mapy", 0xFFFF);
        TFTCANVAS_Utils::push();
    }

    void processKey(char key) {
        uint8_t k = (uint8_t)key;
        menuTime = millis();
        if (infoOn) {                                   // INFO: dowolny klawisz zamyka
            infoOn = false;
            dirty  = true;
            return;
        }
        if (detailOn) {                                 // 17.11: ekran P - dowolny klawisz = mapa
            detailOn = false;
            dirty    = true;
            return;
        }
        if (askClear) {                                 // ENTER = tak, cokolwiek innego = nie
            askClear = false;
            if (k == 13 && fox) {                       // mapa lisa: kratki polowania
                foxReset();
                statusMsg = "Kratki lisa skasowane - nowe polowanie";
            } else if (k == 13) {
                clearMine();                            // zwykla mapa: moj slad i moje ramki
            } else {
                statusMsg = "Nie czyszcze";
            }
            dirty = true;
            return;
        }
        if (k != 13) statusMsg = "";
        switch (k) {
            case 'i': case 'I': case '?':               // 14.11: INFO - objasnienia mapy
                infoOn = true;
                INFO_Screen::show(INFO_Screen::INFO_MAP);
                return;
            case 'k': case 'K':                         // 14.11: czysc moje dane (z pytaniem)
                askClear = true;
                selTx = -1;
                sel   = -1;
                break;
            case 'z': case 'Z':                         // Z = oddal (minus), X = przybliz (plus) - uzytkownik 14.11
                if (mpp < 4000.0f) mpp = min(mpp * 2.0f, 4096.0f);     // po zoomie palcami skala bywa dowolna
                break;
            case 'x': case 'X':                         // 14.11: o 2 kroki blizej niz bylo (do 0,5 m/px)
                if (mpp > 0.6f) mpp = max(mpp / 2.0f, 0.5f);
                break;
            case 181: case 'w': case 'W': pan(0, -1); break;     // kulka/WASD: kierunek patrzenia (uzytkownik 14.11: "wsad ok")
            case 182: case 's': case 'S': pan(0, 1); break;
            case 180: case 'a': case 'A': pan(-1, 0); break;
            case 183: case 'd': case 'D': pan(1, 0); break;
            case 'c': case 'C': {
                double la, lo;
                followSonde = false;
                if (ownPos(la, lo)) {
                    follow = true;
                    statusMsg = "Srodek na mojej pozycji (sledzenie)";
                } else {
                    statusMsg = "Brak wlasnej pozycji GPS";
                }
                break;
            }
            case 'n': case 'N': selectNext(1); break;
            case 'b': case 'B': selectNext(-1); break;
            case 'p': case 'P':                         // 17.11: wszystko o wybranej stacji
                if (sel < 0 || sel >= stN) {
                    statusMsg = "Najpierw wybierz stacje (ENTER, N/B, stukniecie)";
                    break;
                }
                detailOn = true;
                drawStationDetail();
                return;
            case 'h': case 'H':                         // 17.11: kontrast samej mapy co 5 % (H slabiej, J mocniej)
            case 'j': case 'J': {
                int& lv = mapDay ? mapLevelD : mapLevel;
                int v = lv + ((k == 'j' || k == 'J') ? 5 : -5);
                v = v < 20 ? 20 : (v > 200 ? 200 : v);
                if (v != lv) {
                    lv = v;
                    mapLevelSave();
                }
                statusMsg = String(mapDay ? "Dzien: " : "Noc: ") + "kontrast mapy " + String(lv) + " %  (H slabiej, J mocniej)";
                break;
            }
            case 't': case 'T':                         // 17.11: tryb dzienny / nocny (zapamietany)
                mapDay = !mapDay;
                mapLevelSave();
                statusMsg = mapDay ? "Tryb DZIENNY (jasne tlo)   T = nocny" : "Tryb NOCNY (ciemne tlo)   T = dzienny";
                break;
            case 13:                                    // ENTER: schowaj opis / wybierz stacje najblizej srodka
                if (sonde && sel < 0) {                 // mapa sondy: srodek na sondzie (sledzenie)
                    if (sdHave) {
                        followSonde = true;
                        follow = false;
                        statusMsg = "Srodek na sondzie (sledzenie)";
                    } else {
                        statusMsg = "Brak pozycji sondy";
                    }
                } else if (sel >= 0) {
                    sel = -1;
                } else {
                    int best = -1;
                    float bd = 40.0f * 40.0f;
                    setScale();
                    for (int i = 0; i < stN; i++) {
                        float x = (float)((st[i].lon - cLon) * kx), y = (float)((st[i].lat - cLat) * ky);
                        if (x * x + y * y < bd) {
                            bd = x * x + y * y;
                            best = i;
                        }
                    }
                    if (best >= 0) sel = best;
                    else statusMsg = "Brak stacji przy srodku (N/B: kolejne stacje)";
                }
                break;
            case 8: case 27: case 'q': case 'Q': exit(); return;
            default: return;
        }
        dirty = true;
    }

    // ------------------------------------------------------------------ dotyk (14.11): stacja, przesuwanie

    int16_t     tDownX = 0, tDownY = 0, tLastX = 0, tLastY = 0;
    bool        tDrag  = false;

    // ------------------------------------------------------------------ zoom dwoma palcami (14.11, uzytkownik)
    //
    // "Jak na mapach w telefonie": rozciaganie = przyblizenie, sciskanie = oddalenie. W trakcie ruchu palcow obraz mapy
    // skalowany z kopii (szybko, ~25 klatek/s), po puszczeniu mapa rysowana od nowa w tej skali tak, ze miejsce spod
    // palcow zostaje pod palcami. Klawisze Z/X bez zmian (x2 / :2). Skala 2...4096 m/px.

    uint16_t*   pzSnap = nullptr;       // kopia ekranu z chwili polozenia drugiego palca (PSRAM)
    bool        pzOn = false;           // trwa zoom
    bool        pzGesture = false;      // ten dotyk byl zoomem: bez przesuwania i stukniecia do puszczenia palcow
    float       pzD0 = 1, pzS = 1;
    int16_t     pzMx0 = CX, pzMy0 = CY, pzMx = CX, pzMy = CY;
    uint32_t    pzDrawMs = 0;

    void pinchPreview() {
        uint16_t* fb = TFTCANVAS_Utils::frame();
        if (!fb || !pzSnap) return;
        const int y0 = topH(), y1 = MAP_H;
        float inv = 1.0f / pzS;
        int32_t step = (int32_t)(inv * 65536.0f);
        for (int y = y0; y < y1; y++) {             // punkt ekranu -> punkt kopii (m0 + (p - m) / s), najblizszy piksel
            uint16_t* row = fb + y * 320;
            int sy = (int)lroundf(pzMy0 + (y - pzMy) * inv);
            if (sy < y0 || sy >= y1) {
                memset(row, 0, 320 * sizeof(uint16_t));
                continue;
            }
            const uint16_t* srow = pzSnap + sy * 320;
            int32_t sx = (int32_t)((pzMx0 - pzMx * inv) * 65536.0f);
            for (int x = 0; x < 320; x++, sx += step) {
                int ix = sx >> 16;
                row[x] = (ix >= 0 && ix < 320) ? srow[ix] : 0;
            }
        }
        g().fillRect(0, 0, 320, topH(), 0x0410);
        float nm = mpp / pzS;
        txt(3, 2, "ZOOM " + String(pzS, 2) + "x", 0xFFFF);
        txt(3, 12, (nm >= 10 ? String((int)lroundf(nm)) : String(nm, 1)) + " m/px po puszczeniu palcow", 0xFFE0);
        TFTCANVAS_Utils::pushRegion(0, 0, 320, MAP_H);
        pzDrawMs = millis();
    }

    void pinch(uint8_t ev, int16_t x1, int16_t y1, int16_t x2, int16_t y2) {     // 0 drugi palec, 1 ruch, 2 koniec
        if (!active) return;
        menuTime = millis();
        if (ev == 2) {
            if (!pzOn) return;
            pzOn = false;
            setScale();                             // miejsce spod palcow na poczatku -> tam, gdzie sa palce na koncu
            double gLat = cLat - (pzMy0 - CY) / ky, gLon = cLon + (pzMx0 - CX) / kx;
            bool still = abs(pzMx0 - CX) < 24 && abs(pzMy0 - CY) < 24 && abs(pzMx - pzMx0) < 24 && abs(pzMy - pzMy0) < 24;
            mpp = constrain(mpp / pzS, 0.5f, 4096.0f);
            if (!(still && follow)) {               // zoom przy srodku bez przesuwania: sledzenie zostaje
                float ky2 = 111132.0f / mpp;
                cLat = gLat + (pzMy - CY) / ky2;
                float kx2 = 111320.0f * cosf((float)cLat * DEG_TO_RAD) / mpp;
                cLon = gLon - (pzMx - CX) / kx2;
                follow = false;
                followSonde = false;
            }
            dirty = true;
            #ifdef DEV_DIAG
                Serial.printf("#PINCH koniec %.2fx -> %.1f m/px\n", pzS, mpp);
            #endif
            return;
        }
        pzGesture = true;
        tDrag     = false;
        float d = sqrtf((float)(x2 - x1) * (x2 - x1) + (float)(y2 - y1) * (y2 - y1));
        int16_t mx = (x1 + x2) / 2, my = (y1 + y2) / 2;
        if (!pzOn) {                                // poczatek (albo palce byly za blisko siebie)
            if (d < 20.0f) return;
            if (!pzSnap) pzSnap = (uint16_t*)bigAlloc(320 * 240 * sizeof(uint16_t));
            uint16_t* fb = TFTCANVAS_Utils::frame();
            if (!pzSnap || !fb) return;
            memcpy(pzSnap, fb, 320 * 240 * sizeof(uint16_t));
            pzOn  = true;
            pzD0  = d;
            pzS   = 1.0f;
            pzMx0 = pzMx = mx;
            pzMy0 = pzMy = my;
            return;
        }
        pzS  = constrain(d / pzD0, mpp / 4096.0f, mpp / 0.5f);
        pzMx = mx;
        pzMy = my;
        if (millis() - pzDrawMs >= 40) pinchPreview();
    }

    void touchEvent(uint8_t ev, uint16_t x, uint16_t y, uint32_t durMs) {
        if (!active) return;
        menuTime = millis();
        // 14.11: dotyk CA2RXU ma odwrocona os Y wzgledem obrazu (przyciski Send/Menu/Exit rysowane na y 210-238
        // maja w tabeli dotyku y 0-28) - mapa liczy w ukladzie ekranu
        y = (uint16_t)(y >= 240 ? 0 : 240 - y);
        if (y > 239) y = 239;
        if (infoOn || askClear || detailOn) {       // INFO / pytanie / ekran P: stukniecie zamyka (pytanie = nie)
            if (ev == 2) {
                if (askClear) statusMsg = "Nie czyszcze";
                infoOn = askClear = detailOn = false;
                dirty  = true;
            }
            return;
        }
        if (ev == 0) pzGesture = false;             // nowy dotyk
        if (pzGesture) {                            // po zoomie dwoma palcami: bez przesuwania i stukniecia
            if (ev == 2) pzGesture = false;
            return;
        }
        if (ev == 0) {
            tDownX = tLastX = x;
            tDownY = tLastY = y;
            tDrag  = false;
            return;
        }
        #ifdef DEV_DIAG
            if (ev == 2) Serial.printf("#TOUCH stukniecie %u,%u (%u ms, przeciaganie %d)\n", x, y, (unsigned)durMs, tDrag ? 1 : 0);
        #endif
        if (tDownY >= MAP_H) return;                    // pasek dolny (kciuk przy kulce): bez dotyku
        if (tDownY < topH()) {                          // pasek gorny: stukniecie zamyka opis stacji
            if (ev == 2 && !tDrag && (sel >= 0 || selTx >= 0)) {
                sel   = -1;
                selTx = -1;
                dirty = true;
            }
            return;
        }
        if (ev == 1) {                                  // przeciaganie palcem = przesuwanie mapy
            // 14.11 (uzytkownik: "nie umiem kliknac na stacje"): palec przy stuknieciu drga o kilka-kilkanascie px,
            // prog 12 px (suma) zamienial stukniecie w przeciaganie - teraz dopiero powyzej 18 px odleglosci
            int ddx = (int)x - tDownX, ddy = (int)y - tDownY;
            if (!tDrag && ddx * ddx + ddy * ddy < 18 * 18) return;
            tDrag  = true;
            follow = false;
            followSonde = false;
            setScale();
            cLon  -= ((int)x - tLastX) / kx;
            cLat  += ((int)y - tLastY) / ky;
            tLastX = x;
            tLastY = y;
            dirty  = true;
            return;
        }
        if (tDrag) {                                    // koniec przeciagania
            tDrag = false;
            dirty = true;
            return;
        }
        if (durMs > 1200) return;                       // stukniecie (tez dluzsze przytrzymanie palca)
        {                                               // stacja: kropka do 30 px albo jej napis; inaczej schowaj opis
            setScale();
            int best = -1;
            float bd = 30.0f * 30.0f;
            for (int i = 0; i < stN; i++) {
                float px = CX + (float)((st[i].lon - cLon) * kx), py = CY - (float)((st[i].lat - cLat) * ky);
                float dx = px - x, dy = py - y, dd = dx * dx + dy * dy;
                float w = strlen(st[i].call) * 6.0f;
                bool onLabel = x >= px - 6 && x <= px + 11 + w && y >= py - 12 && y <= py + 12;
                if (onLabel && dd > 1.0f) dd = 1.0f;    // trafiony napis = jak trafiona kropka
                if (dd < bd) {
                    bd = dd;
                    best = i;
                }
            }
            int bestTx = -1;                            // 14.11: kropka mojej ramki (do 12 px), jesli blizej niz stacja
            float bt = 12.0f * 12.0f;
            for (int k = txN - 1; txp && k >= 0; k--) {     // od najnowszej: kropki w tym samym miejscu = najnowsza
                int idx = (txHead - txN + txCap + k) % txCap;
                float px = CX + (float)((txp[idx].lo * 1e-6 - cLon) * kx), py = CY - (float)((txp[idx].la * 1e-6 - cLat) * ky);
                float dd = (px - x) * (px - x) + (py - y) * (py - y);
                if (dd < bt) {
                    bt = dd;
                    bestTx = idx;
                }
            }
            if (bestTx >= 0 && (best < 0 || bt < bd)) {
                selTx = bestTx;
                sel   = -1;
            } else {
                selTx = -1;
                sel   = best;
            }
            #ifdef DEV_DIAG
                if (selTx >= 0) Serial.printf("#TOUCH wybor ramki: echo %d %s\n", txp[selTx].echoes, txp[selTx].digi);
                else Serial.printf("#TOUCH wybor stacji: %s\n", best >= 0 ? st[best].call : "brak");
            #endif
        }
        dirty = true;
    }

    volatile uint8_t joyQ[8];
    volatile uint8_t joyHead = 0, joyTail = 0;
    uint8_t     joyLastKey = 0;
    uint32_t    joyLastMs  = 0;

    // 20.11 (uzytkownik: "na ekranie mapy bez zadnego dotykania czasem sam ekran sie przesuwa ... wina kulki, ktora przy
    // wibracji przesuwa sie o krok"): krok kulki przesuwa mape o 1/4 ekranu, wiec pojedynczy impuls czujnika od drgan
    // (stol, samochod) bylo widac od razu. Po >= 1,5 s spokoju pierwszy krok tylko "uzbraja": mapa rusza dopiero, gdy
    // w ciagu 0,6 s przyjdzie drugi krok w TYM SAMYM kierunku (wtedy oba = 2 przesuniecia, jak dotad). Dalsze kroki
    // tego samego toczenia bez zmian. Dotyczy tylko kulki (WASD i dotyk ida inna droga).
    uint32_t    joyArmMs = 0, joyMoveMs = 0;
    uint8_t     joyArmKey = 0;
    uint32_t    joyIgnored = 0;                     // pojedyncze impulsy odrzucone (DIAG #MAPJOY)

    void joyPush(uint8_t k) {
        uint8_t next = (joyHead + 1) & 7;
        if (next == joyTail) return;
        joyQ[joyHead] = k;
        joyHead = next;
    }

    void joystick(char key) {
        uint8_t k = (uint8_t)key;
        uint32_t t = millis();
        const bool dirKey = k == 180 || k == 181 || k == 182 || k == 183;
        if (dirKey && t - joyMoveMs > 1500) {       // kulka spoczywala: pojedynczy krok nie przesuwa
            if (!(joyArmKey == k && t - joyArmMs < 600)) {
                joyIgnored++;                       // uzbrojony; para go zdejmie z licznika
                joyArmKey = k;
                joyArmMs  = t;
                return;
            }
            if (joyIgnored) joyIgnored--;
            joyArmKey = 0;
            joyMoveMs = t;
            joyLastKey = k;
            joyLastMs  = t;
            joyPush(k);                             // uzbrojony + biezacy = dwa kroki (jak bez filtra)
            joyPush(k);
            return;
        }
        if (dirKey) joyMoveMs = t;
        if (k == joyLastKey && t - joyLastMs < 150) return;
        joyLastKey = k;
        joyLastMs  = t;
        joyPush(k);
    }

    void buttonClick() { processKey((char)13); }
    void buttonLong()  { exit(); }

    // ------------------------------------------------------------------ wejscie / wyjscie / petla

    bool isActive() { return active; }

    void loadView() {
        Preferences pr;
        pr.begin("mapa", true);
        cLat   = pr.getDouble("lat", 52.0);
        cLon   = pr.getDouble("lon", 19.0);
        mpp    = pr.getFloat("mpp", 2048.0f);
        follow = pr.getBool("fol", true);
        pr.end();
        if (!(mpp >= 2.0f && mpp <= 4096.0f)) mpp = 2048.0f;
        if (!(cLat > -85.0 && cLat < 85.0 && cLon > -180.0 && cLon < 180.0)) { cLat = 52.0; cLon = 19.0; }
    }

    void saveView() {
        Preferences pr;
        pr.begin("mapa", false);
        pr.putDouble("lat", cLat);
        pr.putDouble("lon", cLon);
        pr.putFloat("mpp", mpp);
        pr.putBool("fol", follow);
        pr.end();
    }

    void enter() {
        if (active) return;
        if (!viewLoaded) {
            loadView();
            viewLoaded = true;
        }
        {                                               // 14.11 (uzytkownik): mapa otwiera sie na mnie
            double la, lo;
            bool have = ownPos(la, lo);                 // biezaca pozycja
            if (!have && gps.location.isValid() && !(gps.location.lat() == 0.0 && gps.location.lng() == 0.0)) {
                la = gps.location.lat();                // ostatnia z tego wlaczenia
                lo = gps.location.lng();
                have = true;
            }
            if (!have && trk && trkN) {                 // ostatni punkt mojego sladu (tez sprzed wylaczenia)
                const TrkPt& p = trk[(trkHead - 1 + trkCap) % trkCap];
                la = p.la * 1e-6;
                lo = p.lo * 1e-6;
                have = true;
            }
            if (have) {
                cLat   = la;
                cLon   = lo;
                follow = true;
            }
        }
        infoOn = askClear = detailOn = false;
        active      = true;
        menuDisplay = 0;
        statusMsg   = "";
        dirty       = true;
        TFTCANVAS_Utils::invalidate();
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "MAPA", "mapa wlaczona (stacji %d)", stN);
    }

    void exit() {
        if (!active) return;
        saveView();
        active = false;
        fox    = false;
        sonde  = false;
        followSonde = false;
        TFTCANVAS_Utils::invalidate();
        menuDisplay = 0;
        menuTime    = millis();
        refreshDisplayTime = 0;                         // ekran trackera od razu
    }

    void foxBegin(uint32_t hz) {
        if (!heatFileChecked) heatLoad();               // po starcie: ostatnie polowanie z pliku
        heatHz = hz;                                    // 15.11: tylko napis u gory - kratki zostaja (kasuje je K)
        foxLvl = -140.0f;
        enter();
        fox = true;
        double la, lo;
        if (ownPos(la, lo)) follow = true;              // srodek na mnie
        if (!heatN && mpp > 32.0f) mpp = 8.0f;          // nowe polowanie: widok ok. 2,5 km
        dirty = true;
    }

    void foxEnd() {
        heatFlush();
        exit();
    }

    void sondeBegin() {
        enter();
        sonde = true;
        double la, lo;
        const bool me = ownPos(la, lo);
        if (sdHave && me) {                             // sonda i ja na ekranie: srodek miedzy nami, skala z odleglosci
            double dn = fabs(sdLat - la) * 111132.0, de = fabs(sdLon - lo) * 111320.0 * cos(la * DEG_TO_RAD);
            float need = (float)(de / 260.0 > dn / 160.0 ? de / 260.0 : dn / 160.0), m = 2.0f;
            while (m < need && m < 4096.0f) m *= 2.0f;
            mpp  = m;
            cLat = (sdLat + la) / 2.0;
            cLon = (sdLon + lo) / 2.0;
            follow = followSonde = false;
        } else if (sdHave) {
            followSonde = true;
            follow = false;
        }
        dirty = true;
    }

    void sondeEnd() {
        exit();
    }

    #ifdef DEV_DIAG
    void diagAge(int minutes, const String& call) {         // #MAPAGE min [znak|*]: test znikania
        if (!stAlloc()) return;
        uint32_t d = (uint32_t)minutes * 60UL;
        if (call == "*") {                              // *: uplynelo min minut (czas pracy i GPS) - stacje, slad, ramki
            opBase += d;
            for (int i = 0; i < stN; i++) if (st[i].utc) st[i].utc -= d;
            for (int k = 0; trk && k < trkN; k++) {
                TrkPt& p = trk[(trkHead - trkN + k + trkCap) % trkCap];
                if (p.utc) p.utc -= d;
            }
            for (int k = 0; txp && k < txN; k++) {
                TxPt& t = txp[(txHead - txN + k + txCap) % txCap];
                if (t.utc) t.utc -= d;
            }
        } else {                                        // jedna stacja (albo wszystkie) starsza o min minut
            for (int i = 0; i < stN; i++) {
                if (call.length() && call != st[i].call) continue;
                st[i].op = st[i].op > d ? st[i].op - d : 0;
                if (st[i].utc) st[i].utc -= d;
            }
        }
        expireStations();
        Serial.printf("#MAPAGE stacji %d\n", stN);
    }

    void diagDemo(int kmh, int crs) {          // 16.11 #MAPDEMO kmh kurs: slad pokazowy (tylko RAM) + pasek; -1 = koniec
        if (kmh < 0) {
            if (trk && diagDemoN) {             // punkty pokazowe zdjete (do pliku nie trafily: trkUnsaved bez zmian)
                int k = diagDemoN < trkN ? diagDemoN : trkN;
                trkN -= k;
                trkHead = (trkHead - k + trkCap) % trkCap;
            }
            diagDemoN = 0;
            diagKmh   = -1;
            if (active) dirty = true;
            return;
        }
        diagKmh = kmh;
        diagCrs = crs;
        if (!diagDemoN && trkAlloc()) {
            for (int i = 0; i < 240; i++) {     // ok. 6,4 km z zachodu na wschod przez srodek mapy, fala +-450 m
                double la = cLat + 0.004 * sin(i * 0.1), lo = cLon - 0.045 + i * 0.000375;
                trkPush({(int32_t)lround(la * 1e6), (int32_t)lround(lo * 1e6), 0, 0});
                diagDemoN++;
            }
        }
        if (active) dirty = true;
    }

    void diagSaveTime(int n, int hist, int rawLen) {   // 17.11 #MAPSTT n hist ramka: czas zapisu n stacji (kopie tymczasowe)
        if (!stAlloc()) return;
        const int keep = stN;
        if (n > stCap) n = stCap;
        if (hist > HIST) hist = HIST;
        if (rawLen > (int)sizeof(st[0].raw) - 1) rawLen = sizeof(st[0].raw) - 1;
        for (int i = stN; i < n; i++) {
            memset(&st[i], 0, sizeof(Station));
            snprintf(st[i].call, sizeof(st[i].call), "ZZ%03d", i);
            st[i].lat = 50.3f; st[i].lon = 18.7f; st[i].op = opNow(); st[i].cnt = 1;
            strcpy(st[i].comment, "test zapisu listy stacji");
            st[i].hN = hist; st[i].hPos = hist % HIST;
            memset(st[i].raw, 'A', rawLen);
            st[i].raw[rawLen] = 0;
        }
        if (n > stN) stN = n;
        uint32_t t0 = millis();
        saveStations();
        uint32_t dt = millis() - t0;
        uint32_t tb = millis();
        saveStations(true);                         // w tle: ile stoi petla (wywolanie), ile trwa zapis
        uint32_t dloop = millis() - tb;
        while (stSaving && millis() - tb < 10000) delay(2);
        Serial.printf("#MAPSTT w tle: petla stoi %u ms, zapis w tle %u ms\n", (unsigned)dloop, (unsigned)(millis() - tb));
        File f = SPIFFS.open(ST_FILE, FILE_READ);
        uint32_t sz = f ? f.size() : 0;
        if (f) f.close();
        stN = keep;
        saveStations();
        Serial.printf("#MAPSTT %d stacji (hist %d, ramka %d): zapis %u ms, plik %u B (stara tablica byla by %u B)\n",
                      n, hist, rawLen, (unsigned)dt, (unsigned)sz, (unsigned)(n * sizeof(Station)));
    }

    void diagSave() {
        if (!stAlloc()) return;
        stDirty = true;
        saveAll();
        Serial.printf("#MAPSAVE stacji %d (plik %s)\n", stN, SPIFFS.exists(ST_FILE) ? "jest" : "brak");
    }

    void diagInfo() {
        stAlloc();
        Serial.printf("#MAPST stacji %d/%d zegar %d slad %d ramek %d praca %u\n", stN, stCap, clockOk() ? 1 : 0, trkN, txN, (unsigned)opNow());
        Serial.printf("#MAP slad %d/%d, kratki %d/%d (%.4f MHz), plik %s, sonda %d pkt, mapa %s\n", trkN, trkCap, heatN, heatCap,
                      heatHz / 1e6, SPIFFS.exists(HEAT_FILE) ? "jest" : "brak", sdN,
                      mapState == 1 ? (hasLv2 ? "TDMAP02" : "TDMAP01") : (mapState == 0 ? "brak/blad" : "nieotwarta"));
        Serial.printf("#MAPJOY pojedyncze_kroki_kulki_odrzucone=%lu\n", (unsigned long)joyIgnored);
    }
    #endif

    void loop() {
        if (!active) return;
        while (joyTail != joyHead) {
            uint8_t k = joyQ[joyTail];
            joyTail = (joyTail + 1) & 7;
            processKey((char)k);
            if (!active) return;
        }
        if (pzOn || infoOn || detailOn) return;     // zoom palcami / INFO / ekran P: bez rysowania mapy
        uint32_t now = millis();
        if (heatPendN && now - heatFlushMs > 10000) heatFlush();     // zapis polowania co 10 s
        if ((int32_t)(popupUntilMs - now) > 0) {        // okienko (np. odebrana wiadomosc): mapa po nim
            dirty = true;
            return;
        }
        if (statusMsg.length() && statusMsg == statusShown && now - statusMs > 3000) {
            statusMsg = "";                             // po 3 s z powrotem legenda klawiszy
            dirty = true;
        }
        if (follow && now - lastDrawMs > 1000) {        // sledzenie: przerysuj, gdy odjechalem o 3 px
            double la, lo;
            if (ownPos(la, lo)) {
                setScale();
                float dx = (float)((lo - cLon) * kx), dy = (float)((la - cLat) * ky);
                if (dx * dx + dy * dy > 9.0f) dirty = true;
            }
        }
        if (dirty || now - lastDrawMs > ((fox || sonde) ? 1000UL : 5000UL)) draw();   // co 5 s; lis i sonda co 1 s
    }

}

#endif
