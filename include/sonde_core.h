/* Radiosondy RS41 (Vaisala) i M20 (Meteomodem): rozpakowanie ramek odebranych przez SX1262 - SP9TKN 2026.
 *
 * Opis protokolow (maska, bloki, polozenia pol, suma kontrolna M10/M20) na podstawie dekoderow zilog80
 * (rs1729/RS, w radiosonde_auto_rx: demod/mod/rs41mod.c, m20mod.c - GPL-3.0). Kod napisany od nowa pod
 * odbior pakietowy SX1262 (bez demodulacji z probek audio).
 *
 * Bez zaleznosci od Arduino (kompiluje sie tez na PC: test_sonde).
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 */

#ifndef SONDE_CORE_H
#define SONDE_CORE_H

#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <math.h>

namespace SONDE {

    struct Fix {                    // wspolny wynik dekodowania (RS41 i M20)
        bool        idOk, timeOk, posOk;
        char        id[16];
        uint16_t    frameNr;
        float       batt;           // V (RS41), 0 = brak
        uint32_t    utc;            // sekundy od 1970 (UTC)
        double      lat, lon, alt;  // stopnie, m
        float       vn, ve, vu;     // m/s
        uint8_t     sats;           // 0 = brak (M20)
        uint8_t     blocksOk, blocksBad;
    };

    inline uint8_t rev8(uint8_t b) {
        b = (uint8_t)((b & 0xF0) >> 4 | (b & 0x0F) << 4);
        b = (uint8_t)((b & 0xCC) >> 2 | (b & 0x33) << 2);
        b = (uint8_t)((b & 0xAA) >> 1 | (b & 0x55) << 1);
        return b;
    }

    // dni od 1970-01-01 dla daty kalendarzowej (algorytm "days from civil")
    inline int32_t daysFromCivil(int32_t y, uint32_t m, uint32_t d) {
        y -= m <= 2;
        const int32_t era = (y >= 0 ? y : y - 399) / 400;
        const uint32_t yoe = (uint32_t)(y - era * 400);
        const uint32_t doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
        const uint32_t doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
        return era * 146097 + (int32_t)doe - 719468;
    }

    // czas UTC z tygodnia i sekund GPS; 18 sekund przestepnych (stan od 2017)
    inline uint32_t gpsToUnix(uint32_t week, uint32_t towS) {
        return 315964800UL + week * 604800UL + towS - 18UL;
    }

    inline uint16_t u16le(const uint8_t* d) { return (uint16_t)(d[0] | d[1] << 8); }
    inline int16_t  i16le(const uint8_t* d) { return (int16_t)u16le(d); }
    inline int32_t  i32le(const uint8_t* d) { return (int32_t)((uint32_t)d[0] | (uint32_t)d[1] << 8 | (uint32_t)d[2] << 16 | (uint32_t)d[3] << 24); }
    inline uint16_t u16be(const uint8_t* d) { return (uint16_t)(d[0] << 8 | d[1]); }
    inline int16_t  i16be(const uint8_t* d) { return (int16_t)u16be(d); }
    inline uint32_t u24be(const uint8_t* d) { return (uint32_t)d[0] << 16 | (uint32_t)d[1] << 8 | d[2]; }
    inline int32_t  i32be(const uint8_t* d) { return (int32_t)((uint32_t)d[0] << 24 | (uint32_t)d[1] << 16 | (uint32_t)d[2] << 8 | d[3]); }

    // ECEF [m] -> szerokosc/dlugosc [rad], wysokosc nad elipsoida WGS84 [m] (wzor Bowringa)
    inline void ecefToGeo(double x, double y, double z, double& lat, double& lon, double& h) {
        const double a = 6378137.0, b = 6356752.31424518;
        const double e2 = (a * a - b * b) / (a * a), ep2 = (a * a - b * b) / (b * b);
        double p  = sqrt(x * x + y * y);
        double th = atan2(z * a, p * b);
        double st = sin(th), ct = cos(th);
        lat = atan2(z + ep2 * b * st * st * st, p - e2 * a * ct * ct * ct);
        lon = atan2(y, x);
        double sl = sin(lat);
        h = p / cos(lat) - a / sqrt(1.0 - e2 * sl * sl);
    }

    // ================================================================== RS41
    // 4800 bit/s GFSK, ramka 320 B (rozszerzona 518 B) co 1 s, bajty LSB pierwszy, XOR z maska 64 B
    // (indeks = pozycja w ramce % 64). Od 0x39 bloki: [id][dl][dane][CRC16 LE]. SX1262 odbiera MSB pierwszy.
    // Zaczep (24 bity): typ ramki (0x0F / 0xF0) + naglowek bloku statusu 79 28 = bajty 0x38-0x3A; pakiet
    // 255 B = bajty 0x3B-0x139 (status, pomiary, czas i pozycja GPS). Bez Reed-Solomona: bajty korekcji
    // (0x08-0x37) sa przed zaczepem, bloki sprawdzane CRC.
    namespace RS41 {

        static const uint8_t MASK[64] = {
            0x96, 0x83, 0x3E, 0x51, 0xB1, 0x49, 0x08, 0x98, 0x32, 0x05, 0x59, 0x0E, 0xF9, 0x44, 0xC6, 0x26,
            0x21, 0x60, 0xC2, 0xEA, 0x79, 0x5D, 0x6D, 0xA1, 0x54, 0x69, 0x47, 0x0C, 0xDC, 0xE8, 0x5C, 0xF1,
            0xF7, 0x76, 0x82, 0x7F, 0x07, 0x99, 0xA2, 0x2C, 0x93, 0x7C, 0x30, 0x63, 0xF5, 0x10, 0x2E, 0x61,
            0xD0, 0xBC, 0xB4, 0xB6, 0x06, 0xAA, 0xF4, 0x23, 0x78, 0x6E, 0x3B, 0xAE, 0xBF, 0x7B, 0x4C, 0xC1
        };
        static const uint8_t  HEADER[8] = {0x86, 0x35, 0xF4, 0x40, 0x93, 0xDF, 0x1A, 0x60};   // po zdjeciu maski
        static const uint16_t POS_SYNC = 0x38;
        static const uint16_t POS_DATA = 0x3B;
        static const uint16_t CAP_LEN  = 255;
        static const uint16_t FR_LEN   = POS_DATA + CAP_LEN;   // bufor ramki 0..0x139

        // CRC-16/CCITT-FALSE (0x1021, start 0xFFFF, MSB pierwszy)
        inline uint16_t crc16(const uint8_t* p, int n) {
            uint16_t c = 0xFFFF;
            while (n--) {
                c ^= (uint16_t)(*p++) << 8;
                for (int i = 0; i < 8; i++) c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x1021) : (uint16_t)(c << 1);
            }
            return c;
        }

        // bajt ramki z pozycji pos -> bajt w kolejnosci odbioru SX1262 (MSB pierwszy), inv = odwrocone bity
        inline uint8_t airByte(uint8_t frameByte, uint16_t pos, bool inv) {
            uint8_t b = rev8((uint8_t)(frameByte ^ MASK[pos & 63]));
            return inv ? (uint8_t)~b : b;
        }

        inline void syncWord(bool ext, bool inv, uint8_t sw[3]) {
            const uint8_t v[3] = {(uint8_t)(ext ? 0xF0 : 0x0F), 0x79, 0x28};
            for (int i = 0; i < 3; i++) sw[i] = airByte(v[i], (uint16_t)(POS_SYNC + i), inv);
        }

        // pakiet z radia (CAP_LEN B od POS_DATA) -> bajty ramki fr[0..FR_LEN) (przed zaczepem zera)
        inline void descramble(const uint8_t* rx, bool ext, bool inv, uint8_t* fr) {
            memset(fr, 0, POS_DATA);
            fr[POS_SYNC]     = ext ? 0xF0 : 0x0F;
            fr[POS_SYNC + 1] = 0x79;
            fr[POS_SYNC + 2] = 0x28;
            for (uint16_t i = 0; i < CAP_LEN; i++) {
                uint8_t  b   = inv ? (uint8_t)~rx[i] : rx[i];
                uint16_t pos = (uint16_t)(POS_DATA + i);
                fr[pos] = (uint8_t)(rev8(b) ^ MASK[pos & 63]);
            }
        }

        inline bool blockOk(const uint8_t* fr, uint16_t pos, uint16_t end) {
            uint8_t len = fr[pos + 1];
            if ((uint32_t)pos + 4 + len > end) return false;
            return u16le(fr + pos + 2 + len) == crc16(fr + pos + 2, len);
        }

        // ECEF [cm] + predkosc [cm/s] (LE) -> pozycja geograficzna i predkosc N/E/U
        inline bool ecefBlock(const uint8_t* d, Fix& f) {
            double x = i32le(d) / 100.0, y = i32le(d + 4) / 100.0, z = i32le(d + 8) / 100.0;
            double r = sqrt(x * x + y * y + z * z);
            if (r < 6.30e6 || r > 6.45e6) return false;             // brak fixu (zera) albo smieci
            double vx = i16le(d + 12) / 100.0, vy = i16le(d + 14) / 100.0, vz = i16le(d + 16) / 100.0;
            double la, lo, h;
            ecefToGeo(x, y, z, la, lo, h);
            double sla = sin(la), cla = cos(la), slo = sin(lo), clo = cos(lo);
            f.vn  = (float)(-vx * sla * clo - vy * sla * slo + vz * cla);
            f.ve  = (float)(-vx * slo + vy * clo);
            f.vu  = (float)(vx * cla * clo + vy * cla * slo + vz * sla);
            f.lat = la * 180.0 / M_PI;
            f.lon = lo * 180.0 / M_PI;
            f.alt = h;
            return true;
        }

        inline void useBlock(const uint8_t* fr, uint16_t pos, Fix& f) {
            const uint8_t  id = fr[pos], len = fr[pos + 1];
            const uint8_t* d  = fr + pos + 2;
            if (id == 0x79 && len >= 11 && !f.idOk) {                   // status: nr ramki, numer seryjny, bateria
                f.frameNr = u16le(d);
                for (int i = 0; i < 8; i++) f.id[i] = (d[2 + i] >= 0x20 && d[2 + i] < 0x7F) ? (char)d[2 + i] : '?';
                f.id[8] = 0;
                f.batt  = d[10] * 0.1f;
                f.idOk  = true;
            } else if (id == 0x7C && len >= 6 && !f.timeOk) {          // GPS: tydzien, czas tygodnia [ms]
                uint16_t week = u16le(d);
                uint32_t tow  = (uint32_t)i32le(d + 2);
                if (week > 1000 && week < 4000 && tow < 604800000UL) {
                    f.utc    = gpsToUnix(week, tow / 1000);
                    f.timeOk = true;
                }
            } else if (id == 0x7B && len >= 21 && !f.posOk) {          // GPS: pozycja ECEF (stare oprogramowanie)
                if (ecefBlock(d, f)) {
                    f.sats  = d[18];
                    f.posOk = true;
                }
            } else if (id == 0x82 && len >= 26 && !f.posOk) {          // nowe oprogramowanie (fw 0x50dd): ECEF + data UTC
                if (ecefBlock(d, f)) f.posOk = true;
                uint16_t yr = u16le(d + 18);
                uint8_t  mo = d[20], dy = d[21], hh = d[22], mi = d[23], ss = d[24];
                if (!f.timeOk && yr >= 2020 && yr < 2100 && mo >= 1 && mo <= 12 && dy >= 1 && dy <= 31 && hh < 24 && mi < 60 && ss < 61) {
                    f.utc    = (uint32_t)daysFromCivil(yr, mo, dy) * 86400UL + hh * 3600UL + mi * 60UL + ss;
                    f.timeOk = true;
                }
            }
        }

        // bloki od 0x39: lancuch wg dlugosci, potem (gdy przeklamana dlugosc przerwala lancuch) standardowe
        // polozenia zwyklej ramki. true = jest blok statusu.
        inline bool parse(const uint8_t* fr, uint16_t end, Fix& f) {
            memset(&f, 0, sizeof(f));
            uint16_t pos = 0x39;
            while ((uint32_t)pos + 4 <= end) {
                uint8_t len = fr[pos + 1];
                if ((uint32_t)pos + 4 + len > end) break;
                if (blockOk(fr, pos, end)) {
                    useBlock(fr, pos, f);
                    f.blocksOk++;
                } else {
                    f.blocksBad++;
                }
                pos = (uint16_t)(pos + 4 + len);
            }
            static const uint16_t STD_POS[4] = {0x039, 0x093, 0x112, 0x0A1};
            static const uint8_t  STD_ID[4]  = {0x79, 0x7C, 0x7B, 0x82};
            static const uint8_t  STD_LEN[4] = {0x28, 0x1E, 0x15, 0x26};
            for (int i = 0; i < 4; i++) {
                bool have = i == 0 ? f.idOk : (i == 1 ? f.timeOk : f.posOk);
                uint16_t p = STD_POS[i];
                if (have || (uint32_t)p + 4 + STD_LEN[i] > end) continue;
                if (fr[p] == STD_ID[i] && fr[p + 1] == STD_LEN[i] && blockOk(fr, p, end)) {
                    useBlock(fr, p, f);
                    f.blocksOk++;
                }
            }
            return f.idOk;
        }
    }

    // ================================================================== M20
    // 9600 symboli/s: bit = para symboli (Manchester, liczy sie drugi symbol), dane kodowane roznicowo
    // (bit 1 = ta sama polowka co poprzednio) - wynik nie zalezy od polaryzacji. Bajty MSB pierwszy.
    // Ramka 0x46 B: [0]=0x45 (dlugosc), [1]=0x20 (typ M20), ..., [0x44..0x45] suma kontrolna.
    // Zaczep SX1262 (32 symbole): druga polowa naglowka synchronizacji (z naruszeniami Manchestera) + bajt 0x45.
    namespace M20 {

        static const uint8_t  SYNC_RAW[4] = {0x4C, 0x99, 0xA6, 0x5A};   // 0100110010011001 1010011001011010
        static const uint16_t FLEN    = 0x46;                           // bajty ramki 0..0x45
        static const uint16_t CAP_RAW = 140;                            // bajty 1..0x45 = 138 B symboli (+2)

        inline void syncWord(bool inv, uint8_t sw[4]) {
            for (int i = 0; i < 4; i++) sw[i] = inv ? (uint8_t)~SYNC_RAW[i] : SYNC_RAW[i];
        }

        inline uint8_t symAt(const uint8_t* raw, uint16_t i) { return (raw[i >> 3] >> (7 - (i & 7))) & 1; }

        // symbole z radia (od bajtu ramki 1) -> fr[0..flen); prev = drugi symbol ostatniej pary zaczepu
        // (wspolne z M10: ten sam naglowek i kodowanie)
        inline void decodeDiff(const uint8_t* raw, uint8_t prev, uint8_t first, uint8_t* fr, uint16_t flen) {
            fr[0] = first;
            uint16_t s = 0;
            for (uint16_t k = 1; k < flen; k++) {
                uint8_t v = 0;
                for (int j = 0; j < 8; j++) {
                    uint8_t b = symAt(raw, (uint16_t)(s + 1));
                    s += 2;
                    v = (uint8_t)(v << 1 | (b == prev ? 1 : 0));
                    prev = b;
                }
                fr[k] = v;
            }
        }

        inline void decode(const uint8_t* raw, bool inv, uint8_t* fr) {
            decodeDiff(raw, (uint8_t)((SYNC_RAW[3] & 1) ^ (inv ? 1 : 0)), 0x45, fr, FLEN);
        }

        // suma kontrolna M10/M20: liniowa funkcja F^16 x F^8 -> F^16 (wg opisu zilog80)
        inline uint16_t checkStep(uint16_t c, uint8_t b) {
            uint8_t c1 = (uint8_t)(c & 0xFF);
            b = (uint8_t)((b >> 1) | ((b & 1) << 7));
            b ^= (uint8_t)(b >> 2);
            uint8_t t6 = (uint8_t)(((c) ^ (c >> 2) ^ (c >> 4)) & 1);
            uint8_t t7 = (uint8_t)(((c >> 1) ^ (c >> 3) ^ (c >> 5)) & 1);
            uint8_t t  = (uint8_t)((c & 0x3F) | (t6 << 6) | (t7 << 7));
            uint8_t s  = (uint8_t)((c >> 7) & 0xFF);
            s ^= (uint8_t)(s >> 2);
            uint8_t c0 = (uint8_t)(b ^ t ^ s);
            return (uint16_t)((c1 << 8) | c0);
        }

        inline uint16_t check(const uint8_t* m, int n) {
            uint16_t c = 0;
            for (int i = 0; i < n; i++) c = checkStep(c, m[i]);
            return c;
        }

        inline bool parse(const uint8_t* fr, Fix& f) {
            memset(&f, 0, sizeof(f));
            if (fr[0] != 0x45 || fr[1] != 0x20) return false;
            if (check(fr, 0x44) != u16be(fr + 0x44)) {
                f.blocksBad = 1;
                return false;
            }
            f.blocksOk = 1;
            uint32_t sn = (uint32_t)fr[0x12] | (uint32_t)fr[0x13] << 8 | (uint32_t)fr[0x14] << 16;
            uint8_t ym = sn & 0x7F;
            snprintf(f.id, sizeof(f.id), "%u%02u-%u-%u%04u", (unsigned)(ym / 12), (unsigned)(ym % 12 + 1),
                     (unsigned)(((sn >> 7) & 7) + 1), (unsigned)((sn >> 23) & 1), (unsigned)((sn >> 10) & 0x1FFF));
            f.idOk    = true;
            f.frameNr = fr[0x15];
            uint32_t tow  = u24be(fr + 0x0F);
            uint32_t week = u16be(fr + 0x1A);
            if (week < 1304) week += 1024;                              // przepelnienie tygodnia w odbiorniku GPS
            if (week < 4000 && tow < 604800UL) {
                f.utc    = gpsToUnix(week, tow);
                f.timeOk = true;
            }
            double lat = i32be(fr + 0x1C) / 1e6, lon = i32be(fr + 0x20) / 1e6;
            if ((lat != 0.0 || lon != 0.0) && fabs(lat) <= 90.0 && fabs(lon) <= 180.0) {
                f.lat = lat;
                f.lon = lon;
                f.alt = u24be(fr + 0x08) / 100.0;
                f.ve  = i16be(fr + 0x0B) / 100.0f;
                f.vn  = i16be(fr + 0x0D) / 100.0f;
                f.vu  = i16be(fr + 0x18) / 100.0f;
                f.posOk = true;
            }
            return true;
        }
    }

    // ================================================================== M10 (Meteomodem), tez M10+ (GPS Gtop)
    // Jak M20: 9615 symboli/s, Manchester + roznicowo, ten sam naglowek. Ramka 0x65 B: [0]=0x64, [1]=0x9F (M10)
    // albo 0xAF (M10+), [0x63..0x64] suma kontrolna M10. Zaczep: druga polowa naglowka + 0x64.
    namespace M10 {

        static const uint8_t  SYNC_RAW[4] = {0x4C, 0x99, 0xA9, 0xA6};   // 0100110010011001 1010100110100110
        static const uint16_t FLEN    = 0x65;                           // bajty ramki 0..0x64
        static const uint16_t CAP_RAW = 202;                            // bajty 1..0x64 = 200 B symboli (+2)

        inline void syncWord(bool inv, uint8_t sw[4]) {
            for (int i = 0; i < 4; i++) sw[i] = inv ? (uint8_t)~SYNC_RAW[i] : SYNC_RAW[i];
        }

        inline void decode(const uint8_t* raw, bool inv, uint8_t* fr) {
            M20::decodeDiff(raw, (uint8_t)((SYNC_RAW[3] & 1) ^ (inv ? 1 : 0)), 0x64, fr, FLEN);
        }

        inline bool parse(const uint8_t* fr, Fix& f) {
            memset(&f, 0, sizeof(f));
            if (fr[0] != 0x64 || (fr[1] != 0x9F && fr[1] != 0xAF)) return false;
            if (M20::check(fr, 0x63) != u16be(fr + 0x63)) {
                f.blocksBad = 1;
                return false;
            }
            f.blocksOk = 1;
            const uint8_t* s = fr + 0x5D;                               // numer seryjny
            uint16_t b34 = (uint16_t)(s[3] | s[4] << 8);
            snprintf(f.id, sizeof(f.id), "%1X%02u-%1X-%1u%04u", (unsigned)(s[2] >> 4), (unsigned)(s[2] & 0xF),
                     (unsigned)(s[0] & 0xF), (unsigned)((b34 >> 13) & 7), (unsigned)(b34 & 0x1FFF));
            f.idOk    = true;
            f.frameNr = fr[0x62];
            double lat, lon;
            if (fr[1] == 0x9F) {                                        // Trimble: pakiet 0x8F-20 w bajtach 0x02..0x21
                const double k = 1073741824.0 / 90.0;                   // 2^32 / 360
                lat   = i32be(fr + 0x0E) / k;
                lon   = i32be(fr + 0x12) / k;
                f.alt = i32be(fr + 0x16) / 1000.0;
                f.ve  = i16be(fr + 0x04) / 200.0f;
                f.vn  = i16be(fr + 0x06) / 200.0f;
                f.vu  = i16be(fr + 0x08) / 200.0f;
                f.sats = fr[0x1E];
                uint8_t  leap = fr[0x1F];                               // GPS - UTC [s] z odbiornika
                uint32_t week = u16be(fr + 0x20);
                uint32_t tow  = (uint32_t)i32be(fr + 0x0A);
                if (week < 1304) week += 1024;
                if (week < 4000 && tow < 604800000UL) {
                    f.utc    = gpsToUnix(week, tow / 1000) + 18UL - (leap >= 10 && leap <= 30 ? leap : 18);
                    f.timeOk = true;
                }
            } else {                                                    // M10+ (Gtop): stopnie x 1e6, czas i data UTC
                lat = i32be(fr + 0x04) / 1e6;
                lon = i32be(fr + 0x08) / 1e6;
                int32_t a = (int32_t)u24be(fr + 0x0C);
                if (a & 0x800000) a -= 0x1000000;
                f.alt = a / 100.0;
                f.ve  = i16be(fr + 0x0F) / 100.0f;
                f.vn  = i16be(fr + 0x11) / 100.0f;
                f.vu  = i16be(fr + 0x13) / 100.0f;
                uint32_t t = u24be(fr + 0x15), d = u24be(fr + 0x18);
                uint32_t hh = t / 10000, mi = t / 100 % 100, ss = t % 100, dy = d / 10000, mo = d / 100 % 100, yr = 2000 + d % 100;
                if (hh < 24 && mi < 60 && ss < 61 && dy >= 1 && dy <= 31 && mo >= 1 && mo <= 12) {
                    f.utc    = (uint32_t)daysFromCivil((int32_t)yr, mo, dy) * 86400UL + hh * 3600UL + mi * 60UL + ss;
                    f.timeOk = true;
                }
            }
            if ((lat != 0.0 || lon != 0.0) && fabs(lat) <= 90.0 && fabs(lon) <= 180.0) {
                f.lat   = lat;
                f.lon   = lon;
                f.posOk = true;
            }
            return true;
        }
    }

    // ================================================================== DFM-09 / DFM-17 (Graw)
    // 2500 bit/s Manchester ("01" = 1, "10" = 0), ramki jedna za druga po 280 bitow: naglowek 0x45CF (16),
    // konfiguracja (7 kodow Hamminga 8,4 z przeplotem = 7 polbajtow), dane 1 i 2 (po 13 kodow). Podramka
    // danych ma numer (polbajt 12); pozycja przychodzi w kilku podramkach (szer., dl., wys.), wiec stan
    // zbierany jest miedzy ramkami. Przechwycenie 255 B = reszta ramki po zaczepie + ~2,6 kolejnych ramek
    // (kolejne naglowki szukane w przechwyceniu).
    namespace DFM {

        static const uint8_t  SYNC_RAW[4] = {0x9A, 0x99, 0x5A, 0x55};   // 0x45CF po Manchesterze
        static const uint16_t CAP_RAW   = 255;
        static const uint16_t BODY_BITS = 264;                          // conf 56 + dat 104 + dat 104

        inline void syncWord(bool inv, uint8_t sw[4]) {
            for (int i = 0; i < 4; i++) sw[i] = inv ? (uint8_t)~SYNC_RAW[i] : SYNC_RAW[i];
        }

        struct State {
            uint8_t  mode;                      // uklad podramek GPS: 2 albo 3/4 (z podramki 0)
            int32_t  lat, lon, alt;
            int16_t  vh, vv;
            uint16_t dir;
            uint32_t latMs, lonMs, altMs, posPubMs;
            uint16_t year;
            uint8_t  mon, day, hour, min, nSV, frnr;
            uint32_t dateMs, secMs;
            uint16_t msek;
            uint16_t snHalf[2];
            uint8_t  snHave, snCh, snTyp;
            uint32_t snCand, sn;
        };

        // Hamming(8,4) systematyczny (bity 0-3 dane): 0 = dobrze, 1 = poprawiony bit, -1 = nie do poprawienia
        inline int hamming(uint8_t* c) {
            static const uint8_t H[4]  = {0x78, 0xB4, 0xD2, 0xE1};     // wiersze macierzy kontroli (bit 7 = pozycja 0)
            static const uint8_t HE[8] = {0x7, 0xB, 0xD, 0xE, 0x8, 0x4, 0x2, 0x1};
            uint8_t syn = 0;
            for (int i = 0; i < 4; i++) {
                uint8_t p = 0;
                for (int j = 0; j < 8; j++) if ((H[i] >> (7 - j)) & 1) p ^= c[j];
                syn = (uint8_t)(syn << 1 | p);
            }
            if (!syn) return 0;
            for (int j = 0; j < 8; j++)
                if (syn == HE[j]) {
                    c[j] ^= 1;
                    return 1;
                }
            return -1;
        }

        // L kodow z przeplotu (bit j kodu i = str[L*j + i]) -> L polbajtow; liczba poprawek albo -1
        inline int block(const uint8_t* str, int L, uint8_t* nib) {
            int corr = 0;
            for (int i = 0; i < L; i++) {
                uint8_t c[8];
                for (int j = 0; j < 8; j++) c[j] = str[L * j + i];
                int r = hamming(c);
                if (r < 0) return -1;
                corr += r;
                nib[i] = (uint8_t)(c[0] << 3 | c[1] << 2 | c[2] << 1 | c[3]);
            }
            return corr;
        }

        inline uint32_t nibs(const uint8_t* n, int k, int cnt) {
            uint32_t v = 0;
            for (int i = 0; i < cnt; i++) v = v << 4 | n[k + i];
            return v;
        }

        inline void conf(const uint8_t* n, int corr, State& st) {      // numer seryjny: kanal 0xsC aaaa b (s = typ)
            if (corr != 0 || n[0] < 0xA || n[0] > 0xD || n[1] != 0xC || n[6] > 1) return;
            if (st.snCh != n[0]) {
                st.snHave = 0;
                st.snCh   = n[0];
            }
            st.snHalf[n[6]] = (uint16_t)nibs(n, 2, 4);
            st.snHave |= (uint8_t)(1 << n[6]);
            if (st.snHave == 3) {
                uint32_t c = (uint32_t)st.snHalf[0] << 16 | st.snHalf[1];
                if (c && c == st.snCand) {                              // ten sam numer dwa razy z rzedu
                    st.sn    = c;
                    st.snTyp = n[0];
                }
                st.snCand = c;
                st.snHave = 0;
            }
        }

        inline void dat(const uint8_t* n, State& st, uint32_t now) {
            const uint8_t  id = n[12];
            const uint32_t a  = nibs(n, 0, 8);                          // bity 0-31
            const uint16_t b  = (uint16_t)nibs(n, 8, 4);                // bity 32-47
            if (id == 0) {
                uint8_t m = (uint8_t)nibs(n, 4, 2);
                if (m > 1 && m < 5) st.mode = m;
            }
            if (st.mode <= 2) {
                if (id == 0) st.frnr = (uint8_t)nibs(n, 6, 2);
                else if (id == 1) { st.msek = b; st.secMs = now; }
                else if (id == 2) { st.lat = (int32_t)a; st.vh = (int16_t)b; st.latMs = now; }
                else if (id == 3) { st.lon = (int32_t)a; st.dir = b; st.lonMs = now; }
                else if (id == 4) { st.alt = (int32_t)a; st.vv = (int16_t)b; st.altMs = now; }
            } else {
                if (id == 0) { st.msek = (uint16_t)nibs(n, 0, 4); st.vh = (int16_t)b; st.secMs = now; }
                else if (id == 1) { st.lat = (int32_t)a; st.dir = b; st.latMs = now; }
                else if (id == 2) { st.lon = (int32_t)a; st.vv = (int16_t)b; st.lonMs = now; }
                else if (id == 3) { st.alt = (int32_t)a; st.altMs = now; }
            }
            if (id == 8) {
                st.year = (uint16_t)nibs(n, 0, 3);
                st.mon  = n[3];
                uint32_t v = nibs(n, 4, 4);                             // bity 16-31: dzien 5, godz. 5, min 6
                st.day  = (uint8_t)(v >> 11 & 0x1F);
                st.hour = (uint8_t)(v >> 6 & 0x1F);
                st.min  = (uint8_t)(v & 0x3F);
                st.nSV  = (uint8_t)nibs(n, 8, 2);
                st.dateMs = now;
            }
        }

        inline void bitsFrom(const uint8_t* raw, uint16_t s0, bool inv, uint8_t* out, int n) {
            for (int k = 0; k < n; k++) out[k] = (uint8_t)(M20::symAt(raw, (uint16_t)(s0 + 2 * k + 1)) ^ (inv ? 1 : 0));
        }

        inline void body(const uint8_t* bits, int nbits, State& st, uint32_t now, Fix& f) {
            uint8_t n[13];
            if (nbits >= 56) {
                int c = block(bits, 7, n);
                if (c >= 0) { conf(n, c, st); f.blocksOk++; } else f.blocksBad++;
            }
            for (int k = 0; k < 2; k++) {
                if (nbits < 160 + 104 * k) break;
                int c = block(bits + 56 + 104 * k, 13, n);
                if (c >= 0) { dat(n, st, now); f.blocksOk++; } else f.blocksBad++;
            }
        }

        // przechwycenie (CAP_RAW B symboli od konca naglowka) -> stan; f: to, co jest pelne
        inline void process(const uint8_t* raw, bool inv, State& st, uint32_t now, Fix& f) {
            memset(&f, 0, sizeof(f));
            if (st.mode < 2) st.mode = 2;
            const uint16_t nsym = CAP_RAW * 8;
            uint8_t bits[BODY_BITS];
            bitsFrom(raw, 0, inv, bits, BODY_BITS);
            body(bits, BODY_BITS, st, now, f);
            uint16_t s = BODY_BITS * 2 - 8;                             // kolejne naglowki (do 2 przeklaman)
            while (s + 32 + 112 <= nsym) {
                int err = 0;
                for (int i = 0; i < 32 && err <= 2; i++)
                    err += M20::symAt(raw, (uint16_t)(s + i)) ^ ((SYNC_RAW[i >> 3] >> (7 - (i & 7))) & 1) ^ (inv ? 1 : 0);
                if (err <= 2) {
                    uint16_t b0 = (uint16_t)(s + 32);
                    int nb = (nsym - b0) / 2;
                    if (nb > BODY_BITS) nb = BODY_BITS;
                    bitsFrom(raw, b0, inv, bits, nb);
                    body(bits, nb, st, now, f);
                    s = (uint16_t)(b0 + BODY_BITS * 2 - 8);
                } else {
                    s++;
                }
            }
            if (!f.blocksOk) return;
            static const char* TYP[4] = {"DFM09", "DFM17", "DFM09P", "DFM17P"};
            if (st.sn) snprintf(f.id, sizeof(f.id), "%s-%lu", TYP[st.snTyp - 0xA], (unsigned long)st.sn);
            else strcpy(f.id, "DFM");
            f.idOk    = true;
            f.frameNr = st.frnr;
            f.sats    = st.nSV;
            if (st.dateMs && st.secMs && now - st.dateMs < 3000 && now - st.secMs < 3000 && st.year >= 2020 && st.year < 2100 &&
                st.mon >= 1 && st.mon <= 12 && st.day >= 1 && st.day <= 31 && st.hour < 24 && st.min < 60 && st.msek < 61000) {
                f.utc    = (uint32_t)daysFromCivil(st.year, st.mon, st.day) * 86400UL + st.hour * 3600UL + st.min * 60UL + st.msek / 1000;
                f.timeOk = true;
            }
            uint32_t newest = st.latMs > st.lonMs ? st.latMs : st.lonMs;
            if (st.altMs > newest) newest = st.altMs;
            uint32_t oldest = st.latMs < st.lonMs ? st.latMs : st.lonMs;
            if (st.altMs < oldest) oldest = st.altMs;
            double lat = st.lat / 1e7, lon = st.lon / 1e7;
            if (oldest && now - oldest < 2500 && newest > st.posPubMs && (lat != 0.0 || lon != 0.0) &&
                fabs(lat) <= 90.0 && fabs(lon) <= 180.0) {
                f.lat = lat;
                f.lon = lon;
                f.alt = st.alt / 100.0;
                float vh = st.vh / 100.0f, dir = st.dir / 100.0f * (float)M_PI / 180.0f;
                f.vn  = vh * cosf(dir);
                f.ve  = vh * sinf(dir);
                f.vu  = st.vv / 100.0f;
                f.posOk = true;
                st.posPubMs = newest;
            }
        }
    }

}

#endif
