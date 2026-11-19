/* Generator ramek testowych radiosond (RS41, M20, M10, DFM) do nadania przez SX1262 - SP9TKN 2026.
 * Tylko do testow dekodera (wersja z -D DEV_DIAG, polecenie USB "#R"): drugi T-Deck nadaje z minimalna moca
 * na czestotliwosci amatorskiej, dekoder w WIDMO odbiera. Pakiet FSK SX1262: preambula, 8 B slowa synchronizacji
 * (dowolne bity poprzedzajace zaczep odbiornika) i do 255 B danych zaczynajacych sie od zaczepu odbiornika.
 *
 * Bez zaleznosci od Arduino (test na PC: test_sonde).
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 */

#ifndef SONDE_TXGEN_H
#define SONDE_TXGEN_H

#include "sonde_core.h"

namespace SONDE {
namespace TXGEN {

    struct Tx {
        uint8_t     sync[8];
        uint8_t     data[255];
        uint16_t    len;
        float       kbps;       // przepustowosc radia (symbole)
        float       devKhz;     // dewiacja
    };

    // pozycja testowa (wspolna dla wszystkich typow)
    static const double T_LAT = 50.3000, T_LON = 18.7000, T_ALT = 12345.0;
    static const double T_VN = -3.2, T_VE = 14.7, T_VU = 5.4;

    struct Bits {                                       // zapis bitow MSB pierwszy
        uint8_t  buf[320];
        uint16_t n;
        void clear() { memset(buf, 0, sizeof(buf)); n = 0; }
        void put(uint8_t b) {
            if (n < sizeof(buf) * 8) {
                if (b) buf[n >> 3] |= (uint8_t)(0x80 >> (n & 7));
                n++;
            }
        }
        void putStr(const char* s) { for (; *s; s++) put(*s == '1'); }
    };

    inline void p16le(uint8_t* p, int v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
    inline void p32le(uint8_t* p, int32_t v) { for (int i = 0; i < 4; i++) p[i] = (uint8_t)(v >> (8 * i)); }
    inline void p16be(uint8_t* p, int v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }
    inline void p24be(uint8_t* p, uint32_t v) { p[0] = (uint8_t)(v >> 16); p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)v; }
    inline void p32be(uint8_t* p, int32_t v) { for (int i = 0; i < 4; i++) p[i] = (uint8_t)(v >> (24 - 8 * i)); }

    inline void geoToEcef(double latd, double lond, double h, double& x, double& y, double& z) {
        const double a = 6378137.0, b = 6356752.31424518, e2 = (a * a - b * b) / (a * a);
        double la = latd * M_PI / 180, lo = lond * M_PI / 180;
        double n = a / sqrt(1 - e2 * sin(la) * sin(la));
        x = (n + h) * cos(la) * cos(lo);
        y = (n + h) * cos(la) * sin(lo);
        z = (n * (1 - e2) + h) * sin(la);
    }

    inline void enuToEcef(double latd, double lond, double vn, double ve, double vu, double& vx, double& vy, double& vz) {
        double la = latd * M_PI / 180, lo = lond * M_PI / 180;
        vx = -sin(lo) * ve - sin(la) * cos(lo) * vn + cos(la) * cos(lo) * vu;
        vy =  cos(lo) * ve - sin(la) * sin(lo) * vn + cos(la) * sin(lo) * vu;
        vz =  cos(la) * vn + sin(la) * vu;
    }

    inline void rs41Block(uint8_t* fr, int pos, uint8_t id, uint8_t len) {
        fr[pos] = id;
        fr[pos + 1] = len;
        uint16_t c = RS41::crc16(fr + pos + 2, len);
        fr[pos + 2 + len] = (uint8_t)c;
        fr[pos + 3 + len] = (uint8_t)(c >> 8);
    }

    // RS41 (stare oprogramowanie: bloki 79, 7A, 7C, 7D, 7B, 76), numer seryjny "T9TEST01"
    inline void rs41(Tx& t, uint16_t nr, uint16_t week, uint32_t towMs) {
        uint8_t fr[320];
        memset(fr, 0, sizeof(fr));
        memcpy(fr, RS41::HEADER, 8);
        fr[0x38] = 0x0F;
        uint8_t* d = fr + 0x3B;
        p16le(d, nr);
        memcpy(d + 2, "T9TEST01", 8);
        d[10] = 29;
        rs41Block(fr, 0x39, 0x79, 0x28);
        rs41Block(fr, 0x65, 0x7A, 0x2A);
        d = fr + 0x95;
        p16le(d, week);
        p32le(d + 2, (int32_t)towMs);
        rs41Block(fr, 0x93, 0x7C, 0x1E);
        rs41Block(fr, 0xB5, 0x7D, 0x59);
        double x, y, z, vx, vy, vz;
        geoToEcef(T_LAT, T_LON, T_ALT, x, y, z);
        enuToEcef(T_LAT, T_LON, T_VN, T_VE, T_VU, vx, vy, vz);
        d = fr + 0x114;
        p32le(d, (int32_t)llround(x * 100)); p32le(d + 4, (int32_t)llround(y * 100)); p32le(d + 8, (int32_t)llround(z * 100));
        p16le(d + 12, (int)lround(vx * 100)); p16le(d + 14, (int)lround(vy * 100)); p16le(d + 16, (int)lround(vz * 100));
        d[18] = 9; d[19] = 5; d[20] = 14;
        rs41Block(fr, 0x112, 0x7B, 0x15);
        rs41Block(fr, 0x12B, 0x76, 0x11);
        for (int i = 0; i < 8; i++) t.sync[i] = RS41::airByte(fr[0x30 + i], (uint16_t)(0x30 + i), false);
        for (int i = 0; i < 255; i++) t.data[i] = RS41::airByte(fr[0x38 + i], (uint16_t)(0x38 + i), false);
        t.len    = 255;
        t.kbps   = 4.8f;
        t.devKhz = 2.4f;
    }

    // M10/M20: bit danych 1 = ta sama polowka Manchestera co poprzednio (drugi symbol pary = bit Manchestera)
    inline void mEnc(Bits& b, uint8_t& prev, uint8_t byte) {
        for (int j = 7; j >= 0; j--) {
            uint8_t dbit = (byte >> j) & 1;
            uint8_t m = dbit ? prev : (uint8_t)!prev;
            b.put(!m);
            b.put(m);
            prev = m;
        }
    }

    inline void mFinish(Tx& t, Bits& b, const uint8_t* fr, uint16_t flen, float kbps) {
        b.clear();
        b.putStr("110011001100110011001100110011001100110011001100");     // preambula 48 symboli
        b.putStr("10011001100110010100110010011001");                     // naglowek synchronizacji
        uint8_t prev = 1;
        for (uint16_t i = 0; i < flen; i++) mEnc(b, prev, fr[i]);
        memcpy(t.sync, b.buf, 8);                                         // symbole 0-63
        uint16_t bytes = (uint16_t)((b.n + 7) / 8);
        t.len = (uint16_t)(bytes - 8 > 255 ? 255 : bytes - 8);
        memcpy(t.data, b.buf + 8, t.len);                                 // od symbolu 64 = druga polowa naglowka
        t.kbps   = kbps;
        t.devKhz = 4.8f;
    }

    inline void m20(Tx& t, uint8_t cnt, uint16_t week, uint32_t towS) {
        uint8_t fr[M20::FLEN];
        memset(fr, 0, sizeof(fr));
        fr[0] = 0x45; fr[1] = 0x20;
        p24be(fr + 0x08, (uint32_t)llround(T_ALT * 100));
        p16be(fr + 0x0B, (int)lround(T_VE * 100));
        p16be(fr + 0x0D, (int)lround(T_VN * 100));
        p24be(fr + 0x0F, towS);
        fr[0x12] = 0x11; fr[0x13] = 0x22; fr[0x14] = 0x33;
        fr[0x15] = cnt;
        p16be(fr + 0x18, (int)lround(T_VU * 100));
        p16be(fr + 0x1A, week);
        p32be(fr + 0x1C, (int32_t)llround(T_LAT * 1e6));
        p32be(fr + 0x20, (int32_t)llround(T_LON * 1e6));
        p16be(fr + 0x44, M20::check(fr, 0x44));
        Bits b;
        mFinish(t, b, fr, M20::FLEN, 9.6f);
    }

    inline void m10(Tx& t, uint8_t cnt, uint16_t week, uint32_t towMs) {
        uint8_t fr[M10::FLEN];
        memset(fr, 0, sizeof(fr));
        fr[0] = 0x64; fr[1] = 0x9F;
        const double k = 1073741824.0 / 90.0;
        p16be(fr + 0x04, (int)lround(T_VE * 200)); p16be(fr + 0x06, (int)lround(T_VN * 200)); p16be(fr + 0x08, (int)lround(T_VU * 200));
        p32be(fr + 0x0A, (int32_t)towMs);
        p32be(fr + 0x0E, (int32_t)llround(T_LAT * k)); p32be(fr + 0x12, (int32_t)llround(T_LON * k));
        p32be(fr + 0x16, (int32_t)llround(T_ALT * 1000));
        fr[0x1E] = 9; fr[0x1F] = 18;
        p16be(fr + 0x20, week);
        fr[0x5D] = 0x02; fr[0x5F] = 0x93; fr[0x60] = 0x39; fr[0x61] = 0x30;
        fr[0x62] = cnt;
        p16be(fr + 0x63, M20::check(fr, 0x63));
        Bits b;
        mFinish(t, b, fr, M10::FLEN, 9.615f);
    }

    // DFM: Hamming(8,4) (bity 0-3 dane), przeplot L kodow, Manchester "01" = 1
    inline void dfmBlock(Bits& b, const uint8_t* nib, int L) {
        uint8_t code[13][8];
        for (int i = 0; i < L; i++) {
            uint8_t m0 = nib[i] >> 3 & 1, m1 = nib[i] >> 2 & 1, m2 = nib[i] >> 1 & 1, m3 = nib[i] & 1;
            uint8_t c[8] = {m0, m1, m2, m3, (uint8_t)(m1 ^ m2 ^ m3), (uint8_t)(m0 ^ m2 ^ m3), (uint8_t)(m0 ^ m1 ^ m3), (uint8_t)(m0 ^ m1 ^ m2)};
            memcpy(code[i], c, 8);
        }
        for (int j = 0; j < 8; j++)
            for (int i = 0; i < L; i++) {
                b.put(!code[i][j]);
                b.put(code[i][j]);
            }
    }

    inline void setNibs(uint8_t* n, int k, int cnt, uint32_t v) {
        for (int i = cnt - 1; i >= 0; i--, v >>= 4) n[k + i] = v & 0xF;
    }

    inline void dfmDat(uint8_t* n, int id, uint16_t yr, uint8_t mo, uint8_t dy, uint8_t hh, uint8_t mi, uint16_t msek) {
        memset(n, 0, 13);
        double vh = sqrt(T_VN * T_VN + T_VE * T_VE), dir = atan2(T_VE, T_VN) * 180 / M_PI;
        if (dir < 0) dir += 360;
        switch (id) {
            case 0: setNibs(n, 4, 2, 2); setNibs(n, 6, 2, 1); break;
            case 1: setNibs(n, 8, 4, msek); break;
            case 2: setNibs(n, 0, 8, (uint32_t)(int32_t)llround(T_LAT * 1e7)); setNibs(n, 8, 4, (uint16_t)(int16_t)lround(vh * 100)); break;
            case 3: setNibs(n, 0, 8, (uint32_t)(int32_t)llround(T_LON * 1e7)); setNibs(n, 8, 4, (uint16_t)lround(dir * 100)); break;
            case 4: setNibs(n, 0, 8, (uint32_t)llround(T_ALT * 100)); setNibs(n, 8, 4, (uint16_t)(int16_t)lround(T_VU * 100)); break;
            case 8: setNibs(n, 0, 3, yr); n[3] = mo; setNibs(n, 4, 4, ((uint32_t)dy << 11) | ((uint32_t)hh << 6) | mi); setNibs(n, 8, 2, 9); break;
            default: break;
        }
        n[12] = (uint8_t)id;
    }

    // 4 ramki jedna za druga: dane 2,3 / 4,1 / 8,0 / 5,6 i numer seryjny (DFM-17 23456789) w dwoch parach
    // polowek - jedno przechwycenie odbiornika daje pozycje, czas i numer
    inline void dfm(Tx& t, uint16_t yr, uint8_t mo, uint8_t dy, uint8_t hh, uint8_t mi, uint8_t ss) {
        static const int IDS[4][2] = {{2, 3}, {4, 1}, {8, 0}, {5, 6}};
        const uint32_t SN = 23456789;
        Bits b;
        b.clear();
        for (int i = 0; i < 32; i++) b.putStr("10");                       // preambula 64 symbole = slowo synchr. TX
        for (int k = 0; k < 4; k++) {
            for (int i = 15; i >= 0; i--) { uint8_t bit = (0x45CF >> i) & 1; b.put(!bit); b.put(bit); }
            uint8_t c[7];
            int hl = k & 1;
            c[0] = 0xB; c[1] = 0xC;
            setNibs(c, 2, 4, hl ? (SN & 0xFFFF) : (SN >> 16));
            c[6] = (uint8_t)hl;
            dfmBlock(b, c, 7);
            uint8_t d[13];
            for (int j = 0; j < 2; j++) {
                dfmDat(d, IDS[k][j], yr, mo, dy, hh, mi, (uint16_t)(ss * 1000));
                dfmBlock(b, d, 13);
            }
        }
        memcpy(t.sync, b.buf, 8);
        uint16_t bytes = (uint16_t)((b.n + 7) / 8);
        t.len = (uint16_t)(bytes - 8 > 255 ? 255 : bytes - 8);
        memcpy(t.data, b.buf + 8, t.len);
        t.kbps   = 5.0f;
        t.devKhz = 3.0f;
    }

}
}

#endif
