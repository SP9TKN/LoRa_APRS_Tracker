/* AX25_DEC: dekoder APRS / AX.25 z dzwieku (AFSK 1200) - opis w include/ax25_dec.h. SP9TKN 2026.
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 */

#include "ax25_dec.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#if defined(ARDUINO) || defined(ESP_PLATFORM)
    #include <esp_heap_caps.h>
    #define AX25_ALLOC(n) heap_caps_malloc((n), MALLOC_CAP_SPIRAM)     // 21.11: dzienniki miekkiej naprawy w PSRAM
    #include <esp_attr.h>
    #define AX25_HOT IRAM_ATTR          // 21.11: sciezka na kazda probke w IRAM (pamiec podreczna flash wspolna z radiem)
#else
    #define AX25_HOT
    #include <stdlib.h>
    #define AX25_ALLOC(n) malloc(n)
#endif

namespace AX25 {

    // ------------------------------------------------------------------ CRC (FCS)

    uint16_t fcs(const uint8_t* p, int n) {
        uint16_t c = 0xFFFF;
        while (n--) {
            c ^= *p++;
            for (int k = 0; k < 8; k++) c = (c & 1) ? (uint16_t)((c >> 1) ^ 0x8408) : (uint16_t)(c >> 1);
        }
        return (uint16_t)~c;
    }

    // ------------------------------------------------------------------ AX.25 -> TNC2

    static bool callOf(const uint8_t* a, char* out, int cap, bool& h) {    // 7 bajtow adresu -> "SP9TKN-8"
        char c[7];
        int n = 0;
        for (int i = 0; i < 6; i++) {
            const char ch = (char)(a[i] >> 1);
            if (ch == ' ') continue;
            if (!((ch >= 'A' && ch <= 'Z') || (ch >= '0' && ch <= '9'))) return false;   // tylko znaki znaku wywolawczego
            if (n && c[n - 1] == ' ') return false;
            c[n++] = ch;
        }
        if (!n) return false;
        c[n] = 0;
        const int ssid = (a[6] >> 1) & 0x0F;
        h = (a[6] & 0x80) != 0;
        if (ssid) snprintf(out, cap, "%s-%d", c, ssid);
        else snprintf(out, cap, "%s", c);
        return true;
    }

    bool parse(const uint8_t* b, int n, Frame& f) {
        if (n < 16 || n > MAX_FRAME) return false;
        int na = 0;
        bool end = false;
        while (!end) {                              // adresy: ostatni ma bit 0 bajtu SSID = 1
            if ((na + 1) * 7 > n || na >= 10) return false;
            end = b[na * 7 + 6] & 1;
            na++;
        }
        if (na < 2) return false;
        int p = na * 7;
        if (p >= n) return false;
        f.ctrl = b[p++];
        if ((f.ctrl & 0xEF) != 0x03) return false;  // tylko UI (APRS)
        if (p >= n) return false;
        f.pid = b[p++];
        char dst[10], src[10], dg[8][12];           // znak: do 6 + "-15" = 9 znakow
        bool h, hd[8];
        if (!callOf(b, dst, sizeof(dst), h) || !callOf(b + 7, src, sizeof(src), h)) return false;
        f.nDigi = (uint8_t)(na - 2);
        int lastH = -1, lastReal = -1;
        for (int i = 0; i < f.nDigi; i++) {
            if (!callOf(b + (i + 2) * 7, dg[i], sizeof(dg[i]), hd[i])) return false;
            if (hd[i]) {
                lastH = i;
                const bool alias = !strncmp(dg[i], "WIDE", 4) || !strncmp(dg[i], "RELAY", 5) || !strncmp(dg[i], "TRACE", 5);
                if (!alias) lastReal = i;
            }
        }
        f.via[0] = 0;                               // 21.11: kto przekazal (prawdziwy digi), alias tylko gdy innego brak
        if (lastReal >= 0) snprintf(f.via, sizeof(f.via), "%s", dg[lastReal]);
        else if (lastH >= 0) snprintf(f.via, sizeof(f.via), "%s", dg[lastH]);
        memcpy(f.raw, b, n);
        f.len = n;
        snprintf(f.src, sizeof(f.src), "%s", src);
        snprintf(f.dst, sizeof(f.dst), "%s", dst);
        int o = snprintf(f.tnc2, TNC2_MAX, "%s>%s", src, dst);
        for (int i = 0; i < f.nDigi && o < TNC2_MAX - 16; i++) o += snprintf(f.tnc2 + o, TNC2_MAX - o, ",%s%s", dg[i], i == lastH ? "*" : "");
        if (o >= TNC2_MAX - 2) return false;
        f.tnc2[o++] = ':';
        f.infoOff = o;
        const int il = n - p;
        f.infoLen = 0;
        memcpy(f.disp, f.tnc2, o);
        for (int i = 0; i < il && o < TNC2_MAX - 1; i++, o++) {
            const uint8_t c = b[p + i];
            f.tnc2[o] = (char)(c ? c : ' ');        // zero w info obcialby tekst
            f.disp[o] = (c >= 32 && c < 127) ? (char)c : '.';
            f.infoLen++;
        }
        f.tnc2[o] = 0;
        f.disp[o] = 0;
        return true;
    }

    // ------------------------------------------------------------------ HDLC

    void Hdlc::reset() {
        n = flen = nb = ones = 0;
        acc = sh = 0;
        inFrame = false;
    }

    // 21.11 (uzytkownik: "aprs 2m nie zawsze dekoduje ramke"): naprawa jak FIX_BITS w Direwolf. CRC jest liniowe:
    // przeklamany bit j zmienia FCS o staly syndrom s_j (zalezy tylko od pozycji i dlugosci), wiec roznica
    // (policzone ^ odebrane) porownana z syndromami wskazuje bit - jedno przejscie po ramce, bez liczenia CRC na probe.
    // Szum nie przechodzi: parse() sprawdza potem adresy AX.25 (znaki znakow wywolawczych, ramka UI).
    bool Hdlc::fixBits(int len) {
        const int nd = len - 2;                     // bajty danych (bez FCS)
        const uint16_t got = (uint16_t)(buf[nd] | (buf[nd + 1] << 8));
        const uint16_t r = (uint16_t)(fcs(buf, nd) ^ got);
        if (!r) return true;
        if (!(r & (r - 1))) return true;            // 1 bit w samym polu FCS - dane dobre
        for (int k = 0; k < 15; k++)
            if (r == (uint16_t)(3u << k)) return true;  // 2 sasiednie bity w polu FCS
        const int N = nd * 8;
        uint16_t s = 0x8408, sNext = 0;             // s = syndrom bitu j (od ostatniego bitu danych), sNext = bitu j + 1
        for (int j = N - 1; j >= 0; j--) {
            int fa = -1, fb = -1;
            if (s == r) fa = j;                                         // 1 bit danych
            else if (j == N - 1 && (uint16_t)(s ^ 1u) == r) fa = j;     // ostatni bit danych + 1. bit FCS
            else if (j < N - 1 && (uint16_t)(s ^ sNext) == r) {         // 2 sasiednie bity danych
                fa = j;
                fb = j + 1;
            }
            if (fa >= 0) {
                buf[fa >> 3] ^= (uint8_t)(1u << (fa & 7));
                if (fb >= 0) buf[fb >> 3] ^= (uint8_t)(1u << (fb & 7));
                const uint16_t c = fcs(buf, nd);
                if (c == got || c == (uint16_t)(got ^ 1u)) return true;     // sprawdzenie (algebra = pewnosc)
                buf[fa >> 3] ^= (uint8_t)(1u << (fa & 7));                  // cofnij (nie powinno sie zdarzyc)
                if (fb >= 0) buf[fb >> 3] ^= (uint8_t)(1u << (fb & 7));
                return false;
            }
            sNext = s;
            s = (s & 1) ? (uint16_t)((s >> 1) ^ 0x8408) : (uint16_t)(s >> 1);   // syndrom bitu j - 1
        }
        return false;
    }

    void Hdlc::startAfterFlag() {
        inFrame = true;
        n = nb = ones = 0;
        acc = 0;
        sh = 0x7E;
        flagSeen = lastBad = false;
    }

    AX25_HOT bool Hdlc::pushBit(uint8_t b) {
        flagSeen = false;
        lastBad = false;
        lastFixed = false;
        sh = (uint8_t)((sh >> 1) | (b << 7));
        if (sh == 0x7E) {                           // flaga: koniec poprzedniej ramki / poczatek nastepnej
            bool ok = false;
            if (inFrame && nb == 7 && n >= 18) {    // 7 bitow flagi weszlo juz jako dane - ramka konczy sie na bajcie
                const uint16_t got = (uint16_t)(buf[n - 2] | (buf[n - 1] << 8));
                if (fcs(buf, n - 2) == got) {
                    flen = n - 2;
                    ok = true;
                } else if (!noFix && fixBits(n)) {  // 21.11: 1 bit albo 2 sasiednie (jeden zly ton po NRZI = 2 bity)
                    flen = n - 2;
                    ok = true;
                    fixed++;
                    lastFixed = true;
                } else {
                    crcBad++;
                    if (n > badLen) badLen = n;
                    lastBad = true;
                    lastBadN = n;
                }
            }
            inFrame = true;
            n = nb = ones = 0;
            acc = 0;
            flagSeen = true;
            return ok;
        }
        if (!inFrame) return false;
        if (b) {
            if (++ones >= 7) {                      // przerwanie (abort) / szum
                inFrame = false;
                return false;
            }
        } else {
            if (ones == 5) {                        // zero wstawione po 5 jedynkach - pominac
                ones = 0;
                return false;
            }
            ones = 0;
        }
        acc = (uint8_t)((acc >> 1) | (b << 7));
        if (++nb == 8) {
            if (n < (int)sizeof(buf)) buf[n++] = acc;
            else inFrame = false;
            nb = 0;
        }
        return false;
    }

    // ------------------------------------------------------------------ demodulator AFSK 1200

    static inline float frsqrt(float x) {           // 21.11: szybki odwrotny pierwiastek (+ krok Newtona, blad ~0,2 %)
        union { float f; uint32_t i; } u;
        u.f = x;
        u.i = 0x5f3759dfu - (u.i >> 1);
        float r = u.f;
        r = r * (1.5f - 0.5f * x * r * r);
        return r;
    }

    static inline float fsqrt(float x) { return x > 0.0f ? x * frsqrt(x) : 0.0f; }

    // ------------------------------------------------------------------ korelator przesuwny (21.11)

    void Slide::init(float fs, int len) {
        L = len < 4 ? 4 : (len > LMAX ? LMAX : len);
        for (int t = 0; t < 2; t++) {
            const float w = 2.0f * (float)M_PI * (t ? 2200.0f : 1200.0f) / fs;
            wc[t] = cosf(w);
            ws[t] = -sinf(w);                       // e^(-j w)
            pc[t] = 1;
            ps[t] = 0;
            I[t] = Q[t] = 0;
            for (int j = 0; j < LMAX; j++) rc[t][j] = rs[t][j] = 0;
        }
        p = 0;
        cnt = 0;
    }

    AX25_HOT void Slide::push(float y, float& e1, float& e2) {
        for (int t = 0; t < 2; t++) {
            const float c = y * pc[t], s = y * ps[t];
            I[t] += c - rc[t][p];
            Q[t] += s - rs[t][p];
            rc[t][p] = c;
            rs[t][p] = s;
            const float nc = pc[t] * wc[t] - ps[t] * ws[t];
            ps[t] = pc[t] * ws[t] + ps[t] * wc[t];
            pc[t] = nc;
        }
        if (++p >= L) p = 0;
        if (++cnt >= 2048) {                        // sumy od nowa (bez narastania bledu zaokraglen), |wskaz| = 1
            cnt = 0;
            for (int t = 0; t < 2; t++) {
                float a = 0, b = 0;
                for (int j = 0; j < L; j++) {
                    a += rc[t][j];
                    b += rs[t][j];
                }
                I[t] = a;
                Q[t] = b;
                const float m = frsqrt(pc[t] * pc[t] + ps[t] * ps[t]);
                pc[t] *= m;
                ps[t] *= m;
            }
        }
        e1 = I[0] * I[0] + Q[0] * Q[0];
        e2 = I[1] * I[1] + Q[1] * Q[1];
    }

    static void biquad(float fs, float fc, bool high, float& b0, float& b1, float& b2, float& a1, float& a2) {
        const float w = 2.0f * (float)M_PI * fc / fs, cw = cosf(w), al = sinf(w) / (2.0f * 0.7071f), a0 = 1.0f + al;
        if (high) {
            b0 = (1.0f + cw) / 2.0f / a0;
            b1 = -(1.0f + cw) / a0;
        } else {
            b0 = (1.0f - cw) / 2.0f / a0;
            b1 = (1.0f - cw) / a0;
        }
        b2 = b0;
        a1 = -2.0f * cw / a0;
        a2 = (1.0f - al) / a0;
    }

    void Demod::init(float fs, float spaceGain) {
        L = (int)lroundf(fs / 1200.0f);             // okno 1 bitu
        sl.init(fs, L);
        gSpace = spaceGain;
        g2 = spaceGain * spaceGain;
        biquad(fs, 600.0f, true, hb0, hb1, hb2, ha1, ha2);
        biquad(fs, 2800.0f, false, lb0, lb1, lb2, la1, la2);
        hx1 = hx2 = hy1 = hy2 = lx1 = lx2 = ly1 = ly2 = 0;
        step = (int32_t)(uint32_t)llroundf(4294967296.0f * 1200.0f / fs);
        pll = 0;
        lastD = 0;
        lastTone = 0;
        locked = false;
        goodBits = 0;
        lvl = 0;
    }

    bool Demod::sample(float x, uint8_t& bitOut) {
        float em, es;
        front(x, em, es);
        return decide(em, es, bitOut);
    }

    AX25_HOT void Demod::front(float x, float& em, float& es) {
        float y = hb0 * x + hb1 * hx1 + hb2 * hx2 - ha1 * hy1 - ha2 * hy2;     // gornoprzepustowy 600 Hz
        hx2 = hx1;
        hx1 = x;
        hy2 = hy1;
        hy1 = y;
        float z = lb0 * y + lb1 * lx1 + lb2 * lx2 - la1 * ly1 - la2 * ly2;     // dolnoprzepustowy 2800 Hz
        lx2 = lx1;
        lx1 = y;
        ly2 = ly1;
        ly1 = z;
        lvl += (fabsf(z) - lvl) * 0.001f;
        sl.push(z, em, es);                         // 21.11: energie okna 1200 / 2200 Hz (korelator przesuwny)
    }

    AX25_HOT bool Demod::decide(float em, float es, uint8_t& bitOut) {
        const float d = em - g2 * es;               // > 0: 1200 Hz (mark); znak jak |m| - g|s| (obie strony >= 0)
        bool ready = false;
        const int32_t prev = pll;
        pll = (int32_t)((uint32_t)pll + (uint32_t)step);
        if (prev > 0 && pll < 0) {                  // srodek bitu: probka
            const uint8_t tone = d > 0 ? 1 : 0;
            bitOut = tone == lastTone ? 1 : 0;      // NRZI: bez zmiany tonu = 1
            lastTone = tone;
            ready = true;
        }
        if ((d > 0) != (lastD > 0)) {               // zmiana tonu: zegar w strone zera (zmiany na granicach bitow)
            const float q = fabsf((float)pll) / 2147483648.0f;
            if (q < 0.25f) {
                if (goodBits < 64) goodBits++;
            } else if (goodBits > 0) {
                goodBits -= 2;
            }
            locked = goodBits > 16;
            pll = (int32_t)((float)pll * (locked ? 0.74f : 0.5f));
        }
        lastD = d;
        return ready;
    }

    // ------------------------------------------------------------------ zegar bitow wariantu (21.11)

    float Pll::inertLocked = 0.85f, Pll::inertSearch = 0.5f, Pll::hyst = 0.0f;   // 21.11: 0,74 -> 0,85 i srednia 5 probek
    int   Pll::avgW = 5;                            // (pomiar: trudne syntetyczne 141 -> 171/240, nagrania T-Decka bez zmian)
    bool  Pll::center = false;

    void Pll::init(float fs) {
        step = (int32_t)(uint32_t)llroundf(4294967296.0f * 1200.0f / fs);
        pll = 0;
        lastD = 0;
        for (int i = 0; i < 8; i++) hist[i] = 0;
        hp = 0;
        st = 0;
        lastConf = 0;
        pend = -1;
        lastTone = 0;
        locked = false;
        goodBits = 0;
    }

    AX25_HOT bool Pll::decide(float d, uint8_t& bitOut) {
        bool ready = false;
        hist[hp] = d;
        hp = (hp + 1) & 7;
        const int32_t prev = pll;
        pll = (int32_t)((uint32_t)pll + (uint32_t)step);
        if (prev > 0 && pll < 0) pend = center ? avgW / 2 : 0;    // srodek bitu (decyzja teraz albo po avgW/2 probkach)
        if (pend == 0) {                            // probka: srednia z avgW ostatnich (wysrodkowana wokol srodka bitu)
            pend = -1;
            float s = 0;
            for (int j = 1; j <= avgW; j++) s += hist[(hp - j) & 7];
            const uint8_t tone = s > 0 ? 1 : 0;
            lastConf = fabsf(s) / (float)avgW;
            bitOut = tone == lastTone ? 1 : 0;      // NRZI: bez zmiany tonu = 1
            lastTone = tone;
            ready = true;
        } else if (pend > 0) {
            pend--;
        }
        bool trans;                                 // zmiana tonu (z histereza: przejscie dopiero po przekroczeniu +-hyst)
        if (hyst <= 0.0f) {
            trans = (d > 0) != (lastD > 0);
        } else {
            const int8_t ns = d > hyst ? 1 : (d < -hyst ? -1 : st);
            trans = ns != st && st != 0;
            st = ns;
        }
        if (trans) {                                // zegar w strone zera (zmiany na granicach bitow)
            const float q = fabsf((float)pll) / 2147483648.0f;
            if (q < 0.25f) {
                if (goodBits < 64) goodBits++;
            } else if (goodBits > 0) {
                goodBits -= 2;
            }
            locked = goodBits > 16;
            pll = (int32_t)((float)pll * (locked ? inertLocked : inertSearch));
        }
        lastD = d;
        return ready;
    }

    // ------------------------------------------------------------------ dekoder (warianty + bez powtorzen)

    // ------------------------------------------------------------------ dyskryminator (21.11)

    void Disc::init(float fs) {
        for (int k = 0; k < 4; k++) {
            biquad(fs, k < 2 ? 900.0f : 2600.0f, k < 2, b0[k], b1[k], b2[k], a1[k], a2[k]);
            z1[k] = z2[k] = 0;
        }
        for (int j = 0; j < HN; j++) {              // Hilbert: 2/(pi m) dla nieparzystych m, okno Blackmana
            const int m = j - HN / 2;
            const float w = 0.42f - 0.5f * cosf(2.0f * (float)M_PI * j / (HN - 1)) + 0.08f * cosf(4.0f * (float)M_PI * j / (HN - 1));
            h[j] = (m & 1) ? 2.0f / ((float)M_PI * (float)m) * w : 0.0f;
            xb[j] = 0;
        }
        xp = 0;
        pi_ = pq_ = 0;
        const float th = 2.0f * (float)M_PI * 1700.0f / fs;    // srodek miedzy 1200 a 2200 Hz
        cth = cosf(th);
        sth = sinf(th);
    }

    AX25_HOT float Disc::run(float x) {
        float y = x;
        for (int k = 0; k < 4; k++) {               // pasmo 900-2600 Hz (postac transponowana II)
            const float o = b0[k] * y + z1[k];
            z1[k] = b1[k] * y - a1[k] * o + z2[k];
            z2[k] = b2[k] * y - a2[k] * o;
            y = o;
        }
        xb[xp] = y;
        float q = 0;                                // q = Hilbert(y), i = y opozniona o HN/2
        int k = xp;
        for (int j = 0; j < HN; j += 2) {           // niezerowe tylko m = j - 15 nieparzyste (j parzyste)
            q += h[j] * xb[k];
            k -= 2;
            if (k < 0) k += HN;
        }
        const int ic = (xp - HN / 2 + HN) % HN;
        const float i = xb[ic];
        if (++xp >= HN) xp = 0;
        const float wr = i * pi_ + q * pq_;         // z * conj(z poprzedniej) = |z||z'| e^(j dfi)
        const float wi = q * pi_ - i * pq_;
        pi_ = i;
        pq_ = q;
        const float re = wr * cth + wi * sth;       // obrot o -fi(1700 Hz)
        const float im = wi * cth - wr * sth;
        const float m2 = re * re + im * im;
        return m2 > 1e-24f ? im * frsqrt(m2) : 0.0f;   // 21.11: bez dzielenia i sqrtf
    }

    // ------------------------------------------------------------------ AGC tonow (styl Direwolf, 21.11)

    void AgcFront::init(float fs) {
        L = (int)lroundf(fs / 1200.0f * 1.2f);      // okno 1,2 bitu (pomiar: lepiej niz 1 i 1,6 bitu)
        sl.init(fs, L);
        for (int k = 0; k < 4; k++) {
            biquad(fs, k < 2 ? 900.0f : 2500.0f, k < 2, b0[k], b1[k], b2[k], a1[k], a2[k]);
            z1[k] = z2[k] = 0;
        }
        biquad(fs, 1000.0f, false, lb0, lb1, lb2, la1, la2);
        mz1 = mz2 = sz1 = sz2 = 0;
        mPk = sPk = 0;
        mVl = sVl = 0;
        att = 0.70f;
        dcy = 0.00025f * 16000.0f / fs;             // zanik jak przy 16 kHz (inne fs - proporcjonalnie)
    }

    static inline void agcStep(float in, float& pk, float& vl, float att, float dcy, float& num, float& rng) {
        pk = in >= pk ? in * att + pk * (1.0f - att) : in * dcy + pk * (1.0f - dcy);
        vl = in <= vl ? in * att + vl * (1.0f - att) : in * dcy + vl * (1.0f - dcy);
        const float x = in < vl ? vl : (in > pk ? pk : in);
        rng = pk - vl;                              // znormalizowana = num / rng (dzielenie niepotrzebne - liczy sie znak)
        num = x - 0.5f * (pk + vl);
    }

    AX25_HOT void AgcFront::run(float x, float& mNum, float& mRng, float& sNum, float& sRng) {
        float y = x;
        for (int k = 0; k < 4; k++) {               // pasmo 900-2500 Hz
            const float o = b0[k] * y + z1[k];
            z1[k] = b1[k] * y - a1[k] * o + z2[k];
            z2[k] = b2[k] * y - a2[k] * o;
            y = o;
        }
        lvl += (fabsf(y) - lvl) * 0.001f;
        float e1, e2;
        sl.push(y, e1, e2);
        const float ma = fsqrt(e1), sa = fsqrt(e2);
        const float mo = lb0 * ma + mz1;            // filtr amplitud 1000 Hz
        mz1 = lb1 * ma - la1 * mo + mz2;
        mz2 = lb2 * ma - la2 * mo;
        const float so = lb0 * sa + sz1;
        sz1 = lb1 * sa - la1 * so + sz2;
        sz2 = lb2 * sa - la2 * so;
        agcStep(mo, mPk, mVl, att, dcy, mNum, mRng);
        agcStep(so, sPk, sVl, att, dcy, sNum, sRng);
    }

    void Decoder::init(float fs_, FrameCb cb_, void* user_) {
        fs = fs_;
        cb = cb_;
        user = user_;
        for (int v = 0; v < NT; v++) {
            pl[v].init(fs);
            hd[v].reset();
        }
        agcf.init(fs);
        for (int v = 0; v < NT; v++) {              // 21.11: dzienniki miekkiej naprawy (PSRAM na T-Decku)
            if (!stone[v]) stone[v] = (uint8_t*)AX25_ALLOC(SOFT_MAX);
            if (!sconf[v]) sconf[v] = (uint8_t*)AX25_ALLOC(SOFT_MAX);
            sn[v] = 0;
        }
        tmpH.noFix = true;
        softFixed = 0;
        frames = dupes = 0;
        nSamp = 0;
        memset(lastFcs, 0, sizeof(lastFcs));
        memset(lastAt, 0, sizeof(lastAt));
    }

    uint32_t Decoder::crcBad() const {
        uint32_t s = 0;
        for (int v = 0; v < NT; v++) s += hd[v].crcBad;
        return s;
    }

    int Decoder::takeBadLen() {
        int m = 0;
        for (int v = 0; v < NT; v++) {
            if (hd[v].badLen > m) m = hd[v].badLen;
            hd[v].badLen = 0;
        }
        return m;
    }

    bool Decoder::receiving() const {
        for (int v = 0; v < NT; v++)
            if (hd[v].busy()) return true;
        return false;
    }

    uint32_t Decoder::fixedN() const {
        uint32_t s = 0;
        for (int v = 0; v < NT; v++) s += hd[v].fixed;
        return s;
    }

    AX25_HOT void Decoder::sampleOne(float x) {
        nSamp++;
        float mNum, mRng, sNum, sRng;
        agcf.run(x, mNum, mRng, sNum, sRng);        // 21.11: AGC tonow (Direwolf) - jeden tor dla wszystkich progow
        static const float SG[NA] = {1.0f, 1.41f, 0.71f, 2.0f, 0.5f};
        const float inv = (mRng > 0.0f && sRng > 0.0f) ? 1.0f / (mRng * sRng) : 0.0f;   // 21.11: decyzja znormalizowana
        for (int v = 0; v < NT; v++) {
            if (!((varMask >> v) & 1u)) continue;
            const float g = SG[v];                  // znak (mNum/mRng - g sNum/sRng) bez dzielenia
            float dv;
            if (inv > 0.0f) dv = (mNum * sRng - g * sNum * mRng) * inv;     // = mN - g sN (ok. -1..1)
            else if (mRng > 0.0f) dv = mNum / mRng;
            else if (sRng > 0.0f) dv = -sNum / sRng;
            else dv = 0.0f;
            uint8_t b;
            if (!pl[v].decide(dv, b)) continue;
            const bool logOk = stone[v] && sconf[v];
            if (logOk && sn[v] < SOFT_MAX) {        // 21.11: ton i pewnosc decyzji (miekka naprawa)
                stone[v][sn[v]] = pl[v].tone();
                const float cf = pl[v].conf();
                sconf[v][sn[v]] = (uint8_t)(cf >= 1.0f ? 255.0f : cf * 255.0f);
                sn[v]++;
            }
            const bool got = hd[v].pushBit(b);
            if (hd[v].flagSeen) {
                if (!got && hd[v].lastBad && logOk && sn[v] < SOFT_MAX &&
                    (frames == 0 || nSamp - lastAt[0] > (uint32_t)(fs * 0.3f)))   // ta transmisja juz zlozona - bez prob
                    softRepair(v);
                if (logOk) {                        // nowa ramka: odniesienie NRZI = ton ostatniego bitu flagi
                    stone[v][0] = pl[v].tone();
                    sconf[v][0] = 255;
                    sn[v] = 1;
                }
            }
            if (got) deliver(hd[v].frame(), hd[v].frameLen(), v, hd[v].lastFixed);
        }
    }

    // 21.11: tresc ramki po naprawie (jak SANITY w Direwolf): znacznik typu APRS na poczatku, tylko ASCII (Mic-E 0x1C-0x7F)
    static bool saneInfo(const Frame& f) {
        if (f.infoLen < 1) return false;
        const uint8_t t = (uint8_t)f.tnc2[f.infoOff];
        if (!strchr("!\"#$%&'()*+,./:;<=>?@T[\\]_`{}~", (int)t)) return false;
        for (int i = 0; i < f.infoLen; i++) {
            const uint8_t c = (uint8_t)f.tnc2[f.infoOff + i];
            if (c < 0x1C || c > 0x7F) return false;
        }
        return true;
    }

    bool Decoder::deliver(const uint8_t* fb, int fl, int v, bool repaired) {   // true = ramka AX.25 (nowa albo powtorzenie)
        const uint16_t key = fcs(fb, fl);
        for (int k = 0; k < 8; k++)                 // ta sama ramka z innego wariantu (do 1 s)
            if (lastFcs[k] == key && nSamp - lastAt[k] < (uint32_t)fs) {
                dupes++;
                return true;
            }
        if (!parse(fb, fl, fr)) return false;
        if (repaired && !saneInfo(fr)) return false;    // 21.11: naprawa musi dac sensowna ramke APRS
        for (int k = 7; k > 0; k--) {
            lastFcs[k] = lastFcs[k - 1];
            lastAt[k] = lastAt[k - 1];
        }
        lastFcs[0] = key;
        lastAt[0] = nSamp;
        fr.variant = (uint8_t)v;
        frames++;
        if (cb) cb(fr, user);
        return true;
    }

    // 21.11 (uzytkownik: "dopracuj dekoder, zapas bitow"): miekka naprawa - odwrocenie 1-3 najmniej pewnych tonow
    // (z 12 najslabszych) i dekodowanie od nowa; tylko dobre CRC + poprawne adresy AX.25 (parse).
    bool Decoder::softRepair(int v) {
        const int m = sn[v];                        // [0] = ton flagi, [1..m-1] = bity ramki + 8 bitow flagi koncowej
        if (m < 18 * 8 + 9 || m >= SOFT_MAX) return false;
        uint8_t* T = stone[v];
        const uint8_t* C = sconf[v];
        const int K = softK < 4 ? 4 : (softK > 24 ? 24 : softK);
        int pos[24];
        uint8_t pc[24];
        int kn = 0;
        for (int k = 1; k <= m - 9; k++) {          // K najmniej pewnych (bez flagi koncowej)
            const uint8_t c = C[k];
            if (kn == K && c >= pc[K - 1]) continue;
            int i = kn < K ? kn++ : K - 1;
            while (i > 0 && pc[i - 1] > c) {
                pc[i] = pc[i - 1];
                pos[i] = pos[i - 1];
                i--;
            }
            pc[i] = c;
            pos[i] = k;
        }
        auto tryNow = [&]() -> bool {               // dekodowanie tonow T od nowa (po fladze), ramka konczy sie na koncu
            tmpH.startAfterFlag();
            for (int k = 1; k < m; k++) {
                const uint8_t bit = T[k] == T[k - 1] ? 1 : 0;
                const bool g = tmpH.pushBit(bit);
                if (tmpH.flagSeen) {
                    if (k != m - 1 || !g) return false;     // flaga w srodku albo zly CRC
                    if (tmpH.frameLen() != hd[v].lastBadN - 2) return false;   // 21.11: ta sama dlugosc co oryginal
                    return deliver(tmpH.frame(), tmpH.frameLen(), v, true);
                }
            }
            return false;
        };
        for (int a = 0; a < kn; a++) {              // 1 ton
            T[pos[a]] ^= 1;
            const bool ok = tryNow();
            T[pos[a]] ^= 1;
            if (ok) {
                softFixed++;
                return true;
            }
        }
        for (int a = 0; a < kn; a++)                // 2 tony
            for (int b2 = a + 1; b2 < kn; b2++) {
                T[pos[a]] ^= 1;
                T[pos[b2]] ^= 1;
                const bool ok = tryNow();
                T[pos[a]] ^= 1;
                T[pos[b2]] ^= 1;
                if (ok) {
                    softFixed++;
                    return true;
                }
            }
        for (int a = 0; a < kn; a++)                // 3 tony
            for (int b2 = a + 1; b2 < kn; b2++)
                for (int c2 = b2 + 1; c2 < kn; c2++) {
                    T[pos[a]] ^= 1;
                    T[pos[b2]] ^= 1;
                    T[pos[c2]] ^= 1;
                    const bool ok = tryNow();
                    T[pos[a]] ^= 1;
                    T[pos[b2]] ^= 1;
                    T[pos[c2]] ^= 1;
                    if (ok) {
                        softFixed++;
                        return true;
                    }
                }
        return false;
    }

    AX25_HOT void Decoder::feed(const int16_t* x, int n) {
        for (int i = 0; i < n; i++) sampleOne((float)x[i]);
    }

    AX25_HOT void Decoder::feedf(const float* x, int n) {
        for (int i = 0; i < n; i++) sampleOne(x[i]);
    }

}
