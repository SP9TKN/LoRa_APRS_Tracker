/* KML: dekoder KML, zapis TRS1 i generator KML - SP9TKN 2026. Opis: include/kml_parse.h
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 */

#include "kml_parse.h"
#include <string.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#ifndef M_PI
    #define M_PI 3.14159265358979323846
#endif

namespace KML {

    static void* dAlloc(size_t n) { return malloc(n); }
    static void* dRealloc(void* p, size_t n) { return realloc(p, n); }
    static void  dFree(void* p) { free(p); }
    static AllocFn   aF = dAlloc;
    static ReallocFn rF = dRealloc;
    static FreeFn    fF = dFree;

    void setAlloc(AllocFn a, ReallocFn r, FreeFn f) {
        aF = a ? a : dAlloc;
        rF = r ? r : dRealloc;
        fF = f ? f : dFree;
    }

    // ------------------------------------------------------------------ pamiec trasy

    void clear(Route& r) {
        if (r.p) fF(r.p);
        for (int k = 0; k < EX_MAX; k++) {
            if (r.ex[k]) fF(r.ex[k]);
            r.ex[k] = nullptr;
            r.exName[k][0] = 0;
            r.exDec[k] = 0;
        }
        if (r.w) fF(r.w);
        r.p = nullptr; r.n = r.cap = 0;
        r.w = nullptr; r.nW = r.capW = 0;
        r.nEx = 0;
        r.name[0] = 0;
        r.relTime = false;
        r.spdSrc = 0;
        r.created = 0;
        r.tracks = r.lines = r.points = r.skipped = r.decimated = 0;
    }

    bool reserve(Route& r, int n) {
        if (n <= r.cap) return true;
        int nc = r.cap + r.cap / 2 + 256;
        if (nc < n) nc = n;
        Pt* np = (Pt*)rF(r.p, (size_t)nc * sizeof(Pt));
        if (!np) return false;
        r.p = np;
        for (int k = 0; k < r.nEx; k++) {
            float* ne = (float*)rF(r.ex[k], (size_t)nc * sizeof(float));
            if (!ne) return false;
            r.ex[k] = ne;
        }
        r.cap = nc;
        return true;
    }

    static bool push(Route& r, const Pt& p) {
        if (r.n >= r.cap && !reserve(r, r.n + 1)) return false;
        r.p[r.n] = p;
        for (int k = 0; k < r.nEx; k++) r.ex[k][r.n] = NAN;
        r.n++;
        return true;
    }

    int addEx(Route& r, const char* name, uint8_t dec) {
        if (r.nEx >= EX_MAX) return -1;
        const int c = r.cap > 0 ? r.cap : 1;
        float* e = (float*)aF((size_t)c * sizeof(float));
        if (!e) return -1;
        for (int i = 0; i < c; i++) e[i] = NAN;
        const int k = r.nEx++;
        r.ex[k] = e;
        strncpy(r.exName[k], name, EXN_LEN - 1);
        r.exName[k][EXN_LEN - 1] = 0;
        r.exDec[k] = dec > 3 ? 3 : dec;
        return k;
    }

    static bool pushW(Route& r, const Wpt& w) {
        if (r.nW >= r.capW) {
            const int nc = r.capW ? r.capW * 2 : 32;
            Wpt* nw = (Wpt*)rF(r.w, (size_t)nc * sizeof(Wpt));
            if (!nw) return false;
            r.w = nw;
            r.capW = nc;
        }
        r.w[r.nW++] = w;
        return true;
    }

    void decimate(Route& r, int maxPts) {
        if (maxPts < 2 || r.n <= maxPts) return;
        const int k = (r.n + maxPts - 1) / maxPts;
        int o = 0;
        for (int i = 0; i < r.n; i++) {
            const bool keep = (i % k) == 0 || (r.p[i].fl & F_SEG) || i == r.n - 1 ||
                              (i + 1 < r.n && (r.p[i + 1].fl & F_SEG));          // koniec odcinka tez
            if (!keep) continue;
            r.p[o] = r.p[i];
            for (int e = 0; e < r.nEx; e++) r.ex[e][o] = r.ex[e][i];
            o++;
        }
        r.decimated += r.n - o;
        r.n = o;
    }

    // ------------------------------------------------------------------ czas ISO 8601

    static int64_t daysFromCivil(int y, unsigned m, unsigned d) {     // H. Hinnant
        y -= m <= 2;
        const int64_t era = (y >= 0 ? y : y - 399) / 400;
        const unsigned yoe = (unsigned)(y - era * 400);
        const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
        const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
        return era * 146097 + (int64_t)doe - 719468;
    }

    static bool rdInt(const char*& p, const char* e, int digits, int& v) {
        v = 0;
        for (int i = 0; i < digits; i++) {
            if (p >= e || *p < '0' || *p > '9') return false;
            v = v * 10 + (*p++ - '0');
        }
        return true;
    }

    uint32_t isoToEpoch(const char* s, const char* e) {
        while (s < e && (*s == ' ' || *s == '\t' || *s == '\r' || *s == '\n')) s++;
        int Y = 0, M = 1, D = 1, h = 0, mi = 0, se = 0;
        const char* p = s;
        if (!rdInt(p, e, 4, Y)) return 0;
        if (p < e && *p == '-') {
            p++;
            if (!rdInt(p, e, 2, M)) return 0;
            if (p < e && *p == '-') {
                p++;
                if (!rdInt(p, e, 2, D)) return 0;
            }
        }
        int tz = 0;                                     // przesuniecie strefy [s]
        if (p < e && (*p == 'T' || *p == ' ')) {
            p++;
            if (!rdInt(p, e, 2, h)) return 0;
            if (p < e && *p == ':') { p++; if (!rdInt(p, e, 2, mi)) return 0; }
            if (p < e && *p == ':') { p++; if (!rdInt(p, e, 2, se)) return 0; }
            if (p < e && (*p == '.' || *p == ',')) {    // ulamki sekundy: pomijane
                p++;
                while (p < e && *p >= '0' && *p <= '9') p++;
            }
            if (p < e && (*p == '+' || *p == '-')) {
                const int sg = *p == '-' ? -1 : 1;
                p++;
                int th = 0, tm = 0;
                if (!rdInt(p, e, 2, th)) return 0;
                if (p < e && *p == ':') p++;
                if (p < e && *p >= '0' && *p <= '9') rdInt(p, e, 2, tm);
                tz = sg * (th * 3600 + tm * 60);
            }
        }
        if (Y < 1971 || Y > 2105 || M < 1 || M > 12 || D < 1 || D > 31 || h > 23 || mi > 59 || se > 60) return 0;
        const int64_t t = daysFromCivil(Y, (unsigned)M, (unsigned)D) * 86400LL + h * 3600 + mi * 60 + se - tz;
        return t > 0 && t < 0xFFFFFFFFLL ? (uint32_t)t : 0;
    }

    void epochToIso(uint32_t t, char* out) {
        int64_t z = t / 86400;
        const uint32_t sod = t % 86400;
        z += 719468;                                    // H. Hinnant civil_from_days
        const int64_t era = (z >= 0 ? z : z - 146096) / 146097;
        const unsigned doe = (unsigned)(z - era * 146097);
        const unsigned yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
        int y = (int)(yoe + era * 400);
        const unsigned doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
        const unsigned mp = (5 * doy + 2) / 153;
        const unsigned d = doy - (153 * mp + 2) / 5 + 1;
        const unsigned m = mp < 10 ? mp + 3 : mp - 9;
        if (m <= 2) y++;
        char tmp[48];                                   // bufor z zapasem (kompilator liczy najgorszy przypadek)
        snprintf(tmp, sizeof(tmp), "%04d-%02u-%02uT%02u:%02u:%02uZ", y % 10000, m % 100, d % 100, (unsigned)(sod / 3600) % 100,
                 (unsigned)(sod / 60 % 60), (unsigned)(sod % 60));
        memcpy(out, tmp, 20);
        out[20] = 0;
    }

    // ------------------------------------------------------------------ geometria

    double distM(const Pt& a, const Pt& b) {
        const double la1 = a.la * 1e-6 * M_PI / 180.0, la2 = b.la * 1e-6 * M_PI / 180.0;
        const double dla = la2 - la1, dlo = (b.lo - a.lo) * 1e-6 * M_PI / 180.0;
        const double s = sin(dla / 2), q = sin(dlo / 2);
        const double h = s * s + cos(la1) * cos(la2) * q * q;
        return 2.0 * 6371008.8 * asin(sqrt(h < 1.0 ? h : 1.0));
    }

    double bearing(const Pt& a, const Pt& b) {
        const double la1 = a.la * 1e-6 * M_PI / 180.0, la2 = b.la * 1e-6 * M_PI / 180.0;
        const double dlo = (b.lo - a.lo) * 1e-6 * M_PI / 180.0;
        const double y = sin(dlo) * cos(la2), x = cos(la1) * sin(la2) - sin(la1) * cos(la2) * cos(dlo);
        double d = atan2(y, x) * 180.0 / M_PI;
        return d < 0 ? d + 360.0 : d;
    }

    // ------------------------------------------------------------------ dekoder

    // liczba z tekstu (bez strtod: nie wyjdzie poza bufor, niezalezne od ustawien jezyka)
    static bool rdNum(const char*& p, const char* e, double& v) {
        while (p < e && (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n')) p++;
        if (p >= e) return false;
        const char* s = p;
        bool neg = false;
        if (*p == '-' || *p == '+') { neg = *p == '-'; p++; }
        double x = 0;
        int nd = 0;
        while (p < e && *p >= '0' && *p <= '9') { x = x * 10 + (*p++ - '0'); nd++; }
        if (p < e && *p == '.') {
            p++;
            double f = 0.1;
            while (p < e && *p >= '0' && *p <= '9') { x += (*p++ - '0') * f; f *= 0.1; nd++; }
        }
        if (!nd) { p = s; return false; }
        if (p < e && (*p == 'e' || *p == 'E')) {
            const char* q = p + 1;
            bool en = false;
            if (q < e && (*q == '-' || *q == '+')) { en = *q == '-'; q++; }
            int ex = 0, ed = 0;
            while (q < e && *q >= '0' && *q <= '9') { ex = ex * 10 + (*q++ - '0'); ed++; }
            if (ed) { p = q; x *= pow(10.0, en ? -ex : ex); }
        }
        v = neg ? -x : x;
        return true;
    }

    enum El : uint8_t { E_OTHER, E_DOC, E_FOLDER, E_PM, E_NAME, E_DESC, E_POINT, E_LINE, E_RING, E_COORDS, E_TRACK,
                        E_WHEN, E_GXCOORD, E_SAD, E_GXVALUE, E_DATA, E_VALUE, E_TS, E_SIMPLEDATA, E_SPAN, E_BEGIN };

    static uint16_t hashName(const char* s, const char* e) {
        uint32_t h = 2166136261u;
        while (s < e) h = (h ^ (uint8_t)*s++) * 16777619u;
        return (uint16_t)(h ^ (h >> 16));
    }

    static bool eqn(const char* s, const char* e, const char* lit) {
        const size_t n = strlen(lit);
        return (size_t)(e - s) == n && !memcmp(s, lit, n);
    }

    static bool ieqPart(const char* a, const char* lit) {          // lit (male litery) zawarte w a (bez wielkosci)
        const size_t n = strlen(lit), m = strlen(a);
        for (size_t i = 0; i + n <= m; i++) {
            size_t k = 0;
            while (k < n) {
                char c = a[i + k];
                if (c >= 'A' && c <= 'Z') c = (char)(c - 'A' + 'a');
                if (c != lit[k]) break;
                k++;
            }
            if (k == n) return true;
        }
        return false;
    }

    static El elOf(const char* s, const char* e, const char* parentName = nullptr) {
        (void)parentName;
        if (eqn(s, e, "Document")) return E_DOC;
        if (eqn(s, e, "Folder")) return E_FOLDER;
        if (eqn(s, e, "Placemark")) return E_PM;
        if (eqn(s, e, "name")) return E_NAME;
        if (eqn(s, e, "description")) return E_DESC;
        if (eqn(s, e, "Point")) return E_POINT;
        if (eqn(s, e, "LineString")) return E_LINE;
        if (eqn(s, e, "LinearRing")) return E_RING;
        if (eqn(s, e, "coordinates")) return E_COORDS;
        if (eqn(s, e, "Track")) return E_TRACK;
        if (eqn(s, e, "when")) return E_WHEN;
        if (eqn(s, e, "coord")) return E_GXCOORD;
        if (eqn(s, e, "SimpleArrayData")) return E_SAD;
        if (eqn(s, e, "value")) return E_GXVALUE;       // gx:value albo Data/value - rozroznia rodzic
        if (eqn(s, e, "Data")) return E_DATA;
        if (eqn(s, e, "TimeStamp")) return E_TS;
        if (eqn(s, e, "SimpleData")) return E_SIMPLEDATA;
        if (eqn(s, e, "TimeSpan")) return E_SPAN;
        if (eqn(s, e, "begin")) return E_BEGIN;
        return E_OTHER;
    }

    // tekst: encje, CDATA, znaczniki HTML (opisy) -> UTF-8 bez nadmiaru spacji
    static void putUtf8(char*& o, char* oe, uint32_t c) {
        if (c < 0x80) { if (o < oe) *o++ = (char)c; }
        else if (c < 0x800) { if (o + 1 < oe) { *o++ = (char)(0xC0 | (c >> 6)); *o++ = (char)(0x80 | (c & 63)); } }
        else if (c < 0x10000) { if (o + 2 < oe) { *o++ = (char)(0xE0 | (c >> 12)); *o++ = (char)(0x80 | ((c >> 6) & 63)); *o++ = (char)(0x80 | (c & 63)); } }
        else if (o + 3 < oe) { *o++ = (char)(0xF0 | (c >> 18)); *o++ = (char)(0x80 | ((c >> 12) & 63)); *o++ = (char)(0x80 | ((c >> 6) & 63)); *o++ = (char)(0x80 | (c & 63)); }
    }

    static void cleanText(const char* s, const char* e, char* out, size_t cap, bool stripTags) {
        char* o = out;
        char* oe = out + cap - 1;
        bool sp = true;                                  // poprzedni znak = odstep (bez spacji na poczatku)
        while (s < e && o < oe) {
            if (e - s >= 9 && !memcmp(s, "<![CDATA[", 9)) {     // CDATA: tresc doslownie (dalej tez bez HTML)
                s += 9;
                const char* q = s;
                while (q + 2 < e && memcmp(q, "]]>", 3)) q++;
                char tmp[WD_LEN * 2];
                size_t n = 0;
                bool inTag = false;
                for (const char* c = s; c < q && n < sizeof(tmp) - 1; c++) {
                    if (stripTags && *c == '<') { inTag = true; tmp[n++] = ' '; continue; }
                    if (inTag) { if (*c == '>') inTag = false; continue; }
                    tmp[n++] = *c;
                }
                for (size_t i = 0; i < n && o < oe; i++) {
                    const char c = tmp[i];
                    const bool ws = c == ' ' || c == '\t' || c == '\r' || c == '\n';
                    if (ws) { if (!sp) { *o++ = ' '; sp = true; } }
                    else { *o++ = c; sp = false; }
                }
                s = q + 3 <= e ? q + 3 : e;
                continue;
            }
            char c = *s;
            if (c == '<') {                              // znacznik HTML w tekscie (niezgodny XML) - pomijam
                while (s < e && *s != '>') s++;
                if (s < e) s++;
                if (!sp) { *o++ = ' '; sp = true; }
                continue;
            }
            if (c == '&') {
                const char* q = s + 1;
                while (q < e && q - s < 10 && *q != ';') q++;
                if (q < e && *q == ';') {
                    uint32_t cp = 0;
                    if (eqn(s + 1, q, "amp")) cp = '&';
                    else if (eqn(s + 1, q, "lt")) cp = '<';
                    else if (eqn(s + 1, q, "gt")) cp = '>';
                    else if (eqn(s + 1, q, "quot")) cp = '"';
                    else if (eqn(s + 1, q, "apos")) cp = '\'';
                    else if (eqn(s + 1, q, "nbsp")) cp = ' ';
                    else if (s[1] == '#') {
                        const bool hx = s[2] == 'x' || s[2] == 'X';
                        for (const char* d = s + (hx ? 3 : 2); d < q; d++) {
                            const char ch = *d;
                            const int v = ch >= '0' && ch <= '9' ? ch - '0' : (hx && ch >= 'a' && ch <= 'f' ? ch - 'a' + 10 :
                                          (hx && ch >= 'A' && ch <= 'F' ? ch - 'A' + 10 : -1));
                            if (v < 0) break;
                            cp = cp * (hx ? 16 : 10) + v;
                        }
                    }
                    if (cp) {
                        if (cp == '<' && stripTags) {    // &lt;b&gt; w opisie = HTML: pomijam do &gt;
                            const char* g = q;
                            while (g + 3 < e && memcmp(g, "&gt;", 4)) g++;
                            if (g + 3 < e) { s = g + 4; if (!sp) { *o++ = ' '; sp = true; } continue; }
                        }
                        if (cp == ' ' || cp == '\n' || cp == '\t') { if (!sp) { *o++ = ' '; sp = true; } }
                        else { putUtf8(o, oe, cp); sp = false; }
                        s = q + 1;
                        continue;
                    }
                }
            }
            const bool ws = c == ' ' || c == '\t' || c == '\r' || c == '\n';
            if (ws) { if (!sp) { *o++ = ' '; sp = true; } }
            else { *o++ = c; sp = false; }
            s++;
        }
        while (o > out && o[-1] == ' ') o--;
        *o = 0;
    }

    enum Tgt : uint8_t { T_IGN, T_SPD, T_CRS, T_EX };

    struct Parser {
        Route&      r;
        int         maxPts;
        // stos elementow
        uint8_t     stE[64];
        uint16_t    stH[64];
        const char* stC[64];                             // poczatek tresci elementu (za '>')
        int         sd = 0;
        // biezacy Placemark
        bool        inPm = false;
        char        pmName[WN_LEN] = {}, pmDesc[WD_LEN] = {};
        uint32_t    pmT = 0;
        bool        pmPt = false, pmHasTrack = false;
        int32_t     pmLa = 0, pmLo = 0;
        int16_t     pmAlt = ALT_NONE;
        char        docName[NAME_LEN] = {};
        char        firstTrackName[NAME_LEN] = {};
        // pola Data / SimpleData punktow (logery: kazda pozycja jako Placemark)
        static const int DN = 6;
        char        dName[DN][EXN_LEN] = {};
        int         dN = 0;
        float       pmData[DN];
        char        curData[EXN_LEN] = {};
        float*      wData = nullptr;                     // [capW][DN]
        int         wDataCap = 0;
        // gx:Track
        int         trkStart = 0;
        uint32_t*   tw = nullptr;
        int         twN = 0, twCap = 0;
        Tgt         sadT = T_IGN;
        int         sadK = -1, sadI = 0;
        double      sadMax = 0;                          // najwieksza wartosc predkosci (raport)
        bool        spdName = false;                     // nazwa tablicy predkosci (km/h / m/s / wezly)
        uint8_t     spdHint = 0;                         // 1 km/h, 2 m/s, 3 wezly (z nazwy)
        bool        any = false;                         // byl jakikolwiek element KML
        bool        oom = false;

        Parser(Route& rr, int mp) : r(rr), maxPts(mp) {
            for (int i = 0; i < DN; i++) pmData[i] = NAN;
        }
        ~Parser() {
            if (tw) fF(tw);
            if (wData) fF(wData);
        }

        El parentEl(int up = 1) const { return sd - 1 - up >= 0 ? (El)stE[sd - 1 - up] : E_OTHER; }

        bool addPt(int32_t la, int32_t lo, int16_t alt, bool seg) {
            if (r.n >= maxPts) { r.skipped++; return false; }
            Pt p = {la, lo, 0, alt, 0xFFFF, 0xFFFF, (uint8_t)(seg ? F_SEG : 0)};
            if (!push(r, p)) { oom = true; return false; }
            return true;
        }

        void coordsText(const char* s, const char* e, El parent) {
            const char* p = s;
            bool first = true;
            while (p < e) {
                double lo, la, al = NAN;
                if (!rdNum(p, e, lo)) { p++; continue; }
                if (p < e && *p == ',') p++;
                if (!rdNum(p, e, la)) break;
                if (p < e && *p == ',') {
                    p++;
                    if (!rdNum(p, e, al)) al = NAN;
                }
                while (p < e && *p != ' ' && *p != '\t' && *p != '\r' && *p != '\n') p++;     // reszta krotki
                if (!(la >= -90 && la <= 90 && lo >= -180 && lo <= 180)) { r.skipped++; continue; }
                const int16_t a = isnan(al) || al < -1000 || al > 30000 ? ALT_NONE : (int16_t)lround(al);
                if (parent == E_POINT) {
                    if (!pmPt) { pmPt = true; pmLa = (int32_t)lround(la * 1e6); pmLo = (int32_t)lround(lo * 1e6); pmAlt = a; }
                    return;
                }
                addPt((int32_t)lround(la * 1e6), (int32_t)lround(lo * 1e6), a, first);
                first = false;
            }
        }

        void gxCoordText(const char* s, const char* e) {
            const char* p = s;
            double lo, la, al = NAN;
            if (!rdNum(p, e, lo) || !rdNum(p, e, la)) return;
            if (!rdNum(p, e, al)) al = NAN;
            if (!(la >= -90 && la <= 90 && lo >= -180 && lo <= 180)) { r.skipped++; return; }
            const int16_t a = isnan(al) || al < -1000 || al > 30000 ? ALT_NONE : (int16_t)lround(al);
            addPt((int32_t)lround(la * 1e6), (int32_t)lround(lo * 1e6), a, r.n == trkStart);
        }

        void sadOpen(const char* nm) {                   // gx:SimpleArrayData name=...
            sadI = 0;
            sadK = -1;
            sadT = T_IGN;
            if (!nm[0]) return;
            if (ieqPart(nm, "speed") || ieqPart(nm, "predk") || ieqPart(nm, "veloc") || ieqPart(nm, "kmh") ||
                ieqPart(nm, "spd")) {
                sadT = T_SPD;
                spdName = true;
                if (ieqPart(nm, "kmh") || ieqPart(nm, "km/h") || ieqPart(nm, "kph") || ieqPart(nm, "predk")) spdHint = 1;
                else if (ieqPart(nm, "knot") || ieqPart(nm, "kn")) spdHint = 3;
                else if (!spdHint) spdHint = 2;
                return;
            }
            if (ieqPart(nm, "course") || ieqPart(nm, "kurs") || ieqPart(nm, "heading") || ieqPart(nm, "bearing") ||
                ieqPart(nm, "kierun") || ieqPart(nm, "azimuth") || ieqPart(nm, "cog")) {
                sadT = T_CRS;
                return;
            }
            for (int k = 0; k < r.nEx; k++)
                if (!strcmp(r.exName[k], nm)) { sadT = T_EX; sadK = k; return; }
            const bool isInt = ieqPart(nm, "sat") || ieqPart(nm, "heart") || ieqPart(nm, "tetno") || ieqPart(nm, "cad");
            const int k = addEx(r, nm, isInt ? 0 : 1);
            if (k >= 0) { sadT = T_EX; sadK = k; }
        }

        void gxValueText(const char* s, const char* e) {
            const int i = trkStart + sadI++;
            if (sadT == T_IGN || i >= r.n) return;
            const char* p = s;
            double v;
            if (!rdNum(p, e, v)) return;                 // pusta = brak
            if (sadT == T_SPD) {
                if (v >= 0 && v < 6000) r.p[i].spd10 = (uint16_t)lround(v * 10.0);
                if (v > sadMax) sadMax = v;
            } else if (sadT == T_CRS) {
                double c = fmod(v, 360.0);
                if (c < 0) c += 360.0;
                r.p[i].crs10 = (uint16_t)lround(c * 10.0) % 3600;
            } else if (sadK >= 0 && sadK < r.nEx) {
                r.ex[sadK][i] = (float)v;
                if (fabs(v - lround(v)) > 1e-6 && r.exDec[sadK] == 0) r.exDec[sadK] = 1;
            }
        }

        int dataIdx(const char* nm) {
            if (!nm[0]) return -1;
            for (int i = 0; i < dN; i++) if (!strcmp(dName[i], nm)) return i;
            if (dN >= DN) return -1;
            strncpy(dName[dN], nm, EXN_LEN - 1);
            dName[dN][EXN_LEN - 1] = 0;
            return dN++;
        }

        void pmBegin() {
            inPm = true;
            pmName[0] = pmDesc[0] = 0;
            pmT = 0;
            pmPt = pmHasTrack = false;
            pmAlt = ALT_NONE;
            for (int i = 0; i < DN; i++) pmData[i] = NAN;
        }

        void pmEnd() {
            inPm = false;
            if (pmHasTrack && !firstTrackName[0] && pmName[0]) strncpy(firstTrackName, pmName, NAME_LEN - 1);
            if (!pmPt) return;
            r.points++;
            Wpt w;
            memset(&w, 0, sizeof(w));
            w.la = pmLa; w.lo = pmLo; w.t = pmT; w.alt = pmAlt;
            strncpy(w.name, pmName, WN_LEN - 1);
            strncpy(w.desc, pmDesc, WD_LEN - 1);
            if (r.nW >= 5000) { r.skipped++; return; }
            if (!pushW(r, w)) { oom = true; return; }
            if (r.nW > wDataCap) {                       // pola Data tego punktu (zamiana punktow w slad)
                const int nc = wDataCap ? wDataCap * 2 : 64;
                float* nd = (float*)rF(wData, (size_t)nc * DN * sizeof(float));
                if (!nd) { oom = true; return; }
                wData = nd;
                wDataCap = nc;
            }
            for (int i = 0; i < DN; i++) wData[(r.nW - 1) * DN + i] = pmData[i];
        }

        void trackEnd() {
            const int m = r.n - trkStart;
            for (int i = 0; i < m; i++) r.p[trkStart + i].t = i < twN ? tw[i] : 0;
            if (m > 0 && inPm && !firstTrackName[0] && pmName[0]) strncpy(firstTrackName, pmName, NAME_LEN - 1);
            twN = 0;
        }

        void whenTrack(const char* s, const char* e) {
            if (twN >= twCap) {
                const int nc = twCap ? twCap * 2 : 1024;
                uint32_t* nt = (uint32_t*)rF(tw, (size_t)nc * sizeof(uint32_t));
                if (!nt) { oom = true; return; }
                tw = nt;
                twCap = nc;
            }
            tw[twN++] = isoToEpoch(s, e);
        }

        static void attr(const char* a, const char* e, const char* key, char* out, size_t cap) {
            out[0] = 0;
            const size_t kl = strlen(key);
            for (const char* p = a; p + kl + 2 < e; p++) {
                if (memcmp(p, key, kl) || (p > a && p[-1] != ' ' && p[-1] != '\t' && p[-1] != '\n' && p[-1] != '\r')) continue;
                const char* q = p + kl;
                while (q < e && *q == ' ') q++;
                if (q >= e || *q != '=') continue;
                q++;
                while (q < e && *q == ' ') q++;
                if (q >= e || (*q != '"' && *q != '\'')) continue;
                const char qc = *q++;
                const char* z = q;
                while (z < e && *z != qc) z++;
                cleanText(q, z, out, cap, false);
                return;
            }
        }

        void open(El el, uint16_t h, const char* attrs, const char* attrsEnd, const char* content) {
            any = true;
            if (sd < 64) { stE[sd] = el; stH[sd] = h; stC[sd] = content; sd++; }
            char nm[EXN_LEN];
            switch (el) {
                case E_PM: pmBegin(); break;
                case E_TRACK:
                    trkStart = r.n;
                    twN = 0;
                    r.tracks++;
                    if (inPm) pmHasTrack = true;
                    break;
                case E_LINE: case E_RING:
                    r.lines++;
                    if (inPm) pmHasTrack = true;
                    break;
                case E_SAD: attr(attrs, attrsEnd, "name", nm, sizeof(nm)); sadOpen(nm); break;
                case E_DATA: case E_SIMPLEDATA: attr(attrs, attrsEnd, "name", curData, sizeof(curData)); break;
                default: break;
            }
        }

        void close(El el, const char* s, const char* e) {
            const El par = parentEl(1);              // rodzic zamykanego (zamykany jest jeszcze na wierzchu stosu)
            char tmp[WD_LEN];
            switch (el) {
                case E_NAME:
                    cleanText(s, e, tmp, sizeof(tmp), true);
                    if (par == E_PM) strncpy(pmName, tmp, WN_LEN - 1);
                    else if ((par == E_DOC || par == E_FOLDER) && !docName[0]) strncpy(docName, tmp, NAME_LEN - 1);
                    break;
                case E_DESC:
                    if (par == E_PM) cleanText(s, e, pmDesc, sizeof(pmDesc), true);
                    break;
                case E_COORDS:
                    if (par == E_POINT || par == E_LINE || par == E_RING) coordsText(s, e, par);
                    break;
                case E_WHEN:
                    if (par == E_TRACK) whenTrack(s, e);
                    else if (par == E_TS && inPm) pmT = isoToEpoch(s, e);
                    break;
                case E_BEGIN:
                    if (par == E_SPAN && inPm && !pmT) pmT = isoToEpoch(s, e);
                    break;
                case E_GXCOORD:
                    if (par == E_TRACK) gxCoordText(s, e);
                    break;
                case E_GXVALUE:
                    if (par == E_SAD) gxValueText(s, e);
                    else if (par == E_DATA && inPm) {
                        const int i = dataIdx(curData);
                        const char* p = s;
                        double v;
                        if (i >= 0 && rdNum(p, e, v)) pmData[i] = (float)v;
                    }
                    break;
                case E_SIMPLEDATA:
                    if (inPm) {
                        const int i = dataIdx(curData);
                        const char* p = s;
                        double v;
                        if (i >= 0 && rdNum(p, e, v)) pmData[i] = (float)v;
                    }
                    break;
                case E_TRACK: trackEnd(); break;
                case E_PM: pmEnd(); break;
                default: break;
            }
        }

        void run(const char* buf, size_t len) {
            const char* p = buf;
            const char* end = buf + len;
            while (p < end && !oom) {
                const char* lt = (const char*)memchr(p, '<', end - p);
                if (!lt) break;
                p = lt;
                if (end - p >= 4 && !memcmp(p, "<!--", 4)) {
                    const char* q = p + 4;
                    while (q + 2 < end && memcmp(q, "-->", 3)) q++;
                    p = q + 3 <= end ? q + 3 : end;
                    continue;
                }
                if (end - p >= 9 && !memcmp(p, "<![CDATA[", 9)) {       // CDATA w tresci: pomijam (tekst czyta close)
                    const char* q = p + 9;
                    while (q + 2 < end && memcmp(q, "]]>", 3)) q++;
                    p = q + 3 <= end ? q + 3 : end;
                    continue;
                }
                if (end - p >= 2 && (p[1] == '?' || p[1] == '!')) {
                    const char* q = (const char*)memchr(p, '>', end - p);
                    p = q ? q + 1 : end;
                    continue;
                }
                const bool closing = end - p >= 2 && p[1] == '/';
                const char* ns = p + (closing ? 2 : 1);
                const char* ne = ns;
                while (ne < end && *ne != ' ' && *ne != '\t' && *ne != '\r' && *ne != '\n' && *ne != '/' && *ne != '>') ne++;
                // koniec znacznika (cudzyslowy w atrybutach)
                const char* q = ne;
                char quote = 0;
                while (q < end) {
                    if (quote) { if (*q == quote) quote = 0; }
                    else if (*q == '"' || *q == '\'') quote = *q;
                    else if (*q == '>') break;
                    q++;
                }
                if (q >= end) break;
                const bool selfClose = !closing && q > ne && q[-1] == '/';
                const char* ls = ns;                            // nazwa bez przedrostka (kml:, gx:)
                for (const char* c = ns; c < ne; c++) if (*c == ':') ls = c + 1;
                const uint16_t h = hashName(ls, ne);
                const El el = elOf(ls, ne);
                if (closing) {
                    int k = sd - 1;
                    while (k >= 0 && stH[k] != h) k--;
                    if (k >= 0) {
                        while (sd - 1 > k) sd--;             // niezamkniete wewnatrz (np. <br> w opisie)
                        close((El)stE[k], stC[k], p);
                        sd = k;
                    }
                } else {
                    open(el, h, ne, selfClose ? q - 1 : q, q + 1);
                    if (selfClose) {
                        close(el, q + 1, q + 1);
                        if (sd > 0) sd--;
                    }
                }
                p = q + 1;
            }
        }

        // po calym pliku: same punkty z czasem = slad, jednostki predkosci, nazwa
        void finish() {
            if (r.n == 0 && r.nW >= 2) {
                int timed = 0;
                for (int i = 0; i < r.nW; i++) if (r.w[i].t) timed++;
                if (timed >= 2) {
                    int* ord = (int*)aF((size_t)r.nW * sizeof(int));
                    if (ord) {
                        int m = 0;
                        for (int i = 0; i < r.nW; i++) if (r.w[i].t) ord[m++] = i;
                        for (int a = 1; a < m; a++) {        // wstawianie (zwykle juz po kolei)
                            const int v = ord[a];
                            int b = a - 1;
                            while (b >= 0 && r.w[ord[b]].t > r.w[v].t) { ord[b + 1] = ord[b]; b--; }
                            ord[b + 1] = v;
                        }
                        int spdK = -1, crsK = -1, exOf[DN];
                        for (int d = 0; d < dN; d++) {
                            exOf[d] = -1;
                            const char* nm = dName[d];
                            if (ieqPart(nm, "speed") || ieqPart(nm, "predk") || ieqPart(nm, "veloc") || ieqPart(nm, "kmh")) {
                                spdK = d;
                                spdName = true;
                                if (ieqPart(nm, "kmh") || ieqPart(nm, "km/h") || ieqPart(nm, "kph") || ieqPart(nm, "predk")) spdHint = 1;
                                else if (!spdHint) spdHint = 2;
                            } else if (ieqPart(nm, "course") || ieqPart(nm, "kurs") || ieqPart(nm, "heading") || ieqPart(nm, "bearing")) {
                                crsK = d;
                            } else {
                                exOf[d] = addEx(r, nm, 1);
                            }
                        }
                        for (int a = 0; a < m && r.n < maxPts; a++) {
                            const Wpt& w = r.w[ord[a]];
                            Pt pt = {w.la, w.lo, w.t, w.alt, 0xFFFF, 0xFFFF, (uint8_t)(a == 0 ? F_SEG : 0)};
                            if (!push(r, pt)) break;
                            const float* dv = wData ? wData + (size_t)ord[a] * DN : nullptr;
                            if (!dv) continue;
                            if (spdK >= 0 && !isnan(dv[spdK]) && dv[spdK] >= 0 && dv[spdK] < 6000)
                                r.p[r.n - 1].spd10 = (uint16_t)lround(dv[spdK] * 10.0);
                            if (crsK >= 0 && !isnan(dv[crsK])) {
                                double c = fmod(dv[crsK], 360.0);
                                if (c < 0) c += 360.0;
                                r.p[r.n - 1].crs10 = (uint16_t)lround(c * 10.0) % 3600;
                            }
                            for (int d = 0; d < dN; d++)
                                if (exOf[d] >= 0) r.ex[exOf[d]][r.n - 1] = dv[d];
                        }
                        int o = 0;                           // punkty bez czasu zostaja punktami nazwanymi
                        for (int i = 0; i < r.nW; i++) if (!r.w[i].t || r.w[i].name[0]) r.w[o++] = r.w[i];
                        // logery nazywaja kazda pozycje - gdy prawie wszystkie maja nazwe, punkty nazwane = slad
                        if (o > 200) o = 0;
                        r.nW = o;
                        fF(ord);
                    }
                }
            }
            // jednostka predkosci z pliku: porownanie z predkoscia z punktow (mediana ilorazu)
            int have = 0;
            for (int i = 0; i < r.n; i++) if (r.p[i].spd10 != 0xFFFF) { have++; if (have > 2) break; }
            if (have) {
                float* q = (float*)aF(sizeof(float) * 512);
                int m = 0;
                if (q) {
                    const int step = r.n > 4000 ? r.n / 2000 : 1;
                    for (int i = 1; i < r.n && m < 512; i += step) {
                        const Pt& a = r.p[i - 1];
                        const Pt& b = r.p[i];
                        if ((b.fl & F_SEG) || !a.t || !b.t || b.t <= a.t || b.t - a.t > 120 || b.spd10 == 0xFFFF) continue;
                        const double kmh = distM(a, b) / (b.t - a.t) * 3.6;
                        if (kmh < 4.0 || b.spd10 < 5) continue;
                        q[m++] = (float)((b.spd10 / 10.0) / kmh);
                    }
                    for (int a = 1; a < m; a++) {
                        const float v = q[a];
                        int b = a - 1;
                        while (b >= 0 && q[b] > v) { q[b + 1] = q[b]; b--; }
                        q[b + 1] = v;
                    }
                }
                double f = 1.0;
                uint8_t src = 1;
                if (q && m >= 5) {
                    const float med = q[m / 2];
                    if (med > 0.18f && med < 0.45f) { f = 3.6; src = 2; }          // m/s (iloraz ~ 1/3,6)
                    else if (med >= 0.45f && med < 0.75f) { f = 1.852; src = 3; }   // wezly (~ 1/1,852)
                } else if (spdHint == 2) { f = 3.6; src = 2; }
                else if (spdHint == 3) { f = 1.852; src = 3; }
                if (q) fF(q);
                if (f != 1.0)
                    for (int i = 0; i < r.n; i++)
                        if (r.p[i].spd10 != 0xFFFF) {
                            const double v = r.p[i].spd10 * f;
                            r.p[i].spd10 = v < 65000 ? (uint16_t)lround(v) : 65000;
                        }
                r.spdSrc = src;
            } else {                                     // brak w pliku: z punktow (gdy jest czas)
                bool any = false;
                for (int i = 0; i < r.n; i++) {
                    const int a = i > 0 && !(r.p[i].fl & F_SEG) ? i - 1 : i;
                    const int b = i + 1 < r.n && !(r.p[i + 1].fl & F_SEG) ? i + 1 : i;
                    if (a == b || !r.p[a].t || !r.p[b].t || r.p[b].t <= r.p[a].t) continue;
                    const double kmh = distM(r.p[a], r.p[b]) / (r.p[b].t - r.p[a].t) * 3.6;
                    if (kmh < 0 || kmh > 2000) continue;
                    r.p[i].spd10 = (uint16_t)lround(kmh * 10.0);
                    any = true;
                }
                if (any) r.spdSrc = 4;
            }
            if (!r.name[0]) {
                const char* nm = docName[0] ? docName : (firstTrackName[0] ? firstTrackName : "Trasa z pliku KML");
                strncpy(r.name, nm, NAME_LEN - 1);
                r.name[NAME_LEN - 1] = 0;
            }
            if (r.n && !(r.p[0].fl & F_SEG)) r.p[0].fl |= F_SEG;
        }
    };

    bool parse(const char* buf, size_t len, Route& out, int maxPts, char* err, size_t errLen) {
        if (err && errLen) err[0] = 0;
        Parser ps(out, maxPts > 0 ? maxPts : 60000);
        ps.run(buf, len);
        if (ps.oom) {
            if (err) snprintf(err, errLen, "brak pamieci (punktow %d)", out.n);
            return false;
        }
        if (!ps.any) {
            if (err) snprintf(err, errLen, "to nie jest plik KML");
            return false;
        }
        ps.finish();
        if (!out.n && !out.nW) {
            if (err) snprintf(err, errLen, "brak sladu i punktow w pliku");
            return false;
        }
        return true;
    }

    // ------------------------------------------------------------------ TRS1

    static inline uint32_t zz(int32_t v) { return ((uint32_t)v << 1) ^ (uint32_t)(v >> 31); }
    static inline int32_t unzz(uint32_t v) { return (int32_t)(v >> 1) ^ -(int32_t)(v & 1); }

    struct Out {
        uint8_t* o; size_t n, cap; bool ovf;
        Out(uint8_t* buf, size_t start, size_t c) : o(buf), n(start), cap(c), ovf(false) {}
        void b(uint8_t v) { if (n < cap) o[n++] = v; else ovf = true; }
        void v(uint64_t x) { while (x >= 0x80) { b((uint8_t)(x | 0x80)); x >>= 7; } b((uint8_t)x); }
        void raw(const void* p, size_t k) { for (size_t i = 0; i < k; i++) b(((const uint8_t*)p)[i]); }
    };
    struct In {
        const uint8_t* p; const uint8_t* e; bool bad;
        In(const uint8_t* a, const uint8_t* b) : p(a), e(b), bad(false) {}
        uint8_t b() { if (p < e) return *p++; bad = true; return 0; }
        uint64_t v() {
            uint64_t x = 0;
            for (int s = 0; s < 64; s += 7) { const uint8_t c = b(); x |= (uint64_t)(c & 0x7F) << s; if (!(c & 0x80)) return x; }
            bad = true;
            return x;
        }
    };

    static uint32_t crc32(const uint8_t* p, size_t n) {
        uint32_t c = 0xFFFFFFFFu;
        while (n--) {
            c ^= *p++;
            for (int k = 0; k < 8; k++) c = (c & 1) ? 0xEDB88320u ^ (c >> 1) : c >> 1;
        }
        return c ^ 0xFFFFFFFFu;
    }

    static void wr32(uint8_t* h, int off, uint32_t v) { memcpy(h + off, &v, 4); }
    static uint32_t rd32(const uint8_t* h, int off) { uint32_t v; memcpy(&v, h + off, 4); return v; }

    size_t trsSize(const Route& r) {
        return TRS_HDR + (size_t)r.n * (1 + 5 * 6 + 5 * r.nEx) + (size_t)r.nW * (30 + WN_LEN + WD_LEN) + 8;   // varint <= 5 B
    }

    static double routeDist(const Route& r) {
        double d = 0;
        for (int i = 1; i < r.n; i++) if (!(r.p[i].fl & F_SEG)) d += distM(r.p[i - 1], r.p[i]);
        return d;
    }

    size_t trsEncode(const Route& r, uint8_t* out, size_t cap) {
        if (cap < TRS_HDR + 8) return 0;
        uint8_t* h = out;
        memset(h, 0, TRS_HDR);
        memcpy(h, "TRS1", 4);
        const uint16_t ver = 1, hl = (uint16_t)TRS_HDR;
        memcpy(h + 4, &ver, 2);
        memcpy(h + 6, &hl, 2);
        wr32(h, 8, (uint32_t)r.n);
        wr32(h, 12, (uint32_t)r.nW);
        uint32_t t0 = 0, t1 = 0;
        int32_t la0 = 0, lo0 = 0, la1 = 0, lo1 = 0;
        for (int i = 0; i < r.n; i++) {
            if (r.p[i].t) { if (!t0) t0 = r.p[i].t; t1 = r.p[i].t; }
            if (!i || r.p[i].la < la0) la0 = r.p[i].la;
            if (!i || r.p[i].la > la1) la1 = r.p[i].la;
            if (!i || r.p[i].lo < lo0) lo0 = r.p[i].lo;
            if (!i || r.p[i].lo > lo1) lo1 = r.p[i].lo;
        }
        wr32(h, 16, t0);
        wr32(h, 20, t1);
        wr32(h, 24, r.created);
        const float dm = (float)routeDist(r);
        memcpy(h + 28, &dm, 4);
        h[32] = (uint8_t)r.nEx;
        h[33] = r.relTime ? 1 : 0;
        h[34] = r.spdSrc;
        wr32(h, 36, (uint32_t)la0); wr32(h, 40, (uint32_t)lo0); wr32(h, 44, (uint32_t)la1); wr32(h, 48, (uint32_t)lo1);
        strncpy((char*)h + 52, r.name, NAME_LEN - 1);
        for (int k = 0; k < r.nEx && k < EX_MAX; k++) {
            strncpy((char*)h + 116 + k * EXN_LEN, r.exName[k], EXN_LEN - 1);
            h[236 + k] = r.exDec[k];
        }
        Out o(out, TRS_HDR, cap - 4);
        int32_t pla = 0, plo = 0, palt = 0, pspd = 0, pcrs = 0;
        uint32_t pt = 0;
        int32_t pq[EX_MAX] = {0, 0, 0, 0, 0, 0};
        static const double POW10[4] = {1, 10, 100, 1000};
        for (int i = 0; i < r.n; i++) {
            const Pt& p = r.p[i];
            bool anyEx = false;
            for (int k = 0; k < r.nEx; k++) if (!isnan(r.ex[k][i])) anyEx = true;
            const uint8_t f = (uint8_t)((p.fl & F_SEG) | (p.t ? 2 : 0) | (p.alt != ALT_NONE ? 4 : 0) |
                                        (p.spd10 != 0xFFFF ? 8 : 0) | (p.crs10 != 0xFFFF ? 16 : 0) | (anyEx ? 32 : 0));
            o.b(f);
            o.v(zz(p.la - pla)); pla = p.la;
            o.v(zz(p.lo - plo)); plo = p.lo;
            if (p.t) { o.v(zz((int32_t)(p.t - pt))); pt = p.t; }
            if (p.alt != ALT_NONE) { o.v(zz(p.alt - palt)); palt = p.alt; }
            if (p.spd10 != 0xFFFF) { o.v(zz(p.spd10 - pspd)); pspd = p.spd10; }
            if (p.crs10 != 0xFFFF) { o.v(zz(p.crs10 - pcrs)); pcrs = p.crs10; }
            if (anyEx)
                for (int k = 0; k < r.nEx; k++) {
                    const float v = r.ex[k][i];
                    if (isnan(v)) { o.v(0); continue; }
                    const double qd = v * POW10[r.exDec[k] & 3];
                    const int32_t q = qd > 2e9 ? 2000000000 : (qd < -2e9 ? -2000000000 : (int32_t)llround(qd));
                    o.v((uint64_t)zz(q - pq[k]) + 1);
                    pq[k] = q;
                }
        }
        for (int i = 0; i < r.nW; i++) {
            const Wpt& w = r.w[i];
            o.v(zz(w.la)); o.v(zz(w.lo)); o.v(w.t); o.v(zz(w.alt));
            const uint8_t nl = (uint8_t)strnlen(w.name, WN_LEN - 1), dl = (uint8_t)strnlen(w.desc, WD_LEN - 1);
            o.b(nl); o.raw(w.name, nl);
            o.b(dl); o.raw(w.desc, dl);
        }
        if (o.ovf) return 0;
        const uint32_t c = crc32(out, o.n);
        memcpy(out + o.n, &c, 4);
        return o.n + 4;
    }

    bool trsInfo(const uint8_t* h, size_t len, TrsInfo& o) {
        if (len < TRS_HDR || memcmp(h, "TRS1", 4)) return false;
        memset(&o, 0, sizeof(o));
        o.n = rd32(h, 8); o.nW = rd32(h, 12); o.t0 = rd32(h, 16); o.t1 = rd32(h, 20); o.created = rd32(h, 24);
        memcpy(&o.distM, h + 28, 4);
        o.nEx = h[32] > EX_MAX ? EX_MAX : h[32];
        o.relTime = h[33];
        o.la0 = (int32_t)rd32(h, 36); o.lo0 = (int32_t)rd32(h, 40); o.la1 = (int32_t)rd32(h, 44); o.lo1 = (int32_t)rd32(h, 48);
        memcpy(o.name, h + 52, NAME_LEN);
        o.name[NAME_LEN - 1] = 0;
        for (int k = 0; k < o.nEx; k++) {
            memcpy(o.exName[k], h + 116 + k * EXN_LEN, EXN_LEN);
            o.exName[k][EXN_LEN - 1] = 0;
        }
        return true;
    }

    bool trsDecode(const uint8_t* in, size_t len, Route& r, char* err, size_t errLen) {
        if (err && errLen) err[0] = 0;
        TrsInfo hi;
        if (!trsInfo(in, len, hi) || len < TRS_HDR + 4) {
            if (err) snprintf(err, errLen, "zly naglowek");
            return false;
        }
        uint32_t c;
        memcpy(&c, in + len - 4, 4);
        if (c != crc32(in, len - 4)) {
            if (err) snprintf(err, errLen, "plik uszkodzony (CRC)");
            return false;
        }
        clear(r);
        if (hi.n > 400000 || hi.nW > 20000) {
            if (err) snprintf(err, errLen, "za duzo punktow");
            return false;
        }
        if (!reserve(r, (int)hi.n + 1)) {
            if (err) snprintf(err, errLen, "brak pamieci");
            return false;
        }
        for (int k = 0; k < hi.nEx; k++) addEx(r, hi.exName[k], in[236 + k]);
        strncpy(r.name, hi.name, NAME_LEN - 1);
        r.relTime = hi.relTime != 0;
        r.spdSrc = in[34];
        r.created = hi.created;
        In s(in + TRS_HDR, in + len - 4);
        int32_t pla = 0, plo = 0, palt = 0, pspd = 0, pcrs = 0;
        uint32_t pt = 0;
        int32_t pq[EX_MAX] = {0, 0, 0, 0, 0, 0};
        static const double POW10[4] = {1, 10, 100, 1000};
        for (uint32_t i = 0; i < hi.n && !s.bad; i++) {
            const uint8_t f = s.b();
            Pt p;
            p.fl = f & F_SEG;
            pla += unzz((uint32_t)s.v()); p.la = pla;
            plo += unzz((uint32_t)s.v()); p.lo = plo;
            p.t = 0; p.alt = ALT_NONE; p.spd10 = 0xFFFF; p.crs10 = 0xFFFF;
            if (f & 2) { pt += (uint32_t)unzz((uint32_t)s.v()); p.t = pt; }
            if (f & 4) { palt += unzz((uint32_t)s.v()); p.alt = (int16_t)palt; }
            if (f & 8) { pspd += unzz((uint32_t)s.v()); p.spd10 = (uint16_t)pspd; }
            if (f & 16) { pcrs += unzz((uint32_t)s.v()); p.crs10 = (uint16_t)pcrs; }
            if (!push(r, p)) { s.bad = true; break; }
            if (f & 32)
                for (int k = 0; k < r.nEx; k++) {
                    const uint64_t code = s.v();
                    if (!code) continue;
                    pq[k] += unzz((uint32_t)(code - 1));
                    r.ex[k][r.n - 1] = (float)(pq[k] / POW10[r.exDec[k] & 3]);
                }
        }
        for (uint32_t i = 0; i < hi.nW && !s.bad; i++) {
            Wpt w;
            memset(&w, 0, sizeof(w));
            w.la = unzz((uint32_t)s.v()); w.lo = unzz((uint32_t)s.v()); w.t = (uint32_t)s.v(); w.alt = (int16_t)unzz((uint32_t)s.v());
            const uint8_t nl = s.b();
            for (int k = 0; k < nl; k++) { const uint8_t ch = s.b(); if (k < WN_LEN - 1) w.name[k] = (char)ch; }
            const uint8_t dl = s.b();
            for (int k = 0; k < dl; k++) { const uint8_t ch = s.b(); if (k < WD_LEN - 1) w.desc[k] = (char)ch; }
            if (!pushW(r, w)) { s.bad = true; break; }
        }
        if (s.bad || (uint32_t)r.n != hi.n) {
            if (err) snprintf(err, errLen, "plik uciety (%d z %u)", r.n, (unsigned)hi.n);
            return false;
        }
        return true;
    }

    // ------------------------------------------------------------------ generator KML

    static size_t esc(char* o, size_t cap, const char* s) {     // XML: & < > "
        size_t k = 0;
        while (*s && k + 7 < cap) {
            const char c = *s++;
            if (c == '&') { memcpy(o + k, "&amp;", 5); k += 5; }
            else if (c == '<') { memcpy(o + k, "&lt;", 4); k += 4; }
            else if (c == '>') { memcpy(o + k, "&gt;", 4); k += 4; }
            else if (c == '"') { memcpy(o + k, "&quot;", 6); k += 6; }
            else if ((uint8_t)c >= 0x20 || c == '\t') o[k++] = c;
        }
        o[k] = 0;
        return k;
    }

    static void ap(char* o, size_t& k, size_t cap, const char* fmt, ...) {      // dopisanie bez wyjscia poza bufor
        if (k + 1 >= cap) return;
        va_list va;
        va_start(va, fmt);
        const int w = vsnprintf(o + k, cap - k, fmt, va);
        va_end(va);
        if (w > 0) k += (size_t)w < cap - k ? (size_t)w : cap - k - 1;
    }

    void Writer::begin(const Route* route) {
        r = route;
        phase = sub = 0;
        seg = a = b = i = wi = exi = 0;
        timed = false;
    }

    size_t Writer::next(char* o, size_t cap) {
        if (!r) return 0;
        size_t k = 0;
        char e[NAME_LEN * 6 + 8];
        if (phase == 0) {
            esc(e, sizeof(e), r->name[0] ? r->name : "Trasa");
            k += snprintf(o + k, cap - k,
                "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
                "<kml xmlns=\"http://www.opengis.net/kml/2.2\" xmlns:gx=\"http://www.google.com/kml/ext/2.2\"><Document>\n"
                "<name>%s</name>\n"
                "<Style id=\"s\"><LineStyle><color>ff29ffad</color><width>4</width></LineStyle></Style>\n"
                "<Style id=\"p\"><IconStyle><scale>0.9</scale></IconStyle></Style>\n"
                "<Schema id=\"d\">"
                "<gx:SimpleArrayField name=\"predkosc\" type=\"float\"><displayName>Predkosc [km/h]</displayName></gx:SimpleArrayField>"
                "<gx:SimpleArrayField name=\"kurs\" type=\"int\"><displayName>Kurs [st.]</displayName></gx:SimpleArrayField>",
                e);
            for (int x = 0; x < r->nEx && k + 200 < cap; x++) {
                esc(e, sizeof(e), r->exName[x]);
                ap(o, k, cap, "<gx:SimpleArrayField name=\"%s\" type=\"float\"><displayName>%s</displayName></gx:SimpleArrayField>", e, e);
            }
            ap(o, k, cap, "</Schema>\n");
            phase = 1;
            a = 0;
            sub = 0;
            return k;
        }
        if (phase == 1) {
            if (sub == 0) {                               // nowy odcinek [a, b)
                if (a >= r->n) { phase = 2; wi = 0; return next(o, cap); }
                b = a + 1;
                while (b < r->n && !(r->p[b].fl & F_SEG)) b++;
                timed = !r->relTime;
                for (int x = a; x < b && timed; x++) if (!r->p[x].t) timed = false;
                seg++;
                i = a;
                ap(o, k, cap, timed ?
                    "<Placemark><name>Odcinek %d</name><styleUrl>#s</styleUrl><gx:Track><altitudeMode>clampToGround</altitudeMode>\n" :
                    "<Placemark><name>Odcinek %d</name><styleUrl>#s</styleUrl><LineString><tessellate>1</tessellate><coordinates>\n",
                    seg);
                sub = timed ? 1 : 2;
                return k;
            }
            if (i >= b) {                                 // koniec czesci odcinka
                i = a;
                if (!timed) {
                    ap(o, k, cap, "</coordinates></LineString></Placemark>\n");
                    a = b;
                    sub = 0;
                    return k;
                }
                if (sub == 1) { sub = 2; return next(o, cap); }
                if (sub == 2) {                           // po wspolrzednych: tablice danych
                    ap(o, k, cap, "<ExtendedData><SchemaData schemaUrl=\"#d\"><gx:SimpleArrayData name=\"predkosc\">\n");
                    sub = 3;
                    return k;
                }
                if (sub == 3) {
                    ap(o, k, cap, "</gx:SimpleArrayData><gx:SimpleArrayData name=\"kurs\">\n");
                    sub = 4;
                    exi = 0;
                    return k;
                }
                if (sub == 4 || sub == 5) {               // 5 = kolejna tablica dodatkowa exi
                    if (sub == 5) exi++;
                    if (exi < r->nEx) {
                        esc(e, sizeof(e), r->exName[exi]);
                        ap(o, k, cap, "</gx:SimpleArrayData><gx:SimpleArrayData name=\"%s\">\n", e);
                        sub = 5;
                        return k;
                    }
                    ap(o, k, cap, "</gx:SimpleArrayData></SchemaData></ExtendedData></gx:Track></Placemark>\n");
                    a = b;
                    sub = 0;
                    return k;
                }
            }
            for (int m = 0; m < 20 && i < b && k + 80 < cap; m++, i++) {     // do 20 punktow naraz
                const Pt& p = r->p[i];
                switch (sub) {
                    case 1: {
                        char t[24];
                        epochToIso(p.t, t);
                        ap(o, k, cap, "<when>%s</when>\n", t);
                        break;
                    }
                    case 2:
                        if (timed) ap(o, k, cap, "<gx:coord>%.6f %.6f %d</gx:coord>\n", p.lo * 1e-6, p.la * 1e-6,
                                                 p.alt == ALT_NONE ? 0 : (int)p.alt);
                        else if (p.alt != ALT_NONE) ap(o, k, cap, "%.6f,%.6f,%d\n", p.lo * 1e-6, p.la * 1e-6, (int)p.alt);
                        else ap(o, k, cap, "%.6f,%.6f\n", p.lo * 1e-6, p.la * 1e-6);
                        break;
                    case 3:
                        if (p.spd10 == 0xFFFF) ap(o, k, cap, "<gx:value></gx:value>\n");
                        else ap(o, k, cap, "<gx:value>%.1f</gx:value>\n", p.spd10 / 10.0);
                        break;
                    case 4:
                        if (p.crs10 == 0xFFFF) ap(o, k, cap, "<gx:value></gx:value>\n");
                        else ap(o, k, cap, "<gx:value>%d</gx:value>\n", (int)((p.crs10 + 5) / 10) % 360);
                        break;
                    default: {
                        const float v = r->ex[exi][i];
                        if (isnan(v)) ap(o, k, cap, "<gx:value></gx:value>\n");
                        else ap(o, k, cap, "<gx:value>%.*f</gx:value>\n", (int)r->exDec[exi], (double)v);
                        break;
                    }
                }
            }
            return k;
        }
        if (phase == 2) {                                 // punkty nazwane
            if (wi >= r->nW) {
                ap(o, k, cap, "</Document></kml>\n");
                phase = 3;
                return k;
            }
            for (int m = 0; m < 4 && wi < r->nW && (m == 0 || k + 1300 < cap); m++, wi++) {
                const Wpt& w = r->w[wi];
                esc(e, sizeof(e), w.name[0] ? w.name : "Punkt");
                ap(o, k, cap, "<Placemark><name>%s</name><styleUrl>#p</styleUrl>", e);
                if (w.desc[0]) {
                    esc(e, sizeof(e), w.desc);
                    ap(o, k, cap, "<description>%s</description>", e);
                }
                if (w.t) {
                    char t[24];
                    epochToIso(w.t, t);
                    ap(o, k, cap, "<TimeStamp><when>%s</when></TimeStamp>", t);
                }
                ap(o, k, cap, "<Point><coordinates>%.6f,%.6f,%d</coordinates></Point></Placemark>\n",
                              w.lo * 1e-6, w.la * 1e-6, w.alt == ALT_NONE ? 0 : (int)w.alt);
            }
            return k;
        }
        return 0;
    }

}
