/* TRASY: zapisane trasy (KML), przejazdy z mojego sladu, nagrywanie, odtwarzanie, nawigacja - SP9TKN 2026.
 * Opis: include/route_utils.h. Dekoder KML / zapis TRS1 / generator KML: kml_parse.cpp (wspolny z testem na PC).
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 */

#include "board_pinout.h"

#ifdef HAS_ROUTES

#include <Arduino.h>
#include <SPIFFS.h>
#include <Preferences.h>
#include <TimeLib.h>
#include <TinyGPS++.h>
#include <logger.h>
#include <esp_heap_caps.h>
#include "route_utils.h"
#include "kml_parse.h"
#include "map_utils.h"
#include "tft_canvas_utils.h"
#include "utils.h"
#include "fs_check.h"
#include "info_screen.h"
#ifdef HAS_WEBAPP
    #include <ESPAsyncWebServer.h>
#endif

extern TinyGPSPlus      gps;
extern logging::Logger  logger;
extern uint32_t         menuTime;
extern uint32_t         popupUntilMs;

namespace ROUTE_Utils {

    // ------------------------------------------------------------------ pamiec (PSRAM) dla tras i KML

    void* psAlloc(size_t n) { return heap_caps_malloc(n ? n : 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT); }
    void* psRealloc(void* p, size_t n) { return heap_caps_realloc(p, n ? n : 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT); }
    void  psFree(void* p) { heap_caps_free(p); }

    Adafruit_GFX& g() { return TFTCANVAS_Utils::gfx(); }

    void txt(int x, int y, const String& s, uint16_t col) {
        TFTCANVAS_Utils::fontSmall();
        g().setTextColor(col);
        g().setCursor(x, y);
        g().print(s);
    }

    // nazwy z KML (UTF-8) na ekran T-Decka (czcionka ASCII): polskie, czeskie, niemieckie litery bez ogonkow
    String ascii(const char* s, int maxLen) {
        String o;
        const uint8_t* p = (const uint8_t*)s;
        while (*p && (int)o.length() < maxLen) {
            uint32_t c = *p++;
            if (c >= 0x80) {
                int more = c >= 0xF0 ? 3 : (c >= 0xE0 ? 2 : (c >= 0xC0 ? 1 : 0));
                c &= more == 3 ? 0x07 : (more == 2 ? 0x0F : 0x1F);
                while (more-- && (*p & 0xC0) == 0x80) c = (c << 6) | (*p++ & 0x3F);
                static const struct { uint16_t u; char a; } T[] = {
                    {0x105, 'a'}, {0x104, 'A'}, {0x107, 'c'}, {0x106, 'C'}, {0x119, 'e'}, {0x118, 'E'}, {0x142, 'l'}, {0x141, 'L'},
                    {0x144, 'n'}, {0x143, 'N'}, {0xF3, 'o'}, {0xD3, 'O'}, {0x15B, 's'}, {0x15A, 'S'}, {0x17A, 'z'}, {0x179, 'Z'},
                    {0x17C, 'z'}, {0x17B, 'Z'}, {0xE4, 'a'}, {0xC4, 'A'}, {0xF6, 'o'}, {0xD6, 'O'}, {0xFC, 'u'}, {0xDC, 'U'},
                    {0x10D, 'c'}, {0x10C, 'C'}, {0x159, 'r'}, {0x158, 'R'}, {0x161, 's'}, {0x160, 'S'}, {0x17E, 'z'}, {0x17D, 'Z'},
                    {0xFD, 'y'}, {0xE1, 'a'}, {0xED, 'i'}, {0xE9, 'e'}, {0x11B, 'e'}, {0x16F, 'u'}, {0xFA, 'u'}, {0x165, 't'},
                    {0x10F, 'd'}, {0x148, 'n'}, {0xC1, 'A'}, {0xC9, 'E'}, {0xCD, 'I'}, {0xDA, 'U'}, {0xE8, 'e'}, {0xE0, 'a'},
                    {0xE7, 'c'}, {0xEA, 'e'}, {0xF4, 'o'}, {0xF1, 'n'}, {0x2013, '-'}, {0x2014, '-'}, {0x201E, '"'}, {0x201D, '"'},
                    {0x201C, '"'}, {0x2019, '\''}, {0xB0, 'o'}};
                char a = 0;
                for (const auto& e : T) if (e.u == c) { a = e.a; break; }
                if (c == 0xDF) { o += "ss"; continue; }
                if (a) o += a;
                continue;
            }
            if (c >= 0x20 && c < 0x7F) o += (char)c;
        }
        return o;
    }

    String km1(double m) {
        if (m < 1000) return String((int)lround(m)) + " m";
        if (m < 100000) return String(m / 1000.0, 1) + " km";
        return String((int)lround(m / 1000.0)) + " km";
    }

    String dur(uint32_t s) {                            // "1 h 05 min" / "12 min 30 s"
        char b[24];
        if (s >= 3600) snprintf(b, sizeof(b), "%u h %02u min", (unsigned)(s / 3600), (unsigned)(s / 60 % 60));
        else if (s >= 60) snprintf(b, sizeof(b), "%u min %02u s", (unsigned)(s / 60), (unsigned)(s % 60));
        else snprintf(b, sizeof(b), "%u s", (unsigned)s);
        return b;
    }

    String durShort(uint32_t s) {                       // "1h05" / "12m" (lista)
        char b[12];
        if (s >= 3600) snprintf(b, sizeof(b), "%uh%02u", (unsigned)(s / 3600), (unsigned)(s / 60 % 60));
        else snprintf(b, sizeof(b), "%um", (unsigned)((s + 30) / 60));
        return b;
    }

    String dateTime(uint32_t utc, bool withSec = false, bool withYear = false) {
        if (!utc) return "--.-- --:--";
        const time_t t = Utils::toLocal((time_t)utc);
        char b[24];
        if (withYear) snprintf(b, sizeof(b), withSec ? "%02d.%02d.%04d %02d:%02d:%02d" : "%02d.%02d.%04d %02d:%02d",
                               day(t), month(t), year(t), hour(t), minute(t), second(t));
        else snprintf(b, sizeof(b), withSec ? "%02d.%02d %02d:%02d:%02d" : "%02d.%02d %02d:%02d", day(t), month(t), hour(t), minute(t), second(t));
        return b;
    }

    String clockOf(uint32_t utc) {
        const time_t t = Utils::toLocal((time_t)utc);
        char b[12];
        snprintf(b, sizeof(b), "%02d:%02d:%02d", hour(t), minute(t), second(t));
        return b;
    }

    // ------------------------------------------------------------------ trasa wybrana + statystyki

    KML::Route  cur;                    // ekran szczegolow / mapa / odtwarzanie / nawigacja
    float*      cd = nullptr;           // dystans od startu [m]
    float*      pb = nullptr;           // czas odtwarzania [s] (postoje > 60 s skrocone do 2 s)
    int         cdCap = 0;
    bool        curOk = false;
    float       spdScale = 50.0f;
    uint8_t     curKind = 0;            // 1 zapisana, 2 przejazd ze sladu
    char        curFile[24] = "";
    uint32_t    curOp0 = 0, curOp1 = 0;

    struct Stats {
        double   dist;
        uint32_t t0, t1, dur, moving;
        float    vmax, vavg, vmov;
        int      altMin, altMax, up, down, nSeg;
        bool     hasT, hasAlt, hasSpd;
    } stt;

    bool prepArrays() {
        if (cur.n > cdCap) {
            float* a = (float*)psRealloc(cd, (size_t)cur.n * sizeof(float));
            if (!a) return false;
            cd = a;
            float* b = (float*)psRealloc(pb, (size_t)cur.n * sizeof(float));
            if (!b) return false;
            pb = b;
            cdCap = cur.n;
        }
        return true;
    }

    void computeStats() {
        memset(&stt, 0, sizeof(stt));
        curOk = cur.n > 0 && prepArrays();
        if (!curOk) return;
        double d = 0;
        int altPrev = INT16_MIN;
        int spdN = 0;
        const int spStep = cur.n > 2000 ? cur.n / 2000 : 1;
        uint16_t* sp = (uint16_t*)psAlloc(sizeof(uint16_t) * 2100);
        stt.altMin = 32767;
        stt.altMax = -32768;
        for (int i = 0; i < cur.n; i++) {
            const KML::Pt& p = cur.p[i];
            if (p.fl & KML::F_SEG) stt.nSeg++;
            if (i && !(p.fl & KML::F_SEG)) {
                const double s = KML::distM(cur.p[i - 1], p);
                d += s;
                const KML::Pt& q = cur.p[i - 1];
                if (p.t && q.t && p.t > q.t && p.t - q.t <= 120 && s / (p.t - q.t) > 0.55) stt.moving += p.t - q.t;  // > 2 km/h
            }
            cd[i] = (float)d;
            if (p.t) {
                if (!stt.t0) stt.t0 = p.t;
                stt.t1 = p.t;
                stt.hasT = true;
            }
            if (p.alt != KML::ALT_NONE) {
                stt.hasAlt = true;
                if (p.alt < stt.altMin) stt.altMin = p.alt;
                if (p.alt > stt.altMax) stt.altMax = p.alt;
                if (altPrev == INT16_MIN) altPrev = p.alt;
                else if (p.alt - altPrev >= 3) { stt.up += p.alt - altPrev; altPrev = p.alt; }      // histereza 3 m
                else if (altPrev - p.alt >= 3) { stt.down += altPrev - p.alt; altPrev = p.alt; }
            }
            if (p.spd10 != 0xFFFF) {
                stt.hasSpd = true;
                if (sp && (i % spStep) == 0 && spdN < 2100) sp[spdN++] = p.spd10;     // probka z calej trasy
                if (p.spd10 / 10.0f > stt.vmax) stt.vmax = p.spd10 / 10.0f;
            }
        }
        stt.dist = d;
        stt.dur = stt.t1 > stt.t0 ? stt.t1 - stt.t0 : 0;
        stt.vavg = stt.dur ? (float)(d / stt.dur * 3.6) : 0;
        stt.vmov = stt.moving ? (float)(d / stt.moving * 3.6) : 0;
        spdScale = 50.0f;
        if (sp && spdN > 4) {                           // skala kolorow: 95 % punktow (pojedyncze skoki GPS nie psuja)
            for (int a = 1; a < spdN; a++) {
                const uint16_t v = sp[a];
                int b = a - 1;
                while (b >= 0 && sp[b] > v) { sp[b + 1] = sp[b]; b--; }
                sp[b + 1] = v;
            }
            spdScale = sp[(int)(spdN * 0.95f)] / 10.0f;
            if (stt.vmax < spdScale) stt.vmax = spdScale;
        } else if (stt.vmov > 0) {
            spdScale = stt.vmov * 1.4f;
        }
        if (spdScale < 6.0f) spdScale = 6.0f;
        if (sp) psFree(sp);
        // czas odtwarzania: zapisany czas, postoje > 60 s jako 2 s, bez czasu = 40 km/h
        pb[0] = 0;
        for (int i = 1; i < cur.n; i++) {
            const KML::Pt& p = cur.p[i];
            const KML::Pt& q = cur.p[i - 1];
            float dt;
            if (p.fl & KML::F_SEG) dt = 2.0f;
            else if (p.t && q.t && p.t >= q.t) dt = (p.t - q.t) > 60 ? 2.0f : (float)(p.t - q.t);
            else dt = (float)(KML::distM(q, p) / 11.1);
            if (dt < 0.05f) dt = 0.05f;
            pb[i] = pb[i - 1] + dt;
        }
    }

    const KML::Route* shown() { return curOk ? &cur : nullptr; }
    const float* cumDist() { return curOk ? cd : nullptr; }
    float totalDist() { return curOk ? (float)stt.dist : 0.0f; }
    float speedScale() { return spdScale; }

    uint16_t speedColor(float kmh) {                    // fiolet - niebieski - turkus - zielony - zolty - pomaranczowy - czerwony
        static const uint8_t R[7] = {170, 40, 0, 0, 255, 255, 255}, G[7] = {40, 110, 230, 220, 230, 140, 30}, B[7] = {255, 255, 255, 40, 0, 0, 30};
        float x = spdScale > 0 ? kmh / spdScale : 0;
        if (x < 0) x = 0;
        if (x > 1) x = 1;
        const float f = x * 6.0f;
        int i = (int)f;
        if (i > 5) i = 5;
        const float u = f - i;
        const int r = (int)(R[i] + (R[i + 1] - R[i]) * u), gg = (int)(G[i] + (G[i + 1] - G[i]) * u), b = (int)(B[i] + (B[i + 1] - B[i]) * u);
        return (uint16_t)(((r & 0xF8) << 8) | ((gg & 0xFC) << 3) | (b >> 3));
    }

    String shownTitle() { return curOk ? ascii(cur.name, 30) : String(""); }

    // ------------------------------------------------------------------ zrodla: moj slad (przejazdy) i pliki /t_*.trs

    struct Ent {
        uint8_t  kind;                  // 1 zapisana (plik), 2 przejazd ze sladu
        char     file[24];
        char     name[48];
        uint32_t t0, t1, op0, op1;
        float    dist;
        int32_t  n;
        bool     rel;
    };
    const int   ENT_MAX = 80;
    Ent*        ents = nullptr;
    int         entN = 0;
    int         entSaved = 0, entTrips = 0;

    const uint32_t TRIP_GAP_S = 900;    // przerwa > 15 min = nowy przejazd
    const double   TRIP_JUMP_M = 1000;  // skok pozycji (bez czasu UTC: nowy przejazd / przerwa w linii)

    // 02.12 (uzytkownik o przejezdzie 29.11: "start i meta byly w domu ... pewnie GPS zlapal jakis inny punkt trasy i
    // wywalil mnie daleko", "liczyc start od startu, a jak sa przerwania to je uwzgledniac? masz czas przejazdu, moze z
    // tego?"): koniec tamtego przejazdu to prawdziwa jazda 57 km/h, potem GPS stracil pozycje (HDOP 25) i odzyskal ja
    // dopiero w domu > 1 km dalej - skok > 1 km dzielil przejazd, a krotka koncowka w domu odpadala (< 5 pkt / 100 m).
    // Teraz decyduje czas: przerwa do 15 min (UTC) = ten sam przejazd (linia prosta, liczy sie w dystansie i czasie);
    // punkt z nierealna predkoscia wzgledem ostatniego dobrego = blad GPS, pomijany (3 kolejne blisko siebie = blad
    // byl wczesniej - nowe miejsce przyjete).
    // Symulacja na sladzie TKN-8 z 01.12: smieci GPS = HDOP 25,4 (znacznik braku pozycji) albo 0 satelitow i skoki o
    // dziesiatki km; poczatek jazdy z 3-4 sat. i HDOP 10-18 to prawdziwe pozycje (zostaja). 300 km/h przepuszczalo smieci.
    const double   TRIP_GLITCH_KMH = 200;

    bool tpInvalid(const MAP_Utils::TrackPoint& p) {   // pozycja bez fixu (punkty sprzed 17.11 bez tych danych: 255)
        return p.hdop10 != 255 && (p.hdop10 >= 250 || p.sats == 0);
    }

    double tpDist(const MAP_Utils::TrackPoint& a, const MAP_Utils::TrackPoint& b) {
        KML::Pt A = {a.la, a.lo, 0, 0, 0, 0, 0}, B = {b.la, b.lo, 0, 0, 0, 0, 0};
        return KML::distM(A, B);
    }

    bool tpTimeGap(const MAP_Utils::TrackPoint& q, const MAP_Utils::TrackPoint& p) {   // przerwa = nowy przejazd
        if (q.utc && p.utc) return p.utc > q.utc + TRIP_GAP_S;
        return p.op > q.op + TRIP_GAP_S;
    }

    bool tpPlausible(const MAP_Utils::TrackPoint& q, const MAP_Utils::TrackPoint& p, double s) {
        if (s <= TRIP_JUMP_M) return true;
        if (!q.utc || !p.utc) return true;              // bez czasu nie wiadomo (skok obsluguje wywolujacy)
        const uint32_t dt = p.utc > q.utc ? p.utc - q.utc : 0;
        return dt > 0 && s / dt * 3.6 <= TRIP_GLITCH_KMH;
    }

    struct TrackFilter {                                // bledy GPS w sladzie (te same w liscie i w trasie)
        MAP_Utils::TrackPoint q, r;
        bool have = false;
        int  rejN = 0;
        void reset(const MAP_Utils::TrackPoint& p) { q = p; have = true; rejN = 0; }
        bool accept(const MAP_Utils::TrackPoint& p) {   // false = blad GPS (pominiety)
            if (!have) { reset(p); return true; }
            if (tpPlausible(q, p, tpDist(q, p))) { q = p; rejN = 0; return true; }
            if (rejN && tpDist(r, p) <= 300.0) rejN++;
            else rejN = 1;
            r = p;
            if (rejN >= 3) { q = p; rejN = 0; return true; }
            return false;
        }
    };

    // przejazdy z mojego sladu (od najnowszego); fn(trip) dla kazdego
    template <typename F> void scanTrips(F fn) {
        const int n = MAP_Utils::trackExportBegin();
        if (n < 2) return;
        MAP_Utils::TrackPoint q, p;
        memset(&q, 0, sizeof(q));
        memset(&p, 0, sizeof(p));
        double d = 0;
        uint32_t op0 = 0, t0 = 0, opL = 0, tL = 0;
        bool allUtc = true;
        int cnt = 0;
        auto flush = [&]() {
            if (cnt >= 5 && d >= 100.0) {
                Ent e;
                memset(&e, 0, sizeof(e));
                e.kind = 2;
                e.op0 = op0; e.op1 = opL; e.t0 = allUtc ? t0 : 0; e.t1 = allUtc ? tL : 0;
                e.dist = (float)d; e.n = cnt; e.rel = !allUtc;
                if (allUtc) snprintf(e.name, sizeof(e.name), "Przejazd %s", dateTime(t0).c_str());
                else snprintf(e.name, sizeof(e.name), "Przejazd (bez daty)");
                fn(e);
            }
        };
        TrackFilter tf;
        for (int i = 0; i < n; i++) {
            if (!MAP_Utils::trackExportPoint(i, p)) break;
            if (tpInvalid(p)) continue;                 // 02.12: pozycja bez fixu
            bool split = !tf.have;
            if (!tf.have) {
                tf.reset(p);
            } else if (tpTimeGap(q, p)) {               // q = ostatni przyjety punkt
                split = true;
                tf.reset(p);
            } else {
                const MAP_Utils::TrackPoint qq = q;
                if (!tf.accept(p)) continue;            // 02.12: blad GPS - pominiety
                const double s = tpDist(qq, p);
                if (s > TRIP_JUMP_M && !(qq.utc && p.utc)) split = true;    // bez UTC: skok = nowy przejazd (jak dotad)
                if (!split) d += s;                     // 02.12: przerwa w GPS w przejezdzie - liczy sie (linia prosta)
            }
            if (split) {
                if (cnt) flush();
                d = 0; cnt = 0; allUtc = true;
                op0 = p.op; t0 = p.utc;
            }
            cnt++;
            if (!p.utc) allUtc = false;
            opL = p.op; tL = p.utc;
            q = p;
        }
        flush();
    }

    // 01.12: przejazd o tych granicach czasu pracy (identyfikator s_op0_op1 strony WWW, wiersz listy) -> jego UTC t0/t1.
    // Czas pracy po wylaczeniu wylacznikiem wracal do ostatniego zapisu (co 5 min): koncowka poprzedniej sesji ma te
    // same wartosci op co poczatek nastepnej - sam zakres op doklejal ja do przejazdu (zapis, KML, usuwanie).
    bool tripFind(uint32_t op0, uint32_t op1, Ent& out) {
        bool found = false;
        scanTrips([&](const Ent& e) {
            if (!found && e.op0 == op0 && e.op1 == op1) { out = e; found = true; }
        });
        return found;
    }

    // 01.12 (uzytkownik: "jak trasa jest zapisana to kasuj ja z dolnej linii"): przejazd juz zapisany jako trasa
    // (zapisane razem pokrywaja >= 80 % jego czasu - 02.12: suma, bo dawne czesci jednego przejazdu bywaja zapisane
    // osobno) nie pokazuje sie na liscie przejazdow
    bool tripSaved(const Ent& t, const Ent* sv, int n) {
        if (!t.t0 || !t.t1) return false;
        const uint32_t dur = t.t1 - t.t0;
        uint64_t cov = 0;
        for (int i = 0; i < n; i++) {
            const Ent& s = sv[i];
            if (s.kind != 1 || s.rel || !s.t0 || !s.t1) continue;
            const uint32_t a = s.t0 > t.t0 ? s.t0 : t.t0, b = s.t1 < t.t1 ? s.t1 : t.t1;
            if (b < a) continue;
            if (dur == 0) { if (s.t0 == t.t0) return true; continue; }
            cov += b - a;
        }
        return dur && cov * 5 >= (uint64_t)dur * 4;
    }

    // trasa z mojego sladu: punkty z czasem pracy w [op0, op1] (01.12: przejazd z listy - tez UTC w [t0, t1])
    bool buildFromTrack(KML::Route& r, uint32_t op0, uint32_t op1, const char* name) {
        KML::clear(r);
        uint32_t t0 = 0, t1 = 0;
        {
            Ent e;
            if (tripFind(op0, op1, e)) { t0 = e.t0; t1 = e.t1; }
        }
        const int n = MAP_Utils::trackExportBegin();
        MAP_Utils::TrackPoint p;
        int first = -1, last = -1;
        bool allUtc = true;
        for (int i = 0; i < n; i++) {
            if (!MAP_Utils::trackExportPoint(i, p)) break;
            if (p.op < op0) continue;
            if (p.op > op1) break;
            if (t0 && t1 && p.utc && (p.utc < t0 || p.utc > t1)) continue;     // 01.12: inna sesja, ten sam czas pracy
            if (first < 0) first = i;
            last = i;
            if (!p.utc) allUtc = false;
        }
        if (first < 0 || last - first < 1) return false;
        if (!KML::reserve(r, last - first + 1)) return false;
        const int kS = KML::addEx(r, "satelity", 0), kH = KML::addEx(r, "hdop", 1);
        MAP_Utils::TrackPoint q;
        memset(&q, 0, sizeof(q));
        bool haveQ = false;
        TrackFilter tf;
        for (int i = first; i <= last; i++) {
            if (!MAP_Utils::trackExportPoint(i, p)) break;
            if (t0 && t1 && p.utc && (p.utc < t0 || p.utc > t1)) continue;     // 02.12: jak przy wyborze zakresu
            if (tpInvalid(p)) continue;                 // 02.12: pozycja bez fixu - jak w liscie przejazdow
            bool seg = !haveQ;                          // przerwa w linii trasy
            if (!haveQ) {
                tf.reset(p);
            } else if (tpTimeGap(q, p)) {               // nagranie (N) przez przerwe > 15 min
                tf.reset(p);
                seg = true;
            } else {
                const MAP_Utils::TrackPoint qq = q;
                if (!tf.accept(p)) continue;            // 02.12: blad GPS - jak w liscie przejazdow
                if (tpDist(qq, p) > TRIP_JUMP_M && !(qq.utc && p.utc)) seg = true;
            }
            KML::Pt k;
            k.la = p.la; k.lo = p.lo;
            k.t = allUtc ? p.utc : p.op;
            k.alt = p.alt;
            k.spd10 = p.spd10;
            k.crs10 = p.crs;
            k.fl = seg ? KML::F_SEG : 0;
            if (!KML::reserve(r, r.n + 1)) return false;
            r.p[r.n] = k;
            for (int e = 0; e < r.nEx; e++) r.ex[e][r.n] = NAN;
            if (kS >= 0 && p.sats) r.ex[kS][r.n] = p.sats;
            if (kH >= 0 && p.hdop10 != 255) r.ex[kH][r.n] = p.hdop10 / 10.0f;
            r.n++;
            q = p;
            haveQ = true;
        }
        r.relTime = !allUtc;
        r.spdSrc = 1;
        strncpy(r.name, name, KML::NAME_LEN - 1);
        return r.n >= 2;
    }

    bool readFile(const char* path, uint8_t*& buf, size_t& len) {
        buf = nullptr;
        len = 0;
        File f = SPIFFS.open(path, FILE_READ);
        if (!f) return false;
        len = f.size();
        buf = (uint8_t*)psAlloc(len + 1);
        if (!buf) { f.close(); return false; }
        const size_t got = f.read(buf, len);
        f.close();
        if (got != len) { psFree(buf); buf = nullptr; return false; }
        return true;
    }

    bool loadSaved(KML::Route& r, const char* path, String& err) {
        uint8_t* b;
        size_t n;
        if (!readFile(path, b, n)) { err = "nie moge czytac pliku"; return false; }
        char e[64];
        const bool ok = KML::trsDecode(b, n, r, e, sizeof(e));
        psFree(b);
        if (!ok) err = e;
        return ok;
    }

    template <typename F> void scanSaved(F fn) {
        File root = SPIFFS.open("/");
        if (!root) return;
        File f = root.openNextFile();
        while (f) {
            String nm = f.name();
            if (!nm.startsWith("/")) nm = "/" + nm;
            if (nm.startsWith("/t_") && nm.endsWith(".trs") && nm.length() < 24) {
                uint8_t h[KML::TRS_HDR];
                KML::TrsInfo in;
                if (f.read(h, sizeof(h)) == sizeof(h) && KML::trsInfo(h, sizeof(h), in)) {
                    Ent e;
                    memset(&e, 0, sizeof(e));
                    e.kind = 1;
                    strncpy(e.file, nm.c_str(), sizeof(e.file) - 1);
                    strncpy(e.name, in.name, sizeof(e.name) - 1);
                    e.t0 = in.t0; e.t1 = in.t1; e.dist = in.distM; e.n = (int32_t)in.n; e.rel = in.relTime;
                    e.op0 = in.created;             // sortowanie zapisanych: od najnowszego zapisu
                    fn(e);
                }
            }
            f.close();
            f = root.openNextFile();
        }
        root.close();
    }

    uint32_t spiffsFree() {
        const size_t t = SPIFFS.totalBytes(), u = SPIFFS.usedBytes();
        return t > u ? (uint32_t)(t - u) : 0;
    }

    const size_t   SAVE_BUDGET = 180 * 1024;        // jedna trasa w SPIFFS (wieksza = uproszczona)
    const size_t   SPIFFS_RESERVE = 96 * 1024;      // zapas dla sladu, stacji, wiadomosci, obrazow

    // zapis trasy jako /t_XXXXXXXX.trs (uproszczenie, gdy za duza); msg = opis wyniku
    bool saveRoute(KML::Route& r, String& msg, String& fileOut) {
        if (r.n < 2 && !r.nW) { msg = "za malo punktow"; return false; }
        r.created = MAP_Utils::clockOk() ? (uint32_t)now() : 0;
        if (r.n > 25000) KML::decimate(r, 25000);      // i tak sie nie zmiesci w SPIFFS - mniej pamieci na kodowanie
        size_t cap = KML::trsSize(r);
        uint8_t* buf = (uint8_t*)psAlloc(cap);
        if (!buf) { msg = "brak pamieci"; return false; }
        size_t n = KML::trsEncode(r, buf, cap);
        for (int it = 0; it < 4 && n > SAVE_BUDGET; it++) {          // za duza: co k-ty punkt
            const int target = (int)((double)r.n * SAVE_BUDGET / n * 0.92);
            KML::decimate(r, target < 50 ? 50 : target);
            n = KML::trsEncode(r, buf, cap);
        }
        if (!n) { psFree(buf); msg = "blad zapisu (bufor)"; return false; }
        const uint32_t fr = spiffsFree();
        if (fr < n + SPIFFS_RESERVE) {
            psFree(buf);
            msg = "za malo miejsca: trasa " + String((unsigned)(n / 1024)) + " KB, wolne " + String((unsigned)(fr / 1024)) +
                  " KB (usun stara trase)";
            return false;
        }
        uint32_t id = r.created ? r.created : (0x40000000u | MAP_Utils::opNow());
        char path[24];
        for (int k = 0; k < 50; k++, id++) {
            snprintf(path, sizeof(path), "/t_%08lx.trs", (unsigned long)id);
            if (!SPIFFS.exists(path)) break;
        }
        const bool ok = fsWriteChecked(SPIFFS, path, buf, n);
        psFree(buf);
        if (!ok) { SPIFFS.remove(path); msg = "zapis nieudany (SPIFFS)"; return false; }
        fileOut = path;
        msg = "zapisano " + String(r.n) + " pkt, " + String((unsigned)((n + 1023) / 1024)) + " KB" +
              (r.decimated ? " (uproszczona o " + String(r.decimated) + " pkt)" : String(""));
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "TRASY", "zapis %s '%s': %s", path, r.name, msg.c_str());
        return true;
    }

    // ------------------------------------------------------------------ nagrywanie (N)

    uint32_t    recOp = 0, recUtc = 0;              // 0 = nie nagrywa
    bool        recLoaded = false;

    void recLoad() {
        if (recLoaded) return;
        recLoaded = true;
        Preferences p;
        if (p.begin("trasy", true)) {
            recOp = p.getUInt("rec", 0);
            recUtc = p.getUInt("recu", 0);
            p.end();
        }
        if (recOp > MAP_Utils::opNow() + 60) recOp = 0;     // uszkodzony zapis (zegar pracy sie nie cofa)
    }

    void recSave() {
        Preferences p;
        if (p.begin("trasy", false)) {
            p.putUInt("rec", recOp);
            p.putUInt("recu", recUtc);
            p.end();
        }
    }

    bool recording() {
        recLoad();
        return recOp != 0;
    }

    uint32_t recSeconds() { return recording() ? MAP_Utils::opNow() - recOp : 0; }

    // ------------------------------------------------------------------ ekrany

    enum Scr : uint8_t { S_LIST, S_DET, S_NAME, S_ASK };
    Scr         scr = S_LIST;
    int         sel = 0, top = 0;
    bool        dirty = true;
    String      note;
    uint32_t    noteMs = 0, drawMs = 0;
    String      nameBuf;
    uint8_t     nameFor = 0;                        // 1 zapis przejazdu (curOp0..1), 2 koniec nagrywania
    uint32_t    nameOp0 = 0, nameOp1 = 0;
    const int   ROWS = 13, RH = 13, Y0 = 34;

    void say(const String& s) {
        note = s;
        noteMs = millis();
        dirty = true;
    }

    void buildList() {
        if (!ents) ents = (Ent*)psAlloc(sizeof(Ent) * ENT_MAX);
        entN = entSaved = entTrips = 0;
        if (!ents) return;
        scanSaved([](const Ent& e) {
            if (entN < ENT_MAX) { ents[entN++] = e; entSaved++; }
        });
        for (int a = 1; a < entSaved; a++) {            // zapisane: od najnowszego
            Ent v = ents[a];
            int b = a - 1;
            while (b >= 0 && ents[b].op0 < v.op0) { ents[b + 1] = ents[b]; b--; }
            ents[b + 1] = v;
        }
        Ent* trips = (Ent*)psAlloc(sizeof(Ent) * ENT_MAX);
        int tn = 0;
        if (trips) {
            scanTrips([&](const Ent& e) {
                if (tripSaved(e, ents, entSaved)) return;          // 01.12: juz zapisany jako trasa
                if (tn < ENT_MAX) trips[tn++] = e;
                else { memmove(trips, trips + 1, sizeof(Ent) * (ENT_MAX - 1)); trips[ENT_MAX - 1] = e; }
            });
            for (int i = tn - 1; i >= 0 && entN < ENT_MAX; i--) { ents[entN++] = trips[i]; entTrips++; }   // najnowszy pierwszy
            psFree(trips);
        }
        if (sel >= entN) sel = entN ? entN - 1 : 0;
        if (sel < 0) sel = 0;
    }

    bool openEnt(int i) {
        if (i < 0 || i >= entN) return false;
        const Ent& e = ents[i];
        String err;
        bool ok;
        if (e.kind == 1) {
            ok = loadSaved(cur, e.file, err);
            strncpy(curFile, e.file, sizeof(curFile) - 1);
        } else {
            ok = buildFromTrack(cur, e.op0, e.op1, e.name);
            if (!ok) err = "przejazd juz nadpisany w sladzie";
            curFile[0] = 0;
            curOp0 = e.op0;
            curOp1 = e.op1;
        }
        curKind = e.kind;
        if (!ok) {
            curOk = false;
            say("Nie otwieram: " + err);
            return false;
        }
        computeStats();
        return curOk;
    }

    void drawHead(const String& title, bool red = false) {
        g().fillRect(0, 0, 320, 18, red ? 0xA000 : 0x0410);
        TFTCANVAS_Utils::fontNormal();
        g().setTextColor(0xFFFF);
        g().setCursor(4, 14);
        g().print(title);
        if (recording()) {                              // nagrywanie: czerwone REC + czas
            const uint32_t s = recSeconds();
            char b[16];
            snprintf(b, sizeof(b), "REC %u:%02u", (unsigned)(s / 60), (unsigned)(s % 60));
            g().fillCircle(246, 9, 4, 0xF800);
            txt(254, 6, b, 0xF800);
        }
    }

    void drawBottom(const String& l1, const String& l2) {
        g().fillRect(0, 216, 320, 24, 0x39E7);
        const bool nt = note.length() && millis() - noteMs < 4000;
        txt(2, 218, (nt ? note : l1).substring(0, 53), nt ? 0xFFE0 : 0xFFFF);
        txt(2, 229, l2.substring(0, 53), 0xFFFF);
    }

    void drawList() {
        TFTCANVAS_Utils::clear();
        drawHead("TRASY: " + String(entN));
        txt(2, 22, "zapisane " + String(entSaved) + "  przejazdy ze sladu " + String(entTrips) + "  wolne " +
                   String((unsigned)(spiffsFree() / 1024)) + " KB", 0x8410);
        if (!entN) {
            txt(10, 70, "Brak tras. Przejazdy pojawia sie same z mojego", 0x8410);
            txt(10, 82, "sladu GPS; N = nagrywanie, pliki KML z panelu WWW", 0x8410);
            txt(10, 94, "(Pliki -> Trasy i KML -> Wyslij KML do T-Decka).", 0x8410);
        }
        if (sel < top) top = sel;
        if (sel >= top + ROWS) top = sel - ROWS + 1;
        if (top < 0) top = 0;
        for (int r = 0; r < ROWS && top + r < entN; r++) {
            const Ent& e = ents[top + r];
            const int y = Y0 + r * RH;
            if (top + r == sel) g().fillRect(0, y - 2, 314, RH, 0x0410);
            g().fillCircle(6, y + 3, 3, e.kind == 1 ? 0xFD20 : 0xAFE5);     // pomaranczowa = zapisana, limonka = przejazd
            const String when = e.t0 ? dateTime(e.t0) : String("-- bez daty --");
            txt(13, y, when, 0xFFFF);
            String inf = km1(e.dist);
            if (e.t1 > e.t0) inf += " " + durShort(e.t1 - e.t0);
            const int ix = 311 - 6 * (int)inf.length();
            const int nx = 13 + 6 * 12;
            const int room = (ix - 6 - nx) / 6;
            String nm = e.kind == 1 ? ascii(e.name, 40) : String("przejazd");
            if (room > 2) txt(nx, y, nm.substring(0, room), e.kind == 1 ? 0xFFE0 : 0xBDF7);
            txt(ix, y, inf, 0xC618);
        }
        if (entN > ROWS) {
            const int y0 = Y0 - 2, h = ROWS * RH;
            g().fillRect(315, y0, 4, h, 0x2104);
            int th = h * ROWS / entN;
            if (th < 8) th = 8;
            g().fillRect(315, y0 + (h - th) * top / (entN - ROWS), 4, th, 0xFFFF);
        }
        drawBottom("W/S ENTER szczeg. M mapa O odtworz V nawigacja",
                   String(recording() ? "N stop+zapisz" : "N nagrywaj") + " Z zapisz K usun I info Q mapa");
        if (scr == S_ASK && sel < entN) {
            g().fillRect(0, 0, 320, 22, 0xA000);
            txt(3, 2, (ents[sel].kind == 1 ? "USUNAC TRASE " + ascii(ents[sel].name, 34) + "?"
                                           : "USUNAC PRZEJAZD " + (ents[sel].t0 ? dateTime(ents[sel].t0) : String("bez daty")) +
                                             " (" + km1(ents[sel].dist) + ")?").substring(0, 52), 0xFFFF);
            txt(3, 12, "ENTER = tak      Backspace = nie", 0xFFE0);
        }
    }

    void drawChart(int x0, int y0, int w, int h) {      // predkosc (slupki w kolorach) i wysokosc (linia) wg dystansu
        g().drawRect(x0 - 1, y0 - 1, w + 2, h + 2, 0x4208);
        if (!curOk || cur.n < 2 || stt.dist <= 0) return;
        const float vs = spdScale > 0 ? spdScale * 1.15f : 50;
        for (int x = 0; x < w; x++) {
            const double d0 = stt.dist * x / w, d1 = stt.dist * (x + 1) / w;
            int lo = 0, hi = cur.n - 1;                 // pierwszy punkt z cd >= d0 (szukanie binarne)
            while (lo < hi) { const int m = (lo + hi) / 2; if (cd[m] < d0) lo = m + 1; else hi = m; }
            float v = -1;
            for (int i = lo; i < cur.n && cd[i] <= d1 + 0.01; i++)
                if (cur.p[i].spd10 != 0xFFFF && cur.p[i].spd10 / 10.0f > v) v = cur.p[i].spd10 / 10.0f;
            if (v < 0 && lo < cur.n && cur.p[lo].spd10 != 0xFFFF) v = cur.p[lo].spd10 / 10.0f;
            if (v < 0) continue;
            int bh = (int)(v / vs * h);
            if (bh > h) bh = h;
            if (bh > 0) g().drawFastVLine(x0 + x, y0 + h - bh, bh, speedColor(v));
        }
        if (stt.hasAlt && stt.altMax > stt.altMin) {
            int px = -1, py = 0;
            const float ar = (float)(stt.altMax - stt.altMin);
            for (int x = 0; x < w; x += 2) {
                const double dd = stt.dist * x / w;
                int lo = 0, hi = cur.n - 1;
                while (lo < hi) { const int m = (lo + hi) / 2; if (cd[m] < dd) lo = m + 1; else hi = m; }
                int i = lo;
                while (i < cur.n && cur.p[i].alt == KML::ALT_NONE) i++;
                if (i >= cur.n) continue;
                const int y = y0 + h - 2 - (int)((cur.p[i].alt - stt.altMin) / ar * (h - 4));
                if (px >= 0) g().drawLine(x0 + px, py, x0 + x, y, 0xFFFF);
                px = x;
                py = y;
            }
        }
        txt(x0 + 2, y0 + 1, String((int)lroundf(vs)) + " km/h", 0xC618);
        if (stt.hasAlt && stt.altMax > stt.altMin) txt(x0 + w - 6 * 12, y0 + 1, "biala: wys.", 0xC618);
        txt(x0 + w - 6 * (int)km1(stt.dist).length() - 2, y0 + h - 9, km1(stt.dist), 0xC618);
    }

    void drawDet() {
        TFTCANVAS_Utils::clear();
        drawHead(ascii(cur.name, 27));
        int y = 23;
        auto line = [&](const String& s, uint16_t col) {
            txt(3, y, s.substring(0, 53), col);
            y += 11;
        };
        if (stt.hasT && !cur.relTime)
            line("Data: " + dateTime(stt.t0, true, true) + " - " + clockOf(stt.t1) + " " + Utils::tzName(), 0xFFFF);
        else if (stt.hasT)
            line("Bez daty (czas pracy T-Decka - GPS bez zegara)", 0xFFFF);
        else
            line("Bez czasu w pliku (odtwarzanie: 40 km/h)", 0xFFFF);
        if (stt.dur) line("Czas: " + dur(stt.dur) + (stt.moving ? "   w ruchu " + dur(stt.moving) : String("")), 0xFFFF);
        line("Dystans: " + km1(stt.dist) + "   punktow " + String(cur.n) + (stt.nSeg > 1 ? " (odcinki " + String(stt.nSeg) + ")" : String("")), 0xFFFF);
        if (stt.hasSpd || stt.vavg > 0) {
            String s = "Predkosc:";
            if (stt.vavg > 0) s += " sr. " + String(stt.vavg, 1);
            if (stt.vmov > 0) s += "  w ruchu " + String(stt.vmov, 1);
            if (stt.vmax > 0) s += "  max " + String((int)lroundf(stt.vmax));
            line(s + " km/h", 0xFFFF);
        }
        if (stt.hasAlt) line("Wysokosc: " + String(stt.altMin) + ".." + String(stt.altMax) + " m  podjazdy +" + String(stt.up) +
                             " / -" + String(stt.down) + " m", 0xFFFF);
        {
            String s = "Dane:";
            if (stt.hasSpd) s += cur.spdSrc == 4 ? " predkosc(liczona)" : (cur.spdSrc == 2 ? " predkosc(m/s)" : (cur.spdSrc == 3 ? " predkosc(wezly)" : " predkosc"));
            bool crs = false;
            for (int i = 0; i < cur.n && !crs; i++) if (cur.p[i].crs10 != 0xFFFF) crs = true;
            if (crs) s += " kurs";
            if (stt.hasAlt) s += " wysokosc";
            for (int k = 0; k < cur.nEx; k++) s += " " + ascii(cur.exName[k], 12);
            line(s, 0xBDF7);
        }
        String src = curKind == 1 ? String("zapisana trasa") : String("przejazd z mojego sladu (Z = zapisz)");
        if (cur.nW) src += "  punkty nazwane: " + String(cur.nW);
        line(src, 0xBDF7);
        drawChart(4, 124, 312, 86);
        drawBottom("O/ENTER odtworz  M mapa  V nawigacja  Z zapisz",
                   "K usun  B/N poprzednia/nastepna  I info  Q lista");
    }

    void drawName() {
        TFTCANVAS_Utils::clear();
        drawHead(nameFor == 2 ? "ZAPIS NAGRANIA" : "ZAPISZ TRASE");
        txt(6, 34, "Nazwa trasy (litery, cyfry, spacje):", 0xFFFF);
        g().fillRect(4, 48, 312, 22, 0x2104);
        TFTCANVAS_Utils::fontNormal();
        g().setTextColor(0xFFFF);
        g().setCursor(8, 64);
        const String show = nameBuf.length() > 25 ? nameBuf.substring(nameBuf.length() - 25) : nameBuf;
        g().print(show + "_");
        txt(6, 82, "ENTER = zapisz w T-Decku (lista TRASY, panel WWW)", 0xBDF7);
        txt(6, 94, "Backspace = kasuj znak, na pustym = anuluj", 0xBDF7);
        if (nameFor == 2) txt(6, 112, "Nagranie: " + km1(stt.dist) + ", " + String(cur.n) + " pkt", 0xFFE0);
        drawBottom("ENTER zapisz  Backspace kasuj / anuluj", "Alt + klawisz = cyfry i znaki");
    }

    void screenDraw() {
        drawMs = millis();
        dirty = false;
        switch (scr) {
            case S_DET:  drawDet(); break;
            case S_NAME: drawName(); break;
            default:     drawList(); break;
        }
        TFTCANVAS_Utils::push();
    }

    bool screenDirty() {
        const uint32_t now = millis();
        if (note.length() && now - noteMs >= 4000 && now - noteMs < 4300) dirty = true;      // koniec komunikatu
        if (recording() && scr != S_NAME && now - drawMs >= 1000) dirty = true;               // czas nagrywania
        return dirty;
    }

    bool textEntry() { return scr == S_NAME; }

    void screenInvalidate() { dirty = true; }

    String asciiName(const char* s, int maxLen) { return ascii(s, maxLen); }

    void screenEnter() {
        recLoad();
        scr = S_LIST;
        buildList();
        dirty = true;
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "TRASY", "lista: zapisane %d, przejazdy %d, wolne %u KB", entSaved,
                   entTrips, (unsigned)(spiffsFree() / 1024));
    }

    void screenBack() {
        scr = curOk ? S_DET : S_LIST;
        dirty = true;
    }

    void startName(uint8_t forWhat, const String& def) {
        nameFor = forWhat;
        nameBuf = def;
        scr = S_NAME;
        dirty = true;
    }

    void finishName(bool save) {
        if (!save) {
            if (nameFor == 2) {                         // anulowany zapis nagrania: nagrywanie zostaje zatrzymane
                say("Nagranie NIE zapisane (slad zostaje w przejazdach)");
            } else {
                say("Nie zapisuje");
            }
            scr = nameFor == 1 && curOk ? S_DET : S_LIST;
            return;
        }
        String nm = nameBuf;
        nm.trim();
        if (!nm.length()) nm = "Trasa";
        KML::Route& r = cur;                            // nagranie / przejazd jest w cur (pokazany wczesniej)
        {                                               // 01.12 (uzytkownik: "zawiesil sie przy zapisywaniu trasy"): zapis
            g().fillRect(0, 216, 320, 24, 0x39E7);      // blokuje petle (kodowanie + SPIFFS z kontrola, kilka s) - od razu
            txt(2, 218, "Zapisuje trase - chwile...", 0xFFE0);      // widac, ze pracuje
            txt(2, 229, String(r.n) + " pkt", 0xFFFF);
            TFTCANVAS_Utils::pushRegion(0, 216, 320, 24);
        }
        const uint32_t sv0 = millis();
        strncpy(r.name, nm.c_str(), KML::NAME_LEN - 1);
        r.name[KML::NAME_LEN - 1] = 0;
        String msg, file;
        const bool saved = saveRoute(r, msg, file);
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "TRASY", "zapis z ekranu: %s, %u ms", saved ? "OK" : "NIE",
                   (unsigned)(millis() - sv0));
        if (saved) {
            computeStats();
            curKind = 1;
            strncpy(curFile, file.c_str(), sizeof(curFile) - 1);
            buildList();
            for (int i = 0; i < entN; i++) if (ents[i].kind == 1 && !strcmp(ents[i].file, curFile)) sel = i;
            say("Zapisano: " + ascii(r.name, 20) + " - " + msg);
            scr = S_DET;
        } else {
            say("NIE zapisano: " + msg);
            scr = curOk ? S_DET : S_LIST;
        }
    }

    void recToggle() {
        recLoad();
        if (!recOp) {
            recOp = MAP_Utils::opNow();
            recUtc = MAP_Utils::clockOk() ? (uint32_t)now() : 0;
            recSave();
            say("NAGRYWANIE wlaczone - N = stop i zapis");
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "TRASY", "nagrywanie start (czas pracy %u)", (unsigned)recOp);
            return;
        }
        const uint32_t op0 = recOp, u0 = recUtc;
        recOp = recUtc = 0;
        recSave();
        String def = "Nagranie " + (u0 ? dateTime(u0) : String("bez daty"));
        if (!buildFromTrack(cur, op0, MAP_Utils::opNow() + 5, def.c_str())) {
            curOk = false;
            say("Nagranie zatrzymane - za malo punktow (stales?)");
            buildList();
            return;
        }
        computeStats();
        curKind = 2;
        startName(2, def);
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "TRASY", "nagrywanie stop: %d pkt", cur.n);
    }

    uint8_t screenKey(uint8_t k) {
        menuTime = millis();
        dirty = true;
        const bool back = k == 'q' || k == 'Q' || k == 27 || k == 8 || k == 180;
        if (scr == S_NAME) {
            if (k == 13) finishName(true);
            else if (k == 8 || k == 27) {
                if (nameBuf.length()) nameBuf.remove(nameBuf.length() - 1);
                else finishName(false);
            } else if (k == 180 && !nameBuf.length()) finishName(false);
            else if (k >= 32 && k < 127 && nameBuf.length() < 40) nameBuf += (char)k;
            return A_NONE;
        }
        if (scr == S_ASK) {
            scr = S_LIST;
            if (k == 13 && sel < entN && ents[sel].kind == 1) {
                const String nm = ascii(ents[sel].name, 24);
                SPIFFS.remove(ents[sel].file);
                if (curKind == 1 && !strcmp(curFile, ents[sel].file)) curOk = false;
                buildList();
                say("Usunieto: " + nm);
            } else if (k == 13 && sel < entN && ents[sel].kind == 2) {      // 30.11: przejazd ze sladu
                const Ent e = ents[sel];
                const int n = MAP_Utils::trackDeleteOps(e.op0, e.op1, e.t0, e.t1);   // 01.12: + UTC
                if (curKind == 2 && curOp0 == e.op0) curOk = false;
                buildList();
                say(n > 0 ? "Usunieto przejazd " + (e.t0 ? dateTime(e.t0) : String("")) + " (" + String(n) + " pkt sladu)"
                          : String("Nie udalo sie usunac przejazdu"));
            } else {
                say("Nie usuwam");
            }
            return A_NONE;
        }
        if (k == 'i' || k == 'I') {
            INFO_Screen::show(INFO_Screen::INFO_TRASY, true);
            dirty = false;
            return 255;                                 // INFO na ekranie (mapa zamyka klawiszem)
        }
        if (k == 'n' || k == 'N') {
            if (scr == S_DET) {                         // w szczegolach N = nastepna trasa (B/N); nagrywanie N na liscie
                if (sel + 1 < entN) { sel++; if (!openEnt(sel)) scr = S_LIST; }
                return A_NONE;
            }
            recToggle();
            return A_NONE;
        }
        if (scr == S_DET) {
            switch (k) {
                case 13: case 'o': case 'O': return curOk ? A_PLAY : A_NONE;
                case 'm': case 'M': return curOk ? A_MAP : A_NONE;
                case 'v': case 'V': return curOk ? A_NAV : A_NONE;
                case 'z': case 'Z':
                    if (!curOk) return A_NONE;
                    if (curKind == 1) { say("Ta trasa jest juz zapisana"); return A_NONE; }
                    startName(1, String(cur.name));
                    return A_NONE;
                case 'k': case 'K':                     // 30.11: zapisana trasa albo przejazd ze sladu (z pytaniem)
                    scr = S_ASK;
                    return A_NONE;
                case 'b': case 'B':
                    if (sel > 0) { sel--; if (!openEnt(sel)) scr = S_LIST; }
                    return A_NONE;
                default:
                    if (back) { scr = S_LIST; return A_NONE; }
                    return A_NONE;
            }
        }
        switch (k) {                                    // lista
            case 181: case 'w': case 'W': if (sel > 0) sel--; break;
            case 182: case 's': case 'S': if (sel + 1 < entN) sel++; break;
            case 13: case 183:
                if (openEnt(sel)) scr = S_DET;
                break;
            case 'm': case 'M': case 'o': case 'O': case 'v': case 'V':
                if (!openEnt(sel)) break;
                scr = S_DET;
                return (k == 'm' || k == 'M') ? A_MAP : ((k == 'o' || k == 'O') ? A_PLAY : A_NAV);
            case 'z': case 'Z':
                if (sel >= entN) break;
                if (ents[sel].kind == 1) { say("Ta trasa jest juz zapisana"); break; }
                if (openEnt(sel)) startName(1, String(ents[sel].name));
                break;
            case 'k': case 'K':
                if (sel < entN) scr = S_ASK;            // 30.11: tez przejazd ze sladu
                break;
            default:
                if (back) return A_EXIT;
                break;
        }
        return A_NONE;
    }

    void screenTouch(uint8_t ev, uint16_t x, uint16_t y) {
        (void)x;
        if (ev != 2) return;
        dirty = true;
        if (scr == S_ASK) { scr = S_LIST; say("Nie usuwam"); return; }
        if (scr != S_LIST) return;
        if (y < Y0 - 2 || y >= Y0 - 2 + ROWS * RH) return;
        const int i = top + (y - (Y0 - 2)) / RH;
        if (i >= entN) return;
        if (i == sel) { if (openEnt(sel)) scr = S_DET; }
        else sel = i;
    }

    // ------------------------------------------------------------------ odtwarzanie

    static const float MULT[8] = {1, 2, 5, 10, 20, 50, 100, 200};
    double      pbNow = 0;
    uint32_t    pbLastMs = 0;
    bool        paused = true, atEnd = false;
    int         multI = 3, pIdx = 0;
    float       lastCrs = 0;
    uint32_t    seekNoteMs = 0;

    void replayStart() {
        pbNow = 0;
        pIdx = 0;
        paused = false;
        atEnd = false;
        pbLastMs = millis();
        if (curOk && cur.n > 1) lastCrs = (float)KML::bearing(cur.p[0], cur.p[1]);
    }

    void locate() {
        if (!curOk || cur.n < 1) return;
        if (pIdx >= cur.n) pIdx = cur.n - 1;
        if (pIdx < 0) pIdx = 0;
        while (pIdx + 1 < cur.n && pb[pIdx + 1] <= pbNow) pIdx++;
        while (pIdx > 0 && pb[pIdx] > pbNow) pIdx--;
    }

    void replayTick() {
        const uint32_t now = millis();
        if (!curOk || cur.n < 2) return;
        if (paused) { pbLastMs = now; return; }
        pbNow += (now - pbLastMs) / 1000.0 * MULT[multI];
        pbLastMs = now;
        if (pbNow >= pb[cur.n - 1]) {
            pbNow = pb[cur.n - 1];
            atEnd = paused = true;
        }
        locate();
    }

    bool replayPos(Pos& o) {
        if (!curOk || cur.n < 1) return false;
        locate();
        const int i = pIdx, j = pIdx + 1 < cur.n ? pIdx + 1 : pIdx;
        const KML::Pt& a = cur.p[i];
        const KML::Pt& b = cur.p[j];
        float f = 0;
        const bool jump = j != i && (b.fl & KML::F_SEG);
        if (j != i && !jump && pb[j] > pb[i]) f = (float)((pbNow - pb[i]) / (pb[j] - pb[i]));
        if (f < 0) f = 0;
        if (f > 1) f = 1;
        o.lat = (a.la + (b.la - a.la) * (double)f) * 1e-6;
        o.lon = (a.lo + (b.lo - a.lo) * (double)f) * 1e-6;
        o.gap = j != i && a.t && b.t && b.t > a.t + 60;
        o.rel = cur.relTime;
        o.t = a.t ? (b.t && !o.gap && b.t >= a.t ? a.t + (uint32_t)lroundf((b.t - a.t) * f) : a.t) : 0;
        if (a.alt != KML::ALT_NONE && b.alt != KML::ALT_NONE) o.alt = a.alt + (b.alt - a.alt) * f;
        else o.alt = a.alt != KML::ALT_NONE ? a.alt : NAN;
        if (a.spd10 != 0xFFFF && b.spd10 != 0xFFFF && !jump) o.kmh = (a.spd10 + (b.spd10 - a.spd10) * f) / 10.0f;
        else if (a.spd10 != 0xFFFF) o.kmh = a.spd10 / 10.0f;
        else if (a.t && b.t && b.t > a.t && !o.gap) o.kmh = (float)(KML::distM(a, b) / (b.t - a.t) * 3.6);
        else o.kmh = -1;
        if (j != i && !jump && KML::distM(a, b) > 2.0) lastCrs = (float)KML::bearing(a, b);
        else if (a.crs10 != 0xFFFF) lastCrs = a.crs10 / 10.0f;
        o.crs = lastCrs;
        o.idx = i;
        o.end = atEnd;
        o.paused = paused;
        o.mult = MULT[multI];
        o.distM = cd[i] + (j != i && !jump ? (cd[j] - cd[i]) * f : 0);
        o.totalM = (float)stt.dist;
        o.pbNow = (uint32_t)pbNow;
        o.pbTotal = (uint32_t)pb[cur.n - 1];
        return true;
    }

    bool replayKey(uint8_t k) {
        if (!curOk) return false;
        switch (k) {
            case 13: case ' ':
                if (atEnd) { replayStart(); return true; }
                paused = !paused;
                pbLastMs = millis();
                return true;
            case 'y': case 'Y': if (multI > 0) multI--; return true;
            case 'u': case 'U': if (multI < 7) multI++; return true;
            case 'a': case 'A': case 180:
                pbNow -= 60 * (MULT[multI] >= 50 ? 5 : 1);
                if (pbNow < 0) pbNow = 0;
                atEnd = false;
                locate();
                return true;
            case 'd': case 'D': case 183:
                pbNow += 60 * (MULT[multI] >= 50 ? 5 : 1);
                if (pbNow > pb[cur.n - 1]) pbNow = pb[cur.n - 1];
                locate();
                return true;
            default: return false;
        }
    }

    // ------------------------------------------------------------------ nawigacja po trasie (na zywo)

    int navLast = -1;

    bool navProgress(double lat, double lon, float& remainM, float& offM, int& idx) {
        if (!curOk || cur.n < 2) return false;
        const double kx = 111320.0 * cos(lat * DEG_TO_RAD), ky = 111132.0;
        auto d2 = [&](int i) {
            const double dx = (cur.p[i].lo * 1e-6 - lon) * kx, dy = (cur.p[i].la * 1e-6 - lat) * ky;
            return dx * dx + dy * dy;
        };
        int best = -1;
        double bd = 1e18;
        if (navLast >= 0) {
            const int a = navLast > 40 ? navLast - 40 : 0, b = navLast + 400 < cur.n ? navLast + 400 : cur.n;
            for (int i = a; i < b; i++) { const double v = d2(i); if (v < bd) { bd = v; best = i; } }
        }
        if (best < 0 || bd > 300.0 * 300.0) {           // zgubiony: cala trasa
            for (int i = 0; i < cur.n; i++) { const double v = d2(i); if (v < bd) { bd = v; best = i; } }
        }
        navLast = best;
        // rzut na sasiedni odcinek (dokladniej niz do punktu)
        double off = sqrt(bd), along = 0;
        for (int s = -1; s <= 0; s++) {
            const int i = best + s, j = i + 1;
            if (i < 0 || j >= cur.n || (cur.p[j].fl & KML::F_SEG)) continue;
            const double ax = (cur.p[i].lo * 1e-6 - lon) * kx, ay = (cur.p[i].la * 1e-6 - lat) * ky;
            const double bx = (cur.p[j].lo * 1e-6 - lon) * kx, by = (cur.p[j].la * 1e-6 - lat) * ky;
            const double vx = bx - ax, vy = by - ay, L2 = vx * vx + vy * vy;
            if (L2 < 1e-6) continue;
            double t = -(ax * vx + ay * vy) / L2;
            if (t < 0) t = 0;
            if (t > 1) t = 1;
            const double px = ax + vx * t, py = ay + vy * t, dd = sqrt(px * px + py * py);
            if (dd < off) { off = dd; along = cd[i] + (cd[j] - cd[i]) * t; best = i; }
            else if (s == 0 && along == 0) along = cd[best];
        }
        if (along == 0) along = cd[best];
        remainM = (float)(stt.dist - along);
        if (remainM < 0) remainM = 0;
        offM = (float)off;
        idx = best;
        return true;
    }

    // ------------------------------------------------------------------ strona WWW

    #ifdef HAS_WEBAPP
    KML::Route  webR;                   // trasa w trakcie pobierania KML (zadanie serwera)
    KML::Writer webW;
    volatile bool webBusy = false;
    uint32_t    webBusyMs = 0;
    char*       webChunk = nullptr;     // 4 KB (PSRAM)
    size_t      webChunkLen = 0, webChunkPos = 0;

    // zadanie z panelu (zapis do SPIFFS w petli glownej): wyslany KML albo zapis przejazdu
    uint8_t*    upBuf = nullptr;
    size_t      upLen = 0, upGot = 0;
    bool        upErr = false;
    volatile uint8_t jobState = 0;      // 0 nic, 1 czeka (KML), 2 czeka (zapis przejazdu), 3 ok, 4 blad, 5 w toku
    String      jobName, jobMsg, jobFile;
    uint32_t    jobOp0 = 0, jobOp1 = 0;
    bool        listDirty = false;

    String jsonEsc(const char* s) {
        String o;
        for (const char* p = s; *p; p++) {
            const char c = *p;
            if (c == '"' || c == '\\') { o += '\\'; o += c; }
            else if ((uint8_t)c < 0x20) o += ' ';
            else o += c;
        }
        return o;
    }

    String entJson(const Ent& e) {
        char b[96];
        String o = "{\"id\":\"";
        if (e.kind == 1) o += String(e.file + 1).substring(0, String(e.file + 1).length() - 4);   // "t_xxxxxxxx"
        else { snprintf(b, sizeof(b), "s_%lu_%lu", (unsigned long)e.op0, (unsigned long)e.op1); o += b; }
        o += "\",\"typ\":\"" + String(e.kind == 1 ? "zapisana" : "slad") + "\",\"nazwa\":\"" + jsonEsc(e.name) + "\"";
        snprintf(b, sizeof(b), ",\"t0\":%lu,\"t1\":%lu,\"rel\":%d,\"m\":%.0f,\"n\":%ld}", (unsigned long)e.t0,
                 (unsigned long)e.t1, e.rel ? 1 : 0, (double)e.dist, (long)e.n);
        return o + b;
    }

    bool parseId(const String& id, uint8_t& kind, String& file, uint32_t& op0, uint32_t& op1) {
        if (id.startsWith("t_") && id.length() == 10) {
            for (unsigned i = 2; i < id.length(); i++) if (!isxdigit((unsigned char)id[i])) return false;
            kind = 1;
            file = "/" + id + ".trs";
            return true;
        }
        if (id.startsWith("s_")) {
            const int u = id.indexOf('_', 2);
            if (u < 0) return false;
            op0 = (uint32_t)strtoul(id.substring(2, u).c_str(), nullptr, 10);
            op1 = (uint32_t)strtoul(id.substring(u + 1).c_str(), nullptr, 10);
            kind = 2;
            return op1 >= op0;
        }
        return false;
    }

    String safeName(const String& in, const char* defExt) {
        String o;
        for (unsigned i = 0; i < in.length() && o.length() < 60; i++) {
            const char c = in[i];
            o += (isalnum((unsigned char)c) || c == '-' || c == '_' || c == '.') ? c : '_';
        }
        if (!o.length()) o = "trasa";
        if (!o.endsWith(defExt)) o += defExt;
        return o;
    }

    struct PsBuf {                      // tekst odpowiedzi w PSRAM
        char*  p = nullptr;
        size_t n = 0, cap = 0;
        bool   bad = false;
        ~PsBuf() { if (p) heap_caps_free(p); }
        void add(const char* s, size_t k) {
            if (bad) return;
            if (n + k + 1 > cap) {
                size_t nc = cap ? cap * 2 : 4096;
                while (nc < n + k + 1) nc *= 2;
                char* q = (char*)heap_caps_realloc(p, nc, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
                if (!q) { bad = true; return; }
                p = q;
                cap = nc;
            }
            memcpy(p + n, s, k);
            n += k;
        }
        void add(const String& s) { add(s.c_str(), s.length()); }
        void add(const char* s) { add(s, strlen(s)); }
    };

    struct TileJob {                    // /mapa-kafle: kolejne kafle prostokata [u16 tx][u16 ty][u32 dlugosc][dane]
        uint8_t  lvl;
        int      x0, y0, x1, y1, x, y;
        const uint8_t* d = nullptr;
        uint32_t len = 0, pos = 0;
        uint8_t  hdr[8];
        uint8_t  hpos = 8;
        uint32_t sent = 0;
        bool     done = false;
        bool next() {                   // nastepny niepusty kafel; false = koniec
            while (!done) {
                if (x > x1) { x = x0; y++; }
                if (y > y1) { done = true; break; }
                const int tx = x++, ty = y;
                const uint8_t* dd;
                uint32_t ll;
                if (!MAP_Utils::mapTile(lvl, tx, ty, dd, ll)) continue;
                if (!dd) ll = 0;                // pusty kafel: sam naglowek (strona zapamietuje, ze pusty)
                d = dd; len = ll; pos = 0;
                hdr[0] = (uint8_t)tx; hdr[1] = (uint8_t)(tx >> 8); hdr[2] = (uint8_t)ty; hdr[3] = (uint8_t)(ty >> 8);
                hdr[4] = (uint8_t)ll; hdr[5] = (uint8_t)(ll >> 8); hdr[6] = (uint8_t)(ll >> 16); hdr[7] = (uint8_t)(ll >> 24);
                hpos = 0;
                return true;
            }
            return false;
        }
    };

    void webRegister(AsyncWebServer& server) {
        if (!webChunk) webChunk = (char*)psAlloc(4096);

        server.on("/mapa-info", HTTP_GET, [](AsyncWebServerRequest* r) {     // 29.11: mapa T-Decka na stronie (Trasy i KML)
            String o;
            if (!MAP_Utils::mapMeta(o)) { r->send(404, "text/plain", "brak mapy w T-Decku"); return; }
            r->send(200, "application/json", o);
        });

        server.on("/mapa-kafle", HTTP_GET, [](AsyncWebServerRequest* r) {
            auto num = [&](const char* n, int def) { return r->hasParam(n) ? r->getParam(n)->value().toInt() : def; };
            std::shared_ptr<TileJob> j = std::make_shared<TileJob>();
            j->lvl = (uint8_t)num("l", 1);
            j->x0 = num("x0", 0); j->y0 = num("y0", 0); j->x1 = num("x1", -1); j->y1 = num("y1", -1);
            if (j->lvl > 2 || j->x1 < j->x0 || j->y1 < j->y0 || (long)(j->x1 - j->x0 + 1) * (j->y1 - j->y0 + 1) > 4096) {
                r->send(400, "text/plain", "zly zakres kafli");
                return;
            }
            j->x = j->x0;
            j->y = j->y0;
            AsyncWebServerResponse* resp = r->beginChunkedResponse("application/octet-stream",
                [j](uint8_t* out, size_t maxLen, size_t index) -> size_t {
                    size_t w = 0;
                    while (w < maxLen) {
                        if (j->hpos >= 8 && j->pos >= j->len) {
                            if (j->sent > 3u * 1024 * 1024 || !j->next()) break;     // do 3 MB na zapytanie
                        }
                        if (j->hpos < 8) {
                            while (j->hpos < 8 && w < maxLen) out[w++] = j->hdr[j->hpos++];
                            continue;
                        }
                        size_t c = j->len - j->pos;
                        if (c > maxLen - w) c = maxLen - w;
                        memcpy(out + w, j->d + j->pos, c);  // mapa w pamieci flash (mmap) - czytanie z zadania serwera
                        j->pos += c;
                        j->sent += c;
                        w += c;
                    }
                    return w;
                });
            resp->addHeader("Cache-Control", "max-age=86400");
            r->send(resp);
        });

        server.on("/trasy", HTTP_GET, [](AsyncWebServerRequest* r) {
            std::shared_ptr<PsBuf> out = std::make_shared<PsBuf>();      // 29.11: w PSRAM (80 tras = ~12 KB)
            out->add("{\"wolne\":" + String(spiffsFree()) + ",\"rec\":" + String(recording() ? 1 : 0) + ",\"lista\":[");
            bool first = true;
            auto add = [&](const Ent& e) {
                if (!first) out->add(",");
                first = false;
                out->add(entJson(e));
            };
            Ent* tmp = (Ent*)psAlloc(sizeof(Ent) * ENT_MAX);
            int n = 0;
            if (tmp) {
                scanSaved([&](const Ent& e) { if (n < ENT_MAX) tmp[n++] = e; });
                for (int a = 1; a < n; a++) {           // od najnowszego zapisu
                    Ent v = tmp[a];
                    int b = a - 1;
                    while (b >= 0 && tmp[b].op0 < v.op0) { tmp[b + 1] = tmp[b]; b--; }
                    tmp[b + 1] = v;
                }
                for (int i = 0; i < n; i++) add(tmp[i]);
                Ent* sv = (Ent*)psAlloc(sizeof(Ent) * (n ? n : 1));     // 01.12: zapisane - do ukrycia zapisanych przejazdow
                const int ns = sv ? n : 0;
                if (sv) memcpy(sv, tmp, sizeof(Ent) * n);
                n = 0;
                scanTrips([&](const Ent& e) {
                    if (tripSaved(e, sv, ns)) return;
                    if (n < ENT_MAX) tmp[n++] = e;
                    else { memmove(tmp, tmp + 1, sizeof(Ent) * (ENT_MAX - 1)); tmp[ENT_MAX - 1] = e; }
                });
                for (int i = n - 1; i >= 0; i--) add(tmp[i]);
                if (sv) psFree(sv);
                psFree(tmp);
            }
            out->add("]}");
            if (out->bad) { r->send(500, "text/plain", "brak pamieci"); return; }
            r->send(r->beginChunkedResponse("application/json", [out](uint8_t* o, size_t maxLen, size_t index) -> size_t {
                if (index >= out->n) return 0;
                const size_t c = out->n - index < maxLen ? out->n - index : maxLen;
                memcpy(o, out->p + index, c);
                return c;
            }));
        });

        server.on("/trasa.kml", HTTP_GET, [](AsyncWebServerRequest* r) {
            if (webBusy && millis() - webBusyMs < 120000) { r->send(503, "text/plain", "zajete - inne pobieranie trasy"); return; }
            const String id = r->hasParam("id") ? r->getParam("id")->value() : String("");
            uint8_t kind = 0;
            String file;
            uint32_t op0 = 0, op1 = 0;
            if (!parseId(id, kind, file, op0, op1)) { r->send(400, "text/plain", "zle id trasy"); return; }
            webBusy = true;
            webBusyMs = millis();
            String err;
            bool ok;
            if (kind == 1) ok = loadSaved(webR, file.c_str(), err);
            else {
                char nm[48];
                snprintf(nm, sizeof(nm), "Przejazd");
                ok = buildFromTrack(webR, op0, op1, nm);
                if (ok && !webR.relTime && webR.n) {
                    snprintf(webR.name, sizeof(webR.name), "Przejazd %s", dateTime(webR.p[0].t, false, true).c_str());
                }
                if (!ok) err = "przejazd juz nadpisany w sladzie";
            }
            if (!ok || !webChunk) {
                webBusy = false;
                r->send(404, "text/plain", "brak trasy: " + err);
                return;
            }
            webW.begin(&webR);
            webChunkLen = webChunkPos = 0;
            AsyncWebServerResponse* resp = r->beginChunkedResponse("application/vnd.google-earth.kml+xml",
                [](uint8_t* out, size_t maxLen, size_t index) -> size_t {
                    size_t w = 0;
                    while (w < maxLen) {
                        if (webChunkPos >= webChunkLen) {
                            webChunkLen = webW.next(webChunk, 4096);
                            webChunkPos = 0;
                            if (!webChunkLen) {
                                webBusy = false;
                                break;
                            }
                        }
                        size_t c = webChunkLen - webChunkPos;
                        if (c > maxLen - w) c = maxLen - w;
                        memcpy(out + w, webChunk + webChunkPos, c);
                        webChunkPos += c;
                        w += c;
                    }
                    return w;
                });
            const String fn = r->hasParam("n") ? safeName(r->getParam("n")->value(), ".kml") : safeName(String(webR.name), ".kml");
            resp->addHeader("Content-Disposition", "attachment; filename=\"" + fn + "\"");
            resp->addHeader("Cache-Control", "no-store");
            r->onDisconnect([]() { webBusy = false; });
            r->send(resp);
        });

        // KML z panelu: cialo (application/octet-stream) do PSRAM, dekodowanie i zapis w petli glownej (webPoll)
        server.on("/kml-upload", HTTP_POST, [](AsyncWebServerRequest* r) {
                if (upErr || !upBuf || upGot != upLen || !upLen) {
                    r->send(200, "application/json", String("{\"blad\":\"") +
                            (upErr ? "plik za duzy albo brak pamieci" : "niepelne dane") + "\"}");
                    if (upBuf) { psFree(upBuf); upBuf = nullptr; }
                    return;
                }
                if (jobState == 1 || jobState == 2 || jobState == 5) {
                    r->send(200, "application/json", "{\"blad\":\"T-Deck jeszcze zapisuje poprzedni plik\"}");
                    return;
                }
                upBuf[upLen] = 0;
                jobName = r->hasParam("n") ? r->getParam("n")->value() : String("");
                jobState = 1;
                r->send(200, "application/json", "{\"przyjete\":" + String((unsigned)upLen) + "}");
            }, nullptr,
            [](AsyncWebServerRequest* r, uint8_t* data, size_t len, size_t index, size_t total) {
                if (index == 0) {
                    if (jobState == 1 || jobState == 2 || jobState == 5) { upErr = true; return; }
                    if (upBuf) { psFree(upBuf); upBuf = nullptr; }
                    upErr = false;
                    upGot = 0;
                    upLen = total;
                    if (!total || total > 6u * 1024 * 1024 || heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM) < total + 2500000) {
                        upErr = true;                   // zapas na dekodowanie (do 60000 punktow)
                        return;
                    }
                    upBuf = (uint8_t*)psAlloc(total + 1);
                    if (!upBuf) { upErr = true; return; }
                }
                if (upErr || !upBuf || index + len > upLen) return;
                memcpy(upBuf + index, data, len);
                upGot += len;
            });

        server.on("/kml-stan", HTTP_GET, [](AsyncWebServerRequest* r) {
            static const char* ST[] = {"brak", "czeka", "czeka", "ok", "blad", "czeka", "czeka"};
            String o = "{\"stan\":\"" + String(ST[jobState < 7 ? jobState : 0]) + "\",\"msg\":\"" + jsonEsc(jobMsg.c_str()) + "\"";
            if (jobState == 3 && jobFile.length() > 5) o += ",\"id\":\"" + jobFile.substring(1, jobFile.length() - 4) + "\"";
            r->send(200, "application/json", o + "}");
        });

        server.on("/trasa-usun", HTTP_POST, [](AsyncWebServerRequest* r) {
            const String id = r->hasParam("id") ? r->getParam("id")->value() : String("");
            uint8_t kind = 0;
            String file;
            uint32_t a, b;
            if (parseId(id, kind, file, a, b) && kind == 2) {       // 30.11: przejazd ze sladu - w petli glownej
                if (jobState == 1 || jobState == 2 || jobState == 5 || jobState == 6) {
                    r->send(200, "application/json", "{\"blad\":\"T-Deck jest zajety - sprobuj za chwile\"}");
                    return;
                }
                jobOp0 = a;
                jobOp1 = b;
                jobState = 6;
                r->send(200, "application/json", "{\"ok\":1}");
                return;
            }
            if (!parseId(id, kind, file, a, b) || kind != 1 || !SPIFFS.exists(file)) {
                r->send(200, "application/json", "{\"blad\":\"brak takiej zapisanej trasy\"}");
                return;
            }
            SPIFFS.remove(file);
            if (curKind == 1 && file == curFile) curOk = false;
            listDirty = true;
            r->send(200, "application/json", "{\"ok\":1}");
        });

        server.on("/trasa-zapisz", HTTP_POST, [](AsyncWebServerRequest* r) {      // przejazd ze sladu -> zapisana trasa
            const String id = r->hasParam("id") ? r->getParam("id")->value() : String("");
            uint8_t kind = 0;
            String file;
            if (jobState == 1 || jobState == 2 || jobState == 5) { r->send(200, "application/json", "{\"blad\":\"T-Deck zapisuje\"}"); return; }
            if (!parseId(id, kind, file, jobOp0, jobOp1) || kind != 2) {
                r->send(200, "application/json", "{\"blad\":\"to nie przejazd ze sladu\"}");
                return;
            }
            jobName = r->hasParam("n") ? r->getParam("n")->value() : String("");
            jobState = 2;
            r->send(200, "application/json", "{\"przyjete\":1}");
        });
    }
    #endif

    void webPoll() {
        #ifdef HAS_WEBAPP
            if (listDirty) {
                listDirty = false;
                if (MAP_Utils::isActive() && scr == S_LIST && ents) { buildList(); dirty = true; }
            }
            if (jobState == 6) {                        // 30.11: usuniecie przejazdu ze sladu (strona WWW)
                Ent te;                                 // 01.12: granice UTC przejazdu (inaczej koncowka poprzedniej sesji)
                memset(&te, 0, sizeof(te));
                const bool tk = tripFind(jobOp0, jobOp1, te);
                const int n = MAP_Utils::trackDeleteOps(jobOp0, jobOp1, tk ? te.t0 : 0, tk ? te.t1 : 0);
                if (curKind == 2 && curOp0 == jobOp0) curOk = false;
                jobMsg = n > 0 ? "usunieto przejazd (" + String(n) + " pkt sladu)" : String("nie udalo sie usunac przejazdu");
                jobState = n > 0 ? 3 : 4;
                listDirty = true;
                return;
            }
            if (jobState != 1 && jobState != 2) return;
            const uint8_t job = jobState;
            jobState = 5;
            KML::Route r;
            bool ok = false;
            jobMsg = "";
            jobFile = "";
            if (job == 1) {
                char err[64];
                const uint32_t t0 = millis();
                ok = upBuf && KML::parse((const char*)upBuf, upLen, r, 60000, err, sizeof(err));
                if (upBuf) { psFree(upBuf); upBuf = nullptr; }
                if (!ok) jobMsg = String("blad pliku KML: ") + err;
                else {
                    String nm = jobName;
                    if (nm.endsWith(".kml") || nm.endsWith(".KML")) nm.remove(nm.length() - 4);
                    if (!r.name[0] || !strcmp(r.name, "Trasa z pliku KML")) strncpy(r.name, nm.length() ? nm.c_str() : "Trasa z KML", KML::NAME_LEN - 1);
                    logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "TRASY", "KML %u B: %d pkt, %d punktow nazwanych, %d tablic (%u ms)",
                               (unsigned)upLen, r.n, r.nW, r.nEx, (unsigned)(millis() - t0));
                }
            } else {
                String nm = jobName.length() ? jobName : String("Przejazd");
                ok = buildFromTrack(r, jobOp0, jobOp1, nm.c_str());
                if (!ok) jobMsg = "przejazd juz nadpisany w sladzie";
            }
            if (ok) {
                String msg, file;
                ok = saveRoute(r, msg, file);
                jobMsg = String(ok ? "zapisano w T-Decku: " : "NIE zapisano: ") + msg;
                jobFile = file;
            }
            KML::clear(r);
            jobState = ok ? 3 : 4;
            listDirty = true;
        #endif
    }

    // ------------------------------------------------------------------ start

    void begin() {
        KML::setAlloc(psAlloc, psRealloc, psFree);
        recLoad();
        if (recOp) logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "TRASY", "nagrywanie trwa od czasu pracy %u", (unsigned)recOp);
    }

    // ------------------------------------------------------------------ testy (wersja DEV_DIAG)

    #ifdef DEV_DIAG
    void diagCmd(const String& l) {
        if (l.startsWith("#TRL")) {                     // lista
            buildList();
            Serial.printf("#TRL zapisane %d przejazdy %d wolne %u B rec %d\n", entSaved, entTrips, (unsigned)spiffsFree(), recording() ? 1 : 0);
            for (int i = 0; i < entN; i++)
                Serial.printf("#TRL %d %s %s '%s' t0=%lu t1=%lu %.0f m %ld pkt\n", i, ents[i].kind == 1 ? "zap" : "slad", ents[i].file,
                              ascii(ents[i].name, 40).c_str(), (unsigned long)ents[i].t0, (unsigned long)ents[i].t1, (double)ents[i].dist, (long)ents[i].n);
        } else if (l.startsWith("#TRF ")) {             // dekodowanie pliku KML z SPIFFS (wpisanego #F) i zapis
            const String path = l.substring(5);
            uint8_t* b;
            size_t n;
            if (!readFile(path.c_str(), b, n)) { Serial.printf("#TRF brak pliku %s\n", path.c_str()); return; }
            b[n] = 0;
            KML::Route r;
            char err[64];
            const uint32_t t0 = millis();
            const bool ok = KML::parse((const char*)b, n, r, 60000, err, sizeof(err));
            psFree(b);
            Serial.printf("#TRF %s: %s pkt %d wpt %d ex %d predkosc %d (%u ms)\n", path.c_str(), ok ? "OK" : err, r.n, r.nW, r.nEx,
                          r.spdSrc, (unsigned)(millis() - t0));
            if (ok) {
                String msg, file;
                const bool s = saveRoute(r, msg, file);
                Serial.printf("#TRF zapis %s: %s %s\n", s ? "OK" : "NIE", file.c_str(), msg.c_str());
            }
            KML::clear(r);
        } else if (l.startsWith("#TRDEL ")) {
            const String f = l.substring(7);
            Serial.printf("#TRDEL %s %s\n", f.c_str(), SPIFFS.remove(f) ? "usuniety" : "brak");
        } else if (l.startsWith("#TRDEMO")) {          // trasa pokazowa (zrzuty / testy bez jazdy): Katowice, z czasem i predkoscia
            KML::Route r;
            const uint32_t t0 = 1764410400;             // 29.11.2026 10:00 UTC
            KML::reserve(r, 400);
            const int kS = KML::addEx(r, "satelity", 0);
            double la = 50.2585, lo = 19.0215, crs = 70;
            uint32_t t = t0;
            for (int i = 0; i < 360; i++) {
                const float v = 20 + 35 * (0.5f + 0.5f * sinf(i * 0.045f)) + (i > 200 && i < 230 ? -45 : 0);  // korek
                const float kmh = v < 3 ? 3 : v;
                crs += 3.0 * sin(i * 0.07);
                const double step = kmh / 3.6 * 4.0;     // co 4 s
                la += step * cos(crs * DEG_TO_RAD) / 111132.0;
                lo += step * sin(crs * DEG_TO_RAD) / (111320.0 * cos(la * DEG_TO_RAD));
                t += 4;
                KML::Pt p = {(int32_t)lround(la * 1e6), (int32_t)lround(lo * 1e6), t, (int16_t)(270 + 20 * sinf(i * 0.03f)),
                             (uint16_t)lroundf(kmh * 10), (uint16_t)lround(fmod(crs + 360, 360) * 10), (uint8_t)(i == 0 ? KML::F_SEG : 0)};
                r.p[r.n] = p;
                r.ex[kS][r.n] = 9 + (i % 4);
                r.n++;
            }
            KML::Wpt w;
            memset(&w, 0, sizeof(w));
            w.la = r.p[180].la; w.lo = r.p[180].lo; w.alt = 280; w.t = t0 + 720;
            strcpy(w.name, "Postoj - kawa");
            strcpy(w.desc, "Punkt z nazwa (test)");
            if (!r.w) { r.w = (KML::Wpt*)psAlloc(sizeof(KML::Wpt) * 4); r.capW = r.w ? 4 : 0; }
            if (r.w) r.w[r.nW++] = w;
            strcpy(r.name, "Trasa pokazowa Katowice");
            r.spdSrc = 1;
            String msg, file;
            const bool ok = saveRoute(r, msg, file);
            Serial.printf("#TRDEMO %s %s %s\n", ok ? "OK" : "NIE", file.c_str(), msg.c_str());
            KML::clear(r);
        } else if (l.startsWith("#TRP")) {              // stan odtwarzania
            Pos p;
            if (!replayPos(p)) { Serial.println("#TRP brak trasy"); return; }
            Serial.printf("#TRP %.6f %.6f kurs %.0f %.1f km/h wys %.0f t=%lu idx %d x%.0f %s%s %.0f/%.0f m pb %lu/%lu\n", p.lat, p.lon,
                          p.crs, p.kmh, p.alt, (unsigned long)p.t, p.idx, p.mult, p.paused ? "pauza" : "gra", p.end ? " KONIEC" : "",
                          p.distM, p.totalM, (unsigned long)p.pbNow, (unsigned long)p.pbTotal);
        } else if (l.startsWith("#TRREC")) {
            recToggle();
            Serial.printf("#TRREC %s\n", recording() ? "nagrywa" : "stop");
        } else if (l.startsWith("#TRSTAT")) {
            Serial.printf("#TRSTAT ok %d n %d dyst %.0f t0 %lu t1 %lu czas %lu ruch %lu vmax %.1f vsr %.1f vruch %.1f wys %d..%d +%d -%d skala %.1f\n",
                          curOk, cur.n, stt.dist, (unsigned long)stt.t0, (unsigned long)stt.t1, (unsigned long)stt.dur,
                          (unsigned long)stt.moving, stt.vmax, stt.vavg, stt.vmov, stt.altMin, stt.altMax, stt.up, stt.down, spdScale);
        }
    }
    #endif

}

#endif
