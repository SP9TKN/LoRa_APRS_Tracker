/* SATELITY: przeloty satelitow amatorskich (TLE + SGP4), Doppler, odbior SSTV z ISS przez Radio70 - SP9TKN 2026
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 *
 * 21.11 noc (uzytkownik: "satelity, predykcje, tle i dekodowanie sstv z satelity", "iss ostatnio nadaje sstv na
 * 437.800", "ma to dzialac ladnie i prosto"). Port z SATrack (sat-epaper, ten sam autor): baza TLE z kontrola sum
 * (core/tle), predykcja przelotow z obejsciem pulapek biblioteki Sgp4 (sat/predictor), pobieranie z CelesTrak
 * (net/tle_fetch: 403 = dane aktualne, zapis strumieniowy do pliku).
 * - TLE: T (21.11: bylo U) = WiFi z sieci zapamietanej w Analizatorze WiFi (NVS "wifibt"), CelesTrak do /tle.txt,
 *   przy okazji zegar z NTP (przeloty licza sie tez bez GPS w domu).
 * - Lista: ulubione (ISS, SO-50, RS-44, PO-101, IO-117, AO-7, FO-29, AO-73; L = wszystkie, U = ulubiony),
 *   widoczne TERAZ na gorze (zielone), reszta wg najblizszego przelotu.
 * - Szczegoly: az / el / odleglosc / wysokosc na zywo, Doppler na czestotliwosci odbioru, wykres przelotu (niebo),
 *   5 nastepnych przelotow, "nastepny przelot za". Z = odbior SSTV, R = radio (Radio70 FM, Doppler co 0,5 s),
 *   F = czestotliwosc (kilka nadajnikow: dane SatNOGS 21.11), A/D = satelita, M = mapa swiata, U = ulubiony.
 */

#include "save_core.h"              // 22.11: rdzen zapisu w tle
#include "sat_utils.h"
#include "webapp_utils.h"            // 22.11: strona WWW w tle (naglowek sam sprawdza HAS_WEBAPP)

#ifdef HAS_SAT

#include <WiFi.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <SPIFFS.h>
#include "fs_check.h"                     // 23.11: zapis pliku z kontrola rozmiaru (SPIFFS ucina koncowke)
#include <Preferences.h>
#include <TinyGPS++.h>
#include <TimeLib.h>
#include <logger.h>
#include <esp_heap_caps.h>
#include <mbedtls/platform.h>
#include <time.h>
#include "tft_canvas_utils.h"
#include "map_utils.h"
#include "info_screen.h"
#include "utils.h"
#ifdef HAS_SSTV
    #include "sstv_utils.h"
#endif
#ifdef HAS_RADIO70
    #include "radio70_utils.h"
#endif
#include "configuration.h"
#ifdef HAS_APRS2
    #include "aprs2_utils.h"                // 21.11: P = APRS z satelity
#endif
#include "sat_world.h"                  // 21.11: kontury ladow swiata (Natural Earth 110m) - mapa M
#include <Sgp4.h>                   // na koncu: biblioteka definiuje makro "pi" (gryzie sie z naglowkami WiFi)
#undef pi

extern TinyGPSPlus      gps;
extern logging::Logger  logger;
extern int              menuDisplay;
extern uint32_t         refreshDisplayTime;
extern Configuration    Config;
extern uint8_t          myBeaconsIndex;

namespace SAT_Utils {

    // ------------------------------------------------------------------ baza TLE (port core/tle z SATrack)

    const int TLE_MAX = 160;
    struct Tle {
        char name[25];
        char shortName[16];
        char l1[70];
        char l2[70];
        int  norad;
    };
    Tle*     tle = nullptr;
    int      tleN = 0;
    uint32_t tleStamp = 0;                              // czas pobrania (unix, /tle.stamp)
    const char* TLE_FILE = "/tle.txt";
    const char* TLE_NEW = "/tle.new";
    const char* TLE_STAMP = "/tle.stamp";

    bool tleChecksumOk(const char* line) {
        int len = 0;
        while (line[len] && line[len] != '\r' && line[len] != '\n') len++;
        if (len < 69) return false;
        int sum = 0;
        for (int i = 0; i < 68; i++) {
            const char c = line[i];
            if (c >= '0' && c <= '9') sum += c - '0';
            else if (c == '-') sum += 1;
        }
        const char last = line[68];
        return last >= '0' && last <= '9' && (sum % 10) == (last - '0');
    }

    bool tleLineValid(const char* line, int no) {
        return line && line[0] == '0' + no && line[1] == ' ' && tleChecksumOk(line);
    }

    int lineLen(const char* p) {
        int n = 0;
        while (p[n] && p[n] != '\n' && p[n] != '\r') n++;
        return n;
    }

    void copyTrim(char* dst, int cap, const char* src, int len) {
        while (len > 0 && (src[len - 1] == ' ' || src[len - 1] == '\r' || src[len - 1] == '\n')) len--;
        if (len > cap - 1) len = cap - 1;
        memcpy(dst, src, len);
        dst[len] = 0;
    }

    bool isOscar(const char* s, int len) {              // AO-7, SO-50, IO-117
        if (len < 4 || s[0] < 'A' || s[0] > 'Z' || s[1] < 'A' || s[1] > 'Z' || s[2] != '-') return false;
        for (int i = 3; i < len; i++) if (s[i] < '0' || s[i] > '9') return false;
        return true;
    }

    void shortName(const char* name, char* out, int cap) {  // "SAUDISAT 1C (SO-50)" -> SO-50, "ISS (ZARYA)" -> ISS
        out[0] = 0;
        int len = strlen(name);
        const char* amp = strstr(name, " & ");
        if (amp) len = amp - name;
        const char* open = (const char*)memchr(name, '(', len);
        if (!open) {
            copyTrim(out, cap, name, len);
            return;
        }
        const int openAt = open - name;
        int before = openAt;
        while (before > 0 && name[before - 1] == ' ') before--;
        const char* inner = open + 1;
        const char* close = (const char*)memchr(inner, ')', len - openAt - 1);
        int innerLen = close ? (int)(close - inner) : 0;
        while (innerLen > 0 && inner[0] == ' ') { inner++; innerLen--; }
        while (innerLen > 0 && inner[innerLen - 1] == ' ') innerLen--;
        const bool cut = innerLen == 0 || memchr(inner, '*', innerLen) != nullptr;
        bool useInner;
        if (before == 0) useInner = !cut;
        else if (cut) useInner = false;
        else useInner = isOscar(inner, innerLen) || innerLen < before;
        if (useInner) copyTrim(out, cap, inner, innerLen);
        else if (before > 0) copyTrim(out, cap, name, before);
        else copyTrim(out, cap, name, len);
    }

    uint32_t tleEpochMax = 0;                           // 21.11: najnowsza epoka w bazie (unix) - wiek danych

    uint32_t tleEpoch(const char* l1) {                 // wiersz 1, kolumny 19-32: RRDDD.DDDDDDDD (UTC)
        char yb[3] = {l1[18], l1[19], 0};
        char db[13];
        memcpy(db, l1 + 20, 12);
        db[12] = 0;
        const int yy = atoi(yb);
        const int y = yy < 57 ? 2000 + yy : 1900 + yy;
        const double doy = atof(db);
        if (y < 1970 || doy < 1.0 || doy > 367.0) return 0;
        const long days = (long)(y - 1970) * 365 + (y - 1969) / 4 - (y - 1901) / 100 + (y - 1601) / 400;
        return (uint32_t)((double)days * 86400.0 + (doy - 1.0) * 86400.0);
    }

    int parseTle(const char* text) {                    // uszkodzony wpis pomijany, reszta zostaje
        tleN = 0;
        tleEpochMax = 0;
        const char* p = text;
        while (*p && tleN < TLE_MAX) {
            const char* nm = p;
            const int nl = lineLen(p);
            p += nl;
            while (*p == '\r' || *p == '\n') p++;
            if (!*p) break;
            const char* l1 = p;
            p += lineLen(p);
            while (*p == '\r' || *p == '\n') p++;
            if (!*p) break;
            const char* l2 = p;
            p += lineLen(p);
            while (*p == '\r' || *p == '\n') p++;
            if (!nl || !tleLineValid(l1, 1) || !tleLineValid(l2, 2)) continue;
            Tle& t = tle[tleN];
            copyTrim(t.name, sizeof(t.name), nm, nl);
            copyTrim(t.l1, sizeof(t.l1), l1, lineLen(l1));
            copyTrim(t.l2, sizeof(t.l2), l2, lineLen(l2));
            char id[8] = {0};
            memcpy(id, l1 + 2, 5);
            t.norad = atoi(id);
            shortName(t.name, t.shortName, sizeof(t.shortName));
            const uint32_t ep = tleEpoch(t.l1);
            if (ep > tleEpochMax) tleEpochMax = ep;
            tleN++;
        }
        return tleN;
    }

    int tleCount(const char* text) {                    // 23.11: ile poprawnych wpisow (bez zmiany bazy)
        int n = 0;
        const char* p = text;
        while (*p) {
            const int nl = lineLen(p);
            p += nl;
            while (*p == '\r' || *p == '\n') p++;
            if (!*p) break;
            const char* l1 = p;
            p += lineLen(p);
            while (*p == '\r' || *p == '\n') p++;
            if (!*p) break;
            const char* l2 = p;
            p += lineLen(p);
            while (*p == '\r' || *p == '\n') p++;
            if (nl && tleLineValid(l1, 1) && tleLineValid(l2, 2)) n++;
        }
        return n;
    }

    // 23.11: odpowiedz najpierw w calosci do PSRAM. Zapis strumieniem do SPIFFS w trakcie odbioru TLS zostawil plik
    // 9720 B zamiast 16128 (57 satelitow zamiast 96) bez zadnego bledu - teraz sprawdzenie i jeden zapis z kontrola.
    struct PsramSink : public Stream {
        uint8_t* buf = nullptr;
        size_t   len = 0, cap = 0;
        bool     over = false;
        ~PsramSink() { heap_caps_free(buf); }
        size_t write(uint8_t c) override { return write(&c, 1); }
        size_t write(const uint8_t* d, size_t n) override {
            if (len + n + 1 > cap) {
                size_t nc = cap ? cap * 2 : 32768;
                while (nc < len + n + 1) nc *= 2;
                uint8_t* nb = nc <= 262144 ? (uint8_t*)heap_caps_realloc(buf, nc, MALLOC_CAP_SPIRAM) : nullptr;
                if (!nb) {
                    over = true;
                    return 0;
                }
                buf = nb;
                cap = nc;
            }
            memcpy(buf + len, d, n);
            len += n;
            buf[len] = 0;
            return n;
        }
        int available() override { return 0; }
        int read() override { return -1; }
        int peek() override { return -1; }
        void flush() override {}
    };

    bool loadTle() {
        if (!tle) tle = (Tle*)heap_caps_calloc(TLE_MAX, sizeof(Tle), MALLOC_CAP_SPIRAM);
        if (!tle) return false;
        tleN = 0;
        File f = SPIFFS.open(TLE_FILE, FILE_READ);
        if (!f) return false;
        const size_t sz = f.size();
        char* buf = (char*)heap_caps_malloc(sz + 1, MALLOC_CAP_SPIRAM);
        if (!buf) {
            f.close();
            return false;
        }
        const size_t rd = f.read((uint8_t*)buf, sz);
        f.close();
        buf[rd] = 0;
        parseTle(buf);
        heap_caps_free(buf);
        File s = SPIFFS.open(TLE_STAMP, FILE_READ);
        tleStamp = 0;
        if (s) {
            tleStamp = (uint32_t)s.readString().toInt();
            s.close();
        }
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "SAT", "TLE: %d satelitow (%u B)", tleN, (unsigned)sz);
        return tleN > 0;
    }

    int findNorad(int n) {
        for (int i = 0; i < tleN; i++) if (tle[i].norad == n) return i;
        return -1;
    }

    // ------------------------------------------------------------------ czas, QTH

    uint32_t nowUtc() { return MAP_Utils::clockOk() ? (uint32_t)::now() : 0; }

    double qLat = 52.0, qLon = 19.0, qAlt = 250.0;
    bool   qGps = false, qSet = false;
    float  testQ[2] = {0, 0};                           // DEV_DIAG #SATQTH

    // QTH (21.11 noc, test: po mapie satelity QTH = punkt pod satelita, bo bral srodek widoku mapy): GPS (zapis
    // w NVS co >= 1 km) > ostatnia pozycja z GPS z NVS > ostatni punkt mojego sladu > srodek mapy (raz, zapisany).
    double qSavedLa = 0, qSavedLo = 0;
    bool   qLoaded = false;

    void qthSave(double la, double lo) {
        Preferences p;
        p.begin("sat", false);
        p.putDouble("qla", la);
        p.putDouble("qlo", lo);
        p.end();
        qSavedLa = la;
        qSavedLo = lo;
    }

    bool qthFallback(double& la, double& lo) {          // bez GPS: zapisana -> slad -> mapa (raz)
        if (!qLoaded) {
            qLoaded = true;
            Preferences p;
            p.begin("sat", true);
            const bool has = p.isKey("qla");
            qSavedLa = p.getDouble("qla", 0);
            qSavedLo = p.getDouble("qlo", 0);
            p.end();
            if (!has) {
                const int n = MAP_Utils::trackExportBegin();
                MAP_Utils::TrackPoint tp;
                if (n > 0 && MAP_Utils::trackExportPoint(n - 1, tp) && (tp.la || tp.lo)) {
                    qthSave(tp.la * 1e-6, tp.lo * 1e-6);
                } else {
                    double a, b;
                    MAP_Utils::gameCenter(a, b);
                    qthSave(a, b);
                }
            }
        }
        la = qSavedLa;
        lo = qSavedLo;
        return true;
    }

    bool updateQth() {                                  // GPS albo ostatnia znana pozycja (NVS / slad / mapa raz)
        double la, lo;
        bool g = false;
        if (testQ[0] != 0.0f || testQ[1] != 0.0f) {
            la = testQ[0];
            lo = testQ[1];
        } else if (gps.location.isValid() && gps.location.age() < 120000) {
            la = gps.location.lat();
            lo = gps.location.lng();
            g = true;
            if (!qLoaded) qthFallback(qSavedLa, qSavedLo);
            if (fabs(la - qSavedLa) > 0.01 || fabs(lo - qSavedLo) > 0.015) qthSave(la, lo);
        } else {
            qthFallback(la, lo);
        }
        const double alt = (g && gps.altitude.isValid()) ? gps.altitude.meters() : 250.0;
        const bool moved = !qSet || fabs(la - qLat) > 0.01 || fabs(lo - qLon) > 0.01;
        qLat = la;
        qLon = lo;
        qAlt = alt;
        qGps = g;
        qSet = true;
        return moved;
    }

    // ------------------------------------------------------------------ predykcja (port sat/predictor z SATrack)

    Sgp4   eng;
    int    engIdx = -1;

    bool load(int i) {
        if (i < 0 || i >= tleN) return false;
        if (engIdx == i) return true;
        char l1[130], l2[130];
        strncpy(l1, tle[i].l1, sizeof(l1) - 1);
        l1[sizeof(l1) - 1] = 0;
        strncpy(l2, tle[i].l2, sizeof(l2) - 1);
        l2[sizeof(l2) - 1] = 0;
        eng.site(qLat, qLon, qAlt);
        // PULAPKA (SATrack 04.10): Sgp4::init() odmawia, gdy dostaje ten sam wiersz 1, ktory juz trzyma
        eng.line1[0] = 0;
        if (!eng.init(tle[i].name, l1, l2)) {
            engIdx = -1;
            return false;
        }
        engIdx = i;
        return true;
    }

    struct St { double lat, lon, altKm, az, el, rangeKm, footKm; bool ok; };

    St state(int i, uint32_t t) {
        St s{};
        if (!t || !load(i)) return s;
        eng.findsat((unsigned long)t);
        s.lat = eng.satLat;
        s.lon = eng.satLon;
        s.altKm = eng.satAlt;
        s.az = eng.satAz;
        s.el = eng.satEl;
        s.rangeKm = eng.satDist;
        if (s.altKm > 0) s.footKm = 6371.0 * acos(6371.0 / (6371.0 + s.altKm));
        s.ok = true;
        return s;
    }

    double rangeRate(int i, uint32_t t) {               // km/s (dodatnie = oddala sie)
        const St a = state(i, t - 1), b = state(i, t + 1);
        return (a.ok && b.ok) ? (b.rangeKm - a.rangeKm) / 2.0 : 0.0;
    }

    int32_t dopplerHz(int i, uint32_t f0, uint32_t t) { // odbior: f = f0 * (1 - v/c)
        return (int32_t)lround(-(double)f0 * rangeRate(i, t) / 299792.458);
    }

    struct Pass { uint32_t aos, tca, los; double maxEl, azAos, azTca, azLos; bool ok; };

    uint32_t jdToUnix(double jd) {
        const double u = (jd - 2440587.5) * 86400.0;
        return u > 0 ? (uint32_t)(u + 0.5) : 0;
    }

    Pass nextPass(int i, uint32_t from, double minEl) {
        Pass p{};
        if (!from || !load(i)) return p;
        passinfo pass;
        if (!eng.initpredpoint((unsigned long)from, 0.0)) {
            engIdx = -1;
            return p;
        }
        // PULAPKA (SATrack): initpredpoint szuka startu wstecz co 1/6 orbity - po koncu przelotu potrafi zwrocic
        // przelot, ktory juz minal. Zakonczony przed "from" odrzucamy i bierzemy kolejny.
        for (int a = 0; a < 4; a++) {
            if (!eng.nextpass(&pass, 20, false, minEl)) return p;
            p.aos = jdToUnix(pass.jdstart);
            p.tca = jdToUnix(pass.jdmax);
            p.los = jdToUnix(pass.jdstop);
            if (p.los > from) break;
        }
        p.ok = p.aos > 0 && p.los > p.aos && p.los > from;
        if (!p.ok) return p;
        eng.findsat((unsigned long)p.aos);              // azymuty i kulminacja liczone jawnie (SATrack)
        p.azAos = eng.satAz;
        eng.findsat((unsigned long)p.tca);
        p.azTca = eng.satAz;
        p.maxEl = eng.satEl;
        eng.findsat((unsigned long)p.los);
        p.azLos = eng.satAz;
        return p;
    }

    // ------------------------------------------------------------------ ulubione, czestotliwosci odbioru

    // 21.11: najpierw te, ktore T-Deck odbierze (FM / SSTV 70 cm), potem popularne liniowe (same przeloty)
    const int FAV_DEF[] = {25544, 27607, 61781, 22825, 24278, 63217, 57172, 57180, 57182, 57203, 57189,
                           44909, 43678, 53106, 7530, 39444};
    const int FAV_MAX = 16;
    int   fav[FAV_MAX];
    int   favN = 0;

    // Czestotliwosci odbioru (21.11, uzytkownik: "chce miec mozliwosc wyboru czestotliwosci z satelity, bo niektore nadaja
    // na kilku. sprawdz te dane"): baza SatNOGS (db.satnogs.org/api/transmitters, 21.11 rano) - nadajniki aktywne
    // ("alive", "active") 430-447 MHz (zakres Radio70), ktore da sie sluchac odbiornikiem FM: przemienniki FM, SSTV,
    // APRS. Bez CW / SSB / BPSK / GMSK (FM ich nie zdemoduluje). w = szerokosc Radio70 (5 = 20 kHz: FM +-5 kHz i zapas
    // na blad TLE). Wybor klawiszem F w szczegolach; Z = SSTV, R = radio na wybranej.
    enum : uint8_t { RX_FM = 1, RX_SSTV = 2, RX_APRS = 4 };
    struct SatRx { int norad; uint32_t hz; uint8_t w; uint8_t kind; const char* what; };
    const SatRx RX[] = {
        {25544, 437800000UL, 5, RX_FM | RX_SSTV, "przemiennik FM / SSTV"},   // uzytkownik 20.11: ISS SSTV na 437,800
        {25544, 437550000UL, 5, RX_SSTV, "SSTV Robot 36"},
        {25544, 435400000UL, 5, RX_FM, "FM (glos, rzadko)"},
        {25544, 437825000UL, 5, RX_APRS, "APRS 1200 (test)"},
        {25544, 145825000UL, 2, RX_APRS, "APRS 1200 2 m (eksperyment)"},     // 21.11: SX1262 ponizej specyfikacji, tylko odbior
        {25544, 145800000UL, 2, RX_FM | RX_SSTV, "FM / SSTV 2 m (eksperyment)"},
        {27607, 436795000UL, 5, RX_FM, "przemiennik FM"},                   // SO-50
        {61781, 435400000UL, 5, RX_FM, "przemiennik FM"},                   // AO-123 (ASRTU-1)
        {22825, 436795000UL, 5, RX_FM, "przemiennik FM (rzadko)"},          // AO-27
        {24278, 435910000UL, 5, RX_FM, "Digitalker FM (rzadko)"},           // FO-29
        {36122, 435675000UL, 5, RX_FM, "FM"},                               // XW-1 (HOPE-1)
        {63217, 436400000UL, 5, RX_FM, "transponder FM (wg planu)"},        // TEVEL2-1 ... 9
        {63219, 436400000UL, 5, RX_FM, "transponder FM (wg planu)"},
        {63218, 436400000UL, 5, RX_FM, "transponder FM (wg planu)"},
        {63213, 436400000UL, 5, RX_FM, "transponder FM (wg planu)"},
        {63214, 436400000UL, 5, RX_FM, "transponder FM (wg planu)"},
        {63215, 436400000UL, 5, RX_FM, "transponder FM (wg planu)"},
        {63238, 436400000UL, 5, RX_FM, "transponder FM (wg planu)"},
        {63239, 436400000UL, 5, RX_FM, "transponder FM (wg planu)"},
        {63237, 436400000UL, 5, RX_FM, "transponder FM (wg planu)"},
        {57172, 437625000UL, 5, RX_SSTV, "SSTV"},                           // UMKA-1 (RS40S)
        {57180, 435290000UL, 5, RX_SSTV, "SSTV Robot 36"},                  // MONITOR-3 (RS58S)
        {57182, 436080000UL, 5, RX_SSTV, "SSTV Robot 36"},                  // MONITOR-4 (RS57S)
        {57203, 436125000UL, 5, RX_SSTV, "SSTV Robot 36"},                  // UTMN-2 (RS27S)
        {57189, 437825000UL, 5, RX_SSTV, "SSTV Robot 72"},                  // VIZARD-METEO (RS38S)
        {32791, 437485000UL, 5, RX_SSTV, "SSTV / digi"},                    // SEEDS II (CO-66)
    };
    const int RX_N = sizeof(RX) / sizeof(RX[0]);

    int rxCount(int norad) {
        int n = 0;
        for (int k = 0; k < RX_N; k++) if (RX[k].norad == norad) n++;
        return n;
    }

    const SatRx* rxAt(int norad, int i) {               // i-ta czestotliwosc satelity (0 = glowna)
        for (int k = 0; k < RX_N; k++)
            if (RX[k].norad == norad && i-- == 0) return &RX[k];
        return nullptr;
    }

    const SatRx* rxOf(int norad) { return rxAt(norad, 0); }

    uint8_t rxKinds(int norad) {
        uint8_t m = 0;
        for (int k = 0; k < RX_N; k++) if (RX[k].norad == norad) m |= RX[k].kind;
        return m;
    }

    int rxSel = 0, rxSelFor = -1;                       // wybrana czestotliwosc (C) - pamietana dla ostatniego satelity

    const SatRx* rxCur(int norad) {
        const int n = rxCount(norad);
        if (!n) return nullptr;
        if (rxSelFor != norad) {
            rxSelFor = norad;
            rxSel = 0;
        }
        return rxAt(norad, rxSel % n);
    }

    void favLoad() {
        Preferences p;
        p.begin("sat", true);
        String s = p.isKey("ulub") ? p.getString("ulub", "") : String("");
        p.end();
        favN = 0;
        if (!s.length()) {
            for (unsigned k = 0; k < sizeof(FAV_DEF) / sizeof(FAV_DEF[0]); k++) fav[favN++] = FAV_DEF[k];
            return;
        }
        while (s.length() && favN < FAV_MAX) {
            const int c = s.indexOf(',');
            const int v = (c < 0 ? s : s.substring(0, c)).toInt();
            s = c < 0 ? String("") : s.substring(c + 1);
            if (v > 0) fav[favN++] = v;
        }
    }

    void favSave() {
        String s;
        for (int i = 0; i < favN; i++) s += String(i ? "," : "") + String(fav[i]);
        Preferences p;
        p.begin("sat", false);
        p.putString("ulub", s);
        p.end();
    }

    bool isFav(int norad) {
        for (int i = 0; i < favN; i++) if (fav[i] == norad) return true;
        return false;
    }

    void favToggle(int norad) {
        for (int i = 0; i < favN; i++)
            if (fav[i] == norad) {
                for (int k = i; k + 1 < favN; k++) fav[k] = fav[k + 1];
                favN--;
                favSave();
                return;
            }
        if (favN < FAV_MAX) {
            fav[favN++] = norad;
            favSave();
        }
    }

    // przeloty ulubionych: liczone po jednym w obiegu petli (SGP4 w double - bez blokowania trackera)
    struct Row { int idx; Pass p; uint32_t calcAt; };
    Row  rows[FAV_MAX];
    int  rowN = 0, calcNext = 0;
    bool rowsDirty = true;

    void rowsBuild() {
        rowN = 0;
        for (int i = 0; i < favN && rowN < FAV_MAX; i++) {
            const int idx = findNorad(fav[i]);
            if (idx < 0) continue;
            rows[rowN].idx = idx;
            rows[rowN].p = Pass{};
            rows[rowN].calcAt = 0;
            rowN++;
        }
        calcNext = 0;
        rowsDirty = false;
    }

    bool rowsStep(uint32_t t) {                         // jeden przelot na wywolanie; true = cos policzone
        if (!t || !rowN) return false;
        for (int k = 0; k < rowN; k++) {
            Row& r = rows[(calcNext + k) % rowN];
            if (r.calcAt && r.p.ok && r.p.los > t && t - r.calcAt < 1800) continue;
            if (r.calcAt && !r.p.ok && t - r.calcAt < 600) continue;
            r.p = nextPass(r.idx, t, 0.0);
            r.calcAt = t;
            calcNext = ((calcNext + k) + 1) % rowN;
            return true;
        }
        return false;
    }

    // ------------------------------------------------------------------ pobieranie TLE (WiFi, NTP, CelesTrak / AMSAT)

    volatile int  fState = 0;                           // 0 nic, 1 szukam sieci, 2 lacze, 3 czas NTP, 4 pobieram, 5 OK,
                                                        // 6 lista sieci gotowa, <0 blad
    char          fMsg[72] = "";                        // staly bufor: pisze zadanie w tle, czyta petla glowna (bez String)
    void fSet(int st, const String& m) {
        snprintf(fMsg, sizeof(fMsg), "%s", m.c_str());
        fState = st;
    }
    volatile bool fDone = false;
    TaskHandle_t  fTask = nullptr;
    const char*   TLE_URL = "https://celestrak.org/NORAD/elements/gp.php?GROUP=amateur&FORMAT=TLE";
    // 20.11 noc: zapas - CelesTrak daje 403 "bez zmian od Twojego ostatniego pobrania" kazdemu z tego samego IP
    // (drugi T-Deck w domu bez bazy zostalby z niczym przez ~2 h); AMSAT ma ISS i SO-50 (bez IO-117).
    const char*   TLE_URL2 = "https://www.amsat.org/tle/current/nasabare.txt";

    // 20.11 noc: U bez Analizatora WiFi. Automat bierze tylko sieci z zapisanym haslem (wspolna lista "wifibt"
    // s0..s7 / p0..p7, ta sama co w Analizatorze); gdy takiej nie widac albo polaczenie sie nie uda - lista widocznych
    // sieci, wybor i haslo w module. Dobre haslo (i wybrana siec otwarta) trafia na wspolna liste.
    struct WNet { char ssid[33]; int8_t rssi; bool open, known; };
    const int     WNET_MAX = 12;
    WNet          wNets[WNET_MAX];
    volatile int  wNetN = 0;
    volatile bool wPick = false, wRetry = false;        // koniec zadania: pokaz liste sieci / wroc do hasla
    char          fSsid[33] = "", fPass[65] = "";       // siec wybrana na ekranie
    volatile bool fManual = false, fScanOnly = false;
    volatile bool fAuto = false;                        // samo przy wejsciu (TLE stare): bez listy sieci po niepowodzeniu
    uint32_t      autoTryMs = 0;                        // ostatnia proba automatu (najwyzej raz na godzine)

    String pwFindShared(const char* ssid) {
        String r;
        Preferences p;
        p.begin("wifibt", true);
        for (int i = 0; i < 8; i++)
            if (p.getString(("s" + String(i)).c_str(), "") == String(ssid)) {
                r = p.getString(("p" + String(i)).c_str(), "");
                break;
            }
        p.end();
        return r;
    }

    void pwSaveShared(const char* ssid, const char* pass) {   // jak Analizator WiFi: 8 ostatnich sieci
        Preferences p;
        p.begin("wifibt", false);
        int slot = -1;
        for (int i = 0; i < 8; i++)
            if (p.getString(("s" + String(i)).c_str(), "") == String(ssid)) {
                slot = i;
                break;
            }
        if (slot < 0) {
            slot = p.getUChar("pn", 0) % 8;
            p.putUChar("pn", (slot + 1) % 8);
        }
        p.putString(("s" + String(slot)).c_str(), ssid);
        p.putString(("p" + String(slot)).c_str(), pass);
        p.end();
    }

    void scanNets(String& ssid, String& pass) {         // skan: najlepsza siec z zapisanym haslem + lista do wyboru
        fSet(1, "szukam sieci WiFi...");
        const int n = WiFi.scanNetworks();
        String sv[8], pv[8];
        Preferences p;
        p.begin("wifibt", true);
        for (int k = 0; k < 8; k++) {
            sv[k] = p.getString(("s" + String(k)).c_str(), "");
            pv[k] = p.getString(("p" + String(k)).c_str(), "");
        }
        p.end();
        WNet tmp[WNET_MAX];
        int m = 0, best = -1000;
        for (int i = 0; i < n; i++) {
            const String s = WiFi.SSID(i);
            const wifi_auth_mode_t enc = WiFi.encryptionType(i);
            if (!s.length() || s.length() > 32 || enc == WIFI_AUTH_WPA2_ENTERPRISE) continue;
            const int r = WiFi.RSSI(i);
            int known = -1;
            for (int k = 0; k < 8; k++)
                if (sv[k].length() && sv[k] == s) {
                    known = k;
                    break;
                }
            if (known >= 0 && r > best) {
                best = r;
                ssid = s;
                pass = pv[known];
            }
            int at = -1;                                // lista: kazda nazwa raz (najsilniejszy punkt), 12 najsilniejszych
            for (int k = 0; k < m; k++)
                if (s == tmp[k].ssid) {
                    at = k;
                    break;
                }
            if (at >= 0) {
                if (r > tmp[at].rssi) tmp[at].rssi = (int8_t)r;
                continue;
            }
            if (m < WNET_MAX) {
                at = m++;
            } else {
                at = 0;
                for (int k = 1; k < m; k++)
                    if (tmp[k].rssi < tmp[at].rssi) at = k;
                if (r <= tmp[at].rssi) continue;
            }
            snprintf(tmp[at].ssid, sizeof(tmp[at].ssid), "%s", s.c_str());
            tmp[at].rssi = (int8_t)(r < -127 ? -127 : r);
            tmp[at].open = enc == WIFI_AUTH_OPEN;
            tmp[at].known = known >= 0;
        }
        WiFi.scanDelete();
        for (int a = 1; a < m; a++) {                   // najsilniejsze na gorze
            const WNet v = tmp[a];
            int b = a - 1;
            while (b >= 0 && tmp[b].rssi < v.rssi) {
                tmp[b + 1] = tmp[b];
                b--;
            }
            tmp[b + 1] = v;
        }
        memcpy(wNets, tmp, sizeof(WNet) * m);
        wNetN = m;
    }

    bool tleFileOk(const char* path) {                  // portal logowania / strona bledu z kodem 200 nie zastapi bazy
        File f = SPIFFS.open(path, FILE_READ);
        if (!f) return false;
        char b[1024];
        const int n = f.readBytes(b, sizeof(b) - 1);
        f.close();
        b[n > 0 ? n : 0] = 0;
        for (const char* q = b; *q;) {
            if (q[0] == '1' && q[1] == ' ' && tleChecksumOk(q)) return true;
            const char* nl = strchr(q, '\n');
            if (!nl) break;
            q = nl + 1;
        }
        return false;
    }

    // 21.11 (pomiar: pobieranie TLE zbijalo minimum wolnego RAM do 4,6 KB - WiFi ~50 KB + TLS ~45 KB w pamieci
    // wewnetrznej): bufory mbedTLS w PSRAM (wolne ~7 MB), bez PSRAM - wewnetrzna jak dotad.
    void* tlsCalloc(size_t n, size_t size) {
        void* p = heap_caps_calloc(n, size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        return p ? p : heap_caps_calloc(n, size, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    }

    void tlsFree(void* p) { heap_caps_free(p); }

    int getTle(const char* url, int& w, String& msg) {  // 1 = /tle.new zapisany (w B), 0 = 403, -1 = blad (msg)
        w = 0;
        mbedtls_platform_set_calloc_free(tlsCalloc, tlsFree);
        WiFiClientSecure cl;
        cl.setInsecure();                               // dane publiczne; bez paczki certyfikatow
        HTTPClient http;
        http.setTimeout(15000);
        http.setUserAgent("T-Deck-LoRa-APRS-Tracker/1.0");
        if (!http.begin(cl, url)) {
            msg = "blad polaczenia HTTPS";
            return -1;
        }
        const int code = http.GET();
        if (code == 403) {
            http.end();
            return 0;
        }
        if (code != 200) {
            http.end();
            msg = code > 0 ? "serwer odpowiedzial " + String(code) : "brak polaczenia z serwerem (" + String(code) + ")";
            return -1;
        }
        PsramSink sink;
        w = http.writeToStream(&sink);                  // ujemne = blad strumienia (nie "duzo bajtow")
        http.end();
        if (w < 500 || sink.over || sink.len != (size_t)w) {
            msg = sink.over ? String("brak pamieci na TLE") : "odpowiedz za krotka (" + String(w) + " B)";
            return -1;
        }
        const int nSat = tleCount((const char*)sink.buf);
        if (nSat < 3) {
            msg = "to nie sa dane TLE (portal WiFi?)";
            return -1;
        }
        int tries = 0;
        const bool ok = fsWriteChecked(SPIFFS, TLE_NEW, sink.buf, sink.len, 3, &tries);
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "SAT", "TLE: odebrano %d B (%d satelitow), zapis %s (prob %d)",
                   w, nSat, ok ? "OK" : "NIEUDANY", tries);
        if (!ok) {                                      // 3x niepelny zapis: zostaje stara baza
            msg = "zapis TLE nieudany (pamiec T-Decka) - zostaje stara baza";
            return -1;
        }
        return 1;
    }

    bool savedNetExists() {                             // cokolwiek na wspolnej liscie hasel (Analizator / U)
        Preferences p;
        if (!p.begin("wifibt", true)) return false;
        bool any = false;
        for (int k = 0; k < 8 && !any; k++) any = p.getString(("s" + String(k)).c_str(), "").length() > 0;
        p.end();
        return any;
    }

    void fetchTask(void*) {
        String ssid, pass;
        #ifdef HAS_WEBAPP
            const bool keepAp = WEBAPP_Utils::active();     // 22.11: strona WWW dziala - AP zostaje (AP+STA)
            const bool useLan = keepAp && !fManual && !fScanOnly && WEBAPP_Utils::lanIP().length();    // juz w sieci domowej
        #else
            const bool keepAp = false, useLan = false;
        #endif
        if (!useLan) {                                  // siec domowa strony: bez rozlaczania (podglad zostaje)
            WiFi.mode(keepAp ? WIFI_AP_STA : WIFI_STA);
            WiFi.disconnect();
            delay(100);
        }
        if (useLan) {
            ssid = WiFi.SSID();
        } else if (fManual) {                           // siec wybrana na ekranie (haslo wpisane albo otwarta)
            ssid = fSsid;
            pass = fPass;
        } else {
            scanNets(ssid, pass);
        }
        if (fScanOnly) {
            wPick = wNetN > 0;
            if (wNetN) fSet(6, "wybierz siec (" + String((int)wNetN) + " w zasiegu)");
            else fSet(-1, "nie widze zadnej sieci WiFi");
        } else if (!ssid.length()) {
            wPick = wNetN > 0;
            if (fAuto) fSet(-1, "brak zapisanej sieci w zasiegu (N = wybor sieci)");
            else fSet(-1, wNetN ? "brak zapisanego hasla - wybierz siec" : "nie widze zadnej sieci WiFi");
        } else {
            fSet(2, useLan ? "siec strony WWW: " + ssid : "lacze z " + ssid + "...");
            if (!useLan) WiFi.begin(ssid.c_str(), pass.length() ? pass.c_str() : nullptr);
            const uint32_t t0 = millis();
            while (millis() - t0 < 15000) {
                const wl_status_t st = WiFi.status();
                if (st == WL_CONNECTED) break;
                if (st == WL_CONNECT_FAILED && millis() - t0 > 4000) break;     // zle haslo: bez czekania 15 s
                delay(200);
            }
            if (WiFi.status() != WL_CONNECTED) {
                if (fManual && pass.length()) wRetry = true;    // haslo do poprawki
                else wPick = wNetN > 0;                         // inna siec z listy
                fSet(-2, "nie polaczono z " + ssid + (fManual && pass.length() ? " - zle haslo?" : ""));
            } else {
                if (fManual) pwSaveShared(ssid.c_str(), pass.c_str());  // dobre haslo / wybrana otwarta: zapamietaj
                fSet(3, "czas z NTP...");
                configTime(0, 0, "pool.ntp.org", "time.google.com");
                const uint32_t t1 = millis();
                time_t e = 0;
                while (millis() - t1 < 8000 && (e = time(nullptr)) < 1700000000) delay(200);
                if (e >= 1700000000 && !MAP_Utils::clockOk()) setTime((time_t)e);   // bez GPS: zegar trackera z NTP
                fSet(4, "pobieram TLE (CelesTrak)...");
                int w = 0;
                String msg;
                int r = getTle(TLE_URL, w, msg);
                bool amsat = false;
                if (r == 0 && tleN > 0) {               // CelesTrak 403: "bez zmian od ostatniego pobrania"
                    fSet(5, "dane sa aktualne (CelesTrak 403)");
                } else {
                    if (r != 1) {                       // 403 bez bazy (drugi T-Deck z tego IP) albo awaria: AMSAT
                        fSet(4, "pobieram TLE (zapas AMSAT)...");
                        String m2;
                        r = getTle(TLE_URL2, w, m2);
                        amsat = r == 1;
                        if (r != 1) msg = "CelesTrak/AMSAT: " + (m2.length() ? m2 : String("403"));
                    }
                    if (r == 1) {
                        SPIFFS.remove(TLE_FILE);
                        SPIFFS.rename(TLE_NEW, TLE_FILE);
                        MemOut st;                  // 23.11: z kontrola
                        st.print(e >= 1700000000 ? (uint32_t)e : nowUtc());
                        st.saveAtomic(SPIFFS, TLE_STAMP);
                        fSet(5, "pobrano " + String(w / 1024) + " KB" + (amsat ? " (AMSAT)" : ""));
                    } else {
                        fSet(-4, msg);
                    }
                }
            }
        }
        #ifdef HAS_WEBAPP
            const bool adopt = keepAp && !useLan && WEBAPP_Utils::active() && WiFi.status() == WL_CONNECTED;
            if (adopt) WEBAPP_Utils::staAdopt();        // 22.11: strona WWW zostaje w sieci domowej po TLE
        #else
            const bool adopt = false;
        #endif
        if (!useLan && !adopt) {
            WiFi.disconnect(true);                      // wylacza tylko STA
            #ifdef HAS_WEBAPP
                if (!(keepAp && WEBAPP_Utils::active()))
            #endif
            WiFi.mode(WIFI_OFF);
        }
        fDone = true;
        fTask = nullptr;
        vTaskDelete(nullptr);
    }

    bool fetchStart() {
        if (fTask) return false;
        #ifdef HAS_WEBAPP
            const bool web = WEBAPP_Utils::active();    // 22.11: strona WWW w tle - TLE przez jej WiFi (uzytkownik: "nie
        #else                                           // idzie pobrac tle jak jestem na stronie" - bylo "WiFi zajete")
            const bool web = false;
        #endif
        if (!web && WiFi.getMode() != WIFI_OFF) {       // analizator WiFi - nie przeszkadzam
            fSet(-6, "WiFi zajete (analizator WiFi)");
            return false;
        }
        fDone = false;
        fState = 1;
        return xTaskCreatePinnedToCore(fetchTask, "tle", 12288, nullptr, 1, &fTask, g_saveCore) == pdPASS;   // TLS: wiekszy stos
    }

    // ------------------------------------------------------------------ sledzenie Dopplera (odbior SSTV / FM)

    int      trkIdx = -1;
    uint32_t trkF0 = 0;
    bool     trkOn = false;

    bool trackActive() { return trkOn; }

    uint32_t trkQthMs = 0;

    bool trackHz(uint32_t& hz) {
        const uint32_t t = nowUtc();
        if (!trkOn || !t || trkIdx < 0) return false;
        if (millis() - trkQthMs > 10000) {              // 21.11: w czasie odbioru (R / Z) tez biezaca pozycja GPS
            trkQthMs = millis();                        // (wczesniej QTH z chwili wejscia - ekran satelitow nieaktywny)
            if (updateQth()) engIdx = -1;
        }
        hz = (uint32_t)((int32_t)trkF0 + dopplerHz(trkIdx, trkF0, t));
        return true;
    }

    String trackText() {
        const uint32_t t = nowUtc();
        if (!trkOn || !t || trkIdx < 0) return String("");
        const St s = state(trkIdx, t);
        const int32_t d = dopplerHz(trkIdx, trkF0, t);
        String r = String(tle[trkIdx].shortName) + " el " + String((int)lround(s.el)) + " Doppler " + (d >= 0 ? "+" : "") +
                   String(d / 1000.0f, 1) + " kHz";
        r.replace('.', ',');
        return r;
    }

    void trackEnd() { trkOn = false; }

    uint32_t trackF0() { return trkF0; }

    const char* trackName() { return (trkOn && trkIdx >= 0) ? tle[trkIdx].shortName : ""; }

    // ------------------------------------------------------------------ ekran

    enum Scr : uint8_t { S_LIST, S_ALL, S_DETAIL, S_MAP, S_INFO, S_WIFI, S_PASS, S_PASSD, S_WORLD };
    bool     active = false, startReq = false;
    Scr      scr = S_LIST;
    bool textEntry() { return scr == S_PASS; }                                     // 29.11: Kulka "tylko pisanie"
    int      sel = 0, top = 0, selIdx = -1;             // selIdx = indeks w bazie TLE (szczegoly / mapa)
    bool     uiDirty = true;
    uint32_t drawMs = 0, tickMs = 0, mapMs = 0;
    String   note;
    uint32_t noteMs = 0;
    Pass     detPass[5];
    int      detPassN = 0;
    int      detFor = -1;
    uint32_t detAt = 0;
    int16_t  order[FAV_MAX];
    int      orderN = 0;
    Scr      wBack = S_LIST;                            // ekran po wyborze sieci WiFi
    int      wSel = 0;
    char     wSsid[33] = "", wPass[65] = "";
    bool     wLoaded = false;                           // w polu zapisane haslo (pisanie zaczyna nowe)

    Adafruit_GFX& g() { return TFTCANVAS_Utils::gfx(); }

    void txt(int x, int y, const String& s, uint16_t col) {
        TFTCANVAS_Utils::fontSmall();
        g().setTextColor(col);
        g().setCursor(x, y);
        g().print(s);
    }

    void say(const String& s) {
        note = s;
        noteMs = millis();
        uiDirty = true;
    }

    const uint16_t C_DIM = 0x8410, C_SEL = 0x0410, C_VIS = 0x07E0, C_SOON = 0xFFE0, C_HEAD = 0x0410;   // 21.11: naglowek jak inne ekrany
    const char* const DIR8[8] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"};

    String dir8(double az) {
        int a = (int)lround(az);
        a = ((a % 360) + 360) % 360;
        return String(DIR8[((a + 22) / 45) % 8]);
    }

    String hhmm(uint32_t utc) {
        const time_t lt = Utils::toLocal((time_t)utc);
        char b[8];
        snprintf(b, sizeof(b), "%02d:%02d", hour(lt), minute(lt));
        return String(b);
    }

    String ddhhmm(uint32_t utc) {
        const time_t lt = Utils::toLocal((time_t)utc);
        char b[16];
        snprintf(b, sizeof(b), "%02d.%02d %02d:%02d", day(lt), month(lt), hour(lt), minute(lt));
        return String(b);
    }

    String inShort(uint32_t s) {                        // 21.11: "za 7m", "za 1h23", "za 2d05h"
        char b[16];
        if (s < 3600) snprintf(b, sizeof(b), "%um", (unsigned)(s / 60));
        else if (s < 86400) snprintf(b, sizeof(b), "%uh%02u", (unsigned)(s / 3600), (unsigned)(s % 3600 / 60));
        else snprintf(b, sizeof(b), "%ud%02uh", (unsigned)(s / 86400), (unsigned)(s % 86400 / 3600));
        return String(b);
    }

    String inLong(uint32_t s) {                         // "1 h 23 min"
        if (s < 3600) return String(s / 60) + " min";
        if (s < 86400) return String(s / 3600) + " h " + String(s % 3600 / 60) + " min";
        return String(s / 86400) + " d " + String(s % 86400 / 3600) + " h";
    }

    String mhz(uint32_t hz) {
        char b[16];
        snprintf(b, sizeof(b), "%.4f", hz / 1e6);
        String s(b);
        s.replace('.', ',');
        return s;
    }

    int tleDays() {                                     // wiek danych [dni]: z epok TLE, bez nich z daty pobrania; -1 = nie wiem
        const uint32_t t = nowUtc();
        if (!tleN || !t) return -1;
        const uint32_t ref = tleEpochMax ? tleEpochMax : tleStamp;
        if (!ref) return -1;
        return t > ref ? (int)((t - ref) / 86400) : 0;
    }

    uint16_t tleAgeCol() {
        const int d = tleDays();
        return !tleN ? 0xF800 : (d > 14 ? 0xF800 : (d > 7 ? 0xFD20 : 0xBDF7));
    }

    String tleAge() {
        if (!tleN) return String("brak TLE");
        const int d = tleDays();
        if (d < 0) return "TLE " + String(tleN);
        return "TLE " + String(d) + (d == 1 ? " dzien" : " dni");
    }

    // 21.11 (uzytkownik: "chce aby wyswietlal mi sie komunikat, jesli dane tle stana sie nieaktualne"): pasek na dole
    // listy i szczegolow (pomaranczowy > 7 dni, czerwony > 14 dni) + napis przy wejsciu do Satelitow
    String staleMsg(uint16_t& col) {
        const int d = tleDays();
        if (!tleN || d < 0) return String("");
        if (d > 14) {
            col = 0xF800;
            return "TLE NIEAKTUALNE (" + String(d) + " dni) - T = pobierz nowe";
        }
        if (d > 7) {
            col = 0xFD20;
            return "UWAGA: TLE sprzed " + String(d) + " dni - T = pobierz nowe";
        }
        return String("");
    }

    void sortRows(uint32_t t) {                         // widoczne teraz (wg elewacji), potem wg najblizszego przelotu
        orderN = rowN;
        for (int i = 0; i < rowN; i++) order[i] = (int16_t)i;
        static double key[FAV_MAX];
        for (int i = 0; i < rowN; i++) {
            const Row& r = rows[i];
            if (r.p.ok && r.p.aos <= t && r.p.los > t) key[i] = -1e12 + r.p.aos;
            else key[i] = r.p.ok ? (double)r.p.aos : 9e12;
        }
        for (int a = 1; a < orderN; a++) {
            const int16_t v = order[a];
            int b = a - 1;
            while (b >= 0 && key[order[b]] > key[v]) {
                order[b + 1] = order[b];
                b--;
            }
            order[b + 1] = v;
        }
    }

    void header(const String& title) {
        g().fillRect(0, 0, 320, 18, C_HEAD);
        TFTCANVAS_Utils::fontNormal();
        g().setTextColor(0xFFFF);
        g().setCursor(4, 14);
        g().print(title.substring(0, 18));
        const String a = tleAge();
        txt(316 - 6 * a.length(), 6, a, tleAgeCol());
        String q = (qGps ? "QTH GPS " : "QTH ostatnia ") + String(qLat, 2) + " " + String(qLon, 2);
        const uint32_t t = nowUtc();
        q += t ? "  " + hhmm(t) + " " + Utils::tzName() : String("  brak czasu (GPS / T=NTP)");
        txt(2, 22, q.substring(0, 53), t ? C_DIM : 0xFD20);
    }

    void bottom(const String& a, const String& b, uint16_t colB = 0xFFFF) {
        g().fillRect(0, 216, 320, 24, 0x39E7);
        const bool n = note.length() && millis() - noteMs < 4000;
        const bool f = fTask != nullptr || (fState != 0 && millis() - noteMs < 8000 && fMsg[0] && !n);
        txt(2, 218, (n ? note : (f ? "TLE: " + String(fMsg) : a)).substring(0, 53), n || f ? 0xFFE0 : 0xFFFF);
        txt(2, 229, b.substring(0, 53), colB);
    }

    void fixSel(int count, int rows_) {
        if (sel >= count) sel = count ? count - 1 : 0;
        if (sel < 0) sel = 0;
        if (sel < top) top = sel;
        if (sel >= top + rows_) top = sel - rows_ + 1;
        if (top < 0) top = 0;
    }

    void drawList() {
        TFTCANVAS_Utils::clear();
        header("SATELITY");
        const uint32_t t = nowUtc();
        if (!tleN) {
            txt(10, 60, "Brak bazy TLE (orbity satelitow).", 0xFFFF);
            txt(10, 76, "T = pobierz przez WiFi z CelesTrak (+ zegar z NTP).", C_DIM);
            txt(10, 88, "Bez zapisanego hasla pokaze liste sieci do wyboru.", C_DIM);
            bottom("T pobierz TLE   N sieci WiFi   I info   Q wyjscie", "");
            return;
        }
        if (!t) {
            txt(10, 60, "Brak czasu: poczekaj na GPS albo T (zegar z NTP).", 0xFD20);
            bottom("T pobierz TLE + czas   I info   Q wyjscie", "");
            return;
        }
        sortRows(t);
        const int ROWS = 15, RH = 12, Y0 = 34;
        fixSel(orderN, ROWS);
        if (!orderN) txt(10, 60, "Brak ulubionych w bazie - L lista wszystkich, U dodaj.", C_DIM);
        for (int r = 0; r < ROWS && top + r < orderN; r++) {
            const Row& w = rows[order[top + r]];
            const Tle& s = tle[w.idx];
            const int y = Y0 + r * RH;
            if (top + r == sel) g().fillRect(0, y - 2, 316, RH, C_SEL);
            String nm = String(s.shortName);
            while (nm.length() < 9) nm += ' ';
            String info;
            uint16_t col = 0xFFFF;
            if (!w.calcAt) {
                info = "licze...";
                col = C_DIM;
            } else if (!w.p.ok) {
                info = "brak przelotu w zasiegu";
                col = C_DIM;
            } else if (w.p.aos <= t && w.p.los > t) {   // TERAZ nad horyzontem
                const St st = state(w.idx, t);
                info = "TERAZ el " + String((int)lround(st.el)) + " az " + String((int)lround(st.az)) + " " + dir8(st.az) +
                       "  do " + hhmm(w.p.los);
                col = C_VIS;
            } else {                                    // 21.11: "nastepny przelot za" przy kazdym
                const uint32_t in = w.p.aos - t;
                info = "za " + inShort(in) + "  " + hhmm(w.p.aos) + " max " + String((int)lround(w.p.maxEl)) + " " +
                       String((w.p.los - w.p.aos + 30) / 60) + "m " + dir8(w.p.azAos) + ">" + dir8(w.p.azLos);
                if (in < 900) col = C_SOON;
            }
            txt(4, y, nm.substring(0, 9), col);
            txt(64, y, info.substring(0, 42), col);
            const uint8_t kd = rxKinds(s.norad);
            if (kd) txt(308, y, (kd & RX_SSTV) ? "Z" : ((kd & RX_FM) ? "R" : "P"), 0x07FF);
        }
        uint16_t sc = 0xFFFF;
        const String sm = staleMsg(sc);
        bottom("W/S ENT szczegoly M mapa T TLE L wszystkie I", sm.length() ? sm : String("TERAZ zielony, <15 min zolty, Z SSTV R radio P APRS"),
               sm.length() ? sc : (uint16_t)0xFFFF);
    }

    void drawAll() {
        TFTCANVAS_Utils::clear();
        header("WSZYSTKIE");
        const int ROWS = 15, RH = 12, Y0 = 34;
        fixSel(tleN, ROWS);
        for (int r = 0; r < ROWS && top + r < tleN; r++) {
            const Tle& s = tle[top + r];
            const int y = Y0 + r * RH;
            if (top + r == sel) g().fillRect(0, y - 2, 316, RH, C_SEL);
            const bool f = isFav(s.norad);
            txt(4, y, f ? "*" : " ", 0xFFE0);
            txt(14, y, String(s.shortName).substring(0, 14), f ? 0xFFE0 : 0xFFFF);
            txt(104, y, String(s.name).substring(0, 26), C_DIM);
            txt(276, y, String(s.norad), C_DIM);
        }
        if (tleN > ROWS) {
            g().fillRect(316, Y0 - 2, 3, ROWS * RH, 0x2104);
            const int th = ROWS * RH * ROWS / tleN;
            g().fillRect(316, Y0 - 2 + (ROWS * RH - th) * top / (tleN - ROWS), 3, th, 0xFFFF);
        }
        bottom("W/S wybor  U ulubiony (*)  ENTER szczegoly", "L / Q powrot do ulubionych");
    }

    uint32_t detFrom = 0;
    bool     detEnd = false;
    int      passSel = 0;                               // 21.11: podswietlony przelot w szczegolach (W/S)

    bool detailStep(uint32_t t) {                       // 5 przelotow wybranego: jeden na obieg petli (SGP4 w double)
        if (selIdx < 0 || !t) return false;
        if (detFor != selIdx || t - detAt > 600 || (detPassN && detPass[0].los < t)) {
            detFor = selIdx;
            detAt = t;
            detPassN = 0;
            detFrom = t;
            detEnd = false;
        }
        if (detEnd || detPassN >= 5) return false;
        const Pass p = nextPass(selIdx, detFrom, 0.0);
        if (!p.ok) {
            detEnd = true;
            return true;
        }
        detPass[detPassN++] = p;
        detFrom = p.los + 60;
        return true;
    }

    void satIcon(int x, int y) {                        // 21.11 (uzytkownik): "zolta kulka i niebieskie skrzydelka solarow"
        g().drawFastHLine(x - 12, y, 25, 0x8410);       // wysiegnik
        g().fillRect(x - 14, y - 3, 9, 7, 0x237F);      // panele
        g().fillRect(x + 6, y - 3, 9, 7, 0x237F);
        g().drawRect(x - 14, y - 3, 9, 7, 0x7DFF);
        g().drawRect(x + 6, y - 3, 9, 7, 0x7DFF);
        g().drawFastVLine(x - 10, y - 3, 7, 0x7DFF);    // podzial ogniw
        g().drawFastVLine(x + 10, y - 3, 7, 0x7DFF);
        g().fillCircle(x, y, 4, 0xFFE0);                // zolta kulka
        g().drawCircle(x, y, 4, 0xC580);
        g().drawPixel(x - 1, y - 2, 0xFFFF);            // blysk
    }

    void polar(int cx, int cy, int R, const Pass* p, const St& now) {   // niebo: srodek = zenit, brzeg = horyzont
        g().drawCircle(cx, cy, R, 0x4208);
        g().drawCircle(cx, cy, R * 2 / 3, 0x2104);
        g().drawCircle(cx, cy, R / 3, 0x2104);
        g().drawFastHLine(cx - R, cy, 2 * R, 0x2104);
        g().drawFastVLine(cx, cy - R, 2 * R, 0x2104);
        txt(cx - 2, cy - R - 9, "N", C_DIM);
        txt(cx + R + 3, cy - 3, "E", C_DIM);
        txt(cx - 2, cy + R + 2, "S", C_DIM);
        txt(cx - R - 8, cy - 3, "W", C_DIM);
        auto xy = [&](double az, double el, int& x, int& y) {
            const double r = R * (90.0 - (el < 0 ? 0 : el)) / 90.0, a = az * DEG_TO_RAD;
            x = cx + (int)lround(r * sin(a));
            y = cy - (int)lround(r * cos(a));
        };
        if (p && p->ok) {                               // tor przelotu co 20 s
            int px = 0, py = 0;
            bool first = true;
            for (uint32_t t = p->aos; t <= p->los; t += 20) {
                const St s = state(selIdx, t);
                if (!s.ok) continue;
                int x, y;
                xy(s.az, s.el, x, y);
                if (!first) g().drawLine(px, py, x, y, 0x07FF);
                px = x;
                py = y;
                first = false;
            }
            int x, y;
            xy(p->azAos, 0, x, y);
            g().fillCircle(x, y, 2, 0x07E0);
            xy(p->azLos, 0, x, y);
            g().fillCircle(x, y, 2, 0xF800);
        }
        if (now.ok && now.el > 0) {                     // satelita teraz
            int x, y;
            xy(now.az, now.el, x, y);
            satIcon(x, y);
        }
    }

    void drawDetail() {
        TFTCANVAS_Utils::clear();
        const uint32_t t = nowUtc();
        if (selIdx < 0 || selIdx >= tleN) return;
        const Tle& s = tle[selIdx];
        header(String(s.shortName));
        if (!t) {
            txt(10, 60, "Brak czasu: GPS albo T (NTP).", 0xFD20);
            bottom("Q powrot", "");
            return;
        }
        const St st = state(selIdx, t);
        int y = 34;
        txt(4, y, String(s.name).substring(0, 30) + "  NORAD " + String(s.norad), C_DIM);
        y += 12;
        if (st.ok) {
            TFTCANVAS_Utils::fontNormal();
            g().setTextColor(st.el > 0 ? C_VIS : 0xFFFF);
            g().setCursor(4, y + 12);
            g().print("Az " + String((int)lround(st.az)) + " " + dir8(st.az));
            g().setCursor(150, y + 12);
            g().print("El " + String(st.el, 1));
            y += 18;
            String l = "odleglosc " + String((int)lround(st.rangeKm)) + " km   wysokosc " + String((int)lround(st.altKm)) + " km";
            txt(4, y, l, 0xFFFF);
            y += 11;
            txt(4, y, "nad " + String(st.lat, 1) + " " + String(st.lon, 1) + "   zasieg " + String((int)lround(st.footKm)) + " km", C_DIM);
            y += 11;
        }
        const SatRx* rx = rxCur(s.norad);
        const int rn = rxCount(s.norad);
        y = 86;
        if (rx) {
            const int32_t d = dopplerHz(selIdx, rx->hz, t);
            String ds = String(d / 1000.0f, 1);
            ds.replace('.', ',');
            String l = (rn > 1 ? "[" + String(rxSel % rn + 1) + "/" + String(rn) + "] " : String("")) + mhz(rx->hz) +
                       " MHz  Doppler " + (d >= 0 ? "+" : "") + ds + " kHz";
            txt(4, y, l.substring(0, 53), 0x07FF);
            txt(4, y + 11, (String(rx->what) + (rn > 1 ? "   (F = inna czestotliwosc)" : "")).substring(0, 53), C_DIM);
        } else {
            txt(4, y, "brak nadajnika FM 70 cm - tylko przeloty", C_DIM);
        }
        y = 108;                                        // 21.11 (uzytkownik): "dodaj informacje: nastepny przelot za"
        if (detPassN && detPass[0].aos <= t && detPass[0].los > t) {
            txt(4, y, "przelot TERAZ - koniec za " + inLong(detPass[0].los - t) + ", max el " +
                      String((int)lround(detPass[0].maxEl)), C_VIS);
        } else if (detPassN) {
            const uint32_t in = detPass[0].aos - t;
            txt(4, y, ("nastepny przelot za " + inLong(in) + " (" + hhmm(detPass[0].aos) + ", max el " +
                       String((int)lround(detPass[0].maxEl)) + ")").substring(0, 53), in < 900 ? C_SOON : 0xFFFF);
        } else {
            txt(4, y, detEnd ? "brak przelotow w zasiegu szukania" : "licze przeloty...", C_DIM);
        }
        if (passSel >= detPassN) passSel = detPassN ? detPassN - 1 : 0;
        const Pass* cur = detPassN ? &detPass[passSel] : nullptr;
        polar(62, 166, 40, cur, st);
        int py = 120;
        txt(130, py, "przeloty (max el, min)", C_DIM);
        py += 12;
        for (int k = 0; k < detPassN; k++, py += 12) {
            const Pass& p = detPass[k];
            const bool now = p.aos <= t && p.los > t;
            if (k == passSel) g().fillRect(127, py - 2, 192, 12, C_SEL);     // 21.11: W/S podswietla kolejne przeloty
            String l = (now ? String("TERAZ       ") : ddhhmm(p.aos)) + "  " + String((int)lround(p.maxEl)) + "  " +
                       String((p.los - p.aos + 30) / 60) + "m " + dir8(p.azAos) + ">" + dir8(p.azLos);
            txt(130, py, l.substring(0, 31), now ? C_VIS : (p.maxEl >= 30 ? 0xFFFF : C_DIM));
        }
        if (!detPassN) txt(130, py, detEnd ? "brak przelotow w zasiegu szukania" : "licze przeloty...", C_DIM);
        uint16_t sc = 0xFFFF;
        const String sm = staleMsg(sc);
        bottom(rx ? "Z SSTV  R radio  P APRS  F czest.  M mapa  U ulub." : "M mapa   U ulubiony   ENTER szczegoly przelotu",
               sm.length() ? sm : String("A/D satelita  W/S + ENTER przelot  Q wstecz"), sm.length() ? sc : (uint16_t)0xFFFF);
    }

    // 21.11 (uzytkownik: "ws zrob podswietlenie kolejnych przelotow, a na podswietleniu enter wchodzi w szczegoly przelotu.
    // tam daj szczegoly przelotu oraz pod jakim az bedzie aos i los, oraz daj grafike linie elewacji")
    Pass     pd{};                                      // przelot w szczegolach (kopia: lista przelicza sie co 10 min)
    const int PD_N = 141;
    int8_t   pdEl[141];
    int      pdN = 0;

    void pdCompute() {                                  // krzywa elewacji raz (141 punktow SGP4), rysowanie z pamieci
        pdN = 0;
        if (!pd.ok || selIdx < 0 || pd.los <= pd.aos) return;
        const uint32_t dur = pd.los - pd.aos;
        for (int i = 0; i < PD_N; i++) {
            const St s = state(selIdx, pd.aos + (uint32_t)((uint64_t)dur * i / (PD_N - 1)));
            int e = s.ok ? (int)lround(s.el) : 0;
            if (e < 0) e = 0;
            if (e > 90) e = 90;
            pdEl[i] = (int8_t)e;
            pdN++;
        }
    }

    String hms(uint32_t utc) {
        const time_t lt = Utils::toLocal((time_t)utc);
        char b[12];
        snprintf(b, sizeof(b), "%02d:%02d:%02d", hour(lt), minute(lt), second(lt));
        return String(b);
    }

    String khz(int32_t d) {
        String s = String(d / 1000.0f, 1);
        s.replace('.', ',');
        return (d > 0 ? "+" : "") + s;
    }

    void drawPassD() {
        TFTCANVAS_Utils::clear();
        if (selIdx < 0 || selIdx >= tleN || !pd.ok) return;
        const uint32_t t = nowUtc();
        const Tle& s = tle[selIdx];
        header(String(s.shortName) + " " + ddhhmm(pd.aos).substring(0, 5));
        const St sm = state(selIdx, pd.tca);
        int y = 34;
        txt(4, y, "AOS  " + hms(pd.aos) + "   az " + String((int)lround(pd.azAos)) + " " + dir8(pd.azAos) + "  pojawi sie", C_VIS);
        y += 11;
        txt(4, y, ("MAX  " + hms(pd.tca) + "   el " + String((int)lround(pd.maxEl)) + "  az " + String((int)lround(pd.azTca)) + " " +
                   dir8(pd.azTca) + "  " + String((int)lround(sm.rangeKm)) + " km").substring(0, 53), 0xFFFF);
        y += 11;
        txt(4, y, "LOS  " + hms(pd.los) + "   az " + String((int)lround(pd.azLos)) + " " + dir8(pd.azLos) + "  zniknie", 0xFD20);
        y += 11;
        const uint32_t dur = pd.los - pd.aos;
        String l = "czas " + String(dur / 60) + " min " + String(dur % 60) + " s   ";
        if (t >= pd.aos && t < pd.los) l += "TERAZ - koniec za " + inLong(pd.los - t);
        else if (t && t < pd.aos) l += "za " + inLong(pd.aos - t);
        else l += "juz minal";
        txt(4, y, l.substring(0, 53), (t >= pd.aos && t < pd.los) ? C_VIS : C_DIM);
        y += 11;
        const SatRx* rx = rxCur(s.norad);
        if (rx) txt(4, y, ("Doppler AOS/MAX/LOS: " + khz(dopplerHz(selIdx, rx->hz, pd.aos)) + " / " +
                           khz(dopplerHz(selIdx, rx->hz, pd.tca)) + " / " + khz(dopplerHz(selIdx, rx->hz, pd.los)) + " kHz").substring(0, 53),
                    0x07FF);
        // wykres elewacji w czasie: skala do najwyzszej elewacji (co 10 st., min 20)
        const int X0 = 26, X1 = 314, YT = 96, YB = 200;
        int top = ((int)ceil(pd.maxEl / 10.0)) * 10;
        if (top < 20) top = 20;
        if (top > 90) top = 90;
        const int step = top <= 30 ? 10 : 30;
        for (int e = 0; e <= top; e += step) {
            const int yy = YB - (YB - YT) * e / top;
            g().drawFastHLine(X0, yy, X1 - X0, e ? 0x2104 : 0x8410);
            txt(2, yy - 3, String(e), C_DIM);
        }
        auto px = [&](int i) { return X0 + (X1 - X0) * i / (PD_N - 1); };
        const int iT = (int)((uint64_t)(pd.tca - pd.aos) * (PD_N - 1) / (dur ? dur : 1));
        g().drawFastVLine(px(iT), YT, YB - YT, 0x2104);
        int lx = 0, ly = 0;
        for (int i = 0; i < pdN; i++) {
            const int x = px(i), yy = YB - (YB - YT) * pdEl[i] / top;
            if (i) {
                g().drawLine(lx, ly, x, yy, 0x07FF);
                g().drawLine(lx, ly - 1, x, yy - 1, 0x07FF);    // grubsza linia
            }
            lx = x;
            ly = yy;
        }
        if (t >= pd.aos && t < pd.los && pdN) {         // teraz: znacznik na krzywej
            const int i = (int)((uint64_t)(t - pd.aos) * (PD_N - 1) / dur);
            const int x = px(i), yy = YB - (YB - YT) * pdEl[i] / top;
            g().drawFastVLine(x, YT, YB - YT, 0xFFE0);
            g().fillCircle(x, yy, 3, 0xFFE0);
        }
        txt(X0, YB + 4, hhmm(pd.aos), C_VIS);
        txt(px(iT) - 15, YB + 4, hhmm(pd.tca), 0xFFFF);
        txt(X1 - 30, YB + 4, hhmm(pd.los), 0xFD20);
        bottom("A/D przelot   Z SSTV  R radio  P APRS", "wykres: elewacja w czasie przelotu   Q wstecz");
    }

    void pdOpen(int k) {
        if (k < 0 || k >= detPassN) return;
        passSel = k;
        pd = detPass[k];
        pdCompute();
        scr = S_PASSD;
    }

    // ------------------------------------------------------------------ mapa swiata (M)
    // 21.11 (uzytkownik: "m mapa, daj konturowa mape swiata kontur bialy tlo czarne i zaznaczony na czerwono dany przelot
    // wraz z namalowanym na zielono zasiegiem sluchania satelity", "moze byc tez zoom na satelite", "moja stacja
    // zaznaczona na mapie, jak w lorze"). Rzut walcowy rownoodlegly; zielony okrag = gdzie musi byc satelita, zeby byl
    // nad moim horyzontem (wysokosc z najwyzszego punktu przelotu); czerwony = slad przelotu, jasny = nad horyzontem.
    const int   WY0 = 22, WY1 = 214, WT_N = 121;
    const float W_DPP[] = {1.125f, 0.75f, 0.5f, 0.25f, 0.125f, 0.0625f};   // stopnie na piksel (0 = caly swiat)
    const int   W_DPP_N = 6;
    int         wZoom = 3;
    double      wCLat = 50, wCLon = 19;
    bool        wOnSat = false;                         // ENTER: srodek na satelicie (sledzi) / na mnie
    float       wTLa[121], wTLo[121];
    int8_t      wTIn[121];
    int         wTN = 0;
    Pass        wmPass{};
    float       wFootDeg = 20.0f;
    Scr         worldBack = S_DETAIL;

    void wBuild() {                                     // slad przelotu (co ~30 s od AOS-20 do LOS+20 min) i zasieg
        wTN = 0;
        const uint32_t t = nowUtc();
        if (selIdx < 0 || !t) return;
        uint32_t a, b;
        if (detPassN && passSel < detPassN) {
            wmPass = detPass[passSel];
            a = wmPass.aos - 1200;
            b = wmPass.los + 1200;
        } else {                                        // bez przelotu: teraz -30 / +70 min
            wmPass = Pass{};
            a = t - 1800;
            b = t + 4200;
        }
        const uint32_t step = (b - a) / (WT_N - 1) ? (b - a) / (WT_N - 1) : 1;
        for (uint32_t u = a; u <= b && wTN < WT_N; u += step) {
            const St s = state(selIdx, u);
            if (!s.ok) continue;
            wTLa[wTN] = (float)s.lat;
            wTLo[wTN] = (float)s.lon;
            wTIn[wTN] = s.el > 0.0 ? 1 : 0;
            wTN++;
        }
        const St h = state(selIdx, wmPass.ok ? wmPass.tca : t);
        const double R = 6371.0;
        wFootDeg = h.ok ? (float)(acos(R / (R + h.altKm)) * RAD_TO_DEG) : 20.0f;
    }

    void wFit() {                                       // zasieg satelity + margines (w poziomie szerszy z cos szerokosci)
        const uint32_t t = nowUtc();
        const St s = t ? state(selIdx, t) : St{};
        const float foot = s.ok ? (float)(s.footKm / 111.2) : wFootDeg;
        const float la = s.ok ? (float)s.lat : (float)qLat;
        float c = cosf(la * DEG_TO_RAD);
        if (c < 0.25f) c = 0.25f;
        const float needV = (2.0f * foot + 8.0f) / (float)(WY1 - WY0);
        const float needH = (2.0f * foot / c + 8.0f) / 320.0f;
        const float need = needV > needH ? needV : needH;
        wZoom = 0;
        while (wZoom + 1 < W_DPP_N && W_DPP[wZoom + 1] >= need) wZoom++;
    }

    void wOpen(Scr back) {
        worldBack = back;
        wCLat = qLat;
        wCLon = qLon;
        wOnSat = true;                                  // srodek na satelicie, podaza za nim (ENTER: na mnie)
        wBuild();
        wFit();
        scr = S_WORLD;
    }

    void wXY(double la, double lo, int& x, int& y) {
        double dl = lo - wCLon;
        while (dl > 180.0) dl -= 360.0;
        while (dl < -180.0) dl += 360.0;
        const float dpp = W_DPP[wZoom];
        x = 160 + (int)lround(dl / dpp);
        y = (WY0 + WY1) / 2 - (int)lround((la - wCLat) / dpp);
    }

    void wSeg(int x1, int y1, int x2, int y2, uint16_t col) {
        if (abs(x2 - x1) > (int)(180.0f / W_DPP[wZoom])) return;    // przejscie przez szew 180 st. - bez kreski przez mape
        if ((x1 < 0 && x2 < 0) || (x1 > 319 && x2 > 319) || (y1 < WY0 && y2 < WY0) || (y1 > WY1 && y2 > WY1)) return;
        g().drawLine(x1, y1, x2, y2, col);
    }

    const char* s0name() { return (selIdx >= 0 && selIdx < tleN) ? tle[selIdx].shortName : ""; }

    void drawWorld() {
        TFTCANVAS_Utils::clear();                       // tlo czarne
        if (selIdx < 0 || selIdx >= tleN) return;
        const uint32_t t = nowUtc();
        const St now = t ? state(selIdx, t) : St{};
        if (wOnSat && now.ok) {                         // zoom / srodek na satelicie: sledzenie
            wCLat = now.lat;
            wCLon = now.lon;
        }
        for (int lo = -180; lo < 180; lo += 30) {       // siatka co 30 st. (ciemna)
            int x1, y1, x2, y2;
            wXY(80, lo, x1, y1);
            wXY(-80, lo, x2, y2);
            const int ya = max(WY0, y1), yb = min(WY1, y2);
            if (x1 >= 0 && x1 < 320 && yb > ya) g().drawFastVLine(x1, ya, yb - ya, 0x18E3);
        }
        for (int la = -60; la <= 60; la += 30) {
            int x, y;
            wXY(la, wCLon, x, y);
            if (y > WY0 && y < WY1) g().drawFastHLine(0, y, 320, la ? 0x18E3 : 0x3186);
        }
        int i = 0;                                      // kontury ladow: biale
        while (i + 1 < WORLD_COAST_N) {
            if (WORLD_COAST[i] != 32767) {
                i++;
                continue;
            }
            const int n = WORLD_COAST[i + 1];
            i += 2;
            int px = 0, py = 0;
            for (int k = 0; k < n && i + 1 < WORLD_COAST_N; k++, i += 2) {
                int x, y;
                wXY(WORLD_COAST[i + 1] / 100.0, WORLD_COAST[i] / 100.0, x, y);
                if (k) wSeg(px, py, x, y, 0xFFFF);
                px = x;
                py = y;
            }
        }
        if (now.ok) {                                   // zasieg: zielony okrag wokol satelity (z jego wysokosci teraz)
            const double d = now.footKm / 6371.0, f1 = now.lat * DEG_TO_RAD, l1 = now.lon * DEG_TO_RAD;
            int px = 0, py = 0;
            for (int b = 0; b <= 360; b += 4) {
                const double br = b * DEG_TO_RAD;
                const double f2 = asin(sin(f1) * cos(d) + cos(f1) * sin(d) * cos(br));
                const double l2 = l1 + atan2(sin(br) * sin(d) * cos(f1), cos(d) - sin(f1) * sin(f2));
                int x, y;
                wXY(f2 * RAD_TO_DEG, l2 * RAD_TO_DEG, x, y);
                if (b) {
                    wSeg(px, py, x, y, 0x07E0);
                    wSeg(px, py + 1, x, y + 1, 0x07E0);
                }
                px = x;
                py = y;
            }
        }
        int iA = -1, iL = -1;                           // slad przelotu: czerwony (jasny i gruby = nad horyzontem)
        for (int k = 0; k < wTN; k++) {
            int x, y;
            wXY(wTLa[k], wTLo[k], x, y);
            if (k) {
                int x0, y0;
                wXY(wTLa[k - 1], wTLo[k - 1], x0, y0);
                const bool in = wTIn[k] && wTIn[k - 1];
                wSeg(x0, y0, x, y, in ? 0xF800 : 0x7800);
                if (in) {
                    wSeg(x0, y0 + 1, x, y + 1, 0xF800);
                    wSeg(x0 + 1, y0, x + 1, y, 0xF800);
                }
            }
            if (wTIn[k]) {
                if (iA < 0) iA = k;
                iL = k;
            }
        }
        if (wmPass.ok && iA >= 0) {                      // AOS / LOS z godzina
            int x, y;
            wXY(wTLa[iA], wTLo[iA], x, y);
            g().fillCircle(x, y, 3, 0x07E0);            // 21.11: na sladzie same kropki, opis AOS / LOS przy mojej stacji
            wXY(wTLa[iL], wTLo[iL], x, y);
            g().fillCircle(x, y, 3, 0xFD20);
        }
        {                                               // moja stacja jak na mapie LoRa: zielona kropka + znak
            int x, y;
            wXY(qLat, qLon, x, y);
            if (x > -10 && x < 330 && y > WY0 - 10 && y < WY1 + 10) {
                g().fillCircle(x, y, 4, 0x07E0);
                g().drawCircle(x, y, 5, 0xFFFF);
                txt(x + 8, y - 3, Config.beacons[myBeaconsIndex].callsign, 0xFFFF);
                int yy = y + 7;
                if (wmPass.ok) {                        // 21.11 (uzytkownik): AOS / LOS obok mojego QTH
                    txt(x + 8, yy, "AOS " + hhmm(wmPass.aos) + " " + dir8(wmPass.azAos), 0x07E0);
                    txt(x + 8, yy + 10, "LOS " + hhmm(wmPass.los) + " " + dir8(wmPass.azLos), 0xFD20);
                    yy += 20;
                }
                if (now.ok)                             // gdzie jest satelita teraz (z mojej stacji)
                    txt(x + 8, yy, String(s0name()) + " az " + String((int)lround(now.az)) + " " + dir8(now.az) + " el " +
                                       String((int)lround(now.el)), 0xFFE0);
            }
        }
        if (now.ok) {                                   // satelita teraz: zolty
            int x, y;
            wXY(now.lat, now.lon, x, y);
            if (x > -20 && x < 340 && y > WY0 - 10 && y < WY1 + 10) {
                satIcon(x, y);
                txt(x + 16, y + 3, String(tle[selIdx].shortName), 0xFFE0);
            }
        }
        g().fillRect(0, 0, 320, WY0, 0x0000);           // opis u gory
        const Tle& s = tle[selIdx];
        String l1 = String(s.shortName);                // 21.11 (uzytkownik): aktualna pozycja satelity
        if (now.ok) {
            char b[56];
            snprintf(b, sizeof(b), "  teraz %.2f%c %.2f%c  wys. %d km", fabs(now.lat), now.lat >= 0 ? 'N' : 'S', fabs(now.lon),
                     now.lon >= 0 ? 'E' : 'W', (int)lround(now.altKm));
            l1 += b;
        }
        txt(3, 2, l1.substring(0, 53), 0xFFE0);
        const String l2 = wmPass.ok ? "przelot " + ddhhmm(wmPass.aos) + " max " + String((int)lround(wmPass.maxEl)) + " " +
                                      dir8(wmPass.azAos) + ">" + dir8(wmPass.azLos)
                                    : String("brak przelotu w zasiegu");
        txt(3, 12, l2.substring(0, 34), 0xFFFF);
        txt(3 + 6 * ((int)min((unsigned)l2.length(), 34u) + 2), 12,
            "zasieg " + String((int)lround(now.ok ? now.footKm : wFootDeg * 111.2f)) + " km", 0x07E0);
        bottom("Z/X zoom  kulka/WASD przesun  ENTER ja/satelita", "B/N poprzedni / nastepny przelot   Q wstecz");
    }

    void worldKey(uint8_t k, bool back) {
        const float stepDeg = 40.0f * W_DPP[wZoom];
        switch (k) {
            case 'z': case 'Z': if (wZoom > 0) wZoom--; return;
            case 'x': case 'X': if (wZoom + 1 < W_DPP_N) wZoom++; return;
            // 21.11 (uzytkownik: "mapa iss odwroc gora dol lewo prawo"): kierunki odwrotnie niz na mapie LoRa
            case 181: case 'w': case 'W': wOnSat = false; wCLat = max(-80.0, wCLat - stepDeg); return;
            case 182: case 's': case 'S': wOnSat = false; wCLat = min(80.0, wCLat + stepDeg); return;
            case 180: case 'a': case 'A': wOnSat = false; wCLon += stepDeg; if (wCLon > 180.0) wCLon -= 360.0; return;
            case 183: case 'd': case 'D': wOnSat = false; wCLon -= stepDeg; if (wCLon < -180.0) wCLon += 360.0; return;
            case 13:                                    // srodek na satelicie (sledzi) <-> na mnie
                wOnSat = !wOnSat;
                if (!wOnSat) {
                    wCLat = qLat;
                    wCLon = qLon;
                }
                say(wOnSat ? "Srodek na satelicie (podaza za nim), Z/X zoom" : "Srodek na mojej stacji (ENTER: satelita)");
                return;
            case 'n': case 'N':
                if (passSel + 1 < detPassN) {
                    passSel++;
                    wBuild();
                }
                return;
            case 'b': case 'B':
                if (passSel > 0) {
                    passSel--;
                    wBuild();
                }
                return;
            default:
                if (k == 'q' || k == 'Q' || k == 27 || k == 8) scr = worldBack;
                (void)back;
                return;
        }
    }

    String asc(const char* s, int maxLen) {             // nazwa sieci: znak spoza ASCII jako '?'
        String r;
        for (int i = 0; s[i] && i < maxLen; i++) {
            const uint8_t c = (uint8_t)s[i];
            if (c >= 0x80 && c < 0xC0) continue;        // dalszy bajt znaku UTF-8
            r += (c >= 32 && c < 127) ? (char)c : '?';
        }
        return r;
    }

    void drawWifi() {
        TFTCANVAS_Utils::clear();
        header("SIEC WiFi");
        txt(4, 34, "Siec do pobrania TLE i czasu (zielona = haslo znane):", C_DIM);
        const int ROWS = 13, RH = 13, Y0 = 48;
        const int n = wNetN;
        if (wSel >= n) wSel = n ? n - 1 : 0;
        const int t0 = wSel >= ROWS ? wSel - ROWS + 1 : 0;
        for (int r = 0; r < ROWS && t0 + r < n; r++) {
            const WNet& w = wNets[t0 + r];
            const int y = Y0 + r * RH;
            if (t0 + r == wSel) g().fillRect(0, y - 2, 320, RH, C_SEL);
            txt(4, y, asc(w.ssid, 32).substring(0, 31), w.known ? C_VIS : 0xFFFF);
            txt(196, y, String((int)w.rssi) + " dBm", w.rssi >= -60 ? C_VIS : (w.rssi >= -75 ? C_SOON : 0xFD20));
            txt(250, y, w.known ? "zapisane" : (w.open ? "otwarta" : "haslo"), w.known ? C_VIS : C_DIM);
        }
        if (!n) txt(10, 70, "Nie widze zadnej sieci WiFi - T skanuj ponownie.", 0xFD20);
        bottom("W/S wybor  ENTER dalej  T skanuj ponownie  Q wstecz", "haslo zapisze sie po udanym polaczeniu");
    }

    void drawPass() {
        TFTCANVAS_Utils::clear();
        header("HASLO WiFi");
        TFTCANVAS_Utils::fontNormal();
        g().setTextColor(0xFFFF);
        g().setCursor(4, 52);
        g().print(asc(wSsid, 32).substring(0, 28));
        const String p = String(wPass);
        txt(4, 62, "haslo (" + String(p.length()) + " zn.):", 0xBDF7);
        const String shown = p + "_";
        TFTCANVAS_Utils::fontNormal();
        g().setTextColor(0xFFFF);
        for (int l = 0; l < 3; l++) {
            const int a = l * 26;
            if (a >= (int)shown.length()) break;
            g().setCursor(4, 92 + l * 18);
            g().print(shown.substring(a, min((int)shown.length(), a + 26)));
        }
        if (wLoaded) txt(4, 150, "zapisane haslo - ENTER uzyj, pisanie = nowe haslo", C_VIS);
        txt(4, 166, "Alt + klawisz = cyfry i znaki, Shift = wielkie.", C_DIM);
        txt(4, 178, "Dobre haslo zapisze sie (wspolne z Analizatorem", C_DIM);
        txt(4, 188, "WiFi) - nastepnym razem T pobierze samo.", C_DIM);
        bottom("ENTER polacz i pobierz TLE   Backspace usun", "kulka w lewo = powrot do listy sieci");
    }

    void draw() {
        drawMs = millis();
        uiDirty = false;
        if (scr == S_MAP) return;
        if (scr == S_INFO) {
            INFO_Screen::show(INFO_Screen::INFO_SAT, true);
            return;
        }
        if (scr == S_DETAIL) drawDetail();
        else if (scr == S_ALL) drawAll();
        else if (scr == S_WIFI) drawWifi();
        else if (scr == S_PASS) drawPass();
        else if (scr == S_PASSD) drawPassD();
        else if (scr == S_WORLD) drawWorld();
        else drawList();
        TFTCANVAS_Utils::push();
    }

    // ------------------------------------------------------------------ mapa (slad, zasieg)

    float trkLa[100], trkLo[100];

    void mapUpdate(uint32_t t) {
        if (selIdx < 0 || !t) return;
        const St st = state(selIdx, t);
        if (!st.ok) return;
        int n = 0;
        for (int k = -30; k <= 69 && n < 100; k++) {    // -30 .. +69 min co minute
            const St s = state(selIdx, t + k * 60);
            if (!s.ok) continue;
            trkLa[n] = (float)s.lat;
            trkLo[n] = (float)s.lon;
            n++;
        }
        String l1 = String(tle[selIdx].shortName) + "  el " + String(st.el, 1) + "  az " + String((int)lround(st.az)) + " " +
                    dir8(st.az) + "  " + String((int)lround(st.rangeKm)) + " km";
        String l2 = "wys. " + String((int)lround(st.altKm)) + " km, zasieg radiowy " + String((int)lround(st.footKm)) + " km";
        MAP_Utils::satSet(st.lat, st.lon, (float)st.footKm, trkLa, trkLo, n, l1, l2);
    }

    // ------------------------------------------------------------------ klawisze

    int rowIdx(int i) { return (i >= 0 && i < orderN) ? rows[order[i]].idx : -1; }

    void startRx(uint8_t mode) {                        // Z: SSTV (0), R: radio Radio70 (1), P: APRS (2) - wybrana czest., Doppler
        if (selIdx < 0) return;
        const SatRx* rx = rxCur(tle[selIdx].norad);
        if (!rx) {
            say("Brak czestotliwosci odbioru dla tego satelity");
            return;
        }
        if (!nowUtc()) {
            say("Brak czasu - Doppler niemozliwy (GPS albo T)");
            return;
        }
        if (fTask) {                                    // 21.11: WiFi + TLS w tle i jednoczesny start radia = RAM do ~5 KB
            say("Chwila - pobieram TLE (WiFi), potem Z / R");
            return;
        }
        #if defined(HAS_SSTV) && defined(HAS_RADIO70)
            trkIdx = selIdx;
            trkF0 = rx->hz;
            trkOn = true;
            uint32_t hz = rx->hz;
            trackHz(hz);
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "SAT", "%s %s %.4f MHz (Doppler %.1f kHz)",
                       mode == 1 ? "radio" : (mode == 2 ? "APRS" : "SSTV"),
                       tle[selIdx].shortName, rx->hz / 1e6, ((int32_t)hz - (int32_t)rx->hz) / 1000.0);
            char nm[16];
            snprintf(nm, sizeof(nm), "%s", tle[selIdx].shortName);
            exit();
            if (mode == 1) RADIO70_Utils::enterSat(hz, rx->w);
            #ifdef HAS_APRS2
            else if (mode == 2) APRS2_Utils::enterSat(hz, 2, nm);       // 21.11: APRS 1200 z Dopplerem (25 kHz)
            #endif
            else SSTV_Utils::enterSat(hz, 2);           // SSTV: 25 kHz
            (void)nm;
        #else
            say("Odbior niedostepny w tej wersji");
        #endif
    }

    void scanStart() {                                  // N / U na liscie sieci: sam skan, potem wybor
        if (fTask) {
            say("WiFi zajete - pobieranie trwa");
            return;
        }
        fScanOnly = true;
        fManual = false;
        fAuto = false;
        if (fetchStart()) say("Szukam sieci WiFi...");
        else fScanOnly = false;
    }

    void startManual(const char* ssid, const char* pass) {   // ENTER na sieci otwartej albo po wpisaniu hasla
        if (fTask) {
            say("Pobieranie TLE juz trwa");
            return;
        }
        snprintf(fSsid, sizeof(fSsid), "%s", ssid);
        snprintf(fPass, sizeof(fPass), "%s", pass);
        fManual = true;
        fScanOnly = false;
        fAuto = false;
        if (fetchStart()) {
            scr = wBack;
            say("Lacze z " + asc(ssid, 24) + "...");
        } else {
            fManual = false;
        }
    }

    void wifiKey(uint8_t k, bool back) {
        const int n = wNetN;
        switch (k) {
            case 181: case 'w': case 'W': if (wSel > 0) wSel--; return;
            case 182: case 's': case 'S': if (wSel + 1 < n) wSel++; return;
            case 't': case 'T': case 'n': case 'N': scanStart(); return;
            case 13: case 183: {
                if (wSel >= n) return;
                const WNet w = wNets[wSel];
                snprintf(wSsid, sizeof(wSsid), "%s", w.ssid);
                if (w.open) {
                    startManual(w.ssid, "");
                    return;
                }
                const String pw = pwFindShared(w.ssid);
                snprintf(wPass, sizeof(wPass), "%s", pw.c_str());
                wLoaded = pw.length() > 0;
                scr = S_PASS;
                return;
            }
            default:
                if (back) scr = wBack;
                return;
        }
    }

    void passKey(uint8_t k) {                           // pole hasla: kazdy znak (tez q / u / i) idzie do hasla
        size_t n = strlen(wPass);
        if (k == 13) {
            if (n) startManual(wSsid, wPass);
            else say("Wpisz haslo (siec nie jest otwarta)");
        } else if (k == 180) {
            scr = S_WIFI;
        } else if (k == 8) {
            if (wLoaded) wPass[0] = 0;
            else if (n) wPass[n - 1] = 0;
            wLoaded = false;
        } else if (k >= 32 && k < 127) {
            if (wLoaded) {
                wPass[0] = 0;
                n = 0;
                wLoaded = false;
            }
            if (n < sizeof(wPass) - 1) {
                wPass[n] = (char)k;
                wPass[n + 1] = 0;
            }
        }
    }

    void processKey(char key) {
        if (!active || startReq) return;
        const uint8_t k = (uint8_t)key;
        const bool back = k == 'q' || k == 'Q' || k == 27 || k == 8 || k == 180;
        uiDirty = true;
        if (scr == S_PASS) {
            passKey(k);
            return;
        }
        if (scr == S_INFO) {
            scr = S_LIST;
            return;
        }
        if (scr == S_MAP) {
            if (!MAP_Utils::modal() && (k == 'q' || k == 'Q' || k == 27 || k == 8)) {
                MAP_Utils::satEnd();
                scr = S_DETAIL;
                TFTCANVAS_Utils::invalidate();
            } else {
                MAP_Utils::processKey(key);
            }
            return;
        }
        if (scr == S_WIFI) {
            wifiKey(k, back);
            return;
        }
        if (scr == S_WORLD) {
            worldKey(k, back);
            return;
        }
        if (k == 't' || k == 'T') {                     // 21.11 uzytkownik: U = ulubione -> TLE pod T
            if (fTask) {                                // flagi zadania w toku zostaja (reczne haslo musi sie zapisac)
                say("Pobieranie TLE juz trwa");
                return;
            }
            wBack = scr;
            fManual = false;
            fScanOnly = false;
            fAuto = false;
            if (fetchStart()) say("Pobieranie TLE...");
            return;
        }
        if (k == 'n' || k == 'N') {                     // lista sieci WiFi (wybor / nowe haslo)
            wBack = scr;
            scanStart();
            return;
        }
        if (k == 'i' || k == 'I' || k == '?') {
            scr = S_INFO;
            return;
        }
        if (scr == S_DETAIL) {
            switch (k) {
                case 'z': case 'Z': startRx(0); return;         // 21.11 uzytkownik: "z na sstv jak zdjecia"
                case 'r': case 'R': startRx(1); return;         // "r jak radio, aby tez sluchac satelity"
                case 'p': case 'P': startRx(2); return;         // 21.11 uzytkownik: "obok radia, sstv kolejna funkcja aprs"
                case 'f': case 'F': {                           // 21.11 uzytkownik: F = czestotliwosc (bylo C)
                    const int n = rxCount(tle[selIdx].norad);
                    if (n > 1) {
                        rxCur(tle[selIdx].norad);
                        rxSel = (rxSel + 1) % n;
                        const SatRx* r = rxCur(tle[selIdx].norad);
                        if (r) say("Czestotliwosc " + mhz(r->hz) + " - " + r->what);
                    } else {
                        say(n ? "Ten satelita ma jedna czestotliwosc" : "Brak nadajnika FM 70 cm");
                    }
                    return;
                }
                case 'm': case 'M':                             // 21.11: mapa swiata (kontury, przelot, zasieg)
                    wOpen(S_DETAIL);
                    return;
                case 'u': case 'U':                             // 21.11 uzytkownik: U = ulubione (bylo F)
                    favToggle(tle[selIdx].norad);
                    rowsDirty = true;
                    say(isFav(tle[selIdx].norad) ? "Dodany do ulubionych" : "Usuniety z ulubionych");
                    return;
                case 'a': case 'A': case 'd': case 'D': case 183: {    // 21.11 uzytkownik: "a d zrob poprzedni nastepny"
                    const bool prev = k == 'a' || k == 'A';
                    if (orderN) {
                        sel = (sel + (prev ? orderN - 1 : 1)) % orderN;
                        const int ix = rowIdx(sel);
                        if (ix >= 0) selIdx = ix;
                        passSel = 0;
                    }
                    return;
                }
                case 181: case 'w': case 'W': if (passSel > 0) passSel--; return;          // "ws podswietlenie przelotow"
                case 182: case 's': case 'S': if (passSel + 1 < detPassN) passSel++; return;
                case 13:                                        // "na podswietleniu enter wchodzi w szczegoly przelotu"
                    if (detPassN) pdOpen(passSel);
                    else say(detEnd ? "Brak przelotow w zasiegu szukania" : "Licze przeloty...");
                    return;
                default:
                    if (back) scr = S_LIST;
                    return;
            }
        }
        if (scr == S_PASSD) {
            switch (k) {
                case 'a': case 'A': if (passSel > 0) pdOpen(passSel - 1); return;     // 21.11 uzytkownik: A/D przelot
                case 'd': case 'D': case 183: if (passSel + 1 < detPassN) pdOpen(passSel + 1); return;
                case 'z': case 'Z': startRx(0); return;
                case 'r': case 'R': startRx(1); return;
                case 'p': case 'P': startRx(2); return;
                default:
                    if (back || k == 13) scr = S_DETAIL;
                    return;
            }
        }
        if (scr == S_ALL) {
            switch (k) {
                case 181: case 'w': case 'W': if (sel > 0) sel--; return;
                case 182: case 's': case 'S': if (sel + 1 < tleN) sel++; return;
                case 'u': case 'U':                         // 21.11: U = ulubiony (bylo F)
                    if (sel < tleN) {
                        favToggle(tle[sel].norad);
                        rowsDirty = true;
                    }
                    return;
                case 13: case 183:
                    if (sel < tleN) {
                        selIdx = sel;
                        scr = S_DETAIL;
                    }
                    return;
                default:
                    if (back || k == 'l' || k == 'L') {
                        scr = S_LIST;
                        sel = top = 0;
                    }
                    return;
            }
        }
        switch (k) {                                    // lista ulubionych
            case 181: case 'w': case 'W': if (sel > 0) sel--; break;
            case 182: case 's': case 'S': if (sel + 1 < orderN) sel++; break;
            case 13: case 183:
                if (rowIdx(sel) >= 0) {
                    selIdx = rowIdx(sel);
                    passSel = 0;
                    scr = S_DETAIL;
                }
                break;
            case 'm': case 'M':
                if (rowIdx(sel) >= 0) {
                    selIdx = rowIdx(sel);
                    passSel = 0;
                    wOpen(S_LIST);
                }
                break;
            case 'l': case 'L':
                if (tleN) {
                    scr = S_ALL;
                    sel = top = 0;
                }
                break;
            case 'u': case 'U':                             // 21.11: U = ulubione (tu: usun zaznaczonego z ulubionych)
                if (rowIdx(sel) >= 0) {
                    const int nr = tle[rowIdx(sel)].norad;
                    favToggle(nr);
                    rowsDirty = true;
                    say(isFav(nr) ? "Dodany do ulubionych" : "Usuniety z ulubionych (L = wszystkie, U dodaje)");
                }
                break;
            default:
                if (back) exit();
                break;
        }
    }

    void joystick(char key) {
        if (!active || startReq) return;
        if (scr == S_MAP && MAP_Utils::isActive()) MAP_Utils::joystick(key);
        else processKey(key);
    }

    // ------------------------------------------------------------------ petla, wejscie, wyjscie

    bool isActive() { return active; }

    int resumeIdx = -1;                                 // po odbiorze SSTV: szczegoly tego satelity zamiast listy

    void resumeDetail() {
        if (active || trkIdx < 0) return;
        resumeIdx = trkIdx;
        enter();
    }

    void enter() {
        if (active) return;
        active = true;
        startReq = true;
        menuDisplay = 0;
    }

    void exit() {
        if (!active) return;
        if (scr == S_MAP) MAP_Utils::satEnd();
        active = false;
        startReq = false;
        scr = S_LIST;
        menuDisplay = 0;
        refreshDisplayTime = 0;
        TFTCANVAS_Utils::invalidate();
    }

    void loop() {
        if (fDone) {                                    // koniec pobierania TLE / skanu sieci (zadanie w tle)
            fDone = false;
            if (fState == 5) {
                loadTle();
                rowsDirty = true;
                engIdx = -1;
            }
            if (fAuto) {                                // automat: bez wyskakujacej listy sieci
                wPick = false;
                wRetry = false;
            }
            fAuto = false;
            if (active && (wPick || wRetry)) {          // brak zapisanego hasla / nieudane polaczenie: wybor sieci
                if (scr == S_MAP) {
                    MAP_Utils::satEnd();
                    wBack = S_DETAIL;
                    TFTCANVAS_Utils::invalidate();
                } else if (scr != S_WIFI && scr != S_PASS && scr != S_INFO) {
                    wBack = scr;
                }
                if (wPick) wSel = 0;
                scr = wRetry ? S_PASS : S_WIFI;
            }
            wPick = false;
            wRetry = false;
            fManual = false;
            fScanOnly = false;
            noteMs = millis();
            uiDirty = true;
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "SAT", "TLE: %s", fMsg);
        }
        if (!active) return;
        if (startReq) {
            startReq = false;
            if (!tleN) loadTle();                       // baza pusta: plik mogl dojsc w miedzyczasie
            favLoad();
            updateQth();
            rowsDirty = true;
            scr = S_LIST;
            sel = top = 0;
            if (resumeIdx >= 0 && resumeIdx < tleN) {   // powrot z odbioru SSTV
                selIdx = resumeIdx;
                scr = S_DETAIL;
            }
            resumeIdx = -1;
            // 20.11 noc ("ladnie i prosto"): TLE starsze niz 3 dni (albo brak bazy / zegara) i jest zapisana siec -
            // pobranie w tle przy wejsciu, najwyzej raz na godzine; bez sieci w zasiegu tylko napis na dole
            const uint32_t tu = nowUtc();
            const int td = tleDays();
            const bool stale = !tleN || !tu || td < 0 || td > 3;
            if (stale && !fTask && (!autoTryMs || millis() - autoTryMs > 3600000UL) && WiFi.getMode() == WIFI_OFF &&
                savedNetExists()) {
                autoTryMs = millis();
                fAuto = true;
                fManual = false;
                fScanOnly = false;
                if (!fetchStart()) fAuto = false;
            }
            if (!fTask && tleN && tu && tleDays() > 7)    // 21.11: komunikat przy wejsciu (automat nie pobiera)
                say("TLE sprzed " + String(tleDays()) + " dni - przeloty niedokladne, T = pobierz");
            TFTCANVAS_Utils::invalidate();
            uiDirty = true;
        }
        const uint32_t now = millis();
        const uint32_t t = nowUtc();
        if (now - tickMs > 1000) {                      // QTH co 1 s (zmiana = przeliczenie)
            tickMs = now;
            if (updateQth()) {
                engIdx = -1;
                rowsDirty = true;
            }
        }
        if (rowsDirty && tleN) rowsBuild();
        if ((scr == S_DETAIL || scr == S_PASSD || scr == S_WORLD) ? detailStep(t) : rowsStep(t)) uiDirty = true;   // jeden na obieg
        if (scr == S_MAP) {
            if (!MAP_Utils::isActive()) {
                scr = S_DETAIL;
                TFTCANVAS_Utils::invalidate();
                uiDirty = true;
                return;
            }
            if (now - mapMs > 1000) {
                mapMs = now;
                mapUpdate(t);
            }
            MAP_Utils::loop();
            return;
        }
        if (uiDirty || now - drawMs > 1000) draw();
        if (noteMs && now - noteMs > 4000 && note.length()) {
            note = "";
            uiDirty = true;
        }
    }

    // ------------------------------------------------------------------ test przez USB (DEV_DIAG)

    void serialCommand(const String& l) {
        if (l == "#SATON") {
            enter();
        } else if (l == "#SATOFF") {
            exit();
        } else if (l == "#SATTLE") {
            Serial.printf("#SATTLE start=%d\n", fetchStart() ? 1 : 0);
        } else if (l == "#SAT") {
            const uint32_t t = nowUtc();
            Serial.printf("#SAT akt=%d ekran=%d tle=%d znacznik=%lu czas=%lu qth=%.4f %.4f gps=%d ulub=%d wierszy=%d sieci=%d "
                          "haslo=%d pobieranie=%d %s\n", active ? 1 : 0, (int)scr, tleN, (unsigned long)tleStamp, (unsigned long)t, qLat, qLon,
                          qGps ? 1 : 0, favN, rowN, (int)wNetN, (int)strlen(wPass), (int)fState, fMsg);
            for (int i = 0; i < wNetN; i++)
                Serial.printf("#SATW %d rssi=%d otwarta=%d zapisana=%d\n", i, wNets[i].rssi, wNets[i].open ? 1 : 0,
                              wNets[i].known ? 1 : 0);
            for (int i = 0; i < rowN && t; i++) {
                const Row& r = rows[i];
                const St s = state(r.idx, t);
                Serial.printf("#SATP %-10s el=%.1f az=%.0f odl=%.0f | AOS %s max %.0f LOS %s ok=%d\n", tle[r.idx].shortName, s.el, s.az,
                              s.rangeKm, r.p.ok ? ddhhmm(r.p.aos).c_str() : "-", r.p.maxEl, r.p.ok ? hhmm(r.p.los).c_str() : "-",
                              r.p.ok ? 1 : 0);
            }
            if (trkOn) Serial.printf("#SATTRK %s\n", trackText().c_str());
        }
        #ifdef DEV_DIAG
        else if (l.startsWith("#SATQTH ")) {            // #SATQTH lat lon (0 0 = GPS / ostatnia)
            testQ[0] = l.substring(8).toFloat();
            const int sp = l.indexOf(' ', 8);
            testQ[1] = sp > 0 ? l.substring(sp + 1).toFloat() : 0.0f;
            engIdx = -1;
            rowsDirty = true;
            updateQth();
            Serial.printf("#SATQTH %.4f %.4f\n", qLat, qLon);
        } else if (l.startsWith("#SATT ")) {            // #SATT unix - zegar (test bez GPS / NTP)
            const uint32_t u = (uint32_t)l.substring(6).toInt();
            if (u > 1700000000UL) setTime((time_t)u);
            rowsDirty = true;
            Serial.printf("#SATT %lu\n", (unsigned long)nowUtc());
        } else if (l.startsWith("#SATPW ")) {           // 20.11: #SATPW ssid|haslo - wpis na wspolnej liscie (test)
            const int b = l.indexOf('|');
            if (b > 7) pwSaveShared(l.substring(7, b).c_str(), l.substring(b + 1).c_str());
            Serial.printf("#SATPW %d\n", b > 7 ? 1 : 0);
        } else if (l.startsWith("#SATPWDEL ")) {        // 20.11: #SATPWDEL ssid - usuniecie wpisu (po tescie)
            const String ss = l.substring(10);
            Preferences p;
            int del = 0;
            if (p.begin("wifibt", false)) {
                for (int i = 0; i < 8; i++)
                    if (p.getString(("s" + String(i)).c_str(), "") == ss) {
                        p.remove(("s" + String(i)).c_str());
                        p.remove(("p" + String(i)).c_str());
                        del++;
                    }
                p.end();
            }
            Serial.printf("#SATPWDEL %d\n", del);
        } else if (l == "#SATAUTO0") {                  // 20.11: zezwolenie na ponowna probe automatu (test)
            autoTryMs = 0;
            Serial.print("#SATAUTO0\n");
        } else if (l.startsWith("#SATSEL ")) {          // #SATSEL norad - szczegoly satelity
            const int ix = findNorad(l.substring(8).toInt());
            if (ix >= 0 && active) {
                selIdx = ix;
                scr = S_DETAIL;
                uiDirty = true;
            }
            Serial.printf("#SATSEL %d\n", ix);
        }
        #endif
    }

}

#endif
