/* INFORMACJE GPS (14.11, uzytkownik) - opis w include/gpsinfo_utils.h.
 *
 * Satelity: zdania GSV (numer, wysokosc nad horyzontem, azymut, sila sygnalu) i GSA (satelity uzyte do pozycji)
 * czytane z tego samego strumienia co TinyGPS (on zna tylko GGA/RMC). Niebo jak w IC-7100: okregi 0/30/60 st.,
 * N u gory; kolko pelne = satelita w pozycji, puste = tylko widoczny; kolor = sila sygnalu. Oznaczenia systemow
 * jak w RINEX: G GPS, R GLONASS, E Galileo, C BeiDou, J QZSS, S SBAS.
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 */

#include "board_pinout.h"
#include "gpsinfo_utils.h"
#include "utils.h"                  // 15.11: czas UTC / PL

#ifdef HAS_GPSINFO

#include <TinyGPS++.h>
#include <TimeLib.h>
#include <logger.h>
#include <math.h>
#include "tft_canvas_utils.h"
#include "info_screen.h"           // 14.11: strona INFO (klawisz I)
#include "gpscfg_utils.h"           // 14.11: stan bazy satelitow

extern TinyGPSPlus          gps;
extern logging::Logger      logger;
extern int                  menuDisplay;
extern uint32_t             menuTime;
extern uint32_t             refreshDisplayTime;

namespace GPSINFO_Utils {

    struct Sat {
        char     sys;           // G R E C J S
        uint8_t  prn;
        int8_t   el;            // stopnie nad horyzontem (-1 = nieznane)
        int16_t  az;            // azymut (-1 = nieznany)
        int8_t   snr;           // dB-Hz (-1 = brak sygnalu)
        uint32_t seenMs;        // ostatnie GSV
        uint32_t usedMs;        // ostatnie GSA z tym satelita (0 = nie)
    };

    const int       SAT_MAX     = 64;
    Sat             sats[SAT_MAX];
    int             satN        = 0;
    char            line[96];
    uint8_t         lineLen     = 0;
    bool            inLine      = false;
    uint8_t         fixType     = 0;            // z GSA: 1 brak, 2 = 2D, 3 = 3D (0 = jeszcze nie bylo)
    uint32_t        fixTypeMs   = 0;
    bool            active      = false;
    bool            infoOn      = false;            // 14.11: strona INFO (I)
    bool            dirty       = false;
    uint32_t        drawMs      = 0;

    // ------------------------------------------------------------------ NMEA: GSV / GSA

    char talkerSys(char a, char b) {
        if (a == 'G' && b == 'P') return 'G';
        if (a == 'G' && b == 'L') return 'R';
        if (a == 'G' && b == 'A') return 'E';
        if ((a == 'G' && b == 'B') || (a == 'B' && b == 'D')) return 'C';
        if ((a == 'G' && b == 'Q') || (a == 'Q' && b == 'Z')) return 'J';
        if (a == 'G' && b == 'I') return 'I';
        return '?';                             // GN bez numeru systemu
    }

    char idSys(int id) {                        // NMEA 4.10+: numer systemu na koncu GSA / GSV
        switch (id) {
            case 1: return 'G';
            case 2: return 'R';
            case 3: return 'E';
            case 4: return 'C';
            case 5: return 'J';
            case 6: return 'I';
            default: return '?';
        }
    }

    Sat* findSat(char sys, int prn, bool create) {
        for (int i = 0; i < satN; i++) {
            if (sats[i].prn == prn && sats[i].sys == sys) return &sats[i];
        }
        if (!create) return nullptr;
        uint32_t now = millis();
        for (int i = 0; i < satN; ) {           // miejsce: najpierw satelity niewidziane od 8 s
            if (now - sats[i].seenMs > 8000) sats[i] = sats[--satN];
            else i++;
        }
        if (satN >= SAT_MAX) return nullptr;
        Sat& s = sats[satN++];
        s.sys    = sys;
        s.prn    = (uint8_t)prn;
        s.usedMs = 0;
        return &s;
    }

    void parseGsv(char** f, int n, char sys) {
        // $xxGSV,ile_zdan,nr,widoczne,[nr,wys,azymut,sygnal]x1..4[,sygnal_id]
        int blocks = (n - 4) / 4;
        for (int b = 0; b < blocks; b++) {
            char** q = f + 4 + b * 4;
            if (!*q[0]) continue;
            int prn = atoi(q[0]);
            if (prn <= 0 || prn > 255) continue;
            char s = (sys == 'G' && prn >= 33 && prn <= 64) ? 'S' : sys;      // SBAS (EGNOS) w GPGSV
            Sat* p = findSat(s, prn, true);
            if (!p) continue;
            p->el     = *q[1] ? (int8_t)constrain(atoi(q[1]), -1, 90) : -1;
            p->az     = *q[2] ? (int16_t)(atoi(q[2]) % 360) : -1;
            p->snr    = *q[3] ? (int8_t)constrain(atoi(q[3]), 0, 99) : -1;
            p->seenMs = millis();
        }
    }

    void parseGsa(char** f, int n, char sys) {
        // $xxGSA,tryb,fix,nr x12,PDOP,HDOP,VDOP[,system_id]
        if (n < 18) return;
        fixType   = (uint8_t)atoi(f[2]);
        fixTypeMs = millis();
        if (n >= 19 && *f[18]) sys = idSys(atoi(f[18]));
        for (int k = 3; k <= 14; k++) {
            if (!*f[k]) continue;
            int prn = atoi(f[k]);
            for (int i = 0; i < satN; i++) {
                Sat& s = sats[i];
                bool sysOk = sys == '?' || s.sys == sys || (sys == 'G' && s.sys == 'S');
                if (s.prn == prn && sysOk) s.usedMs = millis();
            }
        }
    }

    void sentence(char* s) {
        char* star = strchr(s, '*');
        if (!star || strlen(s) < 7) return;
        uint8_t cs = 0;
        for (char* p = s + 1; p < star; p++) cs ^= (uint8_t)*p;
        if ((uint8_t)strtol(star + 1, nullptr, 16) != cs) return;
        *star = 0;
        bool gsv = strncmp(s + 3, "GSV", 3) == 0, gsa = strncmp(s + 3, "GSA", 3) == 0;
        if (!gsv && !gsa) return;
        char sys = talkerSys(s[1], s[2]);
        char* f[24];
        int n = 0;
        f[n++] = s;
        for (char* p = s; *p && n < 24; p++) {
            if (*p == ',') {
                *p = 0;
                f[n++] = p + 1;
            }
        }
        if (gsv) parseGsv(f, n, sys);
        else parseGsa(f, n, sys);
        if (active) dirty = true;
    }

    void feed(char c) {
        if (c == '$') {
            inLine  = true;
            lineLen = 0;
        }
        if (!inLine) return;
        if (c == '\r' || c == '\n') {
            if (lineLen) {
                line[lineLen] = 0;
                sentence(line);
            }
            inLine  = false;
            lineLen = 0;
            return;
        }
        if (lineLen < sizeof(line) - 1) line[lineLen++] = c;
        else inLine = false;                    // za dlugie: nie NMEA
    }

    // ------------------------------------------------------------------ ekran

    Adafruit_GFX& g() { return TFTCANVAS_Utils::gfx(); }

    const int       CX = 96, CY = 122, R = 92;      // niebo
    const int       X0 = 198;                       // prawa kolumna
    const uint16_t  C_BAR = 0x0410, C_RING = 0x8410, C_GRID = 0x4208, C_DIM = 0x8C51, C_WARN = 0xFD20;

    void small(int x, int y, const String& t, uint16_t col) {      // 6x8, y = gora
        TFTCANVAS_Utils::fontSmall();
        g().setTextColor(col);
        g().setCursor(x, y);
        g().print(t);
    }

    int big(int x, int baseline, const String& t, uint16_t col) {   // FreeMonoBold 9 pt (11 px na znak)
        TFTCANVAS_Utils::fontNormal();
        g().setTextColor(col);
        g().setCursor(x, baseline);
        g().print(t);
        return g().getCursorX();
    }

    void dms(int x, int baseline, double v, bool lat, uint16_t col) {  // 50°17'41"N jak w IC-7100
        char h = lat ? (v >= 0 ? 'N' : 'S') : (v >= 0 ? 'E' : 'W');
        long t = lround(fabs(v) * 3600.0);
        int d = t / 3600, m = (t % 3600) / 60, s = t % 60;
        int cx = big(x, baseline, String(d), col);
        g().drawCircle(cx + 3, baseline - 11, 2, col);      // stopien (czcionka GFX go nie ma)
        char b[12];
        snprintf(b, sizeof(b), "%02d'%02d\"%c", m, s, h);
        big(cx + 7, baseline, b, col);
    }

    String locator(double lat, double lon) {    // lokator QTH (Maidenhead), 6 znakow
        double lo = lon + 180.0, la = lat + 90.0;
        char s[7];
        s[0] = 'A' + (int)(lo / 20.0);
        s[1] = 'A' + (int)(la / 10.0);
        s[2] = '0' + (int)(fmod(lo, 20.0) / 2.0);
        s[3] = '0' + (int)fmod(la, 10.0);
        s[4] = 'a' + (int)(fmod(lo, 2.0) * 12.0);
        s[5] = 'a' + (int)(fmod(la, 1.0) * 24.0);
        s[6] = 0;
        return String(s);
    }

    uint16_t snrColor(int snr) {
        if (snr < 0) return C_DIM;              // widoczny, bez sygnalu
        if (snr >= 40) return 0x07E0;           // zielony
        if (snr >= 30) return 0xAFE5;           // zolto-zielony
        if (snr >= 20) return 0xFFE0;           // zolty
        return C_WARN;                          // pomaranczowy
    }

    void draw() {
        uint32_t now = millis();
        for (int i = 0; i < satN; ) {           // satelity niewidziane od 8 s znikaja
            if (now - sats[i].seenMs > 8000) sats[i] = sats[--satN];
            else i++;
        }
        TFTCANVAS_Utils::clear();
        // naglowek
        g().fillRect(0, 0, 320, 18, C_BAR);
        big(4, 14, "INFORMACJE GPS", 0xFFFF);
        if (gps.time.isValid() && gps.date.isValid() && gps.date.year() >= 2026) {     // czas dopiero z data z GPS
            char t[16];
            const time_t lt = Utils::toLocal(::now());        // zegar ustawiany z GPS (UTC)
            snprintf(t, sizeof(t), "%02d:%02d:%02d %s", hour(lt), minute(lt), second(lt), Utils::tzName());
            small(320 - 6 * (int)strlen(t) - 4, 6, t, 0xFFFF);
        }
        // niebo: okregi 0 / 30 / 60 st., krzyz, strony swiata
        g().drawCircle(CX, CY, R, C_RING);
        g().drawCircle(CX, CY, R * 2 / 3, C_GRID);
        g().drawCircle(CX, CY, R / 3, C_GRID);
        g().drawFastVLine(CX, CY - R, 2 * R + 1, C_GRID);
        g().drawFastHLine(CX - R, CY, 2 * R + 1, C_GRID);
        g().fillRect(CX - 4, CY - R - 4, 9, 9, 0x0000);
        small(CX - 2, CY - R - 3, "N", 0xFFFF);
        g().fillRect(CX + R - 4, CY - 4, 9, 9, 0x0000);
        small(CX + R - 2, CY - 3, "E", C_DIM);
        g().fillRect(CX - 4, CY + R - 4, 9, 9, 0x0000);
        small(CX - 2, CY + R - 3, "S", C_DIM);
        g().fillRect(CX - R - 4, CY - 4, 9, 9, 0x0000);
        small(CX - R - 2, CY - 3, "W", C_DIM);
        // satelity: kolka (nieuzywane pod spodem), potem napisy rozlozone tak, zeby sie nie nakladaly
        struct Pt { int16_t x, y; uint8_t i; bool u; };
        static Pt pt[SAT_MAX];
        static int16_t box[SAT_MAX * 2][4];         // zajete prostokaty: kolka i napisy
        int ptN = 0, boxN = 0, inView = 0, used = 0;
        for (int i = 0; i < satN; i++) {
            const Sat& s = sats[i];
            bool u = s.usedMs && now - s.usedMs < 3000;
            inView++;
            if (u) used++;
            if (s.el < 0 || s.az < 0) continue;
            float r = R * (90 - s.el) / 90.0f, a = s.az * DEG_TO_RAD;
            pt[ptN] = {(int16_t)(CX + (int)lroundf(r * sinf(a))), (int16_t)(CY - (int)lroundf(r * cosf(a))), (uint8_t)i, u};
            int16_t* bx = box[boxN++];
            bx[0] = pt[ptN].x - 4; bx[1] = pt[ptN].y - 4; bx[2] = pt[ptN].x + 4; bx[3] = pt[ptN].y + 4;
            ptN++;
        }
        for (int pass = 0; pass < 2; pass++) {
            for (int k = 0; k < ptN; k++) {
                if (pt[k].u != (pass == 1)) continue;
                uint16_t col = snrColor(sats[pt[k].i].snr);
                if (pt[k].u) g().fillCircle(pt[k].x, pt[k].y, 4, col);
                else g().drawCircle(pt[k].x, pt[k].y, 4, col);
            }
        }
        for (int pass = 0; pass < 2; pass++) {      // napisy: najpierw satelity uzyte w pozycji (pierwszenstwo miejsca)
            for (int k = 0; k < ptN; k++) {
                if (pt[k].u != (pass == 0)) continue;
                const Sat& s = sats[pt[k].i];
                int x = pt[k].x, y = pt[k].y;
                const int cand[4][2] = {{x + 6, y - 3}, {x - 24, y - 3}, {x - 8, y + 6}, {x - 8, y - 13}};
                int lx = cand[0][0], ly = cand[0][1];
                for (int c = 0; c < 4; c++) {
                    int x0 = cand[c][0], y0 = cand[c][1], x1 = x0 + 18, y1 = y0 + 8;
                    if (x0 < 0 || x1 > 194 || y0 < 19 || y1 > 225) continue;
                    bool freeHere = true;
                    for (int b = 0; b < boxN && freeHere; b++) {
                        int16_t* q = box[b];
                        if (x0 < q[2] && x1 > q[0] && y0 < q[3] && y1 > q[1]) freeHere = false;
                    }
                    if (freeHere) {
                        lx = x0;
                        ly = y0;
                        break;
                    }
                }
                if (boxN < SAT_MAX * 2) {
                    int16_t* bx = box[boxN++];
                    bx[0] = lx; bx[1] = ly; bx[2] = lx + 18; bx[3] = ly + 8;
                }
                char lab[5];
                snprintf(lab, sizeof(lab), "%c%02d", s.sys, s.prn % 100);
                small(lx, ly, lab, pt[k].u ? 0xFFFF : snrColor(s.snr));
            }
        }
        if (!inView) small(CX - 51, CY + 12, "szukam satelitow", C_DIM);
        // prawa kolumna
        int gga = gps.satellites.isValid() ? (int)gps.satellites.value() : 0;
        if (!used) used = gga;                  // bez GSA: liczba z GGA
        big(X0, 40, "SAT " + String(used) + "/" + String(inView), 0xFFFF);
        bool fixNow = gps.location.isValid() && gps.location.age() < 3000;
        String fx;
        if (fixNow) {
            fx = (fixType == 2 && now - fixTypeMs < 5000) ? "fix 2D" : "fix 3D";
            if (gps.hdop.isValid()) fx += "  HDOP " + String(gps.hdop.hdop(), 1);
            small(X0, 48, fx, 0x07E0);
        } else {
            small(X0, 48, gps.location.isValid() ? "brak fixa (ostatnia)" : "brak fixa", C_WARN);
        }
        uint16_t pc = fixNow ? 0xFFFF : C_DIM;
        if (gps.altitude.isValid()) big(X0, 78, String((long)lround(gps.altitude.meters())) + " m", pc);
        else big(X0, 78, "--- m", C_DIM);
        if (gps.location.isValid()) {
            double la = gps.location.lat(), lo = gps.location.lng();
            dms(X0, 104, la, true, pc);
            dms(X0, 126, lo, false, pc);
            small(X0, 134, String(la, 5) + " " + String(lo, 5), C_DIM);
            small(X0, 152, "QTH", C_DIM);
            big(X0 + 22, 164, locator(la, lo), pc);
        } else {
            big(X0, 104, "--", C_DIM);
            big(X0, 126, "--", C_DIM);
        }
        // 14.11 (uzytkownik): predkosc i kurs
        if (fixNow && gps.speed.isValid()) {
            big(X0, 192, String((long)lround(gps.speed.kmph())) + " km/h", 0xFFFF);
            if (gps.course.isValid() && gps.speed.kmph() > 2.0) {
                int c = (int)lround(gps.course.deg()) % 360;
                const char* const D8[8] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"};
                const String ks = "kurs " + String(c) + " " + D8[((c * 2 + 45) / 90) % 8];
                small(X0, 200, ks, C_DIM);
                // 15.11 (uzytkownik): strzalka kursu obok stopni (gora = polnoc)
                const float a = c * DEG_TO_RAD, s = sinf(a), co = cosf(a);
                const int cx = X0 + 6 * ks.length() + 9, cy = 203;
                const int tx = cx + (int)lroundf(6 * s), ty = cy - (int)lroundf(6 * co);
                const int bx = cx - (int)lroundf(6 * s), by = cy + (int)lroundf(6 * co);
                const int hx = cx + (int)lroundf(1 * s), hy = cy - (int)lroundf(1 * co);
                const int px = (int)lroundf(4 * co), py = (int)lroundf(4 * s);
                g().fillTriangle(tx, ty, hx + px, hy + py, hx - px, hy - py, 0x07FF);
                g().drawLine(bx, by, hx, hy, 0x07FF);
            } else {
                small(X0, 200, "stoje", C_DIM);
            }
        } else {
            big(X0, 192, "--- km/h", C_DIM);
        }
        #ifdef HAS_UBLOX_CFG
            small(X0, 212, ("baza: " + GPSCFG_Utils::dbState()).substring(0, 20), C_DIM);   // 14.11: szybki start
        #endif
        // pasek dolny
        g().fillRect(0, 226, 320, 14, 0x2104);
        small(3, 229, "Q/kulka w lewo wstecz  I info  pelne = w pozycji", 0xBDF7);
        TFTCANVAS_Utils::push();
        dirty  = false;
        drawMs = now;
    }

    // ------------------------------------------------------------------ wejscie / klawisze

    bool isActive() { return active; }

    int backMenu = 65;

    int satsUsed() {                            // 16.11 (uzytkownik): prawdziwa liczba satelitow (GGA ucina do 12)
        const uint32_t now = millis();
        int used = 0;
        for (int i = 0; i < satN; i++)
            if (sats[i].usedMs && now - sats[i].usedMs < 3000) used++;
        if (!used && gps.satellites.isValid()) used = (int)gps.satellites.value();
        return used;
    }

    void enter(int back) {
        if (active) return;
        backMenu = back;
        infoOn = false;
        active = true;
        dirty  = true;
        TFTCANVAS_Utils::invalidate();
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "GPS", "informacje GPS (satelitow %d)", satN);
    }

    void exit() {
        if (!active) return;
        active = false;
        TFTCANVAS_Utils::invalidate();
        menuDisplay        = backMenu;          // Dodatki na "Informacje GPS" albo ekran glowny (skrot G)
        menuTime           = millis();
        refreshDisplayTime = 0;
    }

    void processKey(char key) {
        uint8_t k = (uint8_t)key;
        if (infoOn) {                           // INFO: dowolny klawisz zamyka
            infoOn = false;
            dirty  = true;
            return;
        }
        if (k == 'i' || k == 'I') {
            infoOn = true;
            INFO_Screen::show(INFO_Screen::INFO_GPS);
            return;
        }
        if (k == 'q' || k == 'Q' || k == 27 || k == 8 || k == 180 || k == 'a' || k == 'A') exit();
    }

    void joystick(char key) { processKey(key); }    // kulka / przeciagniecie: w lewo = wstecz

    void loop() {
        if (!active || infoOn) return;
        if (dirty ? millis() - drawMs > 300 : millis() - drawMs > 1000) draw();   // co 1 s (GSV czesciej: max 3x/s)
    }

}

#endif
