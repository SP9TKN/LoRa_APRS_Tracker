// 14.11 (uzytkownik): czytelne komentarze z ramek APRS - pogoda (np. SP9TKN-1), kurs/predkosc, wysokosc, PHG, zasieg,
// bez telemetrii base91, rozszerzenia DAO i kodow radiotelefonow Mic-E (zamiast nich nazwa radia). Opis w aprs_comment.h.
// Format pogody APRS (APRS 1.01, rozdz. 12): ddd/sss wiatr (mph), gNNN porywy (mph), tNNN temperatura (F), rNNN / pNNN /
// PNNN opad 1 h / 24 h / od polnocy (setne cala), hNN wilgotnosc (00 = 100 %), bNNNNN cisnienie (dziesiate hPa),
// LNNN / lNNN naslonecznienie (W/m2, l = +1000), cNNN sNNN = wiatr w ramce bez pozycji; kropki/spacje = brak wartosci.
#include "aprs_comment.h"
#include <math.h>

namespace APRS_COMMENT {

    static const char* const DIR8[8] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"};

    static String dir8(int deg) {
        deg %= 360;
        if (deg < 0) deg += 360;
        return DIR8[((deg * 2 + 45) / 90) % 8];     // (deg + 22,5) / 45
    }

    // pole liczbowe o stalej szerokosci: cyfry (temperatura moze miec '-'), same kropki/spacje = brak wartosci
    static bool field(const String& s, int pos, int len, bool minus, long& v, bool& missing) {
        if (pos < 0 || pos + len > (int)s.length()) return false;
        int digits = 0;
        for (int i = 0; i < len; i++) {
            char c = s[pos + i];
            if (c >= '0' && c <= '9') digits++;
            else if (c == '.' || c == ' ') continue;
            else if (!(c == '-' && i == 0 && minus)) return false;
        }
        missing = digits == 0;
        if (!missing) {
            String t = s.substring(pos, pos + len);
            t.replace(".", "");
            t.trim();
            v = t.toInt();
        }
        return true;
    }

    static bool allDigits(const String& s, int pos, int len) {
        if (pos < 0 || pos + len > (int)s.length()) return false;
        for (int i = 0; i < len; i++) {
            if (s[pos + i] < '0' || s[pos + i] > '9') return false;
        }
        return true;
    }

    bool parseWeather(const String& c, const String& symbol, int course, int speedKmh, Weather& w) {
        w = Weather();
        int i = 0, fields = 0;
        bool wind = false;
        long v = 0;
        bool miss = false;
        if (c.length() >= 7 && c[3] == '/') {                       // "ddd/sss": wiatr (kierunek / predkosc w mph)
            long d = 0, s = 0;
            bool md = true, ms = true;
            if (field(c, 0, 3, false, d, md) && field(c, 4, 3, false, s, ms)) {
                if (!md) w.windDir = (int)(d % 360);
                if (!ms) w.windKmh = s * 1.609344f;
                wind = true;
                i = 7;
            }
        }
        char prev = 0;
        while (i < (int)c.length()) {
            char k = c[i];
            int len = 0;
            switch (k) {
                case 'c': case 's': case 'g': case 't': case 'r': case 'p': case 'P': case 'L': case 'l': case '#':
                    len = 3;
                    break;
                case 'h':
                    len = 2;
                    break;
                case 'b':
                    len = 5;
                    break;
                default:
                    break;
            }
            if (!len || !field(c, i + 1, len, k == 't', v, miss)) break;
            if (!miss) {
                switch (k) {
                    case 'c': w.windDir = (int)(v % 360); wind = true; break;
                    case 's':
                        if (prev == 'c') {                          // ramka bez pozycji: c220s004 = wiatr
                            w.windKmh = v * 1.609344f;
                            wind = true;
                        }
                        break;                                      // inaczej snieg - pomijamy
                    case 'g': w.gustKmh   = v * 1.609344f; break;
                    case 't': w.tempC     = (v - 32) * 5.0f / 9.0f; break;
                    case 'r': w.rain1hMm  = v * 0.254f; break;
                    case 'p': w.rain24hMm = v * 0.254f; break;
                    case 'P': w.rainMidMm = v * 0.254f; break;
                    case 'h': w.hum       = v == 0 ? 100 : (int)v; break;
                    case 'b': w.hPa       = v / 10.0f; break;
                    case 'L': w.lum       = (int)v; break;
                    case 'l': w.lum       = (int)v + 1000; break;
                    default: break;                                 // '#': surowy licznik deszczu
                }
            }
            prev = k;
            fields++;
            i += 1 + len;
        }
        bool wxSymbol = symbol == "_";
        w.ok = wxSymbol ? (fields > 0 || wind) : (fields >= 3 || (wind && fields >= 2));
        if (!w.ok) return false;
        if (!wind && wxSymbol && (course > 0 || speedKmh > 0)) {   // pozycja skompresowana: wiatr w kursie / predkosci
            w.windDir = course % 360;
            w.windKmh = speedKmh;
        }
        // zaraz po danych kod programu + jednostki ("eMB2", "xDvs", "wRSW"): pomijamy; dalej komentarz stacji
        String r = c.substring(i);
        int sp = r.indexOf(' ');
        String first = sp < 0 ? r : r.substring(0, sp);
        if (first.length() >= 3 && first.length() <= 4 && islower(first[0]) && isupper(first[1])) {
            r = sp < 0 ? String("") : r.substring(sp + 1);
        }
        r.trim();
        w.rest = r;
        return true;
    }

    String windText(const Weather& w) {
        String s;
        if (w.windKmh >= 0) {
            int kmh = (int)lroundf(w.windKmh);
            if (kmh == 0) s = "cisza";
            else s = (w.windDir >= 0 ? dir8(w.windDir) + " " : String("")) + String(kmh) + "km/h";
        }
        if (w.gustKmh >= 0) {
            int g = (int)lroundf(w.gustKmh);
            if (g > 0 && (w.windKmh < 0 || g > (int)lroundf(w.windKmh))) {
                if (s.length()) s += " ";
                s += "por." + String(g);
            }
        }
        return s;
    }

    String weatherShort(const Weather& w) {
        String s;
        auto add = [&s](const String& t) {
            if (!t.length()) return;
            if (s.length()) s += ' ';
            s += t;
        };
        if (w.tempC > -900) {
            float t = roundf(w.tempC * 10.0f) / 10.0f;
            if (fabsf(t) < 0.05f) t = 0.0f;                         // bez "-0.0"
            add(String(t, 1) + "C");
        }
        if (w.hum >= 0) add(String(w.hum) + "%");
        if (w.hPa > 0) add(String((int)lroundf(w.hPa)) + "hPa");
        add(windText(w));
        if (w.rain1hMm > 0.05f) add("opad " + String(w.rain1hMm, 1) + "mm/h");
        else if (w.rain24hMm > 0.05f) add("opad " + String(w.rain24hMm, 1) + "mm/24h");
        else if (w.rainMidMm > 0.05f) add("opad " + String(w.rainMidMm, 1) + "mm");
        if (w.lum >= 0) add(String(w.lum) + "W/m2");
        return s;
    }

    static String micE(String c, String& radio) {   // Mic-E: blok wysokosci i kod radiotelefonu (poczatek / koniec)
        char first = c.length() ? c[0] : 0;
        bool kenH = first == '>', kenM = first == ']';
        if (kenH || kenM || first == '`' || first == '\'') c = c.substring(1);
        if (c.length() >= 4 && c[3] == '}') c = c.substring(4);     // wysokosc "xxx}" (dekoder ramki juz ja ma)
        int n = c.length();
        if (kenH || kenM) {
            char last = n ? c[n - 1] : 0;
            if (kenH) radio = last == '=' ? "TH-D72" : last == '^' ? "TH-D74" : last == '&' ? "TH-D75" : "TH-D7";
            else      radio = last == '=' ? "TM-D710" : "TM-D700";
            if (last == '=' || last == '^' || last == '&') c.remove(n - 1);
        } else if (n >= 2) {
            static const char* const CODES[][2] = {
                {"_ ", "VX-8"},  {"_\"", "FTM-350"}, {"_#", "VX-8G"},   {"_$", "FT1D"},    {"_%", "FTM-400"},
                {"_)", "FTM-100"}, {"_(", "FT2D"},  {"_0", "FT3D"},    {"_1", "FTM-300"}, {"_2", "FTM-200"},
                {"_3", "FT5D"},  {"_4", "FTM-500"}, {"|3", "TinyTrak3"}, {"|4", "TinyTrak4"},
                {"(5", "D578UV"}, {"(8", "D878UV"}
            };
            String suf = c.substring(n - 2);
            for (auto& e : CODES) {
                if (suf == e[0]) {
                    radio = e[1];
                    c.remove(n - 2);
                    break;
                }
            }
        }
        c.trim();
        return c;
    }

    bool positionlessWeather(const String& raw, String& wxData) {
        int k = raw.indexOf(":_");
        if (k < 0 || !allDigits(raw, k + 2, 8)) return false;
        wxData = raw.substring(k + 10);
        return wxData.length() > 0;
    }

    String readable(const String& comment, const String& symbol, int type, int course, int speedKmh, bool motion) {
        Weather w;
        if (parseWeather(comment, symbol, course, speedKmh, w)) {
            String s = weatherShort(w);
            if (w.rest.length()) s += (s.length() ? " " : "") + w.rest;
            return s;
        }
        String c = comment, radio, front;
        if (type == 4) c = micE(c, radio);
        // "ccc/sss" na poczatku (pozycja nieskompresowana): kurs / predkosc w wezlach; 000/000 = stoi (pomijamy)
        if (c.length() >= 7 && c[3] == '/' && allDigits(c, 0, 3) && allDigits(c, 4, 3)) {
            int crs = c.substring(0, 3).toInt(), kn = c.substring(4, 7).toInt();
            c = c.substring(7);
            if (kn > 0 && motion) front = "jedzie " + dir8(crs) + " " + String((int)lround(kn * 1.852)) + "km/h";
        }
        String out;
        int i = 0, n = c.length();
        while (i < n) {
            char ch = c[i];
            if (ch == '/' && i + 9 <= n && c[i + 1] == 'A' && c[i + 2] == '=' &&
                (allDigits(c, i + 3, 6) || (c[i + 3] == '-' && allDigits(c, i + 4, 5)))) {     // wysokosc w stopach
                long ft = c.substring(i + 3, i + 9).toInt();
                out += motion ? " wys." + String((long)lround(ft * 0.3048)) + "m " : String(" ");
                i += 9;
            } else if (c.startsWith("PHG", i) && allDigits(c, i + 3, 4)) {        // moc, antena, zysk, kierunek
                int p = c[i + 3] - '0', h = c[i + 4] - '0', g = c[i + 5] - '0', d = c[i + 6] - '0';
                out += " " + String(p * p) + "W ant." + String((int)lround(10.0 * (1 << h) * 0.3048)) + "m " + String(g) + "dB";
                if (d > 0 && d <= 8) out += " kier." + String(d * 45);
                out += " ";
                i += 7;
            } else if (c.startsWith("RNG", i) && allDigits(c, i + 3, 4)) {        // zasieg w milach
                out += " zasieg " + String((int)lround(c.substring(i + 3, i + 7).toInt() * 1.609344)) + "km ";
                i += 7;
            } else if (ch == '|') {                 // telemetria base91 "|ss1122|" (4-14 znakow): nieczytelna, pomijamy
                int e = c.indexOf('|', i + 1);
                int len = e - i - 1;
                if (e > i && len >= 4 && len <= 14 && (len % 2) == 0) {
                    i = e + 1;
                } else {
                    out += ch;
                    i++;
                }
            } else if (ch == '!' && i + 4 < n && (c[i + 1] == 'w' || c[i + 1] == 'W') && c[i + 4] == '!') {
                i += 5;                             // DAO "!wXY!" (dokladniejsza pozycja) - pomijamy
            } else {
                out += ch;
                i++;
            }
        }
        String t;                                   // pojedyncze spacje
        bool space = true;
        for (unsigned int k = 0; k < out.length(); k++) {
            char ch = out[k];
            if (ch == ' ') {
                if (!space) t += ' ';
                space = true;
            } else {
                t += ch;
                space = false;
            }
        }
        t.trim();
        String s = front;
        if (t.length()) s += (s.length() ? " " : "") + t;
        if (radio.length()) s += (s.length() ? " (" : "(") + radio + ")";
        return s;
    }

}
