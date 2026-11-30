/* MESH: odbiornik sieci Meshtastic i MeshCore na SX1262 - automatyczne rozpoznawanie presetow, wezly, wiadomosci,
 * pakiety, mapa - SP9TKN 2026
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 *
 * 20.11 (uzytkownik: "dekoder meshtastic i meshcore razem, lista i mapa ma byc", potem "automatycznie rozpoznawal
 * preset", "dekodowal ladnie caly ruch, wlacznie z wiadomosciami", "stacje tez na mapie"). Tylko odbior.
 *
 * AUTO (F): kandydaci = wszystkie presety Meshtastic regionu (LongFast ... LongSlow, czestotliwosc z nazwy presetu)
 * i MeshCore (869,618 / 62,5 kHz SF8 = Polska, SF6 = MeshCore Poludnie: slaskie/opolskie, SF7 nowsze, stary
 * szeroki 869,525 SF11). Preset jest "aktywny" dopiero po DOBREJ ramce (CRC) - 15 min od ostatniej. Najbardziej
 * ruchliwy aktywny = odbior ciagly (ShortFast ma preambule tylko 8 ms - nie da sie go sluchac "na zmiane"),
 * pozostale aktywne = krotkie CAD co ~3/4 dlugosci ich preambuly, poszukiwanie = CAD kolejnych kandydatow
 * (co 0,8 s, po 5 min bez zmian co 3 s). Trafienie CAD -> radio samo przechodzi w odbior (CAD_GOTO_RX, bez
 * opoznienia petli i ponownego rozruchu TCXO), okno na preambule ~6 symboli; brak preambuly przy poszukiwaniu =
 * "wsluchanie" 2,5 s (szybkie presety: CAD trafia zwykle w tresc ramki), bez ramki = przerwa 30 s ... 5 min.
 * Pomiary 20.11 (dwa T-Decki obok siebie): CAD jednej sieci "wykrywa" silny sygnal drugiej (pasma EU sie nakladaja),
 * sprawdzenie preambuly w odbiorze jest wybiorcze (MC: 0 pomylek na ~100 prob). Preambula po CAD: MT SF11 25-61 ms,
 * MC SF8 12-34 ms. Przeglad na dachu uzytkownika: Slask = Meshtastic ShortFast (-70 dBm na antenie 433).
 * MESHTASTIC: naglowek 16 B (do, od, id - LE; flagi: hop_limit 0-2, want_ack 3, via_mqtt 4, hop_start 5-7; hash
 * kanalu; next_hop; relay = ostatni bajt id przekaznika), AES-128-CTR (IV: id LE 8 B, od LE 4 B, zera), klucz
 * domyslny "1PG7OiApB1nwvP+rz05pAQ==", hash = xor(nazwa) ^ xor(klucz). Nieznany hash: proba klucza domyslnego
 * (kanal z wlasna nazwa) z kontrola protobufa. Hash 0 = wiadomosc prywatna PKI (nie do odczytania).
 * MESHCORE: bajt naglowka (trasa 0-1, typ 2-5, wersja 6-7), [kody transportu 4 B], dlugosc sciezki (licznik 0-5,
 * rozmiar hasha 6-7) + hashe przekaznikow (TRACE: SNR*4), dane. Kanaly grupowe: AES-128-ECB, MAC 2 B =
 * HMAC-SHA256(sekret 32 B) z szyfrogramu, hash kanalu = SHA256(klucz 16 B)[0]; Public = izOH6cXN6mrJ5e26oRXNcg==,
 * kanaly #nazwa = SHA256("#nazwa") (warianty sprawdza MAC); domyslnie #polska #test #bot (meshcorepolska.org).
 */

#include "fs_check.h"                     // 23.11: zapis pliku z kontrola rozmiaru (SPIFFS ucina koncowke)
#include "save_core.h"              // 22.11: rdzen zapisu w tle
#include "mesh_utils.h"

#ifdef HAS_MESH

#include <RadioLib.h>
#include <logger.h>
#include <Preferences.h>
#include <SPIFFS.h>
#include <TinyGPS++.h>
#include <TimeLib.h>
#include <esp_heap_caps.h>
#include <esp_system.h>
#include <stddef.h>
#include <mbedtls/aes.h>
#include <mbedtls/md.h>
#include "tft_canvas_utils.h"
#include "lora_utils.h"
#include "map_utils.h"
#include "info_screen.h"
#include "notification_utils.h"
#include "utils.h"

#ifndef RADIO_TCXO_VOLTAGE
    #define RADIO_TCXO_VOLTAGE  1.8     // jak lora_utils.cpp (T-Deck Plus: 1,8 V)
#endif

extern SX1262           radio;
extern logging::Logger  logger;
extern int              menuDisplay;
extern bool             operationDone;
extern bool             transmitFlag;
extern TinyGPSPlus      gps;
void displayWake();                                 // display.cpp: SLPOUT + DISPON
void displayToggle(bool toggle);
uint32_t displayTimeoutMs();                        // display.cpp: czas wygaszania z ustawien trackera
extern bool             displayEcoMode;
extern bool             displayState;
extern uint32_t         displayTime;

namespace MESH_Utils {

    // ------------------------------------------------------------------ presety, kandydaci

    struct MtPreset { const char* name; const char* tag; float bw; uint8_t sf; };
    const MtPreset MT_PRE[] = {{"LongFast", "LF", 250.0f, 11}, {"MediumSlow", "MS", 250.0f, 10},
                               {"MediumFast", "MF", 250.0f, 9}, {"ShortSlow", "SS", 250.0f, 8},
                               {"ShortFast", "SF", 250.0f, 7}, {"LongMod", "LM", 125.0f, 11},
                               {"LongSlow", "LS", 125.0f, 12}};
    const int MT_PRE_N = sizeof(MT_PRE) / sizeof(MT_PRE[0]);
    const int MT_SHORTFAST = 4;
    struct Region { const char* name; float f0, f1; };
    const Region MT_REG[] = {{"EU_868", 869.4f, 869.65f}, {"EU_433", 433.0f, 434.0f}};
    const int MT_REG_N = 2;
    struct McPreset { const char* name; const char* tag; float mhz, bw; uint8_t sf; uint16_t pre; };
    const McPreset MC_PRE[] = {{"SF8 Polska", "C8", 869.618f, 62.5f, 8, 32}, {"SF6 Poludnie", "C6", 869.618f, 62.5f, 6, 32},
                               {"SF7", "C7", 869.618f, 62.5f, 7, 32}, {"szeroki SF11", "CW", 869.525f, 250.0f, 11, 16}};
    const int MC_PRE_N = sizeof(MC_PRE) / sizeof(MC_PRE[0]);
    const char* LISTEN_N[4] = {"AUTO", "Meshtastic", "MeshCore", "MT+MC"};

    const uint8_t MT_KEY[16] = {0xd4, 0xf1, 0xbb, 0x3a, 0x20, 0x29, 0x07, 0x59,
                                0xf0, 0xbc, 0xff, 0xab, 0xcf, 0x4e, 0x69, 0x01};
    const uint8_t MC_KEY[16] = {0x8b, 0x33, 0x87, 0xe9, 0xc5, 0xcd, 0xea, 0x6a,
                                0xc9, 0xe5, 0xed, 0xba, 0xa1, 0x15, 0xcd, 0x72};

    uint8_t mtPre = MT_SHORTFAST, mtReg = 0, mcPre = 0, listen = 0;   // listen: 0 AUTO, 1 MT (N), 2 MC (B), 3 MT+MC

    struct RCfg { float mhz, bw; uint8_t sf, sync; uint16_t pre; };
    struct Cand { RCfg c; uint8_t net, idx; };
    const int CAND_MAX = MT_PRE_N + MC_PRE_N;
    Cand    cand[CAND_MAX];
    int     candN = 0;
    uint8_t mtHashOf[MT_PRE_N];
    uint8_t mtKeyXor = 0;
    float   testMhz[2] = {0, 0};                    // DEV_DIAG #MESHF: czestotliwosci testowe (0 = z nastaw)

    uint32_t djb2(const char* s) {
        uint32_t h = 5381;
        while (*s) h = h * 33 + (uint8_t)*s++;
        return h;
    }

    uint8_t xorStr(const char* s) {
        uint8_t x = 0;
        while (*s) x ^= (uint8_t)*s++;
        return x;
    }

    void buildCands() {
        const Region& r = MT_REG[mtReg % MT_REG_N];
        mtKeyXor = 0;
        for (int i = 0; i < 16; i++) mtKeyXor ^= MT_KEY[i];
        candN = 0;
        for (int i = 0; i < MT_PRE_N; i++) {
            const MtPreset& p = MT_PRE[i];
            int nch = (int)floorf((r.f1 - r.f0) / (p.bw / 1000.0f) + 1e-4f);
            if (nch < 1) nch = 1;
            const uint32_t ch = djb2(p.name) % (uint32_t)nch;
            const float f = testMhz[0] > 0 ? testMhz[0] : r.f0 + p.bw / 2000.0f + ch * (p.bw / 1000.0f);
            cand[candN++] = {{f, p.bw, p.sf, 0x2B, 16}, 0, (uint8_t)i};
            mtHashOf[i] = xorStr(p.name) ^ mtKeyXor;
        }
        for (int i = 0; i < MC_PRE_N; i++) {
            const McPreset& m = MC_PRE[i];
            cand[candN++] = {{testMhz[1] > 0 ? testMhz[1] : m.mhz, m.bw, m.sf, 0x12, m.pre}, 1, (uint8_t)i};
        }
    }

    int candMt(int p) { return p % MT_PRE_N; }
    int candMc(int p) { return MT_PRE_N + p % MC_PRE_N; }

    const char* candTag(int c) {
        if (c < 0 || c >= candN) return "--";
        return cand[c].net ? MC_PRE[cand[c].idx].tag : MT_PRE[cand[c].idx].tag;
    }

    String candName(int c) {
        if (c < 0 || c >= candN) return String("?");
        return cand[c].net ? "MC " + String(MC_PRE[cand[c].idx].name) : String(MT_PRE[cand[c].idx].name);
    }

    String mhzStr(float f) {
        char b[16];
        snprintf(b, sizeof(b), "%.3f", f);
        String s(b);
        s.replace('.', ',');
        return s;
    }

    String bwStr(float bw) {
        String s = bw == (int)bw ? String((int)bw) : String(bw, 1);
        s.replace('.', ',');
        return s;
    }

    // ------------------------------------------------------------------ dane: wezly, wiadomosci, pakiety

    struct MNode {
        uint8_t  net;                               // 0 Meshtastic, 1 MeshCore
        uint8_t  type;                              // MT: rola+1 (0 = nieznana), MC: typ wezla z ADVERT
        uint8_t  hops;                              // skoki ostatniej ramki (0xFF = nieznane)
        uint8_t  hash1;                             // MC: 1. bajt klucza (hash w innych pakietach)
        uint8_t  cand;                              // preset ostatniej ramki
        uint8_t  licensed;                          // MT: krotkofalowiec (is_licensed)
        uint16_t hw;                                // MT: model sprzetu
        uint32_t id;                                // MT: numer wezla, MC: 4 pierwsze bajty klucza
        char     name[25];
        char     sname[6];
        int32_t  lat, lon;                          // [1e-7 st.]
        int32_t  alt;                               // [m] (INT32_MIN = brak)
        bool     hasPos;
        int16_t  rssi;
        int8_t   snr4;                              // SNR * 4
        int8_t   batt;                              // % (-1 = brak, 101 = zasilacz)
        uint16_t volt100;                           // napiecie * 100 [V]
        uint16_t pkts;
        int16_t  temp10;                            // temperatura * 10 (INT16_MIN = brak)
        uint16_t rh10;                              // wilgotnosc * 10 (0xFFFF = brak)
        uint16_t press10;                           // cisnienie * 10 [hPa] (0 = brak)
        uint8_t  chUtil, airUtil;                   // zajetosc kanalu / nadawanie [%] (0xFF = brak)
        uint32_t uptime;                            // [s]
        uint32_t seen;                              // czas pracy T-Decka [s] (MAP_Utils::opNow)
    };
    struct MMsg {
        uint8_t  net, cand;
        bool     toAll;
        uint32_t from, to;
        char     who[25];
        char     toName[25];
        char     chan[20];
        char     text[201];
        int16_t  rssi;
        uint32_t seen, utc;
        uint32_t pid;                               // 21.11: id pakietu MT (reakcje / odpowiedzi wskazuja wiadomosc)
    };
    // zapis sprzed 21.11 (bez pid) to dokladnie poczatek rekordu - wczytuje sie bez utraty listy
    static_assert(offsetof(MMsg, pid) == 296, "MMsg: pid musi byc za starym rekordem (296 B)");
    struct MPkt {
        uint8_t  net, cand;
        int16_t  rssi;
        int8_t   snr4;
        uint32_t from;                              // MT: numer nadawcy, MC: 4 B klucza (0 = brak)
        uint32_t seen, utc;
        char     txt[64];
        char     det[300];                          // szczegoly: wiersze rozdzielone '\n'
    };
    const int NODE_MAX = 500, MSG_MAX = 60, PKT_MAX = 80;   // 20.11 uzytkownik: "ok 500 wezlow" (PSRAM)
    // HISTORIA (20.11, uzytkownik: "pelne info wraz z historia"): zdarzenia wezlow w PSRAM (pozycje, telemetria,
    // pogoda, wiadomosci, info, pakiety); ostatnie HIST_SAVE na SPIFFS (/meshh.bin), gdy jest miejsce
    struct HEv {
        uint32_t id, seen, utc;
        uint8_t  net, type, cand;
        int8_t   snr4;
        int16_t  rssi, c;
        int32_t  a, b;
    };
    enum : uint8_t { H_PKT = 0, H_POS, H_DEV, H_ENV, H_MSG, H_INFO };
    const int HIST_MAX = 4000, HIST_SAVE = 1500;
    HEv*     hist = nullptr;
    int      histN = 0, histHead = 0;
    uint32_t nameSaveAt = 0;                        // nowa nazwa / pozycja: zapis listy po 60 s
    MNode*   nodes = nullptr;
    MMsg*    msgs  = nullptr;
    MPkt*    pkts  = nullptr;
    int16_t* order = nullptr;
    float*   skey  = nullptr;                           // klucze sortowania listy (PSRAM)
    int      nodeN = 0, msgN = 0, pktN = 0, pktHead = 0, msgUnread = 0;
    bool     dataDirty = false, dataLoaded = false;
    uint32_t saveMs = 0;
    const char* FILE_N = "/mesh.bin";
    bool     uiDirty = true;

    bool alloc() {
        if (!nodes) nodes = (MNode*)heap_caps_calloc(NODE_MAX, sizeof(MNode), MALLOC_CAP_SPIRAM);
        if (!msgs)  msgs  = (MMsg*)heap_caps_calloc(MSG_MAX, sizeof(MMsg), MALLOC_CAP_SPIRAM);
        if (!pkts)  pkts  = (MPkt*)heap_caps_calloc(PKT_MAX, sizeof(MPkt), MALLOC_CAP_SPIRAM);
        if (!order) order = (int16_t*)heap_caps_calloc(NODE_MAX, sizeof(int16_t), MALLOC_CAP_SPIRAM);
        if (!skey)  skey  = (float*)heap_caps_calloc(NODE_MAX, sizeof(float), MALLOC_CAP_SPIRAM);
        if (!hist)  hist  = (HEv*)heap_caps_calloc(HIST_MAX, sizeof(HEv), MALLOC_CAP_SPIRAM);
        return nodes && msgs && pkts && order && hist && skey;
    }

    uint32_t opNow() { return MAP_Utils::opNow(); }
    uint32_t utcNow() { return MAP_Utils::clockOk() ? (uint32_t)::now() : 0; }

    String ago(uint32_t seen) {
        const uint32_t t = opNow(), s = t > seen ? t - seen : 0;
        if (s < 60) return String(s) + "s";
        if (s < 3600) return String(s / 60) + "m";
        if (s < 86400) return String(s / 3600) + "h";
        return String(s / 86400) + "d";
    }

    String hhmm(uint32_t utc) {
        if (!utc) return String("");
        const time_t lt = Utils::toLocal((time_t)utc);
        char b[8];
        snprintf(b, sizeof(b), "%02d:%02d", hour(lt), minute(lt));
        return String(b);
    }

    String dateStr(uint32_t utc) {
        if (utc < 1600000000UL) return String("");
        const time_t lt = Utils::toLocal((time_t)utc);
        char b[20];
        snprintf(b, sizeof(b), "%02d.%02d.%04d %02d:%02d", day(lt), month(lt), year(lt), hour(lt), minute(lt));
        return String(b);
    }

    String hex32(uint32_t v) {
        char b[12];
        snprintf(b, sizeof(b), "%08lx", (unsigned long)v);
        return String(b);
    }

    String hexBytes(const uint8_t* p, int n) {
        String s;
        char b[4];
        for (int i = 0; i < n; i++) {
            snprintf(b, sizeof(b), "%02X", p[i]);
            s += b;
        }
        return s;
    }

    // 20.11 noc (uzytkownik: "popraw to tak aby bylo zajebiscie"): pelne UTF-8 zamiast '?' przy kazdym emoji.
    // Litery z ogonkami (PL, CZ/SK, DE, HU...) bez ogonkow, cyrylica po polsku (Ukraincy na Slasku), popularne emoji
    // tekstem (+1, <3, xD, :) ...), flaga = kod kraju (PL), reszta emoji pominieta (bez podwojnej spacji po niej).
    const char LAT1[] =                                 // U+00C0..U+017F -> litera bazowa ('.' = pomin)
        "AAAAAAACEEEEIIII" "DNOOOOOxOUUUUYTs"            // C0-DF
        "aaaaaaaceeeeiiii" "dnooooo.ouuuuyty"            // E0-FF
        "AaAaAaCcCcCcCcDd" "DdEeEeEeEeEeGgGg"            // 100-11F
        "GgGgHhHhIiIiIiIi" "IiJjJjKkkLlLlLlL"            // 120-13F
        "lLlNnNnNnnNnOoOo" "OoOoRrRrRrSsSsSs"            // 140-15F
        "SsTtTtTtUuUuUuUu" "UuUuWwYyYZzZzZzs";           // 160-17F
    const char* const CYR[32] = {"A", "B", "W", "G", "D", "E", "Z", "Z", "I", "J", "K", "L", "M", "N", "O", "P",
                                 "R", "S", "T", "U", "F", "Ch", "C", "Cz", "Sz", "Szcz", "", "Y", "", "E", "Ju", "Ja"};

    const char* symText(uint32_t cp) {                  // emoji / typografia -> tekst; nullptr = pomin
        switch (cp) {
            case 0xA0: return " ";
            case 0x2013: case 0x2014: case 0x2212: return "-";
            case 0x2018: case 0x2019: case 0x201A: case 0x2032: return "'";
            case 0x201C: case 0x201D: case 0x201E: case 0x2033: return "\"";
            case 0x2026: return "...";
            case 0x2022: case 0xB7: return "*";
            case 0x2192: case 0x27A1: return "->";
            case 0x2190: case 0x2B05: return "<-";
            case 0x20AC: return "EUR";
            case 0x1F44D: return "+1";
            case 0x1F44E: return "-1";
            case 0x2764: case 0x1F496: case 0x1F495: case 0x1F497: case 0x1F499: case 0x1F49A: case 0x1F49B:
            case 0x1F49C: case 0x1F9E1: case 0x1F5A4: case 0x1F90D: case 0x1F60D: case 0x1F618: case 0x1F970: return "<3";
            case 0x1F602: case 0x1F923: case 0x1F606: case 0x1F605: case 0x1F639: return "xD";
            case 0x1F600: case 0x1F603: case 0x1F604: case 0x1F601: case 0x1F60A: case 0x1F642: case 0x263A:
            case 0x1F607: case 0x1F917: return ":)";
            case 0x1F609: return ";)";
            case 0x1F61B: case 0x1F61C: case 0x1F61D: case 0x1F60B: return ":P";
            case 0x1F60E: return "B)";
            case 0x1F622: case 0x1F62D: case 0x1F641: case 0x2639: case 0x1F61E: case 0x1F614: case 0x1F625:
            case 0x1F61F: return ":(";
            case 0x1F62E: case 0x1F632: case 0x1F631: case 0x1F633: case 0x1F62F: return ":O";
            case 0x1F610: case 0x1F611: return ":|";
            case 0x1F620: case 0x1F621: case 0x1F92C: return ">:(";
            case 0x1F914: return ":?";
            case 0x1F44B: return "o/";
            case 0x1F44C: return "OK";
            case 0x1F64F: return "(dzieki)";
            case 0x1F37A: case 0x1F37B: return "(piwo)";
            case 0x1F942: case 0x1F377: case 0x1F943: return "(zdrowie)";
            case 0x2705: case 0x2714: case 0x2611: return "v";
            case 0x274C: case 0x2716: case 0x274E: return "x";
            case 0x2757: case 0x2755: case 0x26A0: case 0x203C: return "!";
            case 0x2753: case 0x2754: return "?";
            case 0x2B50: case 0x1F31F: case 0x2728: return "*";
            case 0x1F4AF: return "100";
            default: return nullptr;
        }
    }

    void clean(char* dst, size_t cap, const uint8_t* s, int n) {    // UTF-8 -> ASCII (opis wyzej)
        size_t o = 0;
        bool dropped = false, flagOpen = false;
        auto put = [&](const char* t, bool sep) {      // sep: tekst emoji po literze/cyfrze dostaje spacje
            if (sep && o && isalnum((unsigned char)dst[o - 1]) && o + 1 < cap) dst[o++] = ' ';
            for (; *t && o + 1 < cap; t++) dst[o++] = *t;
        };
        for (int i = 0; i < n && o + 1 < cap;) {
            const uint8_t c = s[i];
            if (!c) break;
            uint32_t cp;
            int len;
            if (c < 0x80) {
                cp = c;
                len = 1;
            } else if ((c & 0xE0) == 0xC0) {
                cp = c & 0x1F;
                len = 2;
            } else if ((c & 0xF0) == 0xE0) {
                cp = c & 0x0F;
                len = 3;
            } else if ((c & 0xF8) == 0xF0) {
                cp = c & 0x07;
                len = 4;
            } else {                                    // bajt ze srodka znaku bez poczatku
                i++;
                dropped = true;
                continue;
            }
            if (i + len > n) break;                     // urwany znak na koncu
            bool bad = false;
            for (int k = 1; k < len && !bad; k++) {
                if ((s[i + k] & 0xC0) != 0x80) bad = true;
                else cp = (cp << 6) | (s[i + k] & 0x3F);
            }
            if (bad) {
                i++;
                dropped = true;
                continue;
            }
            i += len;
            if (cp < 0x80) {
                const char ch = (cp >= 32 && cp < 127) ? (char)cp : ' ';
                if (ch == ' ' && dropped && (!o || dst[o - 1] == ' ')) continue;     // "TG <emoji> 2" -> "TG 2"
                dst[o++] = ch;
                dropped = false;
                flagOpen = false;
                continue;
            }
            if (cp == 0xFE0F || cp == 0xFE0E || cp == 0x200D || cp == 0x20E3 || (cp >= 0x1F3FB && cp <= 0x1F3FF)) continue;
            char one[8] = {0};
            if (cp >= 0xC0 && cp <= 0x17F) {            // litera z ogonkiem
                one[0] = LAT1[cp - 0xC0];
                if (one[0] != '.') put(one, false);
                continue;
            }
            if ((cp >= 0x410 && cp <= 0x44F) || cp == 0x401 || cp == 0x451 || cp == 0x404 || cp == 0x454 ||
                cp == 0x406 || cp == 0x456 || cp == 0x407 || cp == 0x457 || cp == 0x490 || cp == 0x491) {
                const bool low = cp >= 0x430;
                const char* t;
                switch (cp) {
                    case 0x401: case 0x451: t = "Jo"; break;
                    case 0x404: case 0x454: t = "Je"; break;
                    case 0x406: case 0x456: t = "I"; break;
                    case 0x407: case 0x457: t = "Ji"; break;
                    case 0x490: case 0x491: t = "G"; break;
                    default: t = CYR[(cp - 0x410) & 31]; break;
                }
                int k = 0;
                for (; t[k] && k < 7; k++) one[k] = (low || k) ? (char)tolower((unsigned char)t[k]) : t[k];
                one[k] = 0;
                if (!low && one[0]) one[0] = (char)toupper((unsigned char)one[0]);
                put(one, false);
                continue;
            }
            if (cp >= 0x1F1E6 && cp <= 0x1F1FF) {       // flaga: dwie litery kodu kraju (PL)
                one[0] = (char)('A' + (cp - 0x1F1E6));
                put(one, !flagOpen);
                flagOpen = !flagOpen;
                dropped = false;
                continue;
            }
            const char* t = symText(cp);
            if (t && *t) {
                put(t, cp >= 0x2600);                   // emoji po slowie ze spacja, typografia (- " ...) bez
                dropped = false;
            } else {
                dropped = true;
            }
        }
        while (o && dst[o - 1] == ' ') o--;
        dst[o] = 0;
    }

    String cleanStr(const uint8_t* s, int n, int cap = 201) {
        char b[256];
        clean(b, cap < (int)sizeof(b) ? cap : sizeof(b), s, n);
        return String(b);
    }

    MNode* findNode(uint8_t net, uint32_t id) {
        for (int i = 0; i < nodeN; i++) if (nodes[i].net == net && nodes[i].id == id) return &nodes[i];
        return nullptr;
    }

    MNode* node(uint8_t net, uint32_t id) {
        MNode* f = findNode(net, id);
        if (f) return f;
        int slot = nodeN;
        if (nodeN >= NODE_MAX) {                        // pelna lista: najdawniej slyszany wypada
            slot = 0;
            for (int i = 1; i < nodeN; i++) if (nodes[i].seen < nodes[slot].seen) slot = i;
        } else {
            nodeN++;
        }
        MNode& n = nodes[slot];
        memset(&n, 0, sizeof(n));
        n.net = net;
        n.id = id;
        n.batt = -1;
        n.temp10 = INT16_MIN;
        n.rh10 = 0xFFFF;
        n.alt = INT32_MIN;
        n.chUtil = n.airUtil = 0xFF;
        n.hops = 0xFF;
        if (net == 0) snprintf(n.name, sizeof(n.name), "!%08lx", (unsigned long)id);
        else snprintf(n.name, sizeof(n.name), "%08lx", (unsigned long)id);
        return &n;
    }

    void heard(MNode* n, float rssi, float snr, int c) {
        n->rssi = (int16_t)lroundf(rssi);
        n->snr4 = (int8_t)constrain((int)lroundf(snr * 4.0f), -128, 127);
        n->seen = opNow();
        n->cand = (uint8_t)c;
        if (n->pkts < 65535) n->pkts++;
        dataDirty = true;
    }

    void histAdd(uint8_t net, uint32_t id, int c, uint8_t type, float rssi, float snr, int32_t a = 0, int32_t b = 0, int16_t cc = 0) {
        if (!hist) return;
        HEv& e = hist[histHead];
        e.id = id;
        e.net = net;
        e.cand = (uint8_t)c;
        e.type = type;
        e.rssi = (int16_t)lroundf(rssi);
        e.snr4 = (int8_t)constrain((int)lroundf(snr * 4.0f), -128, 127);
        e.a = a;
        e.b = b;
        e.c = cc;
        e.seen = opNow();
        e.utc = utcNow();
        histHead = (histHead + 1) % HIST_MAX;
        if (histN < HIST_MAX) histN++;
    }

    void nameChanged() {                                // nowa nazwa / pozycja: zapis listy za 60 s
        dataDirty = true;
        if (!nameSaveAt) nameSaveAt = millis() + 60000UL;
    }

    String mtLabel(uint32_t id) {                       // Meshtastic: skrot / nazwa / !id
        if (id == 0xFFFFFFFF) return String("wszyscy");
        const MNode* n = nodes ? findNode(0, id) : nullptr;
        if (n && n->sname[0]) return String(n->sname);
        if (n) return String(n->name);
        return "!" + hex32(id);
    }

    String mtLong(uint32_t id) {                        // Meshtastic: nazwa (skrot) / !id
        if (id == 0xFFFFFFFF) return String("wszyscy");
        const MNode* n = nodes ? findNode(0, id) : nullptr;
        if (!n) return "!" + hex32(id);
        if (n->sname[0] && strcmp(n->name, n->sname)) return String(n->name) + " (" + n->sname + ")";
        return String(n->name);
    }

    String relayLabel(uint8_t r) {                      // ostatni bajt id przekaznika -> nazwa (gdy jednoznaczna)
        int found = -1, cnt = 0;
        for (int i = 0; i < nodeN; i++)
            if (nodes[i].net == 0 && (nodes[i].id & 0xFF) == r) {
                found = i;
                cnt++;
            }
        char b[8];
        snprintf(b, sizeof(b), "..%02x", r);
        return cnt == 1 ? mtLabel(nodes[found].id) : String(b);
    }

    uint32_t pktFrom = 0;                               // nadawca biezacego pakietu (dekoder ustawia przed logPkt)

    void logPkt(int c, float rssi, float snr, const String& sum, const String& det) {
        MPkt& p = pkts[pktHead];
        p.from = pktFrom;
        p.net = c >= 0 && c < candN ? cand[c].net : 0;
        p.cand = (uint8_t)c;
        p.rssi = (int16_t)lroundf(rssi);
        p.snr4 = (int8_t)constrain((int)lroundf(snr * 4.0f), -128, 127);
        p.seen = opNow();
        p.utc = utcNow();
        snprintf(p.txt, sizeof(p.txt), "%s", sum.c_str());
        snprintf(p.det, sizeof(p.det), "%s", det.c_str());
        pktHead = (pktHead + 1) % PKT_MAX;
        if (pktN < PKT_MAX) pktN++;
        uiDirty = true;
        #ifdef DEV_DIAG
            Serial.printf("#MESHPKT %s %.0f %.1f [%s] %s\n", p.net ? "MC" : "MT", rssi, snr, candTag(c), sum.c_str());
        #endif
    }

    void say(const String& s);                          // komunikat na pasku (czesc ekranu, nizej)
    uint32_t lastActMs = 0;

    void wakeScreen() {                                 // 20.11 noc: ECO jak w POCSAG - klawisz / nowa wiadomosc budzi
        lastActMs = millis();
        if (!displayState) {
            displayToggle(true);
            displayState = true;
            uiDirty = true;
        }
        displayTime = millis();
    }
    bool isActive();

    void addMsg(uint8_t net, int c, uint32_t from, uint32_t to, const String& who, const String& toName,
                const String& chan, const String& text, bool toAll, float rssi, uint32_t pid = 0) {
        if (msgN == MSG_MAX) {
            memmove(msgs, msgs + 1, sizeof(MMsg) * (MSG_MAX - 1));
            msgN--;
        }
        MMsg& m = msgs[msgN++];
        memset(&m, 0, sizeof(m));
        m.net = net;
        m.cand = (uint8_t)c;
        m.from = from;
        m.to = to;
        m.toAll = toAll;
        snprintf(m.who, sizeof(m.who), "%s", who.c_str());
        snprintf(m.toName, sizeof(m.toName), "%s", toName.c_str());
        snprintf(m.chan, sizeof(m.chan), "%s", chan.c_str());
        snprintf(m.text, sizeof(m.text), "%s", text.c_str());
        m.rssi = (int16_t)lroundf(rssi);
        m.seen = opNow();
        m.utc = utcNow();
        m.pid = pid;
        dataDirty = true;
        msgUnread++;
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "MESH", "%s %s [%s]: %s", net ? "MC" : "MT", who.c_str(),
                   chan.c_str(), text.c_str());
        if (isActive()) {                               // 20.11: nowa wiadomosc - pasek + dzwiek
            wakeScreen();
            say("Wiadomosc od " + who + (toAll ? "" : " (do " + toName + ")"));
            NOTIFICATION_Utils::messageBeep();
        }
    }

    // ------------------------------------------------------------------ protobuf (Meshtastic)

    struct Pb {
        const uint8_t* p;
        const uint8_t* e;
        bool ok;
        Pb(const uint8_t* a, const uint8_t* b) : p(a), e(b), ok(true) {}
        bool more() { return ok && p < e; }
        uint64_t varint() {
            uint64_t v = 0;
            for (int s = 0; s < 64 && p < e; s += 7) {
                const uint8_t b = *p++;
                v |= (uint64_t)(b & 0x7F) << s;
                if (!(b & 0x80)) return v;
            }
            ok = false;
            return v;
        }
        uint32_t fixed32() {
            if (e - p < 4) { ok = false; return 0; }
            const uint32_t v = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
            p += 4;
            return v;
        }
        bool bytes(const uint8_t*& d, int& n) {
            const uint64_t l = varint();
            if (!ok || l > (uint64_t)(e - p)) { ok = false; return false; }
            d = p;
            n = (int)l;
            p += l;
            return true;
        }
        void skip(uint8_t wt) {
            if (wt == 0) varint();
            else if (wt == 1) { if (e - p < 8) ok = false; else p += 8; }
            else if (wt == 2) { const uint8_t* d; int n; bytes(d, n); }
            else if (wt == 5) fixed32();
            else ok = false;
        }
        bool next(uint32_t& f, uint8_t& wt) {
            if (!more()) return false;
            const uint64_t t = varint();
            f = (uint32_t)(t >> 3);
            wt = t & 7;
            return ok && f;
        }
    };

    float f32(uint32_t v) {
        float f;
        memcpy(&f, &v, 4);
        return f;
    }

    inline uint32_t le32(const uint8_t* p) {
        return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
    }

    const char* MT_ROLE[] = {"klient", "klient cichy", "router", "router-klient", "przekaznik", "tracker", "czujnik",
                             "TAK", "klient ukryty", "zguba", "TAK tracker", "router pozny", "klient baza"};

    const char* const HW[] = {"?", "TLORA_V2", "TLORA_V1", "TLORA_V2_1_1P6", "TBEAM", "HELTEC_V2_0", "TBEAM_V0P7", "T_ECHO",
        "TLORA_V1_1P3", "RAK4631", "HELTEC_V2_1", "HELTEC_V1", "TBEAM_S3_CORE", "RAK11200", "NANO_G1", "TLORA_V2_1_1P8",
        "TLORA_T3_S3", "NANO_G1_EXPLORER", "NANO_G2_ULTRA", "LORA_TYPE", "WIPHONE", "WIO_WM1110", "RAK2560",
        "HELTEC_HRU_3601", "HELTEC_W_BRIDGE", "STATION_G1", "RAK11310", "SENSELORA_RP2040", "SENSELORA_S3", "CANARYONE",
        "RP2040_LORA", "STATION_G2", "LORA_RELAY_V1", "NRF52840DK", "PPR", "GENIEBLOCKS", "NRF52_UNKNOWN", "PORTDUINO",
        "ANDROID_SIM", "DIY_V1", "NRF52840_PCA10059", "DR_DEV", "M5STACK", "HELTEC_V3", "HELTEC_WSL_V3", "BETAFPV_2400_TX",
        "BETAFPV_900_NANO_TX", "RPI_PICO", "HELTEC_W_TRACKER", "HELTEC_W_PAPER", "T_DECK", "T_WATCH_S3", "PICOMPUTER_S3",
        "HELTEC_HT62", "EBYTE_ESP32_S3", "ESP32_S3_PICO", "CHATTER_2", "HELTEC_W_PAPER_V1_0", "HELTEC_W_TRACKER_V1_0",
        "UNPHONE", "TD_LORAC", "CDEBYTE_EORA_S3", "TWC_MESH_V4", "NRF52_PROMICRO_DIY", "RADIOMASTER_900_BANDIT_NANO",
        "HELTEC_CAPSULE_SENSOR_V3", "HELTEC_VISION_MASTER_T190", "HELTEC_VISION_MASTER_E213", "HELTEC_VISION_MASTER_E290",
        "HELTEC_MESH_NODE_T114", "SENSECAP_INDICATOR", "TRACKER_T1000_E"};

    static_assert(sizeof(HW) / sizeof(HW[0]) == 72, "HardwareModel 0..71 (TRACKER_T1000_E = 71)");

    String hwName(uint16_t m) {
        if (m < sizeof(HW) / sizeof(HW[0]) && m) return String(HW[m]);
        if (m == 255) return String("PRIVATE_HW");
        return "model " + String(m);
    }

    const char* portName(uint32_t p) {
        switch (p) {
            case 1: return "tekst"; case 2: return "sprzet zdalny"; case 3: return "pozycja"; case 4: return "info o wezle";
            case 5: return "trasowanie"; case 6: return "administracja"; case 7: return "tekst skompresowany";
            case 8: return "punkt"; case 9: return "audio"; case 10: return "czujnik wykrycia"; case 11: return "alarm";
            case 12: return "weryfikacja klucza"; case 32: return "odpowiedz"; case 33: return "tunel IP";
            case 34: return "licznik osob"; case 64: return "port szeregowy"; case 65: return "zapisz i przekaz";
            case 66: return "test zasiegu"; case 67: return "telemetria"; case 68: return "ZPS"; case 69: return "symulator";
            case 70: return "traceroute"; case 71: return "sasiedzi"; case 72: return "ATAK"; case 73: return "raport mapy";
            case 74: return "test zasilania"; case 76: return "Reticulum"; case 77: return "Cayenne";
            case 256: return "prywatny"; case 257: return "ATAK forwarder";
            default: return nullptr;
        }
    }

    const char* routeErr(uint32_t e) {
        switch (e) {
            case 0: return "OK"; case 1: return "brak trasy"; case 2: return "odmowa (NAK)"; case 3: return "przekroczony czas";
            case 4: return "brak interfejsu"; case 5: return "za duzo powtorzen"; case 6: return "brak kanalu";
            case 7: return "za duzy"; case 8: return "brak odpowiedzi"; case 9: return "limit czasu nadawania";
            case 32: return "zle zapytanie"; case 33: return "brak uprawnien"; case 34: return "blad PKI";
            case 35: return "nieznany klucz PKI"; case 36: return "zly klucz sesji"; case 37: return "klucz admin bez prawa";
            default: return "blad";
        }
    }

    void mtCrypt(uint32_t id, uint32_t from, const uint8_t* in, uint8_t* out, int n) {    // AES-128-CTR (to samo w obie)
        uint8_t nonce[16] = {0}, stream[16];
        memcpy(nonce, &id, 4);
        memcpy(nonce + 8, &from, 4);
        size_t off = 0;
        mbedtls_aes_context a;
        mbedtls_aes_init(&a);
        mbedtls_aes_setkey_enc(&a, MT_KEY, 128);
        mbedtls_aes_crypt_ctr(&a, n, &off, nonce, stream, in, out);
        mbedtls_aes_free(&a);
    }

    const char* chanGuess(uint8_t h) {                  // nazwy kanalow z kluczem domyslnym spotykane w PL (tylko podpowiedz)
        static const char* const N[] = {"test", "Test", "Polska", "Poland", "PL", "Slask", "Silesia", "Katowice", "Gliwice",
                                        "Krakow", "Malopolska", "Wroclaw", "Warszawa", "Mesh", "Public", "Emergency"};
        for (unsigned i = 0; i < sizeof(N) / sizeof(N[0]); i++) if ((xorStr(N[i]) ^ mtKeyXor) == h) return N[i];
        return nullptr;
    }

    struct MtData {                                     // protobuf Data
        uint32_t port = 0, reqId = 0, replyId = 0, emoji = 0, dest = 0, source = 0;
        bool     wantResp = false;
        const uint8_t* pay = nullptr;
        int      payN = 0;
        bool     ok = false;
    };

    MtData parseData(const uint8_t* p, int n) {
        MtData d;
        Pb b{p, p + n};
        uint32_t f;
        uint8_t wt;
        while (b.next(f, wt)) {
            if (f == 1 && wt == 0) d.port = (uint32_t)b.varint();
            else if (f == 2 && wt == 2) b.bytes(d.pay, d.payN);
            else if (f == 3 && wt == 0) d.wantResp = b.varint() != 0;
            else if (f == 4 && wt == 5) d.dest = b.fixed32();
            else if (f == 5 && wt == 5) d.source = b.fixed32();
            else if (f == 6 && wt == 5) d.reqId = b.fixed32();
            else if (f == 7 && wt == 5) d.replyId = b.fixed32();
            else if (f == 8 && wt == 5) d.emoji = b.fixed32();
            else b.skip(wt);
        }
        d.ok = b.ok && d.port > 0 && d.port < 512;
        return d;
    }

    bool knownPort(uint32_t p) {
        return p == 1 || p == 3 || p == 4 || p == 5 || p == 8 || p == 10 || p == 11 || p == 32 || p == 34 || p == 65 ||
               p == 66 || p == 67 || p == 70 || p == 71 || p == 73;
    }

    // lista liczb z pola powtarzanego (spakowane albo nie): fixed32 albo varint (int32 ze znakiem)
    int pbList(Pb& b, uint8_t wt, bool fixed, int32_t* out, int cap, int n) {
        if (wt == 2) {
            const uint8_t* d;
            int dn;
            if (!b.bytes(d, dn)) return n;
            Pb q{d, d + dn};
            while (q.more() && n < cap) out[n++] = fixed ? (int32_t)q.fixed32() : (int32_t)(int64_t)q.varint();
        } else if (n < cap) {
            out[n++] = fixed ? (int32_t)b.fixed32() : (int32_t)(int64_t)b.varint();
        } else {
            b.skip(wt);
        }
        return n;
    }

    // 21.11 noc ("dziala jak MT"): reakcja / odpowiedz pokazuje wiadomosc, ktorej dotyczy (z pamieci, po id pakietu)
    const MMsg* findMsgPid(uint32_t pid) {
        if (!pid || !msgs) return nullptr;
        for (int i = msgN - 1; i >= 0; i--)
            if (msgs[i].net == 0 && msgs[i].pid == pid) return &msgs[i];
        return nullptr;
    }

    String snippet(const char* text) {
        String s(text);
        if (s.startsWith("(reakcja) ")) s = s.substring(10);
        const int q = s.indexOf("  (odp. na: ");       // bez cytatu w cytacie
        if (q > 0) s = s.substring(0, q);
        if (s.length() > 32) s = s.substring(0, 30) + "...";
        return s;
    }

    void decodeMt(const uint8_t* b, int n, float rssi, float snr, int c) {
        pktFrom = 0;
        if (n < 16) {
            logPkt(c, rssi, snr, "za krotki (" + String(n) + " B)", "Ramka krotsza niz naglowek Meshtastic (16 B).");
            return;
        }
        const uint32_t to = le32(b), from = le32(b + 4), id = le32(b + 8);
        const uint8_t flags = b[12], ch = b[13], relay = b[15];
        const uint8_t hopLimit = flags & 7, hopStart = flags >> 5;
        const bool wantAck = flags & 0x08, viaMqtt = flags & 0x10;
        MNode* nd = node(0, from);
        heard(nd, rssi, snr, c);
        pktFrom = from;
        nd->hops = hopStart ? (uint8_t)(hopStart >= hopLimit ? hopStart - hopLimit : 0) : 0xFF;
        const String who = mtLabel(from);
        const bool toAll = to == 0xFFFFFFFF;
        String det = "od: " + mtLong(from) + " !" + hex32(from) + "\ndo: " + (toAll ? String("wszyscy") : mtLong(to) + " !" + hex32(to));
        det += "\nhop: " + (hopStart ? String(nd->hops) + " z " + String(hopStart) : String("?")) + ", zostalo " + String(hopLimit);
        if (relay) det += ", ostatni przekaznik " + relayLabel(relay);
        if (wantAck || viaMqtt) det += String(wantAck ? ", chce potwierdzenia" : "") + (viaMqtt ? ", przez MQTT" : "");
        det += "\nid pakietu " + hex32(id) + ", " + String(n) + " B";
        // kanal: domyslny ktoregos presetu, nieznany z kluczem domyslnym albo prywatny
        int pi = -1;
        for (int i = 0; i < MT_PRE_N; i++) if (mtHashOf[i] == ch) { pi = i; break; }
        uint8_t pl[256];
        const int m = n - 16;
        MtData d;
        String chan;
        if (ch == 0 && pi < 0) {
            histAdd(0, from, c, H_PKT, rssi, snr, 0, 0, -1);
            logPkt(c, rssi, snr, who + ": PRYWATNA (PKI) do " + mtLabel(to), det + "\nkanal: wiadomosc prywatna PKI (szyfr kluczem odbiorcy)");
            return;
        }
        mtCrypt(id, from, b + 16, pl, m);
        d = parseData(pl, m);
        if (pi >= 0 && d.ok) {
            chan = String(MT_PRE[pi].name);
            det += "\nkanal domyslny " + chan + " (hash " + String(ch) + ")";
        } else if (pi < 0 && d.ok && knownPort(d.port)) {
            chan = "kanal " + String(ch);
            const char* g = chanGuess(ch);
            det += "\nkanal z wlasna nazwa, klucz domyslny (hash " + String(ch) + (g ? ", pasuje np. \"" + String(g) + "\")" : String(")"));
        } else {
            histAdd(0, from, c, H_PKT, rssi, snr, 0, 0, -2);
            logPkt(c, rssi, snr, who + ": kanal prywatny (hash " + String(ch) + ")",
                   det + "\nkanal z wlasnym kluczem (hash " + String(ch) + ") - tresc nie do odczytania");
            return;
        }
        uint8_t hType = H_PKT;
        int32_t ha = 0, hb = 0;
        int16_t hc = (int16_t)d.port;
        Pb p{d.pay, d.pay + d.payN};
        uint32_t f;
        uint8_t wt;
        String sum;
        switch (d.port) {
            case 1: case 10: case 11: case 32: case 66: {   // tekst, czujnik, alarm, odpowiedz, test zasiegu
                const String t = cleanStr(d.pay, d.payN);
                const char* kind = d.port == 1 ? "" : (d.port == 10 ? "CZUJNIK: " : (d.port == 11 ? "ALARM: " :
                                   (d.port == 32 ? "ODPOWIEDZ: " : "TEST ZASIEGU: ")));
                const MMsg* om = d.replyId ? findMsgPid(d.replyId) : nullptr;
                const String quote = om ? snippet(om->text) : String("");
                if (d.port == 1 && d.emoji) sum = who + " REAKCJA " + t + (quote.length() ? " na \"" + quote + "\"" : String(""));
                else sum = who + (toAll ? "" : " > " + mtLabel(to)) + ": " + kind + t;
                det += "\n" + String(portName(d.port)) +
                       (d.replyId ? " (odpowiedz na " + hex32(d.replyId) + (quote.length() ? " \"" + quote + "\"" : String("")) + ")" :
                                    String("")) +
                       (d.emoji ? " (reakcja)" : "") + ":\n" + t;
                if (d.port == 1 || d.port == 11) {
                    String mt;                          // tresc najpierw, potem czego dotyczy
                    if (d.emoji) mt = "(reakcja) " + t + (quote.length() ? " na: \"" + quote + "\"" : String(""));
                    else mt = t + (quote.length() ? "  (odp. na: \"" + quote + "\")" : String(""));
                    addMsg(0, c, from, to, who, toAll ? String("") : mtLabel(to), chan, mt, toAll, rssi, id);
                    hType = H_MSG;
                    ha = msgN - 1;
                }
                break;
            }
            case 3: {                                   // POSITION
                int32_t la = 0, lo = 0, alt = INT32_MIN;
                uint32_t tm = 0, sats = 0, prec = 32, gs = 0, gt = 0;
                bool hasGs = false;
                while (p.next(f, wt)) {
                    if (f == 1 && wt == 5) la = (int32_t)p.fixed32();
                    else if (f == 2 && wt == 5) lo = (int32_t)p.fixed32();
                    else if (f == 3 && wt == 0) alt = (int32_t)(int64_t)p.varint();
                    else if (f == 4 && wt == 5) tm = p.fixed32();
                    else if (f == 15 && wt == 0) { gs = (uint32_t)p.varint(); hasGs = true; }
                    else if (f == 16 && wt == 0) gt = (uint32_t)p.varint();
                    else if (f == 19 && wt == 0) sats = (uint32_t)p.varint();
                    else if (f == 23 && wt == 0) prec = (uint32_t)p.varint();
                    else p.skip(wt);
                }
                if (p.ok && (la || lo)) {
                    if (!nd->hasPos) nameChanged();
                    nd->lat = la;
                    nd->lon = lo;
                    nd->hasPos = true;
                    if (alt != INT32_MIN) nd->alt = alt;
                    MAP_Utils::meshRefresh();
                    hType = H_POS;
                    ha = la;
                    hb = lo;
                    hc = (int16_t)constrain(alt == INT32_MIN ? -32768 : alt, -32768, 32767);
                }
                sum = who + ": POZYCJA " + String(la / 1e7, 4) + " " + String(lo / 1e7, 4) + (alt != INT32_MIN ? " " + String(alt) + " m" : String(""));
                det += "\npozycja: " + String(la / 1e7, 5) + " " + String(lo / 1e7, 5);
                if (alt != INT32_MIN) det += ", wys. " + String(alt) + " m";
                if (prec && prec < 32) det += "\ndokladnosc ok. " + String((int)(23905787.925 / powf(2.0f, (float)prec))) + " m (" + String(prec) + " bitow)";
                if (sats) det += "\nsatelity " + String(sats);
                if (hasGs) det += ", predkosc " + String(gs * 3.6f, 1) + " km/h, kurs " + String(gt / 100) + " st.";
                if (tm) det += "\nczas: " + dateStr(tm);
                break;
            }
            case 4: {                                   // NODEINFO (User)
                char oldName[25];
                memcpy(oldName, nd->name, sizeof(oldName));
                while (p.next(f, wt)) {
                    const uint8_t* s;
                    int sn;
                    if (f == 2 && wt == 2 && p.bytes(s, sn)) clean(nd->name, sizeof(nd->name), s, sn);
                    else if (f == 3 && wt == 2 && p.bytes(s, sn)) clean(nd->sname, sizeof(nd->sname), s, sn);
                    else if (f == 5 && wt == 0) nd->hw = (uint16_t)p.varint();
                    else if (f == 6 && wt == 0) nd->licensed = p.varint() ? 1 : 0;
                    else if (f == 7 && wt == 0) nd->type = (uint8_t)(p.varint() + 1);
                    else p.skip(wt);
                }
                if (strcmp(oldName, nd->name)) nameChanged();
                hType = H_INFO;
                sum = String(nd->name) + ": INFO " + nd->sname + " " + hwName(nd->hw);
                det += "\nnazwa: " + String(nd->name) + "  skrot: " + nd->sname + "\nsprzet: " + hwName(nd->hw) +
                       (nd->type && nd->type <= 13 ? ", rola: " + String(MT_ROLE[nd->type - 1]) : String("")) +
                       (nd->licensed ? "\nkrotkofalowiec (licencja)" : "");
                MAP_Utils::meshRefresh();
                break;
            }
            case 5: {                                   // ROUTING
                uint32_t err = 0;
                bool hasErr = false;
                while (p.next(f, wt)) {
                    if (f == 3 && wt == 0) { err = (uint32_t)p.varint(); hasErr = true; }
                    else p.skip(wt);
                }
                if (!hasErr || err == 0) {
                    sum = who + ": POTWIERDZENIE" + (d.reqId ? " " + hex32(d.reqId) : String(""));
                    det += "\npotwierdzenie odbioru pakietu " + hex32(d.reqId);
                } else {
                    sum = who + ": BLAD " + routeErr(err);
                    det += "\nblad trasowania: " + String(routeErr(err)) + " (" + String(err) + "), pakiet " + hex32(d.reqId);
                }
                break;
            }
            case 8: {                                   // WAYPOINT
                int32_t la = 0, lo = 0;
                String nm, ds;
                while (p.next(f, wt)) {
                    const uint8_t* s;
                    int sn;
                    if (f == 2 && wt == 5) la = (int32_t)p.fixed32();
                    else if (f == 3 && wt == 5) lo = (int32_t)p.fixed32();
                    else if (f == 6 && wt == 2 && p.bytes(s, sn)) nm = cleanStr(s, sn, 40);
                    else if (f == 7 && wt == 2 && p.bytes(s, sn)) ds = cleanStr(s, sn, 100);
                    else p.skip(wt);
                }
                sum = who + ": PUNKT " + nm;
                det += "\npunkt: " + nm + "\n" + String(la / 1e7, 5) + " " + String(lo / 1e7, 5) + (ds.length() ? "\n" + ds : String(""));
                break;
            }
            case 34: {                                  // PAXCOUNTER
                uint32_t wifi = 0, ble = 0;
                while (p.next(f, wt)) {
                    if (f == 1 && wt == 0) wifi = (uint32_t)p.varint();
                    else if (f == 2 && wt == 0) ble = (uint32_t)p.varint();
                    else p.skip(wt);
                }
                sum = who + ": LICZNIK WiFi " + String(wifi) + " BT " + String(ble);
                det += "\nlicznik osob: WiFi " + String(wifi) + ", Bluetooth " + String(ble);
                break;
            }
            case 67: {                                  // TELEMETRY
                String t;
                uint32_t variant = 0;
                while (p.next(f, wt)) {
                    const uint8_t* s;
                    int sn;
                    if (wt != 2 || !(f >= 2 && f <= 6)) {
                        p.skip(wt);
                        continue;
                    }
                    if (!p.bytes(s, sn)) break;
                    variant = f;
                    Pb q{s, s + sn};
                    uint32_t f2;
                    uint8_t w2;
                    while (q.next(f2, w2)) {
                        if (f == 2) {                   // urzadzenie
                            // 20.11: constrain() to makro - q.varint() w nim czytal kolejne pola (bat=-106, zepsuta reszta)
                            if (f2 == 1 && w2 == 0) { const uint64_t bv = q.varint(); nd->batt = (int8_t)(bv > 101 ? 101 : bv); t += " bat " + (nd->batt > 100 ? String("zasilacz") : String(nd->batt) + "%"); }
                            else if (f2 == 2 && w2 == 5) { const float v = f32(q.fixed32()); nd->volt100 = (uint16_t)lroundf(v * 100.0f); t += " " + String(v, 2) + " V"; }
                            else if (f2 == 3 && w2 == 5) { const float v = f32(q.fixed32()); nd->chUtil = (uint8_t)constrain((int)lroundf(v), 0, 100); t += " kanal " + String(v, 1) + "%"; }
                            else if (f2 == 4 && w2 == 5) { const float v = f32(q.fixed32()); nd->airUtil = (uint8_t)constrain((int)lroundf(v), 0, 100); t += " nadaje " + String(v, 1) + "%"; }
                            else if (f2 == 5 && w2 == 0) { nd->uptime = (uint32_t)q.varint(); t += " praca " + String(nd->uptime / 3600) + " h"; }
                            else q.skip(w2);
                        } else if (f == 3) {            // srodowisko
                            if (f2 == 1 && w2 == 5) { const float v = f32(q.fixed32()); nd->temp10 = (int16_t)lroundf(v * 10.0f); t += " " + String(v, 1) + " C"; }
                            else if (f2 == 2 && w2 == 5) { const float v = f32(q.fixed32()); nd->rh10 = (uint16_t)lroundf(v * 10.0f); t += " " + String(v, 0) + "% RH"; }
                            else if (f2 == 3 && w2 == 5) { const float v = f32(q.fixed32()); nd->press10 = (uint16_t)lroundf(v * 10.0f); t += " " + String(v, 1) + " hPa"; }
                            else if (f2 == 7 && w2 == 0) t += " IAQ " + String((uint32_t)q.varint());
                            else if (f2 == 9 && w2 == 5) t += " " + String(f32(q.fixed32()), 0) + " lx";
                            else if (f2 == 13 && w2 == 0) t += " wiatr " + String((uint32_t)q.varint()) + " st.";
                            else if (f2 == 14 && w2 == 5) t += " " + String(f32(q.fixed32()), 1) + " m/s";
                            else if (f2 == 19 && w2 == 5) t += " deszcz 1h " + String(f32(q.fixed32()), 1) + " mm";
                            else q.skip(w2);
                        } else if (f == 4) {            // jakosc powietrza
                            if (f2 == 2 && w2 == 0) t += " PM2,5 " + String((uint32_t)q.varint());
                            else if (f2 == 3 && w2 == 0) t += " PM10 " + String((uint32_t)q.varint());
                            else q.skip(w2);
                        } else if (f == 5) {            // zasilanie
                            if ((f2 == 1 || f2 == 3 || f2 == 5) && w2 == 5) t += " k" + String((f2 + 1) / 2) + " " + String(f32(q.fixed32()), 2) + " V";
                            else if ((f2 == 2 || f2 == 4 || f2 == 6) && w2 == 5) t += " " + String(f32(q.fixed32()), 0) + " mA";
                            else q.skip(w2);
                        } else {                        // statystyki wezla
                            if (f2 == 7 && w2 == 0) t += " online " + String((uint32_t)q.varint());
                            else if (f2 == 8 && w2 == 0) t += "/" + String((uint32_t)q.varint()) + " wezlow";
                            else if (f2 == 4 && w2 == 0) t += " nad. " + String((uint32_t)q.varint());
                            else if (f2 == 5 && w2 == 0) t += " odb. " + String((uint32_t)q.varint());
                            else if (f2 == 6 && w2 == 0) t += " zle " + String((uint32_t)q.varint());
                            else if (f2 == 2 && w2 == 5) t += " kanal " + String(f32(q.fixed32()), 1) + "%";
                            else q.skip(w2);
                        }
                    }
                }
                t.trim();
                sum = who + ": TELEMETRIA " + t;
                det += "\ntelemetria: " + t;
                if (variant == 2) {
                    hType = H_DEV;
                    ha = nd->batt;
                    hb = nd->volt100;
                    hc = nd->chUtil;
                } else if (variant == 3) {
                    hType = H_ENV;
                    ha = nd->temp10;
                    hb = nd->rh10;
                    hc = (int16_t)nd->press10;
                }
                break;
            }
            case 70: {                                  // TRACEROUTE (RouteDiscovery)
                int32_t r[8], sr[8], rb[8], sb[8];
                int rn = 0, srn = 0, rbn = 0, sbn = 0;
                while (p.next(f, wt)) {
                    if (f == 1) rn = pbList(p, wt, true, r, 8, rn);
                    else if (f == 2) srn = pbList(p, wt, false, sr, 8, srn);
                    else if (f == 3) rbn = pbList(p, wt, true, rb, 8, rbn);
                    else if (f == 4) sbn = pbList(p, wt, false, sb, 8, sbn);
                    else p.skip(wt);
                }
                String tr = mtLabel(d.wantResp ? from : to);
                for (int i = 0; i < rn; i++) tr += " > " + mtLabel((uint32_t)r[i]) + (i < srn ? " (" + String(sr[i] / 4.0f, 1) + ")" : String(""));
                tr += " > " + mtLabel(d.wantResp ? to : from);
                if (d.wantResp) {
                    sum = who + ": TRACEROUTE do " + mtLabel(to);
                    det += "\nzapytanie o trase do " + mtLong(to) + "\ndotad: " + tr;
                } else {
                    sum = who + ": TRASA " + String(rn) + " przekaznikow";
                    det += "\ntrasa (SNR dB): " + tr;
                    if (rbn) {
                        String bk;
                        for (int i = 0; i < rbn; i++) bk += String(i ? " > " : "") + mtLabel((uint32_t)rb[i]) + (i < sbn ? " (" + String(sb[i] / 4.0f, 1) + ")" : String(""));
                        det += "\npowrot: " + bk;
                    }
                }
                break;
            }
            case 71: {                                  // NEIGHBORINFO
                String nb;
                int cnt = 0;
                while (p.next(f, wt)) {
                    const uint8_t* s;
                    int sn;
                    if (f == 4 && wt == 2 && p.bytes(s, sn)) {
                        Pb q{s, s + sn};
                        uint32_t f2, nid = 0;
                        uint8_t w2;
                        float sn2 = 0;
                        while (q.next(f2, w2)) {
                            if (f2 == 1 && w2 == 0) nid = (uint32_t)q.varint();
                            else if (f2 == 2 && w2 == 5) sn2 = f32(q.fixed32());
                            else q.skip(w2);
                        }
                        cnt++;
                        if (nb.length() < 220) nb += String(cnt > 1 ? ", " : "") + mtLabel(nid) + " " + String(sn2, 1);
                    } else {
                        p.skip(wt);
                    }
                }
                sum = who + ": SASIEDZI " + String(cnt);
                det += "\nsasiedzi (SNR dB): " + nb;
                break;
            }
            case 73: {                                  // MAP_REPORT
                int32_t la = 0, lo = 0;
                while (p.next(f, wt)) {
                    const uint8_t* s;
                    int sn;
                    if (f == 1 && wt == 2 && p.bytes(s, sn)) clean(nd->name, sizeof(nd->name), s, sn);
                    else if (f == 2 && wt == 2 && p.bytes(s, sn)) clean(nd->sname, sizeof(nd->sname), s, sn);
                    else if (f == 3 && wt == 0) nd->type = (uint8_t)(p.varint() + 1);
                    else if (f == 4 && wt == 0) nd->hw = (uint16_t)p.varint();
                    else if (f == 9 && wt == 5) la = (int32_t)p.fixed32();
                    else if (f == 10 && wt == 5) lo = (int32_t)p.fixed32();
                    else p.skip(wt);
                }
                if (la || lo) {
                    nd->lat = la;
                    nd->lon = lo;
                    nd->hasPos = true;
                    MAP_Utils::meshRefresh();
                }
                sum = String(nd->name) + ": RAPORT MAPY";
                det += "\nraport mapy: " + String(nd->name) + " " + hwName(nd->hw);
                break;
            }
            default: {
                const char* pn = portName(d.port);
                sum = who + ": " + (pn ? String(pn) : "port " + String(d.port));
                det += "\n" + (pn ? String(pn) : "port " + String(d.port)) + ", " + String(d.payN) + " B danych";
                break;
            }
        }
        histAdd(0, from, c, hType, rssi, snr, ha, hb, hc);
        logPkt(c, rssi, snr, sum, det);
    }

    // ------------------------------------------------------------------ MeshCore

    const char* MC_TYPE[] = {"?", "czat", "przekaznik", "pokoj", "czujnik"};
    const char* MC_PT[] = {"zapytanie", "odpowiedz", "wiadomosc prywatna", "potwierdzenie", "ogloszenie", "kanal",
                           "dane kanalu", "zapytanie anonimowe", "sciezka", "trasa (TRACE)", "czesc ramki", "sterowanie",
                           "typ 12", "typ 13", "typ 14", "dane wlasne"};
    const char* MC_ROUTE[] = {"flood (transport)", "flood", "bezposrednio", "bezposrednio (transport)"};

    // kanaly grupowe: Public + #nazwy (warianty klucza - rozstrzyga MAC)
    struct McKey { uint8_t hash; uint8_t aes[16]; uint8_t hmac[32]; char name[22]; };
    const int MC_CH_MAX = 8;
    String   mcChan[MC_CH_MAX];
    int      mcChanN = 0;
    McKey*   mcKeys = nullptr;
    int      mcKeyN = 0;

    void sha256(const uint8_t* in, size_t n, uint8_t* out) {
        mbedtls_md(mbedtls_md_info_from_type(MBEDTLS_MD_SHA256), in, n, out);
    }

    void buildMcKeys() {
        if (!mcKeys) mcKeys = (McKey*)heap_caps_calloc(1 + MC_CH_MAX * 4, sizeof(McKey), MALLOC_CAP_SPIRAM);
        if (!mcKeys) return;
        mcKeyN = 0;
        uint8_t dg[32];
        McKey& pk = mcKeys[mcKeyN++];
        memcpy(pk.aes, MC_KEY, 16);
        memset(pk.hmac, 0, 32);
        memcpy(pk.hmac, MC_KEY, 16);
        sha256(MC_KEY, 16, dg);
        pk.hash = dg[0];
        snprintf(pk.name, sizeof(pk.name), "Public");
        for (int i = 0; i < mcChanN; i++) {
            for (int v = 0; v < 4; v++) {               // nazwa z # / bez #, sekret 16 B (+ zera) / 32 B
                const String nm = v < 2 ? mcChan[i] : mcChan[i].substring(1);
                uint8_t s[32];
                sha256((const uint8_t*)nm.c_str(), nm.length(), s);
                McKey& k = mcKeys[mcKeyN++];
                memcpy(k.aes, s, 16);
                memset(k.hmac, 0, 32);
                memcpy(k.hmac, s, (v & 1) ? 32 : 16);
                sha256(s, 16, dg);
                k.hash = dg[0];
                snprintf(k.name, sizeof(k.name), "%s", mcChan[i].c_str());
            }
        }
    }

    void loadMcChannels() {
        Preferences p;
        p.begin("mesh", true);
        String s = p.isKey("hch") ? p.getString("hch", "") : String("#polska,#test,#bot");    // meshcorepolska.org
        p.end();
        mcChanN = 0;
        while (s.length() && mcChanN < MC_CH_MAX) {
            const int k = s.indexOf(',');
            String one = k < 0 ? s : s.substring(0, k);
            s = k < 0 ? String("") : s.substring(k + 1);
            one.trim();
            if (one.length() > 1) mcChan[mcChanN++] = one;
        }
        buildMcKeys();
    }

    void saveMcChannels() {
        String s;
        for (int i = 0; i < mcChanN; i++) s += String(i ? "," : "") + mcChan[i];
        Preferences p;
        p.begin("mesh", false);
        p.putString("hch", s);
        p.end();
        buildMcKeys();
    }

    String mcHashName(const uint8_t* h, int hs) {       // hash przekaznika / wezla -> nazwa z ogloszen (jesli jednoznaczna)
        uint32_t want = 0;
        for (int i = 0; i < hs; i++) want = (want << 8) | h[i];
        int found = -1, cnt = 0;
        for (int i = 0; i < nodeN; i++)
            if (nodes[i].net == 1 && (nodes[i].id >> (8 * (4 - hs))) == want) {
                found = i;
                cnt++;
            }
        if (cnt == 1) return String(nodes[found].name);
        return hexBytes(h, hs);
    }

    // kanal grupowy: MAC, odszyfrowanie; zwraca indeks klucza (-1 = nieznany)
    int mcGroup(const uint8_t* p, int m, uint8_t* plain, int& plainN) {
        if (m < 3 + 16 || ((m - 3) % 16)) return -1;
        const uint8_t ch = p[0];
        const uint8_t* ct = p + 3;
        const int cl = m - 3;
        for (int k = 0; mcKeys && k < mcKeyN; k++) {
            if (mcKeys[k].hash != ch) continue;
            uint8_t mac[32];
            mbedtls_md_hmac(mbedtls_md_info_from_type(MBEDTLS_MD_SHA256), mcKeys[k].hmac, 32, ct, cl, mac);
            if (mac[0] != p[1] || mac[1] != p[2]) continue;
            const int ln = cl > 240 ? 240 : cl;
            mbedtls_aes_context a;
            mbedtls_aes_init(&a);
            mbedtls_aes_setkey_dec(&a, mcKeys[k].aes, 128);
            for (int o = 0; o + 16 <= ln; o += 16) mbedtls_aes_crypt_ecb(&a, MBEDTLS_AES_DECRYPT, ct + o, plain + o);
            mbedtls_aes_free(&a);
            plainN = ln;
            #ifdef DEV_DIAG
                if (k) Serial.printf("#MESHKANAL %s wariant %d\n", mcKeys[k].name, (k - 1) % 4);
            #endif
            return k;
        }
        return -1;
    }

    void decodeMc(const uint8_t* b, int n, float rssi, float snr, int c) {
        pktFrom = 0;
        if (n < 2) {
            logPkt(c, rssi, snr, "za krotki", "Ramka MeshCore krotsza niz 2 B.");
            return;
        }
        const uint8_t route = b[0] & 3, pt = (b[0] >> 2) & 15, ver = b[0] >> 6;
        int i = 1;
        String det = String(MC_PT[pt]) + ", " + MC_ROUTE[route] + (ver ? ", wersja " + String(ver + 1) : String(""));
        if (route == 0 || route == 3) {
            if (n < 6) {
                logPkt(c, rssi, snr, "uszkodzony naglowek", det);
                return;
            }
            det += "\nkody transportu " + hexBytes(b + 1, 4);
            i += 4;
        }
        if (i >= n) {
            logPkt(c, rssi, snr, "uszkodzony naglowek", det);
            return;
        }
        const uint8_t plb = b[i++];
        const int hc = plb & 0x3F, hs = (plb >> 6) + 1;
        if (hs == 4 || i + hc * hs > n) {
            logPkt(c, rssi, snr, "uszkodzona sciezka", det);
            return;
        }
        const uint8_t* path = b + i;
        i += hc * hs;
        const uint8_t* p = b + i;
        const int m = n - i;
        String via;
        if (hc) {
            String ph;
            for (int k = 0; k < hc; k++) {
                if (pt == 9) ph += String(k ? ", " : "") + String((int8_t)path[k] / 4.0f, 1);
                else ph += String(k ? " > " : "") + mcHashName(path + k * hs, hs);
            }
            det += pt == 9 ? "\nSNR na hopach (dB): " + ph : "\nprzez " + String(hc) + ": " + ph;
            via = " (przez " + String(hc) + ")";
        }
        det += "\n" + String(n) + " B";
        String sum;
        switch (pt) {
            case 4: {                                   // ADVERT
                if (m < 32 + 4 + 64 + 1) {
                    logPkt(c, rssi, snr, "ogloszenie za krotkie", det);
                    return;
                }
                const uint32_t id = ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
                MNode* nd = node(1, id);
                char oldName[25];
                memcpy(oldName, nd->name, sizeof(oldName));
                heard(nd, rssi, snr, c);
                pktFrom = id;
                nd->hash1 = p[0];
                nd->hops = (uint8_t)hc;
                const uint32_t ts = le32(p + 32);
                const uint8_t* a = p + 100;
                const int am = m - 100;
                const uint8_t fl = a[0];
                int k = 1;
                nd->type = fl & 0x0F;
                String pos;
                if ((fl & 0x10) && k + 8 <= am) {
                    const int32_t la = (int32_t)le32(a + k), lo = (int32_t)le32(a + k + 4);
                    if (la || lo) {
                        nd->lat = la * 10;              // 1e-6 -> 1e-7 st.
                        nd->lon = lo * 10;
                        nd->hasPos = true;
                        MAP_Utils::meshRefresh();
                        pos = String(la / 1e6, 5) + " " + String(lo / 1e6, 5);
                    }
                    k += 8;
                }
                if (fl & 0x20) k += 2;
                if (fl & 0x40) k += 2;
                if ((fl & 0x80) && k < am) clean(nd->name, sizeof(nd->name), a + k, am - k);
                snprintf(nd->sname, sizeof(nd->sname), "%.5s", nd->name);
                if (strcmp(oldName, nd->name)) nameChanged();
                if (nd->hasPos) histAdd(1, id, c, H_POS, rssi, snr, nd->lat, nd->lon, -32768);
                else histAdd(1, id, c, H_INFO, rssi, snr);
                const char* ty = MC_TYPE[nd->type <= 4 ? nd->type : 0];
                sum = String(nd->name) + ": OGLOSZENIE " + ty + via;
                det += "\nnazwa: " + String(nd->name) + "\ntyp: " + ty + (pos.length() ? "\npozycja: " + pos : String("")) +
                       (dateStr(ts).length() ? "\nczas wezla: " + dateStr(ts) : String("")) + "\nklucz: " + hexBytes(p, 8) + "...";
                break;
            }
            case 5: case 6: {                           // GRP_TXT / GRP_DATA
                uint8_t pl[240];
                int pn = 0;
                const int k = mcGroup(p, m, pl, pn);
                if (k < 0) {
                    sum = String(pt == 5 ? "kanal" : "dane kanalu") + " prywatny (hash " + String(m ? p[0] : 0) + ")" + via;
                    det += "\nkanal z nieznanym kluczem (hash " + String(m ? p[0] : 0) + ") - H dodaje kanal #nazwa";
                    break;
                }
                const String chn = String(mcKeys[k].name);
                if (pt == 6) {
                    sum = "dane kanalu " + chn + via;
                    det += "\nkanal " + chn + ": dane " + String(pn) + " B";
                    break;
                }
                const uint32_t ts = le32(pl);
                String s = cleanStr(pl + 5, pn - 5), who = "?";
                const int cc = s.indexOf(": ");
                if (cc > 0) {
                    who = s.substring(0, cc);
                    s = s.substring(cc + 2);
                }
                addMsg(1, c, 0, 0, who, String(""), chn, s, true, rssi);
                sum = who + " [" + chn + "]: " + s + via;
                det += "\nkanal " + chn + (dateStr(ts).length() ? ", czas nadawcy " + dateStr(ts) : String("")) + "\nod: " + who + "\n" + s;
                break;
            }
            case 0: case 1: case 2: case 8: {           // REQ / RESPONSE / TXT_MSG / PATH: hashe celu i nadawcy
                if (m < 2) {
                    sum = String(MC_PT[pt]) + via;
                    break;
                }
                const String dst = mcHashName(p, 1), src = mcHashName(p + 1, 1);
                sum = String(MC_PT[pt]) + " " + src + " > " + dst + via;
                det += "\nod " + src + " do " + dst + "\ntresc zaszyfrowana kluczem pary wezlow (" + String(m > 4 ? m - 4 : 0) + " B)";
                break;
            }
            case 7: {                                   // ANON_REQ
                const String dst = m >= 1 ? mcHashName(p, 1) : String("?");
                sum = "zapytanie anonimowe do " + dst + via;
                det += "\ndo " + dst + " (np. logowanie do pokoju / przekaznika), klucz chwilowy " + (m >= 33 ? hexBytes(p + 1, 6) + "..." : String("?"));
                break;
            }
            case 3:                                     // ACK
                sum = "potwierdzenie" + (m >= 4 ? " " + hexBytes(p, 4) : String("")) + via;
                det += "\npotwierdzenie odbioru (suma " + (m >= 4 ? hexBytes(p, 4) : String("?")) + ")";
                break;
            case 9: {                                   // TRACE
                String tr;
                for (int k = 9; k < m; k++) tr += String(k > 9 ? " > " : "") + mcHashName(p + k, 1);
                sum = "TRACE " + String(m > 9 ? m - 9 : 0) + " przekaznikow" + via;
                det += m >= 9 ? "\nznacznik " + hexBytes(p, 4) + (tr.length() ? "\nprzez: " + tr : String("")) : String("");
                break;
            }
            case 11:                                    // CONTROL
                sum = "sterowanie" + (m ? " typ " + hexBytes(p, 1) : String("")) + via;
                det += m ? "\nramka sterujaca, typ " + hexBytes(p, 1) : String("");
                break;
            default:
                sum = String(MC_PT[pt]) + " (" + String(m) + " B)" + via;
                break;
        }
        logPkt(c, rssi, snr, sum, det);
    }

    // ------------------------------------------------------------------ radio: AUTO / reczne, CAD, odbior

    bool     radioOk = false;
    int8_t   applied = -1;
    enum RS : uint8_t { R_IDLE, R_CONT, R_CAD, R_PRE, R_HDR, R_RX };
    enum Pur : uint8_t { P_MAIN, P_SEC, P_DISC, P_DWELL, P_PROBE, P_SCAN };
    RS       rs = R_IDLE;
    Pur      pur = P_MAIN;
    int8_t   curC = -1;
    int8_t   primary = -1;                              // odbior ciagly
    int8_t   secs[3];                                   // pozostale aktywne (krotkie CAD)
    int      secN = 0, secIdx = 0;
    uint16_t planVer = 0, contVer = 0;
    int8_t   dwellC = -1;
    uint32_t dwellEnd = 0;
    uint32_t secAt = 0, discAt = 0, planMs = 0, planChangeMs = 0;
    uint32_t deadline = 0, tDet = 0, pollMs = 0, busyUntil = 0, rsMs = 0;
    int      discNext = 0;
    bool     actDirty = false;
    uint8_t  cadSym = 0xFF, cadPeak = 0xFF, cadMin = 0xFF;   // DEV_DIAG #MESHCAD (0xFF = RadioLib)
    const RadioLibIrqFlags_t RX_IRQ = RADIOLIB_IRQ_RX_DEFAULT_FLAGS | (1UL << RADIOLIB_IRQ_PREAMBLE_DETECTED);
    const uint32_t ACTIVE_MS = 15UL * 60000UL, LEASE_MS = 5UL * 60000UL, DWELL_MS = 4000;
    // ENERGIA (20.11, test: slepe CAD nie lapaly krotkich ramek ShortFast / MC SF6): radio stoi na glownym presecie
    // (bez zadnego: na ShortFast) i co ~3 ms mierzy RSSI w swoim pasmie (EU 250 kHz = wszystkie presety obu sieci).
    // Sygnal ponad szum bez preambuly glownego (5 jego symboli) = obcy -> szybkie CAD pozostalych presetow od
    // najkrotszej preambuly (dodatkowe najpierw), wykrycie = odbior; poszukiwany bez preambuly = wsluchanie 6 s.
    const float  EN_DB = 8.0f;
    float    nfDb = -100.0f;                            // szum: minimum z powolnym wzrostem (~3 dB/s)
    uint32_t enStart = 0, enHold = 0, rssiMs = 0;
    int8_t   probeList[CAND_MAX];
    int      probeN = 0, probeIdx = 0;
    uint32_t probeEnd = 0, stEnergy = 0;
    const uint16_t IRQ_PRE = RADIOLIB_SX126X_IRQ_PREAMBLE_DETECTED, IRQ_HV = RADIOLIB_SX126X_IRQ_HEADER_VALID,
                   IRQ_HE = RADIOLIB_SX126X_IRQ_HEADER_ERR;

    struct CStat {
        uint32_t cad, hit, ok, crc, dwell;
        uint32_t activeUntil, backoffUntil, rateMs, winStart;
        float    rate;                                  // ramki (zanikanie 5 min)
        uint16_t backoffS;
        uint8_t  winHits;
        uint32_t lastOkOp;
    };
    CStat    cst[CAND_MAX];

    float symMs(const RCfg& c) { return (float)(1UL << c.sf) / c.bw; }
    uint32_t winMs(const RCfg& c) { const uint32_t w = (uint32_t)(6.0f * symMs(c) + 3.0f); return w < 15 ? 15 : w; }
    uint32_t hdrMs(const RCfg& c) { return (uint32_t)((c.pre + 12) * symMs(c)) + 30; }
    uint32_t cadMs(const RCfg& c) { return (uint32_t)(4.0f * symMs(c)) + 7; }

    uint32_t maxAirMs(const RCfg& c) {                  // ramka 255 B przy CR 4/8 (najdluzsza)
        const float ts = symMs(c);
        const int de = ts > 16.0f ? 1 : 0;
        const int ps = 8 + (int)ceilf((8.0f * 255 - 4 * c.sf + 44) / (4.0f * (c.sf - 2 * de))) * 8;
        return (uint32_t)((c.pre + 4.25f + ps) * ts) + 60;
    }

    bool candActive(int c, uint32_t now) { return (int32_t)(cst[c].activeUntil - now) > 0; }

    float rateNow(int c, uint32_t now) { return cst[c].rate * expf(-(float)(now - cst[c].rateMs) / 300000.0f); }

    void apply(int c) {
        if (applied == c) return;
        const RCfg& r = cand[c].c;
        const RCfg* o = applied >= 0 ? &cand[applied].c : nullptr;
        radio.standby();
        if (!o || o->mhz != r.mhz) radio.setFrequency(r.mhz);   // kalibracja obrazu tylko przy duzej zmianie (RadioLib)
        if (!o || o->bw != r.bw) radio.setBandwidth(r.bw);
        if (!o || o->sf != r.sf) radio.setSpreadingFactor(r.sf);
        if (!o || o->sync != r.sync) radio.setSyncWord(r.sync);
        if (!o || o->pre != r.pre) radio.setPreambleLength(r.pre);
        applied = (int8_t)c;
    }

    void plan() {                                       // glowny (odbior ciagly) + dodatkowe (CAD)
        int8_t p = -1, s[3];
        int n = 0;
        const uint32_t now = millis();
        if (listen == 1) {
            p = (int8_t)candMt(mtPre);
        } else if (listen == 2) {
            p = (int8_t)candMc(mcPre);
        } else if (listen == 3) {
            p = (int8_t)candMt(mtPre);
            s[n++] = (int8_t)candMc(mcPre);
        } else {
            int8_t act[CAND_MAX];
            int an = 0;
            for (int c = 0; c < candN; c++) if (candActive(c, now)) act[an++] = (int8_t)c;
            for (int a = 1; a < an; a++) {              // od najczestszych ramek
                const int8_t v = act[a];
                int b = a - 1;
                while (b >= 0 && rateNow(act[b], now) < rateNow(v, now)) {
                    act[b + 1] = act[b];
                    b--;
                }
                act[b + 1] = v;
            }
            if (an) {
                p = act[0];
                if (primary >= 0 && candActive(primary, now) && rateNow(primary, now) * 1.5f >= rateNow(act[0], now)) p = primary;
                for (int i = 0; i < an && n < 3; i++) if (act[i] != p) s[n++] = act[i];
            }
        }
        bool same = p == primary && n == secN;
        for (int i = 0; same && i < n; i++) {
            bool f = false;
            for (int j = 0; j < secN; j++) if (secs[j] == s[i]) f = true;
            same = f;
        }
        if (same) return;
        primary = p;
        secN = n;
        for (int i = 0; i < n; i++) secs[i] = s[i];
        secIdx = 0;
        planVer++;
        planChangeMs = now;
        uiDirty = true;
        #ifdef DEV_DIAG
            Serial.printf("#MESHPLAN glowny=%s dodatkowe=%d\n", primary >= 0 ? candName(primary).c_str() : "-", secN);
        #endif
    }

    uint32_t secInterval() {                            // CAD dodatkowych: ~3/4 preambuly najkrotszej (30-400 ms)
        uint32_t best = 400;
        for (int i = 0; i < secN; i++) {
            const RCfg& r = cand[secs[i]].c;
            int32_t g = (int32_t)(0.75f * r.pre * symMs(r)) - (int32_t)cadMs(r);
            if (g < 250) g = 250;                       // slabe ramki (pod progiem energii); reszte lapie energia
            if ((uint32_t)g < best) best = (uint32_t)g;
        }
        best /= (uint32_t)(secN ? secN : 1);
        return best < 100 ? 100 : best;
    }

    // AUTO v3 (20.11 noc, test m8: wsluchiwanie po trafieniach CAD przy silnym sygnale lapalo zle presety):
    // - bez glownego: SKAN - odbior ciagly 4 s na kazdym kandydacie po kolei (od ShortFast); obcy sygnal (energia)
    //   + CAD innego presetu = skok skanu na niego. Preset aktywny dopiero po dobrej ramce (CRC).
    // - z glownym: odbior ciagly glownego; energia -> CAD dodatkowych, potem pozostalych; trafienie pozostalego bez
    //   preambuly = tylko podpowiedz (3 w 2 min = wsluchanie 4 s); co 3 min (po 10 min co 10 min) krotki skan
    //   (1,5 s na kandydata) pozostalych presetow.
    const uint32_t T_SCAN = 4000, T_SCAN_SHORT = 1500;
    int8_t   scanC = -1;
    uint32_t scanEnd = 0, scanAt = 0, startMs = 0;
    int      scanNext = 0, scanLeft = 0;
    Pur      probeFrom = P_MAIN;
    uint32_t scanStepMs(int c);                         // (nizej, przy zapisie aktywnych)

    uint32_t discGap() { return millis() - startMs < 600000UL ? 1500 : 4000; }  // slepe CAD (podpowiedzi) przy glownym
    uint32_t scanPeriod() { return millis() - startMs < 600000UL ? 180000UL : 600000UL; }

    int monitorCand() { return candMt(MT_SHORTFAST); }

    uint32_t graceMs(const RCfg& c) {                   // czas na preambule biezacego, zanim sygnal uznam za obcy
        const uint32_t g = (uint32_t)(5.0f * symMs(c));
        return g < 4 ? 4 : g;
    }

    bool planned(int c) {
        if (c == primary) return true;
        for (int i = 0; i < secN; i++) if (secs[i] == c) return true;
        return false;
    }

    int pickDisc() {
        for (int k = 0; k < candN; k++) {
            const int c = (discNext + k) % candN;
            if (planned(c) || c == curC) continue;
            discNext = (c + 1) % candN;
            return c;
        }
        return -1;
    }

    int pickScan() {
        for (int k = 0; k < candN; k++) {
            const int c = (scanNext + k) % candN;
            if (planned(c)) continue;
            scanNext = (c + 1) % candN;
            return c;
        }
        return -1;
    }

    int unplannedN() {
        int n = 0;
        for (int c = 0; c < candN; c++) if (!planned(c)) n++;
        return n;
    }

    bool scanning() { return listen == 0 && (primary < 0 || scanLeft > 0); }

    void hitNote(int c) {
        CStat& s = cst[c];
        s.hit++;
        const uint32_t now = millis();
        if (now - s.winStart > 120000UL) {
            s.winStart = now;
            s.winHits = 0;
        }
        if (s.winHits < 255) s.winHits++;
    }

    bool dwellOk(int c) {                               // podpowiedzi: 3 trafienia w 2 min i nie po nieudanym
        if ((int32_t)(cst[c].backoffUntil - millis()) > 0) return false;
        return cst[c].winHits >= 3;
    }

    void backoffC(int c) {
        CStat& s = cst[c];
        s.backoffS = s.backoffS ? (s.backoffS >= 150 ? 300 : s.backoffS * 2) : 20;
        s.backoffUntil = millis() + s.backoffS * 1000UL;
        s.winHits = 0;
        #ifdef DEV_DIAG
            Serial.printf("#MESHDBG %s wsluchanie bez ramki, przerwa %u s\n", candName(c).c_str(), (unsigned)s.backoffS);
        #endif
    }

    void markOk(int c) {
        CStat& s = cst[c];
        const uint32_t now = millis();
        const bool was = candActive(c, now);
        s.ok++;
        s.rate = rateNow(c, now) + 1.0f;
        s.rateMs = now;
        s.activeUntil = now + ACTIVE_MS;
        s.backoffS = 0;
        s.backoffUntil = 0;
        s.lastOkOp = opNow();
        if (!was) {
            actDirty = true;
            if (listen == 0) plan();
        }
    }

    bool readPacket(int c) {
        uint8_t b[256];
        size_t n = radio.getPacketLength();
        if (n > 255) n = 255;
        const int16_t s = radio.readData(b, n);
        const float rssi = radio.getRSSI(), snr = radio.getSNR();
        if (s == RADIOLIB_ERR_CRC_MISMATCH) {
            cst[c].crc++;
            pktFrom = 0;
            logPkt(c, rssi, snr, "blad CRC (" + String((int)n) + " B)", "Ramka z bledem sumy kontrolnej - pominieta.");
            return false;
        }
        if (s != RADIOLIB_ERR_NONE || !n) return false;
        markOk(c);
        if (cand[c].net == 0) decodeMt(b, (int)n, rssi, snr, c);
        else decodeMc(b, (int)n, rssi, snr, c);
        return true;
    }

    void contStart(int c, Pur p) {                      // odbior ciagly
        apply(c);
        radio.startReceive(RADIOLIB_SX126X_RX_TIMEOUT_INF, RX_IRQ, RADIOLIB_IRQ_RX_DEFAULT_MASK, 0);
        curC = (int8_t)c;
        pur = p;
        rs = R_CONT;
        contVer = planVer;
        busyUntil = 0;
        enStart = 0;
        pollMs = rsMs = millis();
    }

    void cadStart(int c, Pur p) {                       // CAD; wykrycie = radio samo przechodzi w odbior
        apply(c);
        ChannelScanConfig_t s;
        s.cad.symNum   = cadSym;
        s.cad.detPeak  = cadPeak;
        s.cad.detMin   = cadMin;
        s.cad.exitMode = RADIOLIB_SX126X_CAD_GOTO_RX;
        s.cad.timeout  = 3000000;                       // limit odbioru 3 s (ramke i tak trzyma naglowek)
        s.cad.irqFlags = RADIOLIB_IRQ_CAD_DEFAULT_FLAGS | RX_IRQ;
        s.cad.irqMask  = (1UL << RADIOLIB_IRQ_CAD_DONE) | (1UL << RADIOLIB_IRQ_RX_DONE);
        radio.startChannelScan(s);
        cst[c].cad++;
        curC = (int8_t)c;
        pur = p;
        rs = R_CAD;
        rsMs = millis();
    }

    void toIdle() {
        radio.standby();
        rs = R_IDLE;
    }

    bool probeStart(uint32_t now) {                     // obcy sygnal: CAD presetow, glowny/dodatkowe najpierw, krotkie preambuly
        int8_t tmp[CAND_MAX];
        float key[CAND_MAX];
        int n = 0;
        for (int c = 0; c < candN; c++) {
            if (c == curC) continue;
            const bool pl = planned(c);
            if (!pl && listen != 0) continue;           // reczne: tylko wybrane presety
            if (!pl && pur == P_MAIN && (int32_t)(cst[c].backoffUntil - now) > 0) continue;
            const RCfg& r = cand[c].c;
            if (cadMs(r) > 80) continue;                // LongSlow: CAD za dlugi (tylko skan)
            tmp[n] = (int8_t)c;
            key[n] = (c == primary ? -2000.0f : (pl ? -1000.0f : 0.0f)) + r.pre * symMs(r);
            n++;
        }
        for (int a = 1; a < n; a++) {
            const int8_t tv = tmp[a];
            const float kv = key[a];
            int b = a - 1;
            while (b >= 0 && key[b] > kv) {
                tmp[b + 1] = tmp[b];
                key[b + 1] = key[b];
                b--;
            }
            tmp[b + 1] = tv;
            key[b + 1] = kv;
        }
        probeN = n;
        for (int i = 0; i < n; i++) probeList[i] = tmp[i];
        if (!probeN) return false;
        stEnergy++;
        probeFrom = pur;
        probeIdx = 0;
        probeEnd = now + 150;
        cadStart(probeList[0], P_PROBE);
        return true;
    }

    void radioStep() {
        if (!radioOk) return;
        const uint32_t now = millis();
        if (now - planMs > 1000) {                      // wygasanie aktywnych presetow
            planMs = now;
            plan();
        }
        switch (rs) {
            case R_IDLE:
                if (dwellC >= 0 && (int32_t)(dwellEnd - now) > 0) {
                    contStart(dwellC, P_DWELL);
                } else if (scanning()) {                // skan presetow (bez glownego / okresowy)
                    if (scanC < 0 || planned(scanC) || (int32_t)(now - scanEnd) >= 0) {
                        const int sc = pickScan();
                        if (primary >= 0 && scanLeft > 0) scanLeft--;
                        scanC = (int8_t)sc;
                        scanEnd = now + (scanC >= 0 ? scanStepMs(scanC) : T_SCAN);
                    }
                    if (scanC >= 0) {
                        contStart(scanC, P_SCAN);
                    } else if (primary >= 0) {
                        scanLeft = 0;
                        contStart(primary, P_MAIN);
                    }
                } else if (primary >= 0) {
                    contStart(primary, P_MAIN);
                }
                break;

            case R_CONT: {
                if (digitalRead(RADIO_DIO1_PIN) == HIGH) {      // ramka (radio slucha dalej)
                    const bool ok = readPacket(curC);
                    busyUntil = 0;
                    if (ok && pur == P_DWELL) {             // poszukiwany preset potwierdzony
                        dwellC = -1;
                        toIdle();
                    }
                    break;
                }
                if (now - pollMs >= 3) {                    // ramka w toku? (nie przerywac)
                    pollMs = now;
                    const uint32_t irq = radio.getIrqFlags();
                    if (irq & IRQ_HE) {
                        busyUntil = 0;
                        radio.clearIrqStatus(IRQ_PRE | IRQ_HV | IRQ_HE);
                    } else if (irq & IRQ_HV) {
                        busyUntil = now + maxAirMs(cand[curC].c);
                        radio.clearIrqStatus(IRQ_PRE | IRQ_HV);
                    } else if (irq & IRQ_PRE) {
                        if ((int32_t)(busyUntil - now) <= 0) busyUntil = now + hdrMs(cand[curC].c);
                        radio.clearIrqStatus(IRQ_PRE);
                    }
                }
                if ((int32_t)(busyUntil - now) > 0) break;
                if (pur == P_DWELL) {
                    if ((int32_t)(now - dwellEnd) >= 0) {
                        backoffC(curC);
                        dwellC = -1;
                        toIdle();
                    }
                    break;
                }
                if (pur == P_SCAN && (int32_t)(now - scanEnd) >= 0) {
                    toIdle();
                    break;
                }
                if (contVer != planVer) {
                    toIdle();
                    break;
                }
                if (now - rssiMs >= 3 && now - rsMs > 8) {      // energia w pasmie: obcy sygnal?
                    rssiMs = now;
                    const float r = radio.getRSSI(false);
                    if (r < nfDb) nfDb = r;
                    else nfDb += 0.01f;
                    if (r <= nfDb + EN_DB) {
                        enStart = 0;
                    } else if ((int32_t)(now - enHold) >= 0 && (secN || listen == 0)) {
                        if (!enStart) {
                            enStart = now;
                        } else if (now - enStart >= graceMs(cand[curC].c)) {
                            enStart = 0;
                            enHold = now + 200;
                            #ifdef DEV_DIAG
                                Serial.printf("#MESHDBG energia %.0f dBm (szum %.0f) na %s\n", r, nfDb, candTag(curC));
                            #endif
                            if (probeStart(now)) break;
                        }
                    }
                }
                if (pur != P_MAIN) break;
                if (secN && (int32_t)(now - secAt) >= 0) {
                    const int sc = secs[secIdx % secN];
                    secIdx++;
                    secAt = now + secInterval();
                    cadStart(sc, P_SEC);
                    break;
                }
                if (listen == 0 && (int32_t)(now - scanAt) >= 0) {     // okresowy skan pozostalych presetow
                    scanAt = now + scanPeriod();
                    scanLeft = unplannedN();
                    scanC = -1;
                    if (scanLeft) {
                        #ifdef DEV_DIAG
                            Serial.printf("#MESHDBG skan okresowy %d presetow\n", scanLeft);
                        #endif
                        toIdle();
                        break;
                    }
                }
                if (listen == 0 && (int32_t)(now - discAt) >= 0) {
                    discAt = now + discGap();
                    const int d = pickDisc();
                    if (d >= 0) cadStart(d, P_DISC);
                }
                break;
            }

            case R_CAD: {
                if (digitalRead(RADIO_DIO1_PIN) != HIGH) {
                    if (now - rsMs > cadMs(cand[curC].c) + 150) toIdle();     // CAD bez odpowiedzi
                    break;
                }
                const uint32_t irq = radio.getIrqFlags();
                if (!(irq & RADIOLIB_SX126X_IRQ_CAD_DETECTED)) {
                    if (pur == P_PROBE && ++probeIdx < probeN && (int32_t)(probeEnd - now) > 0) {
                        cadStart(probeList[probeIdx], P_PROBE);    // nastepny preset z listy po energii
                        break;
                    }
                    if (pur == P_PROBE) enHold = now + 200;
                    rs = R_IDLE;                            // cisza (radio samo w STDBY)
                    break;
                }
                hitNote(curC);
                radio.clearIrqStatus(RADIOLIB_SX126X_IRQ_CAD_DONE | RADIOLIB_SX126X_IRQ_CAD_DETECTED);
                rs = R_PRE;                                 // radio juz odbiera: preambula tego presetu?
                tDet = pollMs = now;
                deadline = now + winMs(cand[curC].c);
                break;
            }

            default: {                                      // R_PRE / R_HDR / R_RX po wykryciu
                if (digitalRead(RADIO_DIO1_PIN) == HIGH) {
                    #ifdef DEV_DIAG
                        Serial.printf("#MESHDBG %s ramka po %lu ms od CAD\n", candTag(curC), (unsigned long)(now - tDet));
                    #endif
                    readPacket(curC);
                    if (pur == P_PROBE) enHold = now + 100;
                    toIdle();
                    break;
                }
                const char* why = nullptr;
                if (rs != R_RX && now - pollMs >= 3) {
                    pollMs = now;
                    const uint32_t irq = radio.getIrqFlags();
                    if (irq & IRQ_HE) {
                        why = "blad naglowka";
                    } else if (irq & IRQ_HV) {
                        rs = R_RX;
                        deadline = now + maxAirMs(cand[curC].c);
                        break;
                    } else if (rs == R_PRE && (irq & IRQ_PRE)) {
                        #ifdef DEV_DIAG
                            Serial.printf("#MESHDBG %s preambula po %lu ms od CAD\n", candTag(curC), (unsigned long)(now - tDet));
                        #endif
                        rs = R_HDR;
                        deadline = now + hdrMs(cand[curC].c);
                        break;
                    }
                }
                if (!why && (int32_t)(now - deadline) > 0) {
                    if (pur == P_PROBE) enHold = now + 200;
                    if (rs == R_PRE && !planned(curC) && (pur == P_PROBE || pur == P_DISC)) {
                        if (pur == P_PROBE && probeFrom == P_SCAN) {    // skan: skok na ten preset
                            scanC = curC;
                            scanEnd = now + scanStepMs(curC);
                            #ifdef DEV_DIAG
                                Serial.printf("#MESHDBG skan skacze na %s\n", candName(curC).c_str());
                            #endif
                            toIdle();
                            break;
                        }
                        if (dwellOk(curC)) {                    // 3 podpowiedzi w 2 min: wsluchanie 4 s
                            dwellC = curC;
                            dwellEnd = now + DWELL_MS;
                            cst[curC].dwell++;
                            #ifdef DEV_DIAG
                                Serial.printf("#MESHDBG %s wsluchanie %u ms\n", candName(curC).c_str(), (unsigned)DWELL_MS);
                            #endif
                            toIdle();
                            break;
                        }
                    }
                    why = rs == R_PRE ? "bez preambuly" : (rs == R_HDR ? "bez naglowka" : "ramka nie doszla");
                }
                if (why) {
                    #ifdef DEV_DIAG
                        Serial.printf("#MESHDBG %s %s po %lu ms od CAD\n", candTag(curC), why, (unsigned long)(now - tDet));
                    #endif
                    toIdle();
                }
                break;
            }
        }
    }

    bool radioBusy() { return rs == R_PRE || rs == R_HDR || rs == R_RX || (rs == R_CONT && (int32_t)(busyUntil - millis()) > 0); }

    uint32_t everMask = 0;                              // presety kiedykolwiek potwierdzone (NVS "byl") - dluzszy skan

    uint32_t scanStepMs(int c) {                        // skan: znane (kiedys potwierdzone, ShortFast) 8 s, reszta 4 s
        if (primary >= 0) return T_SCAN_SHORT;
        return ((everMask >> c) & 1) || c == monitorCand() ? 8000UL : T_SCAN;
    }

    void seedActive() {                                 // AUTO: presety z poprzedniego razu (5 min na potwierdzenie)
        Preferences p;
        p.begin("mesh", true);
        const bool has = p.isKey("akt");
        uint32_t m = p.getUInt("akt", 0);
        everMask = p.getUInt("byl", 0);
        p.end();
        if (!has) m = 1UL << candMt(MT_SHORTFAST);    // 20.11 uzytkownik: "u nas na slasku mt chodzi na sf"
        const uint32_t now = millis();
        for (int c = 0; c < candN; c++)
            if (m & (1UL << c)) {
                cst[c].activeUntil = now + LEASE_MS;
                cst[c].rate = 0.5f;
                cst[c].rateMs = now;
            }
    }

    void saveActive() {
        uint32_t m = 0;
        const uint32_t now = millis();
        for (int c = 0; c < candN; c++) if (candActive(c, now)) m |= 1UL << c;
        everMask |= m;
        Preferences p;
        p.begin("mesh", false);
        p.putUInt("akt", m);
        p.putUInt("byl", everMask);
        p.end();
        actDirty = false;
    }

    bool radioStart() {
        buildCands();
        const int c0 = listen == 2 ? candMc(mcPre) : candMt(mtPre);
        const RCfg& c = cand[c0].c;
        const int16_t s = radio.begin(c.mhz, c.bw, c.sf, 5, c.sync, 10, c.pre, RADIO_TCXO_VOLTAGE);
        if (s != RADIOLIB_ERR_NONE) {
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_ERROR, "MESH", "radio LoRa blad %d", (int)s);
            LoRa_Utils::setup();
            return false;
        }
        radio.setDio2AsRfSwitch(true);
        radio.setRxBoostedGainMode(true);
        radio.setCRC(true);
        applied = (int8_t)c0;
        rs = R_IDLE;
        radioOk = true;
        primary = -1;
        secN = 0;
        dwellC = -1;
        startMs = millis();
        scanAt = startMs + 60000UL;
        scanNext = monitorCand();
        scanC = -1;
        scanLeft = 0;
        plan();
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "MESH", "tryb %s, glowny %s, kandydatow %d", LISTEN_N[listen],
                   primary >= 0 ? candName(primary).c_str() : "-", candN);
        return true;
    }

    void retune() {                                     // zmiana trybu / presetu / regionu
        if (!radioOk) return;
        buildCands();
        applied = -1;
        radio.standby();
        radio.setFrequency(cand[listen == 2 ? candMc(mcPre) : candMt(mtPre)].c.mhz);  // kalibracja obrazu przy zmianie pasma
        rs = R_IDLE;
        dwellC = -1;
        scanC = -1;
        scanLeft = 0;
        plan();
    }

    // ------------------------------------------------------------------ zapis listy (SPIFFS)

    struct FHdr { char magic[4]; uint16_t ver, nsz, msz, pad; uint16_t nodeN, msgN; };

    // 21.11 (uzytkownik: "wyjscie z meshtastic trwa kilka sekund"): zapis listy (~45 KB) i historii (~40 KB, 1500 malych
    // zapisow) trwal 2-3 s - blokowal wyjscie z MESH, a co 10 min odbior. Teraz obraz w PSRAM i zapis w tle (rdzen 0),
    // przez plik tymczasowy: wylaczenie w trakcie zapisu zostawia poprzednia liste.
    const char*   FILE_NT = "/mesh.tmp";
    const char*   FILE_H = "/meshh.bin";
    const char*   FILE_HT = "/meshh.tmp";
    uint8_t*      svN = nullptr;
    uint8_t*      svH = nullptr;
    size_t        svNLen = 0, svHLen = 0;
    volatile bool svBusy = false;

    bool writeAtomic(const char* path, const char* tmp, const uint8_t* b, size_t n) {
        if (!fsWriteChecked(SPIFFS, tmp, b, n, 3, nullptr, 4)) {   // 23.11: z kontrola rozmiaru, paczki z przerwa
            SPIFFS.remove(tmp);
            return false;
        }
        SPIFFS.remove(path);
        return SPIFFS.rename(tmp, path);
    }

    void svWrite() {
        bool ok = writeAtomic(FILE_N, FILE_NT, svN, svNLen);
        if (svHLen) ok = writeAtomic(FILE_H, FILE_HT, svH, svHLen) && ok;
        if (!ok) dataDirty = true;                      // brak miejsca / blad: nastepna proba za 10 min albo przy wyjsciu
    }

    void svTask(void*) {
        svWrite();
        svBusy = false;
        vTaskDelete(nullptr);
    }

    void svWait() {                                     // przed czyszczeniem listy / zapisem natychmiastowym
        const uint32_t t0 = millis();
        while (svBusy && millis() - t0 < 8000) delay(5);
    }

    const char* pickFile(const char* path, const char* tmp) {   // zanik zasilania miedzy usunieciem a zmiana nazwy
        if (SPIFFS.exists(path)) return path;
        return SPIFFS.exists(tmp) ? tmp : nullptr;
    }

    void loadHist() {
        const char* hp = pickFile(FILE_H, FILE_HT);
        if (!hp) return;
        File f = SPIFFS.open(hp, FILE_READ);
        if (!f) return;
        uint32_t hdr[2];
        if (f.read((uint8_t*)hdr, sizeof(hdr)) == sizeof(hdr) && hdr[0] == 0x48535431UL && (hdr[1] >> 16) == sizeof(HEv)) {
            const int n = (int)(hdr[1] & 0xFFFF);
            for (int k = 0; k < n && k < HIST_MAX; k++) {
                if (f.read((uint8_t*)&hist[histHead], sizeof(HEv)) != sizeof(HEv)) break;
                const HEv& e = hist[histHead];
                if (e.net > 1 || e.type > H_INFO || e.cand >= CAND_MAX) continue;      // 21.11: uszkodzone pomijane
                histHead = (histHead + 1) % HIST_MAX;
                if (histN < HIST_MAX) histN++;
            }
        }
        f.close();
    }

    void save(bool background = true) {
        if (!nodes || (!nodeN && !msgN)) return;
        if (svBusy) {
            if (background) return;                     // poprzedni zapis jeszcze trwa - zmiany pojda nastepnym razem
            svWait();
        }
        if (!svN) svN = (uint8_t*)heap_caps_malloc(sizeof(FHdr) + sizeof(MNode) * NODE_MAX + sizeof(MMsg) * MSG_MAX,
                                                   MALLOC_CAP_SPIRAM);
        if (!svH) svH = (uint8_t*)heap_caps_malloc(8 + sizeof(HEv) * HIST_SAVE, MALLOC_CAP_SPIRAM);
        if (!svN || !svH) return;
        FHdr h = {{'M', 'E', 'S', 'H'}, 2, (uint16_t)sizeof(MNode), (uint16_t)sizeof(MMsg), 0, (uint16_t)nodeN, (uint16_t)msgN};
        size_t o = 0;
        memcpy(svN + o, &h, sizeof(h));
        o += sizeof(h);
        memcpy(svN + o, nodes, sizeof(MNode) * nodeN);
        o += sizeof(MNode) * nodeN;
        memcpy(svN + o, msgs, sizeof(MMsg) * msgN);
        o += sizeof(MMsg) * msgN;
        svNLen = o;
        svHLen = 0;                                     // historia: ostatnie HIST_SAVE zdarzen, gdy na SPIFFS jest miejsce
        if (hist && histN) {
            const int n = histN < HIST_SAVE ? histN : HIST_SAVE;
            if (SPIFFS.totalBytes() - SPIFFS.usedBytes() >= (size_t)(n * sizeof(HEv) + 120000)) {
                const uint32_t hdr[2] = {0x48535431UL, (uint32_t)(sizeof(HEv) << 16 | n)};
                memcpy(svH, hdr, sizeof(hdr));
                for (int k = 0; k < n; k++)             // od najstarszego z zapisywanych
                    memcpy(svH + 8 + k * sizeof(HEv), &hist[(histHead - n + k + HIST_MAX) % HIST_MAX], sizeof(HEv));
                svHLen = 8 + n * sizeof(HEv);
            }
        }
        MAP_Utils::opSave();                            // 20.11: czas pracy razem z lista (w MESH mapa go nie zapisuje)
        dataDirty = false;
        nameSaveAt = 0;
        saveMs = millis();
        svBusy = true;
        if (background && xTaskCreatePinnedToCore(svTask, "meshsave", 4096, nullptr, 1, nullptr, g_saveCore) == pdPASS) return;
        svWrite();
        svBusy = false;
    }

    // 21.11 (uzytkownik: "BLAD NA EKRANIE MESH BRAK MAPY"): na TKN-6 w liscie wezlow 100 rekordow (49-148) bylo trescia
    // wiadomosci (smieci: temperatury 2921 C, pozycje poza Ziemia -> mapa MESH czarna). Kazdy rekord z pliku sprawdzany,
    // zly odpada (dobre zostaja), po czyszczeniu zapis.
    bool strOk(const char* s, int cap) {                // tekst z zerem w buforze, same znaki drukowalne
        for (int i = 0; i < cap; i++) {
            if (!s[i]) return true;
            if ((uint8_t)s[i] < 32 || (uint8_t)s[i] > 126) return false;
        }
        return false;
    }

    bool nodeOk(const MNode& n) {
        if (n.net > 1 || n.cand >= CAND_MAX || (n.hops > 64 && n.hops != 0xFF)) return false;
        if ((n.net == 0) != (n.cand < MT_PRE_N)) return false;      // MT tylko z presetu MT, MC tylko z MC
        if (n.temp10 != INT16_MIN && (n.temp10 < -600 || n.temp10 > 1000)) return false;
        if (!strOk(n.name, sizeof(n.name)) || !strOk(n.sname, sizeof(n.sname))) return false;
        if (n.rssi > 20 || n.rssi < -200 || n.batt < -1 || n.batt > 101 || (uint8_t)n.hasPos > 1) return false;
        if (n.hasPos && (n.lat > 900000000 || n.lat < -900000000 || n.lon > 1800000000 || n.lon < -1800000000)) return false;
        return n.id != 0;
    }

    bool msgOk(const MMsg& m) {
        return m.net <= 1 && m.cand < CAND_MAX && (m.net == 0) == (m.cand < MT_PRE_N) && (uint8_t)m.toAll <= 1 &&
               strOk(m.who, sizeof(m.who)) &&
               strOk(m.toName, sizeof(m.toName)) && strOk(m.chan, sizeof(m.chan)) && strOk(m.text, sizeof(m.text));
    }

    int badNodes = 0, badMsgs = 0;                      // odrzucone przy ostatnim wczytaniu (#MESH)

    void load() {
        const char* np = pickFile(FILE_N, FILE_NT);
        if (!np) return;
        File f = SPIFFS.open(np, FILE_READ);
        if (!f) return;
        FHdr h;
        if (f.read((uint8_t*)&h, sizeof(h)) == sizeof(h) && !memcmp(h.magic, "MESH", 4) && h.ver == 2 &&
            h.nsz == sizeof(MNode) && (h.msz == sizeof(MMsg) || h.msz == offsetof(MMsg, pid)) && h.nodeN <= NODE_MAX &&
            h.msgN <= MSG_MAX) {
            const int rn = f.read((uint8_t*)nodes, sizeof(MNode) * h.nodeN) / sizeof(MNode);
            nodeN = 0;
            badNodes = 0;
            for (int i = 0; i < rn; i++) {              // 21.11: tylko poprawne rekordy
                if (!nodeOk(nodes[i])) {
                    badNodes++;
                    continue;
                }
                if (nodeN != i) nodes[nodeN] = nodes[i];
                nodeN++;
            }
            msgN = 0;                                   // rekord po rekordzie: plik sprzed 21.11 ma wiadomosci bez pid
            badMsgs = 0;
            for (int i = 0; i < h.msgN; i++) {
                memset(&msgs[msgN], 0, sizeof(MMsg));
                if (f.read((uint8_t*)&msgs[msgN], h.msz) != h.msz) break;
                if (!msgOk(msgs[msgN])) {
                    badMsgs++;
                    continue;
                }
                msgN++;
            }
            if (badNodes || badMsgs) {
                dataDirty = true;                       // zapis oczyszczonej listy
                logger.log(logging::LoggerLevel::LOGGER_LEVEL_WARN, "MESH", "uszkodzone wpisy odrzucone: wezly %d, wiadomosci %d",
                           badNodes, badMsgs);
            }
        }
        f.close();
    }

    bool ensureData() {                                 // lista z pliku (tez dla zwyklej mapy - warstwa wezlow)
        if (dataLoaded) return nodes != nullptr;
        if (!alloc()) return false;
        load();
        loadHist();
        uint32_t mx = 0;                                // 20.11: po restarcie czas pracy bywal za "seen" (wiek "0s")
        for (int i = 0; i < nodeN; i++)
            if (nodes[i].seen > mx) mx = nodes[i].seen;
        for (int i = 0; i < msgN; i++)
            if (msgs[i].seen > mx) mx = msgs[i].seen;
        for (int k = 0; k < histN; k++)
            if (hist[k].seen > mx) mx = hist[k].seen;
        int near = 0;                                   // >= 5 wezlow z ostatniej godziny = czas pewny (nie jeden zly wpis)
        for (int i = 0; i < nodeN; i++)
            if (nodes[i].seen + 3600UL >= mx) near++;
        MAP_Utils::opAtLeast(mx, near >= 5 ? 7UL * 86400UL : 900UL);   // czas pracy nie zapisywal sie w trybach radia
        dataLoaded = true;
        return true;
    }

    // ------------------------------------------------------------------ ekran

    enum View : uint8_t { V_NODES, V_MSGS, V_PKTS, V_PRESETS };
    enum Scr : uint8_t { S_LIST, S_DETAIL, S_MAP, S_INFO, S_ASK, S_INPUT };
    Scr      mapBack = S_LIST;                          // 21.11: Q z mapy wraca tam, skad ja otwarto (szczegoly / lista)
    bool     active = false, startReq = false;
    View     view = V_NODES;
    Scr      scr = S_LIST;
    bool textEntry() { return scr == S_INPUT; }                                    // 29.11: Kulka "tylko pisanie"
    int      sel = 0, top = 0;
    uint32_t drawMs = 0;
    String   note;
    uint32_t noteMs = 0;
    String   inBuf;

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

    bool myPos(double& la, double& lo) {
        if (!gps.location.isValid() || gps.location.age() > 60000) return false;
        la = gps.location.lat();
        lo = gps.location.lng();
        return true;
    }

    String distStr(const MNode& n) {
        double la, lo;
        if (!n.hasPos || !myPos(la, lo)) return String("");
        const double nla = n.lat * 1e-7, nlo = n.lon * 1e-7;
        const double dy = (nla - la) * 111132.0, dx = (nlo - lo) * 111320.0 * cos(la * DEG_TO_RAD);
        const double d = sqrt(dx * dx + dy * dy);
        static const char* DIR[8] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"};
        int a = (int)lround(atan2(dx, dy) * RAD_TO_DEG);
        if (a < 0) a += 360;
        return (d < 1000.0 ? String((int)d) + " m " : String(d / 1000.0, d < 10000.0 ? 1 : 0) + " km ") + DIR[((a + 22) / 45) % 8];
    }

    // 20.11 noc: jak w aplikacjach - O sortowanie, G siec (MT / MC), C kanal w wiadomosciach
    uint8_t  nodeSort = 0, nodeNet = 0;                 // O: 0 ostatnio, 1 nazwa, 2 odleglosc, 3 siec; G: 0 obie, 1 MT, 2 MC
    int      orderN = 0;
    const char* const SORT_N[4] = {"ostatnio", "nazwa", "odleglosc", "siec"};
    const char* const NET_N[3] = {"MT+MC", "MT", "MC"};

    float distKm(const MNode& d) {                      // do sortowania (bez pozycji = na koncu)
        double la, lo;
        if (!d.hasPos || !myPos(la, lo)) return 1e9f;
        const double dy = (d.lat * 1e-7 - la) * 111.132, dx = (d.lon * 1e-7 - lo) * 111.320 * cos(la * DEG_TO_RAD);
        return (float)sqrt(dx * dx + dy * dy);
    }

    int sortNodes() {                                   // filtr sieci + sortowanie wg O
        int n = 0;
        for (int i = 0; i < nodeN; i++) if (!nodeNet || nodes[i].net == nodeNet - 1) order[n++] = (int16_t)i;
        float* key = skey;                              // PSRAM (nie RAM wewnetrzny)
        if (!key) return n;
        for (int i = 0; i < n; i++) {
            const MNode& d = nodes[order[i]];
            key[i] = nodeSort == 2 ? distKm(d) : (nodeSort == 3 ? d.net * 1e9f - (float)d.seen : -(float)d.seen);
        }
        for (int a = 1; a < n; a++) {
            const int16_t v = order[a];
            const float kv = key[a];
            int b = a - 1;
            while (b >= 0 && (nodeSort == 1 ? strcasecmp(nodes[v].name, nodes[order[b]].name) < 0 : kv < key[b])) {
                order[b + 1] = order[b];
                key[b + 1] = key[b];
                b--;
            }
            order[b + 1] = v;
            key[b + 1] = kv;
        }
        orderN = n;
        return n;
    }

    // wiadomosci: filtr kanalu (C)
    int      msgFilter = 0;                             // 0 = wszystkie, k = k-ty kanal z chanList
    String   chanList[12];
    uint8_t  chanNet[12];
    int      chanN = 0;

    void buildChanList() {
        chanN = 0;
        for (int i = msgN - 1; i >= 0 && chanN < 12; i--) {
            bool f = false;
            for (int k = 0; k < chanN && !f; k++) f = chanNet[k] == msgs[i].net && chanList[k] == msgs[i].chan;
            if (!f) {
                chanList[chanN] = String(msgs[i].chan);
                chanNet[chanN++] = msgs[i].net;
            }
        }
        if (msgFilter > chanN) msgFilter = 0;
    }

    bool msgPass(const MMsg& m) {
        if (nodeNet && m.net != nodeNet - 1) return false;      // 21.11: G = tylko MT / tylko MC (tez wiadomosci)
        if (!msgFilter) return true;
        return m.net == chanNet[msgFilter - 1] && chanList[msgFilter - 1] == m.chan;
    }

    int msgCount() {
        buildChanList();
        int n = 0;
        for (int i = 0; i < msgN; i++) if (msgPass(msgs[i])) n++;
        return n;
    }

    int msgAt(int i) {                                  // i-ta wiadomosc od najnowszej (po filtrze)
        for (int k = msgN - 1; k >= 0; k--)
            if (msgPass(msgs[k]) && i-- == 0) return k;
        return -1;
    }

    // 20.11 (uzytkownik: "meshtastic ma miec inny kolor niz meshcore na mapie i na liscie, ma byc jasno zaznaczone
    // z jakiej sieci ida ramki"): znaczek MT zielony / MC fioletowy na poczatku kazdego wiersza, nazwy w kolorze sieci
    const uint16_t C_MT = 0x07E0, C_MC = 0xF81F;            // znaczek sieci
    const uint16_t C_MTN = 0xAFF5, C_MCN = 0xFD9F;          // nazwy i teksty (jasniejsze)
    const uint16_t C_DIM = 0x8410, C_SEL = 0x0410, C_INF = 0xC618;
    const uint16_t C_MTBAR = 0x0320, C_MCBAR = 0x780F;      // paski tytulu szczegolow
    const uint16_t C_MTD = 0x5CEA, C_MCD = 0x9A92;          // bez nazwy / dawno (ponad 1 h) - przygaszone

    void netBadge(int x, int y, uint8_t net) {
        g().fillRect(x, y - 1, 14, 9, net ? C_MC : C_MT);
        txt(x + 1, y, net ? "MC" : "MT", 0x0000);
    }

    String status() {
        if (listen == 0) {
            if (primary < 0) return "AUTO: szukam presetu" + (scanC >= 0 ? " (teraz " + candName(scanC) + ")" : String(""));
            String st = "AUTO slysze: " + candName(primary);
            for (int i = 0; i < secN; i++) st += ", " + candName(secs[i]);
            if (scanLeft > 0) st += " (przeglad)";
            return st;
        }
        if (listen == 1) return "MT " + String(MT_PRE[mtPre].name) + " " + mhzStr(cand[candMt(mtPre)].c.mhz);
        if (listen == 2) return "MC " + String(MC_PRE[mcPre].name) + " " + mhzStr(cand[candMc(mcPre)].c.mhz);
        return "MT " + String(MT_PRE[mtPre].name) + " + MC " + MC_PRE[mcPre].name;
    }

    void header() {
        g().fillRect(0, 0, 320, 18, 0x0410);
        TFTCANVAS_Utils::fontNormal();
        g().setTextColor(0xFFFF);
        g().setCursor(4, 14);
        g().print(view == V_NODES ? "WEZLY: " + String(nodeN) : (view == V_MSGS ? "WIADOMOSCI: " + String(msgN) :
                  (view == V_PKTS ? "PAKIETY: " + String(pktN) : String("PRESETY"))));
        const bool rx = radioBusy();
        g().fillCircle(310, 9, 4, rx ? (curC >= 0 && cand[curC].net ? C_MC : C_MT) : 0x2104);
        if (msgUnread && view != V_MSGS) {              // nowe wiadomosci (T)
            const String u = "T:" + String(msgUnread);
            txt(300 - 6 * u.length(), 6, u, 0xFFE0);
        }
        String f;                                       // aktywne sortowanie / filtr kanalu
        if (view == V_NODES && nodeSort) f = SORT_N[nodeSort];
        if (view == V_MSGS && msgFilter && msgFilter <= chanN) f = chanList[msgFilter - 1];
        int fx = 168;
        if (nodeNet && (view == V_NODES || view == V_MSGS)) {     // 21.11: filtr sieci (G) - znaczek MT / MC w naglowku
            netBadge(168, 6, nodeNet - 1);
            fx = 186;
            if (!f.length()) f = "tylko";
        }
        if (f.length()) txt(fx, 6, f.substring(0, 14), 0x07FF);
        txt(2, 22, status().substring(0, 53), C_DIM);
    }

    void bottom(const String& a, const String& b) {
        g().fillRect(0, 216, 320, 24, 0x39E7);
        const bool n = note.length() && millis() - noteMs < 4000;
        txt(2, 218, (n ? note : a).substring(0, 53), n ? 0xFFE0 : 0xFFFF);
        txt(2, 229, b.substring(0, 53), 0xFFFF);
    }

    void scrollBar(int count, int rows, int y0, int h) {
        if (count <= rows) return;
        g().fillRect(315, y0, 4, h, 0x2104);
        int th = h * rows / count;
        if (th < 8) th = 8;
        const int ty = y0 + (h - th) * top / (count - rows);
        g().fillRect(315, ty, 4, th, 0xFFFF);
    }

    void fixSel(int count, int rows) {
        if (sel >= count) sel = count ? count - 1 : 0;
        if (sel < 0) sel = 0;
        if (sel < top) top = sel;
        if (sel >= top + rows) top = sel - rows + 1;
        if (top < 0) top = 0;
    }

    String distShort(const MNode& n) {
        double la, lo;
        if (!n.hasPos || !myPos(la, lo)) return String("");
        const double dy = (n.lat * 1e-7 - la) * 111132.0, dx = (n.lon * 1e-7 - lo) * 111320.0 * cos(la * DEG_TO_RAD);
        const double d = sqrt(dx * dx + dy * dy);
        return d < 1000.0 ? String((int)d) + "m" : String(d / 1000.0, d < 10000.0 ? 1 : 0) + "km";
    }

    // 20.11 (uzytkownik: "informacje jak telemetria niech beda po prawej stronie od nazwy a nie pod spodem")
    String nodeInfo(const MNode& d) {
        String r;
        if (d.batt >= 0) r += (d.batt > 100 ? String("zas") : String(d.batt) + "%") + " ";
        if (d.temp10 != INT16_MIN) r += String(d.temp10 / 10.0f, 1) + "C ";
        const String ds = distShort(d);
        if (ds.length()) r += ds + " ";
        else if (d.hasPos) r += "poz ";
        r += (d.hops && d.hops != 0xFF) ? String(d.hops) + "hop " : String(d.rssi) + " ";     // 21.11 uzytkownik: hop (nie sk)
        r += ago(d.seen);
        return r;
    }

    void drawNodes() {                                  // jeden wiersz na wezel: siec, preset, nazwa | informacje
        const int n = sortNodes(), ROWS = 16, RH = 11, Y0 = 34;
        fixSel(n, ROWS);
        if (!n) {
            txt(10, 70, "Czekam na ramki Meshtastic i MeshCore.", C_DIM);
            txt(10, 84, "Nazwy przychodza w osobnych ramkach (Meshtastic", C_DIM);
            txt(10, 96, "co ~3 h) - do tego czasu numery wezlow.", C_DIM);
        }
        for (int r = 0; r < ROWS && top + r < n; r++) {
            const MNode& d = nodes[order[top + r]];
            const int y = Y0 + r * RH;
            if (top + r == sel) g().fillRect(0, y - 2, 313, RH, C_SEL);
            netBadge(2, y, d.net);
            txt(18, y, candTag(d.cand), C_DIM);
            const String inf = nodeInfo(d);
            const int ix = 312 - 6 * (int)inf.length();
            txt(ix, y, inf, C_INF);
            const int maxc = (ix - 4 - 33) / 6;
            const uint32_t tNow = opNow();                  // po restarcie czas pracy bywa chwilowo za "seen"
            const bool dim = d.name[0] == '!' || (tNow > d.seen && tNow - d.seen > 3600);
            if (maxc > 0) txt(33, y, String(d.name).substring(0, maxc), d.net ? (dim ? C_MCD : C_MCN) : (dim ? C_MTD : C_MTN));
        }
        scrollBar(n, ROWS, Y0 - 2, ROWS * RH);
    }

    String msgWho(const MMsg& m) {                      // aktualna nazwa (gdy przyszla po wiadomosci)
        if (m.net == 0 && m.from) {
            const MNode* n = findNode(0, m.from);
            if (n) return String(n->name);
        }
        return String(m.who);
    }

    String msgTo(const MMsg& m) {
        if (m.toAll) return String("");
        if (m.net == 0 && m.to) {
            const MNode* n = findNode(0, m.to);
            if (n) return String(n->name);
        }
        return String(m.toName);
    }

    void drawMsgs() {
        const int ROWS = 8, RH = 22, Y0 = 34;
        msgUnread = 0;
        const int cnt = msgCount();
        fixSel(cnt, ROWS);
        if (!cnt) {
            txt(10, 70, "Brak wiadomosci. Odczytuje: kanaly domyslne", C_DIM);
            txt(10, 82, "Meshtastic, MeshCore Public i kanaly # (H).", C_DIM);
        }
        for (int r = 0; r < ROWS && top + r < cnt; r++) {
            const int mi = msgAt(top + r);              // najnowsza u gory (po filtrze kanalu)
            if (mi < 0) break;
            const MMsg& m = msgs[mi];
            const int y = Y0 + r * RH;
            if (top + r == sel) g().fillRect(0, y - 2, 313, RH - 1, C_SEL);
            netBadge(2, y, m.net);
            txt(18, y, candTag(m.cand), C_DIM);
            const String t = m.utc ? hhmm(m.utc) : ago(m.seen);
            String l1 = msgWho(m);
            const String to = msgTo(m);
            if (to.length()) l1 += " > " + to;
            l1 += "  [" + String(m.chan) + "]";
            const int maxc = (312 - 6 * (int)t.length() - 4 - 33) / 6;
            txt(33, y, l1.substring(0, maxc > 0 ? maxc : 0), m.toAll ? (m.net ? C_MCN : C_MTN) : 0xFD20);
            txt(312 - 6 * t.length(), y, t, C_DIM);
            txt(33, y + 10, String(m.text).substring(0, 46), 0xFFFF);
        }
        scrollBar(cnt, ROWS, Y0 - 2, ROWS * RH);
    }

    String pktText(const MPkt& p) {                     // aktualna nazwa zamiast !numeru (nazwa przyszla pozniej)
        String t(p.txt);
        if (p.net == 0 && p.from) {
            const String num = "!" + hex32(p.from);
            if (t.startsWith(num)) {
                const String now = mtLabel(p.from);
                if (now != num) t = now + t.substring(num.length());
            }
        }
        return t;
    }

    void drawPkts() {
        const int ROWS = 16, RH = 11, Y0 = 34;
        fixSel(pktN, ROWS);
        if (!pktN) txt(10, 70, "Brak pakietow.", C_DIM);
        for (int r = 0; r < ROWS && top + r < pktN; r++) {
            const MPkt& p = pkts[(pktHead - 1 - (top + r) + 2 * PKT_MAX) % PKT_MAX];
            const int y = Y0 + r * RH;
            if (top + r == sel) g().fillRect(0, y - 2, 313, RH, C_SEL);
            netBadge(2, y, p.net);
            txt(18, y, candTag(p.cand), C_DIM);
            txt(33, y, String(p.rssi), C_DIM);
            const String tm = p.utc ? hhmm(p.utc) : ago(p.seen);
            txt(312 - 6 * tm.length(), y, tm, C_DIM);
            const int maxc = (312 - 6 * (int)tm.length() - 4 - 57) / 6;
            txt(57, y, pktText(p).substring(0, maxc > 0 ? maxc : 0), p.net ? C_MCN : C_MTN);
        }
        scrollBar(pktN, ROWS, Y0 - 2, ROWS * RH);
    }

    void drawPresets() {
        const uint32_t now = millis();
        int y = 34;
        for (int c = 0; c < candN; c++, y += 11) {
            const RCfg& r = cand[c].c;
            const CStat& s = cst[c];
            String st;
            if (c == primary) st = listen == 0 ? "GLOWNY" : "SLUCHAM";
            else if (planned(c)) st = "DODATK.";
            else if (listen != 0) st = "-";
            else if ((int32_t)(s.backoffUntil - now) > 0) st = "przerwa";
            else st = "szukam";
            String l = String(candTag(c)) + " " + (cand[c].net ? String(MC_PRE[cand[c].idx].name) : String(MT_PRE[cand[c].idx].name));
            while (l.length() < 16) l += ' ';
            l += mhzStr(r.mhz) + " SF" + String(r.sf) + "/" + bwStr(r.bw);
            while (l.length() < 35) l += ' ';
            l += String(s.ok) + " " + (s.lastOkOp ? ago(s.lastOkOp) : String("-"));
            const uint16_t col = c == primary ? 0x07E0 : (planned(c) ? 0x07FF : (s.ok ? 0xFFFF : C_DIM));
            txt(2, y, l.substring(0, 45), col);
            txt(318 - 6 * st.length(), y, st, col);
        }
        y += 4;
        String ch = "Kanaly MC: Public";
        for (int i = 0; i < mcChanN; i++) ch += " " + mcChan[i];
        txt(2, y, ch.substring(0, 53), 0xFFE0);
        txt(2, y + 11, "H dodaj kanal #  X usun ostatni  F tryb (AUTO)", C_DIM);
    }

    void wrapLines(const String& s, int& y, int yMax, uint16_t col) {
        int st = 0;
        while (st < (int)s.length() && y < yMax) {
            int nl = s.indexOf('\n', st);
            if (nl < 0) nl = s.length();
            String line = s.substring(st, nl);
            st = nl + 1;
            while (line.length() && y < yMax) {
                int cut = line.length();                // 21.11: lamanie na spacji, nie w srodku slowa ("przek / aznika")
                if (cut > 52) {
                    cut = 52;
                    const int sp = line.lastIndexOf(' ', 52);
                    if (sp > 20) cut = sp;
                }
                txt(6, y, line.substring(0, cut), col);
                y += 11;
                line = line.substring(cut);
                while (line.length() && line[0] == ' ') line.remove(0, 1);
            }
        }
    }

    void titleBar(const String& t, int net = -1) {
        g().fillRect(0, 0, 320, 18, net < 0 ? 0x0410 : (net ? C_MCBAR : C_MTBAR));
        TFTCANVAS_Utils::fontNormal();
        g().setTextColor(0xFFFF);
        g().setCursor(4, 14);
        g().print(t.substring(0, net < 0 ? 26 : 23));
        if (net >= 0) {
            g().fillRect(286, 3, 30, 12, net ? C_MC : C_MT);
            txt(290, 6, net ? "MC" : "MT", 0x0000);
        }
    }

    // szczegoly wezla: strony 1 Info / 2 Historia / 3 Pakiety / 4 Wiadomosci (20.11: "pelne info wraz z historia")
    uint8_t detPage = 0;
    int     detTop = 0;

    void detTabs(uint8_t net) {
        static const char* const T[4] = {"1 Info", "2 Historia", "3 Pakiety", "4 Wiadomosci"};
        int x = 2;
        for (int i = 0; i < 4; i++) {
            const int w = strlen(T[i]) * 6 + 6;
            if (i == detPage) g().fillRect(x - 1, 20, w, 11, net ? C_MCBAR : C_MTBAR);
            txt(x + 2, 22, T[i], i == detPage ? 0xFFFF : C_DIM);
            x += w + 3;
        }
    }

    String histLine(const HEv& e) {
        String t = e.utc ? hhmm(e.utc) : ago(e.seen);
        while (t.length() < 5) t += ' ';
        switch (e.type) {
            case H_POS:
                t += " pozycja " + String(e.a * 1e-7, 5) + " " + String(e.b * 1e-7, 5) + (e.c != -32768 ? " " + String(e.c) + "m" : String(""));
                break;
            case H_DEV:
                t += " bateria " + (e.a < 0 ? String("?") : (e.a > 100 ? String("zas.") : String(e.a) + "%")) +
                     (e.b ? " " + String(e.b / 100.0f, 2) + "V" : String("")) + (e.c != 255 ? " kanal " + String(e.c) + "%" : String(""));
                break;
            case H_ENV:
                t += " pogoda" + (e.a != INT16_MIN ? " " + String(e.a / 10.0f, 1) + "C" : String("")) +
                     (e.b != 0xFFFF ? " " + String(e.b / 10.0f, 0) + "%" : String("")) +
                     (e.c ? " " + String((uint16_t)e.c / 10.0f, 1) + "hPa" : String(""));
                break;
            case H_MSG: t += " wiadomosc"; break;
            case H_INFO: t += " info / ogloszenie"; break;
            default: {
                const char* pn = e.c > 0 ? portName((uint32_t)e.c) : nullptr;
                t += e.c == -1 ? String(" prywatna (PKI)") : (e.c == -2 ? String(" kanal prywatny") : " " + String(pn ? pn : "pakiet"));
                break;
            }
        }
        return t + "  " + String(e.rssi) + "dBm";
    }

    void drawNodePage(const MNode& d) {                 // strony 2-4: lista wierszy z przewijaniem (W/S)
        String lines[60];
        int n = 0;
        if (detPage == 1) {
            for (int k = 0; k < histN && n < 60; k++) {
                const HEv& e = hist[(histHead - 1 - k + HIST_MAX) % HIST_MAX];
                if (e.id == d.id && e.net == d.net) lines[n++] = histLine(e);
            }
            if (!n) lines[n++] = "Brak zdarzen (historia od wlaczenia / z pamieci).";
        } else if (detPage == 2) {
            for (int k = 0; k < pktN && n < 60; k++) {
                const MPkt& p = pkts[(pktHead - 1 - k + 2 * PKT_MAX) % PKT_MAX];
                if (p.from != d.id || p.net != d.net) continue;
                String t = p.utc ? hhmm(p.utc) : ago(p.seen);
                while (t.length() < 5) t += ' ';
                lines[n++] = t + " " + String(p.rssi) + " " + pktText(p);
            }
            if (!n) lines[n++] = "Brak pakietow w pamieci (ostatnie " + String(PKT_MAX) + ").";
        } else {
            for (int k = msgN - 1; k >= 0 && n < 56; k--) {
                const MMsg& m = msgs[k];
                const bool mine = d.net == 0 ? (m.net == 0 && m.from == d.id) : (m.net == 1 && !strcmp(m.who, d.name));
                if (!mine) continue;
                String t = m.utc ? hhmm(m.utc) : ago(m.seen);
                lines[n++] = t + " [" + m.chan + "]" + (m.toAll ? String("") : " > " + msgTo(m));
                String x(m.text);
                while (x.length() && n < 60) {
                    lines[n++] = "  " + x.substring(0, 50);
                    x = x.length() > 50 ? x.substring(50) : String("");
                }
            }
            if (!n) lines[n++] = "Brak wiadomosci od tego wezla.";
        }
        const int ROWS = 16;
        if (detTop > n - ROWS) detTop = n - ROWS;
        if (detTop < 0) detTop = 0;
        for (int r = 0; r < ROWS && detTop + r < n; r++) txt(4, 36 + r * 11, lines[detTop + r].substring(0, 52), r % 2 ? C_INF : 0xFFFF);
        if (n > ROWS) {
            g().fillRect(315, 34, 4, ROWS * 11, 0x2104);
            const int th = ROWS * 11 * ROWS / n;
            g().fillRect(315, 34 + (ROWS * 11 - th) * detTop / (n - ROWS), 4, th, 0xFFFF);
        }
    }

    void drawDetail() {
        TFTCANVAS_Utils::clear();
        int y = 26;
        if (view == V_PKTS && pktN) {
            const MPkt& p = pkts[(pktHead - 1 - sel + 2 * PKT_MAX) % PKT_MAX];
            titleBar(String("PAKIET ") + candTag(p.cand), p.net);
            txt(6, y, (candName(p.cand) + "  " + String(p.rssi) + " dBm  SNR " + String(p.snr4 / 4.0f, 1) + "  " +
                       (p.utc ? hhmm(p.utc) + " " : String("")) + "(" + ago(p.seen) + " temu)").substring(0, 52), C_DIM);
            y += 14;
            wrapLines(String(p.det), y, 210, p.net ? C_MCN : C_MTN);
            bottom("Q / ENTER = powrot   W/S poprzedni / nastepny", "");
            return;
        }
        if (view == V_MSGS && msgAt(sel) >= 0) {
            const MMsg& m = msgs[msgAt(sel)];
            titleBar("WIADOMOSC", m.net);
            String l = String(m.net ? "MeshCore " : "Meshtastic ") + candName(m.cand) + ", kanal " + m.chan;
            wrapLines(l, y, 210, C_DIM);
            wrapLines("od: " + msgWho(m) + (m.toAll ? "" : "  do: " + msgTo(m)), y, 210, m.net ? C_MCN : C_MTN);
            wrapLines((m.utc ? dateStr(m.utc) + "  " : String("")) + "(" + ago(m.seen) + " temu)  " + String(m.rssi) + " dBm", y, 210, C_DIM);
            y += 4;
            wrapLines(String(m.text), y, 210, 0xFFFF);
            bottom("Q / ENTER = powrot   W/S poprzednia / nastepna", "");
            return;
        }
        if (!sortNodes()) return;
        const MNode& d = nodes[order[sel < orderN ? sel : 0]];
        titleBar(String(d.name), d.net);
        detTabs(d.net);
        if (detPage) {
            drawNodePage(d);
            bottom("W/S przewin  1-4 strona  B/N wezel  M mapa  Q", "");
            return;
        }
        y = 36;
        String st = d.net ? "MeshCore - " + String(MC_TYPE[d.type <= 4 ? d.type : 0]) : String("Meshtastic");
        st += ", preset " + candName(d.cand);
        wrapLines(st, y, 210, d.net ? C_MCN : C_MTN);
        char idb[24];
        snprintf(idb, sizeof(idb), d.net ? "klucz %08lX..." : "!%08lx", (unsigned long)d.id);
        String t = String("id: ") + idb + (d.sname[0] && !d.net ? "   skrot: " + String(d.sname) : String(""));
        if (!d.net && d.hw) t += "\nsprzet: " + hwName(d.hw);
        if (!d.net && d.type && d.type <= 13) t += "\nrola: " + String(MT_ROLE[d.type - 1]);
        if (d.licensed) t += "  krotkofalowiec";
        t += "\nostatnio: " + ago(d.seen) + " temu, ramek " + String(d.pkts);
        t += "\nsygnal: " + String(d.rssi) + " dBm, SNR " + String(d.snr4 / 4.0f, 1) + " dB" +
             (d.hops != 0xFF ? (d.hops ? ", " + String(d.hops) + " hop (sygnal przekaznika)" : String(", bezposrednio")) : String(""));
        if (d.batt >= 0) t += "\nbateria: " + (d.batt > 100 ? String("zasilacz") : String(d.batt) + "%") +
                              (d.volt100 ? "  " + String(d.volt100 / 100.0f, 2) + " V" : String(""));
        if (d.chUtil != 0xFF) t += "\nzajetosc kanalu " + String(d.chUtil) + "%" + (d.airUtil != 0xFF ? ", nadaje " + String(d.airUtil) + "%" : String(""));
        if (d.uptime) t += "\npraca: " + String(d.uptime / 86400) + " d " + String((d.uptime / 3600) % 24) + " h";
        if (d.temp10 != INT16_MIN || d.rh10 != 0xFFFF || d.press10)
            t += "\npogoda:" + (d.temp10 != INT16_MIN ? " " + String(d.temp10 / 10.0f, 1) + " C" : String("")) +
                 (d.rh10 != 0xFFFF ? " " + String(d.rh10 / 10.0f, 0) + "%" : String("")) +
                 (d.press10 ? " " + String(d.press10 / 10.0f, 1) + " hPa" : String(""));
        wrapLines(t, y, 210, 0xFFFF);
        if (d.hasPos) {
            const String ds = distStr(d);
            wrapLines("pozycja: " + String(d.lat * 1e-7, 5) + " " + String(d.lon * 1e-7, 5) +
                      (d.alt != INT32_MIN ? ", " + String(d.alt) + " m" : String("")) + (ds.length() ? "\nodleglosc: " + ds : String("")),
                      y, 210, 0x07FF);
        } else {
            wrapLines("pozycja: brak (wezel jej nie nadaje albo jeszcze nie bylo)", y, 210, C_DIM);
        }
        bottom("1-4 strona (Historia, Pakiety, Wiadomosci)  M mapa", "B/N poprzedni / nastepny wezel   Q / ENTER = lista");
    }

    void drawList() {
        TFTCANVAS_Utils::clear();
        header();
        if (view == V_NODES) drawNodes();
        else if (view == V_MSGS) drawMsgs();
        else if (view == V_PKTS) drawPkts();
        else drawPresets();
        bottom("W/S ENT szczegoly M mapa G MT/MC O sortuj F tryb",
               "V/L/T/P/A widok  N/B preset  R region  H kanal  K I Q");
    }

    void drawAsk() {                                    // 21.11 (uzytkownik): K jak na innych ekranach (mapa APRS, ISM)
        g().fillRect(0, 0, 320, 22, 0xA000);
        txt(3, 2, "CZYSCIC WEZLY, WIADOMOSCI I PAKIETY?", 0xFFFF);
        txt(3, 12, "ENTER = tak      Backspace = nie", 0xFFE0);
    }

    void drawInput() {
        g().fillRect(0, 96, 320, 42, 0x0010);
        g().drawRect(0, 96, 320, 42, 0xFFFF);
        txt(8, 101, "Kanal MeshCore (#nazwa, jak w aplikacji):", 0xFFFF);
        txt(8, 114, (inBuf + "_").substring(0, 50), 0xFFE0);
        txt(8, 127, "ENTER dodaj  ESC anuluj  (klucz = SHA256 nazwy)", C_DIM);
    }

    void draw() {
        drawMs = millis();
        uiDirty = false;
        if (scr == S_MAP) return;                       // mape rysuje MAP_Utils
        if (scr == S_INFO) {
            INFO_Screen::show(INFO_Screen::INFO_MESH, true);
            return;
        }
        if (scr == S_DETAIL) drawDetail();
        else drawList();
        if (scr == S_ASK) drawAsk();
        if (scr == S_INPUT) drawInput();
        TFTCANVAS_Utils::push();
    }

    // ------------------------------------------------------------------ mapa (warstwa dla MAP_Utils)

    int mapCount() {
        if (!ensureData()) return 0;
        int c = 0;
        for (int i = 0; i < nodeN; i++) if (nodes[i].hasPos) c++;
        return c;
    }

    int mapIndexOf(int k) {                             // indeks wezla nodes[k] w kolejnosci mapNode (-1 = bez pozycji)
        if (!nodes || k < 0 || k >= nodeN || !nodes[k].hasPos) return -1;
        int c = 0;
        for (int i = 0; i < k; i++) if (nodes[i].hasPos) c++;
        return c;
    }

    bool mapNode(int i, MapNode& m) {
        if (!ensureData()) return false;
        for (int k = 0; k < nodeN; k++) {
            if (!nodes[k].hasPos) continue;
            if (i-- == 0) {
                const MNode& d = nodes[k];
                m.lat = d.lat * 1e-7;
                m.lon = d.lon * 1e-7;
                m.net = d.net;
                m.id = d.id;
                snprintf(m.name, sizeof(m.name), "%.12s", d.net == 0 && d.sname[0] ? d.sname : d.name);
                const uint32_t t = opNow();
                m.ageS = t > d.seen ? t - d.seen : 0;
                m.rssi = d.rssi;
                return true;
            }
        }
        return false;
    }

    int trackOf(uint32_t id, uint8_t net, float* la, float* lo, int maxN) {     // pozycje z historii, od najstarszej
        if (!hist) return 0;
        int n = 0;
        for (int k = 0; k < histN && n < maxN; k++) {
            const HEv& e = hist[(histHead - 1 - k + HIST_MAX) % HIST_MAX];
            if (e.type != H_POS || e.id != id || e.net != net) continue;
            la[n] = e.a * 1e-7f;
            lo[n] = e.b * 1e-7f;
            n++;
        }
        for (int i = 0; i < n / 2; i++) {
            float t = la[i]; la[i] = la[n - 1 - i]; la[n - 1 - i] = t;
            t = lo[i]; lo[i] = lo[n - 1 - i]; lo[n - 1 - i] = t;
        }
        return n;
    }

    int mapNodes(MapNode* out, int maxN) {              // wszystkie wezly z pozycja jednym przejsciem
        if (!ensureData()) return 0;
        const uint32_t t = opNow();
        int c = 0;
        for (int k = 0; k < nodeN && c < maxN; k++) {
            const MNode& d = nodes[k];
            if (!d.hasPos) continue;
            MapNode& m = out[c++];
            m.lat = d.lat * 1e-7;
            m.lon = d.lon * 1e-7;
            m.net = d.net;
            m.id = d.id;
            snprintf(m.name, sizeof(m.name), "%.12s", d.net == 0 && d.sname[0] ? d.sname : d.name);
            m.ageS = t > d.seen ? t - d.seen : 0;
            m.rssi = d.rssi;
        }
        return c;
    }

    // ------------------------------------------------------------------ klawisze

    void settingsSave() {
        Preferences p;
        p.begin("mesh", false);
        p.putUChar("mtp", mtPre);
        p.putUChar("mtr", mtReg);
        p.putUChar("mcp", mcPre);
        p.putUChar("sl", listen);
        p.end();
    }

    void exit();

    void processKey(char key) {
        if (!active || startReq) return;
        wakeScreen();
        const uint8_t k = (uint8_t)key;
        const bool back = k == 'q' || k == 'Q' || k == 27 || k == 8 || k == 180;
        uiDirty = true;
        if (scr == S_INFO) {
            scr = S_LIST;
            return;
        }
        if (scr == S_INPUT) {                           // kanal MeshCore #nazwa
            if (k == 13) {
                inBuf.trim();
                inBuf.toLowerCase();
                if (inBuf.length() && inBuf[0] != '#') inBuf = "#" + inBuf;
                if (inBuf.length() > 1 && mcChanN < MC_CH_MAX) {
                    mcChan[mcChanN++] = inBuf;
                    saveMcChannels();
                    say("Dodany kanal " + inBuf);
                }
                scr = S_LIST;
            } else if (k == 27) {
                scr = S_LIST;
            } else if (k == 8) {
                if (inBuf.length()) inBuf.remove(inBuf.length() - 1);
            } else if (k >= 32 && k < 127 && k != ',' && inBuf.length() < 20) {
                inBuf += (char)k;
            }
            return;
        }
        if (scr == S_ASK) {
            if (k == 13) {
                svWait();                               // 21.11: zapis w tle nie odtworzy skasowanej listy
                nodeN = msgN = pktN = pktHead = msgUnread = histN = histHead = 0;
                SPIFFS.remove(FILE_H);
                SPIFFS.remove(FILE_HT);
                sel = top = 0;
                SPIFFS.remove(FILE_N);
                SPIFFS.remove(FILE_NT);
                MAP_Utils::meshRefresh();
                say("Wyczyszczone");
            }
            scr = S_LIST;
            return;
        }
        if (scr == S_MAP) {
            if (!MAP_Utils::modal() && (k == 'q' || k == 'Q' || k == 27 || k == 8)) {
                MAP_Utils::meshEnd();
                scr = mapBack;
                TFTCANVAS_Utils::invalidate();
            } else if (!MAP_Utils::modal() && k == 13) {   // 21.11 (uzytkownik): ENTER = szczegoly wybranego wezla
                uint32_t id = 0;
                uint8_t net = 0;
                const MNode* nd = MAP_Utils::meshSelected(id, net) ? findNode(net, id) : nullptr;
                if (nd) {
                    const int idx = (int)(nd - nodes);
                    if (nodeNet && nd->net != nodeNet - 1) nodeNet = 0;     // filtr G nie moze go ukryc
                    view = V_NODES;
                    const int n = sortNodes();
                    for (int i = 0; i < n; i++)
                        if (order[i] == idx) {
                            sel = i;
                            break;
                        }
                    top = sel;
                    MAP_Utils::meshEnd();
                    mapBack = S_DETAIL;
                    scr = S_DETAIL;
                    detPage = 0;
                    detTop = 0;
                    TFTCANVAS_Utils::invalidate();
                }
            } else {
                MAP_Utils::processKey(key);
            }
            return;
        }
        const int count = view == V_NODES ? sortNodes() : (view == V_MSGS ? msgCount() : (view == V_PKTS ? pktN : 0));
        if (scr == S_DETAIL && view == V_NODES) {        // szczegoly wezla: strony, przewijanie, nastepny wezel
            switch (k) {
                case '1': case 'o': case 'O': detPage = 0; detTop = 0; return;
                case '2': case 'h': case 'H': detPage = 1; detTop = 0; return;
                case '3': case 'p': case 'P': detPage = 2; detTop = 0; return;
                case '4': case 't': case 'T': detPage = 3; detTop = 0; return;
                case 181: case 'w': case 'W': if (detTop > 0) detTop--; return;
                case 182: case 's': case 'S': detTop++; return;
                case 'n': case 'N': if (sel + 1 < count) { sel++; detTop = 0; } return;
                case 'b': case 'B': if (sel > 0) { sel--; detTop = 0; } return;
                default: break;
            }
        }
        if (scr == S_DETAIL) {
            if ((k == 'm' || k == 'M') && view == V_NODES) {
                sortNodes();
                const int focus = orderN ? mapIndexOf(order[sel < orderN ? sel : 0]) : -1;
                if (focus < 0 && !mapCount()) {
                    say("Zaden wezel nie podal jeszcze pozycji");
                    return;
                }
                if (focus < 0) say("Ten wezel nie podal pozycji - mapa wszystkich");
                mapBack = S_DETAIL;
                scr = S_MAP;
                MAP_Utils::meshBegin(focus);
            } else if (k == 181 || k == 'w' || k == 'W') {
                if (sel > 0) sel--;
            } else if (k == 182 || k == 's' || k == 'S') {
                if (sel + 1 < count) sel++;
            } else if (back || k == 13 || k == 183) {
                scr = S_LIST;
            }
            return;
        }
        switch (k) {
            case 181: case 'w': case 'W': if (sel > 0) sel--; break;
            case 182: case 's': case 'S': if (sel + 1 < count) sel++; break;
            case 13: case 183:
                if (count) {
                    scr = S_DETAIL;
                    detPage = 0;
                    detTop = 0;
                }
                break;
            case 'v': case 'V': view = (View)((view + 1) % 4); sel = top = 0; break;
            case 'l': case 'L': view = V_NODES; sel = top = 0; break;
            case 't': case 'T': view = V_MSGS; sel = top = 0; break;
            case 'p': case 'P': view = V_PKTS; sel = top = 0; break;
            case 'a': case 'A': view = V_PRESETS; sel = top = 0; break;
            case 'o': case 'O':
                if (view == V_NODES) {
                    nodeSort = (uint8_t)((nodeSort + 1) % 4);
                    sel = top = 0;
                    say("Sortowanie: " + String(SORT_N[nodeSort]) + (nodeSort == 2 ? " (potrzebny GPS)" : ""));
                }
                break;
            case 'g': case 'G':                         // 21.11 uzytkownik: "latwe sortowanie mt mc" - wezly i wiadomosci
                if (view == V_NODES || view == V_MSGS) {
                    nodeNet = (uint8_t)((nodeNet + 1) % 3);
                    sel = top = 0;
                    say(nodeNet ? "Tylko " + String(nodeNet == 1 ? "Meshtastic" : "MeshCore") + "  (G = dalej)" :
                                  String("Obie sieci: Meshtastic + MeshCore"));
                }
                break;
            case 'c': case 'C':
                if (view == V_MSGS) {
                    buildChanList();
                    msgFilter = (msgFilter + 1) % (chanN + 1);
                    sel = top = 0;
                    say("Kanal: " + (msgFilter ? chanList[msgFilter - 1] : String("wszystkie")));
                }
                break;
            case 'm': case 'M':
                if (!mapCount()) {
                    say("Zaden wezel nie podal jeszcze pozycji");
                    break;
                }
                mapBack = S_LIST;
                scr = S_MAP;
                MAP_Utils::meshBegin(-1);
                break;
            case 'f': case 'F':
                listen = (uint8_t)((listen + 1) % 4);
                retune();
                settingsSave();
                say("Tryb: " + String(LISTEN_N[listen]) + (listen == 0 ? " (sam rozpoznaje presety)" : ""));
                break;
            case 'n': case 'N':
                mtPre = (uint8_t)((mtPre + 1) % MT_PRE_N);
                retune();
                settingsSave();
                say("Meshtastic " + String(MT_PRE[mtPre].name) + " " + mhzStr(cand[candMt(mtPre)].c.mhz) +
                    (listen == 0 || listen == 2 ? " (dla trybu F)" : ""));
                break;
            case 'r': case 'R':
                mtReg = (uint8_t)((mtReg + 1) % MT_REG_N);
                for (int c = 0; c < CAND_MAX; c++) cst[c] = CStat();
                retune();
                settingsSave();
                say("Meshtastic region " + String(MT_REG[mtReg].name) + ": " + mhzStr(cand[candMt(mtPre)].c.mhz) + " MHz");
                break;
            case 'b': case 'B':
                mcPre = (uint8_t)((mcPre + 1) % MC_PRE_N);
                retune();
                settingsSave();
                say("MeshCore " + String(MC_PRE[mcPre].name) + (listen == 0 || listen == 1 ? " (dla trybu F)" : ""));
                break;
            case 'h': case 'H':
                if (mcChanN >= MC_CH_MAX) {
                    say("Maks. " + String(MC_CH_MAX) + " kanalow (X w PRESETY usuwa)");
                    break;
                }
                inBuf = "#";
                scr = S_INPUT;
                break;
            case 'x': case 'X':
                if (view == V_PRESETS && mcChanN) {
                    say("Usuniety kanal " + mcChan[mcChanN - 1]);
                    mcChanN--;
                    saveMcChannels();
                }
                break;
            case 'k': case 'K': scr = S_ASK; break;
            case 'i': case 'I': case '?': scr = S_INFO; break;
            default:
                if (back) exit();
                break;
        }
    }

    void joystick(char key) {
        if (!active || startReq) return;
        if (scr == S_MAP && MAP_Utils::isActive()) MAP_Utils::joystick(key);    // filtr drgan kulki jak na mapie
        else processKey(key);
    }

    // ------------------------------------------------------------------ petla, wejscie, wyjscie

    bool isActive() { return active; }

    void enter() {
        if (active) return;
        active = true;
        startReq = true;
        menuDisplay = 0;
    }

    void loop() {
        if (!active) return;
        if (startReq) {
            startReq = false;
            if (!ensureData()) {
                logger.log(logging::LoggerLevel::LOGGER_LEVEL_ERROR, "MESH", "brak PSRAM");
                active = false;
                return;
            }
            Preferences p;
            p.begin("mesh", true);
            mtPre  = p.getUChar("mtp", MT_SHORTFAST) % MT_PRE_N;
            mtReg  = p.getUChar("mtr", 0) % MT_REG_N;
            mcPre  = p.getUChar("mcp", 0) % MC_PRE_N;
            listen = p.getUChar("sl", 0) % 4;
            p.end();
            loadMcChannels();
            buildCands();
            static bool seeded = false;
            if (!seeded) {
                seedActive();
                seeded = true;
            }
            scr = S_LIST;
            TFTCANVAS_Utils::invalidate();
            wakeScreen();
            if (!radioStart()) {
                active = false;
                return;
            }
            uiDirty = true;
        }
        radioStep();
        const uint32_t now = millis();
        if (!radioBusy() && rs != R_CAD) {              // zapis: co 10 min po zmianie, poza odbiorem ramki
            if (dataDirty && (now - saveMs > 600000UL || (nameSaveAt && (int32_t)(now - nameSaveAt) >= 0))) save();
            if (actDirty) saveActive();
        }
        if (scr == S_MAP) {
            if (!MAP_Utils::isActive()) {               // mapa zamknieta inna droga
                scr = mapBack;
                TFTCANVAS_Utils::invalidate();
                uiDirty = true;
            } else if (!radioBusy() && rs != R_CAD) {
                MAP_Utils::loop();
            }
            return;
        }
        if (displayEcoMode && displayState && now - lastActMs > displayTimeoutMs()) {   // ECO: wygaszenie
            displayToggle(false);
            displayState = false;
        }
        if (displayState && (uiDirty || now - drawMs > 2000) && now - drawMs > 300 && !radioBusy() && rs != R_CAD) draw();
        if (noteMs && now - noteMs > 4000 && note.length()) {
            note = "";
            uiDirty = true;
        }
    }

    void exit() {
        if (!active) return;
        if (scr == S_MAP) MAP_Utils::meshEnd();
        if (dataDirty) save();
        saveActive();
        if (radioOk) {
            radio.standby();
            radioOk = false;
        }
        LoRa_Utils::setup();                            // radio z powrotem w LoRa APRS
        displayWake();
        operationDone = true;
        transmitFlag  = true;
        active = false;
        startReq = false;
        menuDisplay = 0;
        TFTCANVAS_Utils::invalidate();
        uint32_t ok = 0, crc = 0;
        for (int c = 0; c < candN; c++) {
            ok += cst[c].ok;
            crc += cst[c].crc;
        }
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "MESH", "koniec: ramek %lu (CRC %lu), wezlow %d, wiadomosci %d",
                   (unsigned long)ok, (unsigned long)crc, nodeN, msgN);
    }

    // ------------------------------------------------------------------ test przez USB (DEV_DIAG)

    #ifdef DEV_DIAG
    // Ramki testowe jak Meshtastic / MeshCore (sprawdzanie dekodera drugim T-Deckiem): moc -9 dBm, TYLKO na
    // czestotliwosci testowej (#MESHF 433.6 433.7), zeby nic nie trafilo do prawdziwych sieci 868 (i map MQTT).
    int pbVar(uint8_t* o, uint64_t v) {
        int n = 0;
        do {
            uint8_t b = v & 0x7F;
            v >>= 7;
            o[n++] = b | (v ? 0x80 : 0);
        } while (v);
        return n;
    }

    int pbTag(uint8_t* o, int field, int wt) { return pbVar(o, (uint64_t)(field << 3 | wt)); }

    int pbStr(uint8_t* o, int field, const char* s) {
        int n = pbTag(o, field, 2);
        const int l = strlen(s);
        n += pbVar(o + n, l);
        memcpy(o + n, s, l);
        return n + l;
    }

    int pbBytes(uint8_t* o, int field, const uint8_t* s, int l) {
        int n = pbTag(o, field, 2);
        n += pbVar(o + n, l);
        memcpy(o + n, s, l);
        return n + l;
    }

    int pbFix(uint8_t* o, int field, uint32_t v) {
        int n = pbTag(o, field, 5);
        memcpy(o + n, &v, 4);
        return n + 4;
    }

    int pbFloat(uint8_t* o, int field, float f) {
        uint32_t v;
        memcpy(&v, &f, 4);
        return pbFix(o, field, v);
    }

    int pbU(uint8_t* o, int field, uint64_t v) {
        int n = pbTag(o, field, 0);
        return n + pbVar(o + n, v);
    }

    void mcEncrypt(const uint8_t* aes, const uint8_t* hmac, uint8_t hash, const char* text, uint8_t* out, int& n) {
        uint8_t plain[128] = {0};
        const uint32_t ts = utcNow() ? utcNow() : 1763650000UL;
        memcpy(plain, &ts, 4);
        plain[4] = 0;
        const int tl = strlen(text);
        memcpy(plain + 5, text, tl);
        const int pl = ((5 + tl + 15) / 16) * 16;
        uint8_t* ct = out + 3;
        mbedtls_aes_context c;
        mbedtls_aes_init(&c);
        mbedtls_aes_setkey_enc(&c, aes, 128);
        for (int o = 0; o < pl; o += 16) mbedtls_aes_crypt_ecb(&c, MBEDTLS_AES_ENCRYPT, plain + o, ct + o);
        mbedtls_aes_free(&c);
        uint8_t mac[32];
        mbedtls_md_hmac(mbedtls_md_info_from_type(MBEDTLS_MD_SHA256), hmac, 32, ct, pl, mac);
        out[0] = hash;
        out[1] = mac[0];
        out[2] = mac[1];
        n = 3 + pl;
    }

    uint32_t testTxtId = 0;                             // 21.11: id ostatniej testowej wiadomosci (reakcja / odpowiedz)

    void testTx(int net, const String& kind) {
        const int c = net ? candMc(mcPre) : candMt(mtPre);
        const bool lok = kind.indexOf("lok") >= 0;      // 21.11: petla - ramka prosto do dekodera, BEZ nadawania
        if (!lok) {
            apply(c);
            const int at = kind.indexOf('@');           // "@434.3": tylko ta ramka na tej czestotliwosci (odbior bez zmian)
            const float fOver = at >= 0 ? kind.substring(at + 1).toFloat() : 0.0f;
            if (fOver > 400.0f && fOver < 960.0f) radio.setFrequency(fOver);
            radio.setOutputPower(-9);
        }
        uint8_t pkt[255];
        int n = 0;
        if (net == 0) {
            uint32_t to = 0xFFFFFFFF;
            const uint32_t from = 0x7E57ABCD, id = esp_random();
            uint8_t chHash = mtHashOf[mtPre];
            uint8_t in[200], data[230];
            int il = 0, port = 1;
            uint32_t reqId = 0, replyId = 0, emoji = 0;
            bool wantResp = false;
            if (kind.startsWith("reak") || kind.startsWith("odp")) {   // reakcja / odpowiedz na ostatnia testowa
                const bool rk = kind.startsWith("reak");
                const char* t = rk ? "\xF0\x9F\x91\x8D" : "odpowiedz testowa";
                memcpy(in, t, strlen(t));
                il = strlen(t);
                replyId = testTxtId;
                emoji = rk ? 1 : 0;
            } else if (kind.startsWith("emoji")) {     // UTF-8: ogonki, emoji, flaga, cyrylica
                const char* t = "Dobrej nocki \xF0\x9F\x98\xB4 Za\xC5\xBC\xC3\xB3\xC5\x82\xC4\x87 \xF0\x9F\x87\xB5\xF0\x9F\x87\xB1 "
                                "\xD0\x9A\xD0\xB8\xD1\x97\xD0\xB2 \xF0\x9F\x98\x82";
                memcpy(in, t, strlen(t));
                il = strlen(t);
            } else if (kind.startsWith("info")) {
                port = 4;
                il += pbStr(in + il, 1, "!7e57abcd");
                il += pbStr(in + il, 2, "TEST Meshtastic");
                il += pbStr(in + il, 3, "TST");
                il += pbU(in + il, 5, 50);
                il += pbU(in + il, 6, 1);
                il += pbU(in + il, 7, 5);
            } else if (kind.startsWith("pos")) {
                port = 3;
                il += pbFix(in + il, 1, (uint32_t)(int32_t)502661000);     // Katowice, Spodek
                il += pbFix(in + il, 2, (uint32_t)(int32_t)190256000);
                il += pbU(in + il, 3, 270);
                il += pbU(in + il, 19, 9);
                il += pbU(in + il, 23, 16);
            } else if (kind.startsWith("tel")) {
                port = 67;
                uint8_t dm[40];
                int dl = 0;
                dl += pbU(dm + dl, 1, 87);
                dl += pbFloat(dm + dl, 2, 4.05f);
                dl += pbFloat(dm + dl, 3, 12.5f);
                dl += pbFloat(dm + dl, 4, 1.25f);
                dl += pbU(dm + dl, 5, 93600);
                il += pbBytes(in + il, 2, dm, dl);
            } else if (kind.startsWith("env")) {
                port = 67;
                uint8_t em[40];
                int el = 0;
                el += pbFloat(em + el, 1, 21.5f);
                el += pbFloat(em + el, 2, 45.0f);
                el += pbFloat(em + el, 3, 1013.2f);
                il += pbBytes(in + il, 3, em, el);
            } else if (kind.startsWith("trace")) {
                port = 70;
                const uint32_t r[2] = {0x11111111, 0x22222222};
                il += pbBytes(in + il, 1, (const uint8_t*)r, 8);
                uint8_t sv[8];
                int sl = pbVar(sv, 24);
                sl += pbVar(sv + sl, 12);
                il += pbBytes(in + il, 2, sv, sl);
                to = 0x33333333;
            } else if (kind.startsWith("sas")) {
                port = 71;
                il += pbU(in + il, 1, 0x7E57ABCD);
                uint8_t nb[20];
                int nl = pbU(nb, 1, 0xAAAA0001);
                nl += pbFloat(nb + nl, 2, 6.5f);
                il += pbBytes(in + il, 4, nb, nl);
                nl = pbU(nb, 1, 0xAAAA0002);
                nl += pbFloat(nb + nl, 2, -3.25f);
                il += pbBytes(in + il, 4, nb, nl);
            } else if (kind.startsWith("wp")) {
                port = 8;
                il += pbU(in + il, 1, 1);
                il += pbFix(in + il, 2, (uint32_t)(int32_t)502700000);
                il += pbFix(in + il, 3, (uint32_t)(int32_t)190300000);
                il += pbStr(in + il, 6, "Szczyt");
                il += pbStr(in + il, 7, "test punktu");
            } else if (kind.startsWith("ack")) {
                port = 5;
                il += pbU(in + il, 3, 0);
                reqId = 0x1234ABCD;
            } else {
                const char* t = kind.startsWith("dm") ? "wiadomosc prywatna testowa" : "test dekodera mesh z T-Decka";
                if (kind.startsWith("dm")) to = 0x12345678;
                if (kind.startsWith("obcy")) chHash = xorStr("Polska") ^ mtKeyXor;    // kanal z wlasna nazwa
                memcpy(in, t, strlen(t));
                il = strlen(t);
            }
            int dn = 0;
            dn += pbU(data + dn, 1, port);
            dn += pbBytes(data + dn, 2, in, il);
            if (wantResp) dn += pbU(data + dn, 3, 1);
            if (reqId) dn += pbFix(data + dn, 6, reqId);
            if (replyId) dn += pbFix(data + dn, 7, replyId);
            if (emoji) dn += pbFix(data + dn, 8, emoji);
            if (port == 1 && !replyId && !kind.startsWith("dm")) testTxtId = id;
            memcpy(pkt, &to, 4);
            memcpy(pkt + 4, &from, 4);
            memcpy(pkt + 8, &id, 4);
            pkt[12] = 3 | (3 << 5);
            pkt[13] = chHash;
            pkt[14] = 0;
            pkt[15] = kind.startsWith("trace") ? 0x22 : 0;
            mtCrypt(id, from, data, pkt + 16, dn);
            n = 16 + dn;
        } else {
            int i = 0;
            uint8_t ptype = 5;
            const bool path = kind.startsWith("sciezka");
            if (kind.startsWith("info") || kind.startsWith("rpt")) ptype = 4;
            else if (kind.startsWith("dm")) ptype = 2;
            else if (kind.startsWith("ack")) ptype = 3;
            else if (kind.startsWith("trace")) ptype = 9;
            pkt[i++] = (uint8_t)((ptype == 9 ? 2 : 1) | (ptype << 2));
            if (path) {
                pkt[i++] = 2;
                pkt[i++] = 0xA1;
                pkt[i++] = 0xB2;
            } else if (ptype == 9) {
                pkt[i++] = 2;                           // SNR*4 na skokach
                pkt[i++] = 24;
                pkt[i++] = (uint8_t)(int8_t)-8;
            } else {
                pkt[i++] = 0;
            }
            uint8_t* p = pkt + i;
            int pl = 0;
            if (ptype == 4) {
                const bool rpt = kind.startsWith("rpt");
                for (int k = 0; k < 32; k++) p[k] = (uint8_t)((rpt ? 0xA1 : 0xC0) + k);
                const uint32_t ts = 1763650000;
                memcpy(p + 32, &ts, 4);
                memset(p + 36, 0, 64);
                uint8_t* a = p + 100;
                a[0] = 0x80 | 0x10 | (rpt ? 2 : 1);
                const int32_t la = rpt ? 50300000 : 50266100, lo = rpt ? 18700000 : 19025600;
                memcpy(a + 1, &la, 4);
                memcpy(a + 5, &lo, 4);
                const char* nm = rpt ? "TEST RPT Dach" : "TEST MeshCore";
                memcpy(a + 9, nm, strlen(nm));
                pl = 100 + 9 + strlen(nm);
            } else if (ptype == 2) {
                p[0] = 0x33;
                p[1] = 0xC0;
                for (int k = 2; k < 20; k++) p[k] = (uint8_t)esp_random();
                pl = 20;
            } else if (ptype == 3) {
                const uint32_t crc = 0xDEADBEEF;
                memcpy(p, &crc, 4);
                pl = 4;
            } else if (ptype == 9) {
                const uint32_t tag = 0x01020304, auth = 0;
                memcpy(p, &tag, 4);
                memcpy(p + 4, &auth, 4);
                p[8] = 0;
                p[9] = 0xA1;
                pl = 10;
            } else {                                    // GRP_TXT: Public albo #test
                const int ki = kind.startsWith("hash") ? 1 : 0;   // klucz 1 = pierwszy kanal # (wariant 0)
                const McKey& k = mcKeys[ki < mcKeyN ? ki : 0];
                mcEncrypt(k.aes, k.hmac, k.hash, ki ? "TEST: kanal z krzyzykiem" : "TEST: wiadomosc na kanale Public", p, pl);
            }
            n = i + pl;
        }
        if (lok) {                                      // bez radia: dekoder jak po odbiorze (-60 dBm, SNR 8)
            if (net) decodeMc(pkt, n, -60.0f, 8.0f, c);
            else decodeMt(pkt, n, -60.0f, 8.0f, c);
            Serial.printf("#MESHTX %s %s %s %d B -> petla\n", net ? "MC" : "MT", candName(c).c_str(), kind.c_str(), n);
            return;
        }
        const bool weak = kind.indexOf("slabo") >= 0;
        if (weak) radio.setDio2AsRfSwitch(false);
        const int16_t s = radio.transmit(pkt, n);
        if (weak) radio.setDio2AsRfSwitch(true);
        Serial.printf("#MESHTX %s %s %s %d B -> %d\n", net ? "MC" : "MT", candName(c).c_str(), kind.c_str(), n, (int)s);
        rs = R_IDLE;
        applied = -1;
    }
    #endif

    void serialCommand(const String& l) {
        if (l == "#MESHON") {
            enter();
        } else if (l == "#MESHOFF") {
            exit();
        } else if (l == "#MESHZERO") {                  // liczniki od zera (seria testowa)
            for (int c = 0; c < CAND_MAX; c++) {
                cst[c].cad = cst[c].hit = cst[c].ok = cst[c].crc = cst[c].dwell = 0;
            }
            Serial.println("#MESHZERO ok");
        } else if (l == "#MESH") {
            Serial.printf("#MESH akt=%d radio=%d tryb=%s glowny=%s dodatkowe=%d stan=%u wezlow=%d wiad=%d pak=%d mapa=%d\n",
                          active ? 1 : 0, radioOk ? 1 : 0, LISTEN_N[listen], primary >= 0 ? candName(primary).c_str() : "-",
                          secN, (unsigned)rs, nodeN, msgN, pktN, nodes ? mapCount() : 0);
            const uint32_t now = millis();
            Serial.printf("#MESHEN energia=%lu szum=%.0f dBm nasluch=%s skan=%s zostalo=%d historia=%d spiffs=%u/%u odrzucone=%d/%d\n",
                          (unsigned long)stEnergy, nfDb, curC >= 0 ? candTag(curC) : "-", scanC >= 0 ? candTag(scanC) : "-",
                          scanLeft, histN, (unsigned)SPIFFS.usedBytes(), (unsigned)SPIFFS.totalBytes(), badNodes, badMsgs);
            for (int c = 0; c < candN; c++)
                Serial.printf("#MESHC %s %-14s %.4f SF%u/%.1f cad=%lu wykr=%lu ok=%lu crc=%lu wsl=%lu akt=%d przerwa=%ld\n",
                              candTag(c), candName(c).c_str(), cand[c].c.mhz, (unsigned)cand[c].c.sf, cand[c].c.bw,
                              (unsigned long)cst[c].cad, (unsigned long)cst[c].hit, (unsigned long)cst[c].ok,
                              (unsigned long)cst[c].crc, (unsigned long)cst[c].dwell, candActive(c, now) ? 1 : 0,
                              (long)((int32_t)(cst[c].backoffUntil - now) > 0 ? (cst[c].backoffUntil - now) / 1000 : 0));
            for (int i = 0; nodes && i < nodeN; i++)
                Serial.printf("#MESHNODE %s %s %s poz=%d %.5f %.5f rssi=%d bat=%d typ=%u ramek=%u preset=%s\n",
                              nodes[i].net ? "MC" : "MT", nodes[i].name, nodes[i].sname, nodes[i].hasPos ? 1 : 0,
                              nodes[i].lat * 1e-7, nodes[i].lon * 1e-7, nodes[i].rssi, nodes[i].batt,
                              (unsigned)nodes[i].type, (unsigned)nodes[i].pkts, candTag(nodes[i].cand));
            for (int i = 0; msgs && i < msgN; i++)
                Serial.printf("#MESHMSG %s %s [%s] %s: %s\n", msgs[i].net ? "MC" : "MT", candTag(msgs[i].cand), msgs[i].chan,
                              msgs[i].who, msgs[i].text);
        }
        #ifdef DEV_DIAG
        else if (l.startsWith("#MESHF ")) {             // #MESHF mtMHz mcMHz (0 = z nastaw) - czestotliwosci testowe
            testMhz[0] = l.substring(7).toFloat();
            const int sp = l.indexOf(' ', 7);
            testMhz[1] = sp > 0 ? l.substring(sp + 1).toFloat() : 0.0f;
            retune();
            Serial.printf("#MESHF %.4f %.4f\n", cand[candMt(mtPre)].c.mhz, cand[candMc(mcPre)].c.mhz);
        } else if (l.startsWith("#MESHPRE ")) {         // #MESHPRE mt|mc n - preset nadawania testowego / trybu recznego
            const int v = l.substring(12).toInt();
            if (l.substring(9, 11) == "mc") mcPre = (uint8_t)(v % MC_PRE_N);
            else mtPre = (uint8_t)(v % MT_PRE_N);
            retune();
            Serial.printf("#MESHPRE MT %s MC %s\n", MT_PRE[mtPre].name, MC_PRE[mcPre].name);
        } else if (l.startsWith("#MESHL ")) {           // #MESHL n - tryb (0 AUTO, 1 MT, 2 MC, 3 MT+MC), bez zapisu
            listen = (uint8_t)(l.substring(7).toInt() % 4);
            retune();
            Serial.printf("#MESHL %s\n", LISTEN_N[listen]);
        } else if (l == "#MESHAKTZERO") {               // AUTO od zera: zapomniane aktywne presety i przerwy
            for (int c = 0; c < CAND_MAX; c++) cst[c] = CStat();
            primary = -1;
            secN = 0;
            dwellC = -1;
            planVer++;
            saveActive();
            rs = R_IDLE;
            if (radioOk) radio.standby();
            plan();
            Serial.println("#MESHAKTZERO ok");
        } else if (l.startsWith("#MESHCAD ")) {         // #MESHCAD symboli prog min (0 = domyslne RadioLib)
            int v[3] = {0, 0, 0};
            sscanf(l.c_str() + 9, "%d %d %d", &v[0], &v[1], &v[2]);
            const uint8_t SYM[17] = {0xFF, 0x00, 0x01, 0xFF, 0x02, 0xFF, 0xFF, 0xFF, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x04};
            cadSym  = v[0] > 0 && v[0] <= 16 ? SYM[v[0]] : 0xFF;
            cadPeak = v[1] > 0 ? (uint8_t)v[1] : 0xFF;
            cadMin  = v[2] > 0 ? (uint8_t)v[2] : 0xFF;
            Serial.printf("#MESHCAD sym=%02X peak=%u min=%u\n", cadSym, cadPeak, cadMin);
        } else if (l.startsWith("#MESHPKTD ")) {        // #MESHPKTD n - szczegoly n-tego pakietu od najnowszego
            const int i = l.substring(10).toInt();
            if (i >= 0 && i < pktN) {
                const MPkt& p = pkts[(pktHead - 1 - i + 2 * PKT_MAX) % PKT_MAX];
                String d(p.det);
                d.replace("\n", " | ");
                Serial.printf("#MESHPKTD %s %s | %s\n", candTag(p.cand), p.txt, d.c_str());
            }
        } else if (l.startsWith("#MESHTX ")) {          // #MESHTX mt|mc rodzaj [slabo]
            const int sp = l.indexOf(' ', 8);
            const String net = l.substring(8, sp > 0 ? sp : l.length()), kind = sp > 0 ? l.substring(sp + 1) : String("txt");
            if (active && (radioOk || kind.indexOf("lok") >= 0)) testTx(net == "mc" ? 1 : 0, kind);
        } else if (l == "#MESHDELTEST") {               // 21.11: usuniecie wezla i wiadomosci testowych (!7e57abcd)
            int dn = 0, dm = 0;
            for (int i = 0; nodes && i < nodeN;) {
                if (nodes[i].net == 0 && nodes[i].id == 0x7E57ABCDUL) {
                    memmove(&nodes[i], &nodes[i + 1], sizeof(MNode) * (nodeN - i - 1));
                    nodeN--;
                    dn++;
                } else {
                    i++;
                }
            }
            for (int i = 0; msgs && i < msgN;) {
                if (msgs[i].net == 0 && msgs[i].from == 0x7E57ABCDUL) {
                    memmove(&msgs[i], &msgs[i + 1], sizeof(MMsg) * (msgN - i - 1));
                    msgN--;
                    dm++;
                } else {
                    i++;
                }
            }
            if (dn || dm) {
                dataDirty = true;
                save();
            }
            msgUnread = 0;
            uiDirty = true;
            Serial.printf("#MESHDELTEST wezlow %d wiadomosci %d\n", dn, dm);
        }
        #endif
    }

}

#endif
