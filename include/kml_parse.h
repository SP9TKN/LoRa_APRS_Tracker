/* KML: dekoder plikow KML (Google Earth / inne aplikacje / eksport T-Decka), zapis tras w zwartym formacie TRS1
 * i generator KML kawalkami - SP9TKN 2026. Czysty C++ (bez Arduino): ten sam kod na T-Decku i w tescie na PC.
 *
 * 29.11 (uzytkownik): "Pliki .kml aby byly dekodowalne juz prosto w samym LilyGO oraz w panelu www ... ma byc tez
 * obsluga predkosci punktow, wszystkich danych z .kml" + "mozliwosc zapisania kilku roznych kml nagranych na T-Decku".
 *
 * Odczyt: gx:Track / Track (when + gx:coord, tablice ExtendedData: predkosc, kurs i dowolne inne), gx:MultiTrack,
 * LineString / LinearRing (bez czasu), Point (punkty z nazwa, opisem, czasem i Data), MultiGeometry, Folder,
 * Document; CDATA, encje, przestrzenie nazw (kml:, gx:). Predkosc z pliku: jednostka rozpoznawana porownaniem z
 * predkoscia liczona z punktow (km/h, m/s, wezly). Same punkty z czasem (logery: kazda pozycja jako Placemark) =
 * slad w kolejnosci czasu, ich pola Data = tablice.
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 */

#ifndef KML_PARSE_H_
#define KML_PARSE_H_

#include <stdint.h>
#include <stddef.h>

namespace KML {

    // punkt sladu; braki: t = 0, alt = ALT_NONE, spd10 / crs10 = 0xFFFF
    const int16_t   ALT_NONE = -32768;
    const uint8_t   F_SEG    = 1;           // pierwszy punkt odcinka (bez linii od poprzedniego)
    struct Pt { int32_t la, lo; uint32_t t; int16_t alt; uint16_t spd10, crs10; uint8_t fl; };

    const int       EX_MAX   = 6;           // dodatkowe tablice danych (satelity, HDOP, tetno, kadencja...)
    const int       NAME_LEN = 64, EXN_LEN = 20, WN_LEN = 40, WD_LEN = 120;

    struct Wpt { int32_t la, lo; uint32_t t; int16_t alt; char name[WN_LEN]; char desc[WD_LEN]; };

    struct Route {
        Pt*      p = nullptr;   int n = 0, cap = 0;
        float*   ex[EX_MAX] = {nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};    // n wartosci, NaN = brak
        int      nEx = 0;
        char     exName[EX_MAX][EXN_LEN] = {};
        uint8_t  exDec[EX_MAX] = {};        // miejsca po przecinku przy zapisie (0..3)
        Wpt*     w = nullptr;   int nW = 0, capW = 0;
        char     name[NAME_LEN] = {};       // UTF-8 (z pliku albo nadana)
        bool     relTime = false;           // czas = sekundy pracy T-Decka (bez daty) - slad bez zegara GPS
        uint8_t  spdSrc = 0;                // 0 brak, 1 km/h z pliku, 2 m/s z pliku (przeliczone), 3 wezly, 4 policzona
        uint32_t created = 0;               // UTC zapisu (TRS)
        // licznik elementow pliku (raport)
        int      tracks = 0, lines = 0, points = 0, skipped = 0, decimated = 0;
    };

    typedef void* (*AllocFn)(size_t);
    typedef void* (*ReallocFn)(void*, size_t);
    typedef void  (*FreeFn)(void*);
    void     setAlloc(AllocFn a, ReallocFn r, FreeFn f);      // T-Deck: PSRAM; PC: malloc

    bool     parse(const char* buf, size_t len, Route& out, int maxPts, char* err, size_t errLen);
    void     clear(Route& r);                                  // zwalnia pamiec (Route gotowe do ponownego uzycia)
    bool     reserve(Route& r, int n);                         // miejsce na n punktow (bez zmiany r.n)
    int      addEx(Route& r, const char* name, uint8_t dec);   // nowa tablica (NaN), indeks albo -1
    void     decimate(Route& r, int maxPts);                   // co k-ty punkt (+ poczatki odcinkow i ostatni)
    uint32_t isoToEpoch(const char* s, const char* e);         // ISO 8601 -> UTC [s], 0 = blad
    void     epochToIso(uint32_t t, char* out);                // "2026-11-29T12:03:10Z" (21 B)

    // obliczenia (dystans po kuli, predkosc z punktow)
    double   distM(const Pt& a, const Pt& b);
    double   bearing(const Pt& a, const Pt& b);                // [st.] 0 = polnoc

    // ------------------------------------------------------------------ TRS1: zwarty zapis trasy (ok. 8-12 B / punkt)
    // naglowek 256 B + punkty (flagi obecnosci + roznice varint/zigzag) + punkty nazwane.
    const uint32_t  TRS_HDR = 256;
    struct TrsInfo {                                           // sam naglowek (lista tras bez czytania punktow)
        char     name[NAME_LEN];
        uint32_t n, nW, t0, t1, created;
        float    distM;
        uint8_t  nEx, relTime;
        int32_t  la0, lo0, la1, lo1;
        char     exName[EX_MAX][EXN_LEN];
    };
    size_t   trsSize(const Route& r);                          // gorna granica rozmiaru (bufor)
    size_t   trsEncode(const Route& r, uint8_t* out, size_t cap);      // dlugosc albo 0
    bool     trsDecode(const uint8_t* in, size_t len, Route& r, char* err, size_t errLen);
    bool     trsInfo(const uint8_t* hdr, size_t len, TrsInfo& o);

    // ------------------------------------------------------------------ generator KML kawalkami (strona WWW)
    struct Writer {
        const Route* r = nullptr;
        uint8_t  phase = 0, sub = 0;
        int      seg = 0, a = 0, b = 0, i = 0, wi = 0, exi = 0;
        bool     timed = false;
        char     title[NAME_LEN + 8] = {};
        void     begin(const Route* route);
        size_t   next(char* out, size_t cap);                  // 0 = koniec; cap >= 3072
    };

}

#endif
