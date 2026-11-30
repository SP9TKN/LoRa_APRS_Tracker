/* TRASY: zapisane trasy (KML), przejazdy z wlasnego sladu, nagrywanie, odtwarzanie i nawigacja 2D - SP9TKN 2026
 *
 * 29.11 (uzytkownik): "Pliki .kml aby byly dekodowalne juz prosto w samym LilyGO oraz w panelu www i zeby dalo sie
 * wyeksportowac fajne zdjecia z niego ... obsluga predkosci punktow, wszystkich danych z .kml", "Odtwarzanie trasy
 * ... tryb nawigacji - ale nie 3d tylko 2d - z mozliwoscia polnocy u gory i adaptacyjnej polnocy", "mozliwosc
 * zapisania kilku roznych kml nagranych na t decku, mozliwosc odtworzenia ich i nawigacji po swoich zapisanych
 * sladach tez ma byc", w panelu WWW "mapa ta obecna" (mapa T-Decka).
 *
 * Ekrany sa czescia modulu MAPA (R na mapie): lista tras -> szczegoly -> M mapa / O odtwarzanie / V nawigacja.
 * Trasy: zapisane (pliki /t_*.trs w SPIFFS: z KML z panelu WWW, nagrane N albo zapisane Z z przejazdu) i przejazdy
 * z wlasnego sladu GPS (podzial po przerwie > 15 min albo skoku > 1 km). Dekoder KML: kml_parse.h.
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 */

#ifndef ROUTE_UTILS_H_
#define ROUTE_UTILS_H_

#include <Arduino.h>
#include "kml_parse.h"

class AsyncWebServer;

namespace ROUTE_Utils {

    void begin();                               // setup(): pamiec PSRAM dla tras, stan nagrywania

    // ekrany TRASY (w module mapy)
    enum Act : uint8_t { A_NONE, A_EXIT, A_MAP, A_PLAY, A_NAV };
    void    screenEnter();                      // lista tras (od nowa)
    void    screenBack();                       // powrot z mapy / odtwarzania do szczegolow trasy
    uint8_t screenKey(uint8_t k);               // klawisz / kulka (180..183) -> Act
    void    screenTouch(uint8_t ev, uint16_t x, uint16_t y);
    void    screenDraw();                       // rysuje, gdy cos sie zmienilo (albo co 1 s: nagrywanie)
    bool    screenDirty();
    bool    textEntry();                        // wpisywanie nazwy trasy (Kulka "tylko pisanie")
    void    screenInvalidate();                 // po INFO / okienku: narysuj od nowa
    String  asciiName(const char* utf8, int maxLen);    // nazwa z KML na ekran (bez polskich liter)

    // trasa wybrana: mapa, odtwarzanie, nawigacja
    const KML::Route* shown();                  // nullptr = brak
    const float* cumDist();                     // dystans od startu [m] w kazdym punkcie
    float   totalDist();
    float   speedScale();                       // gorna granica skali kolorow [km/h] (95 % punktow)
    uint16_t speedColor(float kmh);             // RGB565 wg skali tej trasy
    String  shownTitle();                       // krotka nazwa (bez polskich liter)

    // odtwarzanie (znacznik jedzie w rytmie zapisanego czasu)
    struct Pos {
        double   lat, lon;
        float    crs, kmh, alt;                 // alt NAN = brak; kmh < 0 = brak
        uint32_t t;                             // czas punktu (UTC albo czas pracy - relTime), 0 = brak
        bool     rel, end, paused, gap;         // gap = przeskok postoju
        int      idx;                           // punkt przed znacznikiem (do kolorowania przejechanej czesci)
        float    mult, distM, totalM;
        uint32_t pbNow, pbTotal;                // sekundy odtwarzania (postoje skrocone)
    };
    void    replayStart();
    void    replayTick();                       // z petli mapy
    bool    replayPos(Pos& p);
    bool    replayKey(uint8_t k);               // ENTER/spacja pauza, Y/U predkosc, A/D (kulka lewo/prawo) -/+ 1 min

    // nawigacja po wybranej trasie (na zywo)
    bool    navProgress(double lat, double lon, float& remainM, float& offM, int& idx);

    // nagrywanie (N na liscie): znacznik poczatku w moim sladzie, zapis przy zatrzymaniu
    bool    recording();
    uint32_t recSeconds();

    #ifdef HAS_WEBAPP
        void webRegister(AsyncWebServer& s);    // /trasy, /trasa.kml, /kml-upload, /kml-stan, /trasa-usun, /trasa-zapisz
    #endif
    void    webPoll();                          // petla glowna: zadania strony (zapis do SPIFFS)

    #ifdef DEV_DIAG
        void diagCmd(const String& l);          // #TR... (lista, otworz, odtwarzanie, test KML)
    #endif

}

#endif
