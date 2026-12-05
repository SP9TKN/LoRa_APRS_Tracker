/* MAPA: mapa wektorowa (OSM) z partycji "mapa" + stacje APRS odebrane przez LoRa (T-Deck Plus) - SP9TKN 2026
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 */

#ifndef MAP_UTILS_H
#define MAP_UTILS_H

#include <Arduino.h>
#include <APRSPacketLib.h>

namespace MAP_Utils {

    bool isActive();
    void enter();                   // klawisz M na ekranie glownym; tracker pracuje dalej (APRS, beacony)
    void listEnter();               // 21.11: klawisz N - lista stacji LoRa APRS z ikonami (jak lista 2 m)
    void exit();
    void loop();                    // na koncu petli trackera: rysowanie po zmianie
    void processKey(char key);
    void joystick(char key);        // kierunek kulki (z kolejki joystick_utils)
    void buttonClick();
    void buttonLong();
    void addStation(const APRSPacket& p, const String& raw = "");     // 17.11: raw = cala ramka (ekran P)
    void stationText(const String& call, const String& text);  // 14.11: opis stacji z mapy (pogoda z ramki bez pozycji)
    void begin();                       // 14.11: setup() - stacje, slad, moje ramki i czas pracy z SPIFFS/NVS
    void stationsTick(bool busy);       // 14.11: z petli glownej - znikanie 1 h, zapis (busy = bez zapisu)
    void saveAll();                     // 14.11: zapis od razu (wylaczenie z menu)
    uint32_t opNow();                   // 15.11: czas pracy T-Decka [s] (tez z poprzednich wlaczen) - lista ISM
    void     opAtLeast(uint32_t v, uint32_t maxJump = 900);   // 20.11: po restarcie czas pracy >= zapisane "ostatnio"
    void     opSave();                  // 20.11: zapis czasu pracy (MESH przy zapisie listy - w trybach radia nie bylo zapisu)
    bool clockOk();                     // 15.11: zegar ustawiony z GPS (data) - lista ISM
    void ownTx();                       // 14.11: moja ramka z pozycja wychodzi - kropka na sladzie
    void ownEcho(const APRSPacket& p);  // 14.11: moja ramka wrocila przez digi - kropka zielona
    void touchEvent(uint8_t ev, uint16_t x, uint16_t y, uint32_t durMs = 0);   // 0 dotkniecie, 1 ruch, 2 puszczenie
    void pinch(uint8_t ev, int16_t x1, int16_t y1, int16_t x2, int16_t y2);     // 14.11: zoom 2 palcami (uklad ekranu)
    bool modal();                       // 14.11: INFO albo pytanie "czyscic?" na mapie (klawisze do mapy)
    bool textEntry();                   // 29.11: TRASY - wpisywanie nazwy (Kulka "tylko pisanie")
    const char* modeName();             // 29.11: "Trasy" / "Nawigacja" / ... (strona WWW), nullptr = zwykla mapa
    uint8_t infoPageNow();              // 29.11: strona INFO biezacego ekranu (INFO_MAP / INFO_TRASY / INFO_NAV)
    bool mapMeta(String& json);         // 29.11: naglowek mapy (strona WWW rysuje mape T-Decka)
    bool mapTile(uint8_t lvl, int tx, int ty, const uint8_t*& data, uint32_t& len);   // surowy kafel (0, 1, 2 = drogi lokalne)

    // LIS (14.11): heatmapa sily sygnalu lisa z miernika WIDMO (WIDMO -> M miernik -> M mapa)
    void foxBegin(uint32_t hz);                         // mapa z kratkami lisa (kratki zostaja, kasuje je tylko K)
    void foxEnd();                                      // powrot do miernika (kratki zostaja)
    void foxLevel(float dbm, int sql);                  // biezacy poziom i blokada z miernika (pasek gorny)
    void foxAdd(double lat, double lon, float dbm);     // najmocniejszy odczyt z 1 s w miejscu pozycji GPS
    void foxTick();                                     // 15.11: zapis kratek co 10 s (miernik zbiera bez mapy)
    void foxSave();                                     // 15.11: zapis kratek od razu (wyjscie z miernika / WIDMO)
    int  foxCells();                                    // 15.11: liczba kratek (napis w mierniku)

    // 14.11: wlasny slad (punkty GPS co >= 10 m, w PSRAM) - na poczatku kazdej petli trackera
    int  trackExportBegin();            // 16.11: KML (panel WWW) - slad z pamieci albo z plikow, liczba punktow
    struct TrackPoint { int32_t la, lo; uint32_t utc; int16_t alt; uint16_t spd10, crs; uint8_t sats, hdop10; uint32_t op; };
                                        // 29.11: op = czas pracy T-Decka [s] (przejazdy w TRASY bez zegara GPS)
    bool trackExportPoint(int i, TrackPoint& p);    // 17.11: i od najstarszego, [1e-6 st.], braki: alt INT16_MIN, 0xFFFF, 0, 255
    void setTrackColor(uint16_t c);     // 17.11: kolor mojego sladu (#MAPTRK - wybor w testowej)
    void setDim(bool on);               // 16.11: przygaszenie mapy pod stacjami i sladem (#MAPDIM)
    void trackTick();
    int  trackDeleteOps(uint32_t op0, uint32_t op1, uint32_t t0 = 0, uint32_t t1 = 0);  // 30.11: TRASY K - punkty sladu
                                                        // (i moje ramki) z czasu pracy [op0, op1]; 01.12: + UTC [t0, t1]

    // 20.11 gra WYSCIGI: plansza z drog mapy (bufor RGB565 z zamienionymi bajtami jak sprite), grubosc/kolor kazdej klasy
    bool renderForGame(uint16_t* buf, int w, int h, double lat, double lon, float mpp, const uint8_t* widthByClass,
                       const uint16_t* colorByClass);
    bool gameCenter(double& lat, double& lon);      // true = pozycja GPS, false = srodek ostatniego widoku mapy
    struct GameTown { double lat, lon; float km; uint8_t cls; char name[24]; };
    int  nearTowns(double lat, double lon, float radiusKm, GameTown* out, int maxN);   // miasta (klasy 0-2) od najblizszego

    // 20.11 MESH: wezly Meshtastic / MeshCore z pozycja (MESH_Utils::mapNode) zamiast stacji APRS
    void meshBegin(int focus = -1);                 // focus = indeks MESH_Utils::mapNode (wybrany), -1 = wszystkie
    void meshEnd();
    bool meshSelected(uint32_t& id, uint8_t& net);      // 21.11: wybrany wezel na mapie MESH (ENTER = jego szczegoly)
    void aprs2Begin(int focus, void (*pushFn)(int x, int y, int w, int h), void (*invFn)());
                                                        // 21.11: mapa stacji APRS 2 m (warstwa jak MESH, net = 2);
                                                        // obraz przez modul (silnik Radio70 trzyma szyne SPI)
    void meshRefresh();                             // nowy wezel / pozycja (przerysowanie)

    // 21.11 SATELITA: slad naziemny (-30..+70 min), zasieg radiowy, pozycja (SATELITY -> M)
    void satBegin(const char* name, double qthLat, double qthLon);  // srodek na QTH (krzyzyk), ENTER: satelita / QTH
    void satEnd();
    void satSet(double lat, double lon, float footKm, const float* tla, const float* tlo, int n, const String& l1, const String& l2);

    // SONDA na mapie (14.11): SONDA -> M; dekoder podaje pozycje, WIDMO teksty paska gornego
    void sondeBegin();
    void sondeEnd();
    void sondePoint(double lat, double lon, float alt);
    void sondeReset();                                  // inna sonda / czestotliwosc: slad od nowa
    void sondeText(const String& l1, const String& l2);
    #ifdef DEV_DIAG
        void diagInfo();                                // #I: slad, kratki, sonda, mapa
        void diagAge(int minutes, const String& call);  // #MAPAGE: postarzenie stacji (test znikania)
        void diagSave();                                // #MAPSAVE: zapis listy stacji
        void diagSaveTime(int n, int hist, int rawLen); // 17.11 #MAPSTT n hist ramka: czas zapisu listy (pomiar)
        void diagDemo(int kmh, int crs);                // 16.11 #MAPDEMO: slad pokazowy (RAM) + predkosc/kurs; -1 koniec
        void diagView(double lat, double lon, float mpp);   // 21.11 #MAPVIEW lat lon mpp: widok mapy (zapis)
    #endif

}

#endif
