/* APRS 2m: odbior APRS (AX.25 AFSK 1200) - lista stacji z odlegloscia, pakiety, wiadomosci, mapa. SP9TKN 2026.
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 *
 * 21.11 (uzytkownik: "dekodowanie aprs 2m. ma wyswietlac liste pakietow, ma byc mapa stacji 2m, maja sie wyswietlac
 * odebrane wiadomosci, odleglosc do danej stacji, zrob to podobnie jak w lora aprs"; A na ekranie glownym).
 * Osobny system od LoRa APRS (wlasne listy, plik, mapa). Zrodla: odbiornik FM Radio70 (2 m wprost na SX1262 -
 * eksperyment poza specyfikacja ukladu, albo 70 cm) albo mikrofon (glosnik zewnetrznego radia). Tylko odbior.
 * Ramki z innych modulow (SSTV / satelity, dekoder w tle) trafiaja do tych samych list z oznaczeniem zrodla.
 */

#ifndef APRS2_UTILS_H_
#define APRS2_UTILS_H_

#include <Arduino.h>
#include "board_pinout.h"

#ifdef HAS_APRS2

#include "mesh_utils.h"                         // MapNode (wspolna warstwa mapy)

namespace APRS2_Utils {

    bool isActive();
    bool textEntry();                   // 29.11: wpisywanie wlasnej czestotliwosci
    void enter();
    void exit();
    void loop();
    void processKey(char key);
    void joystick(char key);
    void serialCommand(const String& l);        // DEV_DIAG: #A2...

    // dekoder w tle (SSTV / Radio70 / satelity): te same probki 16 kHz, ramki do list z oznaczeniem zrodla
    enum : uint8_t { SRC_RADIO = 0, SRC_MIC = 1, SRC_SAT = 2, SRC_SSTV = 3, SRC_R70 = 4 };
    void enterSat(uint32_t hz, uint8_t w, const char* name);    // 21.11: Satelity > P - APRS na czestotliwosci satelity (Doppler)
    void bgBegin(uint8_t src, const char* tag);  // tag: np. nazwa satelity (do 12 znakow)
    void bgFeed(const int16_t* x, int n);
    void bgEnd();
    uint32_t bgFrames();                        // ramki z dekodera w tle od bgBegin
    String   bgLast();                          // ostatnia ramka w tle (do paska)

    int  mapNodes(MESH_Utils::MapNode* out, int maxN);  // stacje z pozycja (net = 2) dla MAP_Utils
    int  unreadToMe();                          // nowe wiadomosci do mnie

}

#endif

#endif
