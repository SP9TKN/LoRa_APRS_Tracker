/* MESH: odbiornik sieci Meshtastic i MeshCore na SX1262 (lista wezlow, wiadomosci, pakiety, mapa) - SP9TKN 2026
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 *
 * Dodatki > Mesh albo E na ekranie glownym. Tracker LoRa APRS stoi (jak Radio70 / SSTV), po wyjsciu wraca.
 */

#ifndef MESH_UTILS_H_
#define MESH_UTILS_H_

#include <Arduino.h>
#include "board_pinout.h"

#ifdef HAS_MESH

namespace MESH_Utils {

    bool isActive();
    bool textEntry();                   // 29.11: nazwa kanalu MeshCore
    void enter();
    void exit();
    void loop();                                // petla glowna w czasie odbioru
    void processKey(char key);
    void joystick(char key);                    // kulka (z kolejki joystick_utils, petla glowna)
    void serialCommand(const String& l);        // DEV_DIAG: #MESH...

    struct MapNode {                            // wezel z pozycja - warstwa mapy (MAP_Utils, tryb mesh)
        double   lat, lon;
        uint8_t  net;                           // 0 Meshtastic, 1 MeshCore
        uint32_t id;                            // numer wezla (MT) / poczatek klucza (MC)
        char     name[13];
        uint32_t ageS;                          // sekundy od ostatniego odbioru
        int16_t  rssi;
    };
    int  mapCount();
    bool mapNode(int i, MapNode& n);
    int  mapNodes(MapNode* out, int maxN);      // 20.11: wszystkie z pozycja naraz (500 wezlow - bez O(n^2))
    int  trackOf(uint32_t id, uint8_t net, float* la, float* lo, int maxN);    // slad z historii (od najstarszej)

}

#endif

#endif
