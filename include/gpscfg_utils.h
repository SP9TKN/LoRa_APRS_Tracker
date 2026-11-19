/* GPS u-blox (14.11, uzytkownik: "lepsze odbieranie"): (1) wszystkie systemy naraz - GPS + Galileo + BeiDou +
 * GLONASS + QZSS + SBAS (EGNOS) przez UBX-CFG-VALSET (RAM, przy kazdym starcie od nowa); (2) baza satelitow
 * (UBX-MGA-DBD: almanach, efemerydy) zapisywana do /gpsdb.bin i oddawana odbiornikowi przy starcie razem z ostatnia
 * pozycja = szybszy fix po wlaczeniu. Moduly bez UBX (np. L76K) te ramki ignoruja.
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 */

#ifndef GPSCFG_UTILS_H_
#define GPSCFG_UTILS_H_

#include <Arduino.h>

namespace GPSCFG_Utils {

    void begin();                   // po GPS_Utils::setup(): systemy + baza z pliku (wysylana w petli, bez blokowania)
    void feed(uint8_t c);           // bajty z GPS (obok TinyGPS): ACK/NAK, ramki bazy MGA-DBD
    void loop();                    // wysylanie bazy porcjami, zapis bazy (5 min po fixie, potem co 30 min)
    void saveNow();                 // wylaczenie z menu / restart: zrzut bazy od razu (czeka do 2 s)
    void pollDump();                // zrzut bazy w tle (test #GPSDB)
    String status();                // krotki opis dla testu
    String dbState();               // "brak" / "wczytana (N)" / "zapisana hh:mm UTC" - ekran Informacje GPS

}

#endif
