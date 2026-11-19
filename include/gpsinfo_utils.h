/* INFORMACJE GPS (14.11, uzytkownik): ekran informacji GPS na wzor IC-7100 - niebo z satelitami (zdania GSV/GSA),
 * SAT uzywane/widoczne, wysokosc, szerokosc/dlugosc (st/min/sek), lokator QTH, HDOP, czas UTC.
 * Dodatki -> Informacje GPS; Q / kulka w lewo / przeciagniecie w lewo / 2x kulka = powrot. Tracker pracuje dalej.
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 */

#ifndef GPSINFO_UTILS_H_
#define GPSINFO_UTILS_H_

#include <Arduino.h>

namespace GPSINFO_Utils {

    void feed(char c);              // bajty NMEA z GPS (obok TinyGPS): satelity z GSV, uzywane z GSA
    void enter(int back = 65);      // 16.11: back = menu po wyjsciu (65 Dodatki, 0 ekran glowny - skrot G)
    int  satsUsed();                // 16.11: satelity uzyte do pozycji (GSA wszystkich systemow; bez GSA z GGA)
    void exit();
    bool isActive();
    void loop();
    void processKey(char key);
    void joystick(char key);

}

#endif
