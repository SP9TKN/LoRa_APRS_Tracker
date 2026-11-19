/* Copyright (C) 2026 Ricardo Guzman - CA2RXU
 *
 * This file is part of LoRa APRS Tracker.
 *
 * LoRa APRS Tracker is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * LoRa APRS Tracker is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with LoRa APRS Tracker. If not, see <https://www.gnu.org/licenses/>.
 */

#ifndef UTILS_H_
#define UTILS_H_

#include <Arduino.h>
#include <TimeLib.h>


namespace Utils {

    char    *getMaidenheadLocator(double lat, double lon, uint8_t size);
    String  createDateString(time_t t);
    String  createTimeString(time_t t);
    void    checkStatus();
    void    checkDisplayEcoMode();
    String  getSmartBeaconState();
    void    checkFlashlight();
    void    checkSos();                 // S.O.S.: alarm co 60 s (14.11)
    void    i2cScannerForPeripherals();
    // 15.11 (uzytkownik): czas UTC albo PL (CET/CEST, zmiana zima/lato sama) - Konfiguracja > Czas, wspolny dla
    // ekranu glownego, naglowka, POCSAG, mapy, WIDMA, ISM, Informacji GPS
    bool        timePL();
    void        setTimePL(bool on);
    time_t      toLocal(time_t utc);    // UTC -> wybrany czas
    const char* tzName();               // "PL" / "UTC"
    String      clockTimeStr();         // 16.11: "14:32 PL" / "14:32 UTC" (pasek mapy i dekodera ISM, pod nim data)

}

#endif