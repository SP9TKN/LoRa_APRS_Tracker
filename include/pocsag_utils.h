/* Tryb POCSAG 512/1200/2400 na SX1262 (LILYGO T-Deck Pro i T-Deck Plus) - SP9TKN 2026
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 *
 * Radio jest jedno: w trybie POCSAG LoRa APRS stoi (bez beaconow i wiadomosci APRS),
 * po wyjsciu tracker wraca do LoRa. Po wlaczeniu zawsze startuje zwykly tracker.
 */

#ifndef POCSAG_UTILS_H_
#define POCSAG_UTILS_H_

#include <Arduino.h>
#include "board_pinout.h"

#ifdef HAS_POCSAG

namespace POCSAG_Utils {

    void setup();               // po LoRa_Utils::setup(): wczytaj ustawienia i historie (start zawsze w CA2RXU)
    bool isActive();
    bool textEntry();                   // 29.11: pisanie (tresc, pole ustawien) - Kulka "tylko pisanie"
    void enter();               // przelacz radio na POCSAG
    void exit();                // powrot do LoRa APRS
    void loop();                // glowna petla w trybie POCSAG
    void serviceRadio();        // odbior paczek z radia (wolane tez w trakcie odswiezania e-papieru)
    void processKey(char key);
    void buttonSingle();        // Pro: przycisk z boku / Plus: klik kulki = w dol
    void buttonDouble();        //      2x = wstecz
    void buttonLong();          //      dlugo = wybierz
    void joystick(char key);    // Plus: kierunek kulki z przerwania (181/182/180/183), obsluga w loop()

}

#endif

#endif
