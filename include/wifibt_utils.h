/* ANALIZATOR WiFi i BT (15.11, uzytkownik: "analizator i tester bt i wifi"): Dodatki -> Analizator WiFi / Analizator BT.
 * Radio LoRa (SX1262) jest osobne - tracker APRS pracuje dalej (odbior, beacony). Tylko analiza i testy wlasnych
 * polaczen: bez rozlaczania cudzych urzadzen, zagluszania i falszywych sieci.
 *
 * WiFi (2,4 GHz): lista sieci, wykres kanalow, miernik sieci (dzwiek), ruch na kanalach + alarm deauth,
 *                 test polaczenia (haslo z klawiatury, IP, ping, DNS, internet, predkosc, zasieg na zywo).
 * BT (tylko LE):  lista urzadzen (producent, typ), szczegoly + miernik (dzwiek), lokalizatory (AirTag, SmartTag,
 *                 Tile, Chipolo, Google) z alarmem "jedzie z Toba", polaczenie i odczyt uslug / baterii / modelu.
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 */

#ifndef WIFIBT_UTILS_H_
#define WIFIBT_UTILS_H_

#include <Arduino.h>

namespace WIFIBT_Utils {

    enum Mode : uint8_t { WIFI = 0, BT = 1 };

    void   enter(uint8_t mode);     // z Dodatkow (menu 66 = WiFi, 67 = BT)
    void   exit();                  // wylacza WiFi / skanowanie BT, wraca do Dodatkow
    bool   isActive();
    bool   textEntry();             // 29.11: haslo do testu polaczenia
    void   loop();                  // skanowanie, dzwiek, rysowanie (tracker pracuje dalej)
    void   processKey(char key);
    void   joystick(char key);      // kulka / przeciagniecie palcem (180..183)
    void   buttonClick();           // klik kulki = w dol
    void   buttonDouble();          // 2x kulka = wstecz
    void   buttonLong();            // przytrzymanie kulki = ENTER
    String diagState();             // test #WB (wersja testowa)
    void   diagCmd(const String& l);    // #WB stan, #WBL lista, #WS siec, #WN urzadzenie BT, #WF sztuczny AirTag

}

#endif
