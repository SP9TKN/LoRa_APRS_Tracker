/* NPR: T-Deck w sieci NPR (New Packet Radio, NPR-70 F4HDK / NPRv2) - SP9TKN 2026
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 *
 * 24.11 noc (uzytkownik): "masz robic npr nie stnc", "skup sie na npr", modem NPRv2 = master, T-Deck = klient,
 * profile 12 i 13; "tdeck z t deckiem tym protokolem wysylaly Messages w terminalu www oraz przesylaly pliki";
 * "sterowanie npr V2 tez z panelu www, przerysuj sterowanie od abe".
 *
 * Eter jak NPR-70 / NPRv2: slowo synchronizacji Si4463 45 D2 CC (w eterze A2 4B 33 - Si446x nadaje
 * bajty slowa mlodszym bitem naprzod), preambula >= 16 B, wybielanie PN9 (jak CC1101) od bajtu dlugosci,
 * [dlugosc L][bajt TDMA][FEC NPR-70(srodek)], L + 90 = bajt TDMA + FEC; srodek = [adres klienta + parzystosc]
 * [protokol][bajt segmentacji][tresc >= 63 B]. TDMA: master na poczatku ramki (mod 11: 537 ms) nadaje ramke
 * ALOKACJA (przesuniecia slotow klientow w 10 us), klient nadaje w swoim oknie po synchronizacji mastera; nowy
 * klient zglasza sie adresem 0x7E w oknie wspolnym (SYGNALIZACJA: PROSBA -> ZGODA z pula IP).
 * Dane: IPv4 (protokol 0x02) - T-Deck ma interfejs lwIP "np" (MTU 180: ramka SX1262 max 255 B), czat UDP 7373,
 * pliki TCP 7374. Strona: /npr (panel jak NPRv2, terminal, pliki).
 */

#ifndef NPR_UTILS_H_
#define NPR_UTILS_H_

#include <Arduino.h>
#include "board_pinout.h"

#ifdef HAS_NPR

class AsyncWebServer;

namespace NPR_Utils {

    bool isActive();
    void enter();
    void exit();
    void loop();                                // petla glowna (ekran, czat UDP, polecenia)
    void processKey(char key);
    void webRoutes(AsyncWebServer& server);
    void webPoll();
    void serialCommand(const String& l);        // DEV_DIAG: #NPR...

}

#endif

#endif
