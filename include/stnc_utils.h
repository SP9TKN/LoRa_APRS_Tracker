/* MODEM STNC: T-Deck <-> modem NPRv2 protokolem STNC - SP9TKN 2026
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 *
 * 23/24.11 (uzytkownik): "chcialbym zeby tdecki gadaly z tym modemem" + "na www terminal do pisania modemem oraz
 * modul wysylania i odbierania plikow".
 *
 * Warstwa radiowa jak NPRv2 (nagrania IQ z eteru, sprawdzone CRC):
 *   preambula 0101..., slowo synchronizacji 2D D4 (MSB pierwszy), dalej WYBIELANE PN9 jak CC1101 (x^9+x^5+1,
 *   ziarno 0x1FF, FF E1 1D 9A ...) od pierwszego bajtu: [dlugosc 2 B big-endian][ramka STNC], bez CRC ukladu.
 *   Ramka STNC: [typ|flagi][sesja][trasa][numer][dlugosc tresci 2 B][tresc][CRC16 CCITT 0xFFFF big-endian].
 *   Profile tylko 2GFSK/GMSK (SX1262 nie ma 4GFSK): 25 (dno, kanal wywolawczy), 0, 2, 22, 4, 23, 6, 24, 10, 26.
 *   SX1262: pakiet stalej dlugosci do 255 B - po dwoch pierwszych bajtach dlugosc odbioru przycinana rejestrem
 *   0x06BB; ramki dluzsze niz 253 B (modem w trybie dlugosci auto) nie wchodza.
 * Strona: /modem (czat ogolny, sesja z wybrana stacja, pliki). Ekran: Dodatki albo #STNCON (wersja testowa).
 */

#ifndef STNC_UTILS_H_
#define STNC_UTILS_H_

#include <Arduino.h>
#include "board_pinout.h"

#ifdef HAS_STNC

class AsyncWebServer;

namespace STNC_Utils {

    bool isActive();
    void enter();
    void exit();
    void loop();                                // petla glowna w trybie modemu
    void processKey(char key);
    void webRoutes(AsyncWebServer& server);     // /modem i zapytania strony
    void webPoll();                             // polecenia ze strony (tez gdy tryb modemu wylaczony: wlaczenie)
    void serialCommand(const String& l);        // DEV_DIAG: #STNC...

}

#endif

#endif
