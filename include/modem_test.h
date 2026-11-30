/* MODEM - test na stole (23.11, uzytkownik: "rob to i lore na nastawach PL", "testuj jak to idzie na stole") - SP9TKN 2026
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 *
 * Tylko wersja testowa (DEV_DIAG). Paczki miedzy dwoma T-Deckami: #MDMRX na odbiorniku, potem #MDMTX na nadajniku.
 * Tryby (tabela z rozeznania 23.11):
 *   1 = GFSK 300 kb/s, dewiacja 100 kHz, filtr 467 kHz
 *   2 = GFSK 100 kb/s, dewiacja 50 kHz, filtr 312 kHz
 *   3 = GFSK 50 kb/s, dewiacja 25 kHz, filtr 117,3 kHz
 *   4 = LoRa nastawy PL (SF9, BW 125 kHz, CR 4/7)
 * Czestotliwosc 434,300 MHz (434,855 = kanal LoRa APRS PL - paczek testowych tam nie nadajemy), moc -9 dBm
 * (23.11 wieczor, uzytkownik: "zwieksz moc do 15dbm" - moc do wyboru -9..15 dBm; w kazdej paczce znak z konfiguracji).
 * Petla glowna i ekran stoja w czasie testu; potem radio wraca do LoRa APRS (LoRa_Utils::setup).
 */

#ifndef MODEM_TEST_H_
#define MODEM_TEST_H_

#include <Arduino.h>

#ifdef DEV_DIAG

namespace MODEM_TEST {

    // #MDM (tryby), #MDMTX tryb ile bajtow [preambula 0=domyslna] [SPI MHz] [szybko 0/1] [przerwa us] [slowo 2-4 B]
    // [moc -9..15 dBm], #MDMRX tryb sekundy [SPI MHz] [opcje] [slowo], #MDMF 434300|434450, #MDMRSSI kHz s [filtr];
    // screen = ekran z #I ("-" = wolny)
    void serialCommand(const String& l, const char* screen);

}

#endif

#endif
