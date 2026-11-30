/* Radio70 - proba radia FM 70 cm / PMR na SX1262 (T-Deck Plus) - SP9TKN 2026
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 *
 * Pozycja 7 menu glownego. Tracker LoRa APRS stoi (jak POCSAG / GLOS), po wyjsciu wraca.
 */

#ifndef RADIO70_UTILS_H_
#define RADIO70_UTILS_H_

#include <Arduino.h>
#include "board_pinout.h"

#ifdef HAS_RADIO70

namespace RADIO70_Utils {

    bool isActive();
    bool textEntry();                   // 29.11: wpisywanie MHz
    void enter();
    void exit();
    void loop();                                // petla glowna w trybie Radio70
    void processKey(char key);
    void joystick(char key);                    // z przerwania kulki: tylko kolejka
    void serialCommand(const String& l);        // DEV_DIAG: #R70...

    // 18.11: silnik radia dla SSTV (bez ekranu i klawiszy Radio70). src 0 = odbiornik FM, 1 = mikrofon T-Decka.
    bool extBegin(uint32_t hz, uint8_t w, int8_t pwr, uint8_t volume, uint8_t src);
    uint8_t userVol();                          // 21.11: glosnosc Radio70 (0-10) - wspolna z APRS 2m
    void enter2m();                             // 21.11: Radio 2m - ten sam odbiornik, 144-148 MHz, BEZ nadawania
    bool is2m();
    void setUserVol(uint8_t v);                 // ustaw i zapisz (tez w trybie ext: po wyjsciu Radio70 ma te sama)
    void extEnd();
    bool extActive();
    uint8_t extSource();
    void extTune(uint32_t hz, uint8_t w);       // w: indeks szerokosci jak w Radio70 (1 = 12,5 kHz, 2 = 25 kHz)
    void extTuneDoppler(uint32_t hz);           // 21.11: krok Dopplera satelity (bez zerowania toru odbioru)
    void extSetVol(uint8_t v);                  // glosnik (odsluch odbioru) 0-10
    void extSetPwr(int8_t p);                   // moc nadawania -9..22 dBm
    float extRssi();
    bool extSignal();
    bool extSqOpen();                           // blokada szumow otwarta (glosnik / dekoder dostaja fonie)
    void extSetSql(int16_t dbm);                // prog blokady -130 (otwarta) .. -40 dBm
    void extTapNoSql(bool on);                  // 21.11: odczep (dekoder) bez blokady - SQL tylko dla glosnika
    uint32_t extOverruns();                     // probki odczepu zgubione (petla glowna nie nadazala)
    int  extRead(int16_t* out, int maxN);       // fonia 16 kHz (odbiornik albo mikrofon)
    bool extTx(float (*gen)(void*), void* ctx, uint32_t (*quiet)(void*));   // nadawanie: generator probek -1..1 (16 kHz),
                                                // NAN = koniec; quiet = us stalego tonu (wtedy kawalki ekranu)
    bool extTxBusy();
    void extTxStop();
    bool extTxDone();                           // generator doszedl do konca (nie przerwane)
    void extRows(int y0, int y1);               // wyslij wiersze bufora ekranu (przy odbiorze bez luk w fonii)
    void extRect(int x0, int x1, int y0, int y1);   // prostokat (tez w czasie nadawania SSTV - w stalych tonach)
    void extPushRect(int x0, int x1, int y0, int y1);   // 20.11: od razu przez szyne (po klawiszu; krotka luka w fonii)
    bool extBusTake(uint32_t ms);               // szyna SPI dla karty SD (przy odbiorze: luka w fonii)
    void extBusGive();
    void extBeep(uint16_t hz, uint16_t ms);     // sygnal dzwiekowy (glosnik silnika albo zwykly)
    uint32_t extTxPieces();
    uint32_t extTapCount();                     // probki zapisane do odczepu (diagnostyka)
    bool extMicOk();                            // mikrofon otwarty i zadanie czyta
    bool extRowsIdle();                         // nic nie czeka na wyslanie
    void extPushAll();                          // pelny obraz

    int  memCount();                            // 20.11: pamieci Radio70 (PMR 1-16 + M1-M20) - SSTV "M" przy MHz
    bool memEntry(int k, uint32_t& hz, uint8_t& w, String& name);   // false = pusta pozycja (name i tak wypelnione)
    void enterAt(uint32_t hz, uint8_t w);       // 20.11: Radio70 od razu na czestotliwosci (skaner WIDMO, klawisz R)
    void enterSat(uint32_t hz, uint8_t w);      // 21.11: sluchanie satelity (Satelity, klawisz R) - Doppler z SAT_Utils

}

#endif

#endif
