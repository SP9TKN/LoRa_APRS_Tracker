/* WIDMO: analizator widma, miernik sygnalu ("lis") i skaner na SX1262 (T-Deck Plus) - SP9TKN 2026
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 */

#ifndef SPECTRUM_UTILS_H
#define SPECTRUM_UTILS_H

#include <Arduino.h>

namespace SPECTRUM_Utils {

    bool isActive();
    bool textEntry();                   // 29.11: wpisywanie MHz / zakresu
    void enter();                   // menu 9.WIDMO: radio przejete (FSK), LoRa APRS wstrzymany
    void enterIsm();                // 15.11: Dodatki -> Dekoder ISM (WIDMO od razu na ekranie DEKODER ISM)
    void exit();                    // radio z powrotem w LoRa APRS
    void loop();
    void processKey(char key);
    void joystick(char key);        // kierunek kulki (z kolejki joystick_utils)
    void buttonClick();             // klik kulki = ENTER
    void buttonLong();              // dlugo = wstecz
    void buttonDouble();            // 2x = wstecz
    void ismSaveNow();              // 15.11: wylaczenie z menu - lista ISM do pliku (tylko po zmianie)
    #ifdef DEV_DIAG
        void diagSonde(double lat, double lon, float alt);     // #Q: pozycja sondy bez radia (test mapy sondy)
        void diagOok(const String& args);   // 15.11 #OOK hz bw czekaj_ms nagraj_ms prog_db szybki: proba OOK z RSSI
        void diagIsm();                     // 15.11 #ISM: stan dekodera ISM i lista
        void diagIsmAge(int minutes);       // 15.11 #ISMAGE min: lista starsza o min (znikanie po 24 h)
        void diagIsmSave();                 // 15.11 #ISMSAVE: zapis listy od razu
        void diagIsmRaw(bool on);           // 15.11 #ISMRAW 1/0: surowe impulsy paczek ISM na USB (analiza nieznanych)
        void diagRtlProf();                 // 16.11 noc #RTLPROF: 25 najwolniejszych dekoderow rtl_433 na ESP32 (zeruje)
        void diagRtlBench();                // 16.11 #RTLBENCH: ostatnia dluga paczka ponownie (prio 1 / prio 10 / RAM wewn.)
        void diagIsmGlitch(int us);         // 15.11 #ISMGL n: prog scalania krotkich odcinkow [us] (A/B)
        void diagIsmSet(const char* name, int v);   // 15.11 noc #ISMSET trg/wyg/tmin/bok wartosc (A/B czulosci)
        void diagFskTest(const String& hex);        // 17.11 #FSKT hex: ramka Ecowitt / Fine Offset do dekoderow
        void diagFmTx(uint32_t hz, int tone, int dev, int sec, int pwr, int mode, int p1, int p2, int p3);   // 17.11 #FMTX
        void diagFmRx(uint32_t hz, int mode, int ms, int p1, int p2);          // 17.11 #FMRX: proby odbioru FM
        void diagRegDiff(uint32_t hz1, uint32_t hz2, uint16_t addr, int len);  // 17.11 #FRDIFF
        void diagRegRead(uint16_t addr, int len);                              // 17.11 #FREG
        void diagIsmSlideSafe(int on);      // 15.11 noc #ISMSUW 0/1: suwak SKAN w nagraniu tylko w ciszy (A/B)
        void diagIsmCollide(int on);        // 15.11 noc #ISMKOL 0/1: drugie ciecie paczek z kolizja (A/B)
        void diagIsmAdaptive(int on);       // 15.11 #ISMADT 0/1: prog paczki w polowie dB szum-szczyt (A/B)
        void diagIsmFill(int n);            // 15.11 #ISMFILL n: lista sztucznie do n (pomiar zapisu)
    #endif

}

#endif
