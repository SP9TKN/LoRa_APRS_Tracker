/* Wiadomosci glosowe Codec2 przez LoRa APRS (T-Deck Plus: mikrofon ES7210, glosnik MAX98357A)
 * SP9TKN 2026, This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 *
 * Nagranie -> Codec2 (700C albo 1300) -> czesci jako tekstowe pakiety APRS "{VC..." (voice_proto.h)
 * -> LoRa na biezacym profilu APRS. Trasa: przez digi (WIDE1-1,RFONLY - iGate nie wrzuca do APRS-IS)
 * albo bezposrednio (RFONLY). Przy trasie przez digi T-Deck czeka na powtorzenie kazdej czesci
 * przez digi przed nadaniem nastepnej (inaczej zderzylby sie z digi). Odbior dziala caly czas
 * w zwyklym trackerze; czesci skladane po numerze wiadomosci, duplikaty z digi odrzucane.
 */

#ifndef VOICE_UTILS_H_
#define VOICE_UTILS_H_

#include <Arduino.h>
#include "board_pinout.h"

#ifdef HAS_VOICE

namespace VOICE_Utils {

    void setup();
    void loop();                                // zawsze w petli trackera
    void serialCommand(String l);               // test: wiersz "#V ..." (DIAG_Utils, -D DEV_DIAG)
    bool screenActive();                        // ekran glosu (albo powiadomienie) zajmuje wyswietlacz
    bool textEntry();                           // 29.11: wpisywanie znaku adresata / MHz
    void enter();                               // ekran glosu (menu 8.GLOS)
    void processKey(char key);
    void joystick(char key);                    // z przerwania kulki: tylko kolejka
    void buttonClick();
    void buttonDouble();
    void buttonLongStart();                     // przytrzymanie kulki = PTT: nagrywaj
    void buttonLongStop();                      // puszczenie = wyslij
    void onPacket(const String& packet, int rssi);  // pakiet LoRa APRS (bez "<\xff\x01")
    bool ownFreq();                             // radio na wlasnej czestotliwosci glosu
    bool exclusive();                           // tryb GLOS: tracker wstrzymany (tylko czas z GPS), jak w POCSAG

}

#endif

#endif
