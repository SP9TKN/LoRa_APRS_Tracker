/* Klawiatura LILYGO T-Deck Pro (TCA8418, matryca 4x10) - SP9TKN 2026
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 *
 * Zwraca kody jak klawiatura T-Deck / CardKB, ktorych uzywa reszta trackera:
 *   8 = Backspace, 13 = Enter, 27 = ESC (Alt+Q),
 *   180 = lewo (Alt+S), 181 = gora (Alt+E), 182 = dol (Alt+X), 183 = prawo (Alt+F).
 * Shift / Sym / Alt dzialaja jak w Meshtastic: wcisniety raz obowiazuje dla nastepnego klawisza,
 * dwa razy Shift szybko po sobie = CAPS LOCK. Alt+B = podswietlenie klawiatury.
 */

#ifndef TDECKPRO_KEYBOARD_H_
#define TDECKPRO_KEYBOARD_H_

#include <Arduino.h>

namespace TDECKPRO_Keyboard {

    const uint8_t MOD_SHIFT = 0x01;
    const uint8_t MOD_SYM   = 0x02;
    const uint8_t MOD_ALT   = 0x04;
    const uint8_t MOD_CAPS  = 0x08;

    bool    begin();            // true = TCA8418 odpowiada
    void    poll();             // przenies zdarzenia z ukladu do bufora (wolane tez w trakcie odswiezania e-papieru)
    char    read();             // 0 = brak klawisza
    uint8_t modifiers();        // MOD_* aktywne w tej chwili (do wyswietlenia)
    char    toDigit(char c);    // litera z cyfra pod Sym -> cyfra (w=1 ... c=9, mikrofon=0, m=.), inne bez zmian

}

#endif
