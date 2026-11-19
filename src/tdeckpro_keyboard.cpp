/* Klawiatura LILYGO T-Deck Pro (TCA8418, matryca 4x10) - SP9TKN 2026
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 *
 * Uklad klawiszy wg Meshtastic src/input/TDeckProKeyboard.cpp (numer zdarzenia TCA8418 - 1 = rzad*10 + kolumna).
 */

#include <Wire.h>
#include "tdeckpro_keyboard.h"
#include "board_pinout.h"

#ifdef HAS_TCA8418_KEYBOARD

namespace TDECKPRO_Keyboard {

    const uint8_t REG_CFG           = 0x01;
    const uint8_t REG_INT_STAT      = 0x02;
    const uint8_t REG_KEY_LCK_EC    = 0x03;
    const uint8_t REG_KEY_EVENT_A   = 0x04;
    const uint8_t REG_KP_GPIO1      = 0x1D;
    const uint8_t REG_KP_GPIO2      = 0x1E;
    const uint8_t REG_KP_GPIO3      = 0x1F;

    const uint8_t NUM_KEYS          = 35;
    const uint8_t KEY_ALT           = 29;
    const uint8_t KEY_RSHIFT        = 30;
    const uint8_t KEY_SYM           = 31;
    const uint8_t KEY_LSHIFT        = 34;

    const uint8_t KB_LIGHT          = 1;    // wewnetrzny kod: Alt+B

    const uint32_t MOD_TIMEOUT_MS   = 3000;
    const uint32_t CAPS_DOUBLE_MS   = 450;

    // kolumny: zwykly, Shift, Sym, Alt (0 = nic)
    const uint8_t keyMap[NUM_KEYS][4] = {
        {'p', 'P', '@', 0},   {'o', 'O', '+', 0},   {'i', 'I', '-', 0},   {'u', 'U', '_', 0},   {'y', 'Y', ')', 0},
        {'t', 'T', '(', 0},   {'r', 'R', '3', 0},   {'e', 'E', '2', 181}, {'w', 'W', '1', 0},   {'q', 'Q', '#', 27},
        {8, 8, 8, 8},         {'l', 'L', '"', 0},   {'k', 'K', '\'', 0},  {'j', 'J', ';', 0},   {'h', 'H', ':', 0},
        {'g', 'G', '/', 0},   {'f', 'F', '6', 183}, {'d', 'D', '5', 0},   {'s', 'S', '4', 180}, {'a', 'A', '*', 0},
        {13, 13, 13, 13},     {'$', '$', '$', '$'}, {'m', 'M', '.', 0},   {'n', 'N', ',', 0},   {'b', 'B', '!', KB_LIGHT},
        {'v', 'V', '?', 0},   {'c', 'C', '9', 0},   {'x', 'X', '8', 182}, {'z', 'Z', '7', 0},   {0, 0, 0, 0},
        {0, 0, 0, 0},         {0, 0, 0, 0},         {' ', ' ', ' ', ' '}, {'0', '0', '0', '0'}, {0, 0, 0, 0}
        // Alt, prawy Shift, Sym, spacja, mikrofon (= 0), lewy Shift
    };

    bool        present         = false;
    uint8_t     latch           = 0;        // Shift/Sym/Alt na nastepny klawisz
    bool        capsLock        = false;
    uint32_t    latchTime       = 0;
    uint32_t    lastShiftTime   = 0;

    bool writeReg(uint8_t reg, uint8_t value) {
        Wire.beginTransmission(TCA8418_ADDRESS);
        Wire.write(reg);
        Wire.write(value);
        return Wire.endTransmission() == 0;
    }

    int readReg(uint8_t reg) {
        Wire.beginTransmission(TCA8418_ADDRESS);
        Wire.write(reg);
        if (Wire.endTransmission(false) != 0) return -1;
        if (Wire.requestFrom((uint8_t)TCA8418_ADDRESS, (uint8_t)1) != 1) return -1;
        return Wire.read();
    }

    bool begin() {
        pinMode(BOARD_KB_LED, OUTPUT);
        digitalWrite(BOARD_KB_LED, LOW);
        Wire.beginTransmission(TCA8418_ADDRESS);
        if (Wire.endTransmission() != 0) {
            present = false;
            return false;
        }
        writeReg(REG_KP_GPIO1, 0x0F);       // ROW0..ROW3
        writeReg(REG_KP_GPIO2, 0xFF);       // COL0..COL7
        writeReg(REG_KP_GPIO3, 0x03);       // COL8..COL9
        writeReg(REG_CFG, 0x01);            // KE_IEN: zdarzenia klawiszy do kolejki
        for (int i = 0; i < 16; i++) {      // wyczysc stare zdarzenia
            int count = readReg(REG_KEY_LCK_EC);
            if (count <= 0 || (count & 0x0F) == 0) break;
            readReg(REG_KEY_EVENT_A);
        }
        writeReg(REG_INT_STAT, 0x0F);
        present = true;
        return true;
    }

    uint8_t modifiers() {
        if (latch && millis() - latchTime > MOD_TIMEOUT_MS) latch = 0;
        return latch | (capsLock ? MOD_CAPS : 0);
    }

    char keyPressed(uint8_t idx) {
        uint32_t now = millis();
        if (latch && now - latchTime > MOD_TIMEOUT_MS) latch = 0;

        if (idx == KEY_LSHIFT || idx == KEY_RSHIFT) {
            if ((latch & MOD_SHIFT) && now - lastShiftTime < CAPS_DOUBLE_MS) {
                capsLock = !capsLock;           // dwa razy Shift: CAPS LOCK
                latch &= ~MOD_SHIFT;
            } else {
                latch ^= MOD_SHIFT;
            }
            lastShiftTime = now;
            latchTime = now;
            return 0;
        }
        if (idx == KEY_SYM) {
            latch ^= MOD_SYM;
            latchTime = now;
            return 0;
        }
        if (idx == KEY_ALT) {
            latch ^= MOD_ALT;
            latchTime = now;
            return 0;
        }

        uint8_t layer = 0;
        if (latch & MOD_ALT) {
            layer = 3;
        } else if (latch & MOD_SYM) {
            layer = 2;
        }
        uint8_t code = keyMap[idx][layer];
        if (layer == 0) {
            bool shift = ((latch & MOD_SHIFT) != 0) != capsLock;
            if (shift) code = keyMap[idx][1];
        }
        latch = 0;

        if (code == KB_LIGHT) {
            digitalWrite(BOARD_KB_LED, !digitalRead(BOARD_KB_LED));
            return 0;
        }
        return (char)code;
    }

    const uint8_t QUEUE_SIZE = 32;
    char        keyQueue[QUEUE_SIZE];
    uint8_t     queueHead       = 0;
    uint8_t     queueTail       = 0;
    uint32_t    lastPoll        = 0;

    void poll() {
        if (!present) return;
        if (millis() - lastPoll < 5) return;
        lastPoll = millis();
        int count = readReg(REG_KEY_LCK_EC);
        if (count <= 0 || (count & 0x0F) == 0) return;
        int n = count & 0x0F;
        for (int i = 0; i < n; i++) {
            int event = readReg(REG_KEY_EVENT_A);
            if (event <= 0) break;
            if (!(event & 0x80)) continue;          // puszczenie klawisza
            uint8_t key = (event & 0x7F);
            if (key < 1) continue;
            uint8_t idx = key - 1;                  // rzad*10 + kolumna
            if (idx >= NUM_KEYS) continue;
            char c = keyPressed(idx);
            if (c == 0) continue;
            uint8_t next = (queueHead + 1) % QUEUE_SIZE;
            if (next == queueTail) break;           // bufor pelny
            keyQueue[queueHead] = c;
            queueHead = next;
        }
        writeReg(REG_INT_STAT, 0x01);
    }

    char read() {
        if (!present) return 0;
        if (queueHead == queueTail) {
            lastPoll = 0;
            poll();
        }
        if (queueHead == queueTail) return 0;
        char c = keyQueue[queueTail];
        queueTail = (queueTail + 1) % QUEUE_SIZE;
        return c;
    }

    char toDigit(char c) {
        switch (c) {
            case 'w': case 'W': return '1';
            case 'e': case 'E': return '2';
            case 'r': case 'R': return '3';
            case 's': case 'S': return '4';
            case 'd': case 'D': return '5';
            case 'f': case 'F': return '6';
            case 'z': case 'Z': return '7';
            case 'x': case 'X': return '8';
            case 'c': case 'C': return '9';
            case 'm': case 'M': return '.';
            default: return c;
        }
    }

}

#endif
