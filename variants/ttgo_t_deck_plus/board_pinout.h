/* Copyright (C) 2026 Ricardo Guzman - CA2RXU
 * 
 * This file is part of LoRa APRS Tracker.
 * 
 * LoRa APRS Tracker is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or 
 * (at your option) any later version.
 * 
 * LoRa APRS Tracker is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 * 
 * You should have received a copy of the GNU General Public License
 * along with LoRa APRS Tracker. If not, see <https://www.gnu.org/licenses/>.
 */

#ifndef BOARD_PINOUT_H_
#define BOARD_PINOUT_H_

    //  LoRa Radio
    #define HAS_SX1262
    #define HAS_TCXO
    #define RADIO_SCLK_PIN      40
    #define RADIO_MISO_PIN      38
    #define RADIO_MOSI_PIN      41
    #define RADIO_CS_PIN        9
    #define RADIO_RST_PIN       17
    #define RADIO_DIO1_PIN      45
    #define RADIO_BUSY_PIN      13

    //  Display
    #undef  OLED_SDA
    #undef  OLED_SCL
    #undef  OLED_RST

    #define HAS_TFT

    //  GPS
    #define GPS_RX              43
    #define GPS_TX              44
    #define GPS_BAUDRATE        38400

    //  OTHER
    #define BATTERY_PIN         4

    #define BOARD_POWERON       10
    #define BOARD_SDCARD_CS     39
    #define BOARD_BL_PIN        42

    #define BOARD_I2C_SDA       18
    #define BOARD_I2C_SCL       8

    //  JOYSTICK
    #define HAS_JOYSTICK
    #define JOYSTICK_CENTER     0
    #define BUTTON_PIN          JOYSTICK_CENTER
    #define JOYSTICK_UP         3   // G S1
    #define JOYSTICK_DOWN       15  // G S3
    #define JOYSTICK_LEFT       1   // G S4
    #define JOYSTICK_RIGHT      2   // G S2

    #define HAS_TOUCHSCREEN
    #define HAS_I2S
    #define DAC_I2S_WS          5
    #define DAC_I2S_DOUT        6
    #define DAC_I2S_BCK         7
    #define SPK_I2S_PORT        I2S_NUM_0
    // Noc 18/19.11 (uzytkownik: "mozesz pracowac cala noc, ale wylacz dzwieki"): wersja testowa z -D QUIET_SOUNDS
    // wysyla do glosnika same zera - wszystkie miejsca naraz (sygnaly, Radio70, GLOS, POCSAG, WIDMO), czas DMA bez zmian.
    // Definicja quietI2sWrite na koncu notification_utils.cpp.
    #if defined(QUIET_SOUNDS) && defined(__cplusplus)
        #include <driver/i2s.h>
        esp_err_t quietI2sWrite(i2s_port_t port, const void* src, size_t size, size_t* written, TickType_t ticks);
        #define i2s_write(p, s, n, w, t) quietI2sWrite(p, s, n, w, t)
    #endif
    #define MIC_I2S_SAMPLE_RATE 16000
    #define MIC_I2S_PORT        I2S_NUM_1
    #define BOARD_ES7210_MCLK   48          // mikrofon ES7210 (I2C 0x40 na SDA 18 / SCL 8)
    #define BOARD_ES7210_LRCK   21
    #define BOARD_ES7210_SCK    47
    #define BOARD_ES7210_DIN    14

    //  POCSAG (SP9TKN): tryb pagera w menu 7.POCSAG, ton z glosnika zamiast wibracji
    #define HAS_POCSAG

    //  WIDMO (SP9TKN 11.11): analizator widma, miernik "lis", skaner - menu 9.WIDMO
    #define HAS_SPECTRUM

    //  MAPA (SP9TKN 14.11): mapa wektorowa OSM (partycja "mapa") + stacje APRS z LoRa - klawisz M
    #define HAS_MAP
    #define HAS_UBLOX_CFG           // 14.11: GPS u-blox - wszystkie systemy satelitow + baza satelitow (szybszy start)
    #define HAS_GPSINFO             // 14.11: Dodatki -> Informacje GPS (niebo z satelitami jak w IC-7100)
    #define HAS_WIFIBT              // 15.11: Dodatki -> Analizator WiFi / Analizator BT (tracker pracuje dalej)
    #define HAS_ISM                 // 15.11: Dodatki -> Dekoder ISM (OOK z RSSI SX1262 -> dekodery rtl_433), w WIDMIE T
    #define APPS_IN_EXTRAS          // 15.11 (uzytkownik): MAPA, POCSAG, GLOS, WIDMO w Dodatkach; menu glowne 1-6 jak CA2RXU
    #define HAS_RADIO70             // 17.11 (uzytkownik): 7.Radio70 - proba radia FM 70 cm / PMR na SX1262
    #define HAS_SSTV                // 18.11 (uzytkownik): Dodatki > SSTV - odbior (Radio70 / mikrofon) i nadawanie (Radio70)
    #define HAS_GAME                // 20.11 (uzytkownik): Dodatki > Wyscigi - auta z gory na drogach mapy, gra przez radio ISM
    #define HAS_MESH                // 20.11 (uzytkownik): Dodatki > Mesh - odbior Meshtastic + MeshCore, lista i mapa wezlow
    #define HAS_SAT                 // 21.11 (uzytkownik): Dodatki > Satelity - przeloty, Doppler, SSTV z ISS przez Radio70
    #define HAS_APRS2               // 21.11 (uzytkownik): A / Dodatki > APRS 2m - odbior AX.25 AFSK 1200, lista, mapa, wiadomosci
    #define HAS_RADIO2M             // 21.11 (uzytkownik): U / Dodatki > Radio 2m - odbior FM 144-148 MHz (bez nadawania)
    #define HAS_NPR                 // 24.11 (uzytkownik): NPR (NPR-70 / NPRv2) - T-Deck klient albo master, IP, czat, pliki, /npr
    #define HAS_STNC                // 23.11 (uzytkownik): modem STNC - T-Deck <-> NPRv2, strona /modem (czat, pliki)
    #define HAS_ROUTES              // 29.11 (uzytkownik): TRASY - KML na T-Decku i w panelu WWW, nagrywanie, odtwarzanie,
                                    // nawigacja 2D (polnoc u gory / adaptacyjna); wymaga HAS_MAP
    #define HAS_WEBAPP              // 22.11 (uzytkownik): strona WWW w tle (WiFi AP): ekran, przyciski skrotow, klawiatura, panel
    #define SCREEN_FLASHLIGHT       // 14.11: latarka = bialy ekran na pelnej jasnosci (T-Deck nie ma diody)
    #define NO_GPIO_LEDS            // 14.11: diody TX / wiadomosc / latarka z konfiguracji pominiete - domyslne piny CA2RXU
                                    // 13 / 2 / 14 to na T-Decku Plus BUSY radia LoRa, kulka w prawo i dane mikrofonu

#endif