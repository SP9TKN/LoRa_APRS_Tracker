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

// LILYGO T-Deck Pro (wersje V1.0 i V1.1) - piny wg LilyGO examples/factory/utilities.h
// Wersja MAX (XL9555) ma inne piny i nie jest obslugiwana.

#ifndef BOARD_PINOUT_H_
#define BOARD_PINOUT_H_

    //  LoRa Radio (SPI wspolne z e-papierem i karta SD)
    #define HAS_SX1262
    #define HAS_TCXO
    #define RADIO_TCXO_VOLTAGE  2.4
    #define RADIO_SCLK_PIN      36
    #define RADIO_MISO_PIN      47
    #define RADIO_MOSI_PIN      33
    #define RADIO_CS_PIN        3
    #define RADIO_RST_PIN       4
    #define RADIO_DIO1_PIN      5
    #define RADIO_BUSY_PIN      6
    #define BOARD_LORA_EN       46      // HIGH = zasilanie SX1262

    //  Display: e-papier GDEQ031T10 240x320 (UC8253)
    #undef  OLED_SDA
    #undef  OLED_SCL
    #undef  OLED_RST
    #define HAS_EPAPER
    #define EPD_CS_PIN          34
    #define EPD_DC_PIN          35
    #define EPD_BUSY_PIN        37
    #define EPD_RST_PIN         -1      // V1.1 ma RST na GPIO16, V1.0 tam ma czujnik swiatla: zostaje programowy start

    //  GPS (MIA-M10Q) - nazwy jak w reszcie trackera: GPS_TX = pin RX procesora
    #define GPS_RX              43
    #define GPS_TX              44
    #define GPS_BAUDRATE        38400
    #define BOARD_GPS_EN        39      // HIGH = zasilanie GPS

    //  OTHER
    #define BOARD_SDCARD_CS     48
    #define BOARD_6609_EN       41      // zasilanie modemu A7682E (wylaczony)
    #define BOARD_MOTOR_PIN     2       // silniczek wibracji
    #define BOARD_KB_LED        42      // podswietlenie klawiatury
    #define BOARD_1V8_EN        38      // V1.0: zasilanie zyroskopu (I2C), V1.1: RST dotyku

    #define BOARD_I2C_SDA       13
    #define BOARD_I2C_SCL       14

    #define HAS_TCA8418_KEYBOARD        // klawiatura 0x34
    #define TCA8418_ADDRESS     0x34
    #define HAS_BQ27220                 // miernik baterii 0x55 (ten sam adres co klawiatura T-Deck!)
    #define BQ27220_ADDRESS     0x55
    #define HAS_BQ25896                 // ladowarka 0x6B
    #define BQ25896_ADDRESS     0x6B

    #define BUTTON_PIN          0       // przycisk BOOT z boku

    #define HAS_POCSAG

#endif
