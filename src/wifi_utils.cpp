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

#include <logger.h>
#include <WiFi.h>
#include "configuration.h"
#include "web_utils.h"
#include "webapp_utils.h"            // 22.11: strona WWW w tle (naglowek sam sprawdza HAS_WEBAPP)
#ifdef HAS_SSTV
    #include "sstv_utils.h"         // 22.11: zlecenia plikow SSTV w trybie KONFIG
#endif
#include "display.h"
#include "lora_utils.h"
#include "gps_utils.h"
#include "keyboard_utils.h"
#include "board_pinout.h"

extern LoraType     *currentLoRaType;
extern bool         gpsIsActive;
extern uint8_t      loraIndex;
extern bool         disableGPS;

extern      Configuration       Config;
extern      logging::Logger     logger;

uint32_t    noClientsTime        = 0;


namespace WIFI_Utils {

    void startAutoAP() {
        WiFi.mode(WIFI_MODE_NULL);
        WiFi.mode(WIFI_AP);
        WiFi.softAP("LoRaTracker-AP", Config.wifiAP.password);
        #ifdef RPC_MicroTracker
            digitalWrite(15, LOW);    // Led WiFI
        #endif
    }

    void checkIfWiFiAP() {
        #ifdef HAS_WEBAPP
            if (Config.wifiAP.active && Config.beacons[0].callsign != "NOCALL-7") {    // 22.11: strona WWW w tle
                Config.wifiAP.active = false;           // jednorazowo jak wczesniej
                Config.writeFile();
                WEBAPP_Utils::requestStart();           // start w pierwszym przebiegu petli (po setup)
                WiFi.mode(WIFI_OFF);
                return;
            }
        #endif
        if (Config.wifiAP.active || Config.beacons[0].callsign == "NOCALL-7"){
            if (Config.wifiAP.active) {             // 15.11 (uzytkownik): tryb WWW z menu (3x kulka) jednorazowo -
                Config.wifiAP.active = false;       // restart albo wylaczenie zasilania wraca do zwyklego trackera
                Config.writeFile();                 // (wczesniej wyjscie tylko przez Zapisz albo 2 min bez klienta)
                #if !defined(HAS_AXP192) && !defined(HAS_AXP2101)
                    disableGPS = Config.disableGPS; // POWER_Utils::setup wylaczyl GPS przez flage AP - w WWW GPS ma dzialac
                #endif                              // (Wyslij beacon teraz)
            }
            #if defined(TTGO_T_DECK_GPS) || defined(TTGO_T_DECK_PLUS)    // 16.11 (uzytkownik): wyjscie bez wylaczania
                displayShow(" LoRa APRS", "  ** KONFIG. WWW **","", "WiFiAP:LoRaTracker-AP", "IP    :   192.168.4.1","Klawisz/kulka = wyjscie");
            #else
                displayShow(" LoRa APRS", "  ** KONFIG. WWW **","", "WiFiAP:LoRaTracker-AP", "IP    :   192.168.4.1","");
            #endif
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_WARN, "Main", "WebConfiguration Started!");
            startAutoAP();
            WEB_Utils::setup();
            GPS_Utils::setup();             // 14.11: w trybie WWW tez GPS i odbior LoRa (beacon ze strony, lista pakietow)
            currentLoRaType = &Config.loraTypes[loraIndex];     // jak w setup() przed LoRa_Utils::setup()
            LoRa_Utils::setup();
            #if defined(TTGO_T_DECK_GPS) || defined(TTGO_T_DECK_PLUS)
                pinMode(BUTTON_PIN, INPUT_PULLUP);      // klik kulki (przed BUTTON_Utils::setup)
                const uint32_t apStartMs = millis();
                uint32_t apKeyMs = 0;
            #endif
            while (true) {
                #if defined(TTGO_T_DECK_GPS) || defined(TTGO_T_DECK_PLUS)
                    // 16.11 (uzytkownik: "wylaczenie konfiguracji www ap, jesli blednie w nia wszedlem"): klawisz albo klik
                    // kulki (po 3 s od startu - nie ten z wejscia) = restart do zwyklego trackera; flaga WWW juz skasowana.
                    if (Config.beacons[0].callsign != "NOCALL-7" && millis() - apStartMs > 3000 && millis() - apKeyMs >= 50) {
                        apKeyMs = millis();
                        if (KEYBOARD_Utils::anyKeyRaw() || digitalRead(BUTTON_PIN) == LOW) {
                            logger.log(logging::LoggerLevel::LOGGER_LEVEL_WARN, "Main", "WebConfiguration: wyjscie klawiszem");
                            displayShow("", "", "  WYLACZAM WiFi AP", 1000);
                            WiFi.softAPdisconnect(true);
                            ESP.restart();
                        }
                    }
                #endif
                if (gpsIsActive) GPS_Utils::getData();
                ReceivedLoRaPacket rx = LoRa_Utils::receivePacket();
                if (rx.text.length() > 3) WEB_Utils::addReceivedPacket(rx.text.substring(3), rx.rssi, rx.snr);
                WEB_Utils::serviceBeacon();
                #ifdef HAS_SSTV
                    SSTV_Utils::webPoll();      // 22.11: pliki SSTV ze strony (zlecenia - karta tylko z petli)
                #endif
                if (WiFi.softAPgetStationNum() > 0) {
                    noClientsTime = 0;
                } else {
                    if (noClientsTime == 0) {
                        noClientsTime = millis();
                    } else if ((millis() - noClientsTime) > 2 * 60 * 1000) {
                        logger.log(logging::LoggerLevel::LOGGER_LEVEL_WARN, "Main", "WebConfiguration Stopped!");
                        displayShow("", "", "  WYLACZAM WiFi AP", 2000);
                        #ifdef RPC_MicroTracker
                            digitalWrite(15, HIGH);    // Led WiFI
                        #endif
                        Config.wifiAP.active = false;
                        Config.writeFile();
                        WiFi.softAPdisconnect(true);
                        ESP.restart();
                    }
                }
            }
        } else {
            WiFi.mode(WIFI_OFF);
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_DEBUG, "Main", "WiFi controller stopped");
        }
    }
}