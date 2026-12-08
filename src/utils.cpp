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

#include <APRSPacketLib.h>
#include "tocall.h"                 // 08.12: TOCALL APZTKN (T-Deck)
#include <logger.h>
#include <Wire.h>
#include "configuration.h"
#include "board_pinout.h"
#include "lora_utils.h"
#include "display.h"
#include "utils.h"
#include <TinyGPS++.h>
#include <Preferences.h>

extern TinyGPSPlus              gps;
extern bool                     sosActive;
#ifdef HAS_TCA8418_KEYBOARD
#include "tdeckpro_keyboard.h"
#endif

extern Beacon                   *currentBeacon;
extern Configuration            Config;
extern logging::Logger          logger;

extern uint32_t                 lastTx;
extern uint32_t                 lastTxTime;

extern bool                     displayEcoMode;
extern uint32_t                 displayTime;
extern bool                     displayState;
extern int                      menuDisplay;
extern String                   versionDate;
extern bool                     flashlight;

extern bool                     statusUpdate;

uint32_t    statusTime          = millis();
uint8_t     wxModuleAddress     = 0x00;
uint8_t     keyboardAddress     = 0x00;
uint8_t     touchModuleAddress  = 0x00;


namespace Utils {

    static char locator[11];    // letterize and getMaidenheadLocator functions are Copyright (c) 2021 Mateusz Salwach - MIT License

    static char letterize(int x) {
        return (char) x + 65;
    }

    char *getMaidenheadLocator(double lat, double lon, uint8_t size) {
        double LON_F[]={20,2.0,0.083333,0.008333,0.0003472083333333333};
        double LAT_F[]={10,1.0,0.0416665,0.004166,0.0001735833333333333};
        int i;
        lon += 180;
        lat += 90;

        if (size <= 0 || size > 10) size = 6;
        size/=2; size*=2;

        for (i = 0; i < size/2; i++) {
            if (i % 2 == 1) {
                locator[i*2] = (char) (lon/LON_F[i] + '0');
                locator[i*2+1] = (char) (lat/LAT_F[i] + '0');
            } else {
                locator[i*2] = letterize((int) (lon/LON_F[i]));
                locator[i*2+1] = letterize((int) (lat/LAT_F[i]));
            }
            lon = fmod(lon, LON_F[i]);
            lat = fmod(lat, LAT_F[i]);
        }
        locator[i*2]=0;
        return locator;
    }

    static String padding(unsigned int number, unsigned int width) {
        String result;
        String num(number);
        if (num.length() > width) width = num.length();
        for (unsigned int i = 0; i < width - num.length(); i++) {
            result.concat('0');
        }
        result.concat(num);
        return result;
    }

    // ------------------------------------------------------------------ 15.11: czas UTC / PL (Konfiguracja > Czas)
    static int8_t tzPL = -1;                    // -1 = jeszcze nie wczytane z NVS

    bool timePL() {
        if (tzPL < 0) {
            tzPL = 1;                           // domyslnie PL (tak mial dotad POCSAG)
            Preferences p;
            if (p.begin("czas", true)) {
                tzPL = p.getBool("pl", true) ? 1 : 0;
                p.end();
            }
        }
        return tzPL == 1;
    }

    void setTimePL(bool on) {
        tzPL = on ? 1 : 0;
        Preferences p;
        if (p.begin("czas", false)) {
            p.putBool("pl", on);
            p.end();
        }
    }

    static time_t lastSundayUtc(int y, int m) { // ostatnia niedziela marca / pazdziernika, 01:00 UTC (zmiana czasu w UE)
        tmElements_t tm;
        tm.Year   = y - 1970;
        tm.Month  = m;
        tm.Day    = 31;
        tm.Hour   = 1;
        tm.Minute = 0;
        tm.Second = 0;
        time_t t = makeTime(tm);
        return t - (time_t)(weekday(t) - 1) * SECS_PER_DAY;
    }

    time_t toLocal(time_t utc) {
        if (!timePL() || utc < 86400) return utc;   // zegar nieustawiony: bez przesuniecia
        int y = year(utc);
        bool summer = utc >= lastSundayUtc(y, 3) && utc < lastSundayUtc(y, 10);
        return utc + (summer ? 7200 : 3600);
    }

    const char* tzName() {
        return timePL() ? "PL" : "UTC";
    }

    String clockTimeStr() {                     // 16.11 (uzytkownik): godzina z oznaczeniem PL / UTC (mapa, ISM)
        char b[12];
        const time_t lt = toLocal(now());
        if (timeStatus() == timeNotSet || year() < 2026) snprintf(b, sizeof(b), "--:-- %s", tzName());
        else snprintf(b, sizeof(b), "%02d:%02d %s", hour(lt), minute(lt), tzName());
        return String(b);
    }

    String createDateString(time_t t) {
        if (year(t) < 2026) return "----------";      // 15.11 (uzytkownik): brak daty z GPS = kreski, nie "????-??-??"
        String dateString = padding(year(t), 4);
        dateString += "-";
        dateString += padding(month(t), 2);
        dateString += "-";
        dateString += padding(day(t), 2);
        return dateString;
    }

    String createTimeString(time_t t) {
        if (timeStatus() == timeNotSet || year(t) < 2026) return "--:--:--";  // 15.11: brak czasu z GPS = kreski
        String timeString = padding(hour(t), 2);
        timeString += ":";
        timeString += padding(minute(t), 2);
        timeString += ":";
        timeString += padding(second(t), 2);
        return timeString;
    }

    void checkStatus() {
        if (statusUpdate) {
            if (currentBeacon->status == "") {
                statusUpdate = false;
            } else {
                uint32_t currentTime = millis();
                uint32_t statusTx = currentTime - statusTime;
                lastTx = currentTime - lastTxTime;
                if (statusTx > 10 * 60 * 1000 && lastTx > 10 * 1000) {
                    LoRa_Utils::sendNewPacket(APRSPacketLib::generateStatusPacket(currentBeacon->callsign, APRS_TOCALL, Config.path, currentBeacon->status));
                    statusUpdate = false;
                }
            }
        }
    }

    // S.O.S. (14.11): co 60 s alarm Mic-E "Emergency" z pozycja i komentarzem SOS; bez fixu GPS status alarmowy;
    // po wylaczeniu jeden status "SOS cancelled"
    uint32_t    sosLastMs   = 0;
    bool        sosWas      = false;

    void checkSos() {
        uint32_t now = millis();
        if (!sosActive) {
            if (sosWas) {
                sosWas = false;
                LoRa_Utils::sendNewPacket(APRSPacketLib::generateStatusPacket(currentBeacon->callsign, APRS_TOCALL, Config.path, "SOS cancelled"));
                logger.log(logging::LoggerLevel::LOGGER_LEVEL_WARN, "SOS", "%s", "SOS cancelled");
            }
            return;
        }
        if (sosWas && now - sosLastMs < 60000) return;
        sosWas    = true;
        sosLastMs = now;
        if (gps.location.isValid() && gps.location.age() < 120000) {
            String packet = APRSPacketLib::generateMiceGPSBeaconPacket("000", currentBeacon->callsign, currentBeacon->symbol, currentBeacon->overlay,
                                                                       Config.path, gps.location.lat(), gps.location.lng(), gps.course.deg(),
                                                                       gps.speed.knots(), gps.altitude.meters());
            LoRa_Utils::sendNewPacket(packet + " SOS EMERGENCY");
        } else {
            LoRa_Utils::sendNewPacket(APRSPacketLib::generateStatusPacket(currentBeacon->callsign, APRS_TOCALL, Config.path, "EMERGENCY SOS - no GPS fix"));
        }
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_WARN, "SOS", "%s", "SOS beacon sent");
    }

    void checkDisplayEcoMode() {
        #ifdef SCREEN_FLASHLIGHT
            if (flashlight) return;             // latarka swieci: ekran nie gasnie
        #endif
        if (displayState && displayEcoMode && menuDisplay == 0) {
            uint32_t currentTime = millis();
            uint32_t lastDisplayTime = currentTime - displayTime;
            if (currentTime > 10 * 1000 && lastDisplayTime >= Config.display.timeout * 1000) {
                displayToggle(false);
                displayState = false;
            }
        }
    }

    String getSmartBeaconState() {
        if (currentBeacon->smartBeaconActive) return "On";
        return "Off";
    }

    void checkFlashlight() {
        #ifdef SCREEN_FLASHLIGHT                // 14.11: bialy ekran zamiast diody (wlacza menu Dodatki, gasi dowolny klawisz)
            static bool shown = false;
            if (flashlight != shown) {
                shown = flashlight;
                flashlightScreen(flashlight);
            }
            return;
        #endif
        if (!Config.notification.ledFlashlight || Config.notification.ledFlashlightPin < 0) return;    // flashlight disabled or invalid pin: don't touch any pin
        bool desiredState       = flashlight ? HIGH : LOW;
        uint8_t flashlightPin   = Config.notification.ledFlashlightPin;
        if (desiredState != digitalRead(flashlightPin)) digitalWrite(flashlightPin, desiredState);
    }

    void i2cScannerForPeripherals() {
        uint8_t err, addr;
        if (Config.telemetry.active) {
            for (addr = 1; addr < 0x7F; addr++) {
                #if defined(HELTEC_V3_GPS) || defined(HELTEC_V3_2_GPS)
                    Wire1.beginTransmission(addr);
                    err = Wire1.endTransmission();
                #else
                    Wire.beginTransmission(addr);
                    err = Wire.endTransmission();
                #endif
                if (err == 0) {
                    //Serial.println(addr); this shows any connected board to I2C
                    if (addr == 0x76 || addr == 0x77) {
                        wxModuleAddress = addr;
                        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "Main", "Wx Module Connected to I2C");
                    }
                }
            }
        }

        #if defined(HAS_TCA8418_KEYBOARD)
            // T-Deck Pro: klawiatura TCA8418 (0x34). Pod 0x55 jest tu miernik baterii BQ27220, nie klawiatura!
            if (TDECKPRO_Keyboard::begin()) {
                keyboardAddress = TCA8418_ADDRESS;
                logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "Main", "T-Deck Pro Keyboard (TCA8418) Connected to I2C");
            }
        #elif defined(TTGO_T_DECK_GPS) || defined(TTGO_T_DECK_PLUS)
            // 0,5 s po wlaczeniu zasilania peryferiow: bez tego kontroler dotyku (GT911) w SP9TKN-8 nie odpowiadal,
            // a pozniejsze zapytania I2C do niego trwaly ~0,5 s (11.11). Klawiature i tak szuka dalej KEYBOARD_Utils::read().
            delay(500);
            const uint8_t keyboardAddr = 0x55;
            for (int i = 0; i < 2; ++i) {
                Wire.beginTransmission(keyboardAddr);
                int err = Wire.endTransmission();
                if (err == 0) {
                    keyboardAddress = keyboardAddr;
                    logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "Main", "T-Deck Keyboard Connected to I2C");
                    break;
                }
                delay(20);
            }
        #else
            for (addr = 1; addr < 0x7F; addr++) {
                Wire.beginTransmission(addr);
                err = Wire.endTransmission();
                if (err == 0 && addr == 0x5F) { // CARDKB from m5stack.com (YEL - SDA / WTH SCL)
                    //Serial.println(addr); this shows any connected board to I2C
                    keyboardAddress = addr;
                    logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "Main", "CARDKB Keyboard Connected to I2C");
                }
            }
        #endif

        #ifdef HAS_TOUCHSCREEN
            {   // oryginalne CA2RXU: wszystkie adresy po kolei. GT911 w SP9TKN-8 odpowiada dopiero po ~0,5-2 s od
                // wlaczenia, a zapytany wczesniej potrafil potem blokowac I2C (11.11) - skanowanie daje mu ten czas.
                uint32_t t0 = millis();
                for (addr = 1; addr < 0x7F; addr++) {
                    Wire.beginTransmission(addr);
                    err = Wire.endTransmission();
                    if (err == 0 && (addr == 0x14 || addr == 0x5D)) {
                        touchModuleAddress = addr;
                        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "Main", "Touch Module Connected to I2C (0x%02X, szukanie %u ms)",
                                   addr, (unsigned)(millis() - t0));
                    }
                }
                if (!touchModuleAddress) logger.log(logging::LoggerLevel::LOGGER_LEVEL_WARN, "Main", "Touch Module NOT found (%u ms)", (unsigned)(millis() - t0));
            }
        #endif
    }

}