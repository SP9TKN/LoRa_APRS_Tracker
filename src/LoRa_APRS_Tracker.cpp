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

/*___________________________________________________________________

██╗      ██████╗ ██████╗  █████╗      █████╗ ██████╗ ██████╗ ███████╗
██║     ██╔═══██╗██╔══██╗██╔══██╗    ██╔══██╗██╔══██╗██╔══██╗██╔════╝
██║     ██║   ██║██████╔╝███████║    ███████║██████╔╝██████╔╝███████╗
██║     ██║   ██║██╔══██╗██╔══██║    ██╔══██║██╔═══╝ ██╔══██╗╚════██║
███████╗╚██████╔╝██║  ██║██║  ██║    ██║  ██║██║     ██║  ██║███████║
╚══════╝ ╚═════╝ ╚═╝  ╚═╝╚═╝  ╚═╝    ╚═╝  ╚═╝╚═╝     ╚═╝  ╚═╝╚══════╝

      ████████╗██████╗  █████╗  ██████╗██╗  ██╗███████╗██████╗
      ╚══██╔══╝██╔══██╗██╔══██╗██╔════╝██║ ██╔╝██╔════╝██╔══██╗
         ██║   ██████╔╝███████║██║     █████╔╝ █████╗  ██████╔╝
         ██║   ██╔══██╗██╔══██║██║     ██╔═██╗ ██╔══╝  ██╔══██╗
         ██║   ██║  ██║██║  ██║╚██████╗██║  ██╗███████╗██║  ██║
         ╚═╝   ╚═╝  ╚═╝╚═╝  ╚═╝ ╚═════╝╚═╝  ╚═╝╚══════╝╚═╝  ╚═╝

                       Ricardo Guzman - CA2RXU
          https://github.com/richonguzman/LoRa_APRS_Tracker
             (donations : http://paypal.me/richonguzman)
____________________________________________________________________*/

#include <Preferences.h>        // 20.11: powod restartu (NVS "diag")
#include <esp_system.h>
#include <esp_timer.h>          // 22.11: straznik petli
#include <esp_attr.h>
#include <esp_core_dump.h>      // 22.11: stan zrzutu raz przy starcie (#I bez czytania flasha)
#include "save_core.h"
#include <BluetoothSerial.h>
#include <APRSPacketLib.h>
#include <TinyGPS++.h>
#include <Arduino.h>
#include <logger.h>
#include <WiFi.h>
#include "smartbeacon_utils.h"
#include "bluetooth_utils.h"
#include "keyboard_utils.h"
#include "gpscfg_utils.h"
extern bool disableGPS;               // power_utils.cpp (14.11: GPSCFG tylko z wlaczonym GPS)
#include "gpsinfo_utils.h"           // 14.11: Informacje GPS (wywolania tylko z HAS_GPSINFO)
#include "wifibt_utils.h"            // 15.11: Analizator WiFi / BT (wywolania tylko z HAS_WIFIBT)
#include "joystick_utils.h"
#include "configuration.h"
#include "battery_utils.h"
#include "station_utils.h"
#include "thermal_utils.h"
#include "board_pinout.h"
#include "button_utils.h"
#include "power_utils.h"
#include "sleep_utils.h"
#include "menu_utils.h"
#include "lora_utils.h"
#include "wifi_utils.h"
#include "msg_utils.h"
#include "gps_utils.h"
#include "web_utils.h"
#include "webapp_utils.h"            // 22.11: strona WWW w tle (naglowek sam sprawdza HAS_WEBAPP)
#include "ble_utils.h"
#include "wx_utils.h"
#include "display.h"
#include "utils.h"
#ifdef HAS_TOUCHSCREEN
#include "touch_utils.h"
#endif
#ifdef HAS_POCSAG
#include "pocsag_utils.h"
#ifdef HAS_VOICE
    #include "voice_utils.h"
#endif
#ifdef HAS_SPECTRUM
    #include "spectrum_utils.h"
#endif
#ifdef HAS_RADIO70
    #include "radio70_utils.h"
#endif
#ifdef HAS_APRS2
    #include "aprs2_utils.h"
#endif
#ifdef HAS_SSTV
    #include "sstv_utils.h"
#endif
#ifdef HAS_GAME
    #include "game_utils.h"
#endif
#ifdef HAS_MESH
    #include "mesh_utils.h"
#endif
#ifdef HAS_STNC
    #include "stnc_utils.h"
#endif
#ifdef HAS_NPR
    #include "npr_utils.h"
#endif
#ifdef HAS_SAT
    #include "sat_utils.h"
#endif
#ifdef HAS_MAP
    #include "map_utils.h"
    #ifdef HAS_ROUTES
        #include "route_utils.h"        // 29.11: TRASY (KML, nagrywanie, odtwarzanie, nawigacja)
    #endif
#endif
#endif
#ifdef DEV_DIAG
    #include "diag_utils.h"
#endif


String      versionDate             = "2026-10-07";
String      versionNumber           = "4.0.1";
Configuration                       Config;
HardwareSerial                      gpsSerial(1);
TinyGPSPlus                         gps;
#ifdef HAS_BT_CLASSIC
    BluetoothSerial                 SerialBT;
#endif

uint8_t     myBeaconsIndex          = 0;
int         myBeaconsSize           = Config.beacons.size();
Beacon      *currentBeacon          = &Config.beacons[myBeaconsIndex];
uint8_t     loraIndex               = 0;
int         loraIndexSize           = Config.loraTypes.size();
LoraType    *currentLoRaType        = &Config.loraTypes[loraIndex];

int         menuDisplay             = 100;
uint32_t    menuTime                = millis();

bool        statusUpdate            = true;
bool        displayEcoMode          = Config.display.ecoMode;
bool        displayState            = true;
uint32_t    displayTime             = millis();
uint32_t    refreshDisplayTime      = millis();

bool        sendUpdate              = true;

bool        bluetoothActive         = Config.bluetooth.active;
bool        bluetoothConnected      = false;

uint32_t    lastTx                  = 0.0;
uint32_t    txInterval              = 60000L;
uint32_t    lastTxTime              = 0;
double      lastTxLat               = 0.0;
double      lastTxLng               = 0.0;
double      lastTxDistance          = 0.0;

bool        flashlight              = false;
bool        digipeaterActive        = false;
bool        sosActive               = false;

bool        miceActive              = false;

bool        smartBeaconActive       = true;

uint32_t    lastGPSTime             = 0;

APRSPacket                          lastReceivedPacket;

logging::Logger                     logger;
//#define DEBUG

extern bool gpsIsActive;

// 20.11 (uzytkownik: "raz mi sie urzadzenie zresetowalo"): powod kazdego restartu do NVS "diag" - ostatni NIEZWYKLY
// (blad programu / watchdog / spadek napiecia) zostaje z numerem startu; odczyt #I (wersja testowa) albo z kopii NVS
uint8_t  bootReason = 0, badReason = 0;
uint16_t bootNo = 0, badBoot = 0, badCount = 0;
uint8_t  bootHist[8] = {0};                     // powody 8 ostatnich startow (najnowszy pierwszy)

// 22.11 (zawis TKN-8 06:30: petla stala na blokadzie flasha, watchdog nic nie widzial): straznik petli - 60 s bez obiegu
// petli = restart z zapisanym miejscem (RTC przezywa esp_restart; po starcie do NVS jako ostatni zly = 100)
volatile uint8_t     g_saveCore = 1;            // rdzen zapisow w tle (save_core.h)
RTC_NOINIT_ATTR uint32_t guardMagic;
RTC_NOINIT_ATTR char     guardAt[20];
static const uint32_t GUARD_MAGIC = 0x53544F50;
volatile uint32_t    loopCnt = 0;
volatile const char* loopAt  = "start";        // gdzie petla (po ktorym miejscu) - zapisywane przy zatrzymaniu
bool                 cdBoot = false;            // zrzut po bledzie: sprawdzony raz przy starcie
uint32_t             cdSizeBoot = 0;
String               badAt;                     // miejsce ostatniego zatrzymania petli (straznik)

static void bootRecord() {
    const esp_reset_reason_t rr = esp_reset_reason();
    const bool guard = rr == ESP_RST_SW && guardMagic == GUARD_MAGIC;      // 22.11: restart przez straznika petli
    guardMagic = 0;
    bootReason = (uint8_t)rr;
    Preferences p;
    if (!p.begin("diag", false)) return;
    bootNo = p.getUShort("boots", 0) + 1;
    p.putUShort("boots", bootNo);
    if (p.getBytes("hist", bootHist, sizeof(bootHist)) != sizeof(bootHist)) memset(bootHist, 0, sizeof(bootHist));
    memmove(bootHist + 1, bootHist, sizeof(bootHist) - 1);
    bootHist[0] = (uint8_t)rr;
    p.putBytes("hist", bootHist, sizeof(bootHist));
    if (rr == ESP_RST_PANIC || rr == ESP_RST_INT_WDT || rr == ESP_RST_TASK_WDT || rr == ESP_RST_WDT ||
        rr == ESP_RST_BROWNOUT || guard) {
        p.putUChar("bad", guard ? 100 : (uint8_t)rr);
        p.putUShort("badBoot", bootNo);
        p.putUShort("badN", p.getUShort("badN", 0) + 1);
        if (guard) {
            guardAt[sizeof(guardAt) - 1] = 0;
            p.putString("badAt", guardAt);
        }
    }
    if (p.getUShort("badN", 0) && p.getUChar("bad", 0) == ESP_RST_UNKNOWN) {   // 20.11 h1: reset z esptool liczony jako
        p.remove("bad");                                                    // zly - jednorazowe sprzatanie wpisu
        p.remove("badBoot");
        p.remove("badN");
    }
    badReason = p.getUChar("bad", 0);
    badBoot   = p.getUShort("badBoot", 0);
    badCount  = p.getUShort("badN", 0);
    badAt     = badReason == 100 ? p.getString("badAt", "?") : String("-");
    p.end();
}

static void guardCb(void*) {                    // timer co 1 s (zadanie esp_timer, wysoki priorytet)
    static uint32_t last = 0, still = 0;
    const uint32_t c = loopCnt;
    if (c != last) {
        last  = c;
        still = 0;
        return;
    }
    if (++still < 60) return;
    guardMagic = GUARD_MAGIC;
    strncpy(guardAt, (const char*)loopAt, sizeof(guardAt) - 1);
    guardAt[sizeof(guardAt) - 1] = 0;
    esp_restart();
}

static void guardStart() {
    esp_timer_create_args_t a = {};
    a.callback = guardCb;
    a.name     = "straznik";
    esp_timer_handle_t h;
    if (esp_timer_create(&a, &h) == ESP_OK) esp_timer_start_periodic(h, 1000000);
}

void setup() {
    bootRecord();
    {
        size_t cdAddr = 0, cdSize = 0;          // 22.11: zrzut raz przy starcie - #I nie czyta flasha (blokada flasha)
        cdBoot = esp_core_dump_image_get(&cdAddr, &cdSize) == ESP_OK;
        cdSizeBoot = cdBoot ? (uint32_t)cdSize : 0;
    }
    #if defined(BOARD_HAS_PSRAM) && defined(TTGO_T_DECK_PLUS)
        // 14.11: PSRAM 8 MB wlaczony - przydzialy ponizej 100 KB zostaja w RAM wewnetrznej jak dotad (Codec2, WiFi,
        // bufory DMA); od 100 KB w PSRAM: bufor ekranu 150 KB (zwalnia RAM na nagrywanie GLOSU) + slad, kratki, sonda
        heap_caps_malloc_extmem_enable(100 * 1024);
    #endif
    Serial.begin(115200);
    #if ARDUINO_USB_CDC_ON_BOOT && ARDUINO_USB_MODE
        // T-Deck (USB w ESP32-S3): podlaczony do komputera, ale bez programu czytajacego port, kazdy zapis
        // czekal do ~100 ms - przy odbiorze POCSAG (diagnostyka RXHEX) program stal ponad sekunde (06/07.11)
        Serial.setTxTimeoutMs(0);
    #endif
    Config.finishFsSetup();             // 16.11: pusty SPIFFS formatowany dopiero tu (w konstruktorze = petla restartow)

    #ifndef DEBUG
        logger.setDebugLevel(logging::LoggerLevel::LOGGER_LEVEL_INFO);
    #endif

    POWER_Utils::setup();
    displaySetup();
    POWER_Utils::externalPinSetup();
    #ifdef FAN_CTRL_PIN
        THERMAL_Utils::setup();
    #endif

    STATION_Utils::loadIndex(0);    // callsign Index
    STATION_Utils::loadIndex(1);    // lora freq settins Index
    STATION_Utils::nearStationInit();
    startupScreen(loraIndex, versionDate);

    WIFI_Utils::checkIfWiFiAP();

    MSG_Utils::loadNumMessages();
    GPS_Utils::setup();
    #ifdef HAS_UBLOX_CFG
        if (!disableGPS) GPSCFG_Utils::begin();     // 14.11: wszystkie systemy satelitow + baza z pamieci
    #endif
    currentLoRaType = &Config.loraTypes[loraIndex];
    LoRa_Utils::setup();
    Utils::i2cScannerForPeripherals();
    WX_Utils::setup();

    WiFi.mode(WIFI_OFF);
    logger.log(logging::LoggerLevel::LOGGER_LEVEL_DEBUG, "Main", "WiFi controller stopped");

    if (bluetoothActive) {
        if (Config.bluetooth.useBLE) {
            BLE_Utils::setup();
        } else {
            #ifdef HAS_BT_CLASSIC
                BLUETOOTH_Utils::setup();
            #endif
        }
    }

    #ifdef BUTTON_PIN
        BUTTON_Utils::setup();
    #endif
    #ifdef HAS_JOYSTICK
        JOYSTICK_Utils::setup();
    #endif
    KEYBOARD_Utils::setup();
    #ifdef HAS_TOUCHSCREEN
        TOUCH_Utils::setup();
    #endif
    #ifdef HAS_POCSAG
        POCSAG_Utils::setup();      // wraca do POCSAG, jesli byl wlaczony przed restartem
    #endif
    #ifdef HAS_VOICE
        VOICE_Utils::setup();
    #endif

    esp_random();
    randomSeed(esp_random());

    POWER_Utils::lowerCpuFrequency();
    #ifdef HAS_MAP
        MAP_Utils::begin();             // 14.11: stacje, slad i moje ramki sprzed wylaczenia (ostatnia godzina)
        #ifdef HAS_ROUTES
            ROUTE_Utils::begin();       // 29.11: TRASY - pamiec PSRAM dla KML, stan nagrywania
        #endif
    #endif
    logger.log(logging::LoggerLevel::LOGGER_LEVEL_DEBUG, "Main", "Smart Beacon is: %s", Utils::getSmartBeaconState());
    startupScreenHold(1500);
    logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "Main", "Setup Done!");
    guardStart();                       // 22.11: straznik petli (tryb WWW AP wyzej sie nie konczy - tam go nie ma)
    menuDisplay = 0;
    #ifdef RPC_MicroTracker
        pinMode(BUTTON_AP_PIN, INPUT);
        delay(50);
        if (digitalRead(BUTTON_AP_PIN) == LOW) {
            Config.wifiAP.active = true;
            Config.writeFile();
            ESP.restart();
        }
    #endif
}

// pomiar petli: co 10 s jedna linia w logu (ile petli, najdluzsza petla i sekcja, przerwania kulki, bledy klawiatury)
extern volatile uint32_t joyIsrCount;
extern uint32_t kbdErrCount;
namespace PROF {
    uint32_t    last = 0, loopStart = 0, worstSec = 0, worstLoop = 0, loops = 0, reportMs = 0, isr0 = 0, kbd0 = 0;
    const char* worstName = "-";
    void start() {
        loopStart = last = micros();
    }
    void mark(const char* n) {
        loopAt = n;                     // 22.11: straznik petli - ostatnie przebyte miejsce
        uint32_t t = micros();
        if (t - last > worstSec) {
            worstSec = t - last;
            worstName = n;
        }
        last = t;
    }
    void end() {
        uint32_t t = micros();
        if (t - loopStart > worstLoop) worstLoop = t - loopStart;
        loops++;
        if (millis() - reportMs >= 10000) {
            #ifdef DEV_DIAG                     // pomiar petli tylko w wersji testowej (-D DEV_DIAG)
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "PETLA", "%u petli/10 s, najdluzsza %u ms, sekcja %s %u ms, kulka %u przerwan, klawiatura %u bledow",
                       (unsigned)loops, (unsigned)(worstLoop / 1000), worstName, (unsigned)(worstSec / 1000),
                       (unsigned)(joyIsrCount - isr0), (unsigned)(kbdErrCount - kbd0));
            #endif
            reportMs = millis();
            loops = worstLoop = worstSec = 0;
            worstName = "-";
            isr0 = joyIsrCount;
            kbd0 = kbdErrCount;
        }
    }
}

bool voiceScreen() {                // ekran VOICE albo MAPA zajmuje wyswietlacz: ekran trackera go nie nadpisuje
    #ifdef HAS_SAT
        if (SAT_Utils::isActive()) return true;     // 21.11: Satelity (ekran jak Informacje GPS)
    #endif
    #ifdef HAS_MAP
        if (MAP_Utils::isActive()) return true;
    #endif
    #ifdef HAS_GPSINFO
        if (GPSINFO_Utils::isActive()) return true;
    #endif
    #ifdef HAS_WIFIBT
        if (WIFIBT_Utils::isActive()) return true;
    #endif
    #ifdef HAS_VOICE
        return VOICE_Utils::screenActive();
    #else
        return false;
    #endif
}

void loop() {
    loopCnt++;                          // 22.11: straznik petli
    loopAt = "diag";
    #ifdef DEV_DIAG
        DIAG_Utils::loop();             // polecenia testowe przez USB (tylko wersja testowa)
    #endif
    #ifdef HAS_WEBAPP
        loopAt = "www";
        WEBAPP_Utils::loop();           // 22.11: strona WWW w tle (wejscia ze strony, obraz, pasek skrotow)
    #endif
    loopAt = "mapa";
    #ifdef HAS_MAP
        MAP_Utils::trackTick();         // 14.11: wlasny slad na mapie (we wszystkich trybach)
        {
            bool busy = false;          // 14.11: zapis listy stacji na SPIFFS (~0,2 s) nie w czasie GLOS / WIDMO / POCSAG
            #ifdef HAS_RADIO70
                busy = busy || RADIO70_Utils::isActive();
            #endif
            #ifdef HAS_SSTV
                busy = busy || SSTV_Utils::isActive();
            #endif
            #ifdef HAS_APRS2
                busy = busy || APRS2_Utils::isActive();
            #endif
            #ifdef HAS_MESH
                busy = busy || MESH_Utils::isActive();
            #endif
            #ifdef HAS_SPECTRUM
                busy = busy || SPECTRUM_Utils::isActive();
            #endif
            #ifdef HAS_POCSAG
                busy = busy || POCSAG_Utils::isActive();
            #endif
            #ifdef HAS_VOICE
                busy = busy || VOICE_Utils::screenActive();
            #endif
            MAP_Utils::stationsTick(busy);
        }
    #endif
    loopAt = "tryby";
    #ifdef HAS_NPR
        NPR_Utils::webPoll();               // 24.11: polecenia strony /npr (wlaczenie NPR tez z ekranu glownego)
        if (NPR_Utils::isActive()) {        // 24.11: NPR - radio w zadaniu TDMA, ekran stoi (szyna SPI radia)
            BATTERY_Utils::monitor();
            KEYBOARD_Utils::read();
            NPR_Utils::loop();
            if (gpsIsActive) {
                GPS_Utils::getData();
                GPS_Utils::setDateFromData();
            }
            return;
        }
    #endif
    #ifdef HAS_STNC
        STNC_Utils::webPoll();              // 23.11: polecenia strony /modem (wlaczenie modemu tez z ekranu glownego)
        if (STNC_Utils::isActive()) {       // 23.11: modem STNC (T-Deck <-> NPRv2), bez LoRa APRS
            BATTERY_Utils::monitor();
            #ifdef BUTTON_PIN
                BUTTON_Utils::loop();
            #endif
            KEYBOARD_Utils::read();
            #ifdef HAS_JOYSTICK
                JOYSTICK_Utils::loop();
            #endif
            #ifdef HAS_TOUCHSCREEN
                TOUCH_Utils::loop();
            #endif
            STNC_Utils::loop();
            if (gpsIsActive) {
                GPS_Utils::getData();
                GPS_Utils::setDateFromData();
            }
            return;
        }
    #endif
    #ifdef HAS_RADIO70
        if (RADIO70_Utils::isActive()) {    // 17.11: Radio70 (FM 70 cm / PMR): radio tylko dla fonii, bez LoRa APRS
            BATTERY_Utils::monitor();
            #ifdef BUTTON_PIN
                BUTTON_Utils::loop();
            #endif
            KEYBOARD_Utils::read();
            #ifdef HAS_JOYSTICK
                JOYSTICK_Utils::loop();
            #endif
            #ifdef HAS_TOUCHSCREEN
                TOUCH_Utils::loop();
            #endif
            RADIO70_Utils::loop();
            if (gpsIsActive) {
                GPS_Utils::getData();
                GPS_Utils::setDateFromData();
            }
            return;
        }
    #endif
    #ifdef HAS_GAME
        if (GAME_Utils::isActive()) {       // 20.11: Wyscigi (radio GFSK ISM), bez LoRa APRS
            BATTERY_Utils::monitor();
            #ifdef BUTTON_PIN
                BUTTON_Utils::loop();
            #endif
            KEYBOARD_Utils::read();
            #ifdef HAS_JOYSTICK
                JOYSTICK_Utils::loop();
            #endif
            #ifdef HAS_TOUCHSCREEN
                TOUCH_Utils::loop();
            #endif
            GAME_Utils::loop();
            if (gpsIsActive) {
                GPS_Utils::getData();
                GPS_Utils::setDateFromData();
            }
            return;
        }
    #endif
    #ifdef HAS_MESH
        if (MESH_Utils::isActive()) {       // 20.11: Mesh - odbior Meshtastic + MeshCore (lista, mapa), bez LoRa APRS
            BATTERY_Utils::monitor();
            #ifdef BUTTON_PIN
                BUTTON_Utils::loop();
            #endif
            KEYBOARD_Utils::read();
            #ifdef HAS_JOYSTICK
                JOYSTICK_Utils::loop();
            #endif
            #ifdef HAS_TOUCHSCREEN
                TOUCH_Utils::loop();
            #endif
            MESH_Utils::loop();
            if (gpsIsActive) {
                GPS_Utils::getData();
                GPS_Utils::setDateFromData();
            }
            return;
        }
    #endif
    #ifdef HAS_APRS2
        if (APRS2_Utils::isActive()) {      // 21.11: APRS 2m (odbior AX.25 przez Radio70 / mikrofon), bez LoRa APRS
            BATTERY_Utils::monitor();
            #ifdef BUTTON_PIN
                BUTTON_Utils::loop();
            #endif
            KEYBOARD_Utils::read();
            #ifdef HAS_JOYSTICK
                JOYSTICK_Utils::loop();
            #endif
            #ifdef HAS_TOUCHSCREEN
                TOUCH_Utils::loop();
            #endif
            APRS2_Utils::loop();
            if (gpsIsActive) {
                GPS_Utils::getData();
                GPS_Utils::setDateFromData();
            }
            return;
        }
    #endif
    #ifdef HAS_SSTV
        if (SSTV_Utils::isActive()) {       // 18.11: SSTV (odbior z Radio70 / mikrofonu, nadawanie Radio70), bez LoRa APRS
            BATTERY_Utils::monitor();
            #ifdef BUTTON_PIN
                BUTTON_Utils::loop();
            #endif
            KEYBOARD_Utils::read();
            #ifdef HAS_JOYSTICK
                JOYSTICK_Utils::loop();
            #endif
            #ifdef HAS_TOUCHSCREEN
                TOUCH_Utils::loop();
            #endif
            SSTV_Utils::loop();
            if (gpsIsActive) {
                GPS_Utils::getData();
                GPS_Utils::setDateFromData();
            }
            return;
        }
    #endif
    #ifdef HAS_SPECTRUM
        if (SPECTRUM_Utils::isActive()) {   // WIDMO: radio w FSK (analizator/miernik/skaner), bez LoRa APRS
            BATTERY_Utils::monitor();
            #ifdef BUTTON_PIN
                BUTTON_Utils::loop();
            #endif
            KEYBOARD_Utils::read();
            #ifdef HAS_JOYSTICK
                JOYSTICK_Utils::loop();
            #endif
            #ifdef HAS_TOUCHSCREEN
                TOUCH_Utils::loop();        // 14.11: dotyk tez w WIDMO (mapa lisa/sondy: palce), POCSAG i GLOS
            #endif
            SPECTRUM_Utils::loop();
            if (gpsIsActive) {              // zegar z GPS
                GPS_Utils::getData();
                GPS_Utils::setDateFromData();
            }
            return;
        }
    #endif
    #ifdef HAS_POCSAG
        if (POCSAG_Utils::isActive()) {     // radio w POCSAG: bez LoRa APRS (beaconow, wiadomosci, BT)
            BATTERY_Utils::monitor();
            #ifdef BUTTON_PIN
                BUTTON_Utils::loop();
            #endif
            KEYBOARD_Utils::read();
            #ifdef HAS_JOYSTICK
                JOYSTICK_Utils::loop();     // kulka: kolejka z przerwania (POCSAG ma swoja obsluge kierunkow)
            #endif
            #ifdef HAS_TOUCHSCREEN
                TOUCH_Utils::loop();        // 14.11: dotyk tez w WIDMO (mapa lisa/sondy: palce), POCSAG i GLOS
            #endif
            POCSAG_Utils::loop();
            if (gpsIsActive) {              // zegar z GPS do godzin wiadomosci
                GPS_Utils::getData();
                GPS_Utils::setDateFromData();
            }
            return;
        }
    #endif
    #ifdef HAS_VOICE
        if (VOICE_Utils::exclusive()) {     // tryb GLOS (11.11: "w trybie voice nie bedziemy uzywac trackera, tylko czasu z GPS"):
                                            // bez beaconow, wiadomosci APRS i BT; radio tylko dla glosu, GPS tylko do zegara
            BATTERY_Utils::monitor();
            #ifdef BUTTON_PIN
                BUTTON_Utils::loop();
            #endif
            KEYBOARD_Utils::read();
            #ifdef HAS_JOYSTICK
                JOYSTICK_Utils::loop();
            #endif
            #ifdef HAS_TOUCHSCREEN
                TOUCH_Utils::loop();        // 14.11: dotyk tez w WIDMO (mapa lisa/sondy: palce), POCSAG i GLOS
            #endif
            ReceivedLoRaPacket voicePacket = LoRa_Utils::receivePacket();
            if (voicePacket.text.indexOf(":{VC") > 0) VOICE_Utils::onPacket(voicePacket.text.substring(3), voicePacket.rssi);
            if (gpsIsActive) {
                GPS_Utils::getData();
                GPS_Utils::setDateFromData();
            }
            VOICE_Utils::loop();
            return;
        }
    #endif
    PROF::start();
    currentBeacon = &Config.beacons[myBeaconsIndex];
    if (statusUpdate) {
        if (APRSPacketLib::checkNocall(currentBeacon->callsign)) {
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_ERROR, "Config", "Change your callsigns in WebConfig");
            displayShow("BLAD", "Znak = NOCALL!", "---> zmien go !!!", 2000);
            KEYBOARD_Utils::rightArrow();
            currentBeacon = &Config.beacons[myBeaconsIndex];
        }
        miceActive = APRSPacketLib::validateMicE(currentBeacon->micE);
    }

    SMARTBEACON_Utils::checkSettings(currentBeacon->smartBeaconSetting);
    SMARTBEACON_Utils::checkState();
    PROF::mark("smartbeacon");

    BATTERY_Utils::monitor();
    PROF::mark("bateria");
    #ifdef FAN_CTRL_PIN
        THERMAL_Utils::monitor();
    #endif
    Utils::checkDisplayEcoMode();
    PROF::mark("eco");

    #ifdef BUTTON_PIN
        BUTTON_Utils::loop();
    #endif
    PROF::mark("przycisk");
    KEYBOARD_Utils::read();
    PROF::mark("klawiatura");
    #ifdef HAS_JOYSTICK
        JOYSTICK_Utils::loop();
    #endif
    PROF::mark("kulka");
    #ifdef HAS_TOUCHSCREEN
        TOUCH_Utils::loop();
    #endif
    PROF::mark("dotyk");

    ReceivedLoRaPacket packet = LoRa_Utils::receivePacket();
    PROF::mark("LoRa RX");

    MSG_Utils::checkReceivedMessage(packet);
    #ifdef HAS_WEBAPP
        if (WEBAPP_Utils::active()) {   // 22.11: panel /konfig - lista odebranych i "Wyslij beacon teraz"
            if (packet.text.length() > 3) WEB_Utils::addReceivedPacket(packet.text.substring(3), packet.rssi, packet.snr);
            WEB_Utils::serviceBeacon();
        }
    #endif
    MSG_Utils::processOutputBuffer();
    MSG_Utils::clean15SegBuffer();
    PROF::mark("wiadomosci");

    if (bluetoothActive && bluetoothConnected) {
        if (Config.bluetooth.useBLE) {
            BLE_Utils::sendToPhone(packet.text.substring(3));
            BLE_Utils::sendToLoRa();
        } else {
            #ifdef HAS_BT_CLASSIC
                BLUETOOTH_Utils::sendToPhone(packet.text.substring(3));
                BLUETOOTH_Utils::sendToLoRa();
            #endif
        }
    }

    PROF::mark("BT");
    MSG_Utils::ledNotification();
    Utils::checkFlashlight();
    Utils::checkSos();
    STATION_Utils::checkListenedStationsByTimeAndDelete();
    PROF::mark("stacje");

    lastTx = millis() - lastTxTime;
    if (gpsIsActive) {
        GPS_Utils::getData();
        bool gps_time_update = gps.time.isUpdated();
        bool gps_loc_update  = gps.location.isUpdated();
        GPS_Utils::setDateFromData();

        int currentSpeed = (int) gps.speed.kmph();

        if (gps_loc_update) Utils::checkStatus();

        if (!sendUpdate && gps_loc_update && smartBeaconActive) {
            GPS_Utils::calculateDistanceTraveled();
            if (!sendUpdate) GPS_Utils::calculateHeadingDelta(currentSpeed);
            STATION_Utils::checkStandingUpdateTime();
        }
        SMARTBEACON_Utils::checkFixedBeaconTime();
        if (sendUpdate && gps_loc_update) STATION_Utils::sendBeacon();
        if (gps_time_update) SMARTBEACON_Utils::checkInterval(currentSpeed);

        PROF::mark("GPS");
        if (millis() - refreshDisplayTime >= 1000 || gps_time_update) {
            GPS_Utils::checkStartUpFrames();
            if (!voiceScreen()) MENU_Utils::showOnScreen();
            refreshDisplayTime = millis();
        }
        PROF::mark("ekran");
        SLEEP_Utils::checkIfGPSShouldSleep();
    } else {
        if (millis() - lastGPSTime > txInterval) {
            SLEEP_Utils::gpsWakeUp();
        }
        STATION_Utils::checkStandingUpdateTime();
        PROF::mark("GPS");
        if (millis() - refreshDisplayTime >= 1000) {
            if (!voiceScreen()) MENU_Utils::showOnScreen();
            refreshDisplayTime = millis();
        }
        PROF::mark("ekran");
    }
    #ifdef HAS_VOICE
        VOICE_Utils::loop();
    #endif
    PROF::mark("glos");
    #ifdef HAS_MAP
        #ifdef HAS_ROUTES
            ROUTE_Utils::webPoll();     // 29.11: KML z panelu WWW - dekodowanie i zapis w petli glownej
        #endif
        MAP_Utils::loop();              // mapa rysuje sie tylko po zmianie (tracker pracuje dalej)
    #endif
    #ifdef HAS_GPSINFO
        GPSINFO_Utils::loop();          // 14.11: Informacje GPS (co 1 s)
        #ifdef HAS_SAT
            SAT_Utils::loop();          // 21.11: Satelity (tracker pracuje dalej; tez koniec pobierania TLE w tle)
        #endif
    #endif
    #ifdef HAS_WIFIBT
        WIFIBT_Utils::loop();           // 15.11: Analizator WiFi / BT (skan, dzwiek, ekran; tracker pracuje dalej)
    #endif
    PROF::end();
}