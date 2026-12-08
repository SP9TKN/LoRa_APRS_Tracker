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

#include <ArduinoJson.h>
#include "tocall.h"                 // 08.12: TOCALL APZTKN (T-Deck)
#include "configuration.h"
#include "board_pinout.h"
#include "lora_utils.h"
#include "web_utils.h"
#include "display.h"
#include "utils.h"
#ifdef HAS_MAP
    #include "map_utils.h"                 // 16.11: eksport KML sladu GPS
    #ifdef HAS_ROUTES
        #include "route_utils.h"           // 29.11: Trasy i KML (lista, KML, wysylanie, mapa T-Decka na stronie)
    #endif
#endif
#include <APRSPacketLib.h>
#include <TinyGPS++.h>
#include <TimeLib.h>                  // 17.11: czas w KML
#include <vector>
#ifdef HAS_STNC
    #include "stnc_utils.h"         // 23.11: /modem
#endif
#ifdef HAS_NPR
    #include "npr_utils.h"          // 24.11: /npr
#endif
#ifdef HAS_SSTV
    #include "sstv_utils.h"
#endif

extern Configuration               Config;
extern TinyGPSPlus                 gps;
extern uint8_t                     myBeaconsIndex;

extern const char web_index_html[] asm("_binary_data_embed_index_html_gz_start");
extern const char web_index_html_end[] asm("_binary_data_embed_index_html_gz_end");
extern const size_t web_index_html_len = web_index_html_end - web_index_html;

extern const char web_style_css[] asm("_binary_data_embed_style_css_gz_start");
extern const char web_style_css_end[] asm("_binary_data_embed_style_css_gz_end");
extern const size_t web_style_css_len = web_style_css_end - web_style_css;

extern const char web_script_js[] asm("_binary_data_embed_script_js_gz_start");
extern const char web_script_js_end[] asm("_binary_data_embed_script_js_gz_end");
extern const size_t web_script_js_len = web_script_js_end - web_script_js;

extern const char web_bootstrap_css[] asm("_binary_data_embed_bootstrap_css_gz_start");
extern const char web_bootstrap_css_end[] asm("_binary_data_embed_bootstrap_css_gz_end");
extern const size_t web_bootstrap_css_len = web_bootstrap_css_end - web_bootstrap_css;

extern const char web_bootstrap_js[] asm("_binary_data_embed_bootstrap_js_gz_start");
extern const char web_bootstrap_js_end[] asm("_binary_data_embed_bootstrap_js_gz_end");
extern const size_t web_bootstrap_js_len = web_bootstrap_js_end - web_bootstrap_js;

// Declare external symbols for the embedded image data
extern const unsigned char favicon_data[] asm("_binary_data_embed_favicon_png_gz_start");
extern const unsigned char favicon_data_end[] asm("_binary_data_embed_favicon_png_gz_end");
extern const size_t favicon_data_len = favicon_data_end - favicon_data;

#include "webapp_utils.h"
#ifdef HAS_WEBAPP     // 22.11: aplikacja WWW (ekran, przyciski, klawiatura) - stary panel pod /konfig
extern const char web_app_html[] asm("_binary_data_embed_app_html_gz_start");
extern const char web_app_html_end[] asm("_binary_data_embed_app_html_gz_end");
#endif

namespace WEB_Utils {

    AsyncWebServer server(80);
    bool           appMode = false;         // 22.11: strona WWW w tle (zapis konfiguracji wraca do /konfig)

    void handleNotFound(AsyncWebServerRequest *request) {
        AsyncWebServerResponse *response = request->beginResponse(404, "text/plain", "Nie znaleziono");
        response->addHeader("Cache-Control", "max-age=3600");
        request->send(response);
    }

    void handleStatus(AsyncWebServerRequest *request) {
        request->send(200, "text/plain", "OK");
    }

    #ifdef HAS_MAP
    // 16.11 / 17.11 (uzytkownik): eksport KML przejechanej trasy GPS (bez punktow nadan LoRa). Odcinek = punkty bez
    // skoku > 1 km. Odcinek z czasem UTC w kazdym punkcie = gx:Track (czas, wysokosc, predkosc, kurs, satelity, HDOP -
    // w Google Earth suwak czasu i wykres), bez czasu = zwykla linia. Wysylane kawalkami (do 10000 punktow).
    struct {
        int     n, a, b, i, seg;        // punktow, biezacy odcinek [a, b), biezacy punkt, numer odcinka
        uint8_t phase, sub;             // phase 0 naglowek, 1 odcinki, 2 koniec, 3 gotowe; sub = czesc odcinka
        bool    track;                  // odcinek jako gx:Track (wszystkie punkty z czasem)
        char    buf[1200];
        int     len, pos;
    } kml;

    void kmlSegment() {                 // odcinek od kml.a: do skoku > 1 km; track = kazdy punkt ma czas UTC
        MAP_Utils::TrackPoint p, q;
        kml.b = kml.a;
        kml.track = true;
        if (!MAP_Utils::trackExportPoint(kml.a, p)) return;
        kml.b = kml.a + 1;
        if (!p.utc) kml.track = false;
        while (kml.b < kml.n && MAP_Utils::trackExportPoint(kml.b, q)) {
            const float dn = (q.la - p.la) * 0.111132f, de = (q.lo - p.lo) * 0.0711f;      // [m]
            if (dn * dn + de * de >= 1.0e6f) break;
            if (!q.utc) kml.track = false;
            p = q;
            kml.b++;
        }
    }

    void kmlNext() {                    // nastepny kawalek tekstu do kml.buf (len 0 = tylko zmiana stanu)
        kml.len = kml.pos = 0;
        char* o = kml.buf;
        const int cap = sizeof(kml.buf);
        if (kml.phase == 0) {
            kml.len = snprintf(o, cap,
                "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
                "<kml xmlns=\"http://www.opengis.net/kml/2.2\" xmlns:gx=\"http://www.google.com/kml/ext/2.2\"><Document>\n"
                "<name>Slad GPS %s</name>\n"
                "<Style id=\"s\"><LineStyle><color>ff29ffad</color><width>4</width></LineStyle></Style>\n"
                "<Schema id=\"d\">"
                "<gx:SimpleArrayField name=\"predkosc\" type=\"float\"><displayName>Predkosc [km/h]</displayName></gx:SimpleArrayField>"
                "<gx:SimpleArrayField name=\"kurs\" type=\"int\"><displayName>Kurs [st.]</displayName></gx:SimpleArrayField>"
                "<gx:SimpleArrayField name=\"satelity\" type=\"int\"><displayName>Satelity</displayName></gx:SimpleArrayField>"
                "<gx:SimpleArrayField name=\"hdop\" type=\"float\"><displayName>HDOP</displayName></gx:SimpleArrayField>"
                "</Schema>\n",
                Config.beacons[0].callsign.c_str());
            kml.phase = 1;
            kml.a = 0;
            kml.sub = 0;
            return;
        }
        if (kml.phase == 1) {
            if (kml.sub == 0) {                             // poczatek odcinka
                if (kml.a >= kml.n) {
                    kml.phase = 2;
                    return;
                }
                kmlSegment();
                if (kml.b <= kml.a) {
                    kml.phase = 2;
                    return;
                }
                kml.seg++;
                kml.i = kml.a;
                kml.len = snprintf(o, cap, kml.track ?
                    "<Placemark><name>Odcinek %d</name><styleUrl>#s</styleUrl><gx:Track><altitudeMode>clampToGround</altitudeMode>\n" :
                    "<Placemark><name>Odcinek %d</name><styleUrl>#s</styleUrl><LineString><tessellate>1</tessellate><coordinates>\n",
                    kml.seg);
                kml.sub = kml.track ? 1 : 2;
                return;
            }
            if (kml.i >= kml.b) {                           // koniec czesci odcinka
                kml.i = kml.a;
                if (!kml.track) {
                    kml.len = snprintf(o, cap, "</coordinates></LineString></Placemark>\n");
                    kml.a   = kml.b;
                    kml.sub = 0;
                    return;
                }
                switch (kml.sub) {
                    case 1:  kml.sub = 2; return;           // po czasach: wspolrzedne
                    case 2:  kml.len = snprintf(o, cap, "<ExtendedData><SchemaData schemaUrl=\"#d\"><gx:SimpleArrayData name=\"predkosc\">\n");
                             kml.sub = 3; return;
                    case 3:  kml.len = snprintf(o, cap, "</gx:SimpleArrayData><gx:SimpleArrayData name=\"kurs\">\n");
                             kml.sub = 4; return;
                    case 4:  kml.len = snprintf(o, cap, "</gx:SimpleArrayData><gx:SimpleArrayData name=\"satelity\">\n");
                             kml.sub = 5; return;
                    case 5:  kml.len = snprintf(o, cap, "</gx:SimpleArrayData><gx:SimpleArrayData name=\"hdop\">\n");
                             kml.sub = 6; return;
                    default: kml.len = snprintf(o, cap, "</gx:SimpleArrayData></SchemaData></ExtendedData></gx:Track></Placemark>\n");
                             kml.a   = kml.b;
                             kml.sub = 0;
                             return;
                }
            }
            int k = 0;
            for (int m = 0; m < 16 && kml.i < kml.b; m++, kml.i++) {     // do 16 punktow naraz (< 70 znakow kazdy)
                MAP_Utils::TrackPoint p;
                if (!MAP_Utils::trackExportPoint(kml.i, p)) break;
                switch (kml.sub) {
                    case 1: {
                        const time_t t = (time_t)p.utc;
                        k += snprintf(o + k, cap - k, "<when>%04d-%02d-%02dT%02d:%02d:%02dZ</when>\n",
                                      year(t), month(t), day(t), hour(t), minute(t), second(t));
                        break;
                    }
                    case 2:
                        if (kml.track) k += snprintf(o + k, cap - k, "<gx:coord>%.6f %.6f %d</gx:coord>\n",
                                                     p.lo * 1e-6, p.la * 1e-6, p.alt == INT16_MIN ? 0 : (int)p.alt);
                        else k += snprintf(o + k, cap - k, "%.6f,%.6f,0\n", p.lo * 1e-6, p.la * 1e-6);
                        break;
                    case 3:
                        if (p.spd10 == 0xFFFF) k += snprintf(o + k, cap - k, "<gx:value></gx:value>\n");
                        else k += snprintf(o + k, cap - k, "<gx:value>%.1f</gx:value>\n", p.spd10 / 10.0);
                        break;
                    case 4:
                        if (p.crs == 0xFFFF) k += snprintf(o + k, cap - k, "<gx:value></gx:value>\n");
                        else k += snprintf(o + k, cap - k, "<gx:value>%d</gx:value>\n", (int)((p.crs + 5) / 10) % 360);
                        break;
                    case 5:
                        if (!p.sats) k += snprintf(o + k, cap - k, "<gx:value></gx:value>\n");
                        else k += snprintf(o + k, cap - k, "<gx:value>%d</gx:value>\n", (int)p.sats);
                        break;
                    default:
                        if (p.hdop10 == 255) k += snprintf(o + k, cap - k, "<gx:value></gx:value>\n");
                        else k += snprintf(o + k, cap - k, "<gx:value>%.1f</gx:value>\n", p.hdop10 / 10.0);
                        break;
                }
            }
            kml.len = k;
            return;
        }
        if (kml.phase == 2) {
            kml.len = snprintf(o, cap, "</Document></kml>\n");
            kml.phase = 3;
        }
    }

    void handleTrackKml(AsyncWebServerRequest *request) {
        kml.n = MAP_Utils::trackExportBegin();
        kml.a = kml.b = kml.i = kml.seg = 0;
        kml.phase = kml.sub = 0;
        kml.len = kml.pos = 0;
        AsyncWebServerResponse *response = request->beginChunkedResponse("application/vnd.google-earth.kml+xml",
            [](uint8_t *out, size_t maxLen, size_t index) -> size_t {
                size_t w = 0;
                while (w < maxLen) {
                    if (kml.pos >= kml.len) {
                        if (kml.phase == 3) break;
                        kmlNext();
                        continue;
                    }
                    size_t c = (size_t)(kml.len - kml.pos);
                    if (c > maxLen - w) c = maxLen - w;
                    memcpy(out + w, kml.buf + kml.pos, c);
                    kml.pos += c;
                    w += c;
                }
                return w;
            });
        // 23.11 (uzytkownik: "slad kml tytuluj aktualna data i godzina pobrania, aby nazwy roznych pobran byly rozne"):
        // nazwa od strony (zegar komputera / telefonu, ?n=...), bez niej z zegara T-Decka (GPS), bez czasu - stara
        String fn;
        if (request->hasParam("n")) {
            fn = request->getParam("n")->value();
            bool ok = fn.length() >= 5 && fn.length() <= 60 && fn.endsWith(".kml");
            for (unsigned i = 0; ok && i < fn.length(); i++) {
                const char c = fn[i];
                ok = isalnum((unsigned char)c) || c == '_' || c == '-' || c == '.';
            }
            if (!ok) fn = "";
        }
        if (!fn.length()) {
            const time_t t = now();
            if (year(t) >= 2024) {
                const time_t l = Utils::toLocal(t);
                char b[48];
                snprintf(b, sizeof(b), "slad_gps_%04d-%02d-%02d_%02d-%02d-%02d.kml", year(l), month(l), day(l), hour(l),
                         minute(l), second(l));
                fn = b;
            } else {
                fn = "slad_gps.kml";
            }
        }
        response->addHeader("Content-Disposition", "attachment; filename=\"" + fn + "\"");
        request->send(response);
    }
    #endif

    void handleHome(AsyncWebServerRequest *request) {

        AsyncWebServerResponse *response = request->beginResponse(200, "text/html", (const uint8_t*)web_index_html, web_index_html_len);
        response->addHeader("Content-Encoding", "gzip");
        request->send(response);
    }

    void handleFavicon(AsyncWebServerRequest *request) {
        AsyncWebServerResponse *response = request->beginResponse(200, "image/x-icon", (const uint8_t*)favicon_data, favicon_data_len);
        response->addHeader("Content-Encoding", "gzip");
        request->send(response);
    }

    void handleReadConfiguration(AsyncWebServerRequest *request) {

        File file = SPIFFS.open("/tracker_conf.json");

        String fileContent;
        while(file.available()){
            fileContent += String((char)file.read());
        }

        request->send(200, "application/json", fileContent);
    }

    // 14.11: w trybie konfiguracji WWW tracker odbiera LoRa - ostatnie pakiety dla strony (/received-packets.json)
    struct RxPacket {
        uint32_t ms;
        int      rssi;
        float    snr;
        String   text;
    };
    std::vector<RxPacket>   rxPackets;
    SemaphoreHandle_t       rxLock          = nullptr;
    volatile bool           beaconRequest   = false;

    void addReceivedPacket(const String& text, int rssi, float snr) {
        if (!rxLock) return;
        xSemaphoreTake(rxLock, portMAX_DELAY);
        rxPackets.push_back({millis(), rssi, snr, text});
        if (rxPackets.size() > 30) rxPackets.erase(rxPackets.begin());
        xSemaphoreGive(rxLock);
    }

    void handleReceivedPackets(AsyncWebServerRequest *request) {
        JsonDocument data;
        JsonArray arr = data.to<JsonArray>();
        if (rxLock) {
            xSemaphoreTake(rxLock, portMAX_DELAY);
            for (int i = (int)rxPackets.size() - 1; i >= 0; i--) {
                JsonObject o = arr.add<JsonObject>();
                o["age"]    = (millis() - rxPackets[i].ms) / 1000;
                o["rssi"]   = rxPackets[i].rssi;
                o["snr"]    = rxPackets[i].snr;
                o["packet"] = rxPackets[i].text;
            }
            xSemaphoreGive(rxLock);
        }
        String buffer;
        serializeJson(data, buffer);
        request->send(200, "application/json", buffer);
    }

    // beacon na zadanie strony: wysylany z petli trybu WWW (radio nie w zadaniu serwera)
    void serviceBeacon() {
        if (!beaconRequest) return;
        beaconRequest = false;
        Beacon& b = Config.beacons[myBeaconsIndex];
        String packet = APRSPacketLib::generateBase91GPSBeaconPacket(b.callsign, APRS_TOCALL, Config.path, b.overlay,
                            APRSPacketLib::encodeGPSIntoBase91(gps.location.lat(), gps.location.lng(), gps.course.deg(), gps.speed.knots(),
                                                               b.symbol, Config.sendAltitude, gps.altitude.feet(), false));
        packet += b.comment;
        LoRa_Utils::sendNewPacket(packet);
        addReceivedPacket("TX: " + packet, 0, 0);
    }

    void handleWriteConfiguration(AsyncWebServerRequest *request) {
        Serial.println("Got new config from www");

        auto getParamStringSafe = [&](const String& name, const String& defaultValue = "") -> String {
            if (request->hasParam(name, true)) {
                return request->getParam(name, true)->value();
            }
            return defaultValue;
        };

        auto getParamIntSafe = [&](const String& name, int defaultValue = 0) -> int {
            if (request->hasParam(name, true)) {
                return request->getParam(name, true)->value().toInt();
            }
            return defaultValue;
        };

        auto getParamFloatSafe = [&](const String& name, float defaultValue = 0.0) -> float {
            if (request->hasParam(name, true)) {
                return request->getParam(name, true)->value().toFloat();
            }
            return defaultValue;
        };

        auto getParamDoubleSafe = [&](const String& name, double defaultValue = 0.0) -> double {
            if (request->hasParam(name, true)) {
                return request->getParam(name, true)->value().toDouble();
            }
            return defaultValue;
        };

        //  Beacons
        for (int i = 0; i < 3; i++) {
            Config.beacons[i].callsign      = request->getParam("beacons." + String(i) + ".callsign", true)->value();
            Config.beacons[i].symbol        = request->getParam("beacons." + String(i) + ".symbol", true)->value();
            Config.beacons[i].overlay       = request->getParam("beacons." + String(i) + ".overlay", true)->value();
            Config.beacons[i].micE          = request->getParam("beacons." + String(i) + ".micE", true)->value();
            Config.beacons[i].comment       = request->getParam("beacons." + String(i) + ".comment", true)->value();
            Config.beacons[i].status        = request->getParam("beacons." + String(i) + ".status", true)->value();
            Config.beacons[i].profileLabel  = request->getParam("beacons." + String(i) + ".profileLabel", true)->value();

            String paramGpsEcoMode = "beacons." + String(i) + ".gpsEcoMode";
            if (request->hasParam(paramGpsEcoMode, true)) {
                String paramGpsEcoModeValue = request->getParam(paramGpsEcoMode, true)->value();
                if (paramGpsEcoModeValue == "1") {
                    Config.beacons[i].gpsEcoMode = true;
                } else {
                    Config.beacons[i].gpsEcoMode = false;
                }
            } else {
                Config.beacons[i].gpsEcoMode = false;
            }
            String paramSmartBeaconActive = "beacons." + String(i) + ".smartBeaconActive";
            if (request->hasParam(paramSmartBeaconActive, true)) {
                String paramSmartBeaconActiveValue = request->getParam(paramSmartBeaconActive, true)->value();
                if (paramSmartBeaconActiveValue == "1") {
                    Config.beacons[i].smartBeaconActive = true;
                } else {
                    Config.beacons[i].smartBeaconActive = false;
                }
            } else {
                Config.beacons[i].smartBeaconActive = false;
            }
            Config.beacons[i].smartBeaconSetting    = request->getParam("beacons." + String(i) + ".smartBeaconSetting", true)->value().toInt();
        }

        //  Station Config
        Config.path                             = getParamStringSafe("path", Config.path);
        Config.sendCommentAfterXBeacons         = getParamIntSafe("sendCommentAfterXBeacons", Config.sendCommentAfterXBeacons);
        Config.nonSmartBeaconRate               = getParamIntSafe("nonSmartBeaconRate", Config.nonSmartBeaconRate);
        Config.standingUpdateTime               = getParamIntSafe("standingUpdateTime", Config.standingUpdateTime);
        Config.email                            = getParamStringSafe("email", Config.email);
        Config.rememberStationTime              = getParamIntSafe("rememberStationTime", Config.rememberStationTime);
        Config.sendAltitude                     = request->hasParam("sendAltitude", true);
        Config.disableGPS                       = request->hasParam("disableGPS", true);
        Config.cadActive                        = request->hasParam("cadActive", true);
        Config.simplifiedTrackerMode            = request->hasParam("simplifiedTrackerMode", true);

        //  Display
        Config.display.ecoMode                  = request->hasParam("display.ecoMode", true);
        if (Config.display.ecoMode) {
            Config.display.timeout              = getParamIntSafe("display.timeout", Config.display.timeout);
        }
        Config.display.turn180                  = request->hasParam("display.turn180", true);
        Config.display.showSymbol               = request->hasParam("display.showSymbol", true);

        //  Bluetooth
        Config.bluetooth.active                 = request->hasParam("bluetooth.active", true);
        if (Config.bluetooth.active) {
            Config.bluetooth.deviceName         = getParamStringSafe("bluetooth.deviceName", Config.bluetooth.deviceName);
            #ifdef HAS_BT_CLASSIC
                Config.bluetooth.useBLE         = getParamIntSafe("bluetooth.useBLE", Config.bluetooth.useBLE) == 1;
            #else
                Config.bluetooth.useBLE         = true;    // fixed as BLE
            #endif
            Config.bluetooth.useKISS            = getParamIntSafe("bluetooth.useKISS", Config.bluetooth.useKISS) == 1;
        }

        // LORA
        for (int i = 0; i < 4; i++) {
            Config.loraTypes[i].frequency       = getParamDoubleSafe("lora." + String(i) + ".frequency", Config.loraTypes[i].frequency);
            Config.loraTypes[i].spreadingFactor = getParamIntSafe("lora." + String(i) + ".spreadingFactor", Config.loraTypes[i].spreadingFactor);
            Config.loraTypes[i].codingRate4     = getParamIntSafe("lora." + String(i) + ".codingRate4", Config.loraTypes[i].codingRate4);
            Config.loraTypes[i].signalBandwidth = getParamIntSafe("lora." + String(i) + ".signalBandwidth", Config.loraTypes[i].signalBandwidth);
            Config.loraTypes[i].power           = LoRa_Utils::validPower(getParamIntSafe("lora." + String(i) + ".power", Config.loraTypes[i].power));  // saved as the power the radio chip really uses
        }

        //  Battery
        Config.battery.sendVoltage              = request->hasParam("battery.sendVoltage", true);
        if (Config.battery.sendVoltage) {
            Config.battery.voltageAsTelemetry   = request->hasParam("battery.voltageAsTelemetry", true);
            Config.battery.sendVoltageAlways    = request->hasParam("battery.sendVoltageAlways", true);
        }
        Config.battery.monitorVoltage           = request->hasParam("battery.monitorVoltage", true);
        if (Config.battery.monitorVoltage) Config.battery.sleepVoltage = getParamFloatSafe("battery.sleepVoltage", Config.battery.sleepVoltage);

        //  Telemetry
        Config.telemetry.active                 = request->hasParam("telemetry.active", true);
        if (Config.telemetry.active) {
            Config.telemetry.sendTelemetry          = request->hasParam("telemetry.sendTelemetry", true);
            Config.telemetry.temperatureCorrection  = getParamFloatSafe("telemetry.temperatureCorrection", Config.telemetry.temperatureCorrection);
        }

        //  Winlink
        Config.winlink.password                 = getParamStringSafe("winlink.password", Config.winlink.password);

        //  WiFi AP
        Config.wifiAP.password                  = getParamStringSafe("wifiAP.password", Config.wifiAP.password);
        Config.wifiAP.active                    = false; // when Configuration is finished Tracker returns to normal mode.

        //  Notification
        Config.notification.ledTx               = request->hasParam("notification.ledTx", true);
        if (Config.notification.ledTx) Config.notification.ledTxPin = getParamIntSafe("notification.ledTxPin", Config.notification.ledTxPin);
        Config.notification.ledMessage          = request->hasParam("notification.ledMessage", true);
        if (Config.notification.ledMessage) Config.notification.ledMessagePin = getParamIntSafe("notification.ledMessagePin", Config.notification.ledMessagePin);
        Config.notification.buzzerActive        = request->hasParam("notification.buzzerActive", true);
        if (Config.notification.buzzerActive) {
            Config.notification.buzzerPinTone   = getParamIntSafe("notification.buzzerPinTone", Config.notification.buzzerPinTone);
            Config.notification.buzzerPinVcc    = getParamIntSafe("notification.buzzerPinVcc", Config.notification.buzzerPinVcc);
            Config.notification.bootUpBeep      = request->hasParam("notification.bootUpBeep", true);
            Config.notification.txBeep          = request->hasParam("notification.txBeep", true);
            Config.notification.messageRxBeep   = request->hasParam("notification.messageRxBeep", true);
            Config.notification.stationBeep     = request->hasParam("notification.stationBeep", true);
            Config.notification.lowBatteryBeep  = request->hasParam("notification.lowBatteryBeep", true);
            Config.notification.shutDownBeep    = request->hasParam("notification.shutDownBeep", true);
        }
        Config.notification.ledFlashlight           = request->hasParam("notification.ledFlashlight", true);
        if (Config.notification.ledFlashlight) Config.notification.ledFlashlightPin = getParamIntSafe("notification.ledFlashlightPin", Config.notification.ledFlashlightPin);

        //  PTT Trigger
        Config.ptt.active                       = request->hasParam("ptt.active", true);
        if (Config.ptt.active) {
            Config.ptt.reverse                  = request->hasParam("ptt.reverse", true);
            Config.ptt.io_pin                   = getParamIntSafe("ptt.io_pin", Config.ptt.io_pin);
            Config.ptt.preDelay                 = getParamIntSafe("ptt.preDelay", Config.ptt.preDelay);
            Config.ptt.postDelay                = getParamIntSafe("ptt.postDelay", Config.ptt.postDelay);
        }

        bool saveSuccess = Config.writeFile();

        if (saveSuccess) {
            Serial.println("Configuration saved successfully");
            AsyncWebServerResponse *response = request->beginResponse(302, "text/html", "");
            response->addHeader("Location", appMode ? "/konfig?success=1" : "/?success=1");
            request->send(response);

            displayToggle(false);
            delay(500);
            ESP.restart();
        } else {
            Serial.println("Error saving configuration!");
            String errorPage = "<!DOCTYPE html><html lang=\"pl\"><head><meta charset=\"utf-8\"><title>Błąd</title></head><body>";
            errorPage += "<h1>Błąd konfiguracji</h1>";
            errorPage += "<p>Nie udało się zapisać nowej konfiguracji. Spróbuj ponownie.</p>";
            errorPage += "<a href='/'>Wróć</a></body></html>";

            AsyncWebServerResponse *response = request->beginResponse(500, "text/html; charset=utf-8", errorPage);
            request->send(response);
        }
    }

    void handleAction(AsyncWebServerRequest *request) {
        if (!request->hasParam("type")) {          // 14.11: bez parametru byl restart (pusty wskaznik)
            request->send(400, "text/plain", "Brak parametru type");
            return;
        }
        String type = request->getParam("type", false)->value();

        if (type == "send-beacon") {
            if (APRSPacketLib::checkNocall(Config.beacons[myBeaconsIndex].callsign)) {
                request->send(200, "text/plain; charset=utf-8", "Najpierw ustaw swój znak (teraz jest NOCALL)");
            } else if (!gps.location.isValid() || gps.location.age() > 10000) {
                request->send(200, "text/plain; charset=utf-8", "Brak fixa GPS – beacon nie został wysłany");
            } else {
                beaconRequest = true;
                request->send(200, "text/plain; charset=utf-8", "Beacon zaraz zostanie wysłany");
            }
        } else if (type == "reboot") {
            displayToggle(false);
            ESP.restart();
        } else {
            request->send(404, "text/plain", "Nie znaleziono");
        }
    }

    void handleStyle(AsyncWebServerRequest *request) {
        AsyncWebServerResponse *response = request->beginResponse(200, "text/css", (const uint8_t*)web_style_css, web_style_css_len);
        response->addHeader("Content-Encoding", "gzip");
        request->send(response);
    }

    void handleScript(AsyncWebServerRequest *request) {
        AsyncWebServerResponse *response = request->beginResponse(200, "text/javascript", (const uint8_t*)web_script_js, web_script_js_len);
        response->addHeader("Content-Encoding", "gzip");
        request->send(response);
    }

    void handleBootstrapStyle(AsyncWebServerRequest *request) {
        AsyncWebServerResponse *response = request->beginResponse(200, "text/css", (const uint8_t*)web_bootstrap_css, web_bootstrap_css_len);
        response->addHeader("Content-Encoding", "gzip");
        response->addHeader("Cache-Control", "max-age=3600");
        request->send(response);
    }

    void handleBootstrapScript(AsyncWebServerRequest *request) {
        AsyncWebServerResponse *response = request->beginResponse(200, "text/javascript", (const uint8_t*)web_bootstrap_js, web_bootstrap_js_len);
        response->addHeader("Content-Encoding", "gzip");
        response->addHeader("Cache-Control", "max-age=3600");
        request->send(response);
    }

    #ifdef HAS_WEBAPP
    void handleApp(AsyncWebServerRequest *request) {
        AsyncWebServerResponse *response = request->beginResponse(200, "text/html", (const uint8_t*)web_app_html,
                                                                  (size_t)(web_app_html_end - web_app_html));
        response->addHeader("Content-Encoding", "gzip");
        response->addHeader("Cache-Control", "no-cache");
        request->send(response);
    }
    #endif

    void routes(bool app) {
        #ifdef HAS_WEBAPP
            if (app) {
                server.on("/", HTTP_GET, handleApp);
                server.on("/konfig", HTTP_GET, handleHome);
                WEBAPP_Utils::routes(server);   // 22.11: zakladka WiFi
            } else
        #endif
        server.on("/", HTTP_GET, handleHome);
        server.on("/status", HTTP_GET, handleStatus);
        if (!rxLock) rxLock = xSemaphoreCreateMutex();
        server.on("/received-packets.json", HTTP_GET, handleReceivedPackets);
        server.on("/configuration.json", HTTP_GET, handleReadConfiguration);
        server.on("/configuration.json", HTTP_POST, handleWriteConfiguration);
        server.on("/action", HTTP_POST, handleAction);
        server.on("/style.css", HTTP_GET, handleStyle);
        server.on("/script.js", HTTP_GET, handleScript);
        server.on("/bootstrap.css", HTTP_GET, handleBootstrapStyle);
        server.on("/bootstrap.js", HTTP_GET, handleBootstrapScript);
        server.on("/favicon.png", HTTP_GET, handleFavicon);
        #ifdef HAS_MAP
            server.on("/slad.kml", HTTP_GET, handleTrackKml);     // 16.11: eksport KML przejechanej trasy
        #endif
        #ifdef HAS_SSTV
            SSTV_Utils::webRoutes(server);          // 18.11: /sstv - obrazy do nadania SSTV (karta albo pamiec)
        #endif
        #ifdef HAS_STNC
            STNC_Utils::webRoutes(server);          // 23.11: /modem - terminal i pliki modemu STNC (NPRv2)
        #endif
        #ifdef HAS_NPR
            NPR_Utils::webRoutes(server);           // 24.11: /npr - siec NPR (panel jak NPRv2, terminal, pliki)
        #endif
        #ifdef HAS_ROUTES
            ROUTE_Utils::webRegister(server);       // 29.11: /trasy, /trasa.kml, /kml-upload, /mapa-info, /mapa-kafle
        #endif

        server.onNotFound(handleNotFound);
    }

    void setup() {
        routes(false);
        server.begin();
    }

    #ifdef HAS_WEBAPP
    void setupApp(AsyncWebHandler* extra) {     // 22.11: trasy raz (ponowne wlaczenie = tylko begin)
        static bool done = false;
        appMode = true;
        if (!done) {                            // raz: serwer slucha do restartu (stop strony = tylko WiFi)
            if (extra) server.addHandler(extra);
            routes(true);
            server.begin();
            done = true;
        }
    }

    void end() {
        server.end();
    }
    #endif

}