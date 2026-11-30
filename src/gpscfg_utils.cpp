/* GPS u-blox (14.11, uzytkownik) - opis w include/gpscfg_utils.h.
 *
 * Konfiguracja przez UBX-CFG-VALSET (klucze CFG-SIGNAL-*, warstwa RAM). Baza satelitow: zapytanie UBX-MGA-DBD (pusta
 * ramka) - odbiornik odsyla seria ramek MGA-DBD; zapisane w calosci (z naglowkiem UBX) i oddane przy starcie bez zmian
 * (tak przewiduje u-blox), po pozycji przyblizonej UBX-MGA-INI-POS_LLH. Bez zegara przy starcie (T-Deck nie ma RTC)
 * czasu nie podajemy - odbiornik bierze go z pierwszego satelity, potem od razu ma efemerydy pozostalych.
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 */

#include "fs_check.h"                     // 23.11: zapis pliku z kontrola rozmiaru (SPIFFS ucina koncowke)
#include "board_pinout.h"
#include "gpscfg_utils.h"
#include "utils.h"                  // 15.11: czas UTC / PL

#ifdef HAS_UBLOX_CFG

#include <TinyGPS++.h>
#include <SPIFFS.h>
#include <TimeLib.h>
#include <logger.h>
#include <esp_system.h>
#include <esp_heap_caps.h>

extern HardwareSerial   gpsSerial;
extern TinyGPSPlus      gps;
extern logging::Logger  logger;

namespace GPSCFG_Utils {

    const char*     DB_FILE     = "/gpsdb.bin";
    const char*     DB_TMP      = "/gpsdb.tmp";
    const size_t    DB_MAX      = 16384;            // baza zwykle 2-8 KB
    const uint32_t  DB_FIRST_MS = 300000UL;         // pierwszy zapis 5 min po fixie
    const uint32_t  DB_EVERY_MS = 1800000UL;        // potem co 30 min

    struct DbHdr { char magic[4]; uint16_t ver, frames; uint32_t len; int32_t lat, lon, alt; uint32_t utc; };

    // parser ramek UBX ze strumienia GPS (NMEA idzie obok)
    uint8_t     rxState = 0, rxCls = 0, rxId = 0, rxCkA = 0, rxCkB = 0;
    uint16_t    rxLen = 0, rxPos = 0;
    uint8_t     rxBuf[256];
    int8_t      ackState = -1;                      // -1 czekam, 1 ACK, 0 NAK
    uint8_t     ackCls = 0, ackId = 0;

    uint8_t*    dump = nullptr;                     // zrzut bazy (zbierany w tle)
    size_t      dumpLen = 0;
    uint16_t    dumpFrames = 0;
    bool        collecting = false;
    uint32_t    collectStartMs = 0, collectLastMs = 0;

    uint8_t*    restore = nullptr;                  // baza z pliku do odbiornika (ramka po ramce)
    size_t      restoreLen = 0, restorePos = 0;
    uint16_t    restoreFrames = 0, restoreSent = 0;
    uint32_t    restoreMs = 0;

    uint32_t    firstFixMs = 0, lastDumpMs = 0;
    String      sysText = "?";
    String      dbText  = "brak";               // stan bazy satelitow na ekranie Informacje GPS
    bool        started = false;

    uint8_t* bigBuf(size_t n) {
        uint8_t* p = (uint8_t*)heap_caps_malloc(n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        return p ? p : (uint8_t*)malloc(n);
    }

    void ubxSend(uint8_t cls, uint8_t id, const uint8_t* pl, uint16_t len) {
        uint8_t h[6] = {0xB5, 0x62, cls, id, (uint8_t)(len & 0xFF), (uint8_t)(len >> 8)};
        uint8_t a = 0, b = 0;
        for (int i = 2; i < 6; i++) {
            a += h[i];
            b += a;
        }
        for (uint16_t i = 0; i < len; i++) {
            a += pl[i];
            b += a;
        }
        uint8_t ck[2] = {a, b};
        gpsSerial.write(h, 6);
        if (len) gpsSerial.write(pl, len);
        gpsSerial.write(ck, 2);
    }

    void frameDone() {
        if (rxCls == 0x05 && rxLen >= 2) {          // ACK-ACK (01) / ACK-NAK (00)
            ackCls   = rxBuf[0];
            ackId    = rxBuf[1];
            ackState = rxId == 0x01 ? 1 : 0;
        } else if (rxCls == 0x13 && rxId == 0x80 && collecting && rxLen <= sizeof(rxBuf)) {   // MGA-DBD
            size_t need = rxLen + 8;
            if (dump && dumpLen + need <= DB_MAX) {
                uint8_t* p = dump + dumpLen;
                p[0] = 0xB5;
                p[1] = 0x62;
                p[2] = rxCls;
                p[3] = rxId;
                p[4] = rxLen & 0xFF;
                p[5] = rxLen >> 8;
                memcpy(p + 6, rxBuf, rxLen);
                p[6 + rxLen] = rxCkA;
                p[7 + rxLen] = rxCkB;
                dumpLen += need;
                dumpFrames++;
            }
            collectLastMs = millis();
        }
    }

    void feed(uint8_t c) {
        switch (rxState) {
            case 0: if (c == 0xB5) rxState = 1; break;
            case 1: rxState = (c == 0x62) ? 2 : (c == 0xB5 ? 1 : 0); break;
            case 2: rxCls = c; rxCkA = c; rxCkB = c; rxState = 3; break;
            case 3: rxId = c; rxCkA += c; rxCkB += rxCkA; rxState = 4; break;
            case 4: rxLen = c; rxCkA += c; rxCkB += rxCkA; rxState = 5; break;
            case 5:
                rxLen |= (uint16_t)c << 8;
                rxCkA += c;
                rxCkB += rxCkA;
                rxPos = 0;
                rxState = rxLen > 1024 ? 0 : (rxLen ? 6 : 7);
                break;
            case 6:
                if (rxPos < sizeof(rxBuf)) rxBuf[rxPos] = c;
                rxPos++;
                rxCkA += c;
                rxCkB += rxCkA;
                if (rxPos >= rxLen) rxState = 7;
                break;
            case 7: rxState = (c == rxCkA) ? 8 : 0; break;
            case 8:
                if (c == rxCkB) frameDone();
                rxState = 0;
                break;
            default: rxState = 0; break;
        }
    }

    void pump() {                                   // czekanie przy starcie / wylaczeniu: NMEA dalej do TinyGPS
        while (gpsSerial.available() > 0) {
            uint8_t c = gpsSerial.read();
            gps.encode(c);
            feed(c);
        }
    }

    int8_t valset(const uint32_t* keys, const uint8_t* vals, int n) {      // 1 ACK, 0 NAK, -1 brak odpowiedzi
        uint8_t pl[4 + 16 * 5];
        int k = 4;
        pl[0] = 0x00;                               // wersja
        pl[1] = 0x01;                               // warstwa RAM (przy kazdym starcie od nowa)
        pl[2] = pl[3] = 0;
        for (int i = 0; i < n && i < 16; i++) {
            memcpy(pl + k, &keys[i], 4);
            k += 4;
            pl[k++] = vals[i];
        }
        ackState = -1;
        ubxSend(0x06, 0x8A, pl, k);
        uint32_t t0 = millis();
        while (millis() - t0 < 800) {
            pump();
            if (ackState >= 0 && ackCls == 0x06 && ackId == 0x8A) return ackState;
            delay(5);
        }
        return -1;
    }

    void finishDump() {
        collecting = false;
        lastDumpMs = millis();
        if (dump && dumpFrames) {                   // pusty zrzut (np. jeszcze bez satelitow): stary plik zostaje
            DbHdr h;
            memcpy(h.magic, "TDDB", 4);
            h.ver    = 1;
            h.frames = dumpFrames;
            h.len    = dumpLen;
            h.lat    = gps.location.isValid() ? (int32_t)lround(gps.location.lat() * 1e7) : 0;
            h.lon    = gps.location.isValid() ? (int32_t)lround(gps.location.lng() * 1e7) : 0;
            h.alt    = gps.altitude.isValid() ? (int32_t)lround(gps.altitude.meters() * 100.0) : 0;
            h.utc    = (timeStatus() != timeNotSet && year() >= 2026) ? (uint32_t)now() : 0;
            MemOut f;                               // 23.11: zapis z kontrola
            f.write((const uint8_t*)&h, sizeof(h));
            f.write(dump, dumpLen);
            if (f.saveNew(SPIFFS, DB_TMP)) {
                SPIFFS.remove(DB_FILE);
                SPIFFS.rename(DB_TMP, DB_FILE);
            }
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "GPS", "baza satelitow zapisana: %u ramek, %u B",
                       (unsigned)dumpFrames, (unsigned)dumpLen);
            if (h.utc) {
                char b[24];
                const time_t lt = Utils::toLocal((time_t)h.utc);
                snprintf(b, sizeof(b), "zapisana %02d:%02d %s", hour(lt), minute(lt), Utils::tzName());
                dbText = b;
            } else {
                dbText = "zapisana";
            }
        } else {
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "GPS", "baza satelitow: odbiornik nic nie oddal");
        }
        if (dump) free(dump);
        dump       = nullptr;
        dumpLen    = 0;
        dumpFrames = 0;
    }

    void pollDump() {
        if (!started || collecting) return;
        if (!dump) dump = bigBuf(DB_MAX);
        if (!dump) return;
        dumpLen        = 0;
        dumpFrames     = 0;
        collecting     = true;
        collectStartMs = collectLastMs = millis();
        ubxSend(0x13, 0x80, nullptr, 0);            // UBX-MGA-DBD (zapytanie)
    }

    void saveNow() {                                // wylaczenie / restart: czeka na zrzut do 2 s
        if (!started) return;
        #ifdef DEV_DIAG
            Serial.print("#SHUT gps start\n");
            Serial.flush();
        #endif
        pollDump();
        uint32_t t0 = millis();
        while (collecting && millis() - t0 < 2000) {
            pump();
            if (dumpFrames && millis() - collectLastMs > 400) break;
            delay(5);
        }
        if (collecting) finishDump();
        #ifdef DEV_DIAG
            Serial.print("#SHUT gps koniec\n");
            Serial.flush();
        #endif
    }

    void begin() {
        // bufor nadawania UART (baza wysylana bez czekania w petli)
        uint32_t baud = gpsSerial.baudRate();
        gpsSerial.end();
        gpsSerial.setTxBufferSize(2048);
        gpsSerial.begin(baud, SERIAL_8N1, GPS_TX, GPS_RX);
        started = true;
        // (1) systemy: M10 slucha najwyzej 4 glownych naraz, a GLONASS (1602 MHz) tylko z BeiDou na B1C (1575 MHz, jak
        // GPS) zamiast domyslnego B1I - stad proba 1: GPS + Galileo + GLONASS + BeiDou B1C + SBAS (EGNOS); odrzucona =
        // proba 2: GPS + Galileo + BeiDou B1I + SBAS (bez GLONASS). QZSS (Japonia, z Polski niewidoczny) wylaczony.
        static const uint32_t K[13] = {0x1031001F, 0x10310001,     // GPS, L1C/A
                                       0x10310020, 0x10310005,     // SBAS, L1C/A
                                       0x10310021, 0x10310007,     // Galileo, E1
                                       0x10310022, 0x1031000D,     // BeiDou, B1I
                                       0x1031000F,                 // BeiDou B1C
                                       0x10310024, 0x10310012,     // QZSS, L1C/A
                                       0x10310025, 0x10310018};    // GLONASS, L1
        uint8_t v1[13] = {1, 1, 1, 1, 1, 1, 1, 0, 1, 0, 0, 1, 1};
        uint8_t v2[13] = {1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0};
        int8_t r = valset(K, v1, 13);
        if (r == 1) {
            sysText = "GPS+Galileo+GLONASS+BeiDou+SBAS";
        } else if (r == 0) {
            r = valset(K, v2, 13);
            sysText = r == 1 ? "GPS+Galileo+BeiDou+SBAS (bez GLONASS)" : "bez zmian (odbiornik odrzucil)";
        } else {
            sysText = "brak odpowiedzi UBX (nie u-blox?)";
        }
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "GPS", "systemy satelitow: %s", sysText.c_str());
        // (2) baza satelitow z pliku + przyblizona pozycja
        if (SPIFFS.exists(DB_FILE)) {
            File f = SPIFFS.open(DB_FILE, FILE_READ);
            DbHdr h;
            if (f && f.read((uint8_t*)&h, sizeof(h)) == sizeof(h) && memcmp(h.magic, "TDDB", 4) == 0 && h.ver == 1 &&
                h.len > 0 && h.len <= DB_MAX) {
                restore = bigBuf(h.len);
                if (restore && f.read(restore, h.len) == h.len) {
                    restoreLen    = h.len;
                    restorePos    = 0;
                    restoreFrames = h.frames;
                    restoreSent   = 0;
                    if (h.lat || h.lon) {           // UBX-MGA-INI-POS_LLH: ostatnia pozycja, dokladnosc 50 km
                        uint8_t pl[20] = {0x01, 0x00, 0, 0};
                        uint32_t acc = 5000000UL;
                        memcpy(pl + 4, &h.lat, 4);
                        memcpy(pl + 8, &h.lon, 4);
                        memcpy(pl + 12, &h.alt, 4);
                        memcpy(pl + 16, &acc, 4);
                        ubxSend(0x13, 0x40, pl, 20);
                    }
                    logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "GPS", "baza satelitow z pamieci: %u ramek, %u B",
                               (unsigned)h.frames, (unsigned)h.len);
                    dbText = "wczytana (" + String(h.frames) + ")";
                } else if (restore) {
                    free(restore);
                    restore = nullptr;
                }
            }
            if (f) f.close();
        }
        esp_register_shutdown_handler(saveNow);     // ESP.restart(): zrzut bazy przed restartem
    }

    void loop() {
        if (!started) return;
        uint32_t nowMs = millis();
        if (restore && nowMs - restoreMs >= 10) {   // ramka bazy co 10 ms, gdy jest miejsce w buforze UART
            restoreMs = nowMs;
            if (restorePos + 8 <= restoreLen && restore[restorePos] == 0xB5 && restore[restorePos + 1] == 0x62) {
                size_t fl = (size_t)(restore[restorePos + 4] | (restore[restorePos + 5] << 8)) + 8;
                if (restorePos + fl > restoreLen) {
                    restorePos = restoreLen;
                } else if (gpsSerial.availableForWrite() >= (int)fl) {
                    gpsSerial.write(restore + restorePos, fl);
                    restorePos += fl;
                    restoreSent++;
                }
            } else {
                restorePos = restoreLen;
            }
            if (restorePos >= restoreLen) {
                logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "GPS", "baza satelitow oddana odbiornikowi: %u ramek",
                           (unsigned)restoreSent);
                free(restore);
                restore = nullptr;
            }
        }
        if (collecting && ((dumpFrames && nowMs - collectLastMs > 1000) || nowMs - collectStartMs > 5000)) finishDump();
        bool fix = gps.location.isValid() && gps.location.age() < 5000;
        if (fix && !firstFixMs) firstFixMs = nowMs;
        if (fix && !collecting && !restore &&
            ((!lastDumpMs && firstFixMs && nowMs - firstFixMs > DB_FIRST_MS) || (lastDumpMs && nowMs - lastDumpMs > DB_EVERY_MS))) {
            pollDump();                             // 5 min po pierwszym fixie, potem co 30 min
        }
    }

    String status() {
        return "systemy: " + sysText + "  baza: " + dbText;
    }

    String dbState() { return dbText; }

}

#else

namespace GPSCFG_Utils {
    void begin() {}
    void feed(uint8_t c) { (void)c; }
    void loop() {}
    void saveNow() {}
    void pollDump() {}
    String status() { return ""; }
    String dbState() { return ""; }
}

#endif
