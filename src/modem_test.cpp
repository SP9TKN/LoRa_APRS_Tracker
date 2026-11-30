/* MODEM - test na stole (23.11) - SP9TKN 2026. Opis: modem_test.h
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 *
 * fw_mdm_2 (pierwszy przebieg): nadajnik 4,4-4,6 ms narzutu na paczke (RadioLib: ~30 transakcji SPI 2 MHz z kontrola
 * stanu), odbiornik gubil 30 % przy 300k / 11 % przy 100k / 1 % przy 50k bez zlych CRC - slowo synchronizacji 4 B
 * daje w RadioLib wykrywanie preambuly 32 bity przy preambule 32 bity (AGC zjada poczatek). fw_mdm_3: slowo 2 B
 * (wykrywanie 16 bitow), preambula do wyboru, SPI do wyboru, szybka sciezka nadawania (bufor + IRQ + SetTx).
 */

#include "modem_test.h"

#ifdef DEV_DIAG

#include <RadioLib.h>
#include <logger.h>
#include "board_pinout.h"
#include "lora_utils.h"
#include "configuration.h"
#ifdef HAS_TFT
    #include "tft_canvas_utils.h"
#endif

#ifndef RADIO_TCXO_VOLTAGE
    #define RADIO_TCXO_VOLTAGE  1.8                 // jak lora_utils.cpp (T-Deck Plus: 1,8 V)
#endif

extern SX1262               radio;
extern logging::Logger      logger;
extern bool                 operationDone;
extern bool                 transmitFlag;
extern volatile uint32_t    loopCnt;                // straznik petli (60 s bez obiegu = restart): test go podbija
extern Beacon*              currentBeacon;          // znak w kazdej paczce (moc ponad 10 mW = praca amatorska)
void displayWake();                                 // display.cpp: SLPOUT + DISPON (zapis po radiu na wspolnej szynie)

namespace MODEM_TEST {

    struct Mode {
        const char* name;
        bool        lora;
        float       kbps, devKhz, bwKhz;            // GFSK: szybkosc, dewiacja, filtr odbioru; LoRa: szerokosc w bwKhz
        uint8_t     sf, cr;
    };

    const Mode MODES[5] = {
        {"-",                              false, 0.0f,   0.0f,   0.0f,   0, 0},
        {"GFSK 300k dew 100k filtr 467",   false, 300.0f, 100.0f, 467.0f, 0, 0},
        {"GFSK 100k dew 50k filtr 312",    false, 100.0f, 50.0f,  312.0f, 0, 0},
        {"GFSK 50k dew 25k filtr 117.3",   false, 50.0f,  25.0f,  117.3f, 0, 0},
        {"LoRa PL SF9 BW125 CR4/7",        true,  0.0f,   0.0f,   125.0f, 9, 7},
    };
    float           RF_MHZ    = 434.300f;           // 434,300 albo 434,450 (czestotliwosci testowe)
    const int8_t    RF_DBM    = -9;
    const uint8_t   SYNC[4]   = {0x4D, 0x44, 0x4D, 0x31};      // "MDM1": dlugosc 2-4 B = wykrywanie preambuly 16-32 bity
                                                                // (RadioLib: min(slowo, preambula))
    const uint8_t   LORA_SYNC = 0x5A;
    const uint16_t  PRE_FSK   = 32;                 // bity (domyslnie)
    const uint16_t  PRE_LORA  = 8;                  // symbole
    const int       MAXN      = 2000;
    const uint32_t  SPI_DEF   = 2000000UL;          // RadioLib: RADIOLIB_DEFAULT_SPI_SETTINGS

    uint8_t buf[256];
    uint8_t seen[MAXN / 8];

    // chronione czesci RadioLib (getMod, ustawienia SPI) - wskaznik na skladowa przez klase pochodna
    struct RadioPeek : SX1262 {
        static Module* mod(SX1262& r) { return (r.*(&RadioPeek::getMod))(); }
    };
    struct HalPeek : ArduinoHal {
        static SPISettings& spi(ArduinoHal* h) { return h->*(&HalPeek::spiSettings); }
    };

    void setSpiHz(uint32_t hz) {
        Module* md = RadioPeek::mod(radio);
        if (md && md->hal) HalPeek::spi(static_cast<ArduinoHal*>(md->hal)) = SPISettings(hz, MSBFIRST, SPI_MODE0);
    }

    // tresc: naglowek + bajty pseudolosowe z numeru paczki (odbiornik sprawdza kazdy bajt, nie tylko CRC radia)
    inline uint8_t lcg(uint32_t& s) {
        s = s * 1664525UL + 1013904223UL;
        return (uint8_t)(s >> 24);
    }

    const int DATA0 = 22;                           // 0-11 naglowek, 12-21 znak (spacje), od 22 bajty pseudolosowe

    void fill(uint8_t* p, int len, uint8_t mode, uint16_t seq, uint16_t total) {
        p[0] = 'M';
        p[1] = 'D';
        p[2] = mode;
        p[3] = 0;
        p[4] = seq & 0xFF;
        p[5] = seq >> 8;
        p[6] = total & 0xFF;
        p[7] = total >> 8;
        const uint32_t t = micros();
        memcpy(p + 8, &t, 4);
        const String call = currentBeacon ? currentBeacon->callsign : String("");
        for (int i = 0; i < 10; i++) p[12 + i] = i < (int)call.length() ? (uint8_t)call[i] : ' ';
        uint32_t s = 0x9E3779B9UL ^ seq;
        for (int i = DATA0; i < len; i++) p[i] = lcg(s);
    }

    int badBytes(const uint8_t* p, int len) {
        uint32_t s = 0x9E3779B9UL ^ (uint16_t)(p[4] | (p[5] << 8));
        int bad = 0;
        for (int i = DATA0; i < len; i++)
            if (p[i] != lcg(s)) bad++;
        return bad;
    }

    bool start(uint8_t m, uint16_t pre, uint32_t spiHz, uint8_t syncLen, int8_t dbm = RF_DBM) {
        const Mode& md = MODES[m];
        radio.standbyXOSC = false;                  // reset + konfiguracja TCXO w begin() tylko z RC (z XOSC: blad -707)
        setSpiHz(spiHz);
        int16_t s;
        if (md.lora) s = radio.begin(RF_MHZ, md.bwKhz, md.sf, md.cr, LORA_SYNC, dbm, pre, RADIO_TCXO_VOLTAGE);
        else         s = radio.beginFSK(RF_MHZ, md.kbps, md.devKhz, md.bwKhz, dbm, pre, RADIO_TCXO_VOLTAGE);
        if (s != RADIOLIB_ERR_NONE) {
            Serial.printf("#MDM blad radia %d (tryb %u, SPI %lu Hz)\n", (int)s, (unsigned)m, (unsigned long)spiHz);
            return false;
        }
        radio.setDio2AsRfSwitch(true);
        radio.setRxBoostedGainMode(true);
        if (md.lora) {
            radio.setCRC(true);
        } else {
            radio.setSyncWord((uint8_t*)SYNC, syncLen);
            radio.setCRC(2);
            radio.setDataShaping(RADIOLIB_SHAPING_0_5);
            radio.setWhitening(true);
        }
        // TCXO wlaczony miedzy paczkami: czuwanie na XOSC i powrot po nadaniu/odbiorze tez na XOSC (z RC kazda paczka
        // czekalaby ~5 ms na rozruch TCXO - opoznienie z setTCXO w RadioLib)
        radio.standbyXOSC = true;
        radio.standby();
        const uint8_t fb = RADIOLIB_SX126X_RX_TX_FALLBACK_MODE_STDBY_XOSC;
        s = RadioPeek::mod(radio)->SPIwriteStream(RADIOLIB_SX126X_CMD_SET_RX_TX_FALLBACK_MODE, &fb, 1);
        if (s != RADIOLIB_ERR_NONE) Serial.printf("#MDM uwaga: tryb powrotu XOSC blad %d\n", (int)s);
        return true;
    }

    void stop() {
        radio.standby();
        radio.standbyXOSC = false;
        setSpiHz(SPI_DEF);
        LoRa_Utils::setup();                        // z powrotem LoRa APRS
        operationDone = true;
        transmitFlag  = true;
        displayWake();
        #ifdef HAS_TFT
            TFTCANVAS_Utils::invalidate();
        #endif
    }

    // szybka sciezka: dlugosc, przerwania DIO1 i adres bufora zostaja z pierwszej paczki (RadioLib startTransmit),
    // po nadaniu radio samo wraca do czuwania XOSC - zostaje bufor, czyszczenie IRQ i SetTx, bez kontroli stanu
    bool txFast(Module* md, const uint8_t* p, int len, uint32_t timeoutUs) {
        const uint8_t cmdW[2] = {RADIOLIB_SX126X_CMD_WRITE_BUFFER, 0x00};
        if (md->SPIwriteStream(cmdW, 2, p, (size_t)len, true, false) != RADIOLIB_ERR_NONE) return false;
        const uint8_t clr[2] = {(uint8_t)(RADIOLIB_SX126X_IRQ_ALL >> 8), (uint8_t)(RADIOLIB_SX126X_IRQ_ALL & 0xFF)};
        if (md->SPIwriteStream(RADIOLIB_SX126X_CMD_CLEAR_IRQ_STATUS, clr, 2, true, false) != RADIOLIB_ERR_NONE) return false;
        const uint8_t txc[3] = {0, 0, 0};
        if (md->SPIwriteStream(RADIOLIB_SX126X_CMD_SET_TX, txc, 3, true, false) != RADIOLIB_ERR_NONE) return false;
        const uint32_t t0 = micros();
        while (!digitalRead(RADIO_DIO1_PIN))
            if (micros() - t0 > timeoutUs) return false;
        return true;
    }

    bool waitDio1(uint32_t timeoutUs) {
        const uint32_t t0 = micros();
        while (!digitalRead(RADIO_DIO1_PIN))
            if (micros() - t0 > timeoutUs) return false;
        return true;
    }

    void tx(uint8_t m, int n, int len, uint16_t pre, uint32_t spiHz, bool fast, uint32_t gapUs, uint8_t syncLen,
            int8_t dbm) {
        if (!start(m, pre, spiHz, syncLen, dbm)) {
            stop();
            return;
        }
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "MDM", "nadawanie %s %d x %d B, %.3f MHz %d dBm, pre %u, SPI %lu, "
                   "szybko %d, przerwa %lu us", MODES[m].name, n, len, RF_MHZ, (int)dbm, (unsigned)pre,
                   (unsigned long)spiHz, fast ? 1 : 0, (unsigned long)gapUs);
        const uint32_t toa = (uint32_t)radio.getTimeOnAir(len);
        const uint32_t tmo = toa * 3 + 20000UL;
        Module* md = RadioPeek::mod(radio);
        int ok = 0, err = 0, lastErr = 0;
        const uint32_t t0 = micros();
        uint32_t tk = t0, cycMax = 0;
        for (int k = 0; k < n; k++) {
            const uint32_t tn = micros();
            if (k > 0 && tn - tk > cycMax) cycMax = tn - tk;                   // najdluzszy cykl (przestoj nadajnika?)
            tk = tn;
            fill(buf, len, m, (uint16_t)k, (uint16_t)n);
            int16_t s = RADIOLIB_ERR_NONE;
            if (!fast) {
                s = radio.transmit(buf, len);
            } else if (k == 0) {                    // pierwsza przez RadioLib: dlugosc, DIO1, adres bufora
                s = radio.startTransmit(buf, len);
                if (s == RADIOLIB_ERR_NONE && !waitDio1(tmo)) s = RADIOLIB_ERR_TX_TIMEOUT;
            } else if (!txFast(md, buf, len, tmo)) {
                s = RADIOLIB_ERR_TX_TIMEOUT;
            }
            if (s == RADIOLIB_ERR_NONE) ok++;
            else {
                err++;
                lastErr = s;
            }
            loopCnt++;
            if (gapUs) delayMicroseconds(gapUs);    // przerwa miedzy paczkami (test: zaleznosc strat od przerwy)
        }
        const uint32_t dt = micros() - t0;
        if (fast) radio.finishTransmit();
        stop();
        Serial.printf("#MDMTX tryb=%u %s czest=%.3f moc=%d pre=%u synch=%u spi=%lu szybko=%d przerwa=%lu ramek=%d/%d "
                      "bajtow=%d czas=%lu ms eter_ramki=%lu us cykl=%lu us cykl_max=%lu us narzut=%ld us predkosc=%.1f kb/s "
                      "bledy=%d ostatni_blad=%d\n", (unsigned)m, MODES[m].name, RF_MHZ, (int)dbm, (unsigned)pre,
                      (unsigned)syncLen,
                      (unsigned long)(spiHz / 1000000UL), fast ? 1 : 0, (unsigned long)gapUs, ok, n, len,
                      (unsigned long)(dt / 1000), (unsigned long)toa, (unsigned long)(n ? dt / n : 0),
                      (unsigned long)cycMax, (long)(n ? (long)(dt / n) - (long)toa : 0),
                      dt ? ok * len * 8.0f * 1000.0f / dt : 0.0f, err, lastErr);
    }

    // opcje odbioru (maska): 1 = surowe SPI (IRQ, stan bufora, bufor, czyszczenie - bez kontroli stanu), 2 = bez RSSI,
    // 4 = czyscic tylko RX_DONE + CRC_ERR (z 1), 8 = SetRx po kazdej paczce (z 1; psuje odbior - nie uzywac),
    // 16 = bez wzmocnienia odbioru (boost), 32 = liczyc zdarzenia "preambula" i "slowo synchronizacji" (z 1, na DIO1)
    void rx(uint8_t m, int sec, uint32_t spiHz, uint32_t opt, uint8_t syncLen) {
        if (!start(m, MODES[m].lora ? PRE_LORA : PRE_FSK, spiHz, syncLen)) {
            stop();
            return;
        }
        const bool lora = MODES[m].lora;
        const bool raw = (opt & 1) || (opt & 32), noRssi = opt & 2, evt = opt & 32;
        if (opt & 16) radio.setRxBoostedGainMode(false);
        Module* md = RadioPeek::mod(radio);
        const uint16_t clrMask = (opt & 4) ? (RADIOLIB_SX126X_IRQ_RX_DONE | RADIOLIB_SX126X_IRQ_CRC_ERR) : RADIOLIB_SX126X_IRQ_ALL;
        const uint8_t clr[2] = {(uint8_t)(clrMask >> 8), (uint8_t)(clrMask & 0xFF)};
        const uint8_t rxc[3] = {0xFF, 0xFF, 0xFF};
        memset(seen, 0, sizeof(seen));
        radio.startReceive();                       // ciagly odbior: po paczce radio zostaje w odbiorze
        {                                           // ResetStats: licznik paczek samego radia (GetStats na koncu)
            const uint8_t z[6] = {0, 0, 0, 0, 0, 0};
            md->SPIwriteStream(RADIOLIB_SX126X_CMD_RESET_STATS, z, 6, true, false);
        }
        if (evt) {                                  // preambula i slowo tez na DIO1 (licznik falszywych wykryc w szumie)
            const uint16_t im = RADIOLIB_SX126X_IRQ_RX_DONE | RADIOLIB_SX126X_IRQ_CRC_ERR | RADIOLIB_SX126X_IRQ_TIMEOUT |
                                RADIOLIB_SX126X_IRQ_PREAMBLE_DETECTED | RADIOLIB_SX126X_IRQ_SYNC_WORD_VALID;
            const uint8_t dp[8] = {(uint8_t)(im >> 8), (uint8_t)(im & 0xFF), (uint8_t)(im >> 8), (uint8_t)(im & 0xFF), 0, 0, 0, 0};
            md->SPIwriteStream(RADIOLIB_SX126X_CMD_SET_DIO_IRQ_PARAMS, dp, 8, true, false);
        }
        uint32_t nPre = 0, nSync = 0, nPre0 = 0, nSync0 = 0;
        Serial.printf("#MDMRX start tryb=%u %s spi=%lu opcje=%lu synch=%u\n", (unsigned)m, MODES[m].name,
                      (unsigned long)(spiHz / 1000000UL), (unsigned long)opt, (unsigned)syncLen);
        uint32_t good = 0, crc = 0, other = 0, badPk = 0, badB = 0, dup = 0, bytes = 0;
        int total = -1, seqMax = -1;
        uint32_t tFirst = 0, tLast = 0, lastRx = 0, procMax = 0, procSum = 0, procN = 0, lapMax = 0, lastTop = micros();
        float rMin = 0.0f, rMax = -200.0f, rSum = 0.0f, sMin = 99.0f, sMax = -99.0f, sSum = 0.0f;
        const uint32_t tEnd = millis() + (uint32_t)sec * 1000UL;
        while ((int32_t)(millis() - tEnd) < 0) {
            loopCnt++;
            const uint32_t top = micros();
            if (top - lastTop > lapMax && tFirst) lapMax = top - lastTop;      // najdluzszy obieg (wywlaszczenie?)
            lastTop = top;
            if (!digitalRead(RADIO_DIO1_PIN)) {
                if ((good || crc) && millis() - lastRx > (lora ? 6000UL : 2000UL)) break;     // koniec serii
                continue;
            }
            const uint32_t now = micros();
            size_t n = 0;
            int16_t s = RADIOLIB_ERR_NONE;
            uint8_t ps[3] = {0, 0, 0};
            if (raw) {
                uint8_t st[2] = {0, 0}, bs[2] = {0, 0};
                md->SPIreadStream(RADIOLIB_SX126X_CMD_GET_IRQ_STATUS, st, 2, true, false);
                const uint16_t irq = (uint16_t)((st[0] << 8) | st[1]);
                if (evt) {
                    if (irq & RADIOLIB_SX126X_IRQ_PREAMBLE_DETECTED) {
                        nPre++;
                        if (!tFirst) nPre0++;       // przed pierwsza dobra paczka (szum przed seria)
                    }
                    if (irq & RADIOLIB_SX126X_IRQ_SYNC_WORD_VALID) {
                        nSync++;
                        if (!tFirst) nSync0++;
                    }
                }
                if (!(irq & RADIOLIB_SX126X_IRQ_RX_DONE)) {
                    const uint8_t c1[2] = {(uint8_t)(irq >> 8), (uint8_t)(irq & 0xFF)};    // dokladnie widziane bity
                    md->SPIwriteStream(RADIOLIB_SX126X_CMD_CLEAR_IRQ_STATUS, evt ? c1 : clr, 2, true, false);
                    if (!evt) other++;
                    continue;
                }
                md->SPIreadStream(RADIOLIB_SX126X_CMD_GET_RX_BUFFER_STATUS, bs, 2, true, false);
                n = bs[0];
                const uint8_t cmdR[2] = {RADIOLIB_SX126X_CMD_READ_BUFFER, bs[1]};
                md->SPIreadStream(cmdR, 2, buf, n, true, false);
                if (!noRssi) md->SPIreadStream(RADIOLIB_SX126X_CMD_GET_PACKET_STATUS, ps, 3, true, false);
                const uint8_t c2[2] = {(uint8_t)(irq >> 8), (uint8_t)(irq & 0xFF)};
                md->SPIwriteStream(RADIOLIB_SX126X_CMD_CLEAR_IRQ_STATUS, evt ? c2 : clr, 2, true, false);
                if (opt & 8) md->SPIwriteStream(RADIOLIB_SX126X_CMD_SET_RX, rxc, 3, true, false);
                if (irq & RADIOLIB_SX126X_IRQ_CRC_ERR) s = RADIOLIB_ERR_CRC_MISMATCH;
            } else {
                const uint32_t irq = radio.getIrqFlags();
                if (!(irq & RADIOLIB_SX126X_IRQ_RX_DONE)) {
                    radio.clearIrqStatus();
                    other++;
                    continue;
                }
                n = radio.getPacketLength();
                if (n > 255) n = 255;
                s = radio.readData(buf, n);
            }
            lastRx = millis();
            const uint32_t pr = micros() - now;
            if (pr > procMax) procMax = pr;
            procSum += pr;
            procN++;
            if (s == RADIOLIB_ERR_CRC_MISMATCH) {
                crc++;
                continue;
            }
            if (s != RADIOLIB_ERR_NONE || n < (size_t)DATA0 || buf[0] != 'M' || buf[1] != 'D' || buf[2] != m) {
                other++;
                continue;
            }
            const uint16_t seq = buf[4] | (buf[5] << 8);
            total = buf[6] | (buf[7] << 8);
            if (seq < MAXN) {
                if (seen[seq >> 3] & (1 << (seq & 7))) {
                    dup++;
                    continue;
                }
                seen[seq >> 3] |= (uint8_t)(1 << (seq & 7));
            }
            if ((int)seq > seqMax) seqMax = seq;
            const int bb = badBytes(buf, (int)n);
            if (bb) {
                badPk++;
                badB += bb;
            }
            good++;
            if (!tFirst) tFirst = now;
            else bytes += n;                        // paczki po pierwszej: szybkosc = ich bajty / odstep pierwsza..ostatnia
            tLast = now;
            if (!noRssi) {
                float r, q = 0.0f;
                if (raw) {                          // GFSK: RssiAvg = -bajt3/2; LoRa: RssiPkt = -bajt1/2, SnrPkt = bajt2/4
                    r = lora ? -ps[0] / 2.0f : -ps[2] / 2.0f;
                    q = (int8_t)ps[1] / 4.0f;
                } else {
                    r = radio.getRSSI();
                    if (lora) q = radio.getSNR();
                }
                if (r < rMin) rMin = r;
                if (r > rMax) rMax = r;
                rSum += r;
                if (lora) {
                    if (q < sMin) sMin = q;
                    if (q > sMax) sMax = q;
                    sSum += q;
                }
            }
        }
        uint8_t gs[6] = {0, 0, 0, 0, 0, 0};          // GetStats: odebrane / zly CRC / zla dlugosc (liczy samo radio)
        md->SPIreadStream(RADIOLIB_SX126X_CMD_GET_STATS, gs, 6, true, false);
        stop();
        const uint32_t span = tLast - tFirst;
        const int expect = total > 0 ? total : (seqMax + 1);
        Serial.printf("#MDMRX tryb=%u %s opcje=%lu dobre=%lu/%d brak=%d zle_crc=%lu inne=%lu duplikaty=%lu zla_tresc=%lu (%lu B) "
                      "czas=%lu ms predkosc=%.1f kb/s obsluga=%lu/%lu us obieg_max=%lu us rssi=%.1f/%.1f/%.1f",
                      (unsigned)m, MODES[m].name, (unsigned long)opt, (unsigned long)good, expect,
                      expect > 0 ? expect - (int)good : 0, (unsigned long)crc, (unsigned long)other, (unsigned long)dup,
                      (unsigned long)badPk, (unsigned long)badB, (unsigned long)(span / 1000),
                      span ? bytes * 8.0f * 1000.0f / span : 0.0f, (unsigned long)(procN ? procSum / procN : 0),
                      (unsigned long)procMax, (unsigned long)lapMax, good && !noRssi ? rMin : 0.0f,
                      good && !noRssi ? rSum / good : 0.0f, good && !noRssi ? rMax : 0.0f);
        if (lora && good && !noRssi) Serial.printf(" snr=%.1f/%.1f/%.1f", sMin, sSum / good, sMax);
        if (evt) Serial.printf(" preambul=%lu (przed seria %lu) slow=%lu (przed %lu)", (unsigned long)nPre,
                               (unsigned long)nPre0, (unsigned long)nSync, (unsigned long)nSync0);
        Serial.printf(" radio_odebral=%u radio_crc=%u radio_dlugosc=%u czest=%.3f", (unsigned)((gs[0] << 8) | gs[1]),
                      (unsigned)((gs[2] << 8) | gs[3]), (unsigned)((gs[4] << 8) | gs[5]), RF_MHZ);
        Serial.print("\n");
        if (expect > 0 && expect <= MAXN && (int)good < expect) {     // pierwsze brakujace numery (wzor strat)
            String b;
            int k = 0;
            for (int i = 0; i < expect && k < 30; i++)
                if (!(seen[i >> 3] & (1 << (i & 7)))) {
                    b += ' ';
                    b += i;
                    k++;
                }
            Serial.printf("#MDMRXBRAK%s\n", b.c_str());
        }
    }

    // podsluch RSSI (tylko odbior, bez nadawania): GFSK na dowolnej czestotliwosci 70 cm, probka co ~1 ms, os czasu
    // co 100 ms (maks. w przedziale): '.' < -100, '-' < -90, 'o' < -70, '#' >= -70 dBm
    void rssiScan(uint32_t khz, int sec, float bw) {
        radio.standbyXOSC = false;
        const int16_t s = radio.beginFSK(khz / 1000.0f, 50.0f, 25.0f, bw, RF_DBM, PRE_FSK, RADIO_TCXO_VOLTAGE);
        if (s != RADIOLIB_ERR_NONE) {
            Serial.printf("#MDMRSSI blad radia %d\n", (int)s);
            stop();
            return;
        }
        radio.setDio2AsRfSwitch(true);
        radio.setRxBoostedGainMode(true);
        radio.startReceive();
        delay(5);
        String line;
        float mn = 0.0f, mx = -200.0f, sum = 0.0f, binMax = -200.0f;
        uint32_t n = 0, over90 = 0, over70 = 0;
        const uint32_t t0 = millis();
        uint32_t binT = t0;
        while (millis() - t0 < (uint32_t)sec * 1000UL) {
            loopCnt++;
            const float r = radio.getRSSI(false);
            n++;
            sum += r;
            if (r < mn) mn = r;
            if (r > mx) mx = r;
            if (r >= -90.0f) over90++;
            if (r >= -70.0f) over70++;
            if (r > binMax) binMax = r;
            if (millis() - binT >= 100) {
                line += binMax < -100.0f ? '.' : binMax < -90.0f ? '-' : binMax < -70.0f ? 'o' : '#';
                binMax = -200.0f;
                binT += 100;
            }
            delayMicroseconds(800);
        }
        stop();
        Serial.printf("#MDMRSSI czest=%.3f filtr=%.1f probek=%lu min=%.1f sr=%.1f max=%.1f nad-90=%.1f%% nad-70=%.1f%%\n",
                      khz / 1000.0f, bw, (unsigned long)n, mn, n ? sum / n : 0.0f, mx, n ? 100.0f * over90 / n : 0.0f,
                      n ? 100.0f * over70 / n : 0.0f);
        Serial.printf("#MDMRSSIOS %s\n", line.c_str());
    }

    void serialCommand(const String& l, const char* screen) {
        if (l == "#MDM") {
            for (int i = 1; i < 5; i++) Serial.printf("#MDM tryb=%d %s\n", i, MODES[i].name);
            Serial.printf("#MDM czest=%.3f MHz moc=%d dBm ekran=%s\n", RF_MHZ, (int)RF_DBM, screen);
            return;
        }
        if (strcmp(screen, "-") != 0) {             // radio zajete przez inny ekran (APRS 2m, MESH, Radio70 ...)
            Serial.printf("#MDM zajety ekran=%s\n", screen);
            return;
        }
        if (l.startsWith("#MDMRSSI ")) {            // #MDMRSSI kHz sekundy [filtr kHz] - tylko odbior
            unsigned long khz = 434100;
            int sec = 10;
            float bw = 117.3f;
            sscanf(l.c_str() + 9, "%lu %d %f", &khz, &sec, &bw);
            if (khz < 420000UL || khz > 450000UL || sec < 1 || sec > 50) {
                Serial.print("#MDMRSSI zle parametry (kHz 420000-450000, sekundy 1-50 [filtr])\n");
                return;
            }
            rssiScan((uint32_t)khz, sec, bw);
            return;
        }
        if (l.startsWith("#MDMF ")) {               // czestotliwosc testowa: 434300 albo 434450 kHz
            const long khz = l.substring(6).toInt();
            if (khz == 434300 || khz == 434450) RF_MHZ = khz / 1000.0f;
            Serial.printf("#MDMF czest=%.3f\n", RF_MHZ);
            return;
        }
        int m = 0, a = 0, b = 0, pre = 0, spi = 0, fast = 0, gap = 0, opt = 0, syn = 2, dbm = RF_DBM;
        if (l.startsWith("#MDMTX ")) {
            const int k = sscanf(l.c_str() + 7, "%d %d %d %d %d %d %d %d %d", &m, &a, &b, &pre, &spi, &fast, &gap, &syn, &dbm);
            if (k < 3 || m < 1 || m > 4 || a < 1 || a > MAXN || b < DATA0 + 2 || b > 255 || pre < 0 || pre > 4096 ||
                spi < 0 || spi > 16 || gap < 0 || gap > 100000 || syn < 2 || syn > 4 || dbm < -9 || dbm > 15) {
                Serial.print("#MDMTX zle parametry (tryb 1-4, ile 1-2000, bajtow 24-255 [preambula 0=domyslna] [SPI MHz] "
                             "[szybko 0/1] [przerwa us] [slowo 2-4 B] [moc -9..15 dBm])\n");
                return;
            }
            if (pre == 0) pre = MODES[m].lora ? PRE_LORA : PRE_FSK;
            tx((uint8_t)m, a, b, (uint16_t)pre, spi > 0 ? spi * 1000000UL : SPI_DEF, fast != 0, (uint32_t)gap, (uint8_t)syn,
               (int8_t)dbm);
        } else if (l.startsWith("#MDMRX ")) {
            const int k = sscanf(l.c_str() + 7, "%d %d %d %d %d", &m, &a, &spi, &opt, &syn);
            if (k < 2 || m < 1 || m > 4 || a < 1 || a > 120 || spi < 0 || spi > 16 || opt < 0 || opt > 63 || syn < 2 ||
                syn > 4) {
                Serial.print("#MDMRX zle parametry (tryb 1-4, sekundy 1-120 [SPI MHz] [opcje 0-63] [slowo 2-4 B])\n");
                return;
            }
            rx((uint8_t)m, a, spi > 0 ? spi * 1000000UL : SPI_DEF, (uint32_t)opt, (uint8_t)syn);
        }
    }

}

#endif
