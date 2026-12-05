/* WIDMO: analizator widma, miernik sygnalu ("szukanie lisa") i skaner kanalow na SX1262 (T-Deck Plus)
 * SP9TKN 2026 - wlasna implementacja (pomysl jak w vash909/Tacdeck, bez jego kodu: projekt bez licencji).
 *
 * Pomiar: SX1262 w trybie FSK (odbior ciagly), RSSI chwilowe (GetRssiInst) po przestrojeniu niskopoziomowym
 * (STDBY_XOSC -> SetRfFrequency -> SetRx), bez pelnej konfiguracji radia przy kazdym punkcie.
 * SONDA (14.11): dekoder radiosond RS41, M20, M10 i DFM (sonde_core.h) - pakiety SX1262 z zaczepem w ramce.
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 */

#include "fs_check.h"                     // 23.11: zapis pliku z kontrola rozmiaru (SPIFFS ucina koncowke)
#include "save_core.h"              // 22.11: rdzen zapisu w tle
#include "info_screen.h"           // 14.11: strona INFO (klawisz ?)
#include <Arduino.h>
#include "board_pinout.h"

#ifdef HAS_SPECTRUM

#include <RadioLib.h>
#include <logger.h>
#include <TimeLib.h>
#include <driver/i2s.h>
#include <Preferences.h>
#include "spectrum_utils.h"
#include "tft_canvas_utils.h"
#include "lora_utils.h"
#include "display.h"
#include "keyboard_utils.h"
#include "utils.h"                  // 15.11: czas UTC / PL (Konfiguracja > Czas)
#include "notification_utils.h"
#include "sonde_core.h"
#ifdef HAS_RADIO70
    #include "radio70_utils.h"      // 20.11: skaner -> Radio70 na wybranej transmisji (R)
#endif
#ifdef DEV_DIAG
uint16_t* displayFrameBuffer(int& w, int& h);      // display.cpp: bufor sprite (detektor duchow suwaka ISM)
#endif
void displayNop();                                 // display.cpp: puste polecenie ST7789 (po radiu na wspolnej szynie)
void displayDispOn();                              // 16.11: DISPON (obraz ISM)
void displayWake();                                // 16.11: SLPOUT + DISPON (klawisz w ISM, wyjscie)
#include <SPI.h>
#include <driver/gpio.h>
#include <esp_timer.h>
#include <soc/gpio_struct.h>
#include <vector>
#include "signalDecoder.h"         // 15.11: dekodery rtl_433 (lib/rtl433, OOK)
#include <ArduinoJson.h>
#include <SPIFFS.h>                // 15.11: lista ISM po wylaczeniu (/ism.bin)
#include <esp_system.h>
#ifdef HAS_MAP
    #include "map_utils.h"
#endif
#include <TinyGPS++.h>

#ifndef RADIO_TCXO_VOLTAGE
    #define RADIO_TCXO_VOLTAGE  1.8     // jak lora_utils.cpp (T-Deck Plus: 1,8 V)
#endif

extern SX1262           radio;
extern logging::Logger  logger;
extern bool             operationDone;
extern bool             transmitFlag;
extern int              menuDisplay;
extern uint32_t         menuTime;
extern bool             displayState;
extern uint32_t         displayTime;
extern uint32_t         refreshDisplayTime;
extern TinyGPSPlus      gps;

namespace SPECTRUM_Utils {

    enum Screen : uint8_t { SCR_SPEC, SCR_METER, SCR_SCAN, SCR_FREQ, SCR_SONDE, SCR_FOXMAP, SCR_SONDEMAP, SCR_ISM };

    const uint16_t  C_TOP = 0x0410, C_STATUS = 0x39E7, C_GRID = 0x2104, C_TRACE = 0x07E0, C_PEAK = 0xFA60,
                    C_MARK = 0xFFE0, C_TEXT = 0xFFFF, C_DIM = 0xBDF7, C_ACT = 0x07FF, C_SEL = 0x0249, C_LOCK = 0x0400,
                    C_BWL = 0x8C60;     // przygaszony zolty: kreski szerokosci pasma przy znaczniku

    bool        active   = false;
    bool        uiDirty  = false;
    Screen      screen   = SCR_SPEC;
    bool textEntry() { return screen == SCR_FREQ; }                                // 29.11: Kulka "tylko pisanie"
    Screen      freqBack = SCR_SPEC;
    String      statusMsg;
    String      statusShown;                // komunikat na dole: po 3 s wraca legenda klawiszy (11.11)
    bool                infoOn = false;         // 14.11: strona INFO (WIDMO: ?, inne: I)
    uint32_t    statusMs   = 0;
    uint32_t    lastDrawMs = 0;

    // ------------------------------------------------------------------ radio

    // szerokosci filtra SX1262 (FSK ma tylko stala liste: 4,8 ... 467 kHz); 11.11: + 19,5 i 29,3
    const uint8_t   BW_N        = 10;
    const float     BW_TAB[BW_N] = {4.8f, 5.8f, 7.3f, 9.7f, 11.7f, 19.5f, 23.4f, 29.3f, 46.9f, 93.8f};
    const uint16_t  BW_US[BW_N]  = {2500, 2000, 1500, 1100, 900, 550, 500, 450, 300, 200};  // ustalanie RSSI (waskie = wolniej)
    const uint8_t   BW_PMR = 4, BW_DPMR = 2;                            // 11,7 i 7,3 kHz
    uint8_t     bwIdx       = 6;                                        // 23,4 kHz
    float       bwRaw       = 0;        // >0: pasmo spoza tabeli (dPMR 7,3 kHz)
    uint16_t    settleUs    = 500;
    bool        radioOk     = false;
    uint32_t    tunedHz     = 0;

    uint32_t frfOf(uint32_t hz) {
        return (uint32_t)(((uint64_t)hz << 25) / 32000000ULL);
    }

    void tuneTo(uint32_t hz) {
        radio.standby(RADIOLIB_SX126X_STANDBY_XOSC);
        radio.setRfFrequency(frfOf(hz));
        radio.setRx(RADIOLIB_SX126X_RX_TIMEOUT_INF);
        tunedHz = hz;
    }

    float rssiNow() {
        return radio.getRSSI(false);
    }

    float measure(uint32_t hz) {
        tuneTo(hz);
        delayMicroseconds(settleUs);
        return rssiNow();
    }

    void calibrate(uint32_t lo, uint32_t hi) {      // kalibracja lustra raz na zakres (nie przy kazdym punkcie)
        if (hi < lo + 4000000UL) {
            uint32_t c = lo / 2 + hi / 2;
            lo = c - 2000000UL;
            hi = c + 2000000UL;
        }
        radio.standby();
        radio.calibrateImageRejection(lo / 1000000.0f, hi / 1000000.0f);
    }

    void applyBw(float khz, uint16_t us) {
        radio.standby();
        radio.setRxBandwidth(khz);
        settleUs = us;
        if (tunedHz) tuneTo(tunedHz);
    }

    void setBw(uint8_t idx) {
        bwIdx = idx % BW_N;
        bwRaw = 0;
        applyBw(BW_TAB[bwIdx], BW_US[bwIdx]);
    }

    String bwName() {
        float b = bwRaw > 0 ? bwRaw : BW_TAB[bwIdx];
        return String(b, 1) + "k";
    }

    bool radioInit(uint32_t hz) {
        int16_t st = radio.beginFSK(hz / 1000000.0f, 4.8f, 5.0f, BW_TAB[bwIdx], 0, 16, RADIO_TCXO_VOLTAGE);
        if (st != RADIOLIB_ERR_NONE) {
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_ERROR, "WIDMO", "beginFSK blad %d", (int)st);
            radioOk = false;
            return false;
        }
        radio.setDio2AsRfSwitch(true);
        radio.setRxBoostedGainMode(true);
        radio.setCRC(0);
        radio.setWhitening(false);
        radio.setDataShaping(RADIOLIB_SHAPING_NONE);
        settleUs = BW_US[bwIdx];
        radioOk  = true;
        tuneTo(hz);
        return true;
    }

    // ------------------------------------------------------------------ ton (szukanie lisa): wlasne zadanie I2S

    volatile float  toneHz   = 0;
    volatile bool   toneRun  = false;
    volatile bool   toneDone = true;
    bool            toneOn   = true;
    uint8_t         toneMode = 0;           // 0 BIP (szybkosc pikania = sila), 1 TON (wysokosc skokami co 3 dB)
    uint32_t        beepAt   = 0;           // BIP: start ostatniego piknieca
    int             toneStep = 0;           // TON: biezacy polton
    uint32_t        toneStepMs = 0;

    void toneTask(void*) {
        i2s_config_t c = {};
        c.mode                  = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX);
        c.sample_rate           = 16000;
        c.bits_per_sample       = I2S_BITS_PER_SAMPLE_16BIT;
        c.channel_format        = I2S_CHANNEL_FMT_RIGHT_LEFT;
        c.communication_format  = I2S_COMM_FORMAT_STAND_I2S;
        c.dma_buf_count         = 4;
        c.dma_buf_len           = 256;
        c.tx_desc_auto_clear    = true;
        if (i2s_driver_install(SPK_I2S_PORT, &c, 0, nullptr) != ESP_OK) {
            toneDone = true;
            vTaskDelete(nullptr);
            return;
        }
        i2s_pin_config_t p = {};
        p.mck_io_num    = I2S_PIN_NO_CHANGE;
        p.bck_io_num    = DAC_I2S_BCK;
        p.ws_io_num     = DAC_I2S_WS;
        p.data_out_num  = DAC_I2S_DOUT;
        p.data_in_num   = I2S_PIN_NO_CHANGE;
        i2s_set_pin(SPK_I2S_PORT, &p);
        static int16_t buf[2 * 256];
        float ph = 0.0f, amp = 0.0f, f = 0.0f;
        size_t w = 0;
        while (toneRun) {
            float want = toneHz;
            float target = want > 0.0f ? 7000.0f : 0.0f;
            if (want > 0.0f) f = want;              // przy wyciszaniu zostaje ostatnia wysokosc
            const float dph = 6.2831853f * f / 16000.0f;
            for (int i = 0; i < 256; i++) {
                amp += (target - amp) * 0.01f;      // ~6 ms: bez trzaskow przy wl./wyl.
                ph += dph;
                if (ph > 6.2831853f) ph -= 6.2831853f;
                int16_t s = (int16_t)(amp * sinf(ph));
                buf[2 * i]     = s;
                buf[2 * i + 1] = s;
            }
            i2s_write(SPK_I2S_PORT, buf, sizeof(buf), &w, portMAX_DELAY);
        }
        memset(buf, 0, sizeof(buf));
        i2s_write(SPK_I2S_PORT, buf, sizeof(buf), &w, portMAX_DELAY);
        vTaskDelay(pdMS_TO_TICKS(40));
        i2s_driver_uninstall(SPK_I2S_PORT);
        toneDone = true;
        vTaskDelete(nullptr);
    }

    void toneStart() {
        if (!toneDone) return;
        NOTIFICATION_Utils::speakerWaitFree(600);  // sygnal trackera dogrywa sie przed tonem miernika
        toneHz   = 0;
        toneRun  = true;
        toneDone = false;
        if (xTaskCreatePinnedToCore(toneTask, "ton", 4096, nullptr, 2, nullptr, 0) != pdPASS) {
            toneRun  = false;
            toneDone = true;
        }
    }

    void toneStop() {
        toneRun = false;
        uint32_t t0 = millis();
        while (!toneDone && millis() - t0 < 400) delay(5);
    }

    // ------------------------------------------------------------------ rysowanie: wspolne

    Adafruit_GFX& g() { return TFTCANVAS_Utils::gfx(); }

    void txt(int x, int y, const String& s, uint16_t col, uint8_t font) {     // 0 male (y = gora), 1-3 (y = linia bazowa)
        switch (font) {
            case 0:  TFTCANVAS_Utils::fontSmall(); break;
            case 1:  TFTCANVAS_Utils::fontNormal(); break;
            case 2:  TFTCANVAS_Utils::fontBig(); break;
            default: TFTCANVAS_Utils::fontHuge(); break;
        }
        g().setTextColor(col);
        g().setCursor(x, y);
        g().print(s);
    }

    String fmtMHz(uint32_t hz, int dec) {
        char b[24];
        unsigned long mhz = hz / 1000000UL, rest = hz % 1000000UL;
        if (dec <= 3)      snprintf(b, sizeof(b), "%lu.%03lu", mhz, rest / 1000UL);
        else if (dec == 4) snprintf(b, sizeof(b), "%lu.%04lu", mhz, rest / 100UL);
        else               snprintf(b, sizeof(b), "%lu.%06lu", mhz, rest);
        return String(b);
    }

    String dbm(float v) {
        if (v < -200.0f) return "---";
        return String((int)lroundf(v));
    }

    void drawTop(const String& t, bool clock = true, bool rows = false) {
        g().fillRect(0, 0, 320, 22, C_TOP);
        txt(3, 16, t, C_TEXT, 1);
        if (!clock) return;
        if (rows) {                             // 16.11 (uzytkownik): dekoder ISM jak mapa - godzina z PL/UTC, pod nia data
            const String tm = Utils::clockTimeStr(), dt = Utils::createDateString(Utils::toLocal(now()));
            txt(317 - 6 * (int)tm.length(), 2, tm, C_TEXT, 0);
            txt(317 - 6 * (int)dt.length(), 12, dt, C_TEXT, 0);
            return;
        }
        char b[8];
        const time_t lt = Utils::toLocal(now());   // 15.11: UTC / PL wg Konfiguracja > Czas
        if (timeStatus() == timeNotSet || year() < 2026) strcpy(b, "--:--");     // 15.11: bez czasu z GPS
        else snprintf(b, sizeof(b), "%02d:%02d", hour(lt), minute(lt));
        txt(320 - 5 * 11 - 3, 16, b, C_TEXT, 1);
    }

    void drawBottom2(const String& a, const String& b) {
        g().fillRect(0, 216, 320, 24, C_STATUS);
        txt(2, 218, (statusMsg.length() ? statusMsg : a).substring(0, 53), C_TEXT, 0);
        txt(2, 229, b.substring(0, 53), C_TEXT, 0);
    }

    // ------------------------------------------------------------------ analizator widma (i przemiatanie skanera)

    struct Range {
        const char* name;
        uint32_t    lo, hi;
    };
    const Range     RANGES[3] = {
        {"70 cm", 430000000UL, 440000000UL},
        {"446",   446000000UL, 446200000UL},
        {"Sondy", 400000000UL, 406500000UL},
    };
    const uint32_t  STEPS[14] = {500, 1000, 2000, 2500, 5000, 6250, 10000, 12500, 25000, 50000, 100000,
                                 250000, 500000, 1000000};      // 14.11: do 1 MHz (caly zakres 150-960 MHz)
    const uint16_t  MAXP = 1024;
    int16_t     spCur[MAXP];            // dBm x 2; -32768 = brak pomiaru
    int16_t     spPk[MAXP];
    uint32_t    spF0     = 430000000UL;
    uint32_t    spStep   = 12500;
    uint16_t    spN      = 801;
    uint16_t    spPos    = 0;
    int         spMark   = 400;
    bool        spHold   = true;
    uint32_t    spSweeps = 0;
    uint8_t     rangeIdx = 0;               // 0-2 RANGES, 3 = wlasny (O: wpisany od-do)
    uint32_t    customLo = 0, customHi = 0; // wlasny zakres widma, 0 = nie ustawiony
    String      spName   = "70 cm";

    const int   WF_ROWS = 84;
    uint8_t*    wf      = nullptr;
    int         wfHead  = 0, wfCount = 0;
    bool        wfOn    = true;

    uint32_t spFreq(int i) { return spF0 + (uint32_t)i * spStep; }
    uint32_t spHi() { return spFreq(spN - 1); }

    void spSetRange(uint32_t lo, uint32_t hi, const String& name) {
        wfCount = 0;                                // nowy zakres = nowy wodospad
        if (lo < 150000000UL) lo = 150000000UL;
        if (hi > 960000000UL) hi = 960000000UL;
        if (hi < lo + 20000UL) hi = lo + 20000UL;
        uint32_t span = hi - lo;
        uint32_t st = STEPS[13];
        for (uint32_t s : STEPS) {
            if (span / s + 1 <= 801) {
                st = s;
                break;
            }
        }
        spF0   = lo;
        spStep = st;
        uint32_t n = span / st + 1;
        spN    = (uint16_t)(n > MAXP ? MAXP : n);
        for (int i = 0; i < MAXP; i++) {
            spCur[i] = -32768;
            spPk[i]  = -32768;
        }
        spPos    = 0;
        spSweeps = 0;
        spName   = name;
        if (spMark >= spN || spMark < 0) spMark = spN / 2;
        calibrate(lo, hi);
        tuneTo(lo);
    }

    void spZoom(bool in) {
        uint32_t span = spHi() - spF0;
        uint32_t c = spFreq(spMark);
        uint32_t ns = in ? span / 2 : span * 2;
        if (ns < 50000UL) ns = 50000UL;
        if (ns > 810000000UL) ns = 810000000UL;         // 14.11: do calego zakresu ukladu 150-960 MHz
        uint32_t lo = c > ns / 2 ? c - ns / 2 : 0;
        if (lo < 150000000UL) lo = 150000000UL;
        if (lo + ns > 960000000UL) lo = 960000000UL - ns;
        spSetRange(lo, lo + ns, "zoom");
        spMark = (int)((c - spF0 + spStep / 2) / spStep);
        if (spMark >= spN) spMark = spN - 1;
    }

    uint8_t rangeCount() {
        return customLo ? 4 : 3;
    }

    void spApplyRange() {                       // zakres biezacy: gotowy albo wlasny
        if (rangeIdx == 3 && customLo) {
            spSetRange(customLo, customHi, "wlasny");
            return;
        }
        if (rangeIdx > 2) rangeIdx = 0;
        spSetRange(RANGES[rangeIdx].lo, RANGES[rangeIdx].hi, RANGES[rangeIdx].name);
    }

    // wykrycia w przemiataniu skanera (70 cm / sondy)
    struct Det {
        uint32_t    hz;
        int16_t     lvl2;
        uint32_t    seen;
    };
    Det         det[12];
    uint8_t     detN   = 0;
    int         detSel = 0;
    bool        detOn  = false;          // przemiatanie w skanerze: zbieraj wykrycia
    int8_t      scSql  = -105;

    void addDetection(uint32_t hz, float r) {
        uint32_t now = millis();
        uint32_t tol = spStep * 2 > 25000UL ? spStep * 2 : 25000UL;
        for (uint8_t k = 0; k < detN; k++) {
            uint32_t d = det[k].hz > hz ? det[k].hz - hz : hz - det[k].hz;
            if (d <= tol) {
                int16_t v = (int16_t)lroundf(r * 2.0f);
                if (v > det[k].lvl2 || now - det[k].seen > 1500) {
                    det[k].hz   = hz;
                    det[k].lvl2 = v;
                }
                det[k].seen = now;
                return;
            }
        }
        uint8_t slot = detN;
        if (detN < 12) {
            detN++;
        } else {
            slot = 0;
            for (uint8_t k = 1; k < 12; k++) if (det[k].seen < det[slot].seen) slot = k;
        }
        det[slot].hz   = hz;
        det[slot].lvl2 = (int16_t)lroundf(r * 2.0f);
        det[slot].seen = now;
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "WIDMO", "aktywnosc %s MHz %d dBm", fmtMHz(hz, 4).c_str(), (int)r);
    }

    // Wodospad (11.11): historia przemiatan pod widmem. Bufor tylko na czas WIDMO (enter/exit), poziom w dBm+160
    // na kolumne ekranu - kolory liczone przy rysowaniu z biezacej podlogi/wysokosci skali.

    void wfPushRow() {
        if (!wf) return;
        wfHead = (wfHead + WF_ROWS - 1) % WF_ROWS;  // najnowszy na gorze
        uint8_t* row = wf + wfHead * 320;
        for (int x = 0; x < 320; x++) {
            int i0 = (int)((long)x * spN / 320), i1 = (int)((long)(x + 1) * spN / 320);
            if (i1 <= i0) i1 = i0 + 1;
            int16_t c = -32768;
            for (int i = i0; i < i1 && i < spN; i++) if (spCur[i] > c) c = spCur[i];
            int v = c > -32768 ? (int)lroundf(c / 2.0f) + 160 : 0;
            row[x] = (uint8_t)(v < 0 ? 0 : (v > 255 ? 255 : v));
        }
        if (wfCount < WF_ROWS) wfCount++;
    }

    void spSweep(uint32_t budgetUs) {
        uint32_t t0 = micros();
        while (micros() - t0 < budgetUs) {
            float r = measure(spFreq(spPos));
            int16_t v = (int16_t)lroundf(r * 2.0f);
            spCur[spPos] = v;
            if (v > spPk[spPos]) spPk[spPos] = v;
            if (detOn && r > scSql) addDetection(spFreq(spPos), r);
            if (++spPos >= spN) {
                spPos = 0;
                spSweeps++;
                if (screen == SCR_SPEC) wfPushRow();
            }
        }
    }

    const int   PY0 = 38, PY1 = 204;
    int         dbBot   = -130;              // podloga skali: U w gore, I w dol (co 5 dB)
    int         dbRange = 90;                // wysokosc skali w dB: J mniej, K wiecej (gora = podloga + wysokosc)

    int dbTop() { return dbBot + dbRange; }

    int yOf(float v, int y0, int y1) {
        if (v > dbTop()) v = dbTop();
        if (v < dbBot) v = dbBot;
        return y1 - (int)((v - dbBot) * (y1 - y0) / (float)dbRange);
    }

    void drawTrace(int y0, int y1, bool marker) {
        const int lab = dbRange <= 40 ? 10 : 20;        // przy malej wysokosci podpis co 10 dB
        for (int d = (dbBot % 10) ? dbBot + 5 : dbBot; d <= dbTop(); d += 10) {
            int y = yOf(d, y0, y1);
            g().drawFastHLine(0, y, 320, C_GRID);
            if ((d % lab) == 0 && y - 8 > y0) txt(1, y - 8, String(d), C_GRID + 0x4208, 0);
        }
        for (int k = 1; k < 4; k++) g().drawFastVLine(k * 80, y0, y1 - y0, C_GRID);
        for (int x = 0; x < 320; x++) {
            int i0 = (int)((long)x * spN / 320), i1 = (int)((long)(x + 1) * spN / 320);
            if (i1 <= i0) i1 = i0 + 1;
            int16_t c = -32768, p = -32768;
            for (int i = i0; i < i1 && i < spN; i++) {
                if (spCur[i] > c) c = spCur[i];
                if (spPk[i] > p) p = spPk[i];
            }
            if (c > -32768) {
                int y = yOf(c / 2.0f, y0, y1);
                g().drawFastVLine(x, y, y1 - y + 1, C_TRACE);
            }
            if (spHold && p > -32768) {
                int y = yOf(p / 2.0f, y0, y1);
                g().drawFastVLine(x, y, 2, C_PEAK);
            }
        }
        int sx = (int)((long)spPos * 320 / spN);
        g().drawFastHLine(sx, y1 + 1, 6, C_DIM);         // gdzie teraz przemiata
        if (marker) {
            int mx = (int)((long)spMark * 320 / spN);
            g().drawFastVLine(mx, y0, y1 - y0, C_MARK);
            // szerokosc pasma odbiornika wokol znacznika: lekkie kropkowane kreski na +-BW/2 (widac po przyblizeniu)
            float span = (float)(spHi() - spF0);
            float bw = bwRaw > 0 ? bwRaw : BW_TAB[bwIdx];
            float half = span > 0 ? bw * 500.0f * 320.0f / span : 0.0f;
            if (half >= 2.0f) {
                int xl = mx - (int)lroundf(half), xr = mx + (int)lroundf(half);
                for (int y = y0; y < y1; y += 3) {
                    if (xl >= 0) g().drawPixel(xl, y, C_BWL);
                    if (xr < 320) g().drawPixel(xr, y, C_BWL);
                }
            }
        }
    }

    uint16_t wfColor(int dbmv) {                    // ciemny granat -> niebieski -> cyjan -> zielony -> zolty -> czerwony
        float t = (float)(dbmv - dbBot) / (float)dbRange;
        if (t <= 0.0f) return 0x0000;
        if (t > 1.0f) t = 1.0f;
        float r, gg, b;
        if (t < 0.25f)      { r = 0; gg = 0; b = t / 0.25f; }
        else if (t < 0.5f)  { r = 0; gg = (t - 0.25f) / 0.25f; b = 1.0f; }
        else if (t < 0.7f)  { r = 0; gg = 1.0f; b = 1.0f - (t - 0.5f) / 0.2f; }
        else if (t < 0.85f) { r = (t - 0.7f) / 0.15f; gg = 1.0f; b = 0; }
        else                { r = 1.0f; gg = 1.0f - (t - 0.85f) / 0.15f; b = 0; }
        return (uint16_t)(((int)(r * 31) << 11) | ((int)(gg * 63) << 5) | (int)(b * 31));
    }

    String spanStr() {
        uint32_t sp = spHi() - spF0;
        if (sp >= 1000000UL) {
            float m = sp / 1000000.0f;
            return (fabsf(m - roundf(m)) < 0.05f ? String((int)roundf(m)) : String(m, 1)) + " MHz";
        }
        return String((int)lroundf(sp / 1000.0f)) + " kHz";
    }

    void drawSpectrum() {
        TFTCANVAS_Utils::clear();
        drawTop("WIDMO " + spName + " " + spanStr() + " BW " + bwName(), false);
        float mv = spCur[spMark] > -32768 ? spCur[spMark] / 2.0f : -999.0f;
        float mp = spPk[spMark] > -32768 ? spPk[spMark] / 2.0f : -999.0f;
        txt(2, 25, "Znacznik " + fmtMHz(spFreq(spMark), 4) + " MHz  " + dbm(mv) + " dBm" +
                   (spHold ? "  szczyt " + dbm(mp) : String("")), C_MARK, 0);
        const bool wfShow = wfOn && wf;
        const int  ty1 = wfShow ? 116 : PY1;
        drawTrace(PY0, ty1, true);
        if (wfShow) {                               // wodospad 120..203: najnowsze przemiatanie na gorze
            g().drawFastHLine(0, 118, 320, C_GRID);
            for (int r = 0; r < wfCount && r < WF_ROWS; r++) {
                const uint8_t* row = wf + ((wfHead + r) % WF_ROWS) * 320;
                int y = 120 + r;
                if (y > 203) break;
                int x0 = 0;
                uint16_t c0 = wfColor((int)row[0] - 160);
                for (int x = 1; x <= 320; x++) {    // odcinki tego samego koloru jedna linia
                    uint16_t c = x < 320 ? wfColor((int)row[x] - 160) : (uint16_t)(c0 ^ 1);
                    if (c != c0) {
                        if (c0) g().drawFastHLine(x0, y, x - x0, c0);
                        x0 = x;
                        c0 = c;
                    }
                }
            }
            int mx = (int)((long)spMark * 320 / spN);
            for (int y = 120; y < 204; y += 4) g().drawPixel(mx, y, C_MARK);
        }
        txt(0, 207, fmtMHz(spF0, 3), C_DIM, 0);
        String mid = fmtMHz(spF0 / 2 + spHi() / 2, 3);
        txt(160 - mid.length() * 3, 207, mid, C_DIM, 0);
        String hi = fmtMHz(spHi(), 3);
        txt(320 - hi.length() * 6, 207, hi, C_DIM, 0);
        drawBottom2("W/S znacz P max Z-/X+ zoom Y/U/J/K skala V wod H szcz",
                    "M miern R sonda N zakres O od-do B pasmo C skan F MHz");
    }

    // ------------------------------------------------------------------ miernik sygnalu / szukanie lisa

    uint32_t    foxes[3]   = {0, 0, 0};     // lisy: pamieci uzytkownika (Y zapisuje biezaca czestotliwosc, L przelacza)
    const int32_t   OFFSETS[4] = {0, 25000, 50000, 100000};     // odstrojenie: z bliska sygnal nie zatyka miernika
    const uint32_t  MSTEPS[4]  = {1000, 5000, 12500, 25000};
    uint32_t    mFreq    = 433500000UL;            // domyslnie (bez zapisanych ustawien): 433,500
    uint8_t     offIdx   = 0;
    uint8_t     mStepIdx = 1;
    uint8_t     foxIdx   = 0;
    bool        settingsDirtyFox = false;
    int8_t      mSql     = -120;            // blokada = tlo + margines (automatycznie)
    float       mFloor   = 0.0f;            // szum: srednia ~1 s z odczytow bez sygnalu (0 = jeszcze nie zmierzony)
    int8_t      mMargin  = 8;               // E/R: o ile nad szumem gra ton
    float       mToneLvl = -140.0f;         // wygladzony poziom do wysokosci tonu
    uint8_t     mAbove   = 0;               // odczyty z rzedu ponad blokada
    bool        mToneGate = false;
    float       mLvl     = -140.0f, mPeak = -140.0f, mRaw = -140.0f, mHistMax = -140.0f;
    bool        mRelOn   = false;           // Z: tryb wzgledny (0 dB = poziom w chwili wcisniecia)
    float       mRef     = -140.0f;
    int16_t     mHist[300];
    uint16_t    mHistN   = 0, mHistPos = 0;
    uint32_t    mReadMs  = 0, mHistMs = 0;

    // ATT (11.11): tlumik programowy - odstrojenie od czestotliwosci lisa o krotnosc pasma odbiornika; zbocze
    // filtra tlumi tym mocniej, im dalej (SX1262 nie ma tlumika). Rzeczywiste tlumienie mierzone co 1,5 s na
    // srodku, gdy lis nadaje i srodek nie jest przesterowany.
    const uint8_t   ATT_N = 15;
    const float     ATT_K[ATT_N] = {0, 0.6f, 0.8f, 1.0f, 1.2f, 1.5f, 2.0f, 2.5f, 3.0f, 4.0f, 5.0f, 7.0f, 10.0f, 15.0f, 20.0f};
    uint8_t     attIdx   = 0;
    float       attEst   = 0.0f;            // zmierzone tlumienie [dB], 0 = jeszcze nie zmierzone
    uint32_t    attCalMs = 0;
    float       mSig     = -140.0f;         // poziom sygnalu usredniony z odczytow ponad blokada
    uint32_t    mSigMs   = 0;               // ostatni odczyt ponad blokada
    float       mShow    = -140.0f;         // wyswietlany poziom (sygnal trzymany 2 s po paczce albo szum)

    int32_t attOffsetHz() {
        float bw = bwRaw > 0 ? bwRaw : BW_TAB[bwIdx];
        return (int32_t)lroundf(ATT_K[attIdx] * bw * 1000.0f);
    }

    uint32_t    foxStartMs = 0;                 // 15.11: przestrojenie miernika - 3 s bez kratek (szum, blokada)

    void meterTune() {
        tuneTo(mFreq + attOffsetHz());
        foxStartMs = millis();
    }

    void meterEnter(uint32_t hz) {
        if (hz < 150000000UL || hz > 960000000UL) return;
        screen = SCR_METER;
        detOn  = false;
        mFreq  = hz;
        if (bwRaw > 0) setBw(bwIdx);
        calibrate(hz - 2000000UL, hz + 2000000UL);
        meterTune();
        mLvl = mPeak = mRaw = mHistMax = -140.0f;
        mHistN = mHistPos = 0;
        attIdx = 0;
        attEst = 0.0f;
        mSig = mShow = -140.0f;
        mSigMs = 0;
        mFloor = 0.0f;
        mToneLvl = -140.0f;
        mAbove = 0;
        mToneGate = false;
        if (toneOn) toneStart();
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "WIDMO", "miernik %s MHz, BW %s", fmtMHz(hz, 4).c_str(), bwName().c_str());
    }

    void meterStep() {
        uint32_t now = millis();
        if (now - mReadMs < 10) return;
        mReadMs = now;
        float r = rssiNow();
        mRaw = r;
        if (now - mHistMs >= 50) {
            mHistMs = now;
            mHist[mHistPos] = (int16_t)lroundf(mHistMax);
            mHistPos = (mHistPos + 1) % 300;
            if (mHistN < 300) mHistN++;
            mHistMax = -140.0f;
        }
        // Szum: srednia (~1 s) z odczytow nie wyzszych niz szum + 6 dB - szpilki szumu i sygnal jej nie podnosza
        // (11.11: wczesniej minimum odczytow -> blokada w srodku szumu -> przypadkowe "dziwne tony").
        if (mFloor == 0.0f) mFloor = r;
        else if (r < mFloor + 6.0f) mFloor += (r - mFloor) * 0.01f;
        else mFloor += 0.002f;                      // dlugi nosny: szum rosnie bardzo powoli
        mSql = (int8_t)lroundf(mFloor + mMargin);
        // Wygladzenie (11.11: "dynamiczne, ale nie skaczace", bez trzymania): srednia wykladnicza wszystkich
        // odczytow - w gore ~0,1 s, w dol ~0,3 s.
        if (mShow < -139.0f) mShow = r;
        else mShow += (r - mShow) * (r > mShow ? 0.1f : 0.035f);
        if (r > mSql) {
            mSig   = mShow;
            mSigMs = now;
        }
        mLvl  = mShow;
        mPeak = (mShow > mPeak) ? mShow : mPeak - 0.05f;   // szczyt ~5 dB/s w dol
        if (mShow > mHistMax) mHistMax = mShow;
        if (attIdx > 0 && now - attCalMs >= 1500 && r > mSql) {     // pomiar tlumienia ATT (tylko gdy lis nadaje)
            attCalMs = now;
            tuneTo(mFreq);
            delayMicroseconds(settleUs + 200);
            float c = rssiNow();
            delayMicroseconds(150);
            float c2 = rssiNow();
            if (c2 > c) c = c2;
            meterTune();
            delayMicroseconds(settleUs);
            if (c < -25.0f && c > r + 3.0f) {               // srodek nieprzesterowany i silniejszy niz przez ATT
                float est = c - r;
                attEst = attEst > 0.0f ? attEst * 0.7f + est * 0.3f : est;
            }
        }
        mToneLvl += (r - mToneLvl) * (r > mToneLvl ? 0.5f : 0.15f);    // wygladzenie: ton nie skacze co 10 ms
        if (r > mSql) {
            if (mAbove < 255) mAbove++;
        } else {
            mAbove = 0;
        }
        if (!mToneGate && mAbove >= 3) mToneGate = true;               // start: 30 ms ponad blokada
        if (mToneGate && mToneLvl < mSql - 3) mToneGate = false;       // koniec: 3 dB ponizej (histereza)
        // Dzwiek (11.11, "jak R2D2"): bez ciaglej zmiany wysokosci za kazdym odczytem.
        float over = mShow - mSql;                  // dB ponad blokada (wygladzony poziom)
        if (!toneOn || !mToneGate) {
            toneHz = 0;
        } else if (toneMode == 0) {                 // BIP: stale 1 kHz, 40 ms; odstep 800 ms na progu -> 70 ms przy +40 dB
            float iv = 800.0f - over * 18.0f;
            if (iv < 70.0f) iv = 70.0f;
            if (now - beepAt >= (uint32_t)iv) beepAt = now;
            toneHz = (now - beepAt < 40) ? 1000.0f : 0.0f;
        } else {                                    // TON: poltony co 3 dB z histereza, zmiana najwyzej co 100 ms
            float st = over / 3.0f;
            if ((st > toneStep + 0.7f || st < toneStep - 0.7f) && now - toneStepMs >= 100) {
                toneStep = (int)lroundf(st);
                if (toneStep < 0) toneStep = 0;
                if (toneStep > 30) toneStep = 30;
                toneStepMs = now;
            }
            toneHz = 400.0f * powf(2.0f, toneStep / 12.0f);
        }
    }

    uint16_t lvlColor(float v) {
        if (v > -70.0f) return 0xF800;
        if (v > -90.0f) return 0xFFE0;
        if (v > -110.0f) return 0x07E0;
        return 0x041F;
    }

    String sUnits(float v) {                    // skala S na UKF (IARU R1 Tech. Rec. R.1): S9 = -93 dBm, 6 dB na stopien
        if (v < -200.0f) return "";
        if (v >= -93.0f) {
            int over = (int)lroundf(v + 93.0f);
            return over > 0 ? "S9+" + String(over) : String("S9");
        }
        int sv = 9 - (int)ceilf((-93.0f - v) / 6.0f);
        return "S" + String(sv < 0 ? 0 : sv);
    }

    void drawMeter() {
        TFTCANVAS_Utils::clear();
        drawTop("MIERNIK / LIS  BW " + bwName());
        txt(6, 52, fmtMHz(mFreq, 4) + " MHz", C_TEXT, 2);
        if (attIdx) {
            int32_t off = attOffsetHz();
            txt(180, 60, "ATT " + String(attIdx) + " (+" + String(off / 1000.0f, off < 10000 ? 1 : 0) + "k) " +
                         (attEst > 0.0f ? "~" + String((int)lroundf(attEst)) + "dB" : String("~?dB")), C_ACT, 0);
        } else {
            txt(180, 60, "ATT wyl", C_DIM, 0);
        }
        txt(232, 30, "krok " + String(MSTEPS[mStepIdx] / 1000.0f, MSTEPS[mStepIdx] % 1000 ? 1 : 0) + "k", C_DIM, 0);
        if (mRelOn) {                               // tryb wzgledny: + / - dB od zapamietanego poziomu (namiar anteny)
            float d = mLvl - mRef;
            txt(6, 98, String(d >= 0 ? "+" : "") + String(d, 1), d >= 0 ? 0x07E0 : 0xF800, 3);
            txt(150, 98, "dB", C_TEXT, 1);
            txt(6, 58, "wzgl. 0 = " + dbm(mRef) + " dBm, teraz " + dbm(mLvl) + " dBm  " + sUnits(mLvl), C_DIM, 0);
        } else {
            txt(6, 98, dbm(mLvl), lvlColor(mLvl), 3);
            txt(122, 98, "dBm", C_TEXT, 1);
            txt(122, 74, sUnits(mLvl), C_MARK, 1);
        }
        #ifdef HAS_MAP                          // 15.11: kratki lisa zbierane w tle (M = mapa)
            txt(180, 48, gps.location.isValid() ? "kratki lisa: " + String(MAP_Utils::foxCells()) : String("kratki: brak GPS"),
                C_DIM, 0);
        #endif
        txt(180, 72, "szczyt " + dbm(mPeak), C_DIM, 0);
        txt(180, 84, "SQL " + String(mSql) + " (szum+" + String(mMargin) + ")", C_DIM, 0);
        txt(180, 96, String(!toneOn ? "dzwiek wyl" : (toneMode == 0 ? "dzwiek BIP" : "dzwiek TON")) +
                     (toneOn && mToneGate ? " *" : ""), toneOn ? C_ACT : C_DIM, 0);
        const int x0 = 10, x1 = 310, by = 108, bh = 24;
        g().drawRect(x0, by, x1 - x0, bh, C_DIM);
        float lv = mLvl < -130.0f ? -130.0f : (mLvl > -30.0f ? -30.0f : mLvl);
        int w = (int)((lv + 130.0f) * (x1 - x0 - 2) / 100.0f);
        if (w > 0) g().fillRect(x0 + 1, by + 1, w, bh - 2, lvlColor(mLvl));
        float pk = mPeak < -130.0f ? -130.0f : (mPeak > -30.0f ? -30.0f : mPeak);
        int px = x0 + (int)((pk + 130.0f) * (x1 - x0) / 100.0f);
        g().drawFastVLine(px, by - 3, bh + 6, C_PEAK);
        int sq = mSql < -130 ? -130 : (mSql > -30 ? -30 : mSql);
        int sx = x0 + (int)((sq + 130) * (x1 - x0) / 100);
        g().fillTriangle(sx - 4, by + bh + 7, sx + 4, by + bh + 7, sx, by + bh + 1, C_MARK);
        for (int d = -130; d <= -30; d += 20) {
            int x = x0 + (d + 130) * (x1 - x0) / 100;
            txt(x - 9, by + bh + 9, String(d), C_DIM, 0);
        }
        const int hy0 = 152, hy1 = 206;                  // historia 15 s
        g().drawRect(9, hy0 - 1, 302, hy1 - hy0 + 2, C_GRID);
        for (uint16_t i = 0; i < mHistN; i++) {
            int v = mHist[(mHistPos + 300 - mHistN + i) % 300];
            if (v < -130) continue;
            if (v > -30) v = -30;
            int y = hy1 - (v + 130) * (hy1 - hy0) / 100;
            g().drawFastVLine(10 + (300 - mHistN) + i, y, hy1 - y, lvlColor((float)v));
        }
        txt(10, 207, "15 s", C_DIM, 0);
        txt(44, 207, toneMode == 0 ? "BIP: szybciej = silniejszy sygnal" : "TON: wyzej = silniejszy sygnal", C_DIM, 0);
        #ifdef HAS_MAP
            drawBottom2("^/v strojenie A/D SQL J/K ATT T dzwiek L/Y lis",
                        "G krok B pasmo F czest ENT szczyt Z 0dB M mapa Q wroc");
        #else
            drawBottom2("^/v strojenie A/D SQL J/K ATT T dzwiek L/Y lis",
                        "G krok B pasmo F czest ENTER szczyt Z 0dB Q wroc");
        #endif
    }

    // ------------------------------------------------------------------ skaner kanalow

    enum { L_PMR, L_DPMR, L_70, L_SONDY, L_COUNT };
    const char* LIST_NAMES[L_COUNT] = {"PMR446", "dPMR446", "70 cm", "Sondy"};
    uint8_t     scList  = L_PMR;
    int16_t     chLvl[32];
    uint32_t    chSeen[32];
    uint32_t    chSkip  = 0;
    uint8_t     chN     = 16;
    int         chIdx   = 0;
    int         chLock  = -1;
    int         chSel   = 0;
    bool        scPause = false;
    uint32_t    chHang  = 0, chReadMs = 0;

    uint32_t chFreq(int i) {
        return scList == L_PMR ? 446006250UL + (uint32_t)i * 12500UL : 446003125UL + (uint32_t)i * 6250UL;
    }

    void scanEnter(uint8_t list) {
        toneStop();
        toneHz = 0;
        screen = SCR_SCAN;
        scList = list;
        statusMsg = "";
        if (list <= L_DPMR) {
            detOn = false;
            chN = list == L_PMR ? 16 : 32;
            for (int i = 0; i < 32; i++) {
                chLvl[i]  = -32768;
                chSeen[i] = 0;
            }
            chSkip = 0;
            chLock = -1;
            chIdx  = 0;
            chSel  = 0;
            scPause = false;
            setBw(list == L_PMR ? BW_PMR : BW_DPMR);    // kanal 12,5 / 6,25 kHz (B zmienia dalej)
            calibrate(446000000UL, 446200000UL);
            tuneTo(chFreq(0));
        } else {
            if (bwRaw > 0) setBw(bwIdx);
            detN   = 0;
            detSel = 0;
            detOn  = true;
            if (list == L_70) spSetRange(430000000UL, 440000000UL, "70 cm");
            else spSetRange(400000000UL, 406500000UL, "Sondy");
        }
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "WIDMO", "skaner %s, SQL %d dBm", LIST_NAMES[list], (int)scSql);
    }

    void chStep() {
        uint32_t now = millis();
        if (chLock >= 0 || scPause) {               // stoi na kanale: odczyt co 20 ms
            int i = chLock >= 0 ? chLock : chSel;
            if (now - chReadMs < 20) return;
            chReadMs = now;
            float r = measure(chFreq(i));
            chLvl[i] = (int16_t)lroundf(r * 2.0f);
            if (r > scSql) {
                chSeen[i] = now;
                chHang = now + 2000;
            }
            if (chLock >= 0 && !scPause && (int32_t)(now - chHang) > 0) chLock = -1;   // cisza 2 s: dalej
            return;
        }
        for (int n = 0; n < 4; n++) {               // przeglad: kilka kanalow na obieg petli
            chIdx = (chIdx + 1) % chN;
            if (chSkip & (1UL << chIdx)) continue;
            float r = measure(chFreq(chIdx));
            chLvl[chIdx] = (int16_t)lroundf(r * 2.0f);
            if (r > scSql) {
                chSeen[chIdx] = now;
                chLock = chIdx;
                chSel  = chIdx;
                chHang = now + 2000;
                logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "WIDMO", "%s kanal %d (%s MHz) %d dBm", LIST_NAMES[scList],
                           chIdx + 1, fmtMHz(chFreq(chIdx), 5).c_str(), (int)r);
                break;
            }
        }
    }

    String ago(uint32_t seen) {
        if (!seen) return "";
        uint32_t s = (millis() - seen) / 1000;
        if (s < 60) return String(s) + "s";
        if (s < 3600) return String(s / 60) + "m";
        return String(s / 3600) + "h";
    }

    void drawScanChannels() {
        const int rows = 16;
        const int colW = chN > 16 ? 160 : 320;
        for (int i = 0; i < chN; i++) {
            int col = i / rows, row = i % rows;
            int x = col * colW, y = 26 + row * 11;
            bool skip = chSkip & (1UL << i);
            if (i == chLock) g().fillRect(x, y - 1, colW - 2, 11, C_LOCK);
            else if (scPause && i == chSel) g().fillRect(x, y - 1, colW - 2, 11, C_SEL);
            String f = fmtMHz(chFreq(i), scList == L_PMR ? 5 : 6);
            if (scList == L_PMR) f = f.substring(0, f.length() - 1);       // 446.00625
            char nb[4];
            snprintf(nb, sizeof(nb), "%2d", i + 1);
            txt(x + 1, y, String(nb) + " " + f, skip ? C_GRID + 0x4208 : C_TEXT, 0);
            int bx = x + (scList == L_PMR ? 90 : 84), bw = scList == L_PMR ? 140 : 36;
            float v = chLvl[i] > -32768 ? chLvl[i] / 2.0f : -140.0f;
            int w = (int)((v + 130.0f) * bw / 90.0f);
            if (w > bw) w = bw;
            if (w > 0) g().fillRect(bx, y + 1, w, 6, v > scSql ? 0xF800 : 0x07E0);
            String tail = skip ? String("pomin.") : dbm(v);
            txt(bx + bw + 3, y, tail, C_DIM, 0);
            if (scList == L_PMR && chSeen[i]) txt(bx + bw + 30, y, ago(chSeen[i]), C_ACT, 0);
        }
        String st;
        if (chLock >= 0) st = "AKTYWNY kanal " + String(chLock + 1) + "  " + fmtMHz(chFreq(chLock), 5) + " MHz";
        else if (scPause) st = "PAUZA - kanal " + String(chSel + 1);
        else st = "skanuje...";
        txt(2, 205, st + "   SQL " + String(scSql) + " dBm", chLock >= 0 ? C_ACT : C_DIM, 0);
        drawBottom2("^/v kanal SPACJA pauza A/D SQL Z pomin B pasmo",
                    ">/ENTER miernik  R Radio70  N lista  Q wroc");
    }

    uint32_t detFreqSel();

    void drawScanSweep() {
        uint32_t sel = detFreqSel();                // znacznik + szerokosc pasma na wybranym sygnale z listy
        if (sel && sel >= spF0 && sel <= spHi()) {
            spMark = (int)((sel - spF0 + spStep / 2) / spStep);
            if (spMark >= spN) spMark = spN - 1;
            drawTrace(28, 112, true);
        } else {
            drawTrace(28, 112, false);
        }
        txt(0, 114, fmtMHz(spF0, 3), C_DIM, 0);
        String hi = fmtMHz(spHi(), 3);
        txt(320 - hi.length() * 6, 114, hi, C_DIM, 0);
        txt(90, 114, "SQL " + String(scSql) + " dBm", C_MARK, 0);
        int order[12];                               // najswiezsze na gorze
        for (int k = 0; k < detN; k++) order[k] = k;
        for (int a = 0; a < detN; a++)
            for (int b = a + 1; b < detN; b++)
                if (det[order[b]].seen > det[order[a]].seen) {
                    int t = order[a];
                    order[a] = order[b];
                    order[b] = t;
                }
        if (detSel >= detN) detSel = detN ? detN - 1 : 0;
        if (!detN) txt(4, 132, "brak sygnalow ponad SQL", C_DIM, 0);
        for (int r = 0; r < detN && r < 7; r++) {
            const Det& d = det[order[r]];
            int y = 126 + r * 11;
            if (r == detSel) g().fillRect(0, y - 1, 320, 11, C_SEL);
            bool live = millis() - d.seen < 1500;
            txt(4, y, fmtMHz(d.hz, 4) + " MHz  " + dbm(d.lvl2 / 2.0f) + " dBm  " + ago(d.seen) + " temu",
                live ? 0xF800 : C_TEXT, 0);
        }
        drawBottom2("^/v wybor A/D SQL B pasmo >/ENTER miernik N lista",
                    "G sonda (RS41/M20/M10/DFM)  R Radio70  Q wroc");
    }

    uint32_t detFreqSel() {
        int order[12];
        for (int k = 0; k < detN; k++) order[k] = k;
        for (int a = 0; a < detN; a++)
            for (int b = a + 1; b < detN; b++)
                if (det[order[b]].seen > det[order[a]].seen) {
                    int t = order[a];
                    order[a] = order[b];
                    order[b] = t;
                }
        return detN ? det[order[detSel < detN ? detSel : 0]].hz : 0;
    }

    void drawScan() {
        TFTCANVAS_Utils::clear();
        drawTop(String("SKANER ") + LIST_NAMES[scList] + "  BW " + bwName());
        if (scList <= L_DPMR) drawScanChannels();
        else drawScanSweep();
    }


    // ------------------------------------------------------------------ dekoder radiosond (14.11)
    // Odbior pakietowy SX1262: zaczep w ramce, stala dlugosc, rozpakowanie i sprawdzenie w sonde_core.h.
    // RS41: 4800 bit/s, zaczep 24 bity (typ ramki + naglowek bloku statusu), 255 B = status, czas, pozycja.
    // M20 / M10: 9600 / 9615 symboli/s, zaczep 32 symbole (koniec naglowka + dlugosc), cala ramka w pakiecie.
    // DFM-09/17: 5000 symboli/s, zaczep = naglowek 0x45CF, 255 B = ~3,5 ramki (pozycja z kilku podramek).
    // Typ i polaryzacja (nieznana dla danego ukladu) szukane po kolei co 2,5 s, po poprawnej ramce zostaja.

    void backToSpectrum();
    void freqEnter();

    // warianty zaczepu (nieparzyste = odwrocona polaryzacja), szukane w tej kolejnosci
    enum { SV_RS41_N, SV_RS41_I, SV_M20_N, SV_M20_I, SV_M10_N, SV_M10_I, SV_DFM_N, SV_DFM_I, SV_RS41X_N, SV_RS41X_I, SV_N };
    const char*     SV_NAMES[SV_N] = {"RS41", "RS41 odwr.", "M20", "M20 odwr.", "M10", "M10 odwr.", "DFM", "DFM odwr.",
                                      "RS41 rozsz.", "RS41 rozsz. odwr."};
    enum { ST_AUTO, ST_RS41, ST_M20, ST_M10, ST_DFM, ST_N };
    const uint8_t   SV_TYPE[SV_N]  = {ST_RS41, ST_RS41, ST_M20, ST_M20, ST_M10, ST_M10, ST_DFM, ST_DFM, ST_RS41, ST_RS41};
    const char*     ST_NAMES[ST_N] = {"auto", "RS41", "M20", "M10", "DFM"};
    const float     ST_BR[ST_N]    = {4.8f, 4.8f, 9.6f, 9.615f, 5.0f};             // kbit/s (symbole w radiu)
    const uint8_t   SN_BW_N        = 7;
    const float     SN_BW[SN_BW_N] = {11.7f, 14.6f, 19.5f, 23.4f, 29.3f, 39.0f, 46.9f};
    uint32_t    snFreq    = 403000000UL;
    int16_t     snCorr    = 0;          // dostrojenie [Hz]: J/K co 500 Hz, G automatycznie
    uint8_t     snTypeSel = ST_AUTO;    // T: auto / RS41 / M20 / M10 / DFM
    uint8_t     snBw[ST_N] = {2, 2, 4, 4, 2};   // pasmo wg typu: RS41 19,5k, M20/M10 29,3k, DFM 19,5k
    uint8_t     snVar     = SV_RS41_N;  // biezacy wariant zaczepu (zapamietywany)
    bool        snLocked  = false;      // wariant potwierdzony poprawnym blokiem / ramka
    uint32_t    snVarMs = 0, snArmMs = 0, snSyncMs = 0, snGoodMs = 0;
    uint8_t     snBrNow   = 0;          // typ, dla ktorego ustawiona jest przepustowosc, 0 = nieznana
    SONDE::DFM::State snDfm = {};       // DFM: pozycja i numer zbierane z kolejnych podramek
    float       snBwNow   = 0.0f;
    float       snRssi    = -140.0f;
    uint32_t    snRssiMs  = 0;
    uint32_t    snCaps = 0, snGood = 0;

    struct SondeView {                  // ostatnie dane sondy (pola z ostatnich poprawnych blokow)
        char     id[16];
        uint8_t  type;                  // ST_RS41 / ST_M20 / ST_M10 / ST_DFM
        uint16_t frameNr;
        float    batt;
        uint32_t utc;
        double   lat, lon, alt;
        float    vn, ve, vu;
        uint8_t  sats;
        uint32_t idMs, posMs;           // millis() ostatniego statusu / pozycji, 0 = brak
        int16_t  rssi;
    };
    SondeView   sn = {};

    struct SondeSaved {                 // ostatnia pozycja w NVS: po wylaczeniu wiadomo, gdzie spadla
        uint8_t  ver, type;
        char     id[16];
        uint32_t hz, utc;
        double   lat, lon;
        float    alt, vu;
    };
    SondeSaved  snSaved   = {};
    uint32_t    snSavedMs = 0;

    bool snVarAllowed(uint8_t v) { return snTypeSel == ST_AUTO || SV_TYPE[v] == snTypeSel; }

    uint8_t snCapLen(uint8_t v) {
        switch (SV_TYPE[v]) {
            case ST_M20: return SONDE::M20::CAP_RAW;
            case ST_M10: return SONDE::M10::CAP_RAW;
            case ST_DFM: return SONDE::DFM::CAP_RAW;
            default:     return SONDE::RS41::CAP_LEN;
        }
    }

    uint8_t snNextVar(uint8_t v) {
        for (uint8_t i = 0; i < SV_N; i++) {
            v = (v + 1) % SV_N;
            if (snVarAllowed(v)) return v;
        }
        return v;
    }

    String snCorrStr() {
        return (snCorr > 0 ? "+" : "") + String(snCorr / 1000.0f, 1) + "k";
    }

    void snResetView() {
        #ifdef HAS_MAP
            MAP_Utils::sondeReset();                    // inna sonda / czestotliwosc: slad na mapie od nowa
        #endif
        memset(&sn, 0, sizeof(sn));
        memset(&snDfm, 0, sizeof(snDfm));
        snCaps = snGood = 0;
        snGoodMs = 0;
    }

    void snArm() {
        const uint8_t type = SV_TYPE[snVar];
        const bool    inv  = snVar & 1;
        uint8_t sw[4];
        uint8_t swLen = 4, plen = snCapLen(snVar);
        switch (type) {
            case ST_M20: SONDE::M20::syncWord(inv, sw); break;
            case ST_M10: SONDE::M10::syncWord(inv, sw); break;
            case ST_DFM: SONDE::DFM::syncWord(inv, sw); break;
            default:
                SONDE::RS41::syncWord(snVar >= SV_RS41X_N, inv, sw);
                swLen = 3;
                break;
        }
        radio.standby();
        if (snBrNow != type) {
            radio.setBitRate(ST_BR[type]);
            snBrNow = type;
        }
        float bw = SN_BW[snBw[type]];
        if (bw != snBwNow) {
            radio.setRxBandwidth(bw);
            snBwNow = bw;
        }
        radio.setSyncWord(sw, swLen);
        radio.setDioIrqParams(RADIOLIB_SX126X_IRQ_RX_DONE | RADIOLIB_SX126X_IRQ_SYNC_WORD_VALID,
                              RADIOLIB_SX126X_IRQ_RX_DONE | RADIOLIB_SX126X_IRQ_SYNC_WORD_VALID);
        radio.setBufferBaseAddress(0, 0);
        radio.setPacketParamsFSK(0, RADIOLIB_SX126X_GFSK_PREAMBLE_DETECT_OFF, RADIOLIB_SX126X_GFSK_CRC_OFF, swLen * 8,
                                 RADIOLIB_SX126X_GFSK_ADDRESS_FILT_OFF, RADIOLIB_SX126X_GFSK_WHITENING_OFF,
                                 RADIOLIB_SX126X_GFSK_PACKET_FIXED, plen);
        radio.clearIrqStatus(RADIOLIB_SX126X_IRQ_ALL);
        tunedHz = snFreq + snCorr;
        radio.setRfFrequency(frfOf(tunedHz));
        radio.setRx(RADIOLIB_SX126X_RX_TIMEOUT_INF);
        snArmMs  = millis();
        snSyncMs = 0;
    }

    void snSaveLast() {
        if (!sn.posMs) return;
        snSaved.ver  = 1;
        snSaved.type = sn.type;
        memcpy(snSaved.id, sn.id, sizeof(snSaved.id));
        snSaved.hz   = snFreq;
        snSaved.utc  = sn.utc;
        snSaved.lat  = sn.lat;
        snSaved.lon  = sn.lon;
        snSaved.alt  = (float)sn.alt;
        snSaved.vu   = sn.vu;
        Preferences pr;
        pr.begin("widmo", false);
        pr.putBytes("sLast", &snSaved, sizeof(snSaved));
        pr.end();
        snSavedMs = millis();
    }

    // Dostrojenie automatyczne: srodek ciezkosci mocy sygnalu (RSSI w pasmie 4,8 kHz co 500 Hz, 3 przebiegi).
    // Blad kwarcu T-Decka dziala tak samo przy pomiarze i odbiorze, wiec wynik jest od razu poprawka.
    bool snAutoTune(bool quiet) {
        const uint8_t t = snTypeSel != ST_AUTO ? snTypeSel : (snLocked ? SV_TYPE[snVar] : (uint8_t)ST_AUTO);
        const int  span = (t == ST_RS41 || t == ST_DFM) ? 8000 : 14000, step = 500, n = 2 * span / step + 1;
        float p[57];
        for (int i = 0; i < n; i++) p[i] = 0.0f;
        radio.standby();
        radio.setRxBandwidth(4.8f);
        snBwNow = 0.0f;                         // snArm() ustawi pasmo odbioru z powrotem
        for (int pass = 0; pass < 3; pass++)
            for (int i = 0; i < n; i++) {
                tuneTo(snFreq + (int32_t)(i * step - span));
                delayMicroseconds(2600);
                p[i] += rssiNow() / 3.0f;
            }
        float mn = p[0], mx = p[0];
        for (int i = 1; i < n; i++) {
            if (p[i] < mn) mn = p[i];
            if (p[i] > mx) mx = p[i];
        }
        bool ok = false;
        int32_t off = 0;
        if (mx - mn >= 10.0f) {
            double sw = 0.0, sm = 0.0;
            for (int i = 0; i < n; i++) {
                if (p[i] < mx - 20.0f) continue;
                double w = pow(10.0, (p[i] - mn) / 10.0) - 1.0;
                sw += w;
                sm += w * (i * step - span);
            }
            if (sw > 0.0) {
                off = (int32_t)lround(sm / sw / 100.0) * 100;
                if (off >= -5000 && off <= 5000) {         // blad kwarcu + sondy realnie ponizej 5 kHz
                    snCorr = (int16_t)off;
                    ok = true;
                }
            }
        }
        snArm();
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "SONDA", "dostrojenie auto: zakres %.0f dB, srodek %+d Hz%s",
                   mx - mn, (int)off, ok ? "" : " (nie przyjete)");
        if (ok) statusMsg = "Dostrojenie auto: " + snCorrStr() + " (sygnal " + String((int)lroundf(mx - mn)) + " dB nad szumem)";
        else if (!quiet) statusMsg = "Brak wyraznego sygnalu - dostrojenie bez zmian";
        return ok;
    }

    void sondeEnter(uint32_t hz, bool roundTo10k) {
        if (hz < 150000000UL || hz > 960000000UL) return;
        toneStop();
        toneHz = 0;
        detOn  = false;
        if (roundTo10k) hz = (hz + 5000UL) / 10000UL * 10000UL;      // sondy na siatce 10 kHz
        if (hz != snFreq) {
            snResetView();
            snFreq = hz;
        }
        screen    = SCR_SONDE;
        statusMsg = "";
        calibrate(hz - 2000000UL, hz + 2000000UL);
        snBrNow  = 0;
        snBwNow  = 0.0f;
        snLocked = false;
        if (!snVarAllowed(snVar)) snVar = snNextVar(snVar);
        snArm();                                // 14.11: bez dostrajania przy wejsciu (lapalo cudze sygnaly) - G recznie
        snVarMs  = millis();
        snRssi   = -140.0f;
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "SONDA", "odbior %s MHz, typ %s, dostrojenie %d Hz",
                   fmtMHz(snFreq, 3).c_str(), ST_NAMES[snTypeSel], (int)snCorr);
    }

    void snLeave() {
        if (sn.posMs && sn.posMs > snSavedMs) snSaveLast();
        radio.standby();
        radio.setDioIrqParams(RADIOLIB_SX126X_IRQ_NONE, RADIOLIB_SX126X_IRQ_NONE);
        if (snBrNow != ST_RS41) radio.setBitRate(4.8f);
        snBrNow = 0;
        snBwNow = 0.0f;
        setBw(bwIdx);                           // pasmo widma/miernika z powrotem
    }

    void snCapture(const uint8_t* raw, uint8_t var, int16_t rssi, uint32_t now) {
        SONDE::Fix f;
        const uint8_t type = SV_TYPE[var];
        const bool    inv  = var & 1;
        static uint8_t fr[SONDE::RS41::FR_LEN];         // najwiekszy bufor ramki (RS41)
        switch (type) {
            case ST_M20:
                SONDE::M20::decode(raw, inv, fr);
                SONDE::M20::parse(fr, f);
                break;
            case ST_M10:
                SONDE::M10::decode(raw, inv, fr);
                SONDE::M10::parse(fr, f);
                break;
            case ST_DFM:
                SONDE::DFM::process(raw, inv, snDfm, now, f);
                break;
            default:
                SONDE::RS41::descramble(raw, var >= SV_RS41X_N, inv, fr);
                SONDE::RS41::parse(fr, SONDE::RS41::FR_LEN, f);
                break;
        }
        snCaps++;
        sn.rssi = rssi;
        if (!f.blocksOk) {
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "SONDA", "pakiet %s bez poprawnych danych (zle %u), RSSI %d",
                       SV_NAMES[var], (unsigned)f.blocksBad, (int)rssi);
            return;
        }
        snGood++;
        snGoodMs = now;
        if (!snLocked) {
            snLocked = true;
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "SONDA", "rozpoznano: %s", SV_NAMES[var]);
        }
        if (f.idOk) {
            // DFM: numer seryjny dochodzi po kilku ramkach ("DFM" -> "DFM17-..."), to nie jest inna sonda
            bool dfmName = type == ST_DFM && sn.type == ST_DFM && (!strcmp(f.id, "DFM") || !strcmp(sn.id, "DFM"));
            if (dfmName && strcmp(f.id, "DFM")) memcpy(sn.id, f.id, sizeof(sn.id));
            if (!dfmName && (strcmp(f.id, sn.id) != 0 || sn.type != type)) {    // inna sonda na tej czestotliwosci
                if (sn.id[0]) logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "SONDA", "zmiana sondy %s -> %s", sn.id, f.id);
                uint32_t utc = sn.utc;
                memset(&sn, 0, sizeof(sn));
                #ifdef HAS_MAP
                    MAP_Utils::sondeReset();
                #endif
                sn.utc  = utc;
                sn.rssi = rssi;
                memcpy(sn.id, f.id, sizeof(sn.id));
                sn.type = type;
            }
            sn.frameNr = f.frameNr;
            sn.batt    = f.batt;
            sn.idMs    = now;
        }
        if (f.timeOk) sn.utc = f.utc;
        if (f.posOk) {
            sn.lat   = f.lat;
            sn.lon   = f.lon;
            sn.alt   = f.alt;
            sn.vn    = f.vn;
            sn.ve    = f.ve;
            sn.vu    = f.vu;
            sn.sats  = f.sats;
            sn.posMs = now;
            if (!sn.type) sn.type = type;
            #ifdef HAS_MAP
                MAP_Utils::sondePoint(f.lat, f.lon, (float)f.alt);     // slad sondy na mape (SONDA -> M)
            #endif
        }
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "SONDA", "%s %s nr %u %s%.5f %.5f %.0f m %+.1f m/s, RSSI %d, bloki %u/%u",
                   ST_NAMES[type], f.idOk ? f.id : "?", (unsigned)f.frameNr, f.posOk ? "" : "(bez pozycji) ",
                   f.lat, f.lon, f.alt, f.vu, (int)rssi, (unsigned)f.blocksOk, (unsigned)(f.blocksOk + f.blocksBad));
        if (f.posOk && (!snSavedMs || now - snSavedMs >= 60000)) snSaveLast();
    }

    void sondeStep() {
        uint32_t now = millis();
        if (now - snRssiMs >= 100) {
            snRssiMs = now;
            float r = rssiNow();
            snRssi = snRssi < -139.0f ? r : snRssi + (r - snRssi) * 0.3f;
        }
        if (digitalRead(RADIO_DIO1_PIN) == HIGH) {
            uint32_t irq = radio.getIrqFlags();
            if (irq & RADIOLIB_SX126X_IRQ_RX_DONE) {
                static uint8_t raw[255];
                uint8_t off = 0;
                radio.getPacketLength(true, &off);
                const uint8_t var = snVar;
                radio.readBuffer(raw, snCapLen(var), off);
                int16_t rp = (int16_t)radio.getRSSI(true);
                snArm();                        // od razu na nastepna ramke (za ~0,5 s), potem dekodowanie
                snCapture(raw, var, rp, now);
                uiDirty = true;
            } else if (irq & RADIOLIB_SX126X_IRQ_SYNC_WORD_VALID) {
                snSyncMs = now;
                radio.clearIrqStatus(RADIOLIB_SX126X_IRQ_SYNC_WORD_VALID);
            } else {
                radio.clearIrqStatus(RADIOLIB_SX126X_IRQ_ALL);
            }
        }
        const bool rxing = snSyncMs && now - snSyncMs < 600;           // pakiet w trakcie (255 B: 425 ms RS41, 408 ms DFM)
        if (snLocked && now - snGoodMs > 60000) {                       // minute bez danych: szukaj znowu
            snLocked = false;
            snVarMs  = now;
        }
        if (!snLocked && !rxing && now - snVarMs >= 2500) {
            snVar   = snNextVar(snVar);
            snVarMs = now;
            snArm();
            uiDirty = true;
        } else if (!rxing && now - snArmMs > 4000) {
            snArm();                            // jak POCSAG (06.11): po pakiecie uklad czasem przestaje lapac
        }
    }

    // odleglosc [m] i azymut [st] z (la1, lo1) do (la2, lo2)
    void snDistAz(double la1, double lo1, double la2, double lo2, double& d, double& az) {
        const double r = M_PI / 180.0;
        double p1 = la1 * r, p2 = la2 * r, dl = (lo2 - lo1) * r;
        double a = sin((p2 - p1) / 2) * sin((p2 - p1) / 2) + cos(p1) * cos(p2) * sin(dl / 2) * sin(dl / 2);
        d  = 2.0 * 6371000.0 * atan2(sqrt(a), sqrt(1.0 - a));
        az = atan2(sin(dl) * cos(p2), cos(p1) * sin(p2) - sin(p1) * cos(p2) * cos(dl)) / r;
        if (az < 0) az += 360.0;
    }

    String snKm(double m) {
        if (m < 1000.0) return String((int)lround(m)) + " m";
        if (m < 10000.0) return String(m / 1000.0, 2) + " km";
        return String(m / 1000.0, 1) + " km";
    }

    String snUtc(uint32_t t, bool withDate) {      // 15.11: w czasie wybranym w Konfiguracja > Czas (UTC / PL)
        if (!t) return "--:--:--";
        t = (uint32_t)Utils::toLocal((time_t)t);
        char b[24];
        if (withDate) snprintf(b, sizeof(b), "%02d.%02d %02d:%02d", day(t), month(t), hour(t), minute(t));
        else snprintf(b, sizeof(b), "%02d:%02d:%02d", hour(t), minute(t), second(t));
        return String(b);
    }

    void drawSonde() {
        TFTCANVAS_Utils::clear();
        const uint32_t now = millis();
        const uint8_t vt = SV_TYPE[snVar];
        drawTop("SONDA " + String(snLocked ? ST_NAMES[vt] : ST_NAMES[snTypeSel]) + " " + fmtMHz(snFreq, 3) + " MHz");
        String l1 = "BW " + String(SN_BW[snBw[vt]], 1) + "k  dostr. " + snCorrStr() + "  sygnal " + dbm(snRssi) + " dBm";
        txt(2, 25, l1, C_DIM, 0);
        String l2 = snLocked ? String(SV_NAMES[snVar]) + "  ramki " + String(snGood) + "/" + String(snCaps) +
                               (sn.idMs ? "  ost. " + ago(sn.idMs) : String(""))
                             : "szukam: " + String(SV_NAMES[snVar]) + "  (dobre " + String(snGood) + "/" + String(snCaps) + ")";
        txt(2, 36, l2, snLocked ? C_ACT : C_MARK, 0);

        const bool live = sn.idMs || sn.posMs;
        if (!live && snSaved.ver != 1) {
            txt(4, 72, "Czekam na ramke...", C_TEXT, 1);
            txt(4, 88, "RS41, M20, M10, DFM-09/17 (400-406 MHz).", C_DIM, 0);
            txt(4, 100, "Typ i polaryzacja szukane same (T wybiera typ).", C_DIM, 0);
            txt(4, 112, "Sygnal jest, ramek brak: G dostraja, B pasmo.", C_DIM, 0);
            txt(4, 124, "Bez Reed-Solomona: potrzebny czysty sygnal.", C_DIM, 0);
        } else {
            String id;
            double lat = 0, lon = 0, alt = 0;
            float  vu = 0, vh = 0, hdg = 0;
            bool   pos = false, vel = false;
            uint32_t utc = 0;
            if (live) {
                id  = sn.id[0] ? String(sn.id) : String("?");
                utc = sn.utc;
                if (sn.posMs) {
                    pos = vel = true;
                    lat = sn.lat; lon = sn.lon; alt = sn.alt; vu = sn.vu;
                    vh  = sqrtf(sn.vn * sn.vn + sn.ve * sn.ve);
                    hdg = atan2f(sn.ve, sn.vn) * 57.29578f;
                    if (hdg < 0) hdg += 360.0f;
                }
            } else {
                id  = String(snSaved.id);
                utc = snSaved.utc;
                pos = true;
                lat = snSaved.lat; lon = snSaved.lon; alt = snSaved.alt; vu = snSaved.vu;
            }
            const bool stale = !live || !sn.posMs || now - sn.posMs > 5000;
            txt(4, 62, id, live ? C_TEXT : C_DIM, id.length() <= 11 ? 2 : 1);     // DFM17-12345678: mniejsza czcionka
            if (live) {
                String r1 = "nr " + String(sn.frameNr);
                if (sn.batt > 0.0f) r1 += "  bat " + String(sn.batt, 1) + "V";
                txt(172, 44, r1, C_DIM, 0);
                txt(172, 55, (sn.sats ? String(sn.sats) + " sat  " : String("")) + snUtc(utc, false) + " " + Utils::tzName(), C_DIM, 0);
            } else {
                txt(172, 44, "ZAPISANA (" + String(ST_NAMES[snSaved.type < ST_N ? snSaved.type : 0]) + ")", C_MARK, 0);
                txt(172, 55, snUtc(utc, true) + " " + Utils::tzName() + "  " + fmtMHz(snSaved.hz, 3), C_DIM, 0);
            }
            if (pos) {
                uint16_t cp = stale ? C_DIM : C_TEXT;
                txt(4, 90, String(lat, 5) + " " + String(lon, 5), cp, 2);
                String a = String((long)lround(alt));
                txt(4, 134, a, stale ? C_DIM : 0x07E0, 3);
                txt(8 + a.length() * 28, 134, "m", cp, 1);
                txt(190, 112, String(vu >= 0 ? "+" : "") + String(vu, 1), vu >= 0 ? 0x07E0 : 0xFD20, 2);
                txt(262, 103, "m/s", C_DIM, 0);
                if (vel) {
                    txt(190, 132, String((int)lroundf(vh * 3.6f)) + " km/h", cp, 1);
                    txt(190, 140, "kurs " + String((int)lroundf(hdg)), C_DIM, 0);
                }
                if (live) {
                    uint32_t age = sn.posMs ? (now - sn.posMs) / 1000 : 0;
                    txt(4, 145, !sn.posMs ? String("pozycja: jeszcze brak") :
                                (age <= 5 ? String("pozycja na zywo") : "pozycja sprzed " + ago(sn.posMs)),
                        !sn.posMs || age > 5 ? 0xF800 : 0x07E0, 0);
                } else {
                    txt(4, 145, "ostatnia znana pozycja (zapis)", C_MARK, 0);
                }
                g().drawFastHLine(0, 156, 320, C_GRID);
                if (gps.location.isValid() && gps.location.age() < 10000) {
                    double d, az;
                    double myLat = gps.location.lat(), myLon = gps.location.lng();
                    snDistAz(myLat, myLon, lat, lon, d, az);
                    double myAlt = gps.altitude.isValid() ? gps.altitude.meters() : 0.0;
                    double el = d > 1.0 ? atan2(alt - myAlt - d * d / (2.0 * 6371000.0), d) * 57.29578 : 90.0;
                    txt(4, 176, "odl. " + snKm(d) + "  az " + String((int)lround(az)), C_ACT, 1);
                    txt(4, 186, "elewacja " + String(el, 1) + " st   Ty: " + String(myLat, 4) + " " + String(myLon, 4), C_DIM, 0);
                } else {
                    txt(4, 166, "Brak wlasnego GPS: odleglosc i kierunek nieznane", C_DIM, 0);
                }
            }
        }
        #ifdef HAS_MAP
            drawBottom2("^/v kanal 10k J/K dostr. G auto O 0 B pasmo T typ",
                        "M mapa  > miernik (lis)  C skaner  F czest  Q wroc");
        #else
            drawBottom2("^/v kanal 10k J/K dostr. G auto O 0 B pasmo T typ",
                        "M miernik (lis) C skaner F czest Q wroc");
        #endif
    }

    // ------------------------------------------------------------------ SONDA na mapie (14.11): M w ekranie SONDA

    #ifdef HAS_MAP
    uint32_t    sdTextMs = 0;

    void sondeMapText() {                       // pasek gorny mapy sondy: co 1 s
        static const char* D8[8] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"};
        const uint32_t now = millis();
        sdTextMs = now;
        const bool live = sn.posMs != 0;
        if (!live && snSaved.ver != 1) {
            MAP_Utils::sondeText("SONDA " + fmtMHz(snFreq, 3) + " MHz", "czekam na pozycje sondy");
            return;
        }
        const uint8_t t = live ? sn.type : snSaved.type;
        const double lat = live ? sn.lat : snSaved.lat, lon = live ? sn.lon : snSaved.lon, alt = live ? sn.alt : snSaved.alt;
        const float vu = live ? sn.vu : snSaved.vu;
        String l1 = String(live ? "" : "ZAPIS ") + ST_NAMES[t < ST_N ? t : 0] + " " + String(live ? (sn.id[0] ? sn.id : "?") : snSaved.id) +
                    "  " + String((long)lround(alt)) + " m " + (vu >= 0 ? "+" : "") + String(vu, 1) + " m/s";
        String l2;
        if (gps.location.isValid() && gps.location.age() < 10000) {
            double d, az;
            const double myLat = gps.location.lat(), myLon = gps.location.lng();
            snDistAz(myLat, myLon, lat, lon, d, az);
            const double myAlt = gps.altitude.isValid() ? gps.altitude.meters() : 0.0;
            const double el = d > 1.0 ? atan2(alt - myAlt - d * d / (2.0 * 6371000.0), d) * 57.29578 : 90.0;
            l2 = snKm(d) + " az " + String((int)lround(az)) + " " + D8[((int)lround(az / 45.0)) % 8] + " elew " + String(el, 0);
        } else {
            l2 = "brak wlasnego GPS";
        }
        l2 += live ? "  " + String(now - sn.posMs < 5000 ? String("na zywo") : "sprzed " + ago(sn.posMs))
                   : "  " + snUtc(snSaved.utc, true) + " " + Utils::tzName();
        MAP_Utils::sondeText(l1, l2);
    }

    void sondeMapEnter() {
        if (!sn.posMs && snSaved.ver == 1) MAP_Utils::sondePoint(snSaved.lat, snSaved.lon, snSaved.alt);   // ostatnia zapisana
        sondeMapText();
        screen = SCR_SONDEMAP;
        MAP_Utils::sondeBegin();
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "SONDA", "sonda na mapie (%s)", sn.posMs ? "na zywo" : "bez pozycji");
    }

    void sondeMapLeave() {
        MAP_Utils::sondeEnd();
        screen = SCR_SONDE;
        TFTCANVAS_Utils::invalidate();
        uiDirty = true;
    }
    #endif

    // ------------------------------------------------------------------ DEKODER ISM (15.11): OOK z RSSI -> rtl_433
    //
    // SX1262 nie ma demodulatora OOK: obwiednia z bardzo szybkiego odczytu RSSI przez SPI (GetRssiInst 0x15 bez
    // RadioLib, co ~7,8 us; rejestr 0x089B = 0 = szybkie odswiezanie RSSI - podpatrzone w antirez/sx1262-adsb, MIT),
    // wyzwalanie progiem nad szumem, odcinki < 40 us = zaklocenia, paczki jak w rtl_433 (przerwa > 10 ms) do dekoderow
    // rtl_433 (lib/rtl433 = rtl_433_ESP bez czesci radiowej, GPL-3.0, 223 protokoly OOK) w ich wlasnym zadaniu.
    // Czuwanie porcjami ~150 ms (SPI wspolne z ekranem: w czasie porcji ekran sie nie rysuje).
    uint8_t*        ookBuf = nullptr;
    volatile uint32_t ismCapHz = 0;                 // 15.11: czestotliwosc nagrania (okno SKAN) -> "mhz" w wyniku
    const uint32_t  OOK_N  = 600000;

    inline uint8_t ookRssiRaw() {
        while (gpio_get_level((gpio_num_t)RADIO_BUSY_PIN)) {}
        GPIO.out_w1tc = (1UL << RADIO_CS_PIN);
        uint8_t tx[3] = {0x15, 0, 0}, rx[3];
        SPI.transferBytes(tx, rx, 3);
        GPIO.out_w1ts = (1UL << RADIO_CS_PIN);
        return rx[2];
    }

    void ookWriteReg(uint16_t a, uint8_t v) {
        while (gpio_get_level((gpio_num_t)RADIO_BUSY_PIN)) {}
        GPIO.out_w1tc = (1UL << RADIO_CS_PIN);
        uint8_t tx[4] = {0x0D, (uint8_t)(a >> 8), (uint8_t)a, v};
        SPI.transferBytes(tx, nullptr, 4);
        GPIO.out_w1ts = (1UL << RADIO_CS_PIN);
    }

    uint8_t ookReadReg(uint16_t a) {
        while (gpio_get_level((gpio_num_t)RADIO_BUSY_PIN)) {}
        GPIO.out_w1tc = (1UL << RADIO_CS_PIN);
        uint8_t tx[5] = {0x1D, (uint8_t)(a >> 8), (uint8_t)a, 0, 0}, rx[5];
        SPI.transferBytes(tx, rx, 5);
        GPIO.out_w1ts = (1UL << RADIO_CS_PIN);
        return rx[4];
    }

    char        rtlMsg[1024];
    bool        rtlReady   = false;
    bool        rtlVerbose = false;             // test #OOK: paczki na USB

    bool rtlInit() {
        if (!rtlReady) {
            // 20.11 (test po paczce: po ISM GLOS "brak pamieci na zadanie audio (wolne 34548 B, blok 15348 B)" - nie nagrywal
            // ani nie odtwarzal): rejestracja 223 dekoderow rtl_433 brala ~75 KB RAM wewnetrznej na stale (malloc ponizej
            // progu 100 KB). Na czas rtlSetup prog PSRAM 32 B - struktury dekoderow w PSRAM (stos zadania i tak wewnatrz).
            #if defined(BOARD_HAS_PSRAM) && defined(TTGO_T_DECK_PLUS)
                heap_caps_malloc_extmem_enable(32);
            #endif
            rtlReady = rtlSetup();
            #if defined(BOARD_HAS_PSRAM) && defined(TTGO_T_DECK_PLUS)
                heap_caps_malloc_extmem_enable(100 * 1024);
            #endif
        }
        return rtlReady;
    }

    // 15.11 (uzytkownik: "na 54 rozpoznane mam ok. 230 nieznanych"): ZAKLOCENIE = paczka bez ani jednego rownego ciagu
    // 20 impulsow (impulsy w <= 2 szerokosciach, przerwy w <= 3, tolerancja 15 % + 15 us, 2 odstepstwa). Kazda ramka
    // czujnika / pilota ma taki ciag (preambula, bity). Pomiar 15.11 na 190 paczkach z USB (#ISMRAW): 27/27 rozpoznanych
    // go ma, 80/163 "nieznanych" nie - szerokosci przypadkowe 40-1500 us, czesto do 600 impulsow = sekundy pracy 223
    // dekoderow (do 27 s!), zatkana kolejka i gubione prawdziwe ramki. Takie paczki nie ida do dekoderow (licznik "zakl.").
    volatile uint32_t ismNoiseN = 0;
    volatile uint32_t ismQDrop = 0, ismQWaitMs = 0;     // 15.11: paczki zgubione przy pelnej kolejce / czekanie nasluchu
    // 15.11 noc (porownanie z SDR: Hideki 0/7 - w tej samej chwili w oknie 467 kHz nadawal pilot HCS200 z 433,97 MHz
    // ~10 dB slabszy; prog paczki w polowie szum-szczyt go przepuszczal i impulsy obu sie zlewaly): DRUGIE CIECIE - gdy
    // w paczce sa dwa poziomy sygnalu (rozklad RSSI z dwoma garbami >= 5 dB od siebie), paczka idzie do dekoderow jeszcze
    // raz, cieta progiem w dolku miedzy garbami (zostaje silniejszy nadajnik). Ta sama ramka z obu ciec liczy sie raz.
    volatile bool ismCollide = true;
    volatile bool ismSlideSafe = true;                  // suwak SKAN w nagraniu tylko w ciszy > 2,5 ms (#ISMSUW)
    // 15.11 noc (porownanie z SDR wg poziomu: z najslabszej 1/3 nadan T-Deck lapal 4-10 %, przy progu 8 dB 18 %):
    // przelaczniki czulosci (wersja testowa: #ISMSET nazwa wartosc)
    volatile bool ismTrigLeaky = false;   // trg: wyzwalanie licznikiem z odpuszczaniem (-2 za probke pod progiem) zamiast 12 z rzedu
    // 16.11 noc (t74, 9 trybow x 12 min rownolegle z RSP1B): wyg - pilot HCS200 (co ~8,5 s) 69/77 nadan zamiast 48/77,
    // czujniki bez zmian (44 % / 45 %), smieci bez zmian (~2 %) -> WLACZONE. trg bez zysku, tmin 6 i prog 8 dB gorzej
    // (-5..-7 pkt: wiecej paczek z szumu = zator dekodera) -> zostaja wylaczone / prog 10 dB.
    volatile bool ismSmooth = true;       // wyg: RSSI wygladzone 1-2-1 przed cieciem paczki (mniej rwania slabych impulsow)
    volatile int  ismTMin = 0;            // tmin: prog ciecia slabej paczki najwyzej tyle dB nad szumem (0 = jak dotad: wykrycie + 2 dB)
    // 16.11 noc (t74): SKAN z oknem bocznym co 16 okien 45 % nadan z SDR (jak jedno okno), co 4 okna 36 %; okna boczne
    // (433,00/433,46/434,38/434,84) w obu wariantach 0 rozpoznan -> co 16 (kazde boczne co ~640 ms, 1 s nadanie trafione)
    volatile uint8_t ismSideEvery = 16;   // bok: SKAN - okno boczne co tyle okien (16 = 1/16 czasu)
    volatile uint32_t ismColN = 0, ismColGain = 0, ismColDup = 0;     // drugie ciecia / nowe ramki z nich / duplikaty
    uint32_t ismSliceTag = 0;                           // depth_bits paczek z ookPackages: (zrodlo << 1) | drugie ciecie
    // 15.11 noc (diagnoza strat wzgledem SDR: Hideki 10 %, Oregon 0 % mimo silnego sygnalu - paczki sklejone z innymi
    // nadaniami; prog T z najsilniejszego miejsca calej paczki wycina slabsze nadanie, ktore przyszlo zaraz po silnym):
    // poz = paczka dzielona przy trwalej zmianie poziomu impulsow (>= 5 dB przez >= 16 impulsow), kazda czesc z wlasnym
    // szczytem, progiem i sprawdzeniem kolizji
    // 16.11 noc (t75, 2 h w parach, 2630 nadan czujnikow z SDR): bez zysku - tylko z podzialem 21, tylko bez 18 (z=+0,5),
    // a do dekoderow +26 % paczek -> WYLACZONE (zostaje przelacznik w wersji testowej: #ISMSET poz 1)
    volatile bool ismLevelSplit = false;
    // ab (test w parach): obszar, ktory poz by podzielil, ciety OBA sposoby - wariant A (bez podzialu, flaga RAW +200)
    // i B (z podzialem, +100; nie idzie na liste ani do licznikow) -> kazde nadanie oceniane w obu wariantach naraz
    volatile bool ismLevelAB = false;
    volatile uint32_t ismLvlN = 0;                      // ile podzialow poziomem
    uint32_t ismPkgMs = 0;                              // czas poczatku obszaru paczki (millis) -> pd->offset, #RAW
    // 15.11 wieczor (uzytkownik: "na pewno chce bresser i ecowitt"; RSP1B: jego stacja = Bresser 7-in-1, 868,3 MHz FSK
    // 8,21 kbit/s, tony co ~55 kHz, preambula AA AA AA + 2D D4, 25 B, XOR 0xAA, LFSR-16 jak rtl_433 bresser_7in1.c,
    // nadaje co ~120 s): F = tryb FSK 868 - pakietowy odbior FSK SX1262 zamiast nasluchu OOK 433
    bool            ismFsk      = false;            // radio teraz w pakietowym FSK 868 (tryb 1 albo okno trybu 2)
    const uint32_t  ISM_FSK_HZ  = 868300000UL;
    uint32_t        ismFskArmMs = 0, ismFskSyncMs = 0, ismFskSync = 0, ismFskBad = 0;
    // 20.11 (uzytkownik: "na kazdej czestotliwosci mozna zmieniac modulacje pod f ... nie rob zadnych mixow ... pod n
    // czestotliwosc pod f modulacja"): F = modulacja na czestotliwosci wybranej N: 0 = OOK (dekodery rtl_433),
    // 1 = FSK Bresser 7in1, 2 = FSK Ecowitt / Fine Offset. Tryb mieszany "OOK 433 + Bresser 868 w tle" USUNIETY.
    uint8_t         ismFskMode  = 0;
    bool ismFskOnly() { return ismFskMode != 0; }
    bool            ismBgWin    = false;
    uint32_t        ismBgWinEnd = 0, ismBgNext = 0, ismBgLast = 0, ismBgPeriod = 12500;
    uint8_t         ismBgMiss   = 3;
    uint32_t        ismBgN = 0, ismBgOk = 0, ismBresserN = 0;

    void ismSlideIdle();                                // 15.11: suwak SKAN z zadania nasluchu (definicja przy ismStep)
    int ookPackages(uint32_t from, uint32_t to, int thr, int thrOff, double us, int best);

    int ookGroups(const int* v, int n, int need) {      // ile grup szerokosci (najliczniejsza pierwsza) pokrywa need wartosci
        bool used[24];
        for (int i = 0; i < n; i++) used[i] = false;
        int g = 0, cov = 0;
        while (cov < need && g < 6) {
            int best = -1, bc = 0;
            for (int c = 0; c < n; c++) {
                if (used[c]) continue;
                const int tol = v[c] * 15 / 100 + 15;
                int cnt = 0;
                for (int i = 0; i < n; i++) if (!used[i] && abs(v[i] - v[c]) <= tol) cnt++;
                if (cnt > bc) {
                    bc = cnt;
                    best = c;
                }
            }
            if (best < 0) break;
            const int tol = v[best] * 15 / 100 + 15, ref = v[best];
            for (int i = 0; i < n; i++) if (!used[i] && abs(v[i] - ref) <= tol) used[i] = true;
            cov += bc;
            g++;
        }
        return g;
    }

    bool ookRegular(const pulse_data_t* pd, unsigned n) {
        const unsigned W = 20;
        if (n < W) return true;                         // krotkie: rozstrzyga dekoder (nieznane licza sie od 20)
        int pw[W], gw[W];
        for (unsigned s = 0; s + W <= n; s++) {
            if ((s & 63) == 63) ismSlideIdle();         // 15.11: suwak SKAN przy dlugiej paczce
            int ng = 0;
            for (unsigned i = 0; i < W; i++) {
                pw[i] = pd->pulse[s + i];
                if (i + 1 < W && pd->gap[s + i] < 20000) gw[ng++] = pd->gap[s + i];
            }
            if (ookGroups(pw, W, W - 2) <= 2 && ookGroups(gw, ng, ng - 2) <= 3) return true;
        }
        return false;
    }

    #ifdef DEV_DIAG
    extern bool ismRawDump;
    void ismRawLine(const char* line, int L) {          // 15.11: na USB bez gubienia (czeka na miejsce w buforze)
        // 16.11 noc: bufor nadawczy USB (HWCDC) ma ~256 B - wiersz dluzszy niz wolne miejsce czekal zawsze pelne 300 ms
        // w zadaniu dekodera (pomiar v4x: 34 % czasu dekodera w callbacku RAW, zator kolejki) -> czekanie najwyzej na 240 B
        const int need = L < 240 ? L : 240;
        for (int t = 0; t < 300 && Serial.availableForWrite() < need; t++) vTaskDelay(1);
        Serial.write((const uint8_t*)line, L);
    }

    void ismRawDumpPd(const int* p, const int* gp, unsigned n, unsigned long dur, int rssi, int flag, uint32_t hz,
                      uint32_t ms) {
        static uint32_t seq = 0;
        seq++;
        const unsigned per = 16, parts = (n + per - 1) / per;     // 16.11: 16 par = wiersz ~190 B (bufor USB 256 B)
        char line[400];
        for (unsigned pt = 0; pt < parts; pt++) {          // 15.11 noc: + czas nagrania (millis, bez przecinka)
            int L = snprintf(line, sizeof(line), "#RAW %u %u/%u %d %u %lu %d %u %u", (unsigned)seq, pt + 1, parts, flag, n,
                             dur / 1000, rssi, (unsigned)(hz / 10000), (unsigned)ms);
            for (unsigned i = pt * per; i < n && i < (pt + 1) * per && L < (int)sizeof(line) - 28; i++)
                L += snprintf(line + L, sizeof(line) - L, " %d,%d", p[i], gp[i]);
            line[L++] = '\n';
            ismRawLine(line, L);
        }
    }
    #endif

    // 15.11 wieczor: prog scalania krotkich odcinkow (drganie progu RSSI przy slabszym sygnale - rwie wiersze bitow);
    // wersja testowa: #ISMGL n przelacza (A/B), symulacja na 6 min danych: 80 us = +7 ramek / -1
    volatile int ismGlitchUs = 80;

    // odcinki RSSI (stan, us) -> filtr zaklocen (krotsze niz ismGlitchUs dolaczane do poprzedniego) -> paczki rtl_433
    inline uint8_t ookAt(uint32_t i, uint32_t lo, uint32_t hi) {     // 15.11 noc: probka RSSI (wygladzona 1-2-1 przy wyg)
        if (!ismSmooth) return ookBuf[i % OOK_N];
        const uint32_t a = i > lo ? i - 1 : i, b = i + 1 < hi ? i + 1 : i;
        return (uint8_t)((ookBuf[a % OOK_N] + 2u * ookBuf[i % OOK_N] + ookBuf[b % OOK_N] + 2u) >> 2);
    }

    int ookPackages(uint32_t from, uint32_t to, int thr, int thrOff, double us, int best) {
        std::vector<std::pair<bool, uint32_t>> seg;
        seg.reserve(2048);
        bool on = false;
        uint32_t last = from;
        for (uint32_t i = from; i < to; i++) {
            if ((i & 16383) == 0) ismSlideIdle();       // 15.11: suwak SKAN przy dlugim nagraniu
            uint8_t v = ookAt(i, from, to);
            bool now = on ? (v < thrOff) : (v < thr);
            if (now != on) {
                uint32_t d = (uint32_t)((i - last) * us);
                if (!seg.empty() && d < (uint32_t)ismGlitchUs) seg.back().second += d;
                else if (!seg.empty() && seg.back().first == on) seg.back().second += d;
                else seg.push_back({on, d});
                on = now;
                last = i;
            }
        }
        seg.push_back({on, (uint32_t)((to - last) * us)});
        // paczki jak w rtl_433 (pulse_detect): koniec paczki = przerwa > 10 ms; paczka < 10 impulsow = szum
        size_t k = 0;
        while (k < seg.size() && !seg[k].first) k++;
        int sent = 0;
        while (k < seg.size()) {
            pulse_data_t* pd = (pulse_data_t*)heap_caps_calloc(1, sizeof(pulse_data_t), MALLOC_CAP_SPIRAM);   // PSRAM
            if (!pd) pd = (pulse_data_t*)calloc(1, sizeof(pulse_data_t));
            if (!pd) break;
            unsigned n = 0;
            unsigned long dur = 0;
            bool end = false;
            for (; k < seg.size() && n < 600 && !end; k++) {     // paczka najwyzej 600 impulsow (szybkie dekodowanie)
                if (!seg[k].first) continue;
                pd->pulse[n] = seg[k].second;
                pd->gap[n]   = (k + 1 < seg.size()) ? seg[k + 1].second : 100000;
                if (pd->gap[n] > 10000) {
                    pd->gap[n] = 100000;                        // koniec paczki
                    end = true;
                }
                dur += pd->pulse[n] + pd->gap[n];
                n++;
            }
            if (n && pd->gap[n - 1] < 10000) pd->gap[n - 1] = 100000;
            unsigned shortP = 0;                            // szum: wiekszosc impulsow krotsza niz 60 us
            for (unsigned i = 0; i < n; i++) if (pd->pulse[i] < 80) shortP++;
            unsigned shortG = 0;                            // nosna FSK poszatkowana szumem: przerwy < 80 us
            for (unsigned i = 0; i + 1 < n; i++) if (pd->gap[i] < 80) shortG++;
            if (n < 16 || shortP * 2 > n || shortG * 10 > (n - 1) * 6) {    // < 16 impulsow jak PD_MIN_PULSES w rtl_433
                free(pd);
                continue;
            }
            ismSlideIdle();                                     // 15.11: suwak takze przy dlugiej obrobce
            if (!ookRegular(pd, n)) {                           // 15.11: zaklocenie (bez rownego ciagu) - nie do dekoderow
                const uint32_t var = (ismSliceTag >> 29) & 3;  // ab: 1 = wariant B (+100), 2 = wariant A (+200)
                if (!(ismSliceTag & 1) && var != 1) ismNoiseN++;    // drugie ciecie / wariant B nie licza sie do "zakl."
                #ifdef DEV_DIAG
                    if (ismRawDump) ismRawDumpPd(pd->pulse, pd->gap, n, dur, -best / 2,
                                                 ((ismSliceTag & 1) ? 12 : 2) + (var == 1 ? 100 : var == 2 ? 200 : 0),
                                                 ismCapHz ? ismCapHz : tunedHz, ismPkgMs);
                #endif
                free(pd);
                continue;
            }
            pd->num_pulses     = n;
            pd->sample_rate    = 1000000;
            pd->signalDuration = dur;
            pd->signalRssi     = -best / 2;
            pd->centerfreq_hz  = (float)(ismCapHz ? ismCapHz : tunedHz);  // 15.11: rtl_433 dopisze "mhz"
            pd->depth_bits     = ismSliceTag;                  // 15.11 noc: zrodlo + drugie ciecie (rtl433RawTag)
            pd->offset         = ismPkgMs;                     // 15.11 noc: czas nagrania (rtl433RawMs, #RAW)
            sent++;
            if (rtlVerbose) Serial.printf("#RTL paczka %d: %u impulsow, %lu us\n", sent, n, dur);
            uint32_t w0 = millis();                             // kolejka pelna: czekaj (zadanie nasluchu, nie petla)
            while (rtlQueueFree() == 0 && millis() - w0 < 3000) {
                ismSlideIdle();
                delay(5);
            }
            ismQWaitMs = ismQWaitMs + (millis() - w0);
            if (rtlQueueFree() == 0) {
                ismQDrop = ismQDrop + 1;
                free(pd);
                continue;
            }
            processSignal(pd);                                  // zadanie dekodera zwalnia pd
            if (rtlVerbose) delay(150);
        }
        return sent;
    }

    // 15.11 wieczor (porownanie z SDR RSP1B na tych samych dekoderach rtl_433: T-Deck lapal 25-80 % nadan glownych
    // czujnikow; straty = slabe nadania (impulsy sie rwa przy stalym progu szum + 10 dB) i kolizje dwoch czujnikow w oknie
    // 467 kHz): PROG PACZKI - nagranie dzielone na paczki progiem wykrycia, potem kazda paczka cieta jeszcze raz progiem
    // w polowie (dB) miedzy szumem a JEJ szczytem (jak SDR): slaba lagodniej (najwyzej 2 dB), silna ostrzej - slabszy
    // czujnik nadajacy naraz nie wpada wtedy w przerwy silniejszego. #ISMADT 0/1 przelacza (A/B).
    volatile bool ismAdaptive = true;

    // 15.11 noc: kolizja = dwa poziomy sygnalu w paczce? h = liczba probek kazdego kodu RSSI (2 kody = 1 dB, mniejszy =
    // silniej); probki wlaczone = kody [peak, T). Podzial Otsu na grupe silna i slaba; kolizja, gdy srednie grup sa
    // >= 5 dB od siebie, kazda grupa ma >= 8 % probek, a miedzy nimi jest wyrazny dolek (wygladzony rozklad ponizej
    // polowy mniejszego garbu). Prog drugiego ciecia = dno dolka (silniejszy nadajnik nad nim, slabszy pod nim).
    bool ookSplit(const uint32_t* h, int peak, int T, int& T2, int& T2off) {
        if (peak < 1 || T > 255 || T - peak < 16) return false;    // zakres < 8 dB: nie ma miejsca na dwa poziomy
        uint32_t tot = 0;
        double sum = 0;
        for (int c = peak; c < T; c++) {
            tot += h[c];
            sum += (double)c * h[c];
        }
        if (tot < 150) return false;                    // < ~1,2 ms sygnalu
        static float sm[256];
        for (int c = peak; c < T; c++) {
            uint32_t s = h[c] * 2;
            if (c > peak) s += h[c - 1];
            if (c + 1 < T) s += h[c + 1];
            sm[c] = s / 4.0f;
        }
        double bestV = 0, w0 = 0, s0 = 0, bm0 = 0, bm1 = 0;
        int bk = -1;
        for (int k = peak + 1; k < T; k++) {
            w0 += h[k - 1];
            s0 += (double)(k - 1) * h[k - 1];
            const double w1 = tot - w0;
            if (w0 < tot * 0.08 || w1 < tot * 0.08) continue;
            const double m0 = s0 / w0, m1 = (sum - s0) / w1;
            const double v = w0 * w1 * (m1 - m0) * (m1 - m0);
            if (v > bestV) {
                bestV = v;
                bk = k;
                bm0 = m0;
                bm1 = m1;
            }
        }
        if (bk < 0 || bm1 - bm0 < 10.0) return false;
        float g0 = 0, g1 = 0, dip = 1e9f;
        int dk = -1;
        for (int c = peak; c < bk; c++) if (sm[c] > g0) g0 = sm[c];
        for (int c = bk; c < T; c++) if (sm[c] > g1) g1 = sm[c];
        for (int c = (int)bm0 + 2; c <= (int)bm1 - 2; c++) {
            if (sm[c] < dip) {
                dip = sm[c];
                dk = c;
            }
        }
        if (dk < 0 || !(dip * 2.0f < (g0 < g1 ? g0 : g1))) return false;
        T2 = dk;
        const int hy = (int)((bm1 - dk) / 2);
        T2off = dk + (hy < 2 ? 2 : (hy > 6 ? 6 : hy));
        return true;
    }

    int ookPackagesAdaptive(uint32_t from, uint32_t to, int thr, int thrOff, double us, int best, int floorC) {
        const uint32_t nowMs = millis();                // 15.11 noc: koniec nagrania ~ teraz -> czas poczatku obszaru
        if (!ismAdaptive || floorC <= thr) {
            ismSliceTag = 0;
            ismPkgMs = nowMs - (uint32_t)((to - from) * us / 1000.0);
            return ookPackages(from, to, thr, thrOff, us, best);
        }
        // floorC = szum (kod RSSI: 2 kody = 1 dB, wiekszy = slabiej)
        static uint32_t hist[256];                      // rozklad kodow RSSI paczki (tylko zadanie nasluchu)
        static uint32_t srcSeq = 0;
        const uint32_t gapS = (uint32_t)(10000.0 / us);   // 10 ms w probkach
        const uint32_t preS = (uint32_t)(2000.0 / us);
        // poz: impulsy obszaru (poczatek, koniec, szczyt) do podzialu przy zmianie poziomu
        struct LvP { uint32_t s, e; uint8_t pk; };
        const int LVN = 1536;
        // 16.11 noc: tablica w PSRAM i tylko przy poz/ab - statyczna (18 KB RAM wewnetrznej) dawala zator dekodera
        // (proba kontrolna w tym samym eterze: v4s kolejka 1-4 ms / 100-110 rozpoznan na 3 min, v4u 26-64 s / 69-83)
        static LvP* lp = nullptr;
        const bool ab = ismLevelAB;
        bool lvl = ismLevelSplit || ab;
        if (lvl && !lp) lp = (LvP*)heap_caps_malloc(LVN * sizeof(LvP), MALLOC_CAP_SPIRAM);
        if (!lp) lvl = false;
        // jeden (pod)obszar: prog z jego szczytu, ciecie, kolizja -> drugie ciecie; var: 0 zwykly, 1 wariant B, 2 wariant A (ab)
        auto sliceOne = [&](uint32_t sa, uint32_t sb, int peak, uint32_t var) -> int {
            int T = (floorC + peak) / 2;
            const int tMax = ismTMin > 0 ? floorC - 2 * ismTMin : thr + 4;
            if (T > tMax) T = tMax;                       // slaba paczka: najwyzej 2 dB lagodniej niz wykrycie (tmin: X dB nad szumem)
            if (T < peak + 8) T = peak + 8;               // ... i zawsze co najmniej 4 dB ponizej szczytu
            srcSeq++;
            ismSliceTag = ((srcSeq & 0x0FFFFFFFu) << 1) | (var << 29);
            ismPkgMs = nowMs - (uint32_t)((to - sa) * us / 1000.0);
            int n = ookPackages(sa, sb, T, T + 6, us, peak);
            int T2 = 0, T2off = 0;
            if (ismCollide && ookSplit(hist, peak, T, T2, T2off)) {     // 15.11 noc: kolizja - drugie ciecie
                ismColN = ismColN + 1;
                ismSliceTag |= 1;
                n += ookPackages(sa, sb, T2, T2off, us, peak);
            }
            ismSliceTag = 0;
            return n;
        };
        int sent = 0;
        uint32_t i = from;
        while (i < to) {
            while (i < to && ookAt(i, from, to) >= (uint8_t)thr) i++;    // poczatek paczki
            if (i >= to) break;
            const uint32_t s0 = i;
            uint32_t lastOn = i;
            int peak = 255;
            bool on = true;
            int nlp = 0;
            bool open = lvl, ovf = false;
            if (lvl) {
                lp[0].s = s0;
                lp[0].pk = 255;
            }
            memset(hist, 0, sizeof(hist));
            for (; i < to; i++) {
                const uint8_t v = ookAt(i, from, to);
                hist[v]++;
                const bool now = on ? (v < thrOff) : (v < thr);
                if (now) {
                    lastOn = i;
                    if (v < peak) peak = v;
                }
                if (lvl) {
                    if (now) {
                        if (!open) {
                            if (nlp < LVN) {
                                lp[nlp].s = i;
                                lp[nlp].pk = v;
                                open = true;
                            } else ovf = true;
                        } else if (v < lp[nlp].pk) lp[nlp].pk = v;
                    } else if (open) {
                        lp[nlp].e = i;
                        nlp++;
                        open = false;
                    }
                }
                on = now;
                if (!now && i - lastOn > gapS) break;
                if ((i & 16383) == 0) ismSlideIdle();
            }
            if (lvl && open) {
                lp[nlp].e = lastOn + 1;
                nlp++;
            }
            const uint32_t a = s0 > from + preS ? s0 - preS : from;
            const uint32_t b = lastOn + gapS + 2 < to ? lastOn + gapS + 2 : to;
            // poz: ciecia tam, gdzie >= 16 kolejnych impulsow (>= 60 us) trzyma poziom >= 5 dB inny niz dotychczasowy
            uint32_t cuts[16];
            int nc = 0;
            if (lvl && !ovf && nlp >= 32) {
                const uint32_t minS = (uint32_t)(60.0 / us) + 1;
                int ref = -1, cs = -1, cn = 0, cref = 0;
                for (int j = 0; j < nlp && nc < 16; j++) {
                    if (lp[j].e - lp[j].s < minS) continue;
                    const int pk = lp[j].pk;
                    if (ref < 0) {
                        ref = pk;
                        continue;
                    }
                    if (abs(pk - ref) <= 10) {
                        ref = (3 * ref + pk + 2) / 4;
                        cs = -1;
                        cn = 0;
                        continue;
                    }
                    if (cs < 0 || abs(pk - cref) > 10) {
                        cs = j;
                        cn = 1;
                        cref = pk;
                    } else {
                        cn++;
                        cref = (3 * cref + pk + 2) / 4;
                    }
                    if (cn >= 16) {
                        const uint32_t c = cs > 0 ? (lp[cs - 1].e + lp[cs].s) / 2 : lp[cs].s;
                        if (c > a && c < b && (nc == 0 || c > cuts[nc - 1])) cuts[nc++] = c;
                        ref = cref;
                        cs = -1;
                        cn = 0;
                    }
                }
            }
            if (nc == 0) {
                sent += sliceOne(a, b, peak, 0);
            } else {
                ismLvlN = ismLvlN + 1;
                if (ab) {                                 // test w parach: najpierw jak bez podzialu (wariant A)
                    sent += sliceOne(a, b, peak, 2);
                    memset(hist, 0, sizeof(hist));
                }
                uint32_t sa = a;
                for (int c = 0; c <= nc; c++) {
                    const uint32_t sb = c < nc ? cuts[c] : b;
                    memset(hist, 0, sizeof(hist));
                    for (uint32_t q = sa; q < sb; q++) {
                        hist[ookAt(q, from, to)]++;
                        if ((q & 16383) == 0) ismSlideIdle();
                    }
                    int pk2 = 255;
                    for (int j = 0; j < nlp; j++)
                        if (lp[j].s >= sa && lp[j].s < sb && lp[j].pk < pk2) pk2 = lp[j].pk;
                    if (pk2 < 255) sent += sliceOne(sa, sb, pk2, ab ? 1 : 0);
                    sa = sb;
                }
            }
            i = b;
        }
        return sent;
    }

    // --- ekran DEKODER ISM

    struct IsmMsg {
        uint32_t ms;                    // ostatnio slyszany
        uint16_t cnt;                   // ile razy (powtorzenia tego samego urzadzenia laczone)
        int16_t  rssi;
        char     key[56];               // model|id|kanal
        char     l1[54];                // model, id, kanal
        char     l2[54];                // wartosci
        char     json[480];             // wszystkie pola (szczegoly)
        // POGODA (P): wartosci i historia z kolejnych ramek
        uint8_t  wx;                    // bity: 1 temperatura, 2 wilgotnosc, 4 wiatr, 8 opad, 16 cisnienie
        int8_t   bat;                   // -1 brak informacji, 0 slaba, 1 OK
        float    temp, hum, windAvg, windMax, windDir, rain, press;
        uint8_t  hn;                    // punkty historii (co najmniej 20 s odstepu)
        float    hT[48], hH[48];
        uint32_t hMs[48];
    };

    // 17.11 (uzytkownik: "rozszerzenie pamieci stacji na dekoderze ism"): 500 urzadzen w PSRAM (500 x 1264 B = 632 KB);
    // w pliku 150 najswiezszych w calosci, starsze bez JSON i wykresu (~210 B) - plik ~145 KB, nie ~240 KB
    const int       ISM_N       = 500;
    const int       ISM_FULL    = 150;
    IsmMsg*         ismMsgs     = nullptr;          // PSRAM, najnowszy pierwszy
    int             ismCount    = 0;
    int             ismSel      = 0, ismTop = 0;
    bool            ismDirty    = false;            // 15.11: lista zmieniona od ostatniego zapisu /ism.bin
    bool            ismDetail   = false;
    bool            ismFromMenu = false;            // wejscie spoza WIDMO (Dodatki albo skrot T na ekranie glownym)
    int             ismBackMenu = 0;                // dokad po Q: 68 = Dodatki, 0 = ekran glowny
    uint32_t        ismHz       = 433920000UL;
    const uint8_t   ISM_BW_N    = 5;
    const float     ISM_BW[ISM_BW_N] = {117.3f, 156.2f, 234.3f, 312.0f, 467.0f};
    uint8_t         ismBwIdx    = 2;
    int             ismTrigDb   = 10;
    float           ismFloor    = 0;                // kod RSSI szumu (wiekszy = slabiej, 2 kody = 1 dB), 0 = nie zmierzony
    uint32_t        ismSignals  = 0, ismDecodedN = 0, ismUnknownN = 0;
    char            ismUnk[96]  = "";
    uint32_t        ismUnkMs    = 0;
    const uint32_t  ISM_PRESET[4] = {433920000UL, 433420000UL, 868300000UL, 315000000UL};
    // SKAN (15.11, uzytkownik: "daj tryb skan"): cale pasmo 433,05-434,79 MHz = okna po 467 kHz co 460 kHz, po 10 ms
    // kazde; sygnal = nagranie w tym oknie do konca nadawania. Czujniki powtarzaja ramke 3-12 razy w ~1 s, wiec pierwsze
    // powtorzenie moze przepasc, nastepne sie dekoduja. Szum osobno dla kazdego okna. Pierwsza wersja (4 okna
    // 433,28/433,70/434,13/434,56) miala 433,92 NA KRAWEDZI dwoch okien (filtr tlumi) -> polowa urzadzen; teraz 433,92
    // w srodku okna i 2 razy w cyklu (tam nadaje wiekszosc), 433,42 prawie w srodku okna 433,46. Cykl 6 x 10 ms.
    bool            ismScan     = false;
    // 15.11 wieczor (t58: 3334 z 3402 rozpoznanych na 433,92; t61: lapane 65 % nadan znanych czujnikow, okna boczne
    // nagrywaly smieci po ~0,3/s kazde): 433,92 przez 3/4 czasu (6 z 8 okien), w pozostalych 2 boczne po kolei
    // (kazde co 160 ms - urzadzenie nadajace ~1 s dalej trafione), nagranie bocznego najwyzej 150 ms
    const uint8_t   ISM_SCAN_N  = 16;                   // 15.11 noc: cykl 16, okno boczne co ismSideEvery (2/4/8/16)
    const uint8_t   ISM_SIDE_N  = 4;
    const uint32_t  ISM_SIDE_HZ[ISM_SIDE_N] = {433000000UL, 433460000UL, 434380000UL, 434840000UL};
    const uint8_t   ISM_FREQ_N  = 1 + ISM_SIDE_N;      // szum i trafienia: 0 = 433,92, 1-4 = boczne
    uint8_t         ismSideIdx  = 0;
    uint8_t         ismScanIdx  = 0;
    volatile uint32_t ismScanSteps = 0;             // 15.11: kroki SKAN (suwak w dolnym pasku rusza sie, gdy rosna)
    // 15.11 (uzytkownik: "pasek skanu nadal ma zaciecia"): suwak prowadzi w calosci ZADANIE NASLUCHU (rdzen 0), co
    // 40 ms: w czuwaniu od razu, w nagraniu w przerwie sygnalu > 2,5 ms, poza probkowaniem z wlasnym wzieciem szyny.
    // Petla glowna (rysowanie listy ~35 ms, wpisy, zapis) go nie zatrzymuje; pelny obraz idzie paskami po 40 wierszy.
    volatile bool   ismSlideOn  = false;            // suwak widoczny (SKAN, lista, ekran wlaczony) - ustawia petla
    // 15.11 (uzytkownik: "zostaja duchy", bledy rysowania w dolnym pasku): suwak w buforze rysuja dwa zadania - petla
    // (czyszczenie ekranu, dolny pasek) i nasluch (klatki). Blokada: nasluch rysuje + wysyla tylko z nia (gdy zajeta,
    // probuje za ~2 ms), petla bierze ja na czyszczenie ekranu i dolny pasek, a wylacza suwak (inny widok) pod nia.
    SemaphoreHandle_t ismSlideLock = nullptr;
    volatile bool   ismDrawing  = false;            // petla rysuje caly obraz ISM (nasluch nie rusza wtedy suwaka)
    volatile uint32_t ismSlideMs = 0;               // ostatnia klatka
    volatile uint32_t ismSlidePh = 0;              // 32 b: 8 b przekrecal sie co ~10 s = skok znacznika
    volatile uint32_t ismSlideN = 0, ismSlideLate = 0, ismSlideMaxGap = 0;     // klatki, przerwy > 80 ms, najdluzsza
    volatile uint32_t ismSlideLateW[4] = {0, 0, 0, 0};  // gdzie wznowil po przerwie: czuwanie / nagranie / - / obrobka
    int             ismSlideX   = -1;               // x znacznika ostatnio wyslany na ekran (-1 = nieznany)
    bool            ismAskClear = false;            // 15.11: K = pytanie jak na mapie APRS (ENTER tak, Backspace nie)
    float           ismFloorW[ISM_FREQ_N] = {0, 0, 0, 0, 0};
    uint32_t        ismScanHits[ISM_FREQ_N] = {0, 0, 0, 0, 0};
    uint32_t        ismBoostMs = 0;                     // 15.11: petla na priorytecie 2 po klawiszu (dekodery maja 1)

    // z zadania dekodera rtl_433 (inny watek): wyniki JSON i opisy nieznanych sygnalow
    portMUX_TYPE        ismMux = portMUX_INITIALIZER_UNLOCKED;
    char                ismQ[4][600];
    volatile uint8_t    ismQh = 0, ismQt = 0;
    char                ismUq[4][96];
    volatile uint8_t    ismUh = 0, ismUt = 0;
    volatile unsigned   ismLastDec = 0;

    uint32_t            ismColSrc = 0xFFFFFFFFu, ismColH[8];
    uint8_t             ismColNH = 0;

    void ismJsonCb(char* m) {
        // 15.11 noc: drugie ciecie (kolizja) - ramka taka jak z pierwszego ciecia tej samej paczki = duplikat, pomijana.
        // Skrot z danych urzadzenia (przed "protocol": dalej sa czas i dlugosc paczki, rozne w obu cieciach).
        const unsigned tag = rtl433RawTag;
        if (((tag >> 29) & 3) == 1) return;             // ab: wariant B tylko w #RAW (lista jak bez podzialu)
        if (tag) {
            const char* e = strstr(m, "\"protocol\"");
            uint32_t h = 2166136261u;
            for (const char* q = m; *q && q != e; q++) h = (h ^ (uint8_t)*q) * 16777619u;
            if ((tag >> 1) != ismColSrc) {
                ismColSrc = tag >> 1;
                ismColNH = 0;
            }
            if (!(tag & 1)) {
                if (ismColNH < 8) ismColH[ismColNH++] = h;
            } else {
                for (uint8_t i = 0; i < ismColNH; i++) {
                    if (ismColH[i] == h) {
                        ismColDup = ismColDup + 1;
                        return;
                    }
                }
                ismColGain = ismColGain + 1;
                if (ismColNH < 8) ismColH[ismColNH++] = h;
            }
        }
        uint8_t n = (ismQh + 1) & 3;
        if (n == ismQt) return;                         // kolejka pelna
        strncpy(ismQ[ismQh], m, sizeof(ismQ[0]) - 1);
        ismQ[ismQh][sizeof(ismQ[0]) - 1] = 0;
        portENTER_CRITICAL(&ismMux);
        ismQh = n;
        portEXIT_CRITICAL(&ismMux);
    }

    #ifdef DEV_DIAG
    bool ismRawDump = false;                            // 15.11: #ISMRAW 1 = surowe impulsy paczek na USB (analiza)
                                                        // flaga: 1 rozpoznana, 0 nieznana, 2 zaklocenie (odrzucona)

    void diagFskTest(const String& hex) {               // 17.11 #FSKT hex: ramka Fine Offset do dekoderow (bez radia)
        uint8_t b[64];
        int n = 0;
        for (unsigned i = 0; i + 1 < hex.length() && n < 64; i += 2) {
            while (i < hex.length() && hex[i] == ' ') i++;
            if (i + 1 >= hex.length()) break;
            b[n++] = (uint8_t)strtol(hex.substring(i, i + 2).c_str(), nullptr, 16);
        }
        const int ev = rtlFskDecode(b, n, -70, ISM_FSK_HZ);
        Serial.printf("#FSKT bajtow %d, zdarzen %d\n", n, ev);
    }

    // 17.11 (uzytkownik: "teraz fm"): proby nadawania FM, #FMTX hz ton dewiacja s moc [tryb p1 p2 p3]. Tylko w WIDMIE
    // (radio odlaczone od APRS), 430-440 MHz, moc <= 0 dBm.
    //  tryb 0: SetRfFrequency (0x86) co p1 us (125) - sposob QOkka-DSP SP8ESA (SX1280). Pomiar RSP1B 17.11: KAZDA
    //          komenda (nawet z ta sama czestotliwoscia) zrywa PLL na ~38 us (= czas BUSY): amplituda spada do 80 %,
    //          skoki fazy +-100 kHz -> prazki 8/16/24 kHz, SINAD ~0 dB przy dewiacji 2,5 kHz. Nie do uzytku.
    //  tryb 1: to samo, ale zapis rejestrow czestotliwosci 0x088B-0x088E (WriteRegister) zamiast komendy.
    //  tryb 2: modulator GFSK + strumien PDM (sigma-delta 2. rzedu) w jednym "nieskonczonym" pakiecie: bufor 256 B jako
    //          pierscien dopelniany w locie, rejestr dlugosci pakietu 0x06BB stale przesuwany (nota Semtech AN1200.53;
    //          dla odbioru opisane w esphome-components PR 454). p1 = kb/s (200), p2 = dewiacja modulatora Hz (5000),
    //          p3 = filtr Gaussa BT x10 (5; 0 = bez). Symulacja 17.11: 200 kb/s, 5 kHz, BT 0,5 -> SINAD 57 dB.
    extern volatile bool ismRun;

    inline void fmRaw(const uint8_t* tx, uint8_t* rx, int n) {
        while (gpio_get_level((gpio_num_t)RADIO_BUSY_PIN)) {}
        GPIO.out_w1tc = (1UL << RADIO_CS_PIN);
        SPI.transferBytes(tx, rx, n);
        GPIO.out_w1ts = (1UL << RADIO_CS_PIN);
    }

    void fmReadRegs(uint16_t a, uint8_t* out, int n) {     // ReadRegister z autoinkrementacja adresu, porcje po 32
        uint8_t tx[36], rx[36];
        while (n > 0) {
            const int k = n > 32 ? 32 : n;
            memset(tx, 0, sizeof tx);
            tx[0] = 0x1D;
            tx[1] = (uint8_t)(a >> 8);
            tx[2] = (uint8_t)a;
            fmRaw(tx, rx, 4 + k);
            memcpy(out, rx + 4, k);
            out += k;
            a += k;
            n -= k;
        }
    }

    bool fmCanRun(const char* tag) {
        if (!active || !radioOk || ismRun) {
            Serial.printf("%s tylko w WIDMIE bez nasluchu ISM (W na ekranie glownym)\n", tag);
            return false;
        }
        return true;
    }

    void fmRestore(uint32_t hz) {                   // pelny powrot radia do WIDMA (po zmianie modulacji i pakietu)
        const float raw = bwRaw;
        const uint16_t su = settleUs;
        radio.standby();
        radioInit(hz);
        if (raw > 0) {
            bwRaw = raw;
            applyBw(raw, su);
        }
    }

    uint8_t fmBwCode(int khz) {                     // pasmo odbioru GFSK (kHz) -> kod SX126x (najblizsze >=)
        static const uint16_t bw10[21] = {48, 58, 73, 97, 117, 146, 195, 234, 293, 390, 469, 586, 782, 938, 1173, 1562,
                                          1872, 2343, 3120, 3736, 4670};
        static const uint8_t code[21] = {0x1F, 0x17, 0x0F, 0x1E, 0x16, 0x0E, 0x1D, 0x15, 0x0D, 0x1C, 0x14, 0x0C, 0x1B,
                                         0x13, 0x0B, 0x1A, 0x12, 0x0A, 0x19, 0x11, 0x09};
        for (int i = 0; i < 21; i++)
            if (bw10[i] >= khz * 10) return code[i];
        return 0x09;
    }

    float   fmSin[1024];
    bool    fmSinOk = false;
    struct FmPdm { uint32_t ph, inc; float amp, v1, v2, y; };

    inline uint8_t fmPdmByte(FmPdm& s) {            // 8 bitow sigma-delta 2. rzedu (MSB pierwszy jak w pakiecie)
        uint8_t b = 0;
        for (int k = 0; k < 8; k++) {
            const float x = s.amp * fmSin[s.ph >> 22];
            s.ph += s.inc;
            s.v1 += x - s.y;
            s.v2 += s.v1 - s.y;
            s.y = s.v2 >= 0 ? 1.0f : -1.0f;
            b = (uint8_t)((b << 1) | (s.y > 0 ? 1 : 0));
        }
        return b;
    }

    void fmTxStep(uint32_t hz, int tone, int dev, int sec, int mode, int periodUs) {
        const uint32_t f0 = frfOf(hz);
        radio.transmitDirect(f0);
        const float k = (float)dev * 33554432.0f / 32000000.0f;     // kroki FRF na odchylke (1,048576 / Hz)
        uint32_t n = 0, sumUs = 0, maxUs = 0, late = 0, busyMax = 0;
        uint8_t rb[4] = {0, 0, 0, 0}, rb2[4] = {0, 0, 0, 0};
        SPI.beginTransaction(SPISettings(16000000, MSBFIRST, SPI_MODE0));
        if (mode == 1) fmReadRegs(0x088B, rb, 4);
        const uint32_t t0 = micros();
        uint32_t next = t0;
        while ((uint32_t)(micros() - t0) < (uint32_t)sec * 1000000UL) {
            const uint32_t tn = micros();
            if ((int32_t)(tn - next) < 0) continue;
            next += periodUs;
            const float ph = 6.2831853f * (float)tone * (float)(tn - t0) * 1e-6f;
            const uint32_t frf = f0 + (int32_t)lroundf(k * sinf(ph));
            const uint32_t a = micros();
            if (mode == 1) {
                const uint8_t tx[7] = {0x0D, 0x08, 0x8B, (uint8_t)(frf >> 24), (uint8_t)(frf >> 16), (uint8_t)(frf >> 8),
                                       (uint8_t)frf};
                fmRaw(tx, nullptr, 7);
            } else {
                const uint8_t tx[5] = {0x86, (uint8_t)(frf >> 24), (uint8_t)(frf >> 16), (uint8_t)(frf >> 8), (uint8_t)frf};
                fmRaw(tx, nullptr, 5);
            }
            const uint32_t b = micros();
            while (gpio_get_level((gpio_num_t)RADIO_BUSY_PIN)) {}
            const uint32_t c = micros();
            if (c - b > busyMax) busyMax = c - b;
            const uint32_t d = c - a;
            sumUs += d;
            if (d > maxUs) maxUs = d;
            n++;
            if (n == 3 && mode == 1) fmReadRegs(0x088B, rb2, 4);
            if ((int32_t)(micros() - next) > 0) late++;
        }
        SPI.endTransaction();
        radio.standby();
        Serial.printf("#FMTX tryb %d: %u zmian w %d s (co %d us), zmiana srednio %u us, max %u us, BUSY max %u us, "
                      "spoznionych %u\n", mode, (unsigned)n, sec, periodUs, (unsigned)(n ? sumUs / n : 0),
                      (unsigned)maxUs, (unsigned)busyMax, (unsigned)late);
        if (mode == 1)
            Serial.printf("#FMTX rejestr 088B: przed %02X%02X%02X%02X, po 3. zapisie %02X%02X%02X%02X, FRF nosnej %08X\n",
                          rb[0], rb[1], rb[2], rb[3], rb2[0], rb2[1], rb2[2], rb2[3], (unsigned)f0);
    }

    void fmTxPdm(uint32_t hz, int tone, int dev, int sec, int kbps, int fdevHz, int bt10) {
        if (!fmSinOk) {
            for (int i = 0; i < 1024; i++) fmSin[i] = sinf(6.2831853f * (float)i / 1024.0f);
            fmSinOk = true;
        }
        const uint32_t brReg = (uint32_t)(1024000000ULL / ((uint32_t)kbps * 1000UL));     // 32 * 32 MHz / (b/s)
        const float    R     = 1024000000.0f / (float)brReg;
        const uint32_t fdReg = (uint32_t)(((uint64_t)fdevHz << 25) / 32000000ULL);
        const uint8_t  shp   = bt10 == 3 ? 0x08 : bt10 == 5 ? 0x09 : bt10 == 7 ? 0x0A : bt10 == 10 ? 0x0B : 0x00;
        FmPdm s = {0, (uint32_t)((double)tone * 4294967296.0 / (double)R), (float)dev / (float)fdevHz, 0, 0, 1.0f};
        radio.setRfFrequency(frfOf(hz));
        SPI.beginTransaction(SPISettings(16000000, MSBFIRST, SPI_MODE0));
        const uint8_t cMod[9] = {0x8B, (uint8_t)(brReg >> 16), (uint8_t)(brReg >> 8), (uint8_t)brReg, shp, 0x09,
                                 (uint8_t)(fdReg >> 16), (uint8_t)(fdReg >> 8), (uint8_t)fdReg};
        fmRaw(cMod, nullptr, 9);
        // preambula 8 bitow, wykrywanie preambuly wyl., bez slowa synchr., bez adresu, staly rozmiar 255, bez CRC i bielenia
        const uint8_t cPkt[10] = {0x8C, 0x00, 0x08, 0x00, 0x00, 0x00, 0x00, 0xFF, 0x01, 0x00};
        fmRaw(cPkt, nullptr, 10);
        const uint8_t cBase[3] = {0x8F, 0x00, 0x00};
        fmRaw(cBase, nullptr, 3);
        uint8_t wb[2 + 64];
        wb[0] = 0x0E;
        for (int o = 0; o < 256; o += 64) {         // caly bufor przed startem
            wb[1] = (uint8_t)o;
            for (int i = 0; i < 64; i++) wb[2 + i] = fmPdmByte(s);
            fmRaw(wb, nullptr, 66);
        }
        uint32_t W = 256;                           // bajtow strumienia wpisanych do bufora
        const uint8_t cClr[3] = {0x02, 0xFF, 0xFF};
        fmRaw(cClr, nullptr, 3);
        const uint8_t cTx[4] = {0x83, 0x00, 0x00, 0x00};
        fmRaw(cTx, nullptr, 4);
        const uint32_t t0 = micros();
        const float bpu = R * 1e-6f;                // bitow na us
        int32_t minAhead = 100000, maxLoop = 0, txDoneUs = -1, est = 0;
        uint32_t loops = 0, lastT = t0, lastIrq = t0;
        uint8_t snap[6][8];
        int32_t snapEst[6];
        int snapN = 0;
        uint8_t lenRb = 0, lenWr = 0;
        while ((uint32_t)(micros() - t0) < (uint32_t)sec * 1000000UL) {
            const uint32_t now = micros();
            if (loops && (int32_t)(now - lastT) > maxLoop) maxLoop = (int32_t)(now - lastT);
            lastT = now;
            loops++;
            est = (int32_t)((((float)(now - t0) - 250.0f) * bpu - 8.0f) / 8.0f);   // bajty pakietu juz wyslane (szac.)
            if (est < 0) est = 0;
            const uint8_t cLen[4] = {0x0D, 0x06, 0xBB, (uint8_t)(est - 64)};       // licznik nigdy nie dogoni dlugosci
            fmRaw(cLen, nullptr, 4);
            if (loops == 10) {
                fmReadRegs(0x06BB, &lenRb, 1);
                lenWr = cLen[3];
            }
            const int32_t ahead = (int32_t)W - est;
            if (ahead < minAhead) minAhead = ahead;
            const uint32_t target = (uint32_t)est + 224;
            while (W < target) {
                int n = (int)(target - W);
                if (n > 64) n = 64;
                const int room = 256 - (int)(W & 0xFF);
                if (n > room) n = room;
                wb[1] = (uint8_t)(W & 0xFF);
                for (int i = 0; i < n; i++) wb[2 + i] = fmPdmByte(s);
                fmRaw(wb, nullptr, 2 + n);
                W += n;
            }
            if (snapN < 6 && (int32_t)(now - t0) >= 1000 + 500 * snapN) {
                fmReadRegs(0x0800, snap[snapN], 8);
                snapEst[snapN++] = est;
            }
            if ((int32_t)(now - lastIrq) > 20000) {
                lastIrq = now;
                const uint8_t q[4] = {0x12, 0, 0, 0};
                uint8_t r[4];
                fmRaw(q, r, 4);
                if (r[3] & 0x01) {                  // TxDone: pakiet sie skonczyl mimo przesuwania dlugosci
                    txDoneUs = (int32_t)(now - t0);
                    break;
                }
            }
        }
        const uint8_t cSb[2] = {0x80, 0x01};
        fmRaw(cSb, nullptr, 2);
        SPI.endTransaction();
        Serial.printf("#FMTX tryb 2: %.0f b/s, dewiacja modulatora %d Hz, BT %d/10, petli %u, najdluzsza %d us, zapas min %d B, "
                      "wyslano ~%d B, 0x06BB odczyt %02X (zapis %02X), %s\n", R, fdevHz, bt10, (unsigned)loops, (int)maxLoop,
                      (int)minAhead, (int)est, lenRb, lenWr, txDoneUs >= 0 ? "TxDone - pakiet sie skonczyl" : "bez TxDone");
        for (int i = 0; i < snapN; i++) {
            Serial.printf("#FMTXR %.1f ms szac. %d B (%02X):", 1.0f + 0.5f * (float)i, (int)snapEst[i], (unsigned)(snapEst[i] & 0xFF));
            for (int j = 0; j < 8; j++) Serial.printf(" %02X", snap[i][j]);
            Serial.print("\n");
        }
        if (txDoneUs >= 0) Serial.printf("#FMTX TxDone po %d us\n", (int)txDoneUs);
    }

    void diagFmTx(uint32_t hz, int tone, int dev, int sec, int pwr, int mode, int p1, int p2, int p3) {
        if (!fmCanRun("#FMTX")) return;
        if (hz < 430000000UL || hz > 440000000UL || sec < 1 || sec > 10 || pwr > 0 || mode < 0 || mode > 2) {
            Serial.print("#FMTX tylko 430-440 MHz, 1-10 s, moc <= 0 dBm, tryb 0-2\n");
            return;
        }
        const uint32_t prev = tunedHz ? tunedHz : hz;
        radio.standby();
        radio.setOutputPower(pwr < -9 ? -9 : pwr);
        if (mode == 2) {
            const int kbps = p1 > 0 ? p1 : 200, fd = p2 > 0 ? p2 : 5000, bt = p3 >= 0 ? p3 : 5;
            if (kbps < 20 || kbps > 300 || fd < 600 || fd > 50000 || dev * 10 > fd * 8) {
                Serial.print("#FMTX tryb 2: 20-300 kb/s, dewiacja modulatora 600-50000 Hz, dewiacja <= 0,8 modulatora\n");
                fmRestore(prev);
                return;
            }
            fmTxPdm(hz, tone, dev, sec, kbps, fd, bt);
            fmRestore(prev);
        } else {
            fmTxStep(hz, tone, dev, sec, mode, p1 >= 20 ? p1 : 125);
            tuneTo(prev);                           // z powrotem odbior WIDMA
        }
    }

    // 17.11: ktore rejestry zmienia SetRfFrequency w czasie nadawania (CW -9 dBm): #FRDIFF hz1 hz2 adres_hex ile
    void diagRegDiff(uint32_t hz1, uint32_t hz2, uint16_t addr, int len) {
        if (!fmCanRun("#FRDIFF")) return;
        if (hz1 < 430000000UL || hz1 > 440000000UL || hz2 < 430000000UL || hz2 > 440000000UL || len < 1 || len > 512) {
            Serial.print("#FRDIFF tylko 430-440 MHz, 1-512 rejestrow\n");
            return;
        }
        static uint8_t A[512], A2[512], B[512];
        const uint32_t prev = tunedHz ? tunedHz : hz1;
        radio.standby();
        radio.setOutputPower(-9);
        radio.transmitDirect(frfOf(hz1));
        delay(3);
        SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
        fmReadRegs(addr, A, len);
        fmReadRegs(addr, A2, len);
        const uint32_t f2 = frfOf(hz2);
        const uint8_t c[5] = {0x86, (uint8_t)(f2 >> 24), (uint8_t)(f2 >> 16), (uint8_t)(f2 >> 8), (uint8_t)f2};
        fmRaw(c, nullptr, 5);
        while (gpio_get_level((gpio_num_t)RADIO_BUSY_PIN)) {}
        delayMicroseconds(300);
        fmReadRegs(addr, B, len);
        SPI.endTransaction();
        radio.standby();
        tuneTo(prev);
        int vol = 0, ch = 0;
        Serial.printf("#FRDIFF FRF %08X -> %08X, rejestry %04X-%04X:", (unsigned)frfOf(hz1), (unsigned)f2, addr,
                      addr + len - 1);
        for (int i = 0; i < len; i++) {
            if (A[i] != A2[i]) {
                vol++;
                continue;
            }
            if (A[i] != B[i]) {
                ch++;
                Serial.printf(" %04X:%02X>%02X", addr + i, A[i], B[i]);
            }
        }
        Serial.printf("\n#FRDIFF zmienionych %d, zmiennych samoistnie %d\n", ch, vol);
    }

    void diagRegRead(uint16_t addr, int len) {      // 17.11 #FREG adres_hex ile (do 64)
        if (!fmCanRun("#FREG")) return;
        if (len < 1 || len > 64) len = 16;
        uint8_t b[64];
        SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
        fmReadRegs(addr, b, len);
        SPI.endTransaction();
        Serial.printf("#FREG %04X:", addr);
        for (int i = 0; i < len; i++) Serial.printf(" %02X", b[i]);
        Serial.print("\n");
    }

    // 17.11 FM odbior - proby, #FMRX hz tryb ms p1 p2: nagranie do PSRAM i zrzut na USB (#FMRXD hex) do analizy na PC.
    //  tryb 0: zbocze filtra - RSSI (GetRssiInst, szybkie odswiezanie 0x089B = 0) co p2 us (40), filtr p1 = numer
    //          z BW_TAB (4 = 11,7 kHz); nosna ma lezec na zboczu filtra - hz wybiera sie obok nadajnika
    //  tryb 1: demodulator GFSK jako 1-bitowy detektor (znak odchylki czestotliwosci): pakiet bez wykrywania preambuly
    //          i bez slowa synchr., "nieskonczony" jak w nadawaniu (0x06BB tuz za wskaznikiem zapisu 0x0803),
    //          p1 = kb/s (32), p2 = pasmo kHz (20)
    void diagFmRx(uint32_t hz, int mode, int ms, int p1, int p2) {
        if (!fmCanRun("#FMRX")) return;
        if (hz < 150000000UL || hz > 960000000UL || ms < 10 || ms > 4000 || mode < 0 || mode > 1) {
            Serial.print("#FMRX 150-960 MHz, 10-4000 ms, tryb 0-1\n");
            return;
        }
        const uint32_t prev = tunedHz ? tunedHz : hz;
        uint32_t n = 0;
        uint8_t* buf = nullptr;
        if (mode == 0) {
            const int per = p2 >= 8 ? p2 : 40;
            const int bi = (p1 >= 0 && p1 < BW_N) ? p1 : 4;
            const uint32_t cap = (uint32_t)ms * 1000UL / (uint32_t)per;
            buf = (uint8_t*)heap_caps_malloc(cap, MALLOC_CAP_SPIRAM);
            if (!buf) {
                Serial.print("#FMRX brak pamieci\n");
                return;
            }
            radio.standby();
            radio.setRxBandwidth(BW_TAB[bi]);
            tuneTo(hz);
            delay(5);
            SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
            const uint8_t r89b = ookReadReg(0x089B);
            ookWriteReg(0x089B, 0);
            const uint32_t t0 = micros();
            uint32_t next = t0;
            while (n < cap) {
                if ((int32_t)(micros() - next) < 0) continue;
                next += per;
                buf[n++] = ookRssiRaw();
            }
            const uint32_t el = micros() - t0;
            ookWriteReg(0x089B, r89b);
            SPI.endTransaction();
            radio.standby();
            radio.setRxBandwidth(bwRaw > 0 ? bwRaw : BW_TAB[bwIdx]);
            tuneTo(prev);
            Serial.printf("#FMRX tryb 0: %u probek RSSI co %d us (%u us), filtr %.1f kHz, RSSI = -wartosc/2 dBm\n",
                          (unsigned)n, per, (unsigned)el, BW_TAB[bi]);
        } else {
            const int kbps = (p1 > 0 && p1 <= 300) ? p1 : 32;
            const int bwk = p2 > 0 ? p2 : 20;
            const uint32_t cap = (uint32_t)ms * (uint32_t)kbps / 8UL + 128;
            buf = (uint8_t*)heap_caps_malloc(cap, MALLOC_CAP_SPIRAM);
            if (!buf) {
                Serial.print("#FMRX brak pamieci\n");
                return;
            }
            const uint32_t brReg = (uint32_t)(1024000000ULL / ((uint32_t)kbps * 1000UL));
            const uint32_t fdReg = (uint32_t)((2500ULL << 25) / 32000000ULL);
            const uint8_t bwc = fmBwCode(bwk);
            radio.standby();
            radio.setRfFrequency(frfOf(hz));
            SPI.beginTransaction(SPISettings(16000000, MSBFIRST, SPI_MODE0));
            const uint8_t cMod[9] = {0x8B, (uint8_t)(brReg >> 16), (uint8_t)(brReg >> 8), (uint8_t)brReg, 0x00, bwc,
                                     (uint8_t)(fdReg >> 16), (uint8_t)(fdReg >> 8), (uint8_t)fdReg};
            fmRaw(cMod, nullptr, 9);
            const uint8_t cPkt[10] = {0x8C, 0x00, 0x08, 0x00, 0x00, 0x00, 0x00, 0xFF, 0x01, 0x00};
            fmRaw(cPkt, nullptr, 10);
            const uint8_t cBase[3] = {0x8F, 0x00, 0x00};
            fmRaw(cBase, nullptr, 3);
            const uint8_t cClr[3] = {0x02, 0xFF, 0xFF};
            fmRaw(cClr, nullptr, 3);
            const uint8_t cRx[4] = {0x82, 0xFF, 0xFF, 0xFF};
            fmRaw(cRx, nullptr, 4);
            const uint32_t t0 = micros();
            uint32_t rd = 0, polls = 0;
            int32_t firstUs = -1;
            const uint32_t tEnd = (uint32_t)ms * 1000UL + 300000UL;
            uint8_t tx[64], rx[64];
            while (n + 64 < cap && (uint32_t)(micros() - t0) < tEnd) {
                uint8_t wp = 0;
                fmReadRegs(0x0803, &wp, 1);
                const uint8_t cLen[4] = {0x0D, 0x06, 0xBB, (uint8_t)(wp - 1)};
                fmRaw(cLen, nullptr, 4);
                polls++;
                const uint8_t avail = (uint8_t)(wp - (uint8_t)rd);
                if (!avail) continue;
                if (firstUs < 0) firstUs = (int32_t)(micros() - t0);
                int k = avail;
                const int room = 256 - (int)(rd & 0xFF);
                if (k > room) k = room;
                if (k > 60) k = 60;
                memset(tx, 0, sizeof tx);
                tx[0] = 0x1E;
                tx[1] = (uint8_t)rd;
                fmRaw(tx, rx, 3 + k);
                memcpy(buf + n, rx + 3, k);
                n += k;
                rd += k;
            }
            const uint32_t el = micros() - t0;
            const uint8_t cSb[2] = {0x80, 0x01};
            fmRaw(cSb, nullptr, 2);
            SPI.endTransaction();
            fmRestore(prev);
            Serial.printf("#FMRX tryb 1: %u B w %u us (%d kb/s = %u B/s), pierwszy bajt po %d us, odczytow wskaznika %u\n",
                          (unsigned)n, (unsigned)el, kbps, (unsigned)(kbps * 125), (int)firstUs, (unsigned)polls);
        }
        char line[8 + 128 + 2];
        for (uint32_t i = 0; i < n; i += 64) {
            const uint32_t k = n - i < 64 ? n - i : 64;
            int p = sprintf(line, "#FMRXD ");
            for (uint32_t j = 0; j < k; j++) p += sprintf(line + p, "%02X", buf[i + j]);
            line[p++] = '\n';
            line[p] = 0;
            Serial.print(line);
        }
        Serial.printf("#FMRX koniec %u\n", (unsigned)n);
        free(buf);
    }

    void ismTune();
    void diagIsmSet(const char* name, int v) {          // 15.11 noc: przelaczniki A/B czulosci (wersja testowa)
        if (!strcmp(name, "trg")) ismTrigLeaky = v != 0;
        else if (!strcmp(name, "wyg")) ismSmooth = v != 0;
        else if (!strcmp(name, "tmin")) ismTMin = v < 0 ? 0 : (v > 15 ? 15 : v);
        else if (!strcmp(name, "bok")) ismSideEvery = (v == 2 || v == 4 || v == 8 || v == 16) ? (uint8_t)v : 16;
        else if (!strcmp(name, "poz")) ismLevelSplit = v != 0;
        else if (!strcmp(name, "ab")) ismLevelAB = v != 0;
        else if (!strcmp(name, "hz") && active && screen == SCR_ISM && !ismFsk) {     // 17.11: dowolna czestotliwosc (brzegi)
            ismScan = false;
            ismHz   = (uint32_t)v;
            ismTune();
        } else if (!strcmp(name, "bw") && active && screen == SCR_ISM && !ismFsk && v >= 0 && v <= 4) {
            ismBwIdx = (uint8_t)v;
            ismTune();
        }
        else {
            Serial.printf("#ISMSET ? %s\n", name);
            return;
        }
        Serial.printf("#ISMSET %s %d\n", name, v);
    }

    void diagIsmSlideSafe(int on) {
        ismSlideSafe = on != 0;
        Serial.printf("#ISMSUW %d\n", ismSlideSafe ? 1 : 0);
    }

    void diagIsmCollide(int on) {
        ismCollide = on != 0;
        Serial.printf("#ISMKOL %d\n", ismCollide ? 1 : 0);
    }

    void diagIsmAdaptive(int on) {
        ismAdaptive = on != 0;
        Serial.printf("#ISMADT %d\n", ismAdaptive ? 1 : 0);
    }

    void diagIsmGlitch(int us) {
        if (us >= 20 && us <= 300) ismGlitchUs = us;
        Serial.printf("#ISMGL %d\n", (int)ismGlitchUs);
    }

    void diagIsmRaw(bool on) {
        ismRawDump = on;
        Serial.printf("#ISMRAW %d\n", on ? 1 : 0);
    }

    void diagRtlProf() {
        if (rtlReady) rtlProfDump();
        else Serial.print("#RTLPROF dekodery niegotowe\n");
    }

    void diagRtlBench() {
        if (rtlReady) rtlBenchReq = 1;
        else Serial.print("#RTLBENCH dekodery niegotowe\n");
    }
    #endif

    // 15.11 (uzytkownik: "te rowne impulsy trzeba dekodowac"): rtl_433 nie zna -> wlasny dekoder "Kod" dla rownych
    // ramek PWM / PPM powtarzanych w paczce (piloty, dzwonki, bramy, czujniki bez dekodera). Wiersz = bity miedzy
    // impulsem / przerwa synchronizacji; bity jak w rtl_433 (PWM: krotki impuls = 1, PPM: dluga przerwa = 1).
    // Wiersz >= 16 b: 2 zgodne powtorzenia, krotszy: 3; nie same 0/1, nie sama preambula 1010...
    // Wpis: "Kod-PWM 11b id <pierwsze <= 12 b hex>", kod (do 24 b dwojkowo, dalej hex), powt, us (szerokosci).
    // Pomiar 15.11: najczestszy nieznany = impuls startowy 3,1 ms + 10 b (420/880 us), ~24 powtorzenia, co kilka min.
    int ismWidthGroups(const int* v, unsigned n, int maxG, int* ctr, int* cnt) {
        static bool used[600];
        if (n > 600) n = 600;
        for (unsigned i = 0; i < n; i++) used[i] = false;
        int g = 0;
        while (g < maxG) {
            int best = -1, bc = 0;
            const unsigned step = n > 200 ? 2 : 1;
            for (unsigned c = 0; c < n; c += step) {
                if (used[c]) continue;
                const int tol = v[c] / 5 + 30;
                int k = 0;
                for (unsigned i = 0; i < n; i++) if (!used[i] && abs(v[i] - v[c]) <= tol) k++;
                if (k > bc) {
                    bc = k;
                    best = c;
                }
            }
            if (best < 0 || bc < 3) break;
            const int ref = v[best], tol = ref / 5 + 30;
            long sum = 0;
            int k = 0;
            for (unsigned i = 0; i < n; i++)
                if (!used[i] && abs(v[i] - ref) <= tol) {
                    used[i] = true;
                    sum += v[i];
                    k++;
                }
            ctr[g] = (int)(sum / k);
            cnt[g] = k;
            g++;
        }
        return g;
    }

    void ismJsonCb(char* m);

    bool ismCodeDecode(const int* p, const int* gp, unsigned n, int rssi) {
        if (n < 16 || n > 600) return false;
        int pc[3], pn[3], gc[4], gn[4];
        const int np = ismWidthGroups(p, n, 3, pc, pn);
        static int gv[600];
        unsigned ng = 0;
        for (unsigned i = 0; i + 1 < n; i++) if (gp[i] < 20000) gv[ng++] = gp[i];
        const int nG = ismWidthGroups(gv, ng, 4, gc, gn);
        bool pwm = false, ppm = false;
        int s = 0, l = 0;
        if (np >= 2) {
            const int a = min(pc[0], pc[1]), b = max(pc[0], pc[1]);
            if (b >= a * 3 / 2 && pn[1] >= (int)n / 8) {
                pwm = true;
                s = a;
                l = b;
            }
        }
        if (!pwm && np >= 1 && pn[0] >= (int)n * 6 / 10 && nG >= 2) {
            const int a = min(gc[0], gc[1]), b = max(gc[0], gc[1]);
            if (b >= a * 3 / 2 && gn[1] >= (int)ng / 8) {
                ppm = true;
                s = a;
                l = b;
            }
        }
        if (!pwm && !ppm) return false;
        const int tolS = s / 4 + 40, tolL = l / 4 + 40;
        int gapBreak;
        if (pwm) {
            const int gmax = nG >= 2 ? max(gc[0], gc[1]) : (nG ? gc[0] : l);
            gapBreak = gmax * 5 / 2;
        } else {
            gapBreak = l * 3 / 2 + 200;
        }
        const int MAXB = 64, MAXR = 48;
        static char rows[MAXR][MAXB + 1];
        int nr = 0, cl = 0;
        bool bad = false;
        char cur[MAXB + 1];
        auto endRow = [&]() {
            if (!bad && cl >= 8 && nr < MAXR) {
                memcpy(rows[nr], cur, cl);
                rows[nr][cl] = 0;
                nr++;
            }
            cl  = 0;
            bad = false;
        };
        auto addBit = [&](char b) {
            if (cl < MAXB) cur[cl++] = b;
            else bad = true;
        };
        for (unsigned i = 0; i < n; i++) {
            const int a = p[i], g = gp[i];
            if (pwm) {
                if (a > l * 8 / 5 + 100) endRow();                      // impuls synchronizacji
                else if (abs(a - s) <= tolS) addBit('1');
                else if (abs(a - l) <= tolL) addBit('0');
                else bad = true;
                if (g > gapBreak) endRow();
            } else {
                if (abs(a - pc[0]) > pc[0] / 4 + 60) bad = true;        // PPM: impulsy rowne
                if (g > gapBreak) endRow();
                else if (abs(g - s) <= tolS) addBit('0');
                else if (abs(g - l) <= tolL) addBit('1');
                else bad = true;
            }
        }
        endRow();
        int best = -1, bestK = 0;
        for (int i = 0; i < nr; i++) {
            const int len = strlen(rows[i]);
            if (!strchr(rows[i], '0') || !strchr(rows[i], '1')) continue;
            bool alt = true;                                            // sama preambula 1010...
            for (int j = 1; j < len; j++) if (rows[i][j] == rows[i][j - 1]) alt = false;
            if (alt) continue;
            int k = 0;
            for (int j = 0; j < nr; j++) if (!strcmp(rows[i], rows[j])) k++;
            if (k >= (len >= 16 ? 2 : 3) && (k > bestK || (k == bestK && len > (int)strlen(rows[best])))) {
                best  = i;
                bestK = k;
            }
        }
        if (best < 0) return false;
        const char* r = rows[best];
        const int len = strlen(r);
        uint32_t idv = 0;
        const int idb = len < 12 ? len : 12;
        for (int j = 0; j < idb; j++) idv = (idv << 1) | (r[j] == '1');
        char kod[70];
        if (len <= 24) {
            strcpy(kod, r);
        } else {
            int k = 0;
            for (int j = 0; j < len; j += 4) {
                int v = 0, m = 0;
                for (; m < 4 && j + m < len; m++) v = (v << 1) | (r[j + m] == '1');
                v <<= (4 - m);
                kod[k++] = "0123456789ABCDEF"[v];
            }
            kod[k] = 0;
        }
        int gs = 0, gl = 0;
        if (pwm && nG >= 2) {
            gs = min(gc[0], gc[1]);
            gl = max(gc[0], gc[1]);
        }
        char js[300];
        if (pwm)
            snprintf(js, sizeof(js), "{\"model\":\"Kod-PWM %db\",\"id\":\"%X\",\"kod\":\"%s\",\"powt\":%d,"
                     "\"us\":\"%d/%d %d/%d\",\"rssi\":%d,\"mhz\":%.2f}", len, (unsigned)idv, kod, bestK, s, l, gs, gl, rssi,
                     rtl433RawFreqHz / 1e6);
        else
            snprintf(js, sizeof(js), "{\"model\":\"Kod-PPM %db\",\"id\":\"%X\",\"kod\":\"%s\",\"powt\":%d,"
                     "\"us\":\"%d %d/%d\",\"rssi\":%d,\"mhz\":%.2f}", len, (unsigned)idv, kod, bestK, pc[0], s, l, rssi,
                     rtl433RawFreqHz / 1e6);
        ismJsonCb(js);
        return true;
    }

    void ismRawCb(const int* p, const int* gp, unsigned int n, unsigned long dur, int rssi) {
        unsigned dm = rtl_433_ESP::decodedMessages;     // zwiekszone przed tym wywolaniem, gdy cos rozpoznano
        bool dec = dm != ismLastDec;
        ismLastDec = dm;
        const bool second = (rtl433RawTag & 1) != 0;    // 15.11 noc: drugie ciecie kolizji (flaga RAW +10)
        const unsigned var = (rtl433RawTag >> 29) & 3;  // ab: 1 = wariant B (+100), 2 = wariant A (+200)
        #ifdef DEV_DIAG
            if (ismRawDump && n >= 20) ismRawDumpPd(p, gp, n, dur, rssi, (dec ? 1 : 0) + (second ? 10 : 0) +
                                                    (var == 1 ? 100 : var == 2 ? 200 : 0),
                                                    (uint32_t)rtl433RawFreqHz, (uint32_t)rtl433RawMs);
        #endif
        if (dec || n < 20 || second || var == 1) return;   // krotkie strzepy = szum; drugie ciecie / wariant B bez "nieznanych"
        if (ismCodeDecode(p, gp, n, rssi)) return;      // 15.11: rowna ramka bez dekodera rtl_433 -> wpis "Kod"
        static uint16_t hp[100], hg[100];               // koszyki po 40 us do 4 ms
        memset(hp, 0, sizeof(hp));
        memset(hg, 0, sizeof(hg));
        for (unsigned i = 0; i < n; i++) {
            int a = p[i] / 40, c = gp[i] / 40;
            if (a < 100) hp[a]++;
            if (i + 1 < n && c < 100) hg[c]++;
        }
        int bp = 0, bg = 0;
        for (int i = 1; i < 100; i++) {
            if (hp[i] > hp[bp]) bp = i;
            if (hg[i] > hg[bg]) bg = i;
        }
        uint8_t nx = (ismUh + 1) & 3;
        if (nx == ismUt) return;
        snprintf(ismUq[ismUh], sizeof(ismUq[0]), "%u imp. %lu ms %d dBm, imp.~%d us, przerwa~%d us", n, dur / 1000, rssi,
                 bp * 40 + 20, bg * 40 + 20);
        portENTER_CRITICAL(&ismMux);
        ismUh = nx;
        portEXIT_CRITICAL(&ismMux);
    }

    void ismHooks() {
        _setCallback(ismJsonCb, rtlMsg, sizeof(rtlMsg));
        _setRawPulsesCallback(ismRawCb);
        ismLastDec = rtl_433_ESP::decodedMessages;
    }

    String ismVal(JsonVariantConst v) {
        if (v.is<const char*>()) return String(v.as<const char*>());
        if (v.is<bool>()) return v.as<bool>() ? "tak" : "nie";
        if (v.is<long>()) return String(v.as<long>());
        if (v.is<float>()) return String(v.as<float>(), 1);
        String t;
        serializeJson(v, t);
        return t;
    }

    String ismAgo(uint32_t ms) {
        uint32_t s2 = ms / 1000;
        if (s2 < 60) return String(s2) + "s";
        if (s2 < 3600) return String(s2 / 60) + "m";
        return String(s2 / 3600) + "h";
    }

    void ismAdd(const char* js) {
        JsonDocument doc;
        if (deserializeJson(doc, js)) return;
        const char* model = doc["model"] | "?";
        String id = doc["id"].isNull() ? String("") : ismVal(doc["id"]);
        String ch = doc["channel"].isNull() ? String("") : ismVal(doc["channel"]);
        String key = String(model) + "|" + id + "|" + ch;
        String l1 = String(model);
        if (id.length()) l1 += " id " + id;
        if (ch.length()) l1 += " k" + ch;
        String l2;
        auto add = [&](const String& t) {
            if (l2.length() + t.length() + 2 <= 52) l2 += (l2.length() ? "  " : "") + t;
        };
        if (!doc["temperature_C"].isNull()) add(String(doc["temperature_C"].as<float>(), 1) + "C");
        if (!doc["humidity"].isNull()) add(ismVal(doc["humidity"]) + "%");
        if (!doc["wind_avg_km_h"].isNull()) add("wiatr " + String(doc["wind_avg_km_h"].as<float>(), 1) + " km/h");
        if (!doc["rain_mm"].isNull()) add("opad " + String(doc["rain_mm"].as<float>(), 1) + " mm");
        if (!doc["pressure_hPa"].isNull()) add(String(doc["pressure_hPa"].as<float>(), 1) + " hPa");
        if (!doc["button"].isNull()) add("przycisk " + ismVal(doc["button"]));
        if (!doc["battery_ok"].isNull()) add(doc["battery_ok"].as<int>() ? "bat. OK" : "bat. SLABA");
        static const char* const SKIP[] = {"model", "id", "channel", "protocol", "rssi", "duration", "time_ms", "mic",
                                           "temperature_C", "humidity", "wind_avg_km_h", "rain_mm", "pressure_hPa",
                                           "button", "battery_ok", "mhz"};
        for (JsonPair kv : doc.as<JsonObject>()) {
            const char* k = kv.key().c_str();
            bool skip = false;
            for (const char* sk : SKIP) if (!strcmp(k, sk)) skip = true;
            if (!skip) add(String(k) + "=" + ismVal(kv.value()));
        }
        int rssi = doc["rssi"] | 0;
        int f = -1;
        for (int i = 0; i < ismCount; i++) if (key == ismMsgs[i].key) { f = i; break; }
        IsmMsg m;
        if (f >= 0) {
            m = ismMsgs[f];
            memmove(&ismMsgs[1], &ismMsgs[0], f * sizeof(IsmMsg));
            m.cnt++;
            if (ismSel == f) ismSel = 0;
            else if (ismSel < f) ismSel++;
        } else {
            memset(&m, 0, sizeof(m));
            m.cnt = 1;
            int keep = ismCount < ISM_N ? ismCount : ISM_N - 1;
            memmove(&ismMsgs[1], &ismMsgs[0], keep * sizeof(IsmMsg));
            if (ismCount < ISM_N) ismCount++;
            if (ismSel > 0 || ismDetail) ismSel++;
        }
        if (ismSel >= ismCount) ismSel = ismCount - 1;
        // pogoda (P)
        auto num = [&](const char* k, float& out) {
            if (doc[k].isNull()) return false;
            out = doc[k].as<float>();
            return true;
        };
        float v = 0;
        if (num("temperature_C", v)) { m.temp = v; m.wx |= 1; }
        if (num("humidity", v)) { m.hum = v; m.wx |= 2; }
        if (num("wind_avg_km_h", v)) { m.windAvg = v; m.wx |= 4; }
        else if (num("wind_avg_m_s", v)) { m.windAvg = v * 3.6f; m.wx |= 4; }
        if (num("wind_max_km_h", v)) m.windMax = v;
        else if (num("wind_max_m_s", v)) m.windMax = v * 3.6f;
        if (num("wind_dir_deg", v)) m.windDir = v;
        if (num("rain_mm", v)) { m.rain = v; m.wx |= 8; }
        if (num("pressure_hPa", v)) { m.press = v; m.wx |= 16; }
        m.bat = doc["battery_ok"].isNull() ? -1 : (doc["battery_ok"].as<int>() ? 1 : 0);
        if ((m.wx & 3) && (!m.hn || millis() - m.hMs[m.hn - 1] > 20000)) {
            if (m.hn >= 48) {
                memmove(m.hT, m.hT + 1, 47 * sizeof(float));
                memmove(m.hH, m.hH + 1, 47 * sizeof(float));
                memmove(m.hMs, m.hMs + 1, 47 * sizeof(uint32_t));
                m.hn = 47;
            }
            m.hT[m.hn]  = (m.wx & 1) ? m.temp : NAN;
            m.hH[m.hn]  = (m.wx & 2) ? m.hum : NAN;
            m.hMs[m.hn] = millis();
            m.hn++;
        }
        m.ms   = millis();
        m.rssi = rssi;
        strncpy(m.key, key.c_str(), sizeof(m.key) - 1);
        strncpy(m.l1, l1.c_str(), sizeof(m.l1) - 1);
        strncpy(m.l2, l2.c_str(), sizeof(m.l2) - 1);
        strncpy(m.json, js, sizeof(m.json) - 1);
        m.key[sizeof(m.key) - 1] = m.l1[sizeof(m.l1) - 1] = m.l2[sizeof(m.l2) - 1] = m.json[sizeof(m.json) - 1] = 0;
        ismMsgs[0] = m;
        ismDecodedN++;
        ismDirty = true;
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "ISM", "%s | %s", m.l1, m.l2);
    }

    void ismDrain() {
        while (ismQt != ismQh) {
            ismAdd(ismQ[ismQt]);
            portENTER_CRITICAL(&ismMux);
            ismQt = (ismQt + 1) & 3;
            portEXIT_CRITICAL(&ismMux);
            uiDirty = true;
        }
        while (ismUt != ismUh) {
            strncpy(ismUnk, ismUq[ismUt], sizeof(ismUnk) - 1);
            ismUnk[sizeof(ismUnk) - 1] = 0;
            ismUnkMs = millis();
            ismUnknownN++;
            portENTER_CRITICAL(&ismMux);
            ismUt = (ismUt + 1) & 3;
            portEXIT_CRITICAL(&ismMux);
            uiDirty = true;
        }
    }

    // NASLUCH W OSOBNYM ZADANIU (15.11, uzytkownik: "klawisze zamulaja, dotyk nie dziala"): petla glowna (klawisze,
    // dotyk, ekran) nie moze stac w porcjach nasluchu ani nagraniach. Zadanie "ism" na rdzeniu 0 slucha bez przerwy;
    // radio i ekran sa na jednej szynie SPI - blokada ismSpi: zadanie oddaje szyne po kazdej porcji (20 ms),
    // ekran czeka na nia najwyzej 25 ms (inaczej obraz pozniej, petla nie stoi). Dekodery rtl_433: rdzen 1.
    TaskHandle_t        ismTask = nullptr;
    volatile bool       ismRun  = false;
    volatile bool       ismSaving = false;
    #ifdef DEV_DIAG
        uint32_t        ismKeyMs = 0, ismBusWaitMs = 0;     // #ISMD: od klawisza do obrazu
        bool            ismDiagPush = false;
    #endif          // 15.11: zapis listy (flash) w toku - nasluch stoi
    SemaphoreHandle_t   ismSpi  = nullptr;
    bool                ismPushPending = false;     // obraz narysowany, czeka na szyne
    void ismPushStrips();
    void ismPushAll();
    volatile bool       ismWantBus = false;         // klawisz / dotyk: nasluch konczy porcje albo nagranie od razu
    bool                ismUrgent  = false;

    bool ismBusTake(uint32_t ms) {                  // petla glowna: szyna SPI (ekran, strojenie); bez zadania = wolna
        if (!ismTask || !ismSpi) return true;
        return xSemaphoreTake(ismSpi, pdMS_TO_TICKS(ms)) == pdTRUE;
    }

    void ismBusGive() {
        if (ismTask && ismSpi) xSemaphoreGive(ismSpi);
    }

    void ismTune() {
        bool held = ismTask && ismSpi;
        if (held) {                             // 15.11: N / B / wejscie - nasluch oddaje szyne od razu
            ismWantBus = true;
            bool got = xSemaphoreTake(ismSpi, pdMS_TO_TICKS(1500)) == pdTRUE;
            ismWantBus = false;
            if (!got) return;
        }
        radio.standby();
        const uint32_t c = ismScan ? 433920000UL : ismHz;   // SKAN: okna 433,00-434,84 w kalibracji 431,92-435,92
        calibrate(c - 2000000UL, c + 2000000UL);
        radio.setRxBandwidth(ismScan ? 467.0f : ISM_BW[ismBwIdx]);
        ismScanIdx = 0;
        tuneTo(ismScan ? 433920000UL : ismHz);
        delay(3);
        SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
        ookWriteReg(0x089B, 0);                 // szybkie odswiezanie RSSI
        SPI.endTransaction();
        ismFloor = 0;
        for (uint8_t i = 0; i < ISM_FREQ_N; i++) {
            ismFloorW[i]   = 0;
            ismScanHits[i] = 0;
        }
        if (held) xSemaphoreGive(ismSpi);
    }

    // porcja czuwania (20 ms) albo nagranie nadawania (do 150 ms ciszy, najwyzej 1 s) -> paczki do rtl_433
    // (wywolywane z zadania "ism"; szyna SPI tylko na czas probkowania)
    // 15.11 (uzytkownik: "suwak nadal sie zacina"): SKAN nagrywa sygnaly przez wiekszosc czasu (do 1 s, szyna SPI
    // zajeta) - pomiar: 832 z 1063 klatek bez szyny. Nasluch sam wysyla czekajaca klatke (60x8 px, ~0,3 ms) w przerwie
    // sygnalu > 2,5 ms (miedzy powtorzeniami ramek, poza bitami) albo w czuwaniu; czas wysylki dopisany do bufora jako
    // ostatnia probka (cisza), wiec os czasu i szerokosci impulsow sie nie zmieniaja.
    #ifdef DEV_DIAG
    // 15.11 (uzytkownik: "nadal czasem duchy"): cien obszaru suwaka na ekranie - po kazdej wysylce, ktora go dotyka,
    // kopia z bufora (to wlasnie poszlo na ekran); 2+ znaczniki w wierszu znacznika = duch -> licznik i opis na USB
    uint16_t ismShadow[8][60];
    volatile uint32_t ismGhostN = 0, ismShadowN = 0;
    void ismShadowPush(int x, int y, int w, int h, int where) {
        int fw = 0, fh = 0;
        uint16_t* fb = displayFrameBuffer(fw, fh);
        if (!fb) return;
        const int x0 = max(x, 74), x1 = min(x + w, 134), y0 = max(y, 229), y1 = min(y + h, 237);
        if (x0 >= x1 || y0 >= y1) return;
        for (int yy = y0; yy < y1; yy++)
            for (int xx = x0; xx < x1; xx++) ismShadow[yy - 229][xx - 74] = fb[yy * fw + xx];
        ismShadowN = ismShadowN + 1;
        const uint16_t act = (uint16_t)((C_ACT >> 8) | (C_ACT << 8));
        int runs = 0;
        bool in = false;
        for (int xx = 0; xx < 60; xx++) {
            const bool c = ismShadow[2][xx] == act;
            if (c && !in) runs++;
            in = c;
        }
        if (runs > 1) {
            ismGhostN = ismGhostN + 1;
            Serial.printf("#DUCH %d znaczniki po wysylce %d (x %d w %d y %d h %d) ph %u\n", runs, where, x, w, y, h,
                          (unsigned)ismSlidePh);
        }
    }
    #define ISM_SHADOW(x, y, w, h, where) ismShadowPush(x, y, w, h, where)
    #else
    #define ISM_SHADOW(x, y, w, h, where)
    #endif

    void drawIsmSlider();
    int ismSlideMarkX();

    bool ismSlideDue(int where) {                   // nastepna klatka suwaka (co 40 ms); true = blokada wzieta
        if (!ismSlideOn || !ismSlideLock) return false;
        const uint32_t ms = millis();
        const uint32_t gap = ms - ismSlideMs;
        if (gap < 40) return false;
        if (xSemaphoreTake(ismSlideLock, 0) != pdTRUE) return false;    // petla rysuje dolny pasek: za ~2 ms
        if (!ismSlideOn) {                          // wylaczony w miedzyczasie (inny widok)
            xSemaphoreGive(ismSlideLock);
            return false;
        }
        if (ismSlideMs && gap < 3000) {
            if (gap > 80) {
                ismSlideLate = ismSlideLate + 1;
                ismSlideLateW[where & 3] = ismSlideLateW[where & 3] + 1;
            }
            if (gap > ismSlideMaxGap) ismSlideMaxGap = gap;
        }
        ismSlideMs = ms;
        ismSlidePh = ismSlidePh + 1;
        ismSlideN  = ismSlideN + 1;
        drawIsmSlider();
        return true;
    }

    // 15.11 (pomiar t52: 884 z 1151 przerw = czekanie na cisze w nagraniu): na ekran tylko zmieniony skrawek znacznika
    // (przesuniecie 2 px -> ok. 16x4 px, ~25 us) - krocej niz najkrotszy impuls przepuszczany do dekoderow (40 us),
    // wiec wysylka W DOWOLNEJ CHWILI nagrania nie psuje ramek (czas wysylki dopisany jako ostatnia probka)
    int ismSlideMarkX() {
        const uint8_t p = ismSlidePh % 44;
        return 74 + 2 + (p < 23 ? p : 44 - p) * 2;
    }

    // 15.11 noc (porownanie z SDR: w SKAN 0 z ~25 pilotow HCS200 na 3 min, w jednym oknie 19-38; ramki ze zlepionymi
    // impulsami, np. 1516 us zamiast 430 + przerwa): wysylka suwaka W TRAKCIE NAGRANIA zatrzymuje probkowanie RSSI
    // (skrawek ~25-60 us, caly suwak 0,3 ms), a luka dostaje ostatnia wartosc - trafiona przerwa miedzy impulsami
    // znika. Teraz w nagraniu klatka tylko w ciszy > 2,5 ms (przerwa miedzy ramkami) i nigdy caly suwak.
    // #ISMSUW 0 = stare zachowanie (A/B); zmienna ismSlideSafe przy ismCollide.

    void ismSlideTick(uint32_t& head, double usp, int where, bool quiet) {  // w probkowaniu: skrawek + czas jako cisza
        if (where == 1 && ismSlideSafe && !quiet) return;      // nagranie: tylko w ciszy (klatka poczeka)
        if (!ismSlideDue(where)) return;
        const int nx = ismSlideMarkX(), ox = ismSlideX < 0 ? nx : ismSlideX;
        const int xa = min(nx, ox), xb = max(nx, ox) + 12;
        ismSlideX = nx;
        SPI.endTransaction();
        const int64_t a = esp_timer_get_time();
        // caly suwak (0,3 ms) tylko raz na sekunde w czuwaniu bez sygnalu (sprzata ewentualne resztki), poza tym
        // skrawek ~25 us - nasluch traci < 0,1 % czasu (A/B 15.11: caly suwak co 40 ms = 0,75 %)
        const bool full = (where == 0 && quiet && (ismSlidePh % 25) == 0) ||
                          (ox == nx && (where != 1 || !ismSlideSafe));     // + pierwsza klatka po wejsciu (nie w nagraniu)
        // 15.11 (zdjecie uzytkownika: duch = GORNY wiersz starego znacznika): pierwszy wiersz pierwszego zapisu do
        // ekranu zaraz po radiu na wspolnej szynie potrafi przepasc -> najpierw puste polecenie (NOP), a skrawek od
        // wiersza 230 (tlo, bez zmian) - wiersze znacznika 231-234 ida zawsze za nim
        displayNop();
        if (full) TFTCANVAS_Utils::pushRegion(74, 229, 60, 8);
        else TFTCANVAS_Utils::pushRegion(xa, 230, xb - xa, 5);
        if (full) ISM_SHADOW(74, 229, 60, 8, 0);
        else ISM_SHADOW(xa, 230, xb - xa, 5, where);
        xSemaphoreGive(ismSlideLock);
        if (usp > 0.5) {
            const uint32_t fill = (uint32_t)((esp_timer_get_time() - a) / usp);
            const uint8_t q = head ? ookBuf[(head - 1) % OOK_N] : 255;
            for (uint32_t i = 0; i < fill; i++) ookBuf[head++ % OOK_N] = q;
        }
        SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
    }

    void ismSlideIdle() {                           // poza probkowaniem (obrobka paczek, czekanie na kolejke)
        if (!ismSlideOn || millis() - ismSlideMs < 40) return;
        if (xSemaphoreTake(ismSpi, 0) != pdTRUE) return;
        if (ismSlideDue(3)) {                       // poza probkowaniem: caly suwak
            ismSlideX = ismSlideMarkX();
            displayNop();
            TFTCANVAS_Utils::pushRegion(74, 229, 60, 8);
            ISM_SHADOW(74, 229, 60, 8, 3);
            xSemaphoreGive(ismSlideLock);
        }
        xSemaphoreGive(ismSpi);
    }

    void ismStep() {
        if (!ookBuf) return;
        while ((ismWantBus || ismSaving) && ismRun) vTaskDelay(1);    // ekran po klawiszu ma pierwszenstwo; zapis listy
        if (!ismRun) return;
        if (xSemaphoreTake(ismSpi, pdMS_TO_TICKS(100)) != pdTRUE) return;
        const bool scan = ismScan;
        const uint8_t w = scan ? ismScanIdx % ISM_SCAN_N : 0;
        const uint8_t se = (ismSideEvery == 2 || ismSideEvery == 4 || ismSideEvery == 8 || ismSideEvery == 16) ? ismSideEvery : 16;
        const uint8_t side = (scan && (w % se) == se - 1) ? (uint8_t)(1 + ismSideIdx % ISM_SIDE_N) : 0;    // 0 = 433,92
        const uint32_t whz = side ? ISM_SIDE_HZ[side - 1] : 433920000UL;
        if (scan && tunedHz != whz) {               // SKAN: nastepne okno
            tuneTo(whz);
            SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
            ookWriteReg(0x089B, 0);
            SPI.endTransaction();
            delayMicroseconds(300);                 // PLL + RSSI po przestrojeniu
        }
        const uint32_t capHz = tunedHz;
        const int64_t slice = scan ? 10000 : 20000; // porcja czuwania [us]
        const int64_t capMax = (scan && side) ? 150000 : 1000000;   // SKAN: okna boczne krocej
        const float fl = scan ? ismFloorW[side] : ismFloor;
        static uint16_t hist[256];
        memset(hist, 0, sizeof(hist));
        int thr = fl > 0 ? (int)lroundf(fl) - 2 * ismTrigDb : 0;
        if (fl > 0 && thr < 1) thr = 1;
        uint32_t head = 0, trigIdx = 0, lastOn = 0;
        int run = 0, best = 255;
        bool trig = false;
        SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
        const int64_t t0 = esp_timer_get_time();
        int64_t tTrig = 0;
        while (true) {
            uint8_t v = ookRssiRaw();
            ookBuf[head % OOK_N] = v;
            head++;
            if (!trig) {
                if ((head & 3) == 0) hist[v]++;
                if (thr && v < thr) {
                    if (++run >= 12) {          // ~0,1 ms nad progiem: pojedyncze szpilki szumu nie wyzwalaja
                        trig    = true;
                        trigIdx = head;
                        lastOn  = head;
                        tTrig   = esp_timer_get_time();
                    }
                } else {
                    run = ismTrigLeaky ? (run > 2 ? run - 2 : 0) : 0;     // trg: pojedyncze spadki nie zeruja
                }
                if ((head & 255) == 0) {
                    ismSlideTick(head, (double)(esp_timer_get_time() - t0) / head, 0, run == 0);   // czuwanie
                    if (ismWantBus || ismSaving || esp_timer_get_time() - t0 > slice) break;    // porcja 20 ms (SKAN 10)
                }
            } else {
                if (v < thr + 6) lastOn = head;
                if (v < best) best = v;
                if ((head & 255) == 0) {
                    int64_t now = esp_timer_get_time();
                    double usp = (double)(now - t0) / head;
                    ismSlideTick(head, usp, 1, (head - lastOn) * usp > 2500.0);   // nagranie: skrawek w ciszy > 2,5 ms
                    if (ismWantBus || ismSaving || (head - lastOn) * usp > 150000.0 || now - tTrig > capMax) break;   // max 1 s; klawisz = koniec
                }
            }
        }
        const int64_t t1 = esp_timer_get_time();
        SPI.endTransaction();
        xSemaphoreGive(ismSpi);
        if (!trig) {                            // szum: mediana porcji, srednia kroczaca
            int tot = 0, acc = 0, med = 0;
            for (int v = 0; v < 256; v++) tot += hist[v];
            for (int v = 255; v >= 0; v--) {
                acc += hist[v];
                if (acc * 2 >= tot) {
                    med = v;
                    break;
                }
            }
            if (tot > 100) {
                float& f = scan ? ismFloorW[side] : ismFloor;
                f = f > 0 ? f * 0.9f + med * 0.1f : (float)med;
                if (scan) {                         // na ekranie: sredni szum okien
                    float sum = 0;
                    int nOk = 0;
                    for (uint8_t i = 0; i < ISM_FREQ_N; i++) if (ismFloorW[i] > 0) { sum += ismFloorW[i]; nOk++; }
                    if (nOk) ismFloor = sum / nOk;
                }
            }
            if (scan) {
                ismScanIdx = (w + 1) % ISM_SCAN_N;
                if (side) ismSideIdx++;
                ismScanSteps = ismScanSteps + 1;
            }
            return;
        }
        ismSignals++;
        if (scan) {
            ismScanHits[side]++;
            ismScanIdx = (w + 1) % ISM_SCAN_N;
            if (side) ismSideIdx++;
            ismScanSteps = ismScanSteps + 1;
        }
        ismCapHz = capHz;
        const double us = (double)(t1 - t0) / head;
        uint32_t pre = (uint32_t)(5000.0 / us);
        uint32_t from = trigIdx > pre ? trigIdx - pre : 0;
        if (head - from > OOK_N) from = head - OOK_N;
        ookPackagesAdaptive(from, head, thr, thr + 6, us, best, (int)lroundf(fl));
        uiDirty = true;
    }

    void ismTaskFn(void*) {
        while (ismRun) {
            ismStep();
            ismSlideIdle();                     // 15.11: suwak po obrobce paczek
            vTaskDelay(1);                      // IDLE rdzenia 0 (watchdog) i ekran (blokada szyny)
        }
        ismTask = nullptr;
        vTaskDelete(nullptr);
    }

    void ismStart() {
        if (!ismSpi) ismSpi = xSemaphoreCreateMutex();
        if (ismTask || !ismSpi) return;
        ismRun = true;
        if (xTaskCreatePinnedToCore(ismTaskFn, "ism", 8192, nullptr, 2, &ismTask, 0) != pdPASS) {
            ismTask = nullptr;
            ismRun  = false;
            statusMsg = "Blad startu nasluchu ISM";
        }
    }

    void ismStop() {                            // zadanie konczy porcje (najwyzej ~1 s nagrania) i znika
        if (!ismTask) return;
        ismRun = false;
        uint32_t t0 = millis();
        while (ismTask && millis() - t0 < 2500) delay(5);
        ismPushPending = false;
        ismSlideOn = false;
    }

    // --- PAMIEC LISTY (15.11, uzytkownik: "tak, 24h"): /ism.bin na SPIFFS, wpis znika po 24 h od ostatniego odbioru.
    // W pliku zamiast millis() sa wieki wpisow [ms] w chwili zapisu + UTC (gdy zegar z GPS) i czas pracy T-Decka.
    // Po wczytaniu wiek += czas od zapisu: z GPS realny (razem z wylaczeniem), bez GPS z czasu pracy (wylaczenie
    // sie nie liczy); gdy GPS ustawi zegar pozniej - jednorazowa poprawka do czasu realnego.
    const char*     ISM_FILE    = "/ism.bin";
    const char*     ISM_TMP     = "/ism.tmp";
    const uint32_t  ISM_KEEP_MS = 24UL * 3600UL * 1000UL;
    const uint32_t  ISM_SAVE_MS = 300000UL;         // co 5 min (gdy cos nowego)
    struct IsmHdr { char magic[4]; uint16_t ver, size, n, pad; uint32_t utc, op; };
    bool            ismLoaded   = false;            // plik wczytany (bez tego zapis nie nadpisze listy sprzed wlaczenia)
    bool            ismShutReg  = false;
    uint32_t        ismSaveMs   = 0, ismExpMs = 0;
    uint32_t        ismPendUtc  = 0, ismPendOp = 0, ismPendMs = 0;  // poprawka, gdy GPS ustawi zegar po wczytaniu

    bool ismClockOk() {                             // zegar z GPS (data, nie tylko godzina) - jak mapa
        #ifdef HAS_MAP
            return MAP_Utils::clockOk();
        #else
            return timeStatus() != timeNotSet && year() >= 2026 && year() < 2080;
        #endif
    }

    uint32_t ismOpNow() {                           // czas pracy T-Decka [s] (wspolny z mapa: NVS mapa/op)
        #ifdef HAS_MAP
            return MAP_Utils::opNow();
        #else
            return millis() / 1000;
        #endif
    }

    void ismShift(uint32_t ms) {                    // wszystkie wpisy (i punkty wykresow) starsze o ms
        for (int i = 0; i < ismCount; i++) {
            IsmMsg& m = ismMsgs[i];
            m.ms -= ms;
            for (int k = 0; k < m.hn; k++) m.hMs[k] -= ms;
        }
    }

    void ismExpire() {                              // wpisy starsze niz 24 h znikaja, punkty wykresow tez
        if (!ismMsgs) return;
        const uint32_t t = millis();
        int w = 0;
        for (int i = 0; i < ismCount; i++) {
            IsmMsg& m = ismMsgs[i];
            if (t - m.ms > ISM_KEEP_MS) continue;
            int d = 0;
            while (d < m.hn && t - m.hMs[d] > ISM_KEEP_MS) d++;
            if (d) {
                memmove(m.hT, m.hT + d, (m.hn - d) * sizeof(float));
                memmove(m.hH, m.hH + d, (m.hn - d) * sizeof(float));
                memmove(m.hMs, m.hMs + d, (m.hn - d) * sizeof(uint32_t));
                m.hn -= d;
                ismDirty = true;
            }
            if (w != i) ismMsgs[w] = ismMsgs[i];
            w++;
        }
        if (w != ismCount) {
            ismCount = w;
            ismDirty = true;
            if (ismSel >= ismCount) ismSel = ismCount ? ismCount - 1 : 0;
            if (!ismCount) ismDetail = false;
            uiDirty = true;
        }
    }

    void ismFixClock() {                            // GPS ustawil zegar po wczytaniu: dolicz czas wylaczenia
        if (!ismPendUtc || !ismClockOk()) return;
        const uint32_t utcLoad = (uint32_t)::now() - (millis() - ismPendMs) / 1000;
        if (utcLoad > ismPendUtc && utcLoad - ismPendUtc > ismPendOp) {
            uint32_t s = utcLoad - ismPendUtc - ismPendOp;
            if (s > 25UL * 3600UL) s = 25UL * 3600UL;
            ismShift(s * 1000UL);
            ismDirty = true;
            ismExpire();
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "ISM", "zegar GPS: wpisy starsze o %u s (czas wylaczenia)",
                       (unsigned)s);
        }
        ismPendUtc = 0;
    }

    // Plik zwarty (wersja 2): naglowek + rekordy bez pustych miejsc: stale pola, json (dlugosc + tresc), pogoda,
    // tylko zajete punkty wykresu. Obraz pliku sklada petla glowna w PSRAM (ulamek ms), zapis do flasha robi zadanie
    // "ismsave" w tle jednym blokiem (pierwsza wersja: 2-2,6 s w petli glownej = zamrozony ekran).
    const size_t    ISM_REC_A   = offsetof(IsmMsg, json);                       // ms, cnt, rssi, key, l1, l2
    const size_t    ISM_REC_B0  = offsetof(IsmMsg, wx), ISM_REC_B1 = offsetof(IsmMsg, hT);   // pogoda + hn
    const size_t    ISM_BUF_MAX = sizeof(IsmHdr) + ISM_FULL * (sizeof(IsmMsg) + 2) +
                                  (ISM_N - ISM_FULL) * (ISM_REC_A + 2 + (ISM_REC_B1 - ISM_REC_B0));
    uint8_t*        ismSaveBuf  = nullptr;          // PSRAM: obraz pliku (zapis) albo tresc pliku (odczyt)
    size_t          ismSaveLen  = 0;

    bool ismBufAlloc() {
        if (!ismSaveBuf) ismSaveBuf = (uint8_t*)heap_caps_malloc(ISM_BUF_MAX, MALLOC_CAP_SPIRAM);
        return ismSaveBuf != nullptr;
    }

    size_t ismPack(uint8_t* b) {                    // wiek wpisow [ms] zamiast millis()
        IsmHdr h = {{'I', 'S', 'M', '1'}, 2, (uint16_t)sizeof(IsmMsg), (uint16_t)ismCount, 0,
                    ismClockOk() ? (uint32_t)::now() : 0u, ismOpNow()};
        memcpy(b, &h, sizeof(h));
        size_t p = sizeof(h);
        const uint32_t t = millis();
        for (int i = 0; i < ismCount; i++) {
            const IsmMsg& m = ismMsgs[i];
            const bool full = i < ISM_FULL;             // 17.11: starsze niz 150 najswiezszych - bez JSON i wykresu
            memcpy(b + p, &m, ISM_REC_A);
            const uint32_t age = t - m.ms;
            memcpy(b + p + offsetof(IsmMsg, ms), &age, sizeof(age));
            p += ISM_REC_A;
            const uint16_t jl = full ? (uint16_t)strnlen(m.json, sizeof(m.json) - 1) : 0;
            memcpy(b + p, &jl, 2);
            memcpy(b + p + 2, m.json, jl);
            p += 2 + jl;
            memcpy(b + p, (const uint8_t*)&m + ISM_REC_B0, ISM_REC_B1 - ISM_REC_B0);
            if (!full) b[p + (offsetof(IsmMsg, hn) - ISM_REC_B0)] = 0;
            p += ISM_REC_B1 - ISM_REC_B0;
            const uint8_t hn = full ? (m.hn > 48 ? 48 : m.hn) : 0;
            memcpy(b + p, m.hT, hn * sizeof(float));
            p += hn * sizeof(float);
            memcpy(b + p, m.hH, hn * sizeof(float));
            p += hn * sizeof(float);
            for (int k = 0; k < hn; k++) {
                const uint32_t a = t - m.hMs[k];
                memcpy(b + p, &a, 4);
                p += 4;
            }
        }
        return p;
    }

    size_t ismWrote = 0;                            // 17.11: ile bajtow weszlo (diagnostyka bledu zapisu)

    // 17.11: lista 500 = ~156 KB - jeden f.write() tej wielkosci SPIFFS odrzucal (BLAD po 1,4 s); paczki 2 KB, a w tle
    // z przerwa 8 ms (flash wstrzymuje tez drugi rdzen - ekran i klawisze)
    bool ismWriteBuf(bool slow = false) {           // do /ism.tmp, potem podmiana
        const bool ok = fsWriteChecked(SPIFFS, ISM_TMP, ismSaveBuf, ismSaveLen, 3, nullptr, slow ? 8 : 0);   // 23.11
        ismWrote = ok ? ismSaveLen : fsSizeOf(SPIFFS, ISM_TMP);
        if (!ok) {
            SPIFFS.remove(ISM_TMP);
            return false;
        }
        SPIFFS.remove(ISM_FILE);
        return SPIFFS.rename(ISM_TMP, ISM_FILE);
    }

    void ismSaveTaskFn(void*) {
        const uint32_t t0 = millis();
        bool ok = ismWriteBuf(true);
        if (!ok) ismDirty = true;                   // nastepna proba za 5 min / przy wyjsciu
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "ISM", "zapis listy (w tle): %u B, %s (weszlo %u B), %u ms",
                   (unsigned)ismSaveLen, ok ? "OK" : "BLAD", (unsigned)ismWrote, (unsigned)(millis() - t0));
        ismSaving = false;
        vTaskDelete(nullptr);
    }

    void ismSaveWait() {                            // zapis w tle musi sie skonczyc (K, wylaczenie, restart)
        const uint32_t t0 = millis();
        while (ismSaving && millis() - t0 < 6000) delay(5);
    }

    // sync = od razu w tym miejscu (wylaczenie, restart); inaczej w tle (petla i ekran nie stoja)
    void ismSave(bool sync) {
        if (!ismLoaded || !ismMsgs) return;
        if (ismSaving) {
            if (!sync) return;                      // poprzedni zapis jeszcze trwa - zmiana pojdzie nastepnym razem
            ismSaveWait();
        }
        if (!ismDirty || !ismBufAlloc()) return;
        ismSaveLen = ismPack(ismSaveBuf);
        ismDirty   = false;
        ismSaveMs  = millis();
        ismSaving  = true;                          // nasluch konczy porcje i czeka (flash)
        if (!sync && xTaskCreatePinnedToCore(ismSaveTaskFn, "ismsave", 6144, nullptr, 1, nullptr, g_saveCore) == pdPASS) return;
        const uint32_t t0 = millis();
        bool ok = ismWriteBuf();
        if (!ok) ismDirty = true;
        ismSaving = false;
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "ISM", "zapis listy: %d urzadzen, %u B, %s, %u ms", ismCount,
                   (unsigned)ismSaveLen, ok ? "OK" : "BLAD", (unsigned)(millis() - t0));
    }

    void ismLoad() {
        ismLoaded = true;
        const char* path = SPIFFS.exists(ISM_FILE) ? ISM_FILE : (SPIFFS.exists(ISM_TMP) ? ISM_TMP : nullptr);
        if (!path || !ismBufAlloc()) return;
        File f = SPIFFS.open(path, FILE_READ);
        if (!f) return;
        const size_t fl = f.size();
        IsmHdr h;
        if (fl < sizeof(h) || fl > ISM_BUF_MAX || f.read(ismSaveBuf, fl) != fl) {
            f.close();
            return;
        }
        f.close();
        memcpy(&h, ismSaveBuf, sizeof(h));
        if (memcmp(h.magic, "ISM1", 4) != 0 || h.ver != 2 || h.size != sizeof(IsmMsg) || h.n > ISM_N) return;
        const bool real = h.utc && ismClockOk();
        uint32_t el;                                // sekundy od zapisu
        if (real) {
            const uint32_t t = (uint32_t)::now();
            el = t > h.utc ? t - h.utc : 0;
        } else {
            const uint32_t o = ismOpNow();
            el = o > h.op ? o - h.op : 0;
        }
        if (el > 25UL * 3600UL) el = 25UL * 3600UL;
        const uint32_t t = millis(), elMs = el * 1000UL;
        const uint8_t* b = ismSaveBuf;
        size_t p = sizeof(h);
        int n = 0;
        for (int i = 0; i < h.n; i++) {
            IsmMsg& m = ismMsgs[n];
            memset(&m, 0, sizeof(m));
            if (p + ISM_REC_A + 2 > fl) break;
            memcpy(&m, b + p, ISM_REC_A);
            p += ISM_REC_A;
            uint16_t jl;
            memcpy(&jl, b + p, 2);
            p += 2;
            if (jl >= sizeof(m.json) || p + jl + (ISM_REC_B1 - ISM_REC_B0) > fl) break;
            memcpy(m.json, b + p, jl);
            p += jl;
            memcpy((uint8_t*)&m + ISM_REC_B0, b + p, ISM_REC_B1 - ISM_REC_B0);
            p += ISM_REC_B1 - ISM_REC_B0;
            if (m.hn > 48 || p + m.hn * 12UL > fl) break;
            memcpy(m.hT, b + p, m.hn * sizeof(float));
            p += m.hn * sizeof(float);
            memcpy(m.hH, b + p, m.hn * sizeof(float));
            p += m.hn * sizeof(float);
            memcpy(m.hMs, b + p, m.hn * sizeof(uint32_t));
            p += m.hn * sizeof(uint32_t);
            m.key[sizeof(m.key) - 1] = m.l1[sizeof(m.l1) - 1] = m.l2[sizeof(m.l2) - 1] = 0;
            if (m.ms > ISM_KEEP_MS || m.ms + elMs > ISM_KEEP_MS) continue;
            m.ms = t - (m.ms + elMs);
            for (int k = 0; k < m.hn; k++) m.hMs[k] = t - (m.hMs[k] + elMs);
            n++;
        }
        ismCount = n;
        ismSel = ismTop = 0;
        ismDirty = n != h.n;
        ismExpire();
        if (!real && h.utc) {                       // zapis z zegarem GPS, teraz jeszcze bez: poprawka pozniej
            ismPendUtc = h.utc;
            ismPendOp  = el;
            ismPendMs  = millis();
        }
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "ISM", "z pamieci: %d urzadzen (w pliku %u), od zapisu %u s (%s)",
                   ismCount, (unsigned)h.n, (unsigned)el, real ? "GPS" : "czas pracy");
    }

    void ismShutdown() {                            // restart (esp_restart): zapis listy
        #ifdef DEV_DIAG
            Serial.print("#SHUT ism start\n");
            Serial.flush();
        #endif
        ismStop();                                  // 15.11 (t45: zawieszenie po zapisie przy restarcie): najpierw
        ismSave(true);                              // koniec nasluchu (radio SPI, rdzen 0), potem flash
        #ifdef DEV_DIAG
            Serial.print("#SHUT ism koniec\n");
            Serial.flush();
        #endif
    }

    void ismSaveNow() {                             // wylaczenie z menu (power_utils)
        ismSave(true);
    }

    void ismRadioFsk();

    void ismEnter(bool fromMenu) {
        ismAskClear = false;
        if (!ismSlideLock) ismSlideLock = xSemaphoreCreateMutex();
        ismSlideOn  = false;
        ismSlideX   = -1;                        // 15.11: pytanie o kasowanie nie wraca po ponownym wejsciu
        if (!ookBuf) ookBuf = (uint8_t*)heap_caps_malloc(OOK_N, MALLOC_CAP_SPIRAM);
        if (!ismMsgs) ismMsgs = (IsmMsg*)heap_caps_calloc(ISM_N, sizeof(IsmMsg), MALLOC_CAP_SPIRAM);
        if (!ookBuf || !ismMsgs) {
            statusMsg = "Brak pamieci (PSRAM) na dekoder ISM";
            return;
        }
        if (!rtlInit()) {
            statusMsg = "Blad startu dekoderow rtl_433";
            return;
        }
        if (!ismLoaded) ismLoad();              // 15.11: lista z poprzednich wlaczen (24 h)
        ismFixClock();
        ismExpire();
        if (!ismShutReg) {
            esp_register_shutdown_handler(ismShutdown);
            ismShutReg = true;
        }
        ismSaveMs = ismExpMs = millis();
        ismHooks();
        ismFromMenu = fromMenu;
        ismDetail   = false;
        screen      = SCR_ISM;
        ismTune();
        ismStart();                             // nasluch w tle (rdzen 0)
        ismFsk   = false;
        ismBgWin = false;
        if (ismFskMode) ismRadioFsk();          // 15.11: zapamietany tryb F (20.11: FSK na czestotliwosci N)
        statusMsg   = "";
        TFTCANVAS_Utils::invalidate();
        uiDirty = true;
        ismUrgent = true;                       // 16.11: pierwszy obraz po T od razu (szyna od nasluchu) i z budzeniem ekranu
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "ISM", "Dekoder ISM %s MHz, pasmo %.1f kHz, RAM %u",
                   fmtMHz(ismHz, 3).c_str(), ISM_BW[ismBwIdx], (unsigned)ESP.getFreeHeap());
    }

    void ismBoostEnd(bool force);
    void ismSlideSet(bool on);

    uint16_t lfsrDigest16(const uint8_t* msg, unsigned n, uint16_t gen, uint16_t key) {     // jak rtl_433 bit_util.c
        uint16_t sum = 0;
        for (unsigned k = 0; k < n; k++) {
            const uint8_t d = msg[k];
            for (int i = 7; i >= 0; i--) {
                if ((d >> i) & 1) sum ^= key;
                key = (key & 1) ? (uint16_t)((key >> 1) ^ gen) : (uint16_t)(key >> 1);
            }
        }
        return sum;
    }

    bool ismBresser7(const uint8_t* in, int rssi) {         // 25 B po 2D D4 (rtl_433 bresser_7in1.c)
        if (in[21] == 0x00) return false;
        uint8_t m[25];
        for (int i = 0; i < 25; i++) m[i] = in[i] ^ 0xAA;   // wybielanie
        const uint16_t chk = (uint16_t)((m[0] << 8) | m[1]);
        if ((uint16_t)(chk ^ lfsrDigest16(&m[2], 23, 0x8810, 0xBA95)) != 0x6DF1) return false;
        const int sType = in[6] >> 4;
        const unsigned id = (m[2] << 8) | m[3];
        const int batOk = ((m[15] & 0x0F) & 0x06) == 0x06 ? 0 : 1;
        char js[360];
        if (sType == 1 || sType == 12 || sType == 13) {     // stacja pogody (1 = 7in1, 12/13 = 3in1/8in1)
            const int wdir = (m[4] >> 4) * 100 + (m[4] & 0x0F) * 10 + (m[5] >> 4);
            const int wgst = (m[7] >> 4) * 100 + (m[7] & 0x0F) * 10 + (m[8] >> 4);
            const int wavg = (m[8] & 0x0F) * 100 + (m[9] >> 4) * 10 + (m[9] & 0x0F);
            const long rain = (m[10] >> 4) * 100000L + (m[10] & 0x0F) * 10000L + (m[11] >> 4) * 1000L +
                              (m[11] & 0x0F) * 100L + (m[12] >> 4) * 10L + (m[12] & 0x0F);
            const int traw = (m[14] >> 4) * 100 + (m[14] & 0x0F) * 10 + (m[15] >> 4);
            const float temp = traw > 600 ? (traw - 1000) * 0.1f : traw * 0.1f;
            const int hum = (m[16] >> 4) * 10 + (m[16] & 0x0F);
            const long lux = (m[17] >> 4) * 100000L + (m[17] & 0x0F) * 10000L + (m[18] >> 4) * 1000L +
                             (m[18] & 0x0F) * 100L + (m[19] >> 4) * 10L + (m[19] & 0x0F);
            const int uv = (m[20] >> 4) * 100 + (m[20] & 0x0F) * 10 + (m[21] >> 4);
            snprintf(js, sizeof(js), "{\"model\":\"Bresser-7in1\",\"id\":\"%04X\",\"temperature_C\":%.1f,\"humidity\":%d,"
                     "\"wind_avg_km_h\":%.1f,\"wind_max_km_h\":%.1f,\"wind_dir_deg\":%d,\"rain_mm\":%.1f,\"lux\":%ld,"
                     "\"uv\":%.1f,\"battery_ok\":%d,\"rssi\":%d,\"mhz\":868.30}", id, temp, hum, wavg * 0.36f, wgst * 0.36f,
                     wdir, rain * 0.1f, lux, uv * 0.1f, batOk, rssi);
        } else {
            snprintf(js, sizeof(js), "{\"model\":\"Bresser-7in1\",\"id\":\"%04X\",\"typ\":%d,\"battery_ok\":%d,"
                     "\"rssi\":%d,\"mhz\":868.30}", id, sType, batOk, rssi);
        }
        ismAdd(js);
        ismBresserN++;
        return true;
    }

    bool ismEco() { return ismFskMode == 2; }               // 17.11: Ecowitt / Fine Offset (20.11: F nr 2)
    uint8_t ismFskLen() { return ismEco() ? 48 : 27; }      // Ecowitt: najdluzsza ramka WS90 ~ 32 B + zapas

    void ismFskArm() {                                      // pakietowy odbior FSK (jak snArm w SONDZIE)
        radio.standby();
        radio.setBitRate(ismEco() ? 17.24f : 8.21f);        // 17.11: Fine Offset 58 us/bit
        radio.setRxBandwidth(156.2f);                       // tony ~55 kHz od siebie + odchylka kwarcu
        uint8_t sw[3] = {0xAA, 0x2D, 0xD4};
        radio.setSyncWord(sw, 3);
        radio.setDioIrqParams(RADIOLIB_SX126X_IRQ_RX_DONE | RADIOLIB_SX126X_IRQ_SYNC_WORD_VALID,
                              RADIOLIB_SX126X_IRQ_RX_DONE | RADIOLIB_SX126X_IRQ_SYNC_WORD_VALID);
        radio.setBufferBaseAddress(0, 0);
        radio.setPacketParamsFSK(0, RADIOLIB_SX126X_GFSK_PREAMBLE_DETECT_OFF, RADIOLIB_SX126X_GFSK_CRC_OFF, 24,
                                 RADIOLIB_SX126X_GFSK_ADDRESS_FILT_OFF, RADIOLIB_SX126X_GFSK_WHITENING_OFF,
                                 RADIOLIB_SX126X_GFSK_PACKET_FIXED, ismFskLen());
        radio.clearIrqStatus(RADIOLIB_SX126X_IRQ_ALL);
        tunedHz = ismHz;                                    // 20.11: czestotliwosc z N (bylo zawsze 868,3)
        radio.setRfFrequency(frfOf(ismHz));
        radio.setRx(RADIOLIB_SX126X_RX_TIMEOUT_INF);
        ismFskArmMs  = millis();
        ismFskSyncMs = 0;
    }

    void ismFskStep() {
        const uint32_t now = millis();
        if (digitalRead(RADIO_DIO1_PIN) == HIGH) {
            const uint32_t irq = radio.getIrqFlags();
            if (irq & RADIOLIB_SX126X_IRQ_RX_DONE) {
                uint8_t raw[48];
                const uint8_t len = ismFskLen();
                uint8_t off = 0;
                radio.getPacketLength(true, &off);
                radio.readBuffer(raw, len, off);
                const int16_t rp = (int16_t)radio.getRSSI(true);
                ismFskArm();                                // od razu na nastepna ramke, potem dekodowanie
                ismSignals++;
                const bool ok = ismEco() ? rtlFskDecode(raw, len, rp, ismHz) > 0 : ismBresser7(raw, rp);
                if (!ok) {
                    ismFskBad++;
                    ismUnknownN++;
                    snprintf(ismUnk, sizeof(ismUnk), "FSK %.2f%s: bez sumy %02X %02X %02X %02X %02X %02X, %d dBm",
                             ismHz / 1e6, ismEco() ? " Ecowitt" : "", raw[0], raw[1], raw[2], raw[3], raw[4], raw[5], (int)rp);
                    ismUnkMs = now;
                }
                uiDirty = true;
            } else if (irq & RADIOLIB_SX126X_IRQ_SYNC_WORD_VALID) {
                ismFskSyncMs = now;
                ismFskSync++;
                radio.clearIrqStatus(RADIOLIB_SX126X_IRQ_SYNC_WORD_VALID);
            } else {
                radio.clearIrqStatus(RADIOLIB_SX126X_IRQ_ALL);
            }
        }
        const bool rxing = ismFskSyncMs && now - ismFskSyncMs < 200;     // 27 B przy 8,2 kbit/s = 26 ms
        if (!rxing && now - ismFskArmMs > 4000) ismFskArm();            // jak SONDA: po pakiecie uklad czasem gluchnie
    }

    void ismRadioFsk() {                                    // nasluch OOK stop, radio w pakietowym FSK (czestotliwosc N)
        if (ismFsk) return;
        ismStop();
        calibrate(ismHz - 2000000UL, ismHz + 2000000UL);
        ismFsk = true;
        ismFskArm();
    }

    void ismRadioOok() {                                    // z powrotem nasluch OOK 433 (radio jak przy wejsciu do WIDMA)
        if (!ismFsk) return;
        ismFsk = false;
        radioInit(ismScan ? 433920000UL : ismHz);
        ismTune();
        ismStart();
    }

    const char* ismModName() {
        return ismFskMode == 0 ? "OOK" : (ismFskMode == 1 ? "FSK Bresser" : "FSK Ecowitt");
    }

    void ismSetMode(uint8_t md) {                   // 20.11: modulacja na biezacej czestotliwosci (N jej nie zmienia)
        ismBgWin = false;
        ismFskMode = md % 3;                        // przed ismRadioFsk (parametry radia wg Bresser / Ecowitt)
        if (ismFskMode) {
            ismScan = false;                        // SKAN pasma 433 jest tylko dla OOK
            ismFsk = false;                         // Bresser <-> Ecowitt: radio od nowa z innymi parametrami
            ismRadioFsk();
            ismSlideSet(false);
        } else {
            ismRadioOok();
        }
        statusMsg = String(ismFskMode == 0 ? "OOK (rtl_433)" : (ismFskMode == 1 ? "FSK Bresser 7in1" :
                    "FSK Ecowitt / Fine Offset")) + " na " + fmtMHz(ismHz, 3) + " MHz";
        uiDirty = true;
    }

    void ismLeave() {
        ismBgWin = false;
        if (ismFsk) {                                       // 15.11: z trybu FSK - radio jak przy wejsciu do WIDMA
            ismFsk = false;
            radioInit(ismHz);
        }
        ismBoostEnd(true);
        ismStop();                              // najpierw koniec nasluchu (szyna SPI wolna)
        ismSave(false);                         // 15.11: lista zostaje po wylaczeniu (zapis w tle)
        _setRawPulsesCallback(nullptr);
        SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
        ookWriteReg(0x089B, 1);                 // domyslne odswiezanie RSSI (widmo, miernik)
        SPI.endTransaction();
        if (ismFromMenu) {                      // z Dodatkow / skrotu T: wyjscie z WIDMO tam, skad weszlo
            int back = ismBackMenu;
            exit();
            menuDisplay = back;
            menuTime    = millis();
            return;
        }
        screen = SCR_SPEC;
        radio.standby();
        setBw(bwIdx);
        spMark = -1;
        spApplyRange();
        TFTCANVAS_Utils::invalidate();
        uiDirty = true;
    }

    // --- POGODA (P, uzytkownik 15.11): czujniki pogody z ramek w poblizu, duze kafelki + wykres; naglowek = zrodlo

    bool            ismWx = false;
    char            ismWxKey[56] = "";              // wybrany czujnik (klucz model|id|kanal - lista zmienia kolejnosc)

    int ismWxList(int* idx) {                       // czujniki z pogoda, od ostatnio slyszanego
        int n = 0;
        for (int i = 0; i < ismCount; i++) if (ismMsgs[i].wx) idx[n++] = i;
        return n;
    }

    int ismWxPos(const int* idx, int n) {
        for (int i = 0; i < n; i++) if (!strcmp(ismMsgs[idx[i]].key, ismWxKey)) return i;
        return 0;
    }

    uint16_t tempColor(float t) {
        if (t < 0.0f) return 0x5D9F;                // mroz: jasnoniebieski
        if (t < 10.0f) return 0x07FF;               // chlodno: cyjan
        if (t < 20.0f) return 0x07E0;               // umiarkowanie: zielony
        if (t < 28.0f) return 0xFD20;               // cieplo: pomaranczowy
        return 0xF800;                              // goraco: czerwony
    }

    int textW(const String& t) {                    // szerokosc napisu w biezacej czcionce
        int16_t x1, y1;
        uint16_t w, h;
        g().getTextBounds(t.c_str(), 0, 0, &x1, &y1, &w, &h);
        return w;
    }

    void bigValue(int x, int base, const String& v, const String& unit, bool deg, uint16_t c) {
        TFTCANVAS_Utils::fontHuge();
        int w = textW(v);
        txt(x, base, v, c, 3);
        int ux = x + w + 6;
        if (deg) {
            g().drawCircle(ux + 3, base - 30, 4, c);
            g().drawCircle(ux + 3, base - 30, 3, c);
            ux += 10;
        }
        txt(ux, base, unit, c, 2);
    }

    void drawThermo(int x, int y, uint16_t c) {     // termometr: x = srodek, y = gora
        g().drawRoundRect(x - 5, y, 11, 36, 5, c);
        g().fillCircle(x, y + 40, 8, c);
        g().fillRect(x - 2, y + 12, 5, 28, c);
    }

    void drawDrop(int x, int y, uint16_t c) {       // kropla: x = srodek, y = gora
        g().fillTriangle(x, y, x - 10, y + 22, x + 10, y + 22, c);
        g().fillCircle(x, y + 24, 10, c);
    }

    void drawWxGraph(const IsmMsg& m, int y0, int y1) {    // historia temperatury (kolor) i wilgotnosci (niebieska)
        g().drawRect(2, y0, 316, y1 - y0, C_GRID);
        if (m.hn < 2) {
            txt(8, y0 + (y1 - y0) / 2 - 4, "wykres: po kilku ramkach (co najmniej 20 s odstepu)", C_DIM, 0);
            return;
        }
        float tmin = 1e9f, tmax = -1e9f;
        for (int i = 0; i < m.hn; i++) if (!isnan(m.hT[i])) {
            tmin = min(tmin, m.hT[i]);
            tmax = max(tmax, m.hT[i]);
        }
        bool hasT = tmin < 1e8f;
        if (hasT && tmax - tmin < 2.0f) {
            float c = (tmax + tmin) / 2;
            tmin = c - 1.0f;
            tmax = c + 1.0f;
        }
        const int gx0 = 34, gx1 = 286, gy0 = y0 + 4, gy1 = y1 - 12;
        uint32_t t0 = m.hMs[0], t1 = m.hMs[m.hn - 1];
        if (t1 <= t0) t1 = t0 + 1;
        auto xOf = [&](int i) { return gx0 + (int)((uint64_t)(m.hMs[i] - t0) * (gx1 - gx0) / (t1 - t0)); };
        int px = -1, py = 0, hx = -1, hy = 0;
        for (int i = 0; i < m.hn; i++) {
            int x = xOf(i);
            if (hasT && !isnan(m.hT[i])) {
                int y = gy1 - (int)((m.hT[i] - tmin) * (gy1 - gy0) / (tmax - tmin));
                if (px >= 0) g().drawLine(px, py, x, y, tempColor(m.hT[i]));
                g().fillCircle(x, y, 1, tempColor(m.hT[i]));
                px = x;
                py = y;
            }
            if (!isnan(m.hH[i])) {
                int y = gy1 - (int)(m.hH[i] * (gy1 - gy0) / 100.0f);
                if (hx >= 0) g().drawLine(hx, hy, x, y, 0x339F);
                hx = x;
                hy = y;
            }
        }
        if (hasT) {
            txt(4, gy0, String(tmax, 1), C_DIM, 0);
            txt(4, gy1 - 7, String(tmin, 1), C_DIM, 0);
        }
        txt(290, gy0, "100%", 0x339F, 0);
        txt(296, gy1 - 7, "0%", 0x339F, 0);
        txt(gx0, y1 - 10, "ostatnie " + ismAgo(t1 - t0) + "  (" + String(m.hn) + " pkt)  temperatura / wilgotnosc", C_DIM, 0);
    }

    void drawIsmSlider() {                          // 15.11: SKAN - suwak w dolnym pasku (wolac z ismSlideLock)
        const int x0 = 74, y0 = 229, w = 60, h = 8;
        g().fillRect(x0, y0, w, h, C_STATUS);
        g().drawRect(x0, y0, w, h, C_DIM);
        g().fillRect(ismSlideMarkX(), y0 + 2, 12, h - 4, C_ACT);   // tam i z powrotem: 23 pozycje co 2 px
    }


    void ismSlideLockTake() {
        if (ismSlideLock) xSemaphoreTake(ismSlideLock, portMAX_DELAY);
    }

    void ismSlideLockGive() {
        if (ismSlideLock) xSemaphoreGive(ismSlideLock);
    }

    void ismSlideSet(bool on) {                     // petla: suwak widoczny / nie (wylaczenie pod blokada)
        if (on == ismSlideOn) return;
        if (on) {
            ismSlideOn = true;
            return;
        }
        ismSlideLockTake();                         // nasluch nie jest w trakcie rysowania / wysylki suwaka
        ismSlideOn = false;
        ismSlideLockGive();
    }

    void drawAsk(const String& q) {                 // 15.11: pytanie jak na mapie APRS (ten sam wyglad i klawisze)
        g().fillRect(0, 0, 320, 22, 0xA000);
        txt(3, 2, q, 0xFFFF, 0);
        txt(3, 12, "ENTER = tak      Backspace = nie", 0xFFE0, 0);
    }

    String ismFreq(const IsmMsg& m) {               // 15.11 (uzytkownik): skad przyszla ostatnia ramka, "433.92"
        const char* mz = strstr(m.json, "\"mhz\":");
        if (!mz) return "?";                        // wpis sprzed tej wersji (do nastepnej ramki)
        return String(atof(mz + 6), 2);
    }

    void drawWeather() {
        TFTCANVAS_Utils::clear();
        const uint32_t now = millis();
        drawTop("POGODA  z czujnikow ISM");
        static int idx[ISM_N];                      // 17.11: 500 wpisow - nie na stosie petli
        int n = ismWxList(idx);
        if (!n) {
            txt(10, 70, "Brak czujnikow pogody w poblizu.", C_DIM, 0);
            txt(10, 84, "Czekam na ramki termometrow i stacji pogody", C_DIM, 0);
            txt(10, 98, "(433 MHz OOK, dekodery rtl_433).", C_DIM, 0);
            drawBottom2("P lista urzadzen  Q wstecz  I info", "");
            return;
        }
        int sel = ismWxPos(idx, n);
        const IsmMsg& m = ismMsgs[idx[sel]];
        strncpy(ismWxKey, m.key, sizeof(ismWxKey) - 1);
        bool stale = now - m.ms > 600000;           // ponad 10 min bez ramki: szare
        // naglowek: skad dane
        txt(3, 25, ("Z: " + String(m.l1)).substring(0, 53), stale ? C_DIM : C_TEXT, 0);
        String l2 = ismFreq(m) + " MHz  " + String(m.rssi) + " dBm  " + ismAgo(now - m.ms) + " temu";
        if (m.bat == 0) l2 += "  BAT. SLABA";
        txt(3, 35, l2.substring(0, 46), m.bat == 0 ? C_PEAK : C_DIM, 0);
        txt(320 - 6 * (String(sel + 1).length() + String(n).length() + 1) - 3, 35, String(sel + 1) + "/" + String(n), C_ACT, 0);
        // kafelki: temperatura i wilgotnosc
        const int y0 = 46;
        uint16_t ct = stale ? C_DIM : ((m.wx & 1) ? tempColor(m.temp) : C_DIM);
        g().drawRoundRect(2, y0, 186, 70, 6, C_GRID);
        drawThermo(18, y0 + 10, ct);
        if (m.wx & 1) bigValue(34, y0 + 52, String(m.temp, 1), "C", true, ct);
        else txt(40, y0 + 40, "brak temperatury", C_DIM, 0);
        uint16_t ch = stale ? C_DIM : 0x339F;
        g().drawRoundRect(192, y0, 126, 70, 6, C_GRID);
        drawDrop(208, y0 + 14, (m.wx & 2) ? ch : C_GRID);
        if (m.wx & 2) bigValue(224, y0 + 52, String((int)lroundf(m.hum)), "%", false, ch);
        else txt(224, y0 + 40, "brak", C_DIM, 0);
        // stacja pogody: wiatr, opad, cisnienie
        int gy = 122;
        if (m.wx & (4 | 8 | 16)) {
            const int y2 = 120;
            int x = 2;
            if (m.wx & 4) {                         // roza: kreska od strony, z ktorej wieje
                g().drawRoundRect(x, y2, 156, 46, 6, C_GRID);
                const int cx = x + 24, cy = y2 + 23, r = 18;
                g().drawCircle(cx, cy, r, C_DIM);
                txt(cx - 2, cy - r - 1, "N", C_DIM, 0);
                float a = m.windDir * DEG_TO_RAD;
                int ex = cx + (int)lroundf(r * sinf(a)), ey = cy - (int)lroundf(r * cosf(a));
                g().drawLine(ex, ey, cx, cy, C_TEXT);
                g().fillCircle(cx, cy, 3, C_TEXT);
                txt(x + 48, y2 + 8, "wiatr " + String(m.windAvg, 1) + " km/h", C_TEXT, 0);
                if (m.windMax > 0) txt(x + 48, y2 + 20, "porywy " + String(m.windMax, 1) + " km/h", C_DIM, 0);
                txt(x + 48, y2 + 32, "z " + String((int)lroundf(m.windDir)) + " st.", C_DIM, 0);
                x += 160;
            }
            if (m.wx & 8) {
                g().drawRoundRect(x, y2, 76, 46, 6, C_GRID);
                drawDrop(x + 12, y2 + 8, 0x339F);
                txt(x + 26, y2 + 10, "opad", C_DIM, 0);
                txt(x + 26, y2 + 24, String(m.rain, 1), C_TEXT, 0);
                txt(x + 26, y2 + 34, "mm", C_DIM, 0);
                x += 80;
            }
            if (m.wx & 16) {
                g().drawRoundRect(x, y2, 316 - x + 2, 46, 6, C_GRID);
                txt(x + 6, y2 + 10, "cisnienie", C_DIM, 0);
                txt(x + 6, y2 + 26, String(m.press, 1) + " hPa", C_TEXT, 0);
            }
            gy = 170;
        }
        drawWxGraph(m, gy, 214);
        drawBottom2("W/S inny czujnik  P lista  N czest.  Q wstecz", "I info  (dane z ramek rtl_433, tylko odbior)");
    }

    void drawIsm() {
        if (ismWx) {
            drawWeather();
            return;
        }
        ismSlideLockTake();                         // 15.11: czyszczenie + suwak naraz (nasluch wysyla go w trakcie)
        TFTCANVAS_Utils::clear();
        if (ismScan && !ismFskOnly()) drawIsmSlider();
        ismSlideLockGive();
        const uint32_t now = millis();
        drawTop(ismFskOnly() ? (ismEco() ? "ISM ECOWITT " : "ISM BRESSER ") + fmtMHz(ismHz, 3) :
                (ismScan ? String("DEKODER ISM SKAN 433") : "DEKODER ISM " + fmtMHz(ismHz, 3)), true, true);
        String s1 = ismFskOnly() ? String(ismEco() ? "Ecowitt 17,24 kbit/s  synchr. " : "Bresser 7in1 8,2 kbit/s  synchr. ") +
                    String(ismFskSync) + "  bez sumy " +
                    String(ismFskBad) :
                    (ismFloor > 0 ? "szum " + dbm(-ismFloor / 2.0f) + " dBm" : String("mierze szum")) + "  prog +" +
                    String(ismTrigDb) + " dB  " +
                    (ismScan ? String("SKAN 5x467 kHz") : "pasmo " + String((int)lroundf(ISM_BW[ismBwIdx])) + " kHz");
        txt(3, 25, s1, C_DIM, 0);
        txt(3, 35, "sygn. " + String(ismSignals) + "  rozpozn. " + String(ismDecodedN) + "  nieznane " + String(ismUnknownN) +
                   "  zakl. " + String(ismNoiseN), C_DIM, 0);      // 15.11: zaklocenia osobno (nie ida do dekoderow)
        if (ismDetail && ismCount) {
            if (ismSel >= ismCount) ismSel = ismCount - 1;
            const IsmMsg& m = ismMsgs[ismSel];
            txt(3, 60, String(m.l1).substring(0, 28), C_TEXT, 1);
            txt(3, 66, "ostatnio " + ismAgo(now - m.ms) + " temu, odebrano " + String(m.cnt) + "x, " + String(m.rssi) + " dBm",
                C_DIM, 0);
            JsonDocument doc;
            int y = 78;
            if (!deserializeJson(doc, m.json)) {
                for (JsonPair kv : doc.as<JsonObject>()) {
                    const char* k = kv.key().c_str();
                    if (!strcmp(k, "time_ms") || !strcmp(k, "duration")) continue;
                    String line = !strcmp(k, "mhz") ? "czestotliwosc (okno): " + ismVal(kv.value()) + " MHz"
                                                    : String(k) + ": " + ismVal(kv.value());
                    while (line.length() && y <= 204) {
                        txt(6, y, line.substring(0, 52), C_TEXT, 0);
                        line = line.length() > 52 ? "  " + line.substring(52) : String("");
                        y += 10;
                    }
                    if (y > 204) break;
                }
            }
            drawBottom2("W/S inne  ENTER / Q lista  I info", "N czest. B pasmo E/R prog K czysc");
            return;
        }
        const int Y0 = 47, ROW = 21, ROWS = 7;
        if (ismSel >= ismCount) ismSel = ismCount ? ismCount - 1 : 0;
        if (ismSel < ismTop) ismTop = ismSel;
        if (ismSel >= ismTop + ROWS) ismTop = ismSel - ROWS + 1;
        // tabela (15.11, uzytkownik: "zeby wszystko ladnie sie zmiescilo"): opis | xN | MHz | dBm | kiedy - stale kolumny
        // wyrownane do prawej, calosc w 312 px przed paskiem przewijania; MHz inna niz sluchana = pomaranczowa
        const String fqHome = String((ismScan ? 433920000UL : ismHz) / 1000000.0, 2);
        for (int r = 0; r < ROWS && ismTop + r < ismCount; r++) {
            const IsmMsg& m = ismMsgs[ismTop + r];
            int y = Y0 + r * ROW;
            if (ismTop + r == ismSel) g().fillRect(0, y - 2, 313, ROW - 1, C_SEL);
            bool fresh = now - m.ms < 120000;
            const String cnt = m.cnt < 1000 ? "x" + String(m.cnt) : "x" + String(m.cnt / 1000) + "k";     // max 4 znaki
            const String fq  = ismFreq(m);                                                                  // 6 znakow
            const String rs  = String(m.rssi);                                                              // max 4
            const String ag  = ismAgo(now - m.ms);                                                          // max 3
            txt(2, y, String(m.l1).substring(0, 30), fresh ? C_TEXT : C_DIM, 0);                         // 2..182
            txt(216 - 6 * cnt.length(), y, cnt, C_DIM, 0);                                                // ..216
            txt(258 - 6 * fq.length(), y, fq, (fq == fqHome || fq == "?") ? C_DIM : C_PEAK, 0);          // ..258
            txt(288 - 6 * rs.length(), y, rs, C_DIM, 0);                                                  // ..288
            txt(312 - 6 * ag.length(), y, ag, C_DIM, 0);                                                  // ..312
            txt(9, y + 9, String(m.l2).substring(0, 50), fresh ? C_ACT : C_DIM, 0);
        }
        if (ismCount) {                         // 15.11: pasek przewijania (gdzie jestem, czy cos jest nizej)
            const int by = Y0 - 2, bh = ROWS * ROW - 1;
            g().fillRect(315, by, 4, bh, C_GRID);
            int th = ismCount > ROWS ? bh * ROWS / ismCount : bh;
            if (th < 8) th = 8;
            int ty = ismCount > ROWS ? by + (bh - th) * ismTop / (ismCount - ROWS) : by;
            g().fillRect(315, ty, 4, th, ismCount > ROWS ? C_TEXT : C_DIM);
            if (ismCount > ROWS) {
                String pos = String(ismSel + 1) + "/" + String(ismCount);
                txt(318 - 6 * pos.length(), 25, pos, C_TEXT, 0);
            }
        }
        if (!ismCount && ismFskOnly()) {           // 20.11: tekst wg modulacji F
            txt(14, 80, String("Czekam na ramki FSK ") + (ismEco() ? "Ecowitt / Fine Offset" : "Bresser 7in1"), C_DIM, 0);
            txt(14, 94, "na " + fmtMHz(ismHz, 3) + " MHz (stacje pogody, czujniki).", C_DIM, 0);
            txt(14, 108, "N = inna czestotliwosc, F = inna modulacja.", C_DIM, 0);
        } else if (!ismCount) {
            txt(14, 80, "Czekam na nadawanie czujnikow i pilotow OOK", C_DIM, 0);
            txt(14, 94, "(termometry, stacje pogody, dzwonki, piloty)", C_DIM, 0);
            txt(14, 108, "- dekodery rtl_433, 223 protokoly.", C_DIM, 0);
        }
        if (ismUnk[0] && now - ismUnkMs < 60000) txt(3, 196, ("? " + String(ismUnk)).substring(0, 53), C_PEAK, 0);
        // 15.11: w SKAN za "C SKAN wyl." suwak (x 74..134), reszta od x 140
        ismSlideLockTake();                         // dolny pasek zamazuje suwak - pasek i suwak naraz
        // 20.11: F w podpowiedzi (uzytkownik: "w szybkich opisach na dole dodaj f"); N czestotliwosc, F modulacja
        drawBottom2(ismFskOnly() ? String("W/S wybor ENT szczeg. P pogoda N czest. F modul.") :
                                   String("W/S wybor ENT szczeg. N czest. F modul. B pasmo"),
                    ismFskOnly() ? String("K czysc  Q wstecz  I info") :
                    (ismScan ? "C SKAN wyl.            E/R prog K czysc Q wstecz" : "C SKAN E/R prog K czysc Q wstecz I info"));
        if (ismScan && !ismFskOnly()) drawIsmSlider();
        ismSlideLockGive();
    }

    void ismClearAll();

    void keyIsm(uint8_t k) {
        ismUrgent = true;                       // obraz od razu (nasluch odda szyne SPI)
        if (ismAskClear) {                      // 15.11: ENTER = tak, cokolwiek innego = nie (jak mapa APRS)
            ismAskClear = false;
            if (k == 13) ismClearAll();
            else statusMsg = "Nie czyszcze";
            return;
        }
        if (k == 'p' || k == 'P') {                 // POGODA <-> lista urzadzen
            // 23.11 (uzytkownik): z listy / szczegolow pogoda otwiera sie na TYM czujniku (nie na pierwszym z listy);
            // zaznaczone urzadzenie bez pogody (np. dzwonek) = ostatni czujnik z widoku pogody
            if (!ismWx && ismSel >= 0 && ismSel < ismCount && ismMsgs[ismSel].wx) {
                strncpy(ismWxKey, ismMsgs[ismSel].key, sizeof(ismWxKey) - 1);
                ismWxKey[sizeof(ismWxKey) - 1] = 0;
            }
            ismWx = !ismWx;
            ismDetail = false;
            return;
        }
        if (ismWx) {                                // POGODA: W/S = inny czujnik, Q = do listy
            static int idx[ISM_N];
            int n = ismWxList(idx);
            if ((k == 181 || k == 182) && n) {
                int p = ismWxPos(idx, n);
                p = (p + (k == 182 ? 1 : n - 1)) % n;
                strncpy(ismWxKey, ismMsgs[idx[p]].key, sizeof(ismWxKey) - 1);
                return;
            }
            if (k == 180 || k == 27 || k == 8) {
                ismWx = false;
                return;
            }
        }
        switch (k) {
            case 181:
                if (ismSel > 0) ismSel--;
                break;
            case 182:
                if (ismSel + 1 < ismCount) ismSel++;
                break;
            case 183: case 13:
                if (ismCount) ismDetail = !ismDetail;
                break;
            case 180: case 27: case 8:
                if (ismDetail) ismDetail = false;
                else ismLeave();
                break;
            case 'f': case 'F':                     // 20.11: modulacja OOK -> FSK Bresser -> FSK Ecowitt (ta sama czest.)
                ismSetMode(ismFskMode + 1);
                break;
            case 'c': case 'C':                     // 15.11: SKAN calego pasma 433 <-> jedno okno
                if (ismFskOnly()) {
                    statusMsg = "SKAN tylko dla OOK (F = modulacja)";
                    break;
                }
                ismScan = !ismScan;
                ismTune();
                statusMsg = ismScan ? "SKAN 433,05-434,79 MHz (5 okien x 467 kHz)" : "SKAN wylaczony: " + fmtMHz(ismHz, 3) + " MHz";
                break;
            case 'n': case 'N': {                   // 20.11: czestotliwosc dla kazdej modulacji (F jej nie zmienia)
                uint8_t i = 0;
                while (i < 4 && ISM_PRESET[i] != ismHz) i++;
                if (ismScan) {                      // ze SKAN: najpierw biezaca czestotliwosc
                    ismScan = false;
                    i = (i + 3) % 4;
                }
                ismHz = ISM_PRESET[(i + 1) % 4];
                if (ismFskOnly()) {                 // FSK: radio od nowa na nowej czestotliwosci (kalibracja obrazu)
                    ismFsk = false;
                    ismRadioFsk();
                } else {
                    ismTune();
                }
                statusMsg = "Czestotliwosc " + fmtMHz(ismHz, 3) + " MHz, " + ismModName() +
                            (ismHz == 868300000UL && !ismFskOnly() ? " (Bresser/Ecowitt: F)" : "");
                break;
            }
            case 'b': case 'B':
                if (ismFskOnly()) {
                    statusMsg = "FSK: pasmo stale 156 kHz (B tylko dla OOK)";
                    break;
                }
                if (ismScan) {
                    statusMsg = "SKAN: pasmo stale 467 kHz (C wylacza SKAN)";
                    break;
                }
                ismBwIdx = (ismBwIdx + 1) % ISM_BW_N;
                ismTune();
                statusMsg = "Pasmo " + String(ISM_BW[ismBwIdx], 1) + " kHz";
                break;
            case 'e': case 'E':
                ismTrigDb = ismTrigDb - 2 < 4 ? 4 : ismTrigDb - 2;
                statusMsg = "Prog +" + String(ismTrigDb) + " dB nad szumem (czulej)";
                break;
            case 'r': case 'R':
                ismTrigDb = ismTrigDb + 2 > 30 ? 30 : ismTrigDb + 2;
                statusMsg = "Prog +" + String(ismTrigDb) + " dB nad szumem";
                break;
            case 'k': case 'K':                     // 15.11: najpierw pytanie (jak na mapie APRS)
                ismAskClear = true;
                break;
            default:
                break;
        }
    }

    void ismClearAll() {                            // 15.11: WSZYSTKO - lista, wykresy pogody, liczniki i plik (po ENTER)
        ismCount = 0;
        ismSel = ismTop = 0;
        ismDetail = false;
        ismSignals = ismDecodedN = ismUnknownN = 0;
        ismNoiseN = 0;
        ismUnk[0] = 0;
        ismWxKey[0] = 0;
        ismPendUtc = 0;
        ismDirty = false;
        portENTER_CRITICAL(&ismMux);                // wyniki sprzed K jeszcze w kolejkach - tez won
        ismQt = ismQh;
        ismUt = ismUh;
        portEXIT_CRITICAL(&ismMux);
        ismSaveWait();                              // zapis w tle nie moze odtworzyc pliku po K
        SPIFFS.remove(ISM_FILE);
        SPIFFS.remove(ISM_TMP);
        statusMsg = "Wyczyszczono: lista, wykresy, liczniki, zapis";
    }

    #ifdef DEV_DIAG
    void rtlDiagCb(char* m) {
        Serial.printf("#RTL %s\n", m);
    }

    void ookDiagDecode(uint32_t from, uint32_t to, int thr, int thrOff, double us, int best) {
        if (!rtlInit()) {
            Serial.print("#RTL brak dekoderow\n");
            return;
        }
        _setCallback(rtlDiagCb, rtlMsg, sizeof(rtlMsg));
        _setRawPulsesCallback(nullptr);
        rtlVerbose = true;
        ookPackages(from, to, thr, thrOff, us, best);
        delay(400);
        rtlVerbose = false;
        if (screen == SCR_ISM) ismHooks();
    }

    void diagIsm() {
        Serial.printf("#ISM ekran=%d hz=%u bw=%.1f szum=%.1f prog=%d sygn=%u rozp=%u niezn=%u lista=%d sel=%d szczeg=%d info=%d skan=%d okna=%u/%u/%u/%u/%u kolejka=%u/%ums fsk=%d/%u/%u tlo=%u/%u/%u suwak=%u/%u/%u/%u.%u.%u.%u zakl=%u kol=%u/%u/%u/%d ust=%d/%d/%d/%d/%d poz=%d/%u duchy=%u/%u dek=%u/%u/%u RAM %u\n",
                      screen == SCR_ISM ? 1 : 0, (unsigned)ismHz, ISM_BW[ismBwIdx], ismFloor > 0 ? -ismFloor / 2.0f : 0.0f,
                      ismTrigDb, (unsigned)ismSignals, (unsigned)ismDecodedN, (unsigned)ismUnknownN, ismCount, ismSel,
                      ismDetail ? 1 : 0, infoOn ? 1 : 0, ismScan ? 1 : 0, (unsigned)ismScanHits[0], (unsigned)ismScanHits[1],
                      (unsigned)ismScanHits[2], (unsigned)ismScanHits[3], (unsigned)ismScanHits[4], (unsigned)ismQDrop,
                      (unsigned)ismQWaitMs, (int)ismFskMode, (unsigned)ismFskSync,
                      (unsigned)ismFskBad, (unsigned)ismBgN, (unsigned)ismBgOk, (unsigned)ismBgPeriod, (unsigned)ismSlideN, (unsigned)ismSlideLate, (unsigned)ismSlideMaxGap, (unsigned)ismSlideLateW[0],
                      (unsigned)ismSlideLateW[1], (unsigned)ismSlideLateW[2], (unsigned)ismSlideLateW[3], (unsigned)ismNoiseN,
                      (unsigned)ismColN, (unsigned)ismColGain, (unsigned)ismColDup, ismCollide ? 1 : 0,
                      ismTrigLeaky ? 1 : 0, ismSmooth ? 1 : 0, (int)ismTMin, (int)ismSideEvery, ismSlideSafe ? 1 : 0,
                      (ismLevelSplit ? 1 : 0) + (ismLevelAB ? 2 : 0), (unsigned)ismLvlN, (unsigned)ismGhostN, (unsigned)ismShadowN, (unsigned)(rtlTWaitUs / 1000), (unsigned)(rtlTDecUs / 1000), (unsigned)(rtlTRawUs / 1000), (unsigned)ESP.getFreeHeap());
        for (int i = 0; i < ismCount && i < 8; i++)
            Serial.printf("#ISML %s | %s | x%u %d\n", ismMsgs[i].l1, ismMsgs[i].l2, ismMsgs[i].cnt, ismMsgs[i].rssi);
        if (ismUnk[0]) Serial.printf("#ISMU %s\n", ismUnk);
        for (int i = 0; i < ismCount; i++) {    // wszystkie: klucz, wiek [s], ile razy, dBm, MHz okna (porownania)
            const char* mz = strstr(ismMsgs[i].json, "\"mhz\":");
            Serial.printf("#ISMA %s|%u|%u|%d|%.6s\n", ismMsgs[i].key, (unsigned)((millis() - ismMsgs[i].ms) / 1000),
                          ismMsgs[i].cnt, ismMsgs[i].rssi, mz ? mz + 6 : "-");
        }
        long fsz = -1;
        if (SPIFFS.exists(ISM_FILE)) {
            File f = SPIFFS.open(ISM_FILE, FILE_READ);
            if (f) {
                fsz = (long)f.size();
                f.close();
            }
        }
        uint32_t oldest = 0, newest = 0xFFFFFFFFu;
        for (int i = 0; i < ismCount; i++) {
            uint32_t a = (millis() - ismMsgs[i].ms) / 1000;
            if (a > oldest) oldest = a;
            if (a < newest) newest = a;
        }
        Serial.printf("#ISMF plik=%ld wczytany=%d zmiana=%d zegar=%d czekaGPS=%d najstarszy=%us najnowszy=%ds spiffs=%u/%u rekord=%u zapisuje=%d\n",
                      fsz, ismLoaded ? 1 : 0, ismDirty ? 1 : 0, ismClockOk() ? 1 : 0, ismPendUtc ? 1 : 0,
                      (unsigned)oldest, ismCount ? (int)newest : -1, (unsigned)SPIFFS.usedBytes(),
                      (unsigned)SPIFFS.totalBytes(), (unsigned)sizeof(IsmMsg), ismSaving ? 1 : 0);
    }

    void diagIsmAge(int minutes) {              // #ISMAGE min: lista starsza o min (test znikania po 24 h)
        if (!ismMsgs) {
            Serial.print("#ISMAGE brak listy\n");
            return;
        }
        ismShift((uint32_t)minutes * 60000UL);
        ismDirty = true;
        ismExpire();
        uiDirty = true;
        Serial.printf("#ISMAGE ok lista=%d\n", ismCount);
    }

    void diagIsmFill(int n) {                  // #ISMFILL n: pomiar zapisu / wczytania pelnej listy
        if (!ismMsgs || !ismCount) {
            Serial.print("#ISMFILL brak listy\n");
            return;
        }
        if (n <= 0) {                           // #ISMFILL 0: sztuczne wpisy (klucz z "#") won, prawdziwe zostaja
            int w = 0;
            for (int i = 0; i < ismCount; i++) {
                if (strchr(ismMsgs[i].key, '#')) continue;
                if (w != i) ismMsgs[w] = ismMsgs[i];
                w++;
            }
            ismCount = w;
            ismSel = ismTop = 0;
            ismDirty = true;
            uiDirty = true;
            Serial.printf("#ISMFILL ok lista=%d\n", ismCount);
            return;
        }
        if (n > ISM_N) n = ISM_N;
        const int src = ismCount;
        for (int i = ismCount; i < n; i++) {
            IsmMsg m = ismMsgs[i % src];
            char tag[16];
            snprintf(tag, sizeof(tag), "#%d", i);
            strncat(m.key, tag, sizeof(m.key) - strlen(m.key) - 1);
            strncat(m.l1, tag, sizeof(m.l1) - strlen(m.l1) - 1);
            m.ms -= 60000UL;                        // starsze niz prawdziwe (na koncu listy)
            ismMsgs[i] = m;
        }
        if (n > ismCount) ismCount = n;
        ismDirty = true;
        uiDirty = true;
        Serial.printf("#ISMFILL ok lista=%d\n", ismCount);
    }

    void diagIsmSave() {                        // #ISMSAVE: zapis od razu
        ismDirty = true;
        ismSave(false);
        Serial.printf("#ISMSAVE start %d\n", ismSaving ? 1 : 0);
    }

    void diagOok(const String& a) {
        if (ismTask) {
            Serial.print("#OOK najpierw wyjdz z dekodera ISM\n");
            return;
        }
        uint32_t hz = 433920000UL, waitMs = 10000, capMs = 400;
        float bwk = 234.3f;
        int trigDb = 10, fast = 1;
        sscanf(a.c_str(), "%u %f %u %u %d %d", (unsigned*)&hz, &bwk, (unsigned*)&waitMs, (unsigned*)&capMs, &trigDb, &fast);
        if (!active || !radioOk) {
            Serial.print("#OOK najpierw WIDMO\n");
            return;
        }
        if (!ookBuf) ookBuf = (uint8_t*)heap_caps_malloc(OOK_N, MALLOC_CAP_SPIRAM);
        if (!ookBuf) {
            Serial.print("#OOK brak pamieci\n");
            return;
        }
        uint32_t prevHz = tunedHz;
        radio.standby();
        int16_t e = radio.setRxBandwidth(bwk);
        tuneTo(hz);
        delay(5);
        SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
        uint8_t r89b = ookReadReg(0x089B), r8ac = ookReadReg(0x08AC);
        if (fast) ookWriteReg(0x089B, 0);
        // szum: mediana 4000 probek
        static uint16_t hist[256];
        memset(hist, 0, sizeof(hist));
        for (int i = 0; i < 4000; i++) hist[ookRssiRaw()]++;
        int acc = 0, floorRaw = 255;
        for (int v = 255; v >= 0; v--) {            // wiekszy kod = slabiej: mediana od najslabszych
            acc += hist[v];
            if (acc >= 2000) { floorRaw = v; break; }
        }
        int thr = floorRaw - 2 * trigDb;            // kod < thr = sygnal (2 kody na dB)
        if (thr < 1) thr = 1;
        uint32_t head = 0, trigIdx = 0;
        bool trig = false;
        int run = 0;
        int64_t t0 = esp_timer_get_time(), tTrig = 0;
        while (true) {
            uint8_t v = ookRssiRaw();
            ookBuf[head % OOK_N] = v;
            head++;
            if (!trig) {
                if (v < thr) {
                    if (++run >= 3) {
                        trig = true;
                        trigIdx = head;
                        tTrig = esp_timer_get_time();
                    }
                } else {
                    run = 0;
                }
                if ((head & 1023) == 0 && esp_timer_get_time() - t0 > (int64_t)waitMs * 1000) break;
            } else if ((head & 255) == 0 && esp_timer_get_time() - tTrig > (int64_t)capMs * 1000) {
                break;
            }
        }
        int64_t t1 = esp_timer_get_time();
        ookWriteReg(0x089B, r89b);
        SPI.endTransaction();
        double us = (double)(t1 - t0) / head;       // us na probke
        Serial.printf("#OOK hz=%u bw=%.1f (blad %d) szybki=%d reg089B=%02X reg08AC=%02X probek=%u okres=%.2f us szum=%.1f dBm prog=%.1f dBm wyzw=%d\n",
                      (unsigned)hz, bwk, (int)e, fast, r89b, r8ac, (unsigned)head, us, -floorRaw / 2.0, -thr / 2.0, trig ? 1 : 0);
        if (trig) {
            uint32_t pre = (uint32_t)(20000.0 / us);    // 20 ms przed wyzwoleniem
            uint32_t from = trigIdx > pre ? trigIdx - pre : 0;
            if (head - from > OOK_N) from = head - OOK_N;
            int thrOff = thr + 6;                   // histereza 3 dB
            bool on = false;
            uint32_t last = from, nP = 0;
            int best = 255;
            String line = "#OOKP";
            int inLine = 0;
            for (uint32_t i = from; i < head; i++) {
                uint8_t v = ookBuf[i % OOK_N];
                if (v < best) best = v;
                bool now = on ? (v < thrOff) : (v < thr);
                if (now != on) {
                    uint32_t d = (uint32_t)((i - last) * us);
                    if (i != from) {
                        line += String(on ? " +" : " -") + d;
                        if (++inLine >= 24) {
                            Serial.print(line + "\n");
                            line = "#OOKP";
                            inLine = 0;
                        }
                        if (on) nP++;
                    }
                    on = now;
                    last = i;
                    if (nP > 600) break;
                }
            }
            if (inLine) Serial.print(line + "\n");
            Serial.printf("#OOKS impulsow=%u szczyt=%.1f dBm\n", (unsigned)nP, -best / 2.0);
            ookDiagDecode(from, head, thr, thrOff, us, best);
            // podglad: 1 znak = 50 us, od 1 ms przed wyzwoleniem, 600 znakow
            String w = "#OOKW ";
            uint32_t st = trigIdx > (uint32_t)(1000.0 / us) ? trigIdx - (uint32_t)(1000.0 / us) : 0;
            for (int c = 0; c < 600; c++) {
                uint32_t i0 = st + (uint32_t)(c * 50.0 / us), i1 = st + (uint32_t)((c + 1) * 50.0 / us);
                if (i1 > head) break;
                int mn = 255;
                for (uint32_t i = i0; i < i1; i++) if (ookBuf[i % OOK_N] < mn) mn = ookBuf[i % OOK_N];
                w += mn < thr ? '#' : (mn < thr + 8 ? '+' : '.');
                if (w.length() >= 106) {
                    Serial.print(w + "\n");
                    w = "#OOKW ";
                }
            }
            if (w.length() > 6) Serial.print(w + "\n");
        }
        Serial.print("#OOK koniec\n");
        radio.standby();
        setBw(bwIdx);
        tuneTo(prevHz ? prevHz : hz);
    }
    #endif

    #ifdef DEV_DIAG
    void diagSonde(double lat, double lon, float alt) {         // #Q: jak zdekodowana ramka RS41 z pozycja
        const uint32_t now = millis();
        if (!sn.id[0]) {
            strcpy(sn.id, "TEST123");
            sn.type = ST_RS41;
        }
        sn.lat   = lat;
        sn.lon   = lon;
        sn.vu    = sn.posMs ? (float)(alt - sn.alt) : 5.0f;
        sn.alt   = alt;
        sn.posMs = sn.idMs = now;
        sn.frameNr++;
        #ifdef HAS_MAP
            MAP_Utils::sondePoint(lat, lon, alt);
        #endif
        Serial.printf("#SONDA %.5f %.5f %.0f\n", lat, lon, (double)alt);
    }
    #endif

    void keySonde(uint8_t k) {
        switch (k) {
            case 181: case 182:                     // kanal +-10 kHz (inna sonda: dane od nowa)
                snFreq = k == 181 ? snFreq + 10000UL : snFreq - 10000UL;
                snResetView();
                snLocked = false;
                snVarMs  = millis();
                calibrate(snFreq - 2000000UL, snFreq + 2000000UL);
                snBrNow = 0;
                snBwNow = 0.0f;
                snArm();
                statusMsg = fmtMHz(snFreq, 3) + " MHz";
                break;
            case 'j': case 'J':
                snCorr = snCorr - 500 < -9000 ? -9000 : snCorr - 500;
                snArm();
                statusMsg = "Dostrojenie " + snCorrStr() + " (J/K co 0,5k, G auto)";
                break;
            case 'k': case 'K':
                snCorr = snCorr + 500 > 9000 ? 9000 : snCorr + 500;
                snArm();
                statusMsg = "Dostrojenie " + snCorrStr() + " (J/K co 0,5k, G auto)";
                break;
            case 'g': case 'G': snAutoTune(false); break;
            case 'o': case 'O':                     // dostrojenie na zero
                snCorr = 0;
                snArm();
                statusMsg = "Dostrojenie 0";
                break;
            case 'b': case 'B': {
                const uint8_t vt = SV_TYPE[snVar];
                snBw[vt] = (snBw[vt] + 1) % SN_BW_N;
                snArm();
                statusMsg = "Pasmo " + String(SN_BW[snBw[vt]], 1) + " kHz dla " + ST_NAMES[vt];
                break;
            }
            case 't': case 'T':
                snTypeSel = (snTypeSel + 1) % ST_N;
                snLocked  = false;
                if (!snVarAllowed(snVar)) snVar = snNextVar(snVar);
                snVarMs = millis();
                snArm();
                statusMsg = "Typ sondy: " + String(ST_NAMES[snTypeSel]) + (snTypeSel ? "" : " (wszystkie po kolei)");
                break;
            case 'n': case 'N':                     // 14.11: z I na N (od nowa) - I = INFO
                snLocked = false;
                snVarMs  = millis();
                statusMsg = "Szukam typu i polaryzacji od nowa";
                break;
            case 'f': case 'F': freqEnter(); break;
            #ifdef HAS_MAP
            case 'm': case 'M': sondeMapEnter(); break;     // 14.11: sonda na mapie (miernik: w prawo)
            case 183: {
            #else
            case 'm': case 'M': case 183: {
            #endif
                uint32_t f = snFreq;
                snLeave();
                meterEnter(f);                      // sonda na ziemi nadaje dalej: szukanie jak lisa
                break;
            }
            case 'c': case 'C': snLeave(); scanEnter(L_SONDY); break;
            case 180: case 27: case 8: snLeave(); backToSpectrum(); break;
            default: break;
        }
    }

    // ------------------------------------------------------------------ wpisywanie czestotliwosci

    String freqBuf;
    String freqErr;
    uint8_t     freqMode = 0;               // 0 czestotliwosc, 1 poczatek zakresu widma, 2 koniec
    uint32_t    rangeLoEntry = 0;

    char keyDigit(char c) {                     // jak w POCSAG/GLOS: cyfry z liter W..C (bez Alt), O = 0, M = kropka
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
            case 'o': case 'O': return '0';
            case 'm': case 'M': case ',': return '.';
            default: return c;
        }
    }

    void drawFreq() {
        TFTCANVAS_Utils::clear();
        if (freqMode) {                         // zakres widma od-do (14.11)
            drawTop(freqMode == 1 ? "ZAKRES WIDMA: OD" : "ZAKRES WIDMA: DO");
            txt(10, 70, freqBuf + "_", C_TEXT, 2);
            txt(10, 84, freqMode == 1 ? String("poczatek w MHz (150-960)") :
                        "koniec w MHz (150-960), poczatek " + fmtMHz(rangeLoEntry, 3), C_DIM, 0);
            txt(10, 100, "cyfry: W E R S D F Z X C = 1..9, O = 0, M = kropka", C_DIM, 0);
            txt(10, 112, "teraz: " + fmtMHz(spF0, 3) + " - " + fmtMHz(spHi(), 3) + " MHz", C_DIM, 0);
            txt(10, 124, "szeroki zakres: krok do 1 MHz, B szersze pasmo", C_DIM, 0);
            if (freqErr.length()) txt(10, 140, freqErr, 0xF800, 0);
            drawBottom2(freqMode == 1 ? "ENTER dalej (koniec zakresu)" : "ENTER przemiataj ten zakres",
                        "BACKSPACE kasuj  Q wroc");
            return;
        }
        drawTop("CZESTOTLIWOSC");
        txt(10, 70, freqBuf + "_", C_TEXT, 2);
        txt(10, 84, "MHz, np. 434.1 (150-960)", C_DIM, 0);
        txt(10, 100, "cyfry: W E R S D F Z X C = 1..9, O = 0, M = kropka", C_DIM, 0);
        if (freqErr.length()) txt(10, 120, freqErr, 0xF800, 0);
        drawBottom2(freqBack == SCR_SONDE ? "ENTER sonda na tej czestotliwosci" : "ENTER miernik na tej czestotliwosci",
                    "BACKSPACE kasuj  Q wroc");
    }

    void keyFreq(uint8_t k) {
        if (k == 13) {
            double v = freqBuf.toDouble();
            if (v < 150.0 || v > 960.0) {
                freqErr = "Zla czestotliwosc (150-960 MHz)";
                return;
            }
            if (freqMode == 1) {                // poczatek zakresu -> koniec
                rangeLoEntry = (uint32_t)llround(v * 1000000.0);
                freqMode = 2;
                freqBuf  = "";
                freqErr  = "";
                return;
            }
            if (freqMode == 2) {                // koniec zakresu -> przemiatanie
                uint32_t lo = rangeLoEntry, hi = (uint32_t)llround(v * 1000000.0);
                if (hi < lo) {
                    uint32_t t = lo;
                    lo = hi;
                    hi = t;
                }
                if (hi - lo < 50000UL) {
                    freqErr = "Zakres co najmniej 0.05 MHz";
                    return;
                }
                customLo = lo;
                customHi = hi;
                rangeIdx = 3;
                freqMode = 0;
                screen   = SCR_SPEC;
                spMark   = -1;
                spApplyRange();
                statusMsg = "Zakres " + fmtMHz(spF0, 3) + "-" + fmtMHz(spHi(), 3) + " MHz, krok " +
                            (spStep >= 1000000UL ? String(spStep / 1000000UL) + " MHz" : String(spStep / 1000.0f, spStep % 1000 ? 2 : 0) + " kHz");
                return;
            }
            if (freqBack == SCR_SONDE) sondeEnter((uint32_t)llround(v * 1000000.0), false);
            else meterEnter((uint32_t)llround(v * 1000000.0));
        } else if (k == 27 || k == 180 || k == 'a' || k == 'A' || (k == 8 && !freqBuf.length())) {
            freqMode = 0;
            screen = freqBack;
            if (screen == SCR_METER && toneOn) toneStart();
            if (screen == SCR_SONDE) snArm();
        } else if (k == 8) {
            if (freqBuf.length()) freqBuf.remove(freqBuf.length() - 1);
        } else {
            char c = keyDigit((char)k);
            if (((c >= '0' && c <= '9') || (c == '.' && freqBuf.indexOf('.') < 0)) && freqBuf.length() < 11) {
                freqBuf += c;
                freqErr = "";
            }
        }
    }

    void rangeEnter() {                         // O w widmie: wpisanie zakresu od-do
        freqBack = SCR_SPEC;
        freqMode = 1;
        freqBuf  = "";
        freqErr  = "";
        screen   = SCR_FREQ;
    }

    void freqEnter() {
        freqMode = 0;
        freqBack = screen;
        toneStop();
        toneHz  = 0;
        freqBuf = "";
        freqErr = "";
        screen  = SCR_FREQ;
    }

    // ------------------------------------------------------------------ klawisze

    uint8_t wasd(uint8_t k) {
        switch (k) {
            case 'w': case 'W': return 181;
            case 's': case 'S': return 182;
            case 'a': case 'A': return 180;
            case 'd': case 'D': return 183;
            default: return k;
        }
    }

    void backToSpectrum() {
        #ifdef HAS_MAP
            MAP_Utils::foxSave();               // 15.11: kratki lisa zebrane w mierniku
        #endif
        toneStop();
        toneHz = 0;
        detOn  = false;
        if (bwRaw > 0) setBw(bwIdx);
        screen = SCR_SPEC;
        spApplyRange();
    }

    void keySpec(uint8_t k) {
        int mstep = spN / 320 > 0 ? spN / 320 : 1;
        switch (k) {
            case 182: spMark = spMark - mstep < 0 ? 0 : spMark - mstep; break;            // w dol = nizsza czest.
            case 181: spMark = spMark + mstep >= spN ? spN - 1 : spMark + mstep; break;   // w gore = wyzsza
            case 'z': case 'Z': spZoom(false); break;      // Z = oddal, X = przybliz (jak na mapach, uzytkownik 14.11)
            case 'x': case 'X': spZoom(true); break;
            // 20.11 (uzytkownik: "zamien ze soba y oraz u a takze J oraz K ... te po lewej na minus, te po prawej na plus"):
            // lewy klawisz = wykres mniejszy / nizej, prawy = wiekszy / wyzej (bylo odwrotnie)
            case 'y': case 'Y':                     // podloga skali w gore = wykres nizej
                dbBot = dbBot + 5 > -50 ? -50 : dbBot + 5;
                statusMsg = "Podloga " + String(dbBot) + " dBm, gora " + String(dbTop()) + " (Y-/U+)";
                break;
            case 'u': case 'U':                     // podloga skali w dol = wykres wyzej (14.11: z I - I = INFO)
                dbBot = dbBot - 5 < -150 ? -150 : dbBot - 5;
                statusMsg = "Podloga " + String(dbBot) + " dBm, gora " + String(dbTop()) + " (Y-/U+)";
                break;
            case 'k': case 'K':                     // wysokosc skali mniejsza = wykres wiekszy, wiecej szczegolow
                dbRange = dbRange - 10 < 20 ? 20 : dbRange - 10;
                statusMsg = "Wysokosc " + String(dbRange) + " dB: " + String(dbBot) + ".." + String(dbTop()) + " (J-/K+)";
                break;
            case 'j': case 'J':                     // wysokosc skali wieksza = wykres mniejszy
                dbRange = dbRange + 10 > 120 ? 120 : dbRange + 10;
                statusMsg = "Wysokosc " + String(dbRange) + " dB: " + String(dbBot) + ".." + String(dbTop()) + " (J-/K+)";
                break;
            case 183: case 13: case 'm': case 'M': meterEnter(spFreq(spMark)); break;
            case 180: exit(); break;                                                      // A / w lewo = wyjscie
            case 'n': case 'N':
                rangeIdx = (rangeIdx + 1) % rangeCount();      // 70 cm, 446, Sondy, wlasny (gdy wpisany)
                spMark = -1;
                spApplyRange();
                break;
            case 'b': case 'B': setBw((bwIdx + 1) % BW_N); break;
            case 'p': case 'P': {                   // znacznik na najsilniejszy sygnal biezacego przemiatania
                int best = -1;
                for (int i = 0; i < spN; i++) if (spCur[i] > -32768 && (best < 0 || spCur[i] > spCur[best])) best = i;
                if (best >= 0) {
                    spMark = best;
                    statusMsg = "Max " + fmtMHz(spFreq(best), 4) + " MHz " + dbm(spCur[best] / 2.0f) + " dBm";
                }
                break;
            }
            case 'v': case 'V':
                wfOn = !wfOn;
                if (wfOn && !wf) statusMsg = "Brak pamieci na wodospad";
                break;
            case 'h': case 'H':
                spHold = !spHold;
                for (int i = 0; i < MAXP; i++) spPk[i] = -32768;
                break;
            case 'c': case 'C': scanEnter(L_PMR); break;
            case 'f': case 'F': freqEnter(); break;
            case 'o': case 'O': rangeEnter(); break;                         // wlasny zakres od-do (150-960 MHz)
            case 'r': case 'R': sondeEnter(spFreq(spMark), true); break;     // dekoder radiosond na znaczniku
            case 't': case 'T': ismEnter(false); break;                      // 15.11: DEKODER ISM (czujniki, piloty OOK)
            case 27: case 8: exit(); break;
            default: break;
        }
    }

    // ------------------------------------------------------------------ LIS na mapie (14.11): M w mierniku
    //
    // Miernik pracuje dalej (pomiar, blokada, ATT, dzwiek), mape rysuje MAP_Utils. Co 1 s najmocniejszy poziom
    // ponad blokada (z ATT: z dodanym tlumieniem, gdy juz zmierzone) idzie z pozycja GPS do kratki na mapie.

    #ifdef HAS_MAP
    uint32_t    foxSecMs  = 0;
    float       foxSecMax = -200.0f;            // najmocniejszy poziom ponad blokada w biezacej sekundzie

    void foxMapEnter() {                        // 15.11: kratki zbiera miernik (foxStep) takze bez mapy - tu tylko widok
        screen     = SCR_FOXMAP;
        MAP_Utils::foxBegin(mFreq);
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "WIDMO", "lis na mapie %s MHz", fmtMHz(mFreq, 4).c_str());
    }

    void foxMapLeave() {
        MAP_Utils::foxEnd();
        screen = SCR_METER;
        TFTCANVAS_Utils::invalidate();
        uiDirty = true;
    }

    void foxStep() {
        uint32_t now = millis();
        float lvl = mShow + (attIdx > 0 ? attEst : 0.0f);
        if (mRaw > mSql && !(attIdx > 0 && attEst <= 0.0f) && lvl > foxSecMax) foxSecMax = lvl;    // lis nadaje
        MAP_Utils::foxLevel(lvl, mSql);
        if (now - foxSecMs < 1000) return;
        foxSecMs = now;
        // pierwsze 3 s bez zapisu: po przestrojeniu miernik dopiero ustala szum (blokada), szum dawal falszywa kratke
        if (now - foxStartMs >= 3000 && foxSecMax > -199.0f && gps.location.isValid() && gps.location.age() < 2000)
            MAP_Utils::foxAdd(gps.location.lat(), gps.location.lng(), foxSecMax);
        foxSecMax = -200.0f;
    }
    #endif

    void keyMeter(uint8_t k) {
        switch (k) {
            case 182: mFreq -= MSTEPS[mStepIdx]; meterTune(); mFloor = 0.0f; break;
            case 181: mFreq += MSTEPS[mStepIdx]; meterTune(); mFloor = 0.0f; break;
            case 'e': case 'E': mMargin = mMargin - 2 < 2 ? 2 : mMargin - 2; break;     // 14.11: blokada E nizej, R wyzej
            case 'r': case 'R': mMargin = mMargin + 2 > 40 ? 40 : mMargin + 2; break;
            case 180: backToSpectrum(); break;
            case 13:  mPeak = mLvl = -140.0f; mHistN = 0; break;
            case 'z': case 'Z':
                mRelOn = !mRelOn;
                mRef   = mLvl;
                statusMsg = mRelOn ? "Wzglednie: 0 dB = " + dbm(mRef) + " dBm (Z wylacza)" : String("Poziom w dBm");
                break;
            case 't': case 'T':                     // BIP -> TON -> wylaczony -> BIP
                if (!toneOn) {
                    toneOn   = true;
                    toneMode = 0;
                    toneStart();
                } else if (toneMode == 0) {
                    toneMode = 1;
                } else {
                    toneOn = false;
                    toneHz = 0;
                    toneStop();
                }
                statusMsg = String("Dzwiek: ") + (!toneOn ? "wylaczony" : (toneMode == 0 ? "BIP (szybciej = silniej)" : "TON (wyzej = silniej)"));
                break;
            case 'o': case 'O':                     // ATT wylaczony
            case 'j': case 'J':                     // ATT mniej
            case 'k': case 'K': {                   // ATT wiecej
                if (k == 'o' || k == 'O') attIdx = 0;
                else if (k == 'j' || k == 'J') attIdx = attIdx > 0 ? attIdx - 1 : 0;
                else attIdx = attIdx + 1 < ATT_N ? attIdx + 1 : ATT_N - 1;
                meterTune();
                mFloor = 0.0f;
                mSigMs = 0;
                attEst = 0.0f;
                attCalMs = millis();
                int32_t off = attOffsetHz();
                statusMsg = attIdx ? "ATT " + String(attIdx) + ": odstrojenie +" + String(off / 1000.0f, off < 10000 ? 1 : 0) +
                                     " kHz (J mniej, K wiecej, O wyl)" : String("ATT wylaczony");
                break;
            }
            case 'l': case 'L': {
                uint8_t n = 0;
                while (n < 3 && foxes[n]) n++;
                if (!n) {
                    statusMsg = "Brak zapisanych lisow: Y zapisuje biezaca";
                    break;
                }
                foxIdx = foxIdx % n;
                mFreq  = foxes[foxIdx];
                foxIdx = (foxIdx + 1) % n;
                meterTune();
                mFloor = 0.0f;
                statusMsg = "Lis " + String(foxIdx ? foxIdx : n) + "/" + String(n) + ": " + fmtMHz(mFreq, 3) + " MHz";
                break;
            }
            case 'y': case 'Y': {                   // zapisz biezaca czestotliwosc jako lisa (3 pamieci, najstarsza wypada)
                bool dup = false;
                for (uint8_t i = 0; i < 3; i++) if (foxes[i] == mFreq) dup = true;
                if (!dup) {
                    foxes[2] = foxes[1];
                    foxes[1] = foxes[0];
                    foxes[0] = mFreq;
                    settingsDirtyFox = true;
                }
                foxIdx = 0;
                statusMsg = "Lis zapisany: " + fmtMHz(mFreq, 3) + " MHz (L przelacza)";
                break;
            }
            case 'g': case 'G': mStepIdx = (mStepIdx + 1) & 3; break;              // krok strojenia (bylo R)
            #ifdef HAS_MAP
            case 'm': case 'M': foxMapEnter(); break;   // lis na mapie (heatmapa)
            #endif
            case 'b': case 'B': setBw((bwIdx + 1) % BW_N); meterTune(); mFloor = 0.0f; attEst = 0.0f; break;
            case 'f': case 'F': freqEnter(); break;
            case 'c': case 'C': scanEnter(L_PMR); break;
            case 27: case 8: backToSpectrum(); break;
            default: break;
        }
    }

    void keyScan(uint8_t k) {
        bool ch = scList <= L_DPMR;
        switch (k) {
            case 181:                               // w gore: kanal (pauza) / wykrycie wyzej
                if (ch) {
                    if (!scPause) {
                        scPause = true;
                        chSel = chLock >= 0 ? chLock : chIdx;
                        chLock = -1;
                    }
                    chSel = (chSel + chN - 1) % chN;
                } else if (detSel > 0) detSel--;
                break;
            case 182:
                if (ch) {
                    if (!scPause) {
                        scPause = true;
                        chSel = chLock >= 0 ? chLock : chIdx;
                        chLock = -1;
                    }
                    chSel = (chSel + 1) % chN;
                } else if (detSel + 1 < detN) detSel++;
                break;
            // 20.11: SQL K nizej / L wyzej jak w Radio70 i SSTV (E zostaje: nizej); R = Radio70 na wybranej transmisji
            case 'e': case 'E': case 'k': case 'K': scSql = scSql - 2 < -135 ? -135 : scSql - 2; break;
            case 'l': case 'L': scSql = scSql + 2 > -40 ? -40 : scSql + 2; break;
            case 'r': case 'R': {
                #ifdef HAS_RADIO70
                    const uint32_t hz = ch ? chFreq(scPause ? chSel : (chLock >= 0 ? chLock : chSel)) : detFreqSel();
                    if (!hz) {
                        statusMsg = "Brak wybranego sygnalu";
                        break;
                    }
                    if (hz < 430000000UL || hz > 447000000UL) {
                        statusMsg = "Radio70: tylko 430-447 MHz";
                        break;
                    }
                    logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "WIDMO", "skaner -> Radio70 %s MHz",
                               fmtMHz(hz, 5).c_str());
                    exit();                         // radio z powrotem w LoRa, potem Radio70 jak z menu
                    RADIO70_Utils::enterAt(hz, scList == L_DPMR ? 0 : 1);    // dPMR 6,25 kHz, reszta 12,5 kHz
                    return;
                #else
                    break;
                #endif
            }
            case 180: backToSpectrum(); break;
            case ' ':
                if (ch) {
                    scPause = !scPause;
                    if (scPause) chSel = chLock >= 0 ? chLock : chIdx;
                    chLock = -1;
                }
                break;
            case 'z': case 'Z':
                if (ch) {
                    int i = scPause ? chSel : (chLock >= 0 ? chLock : chSel);
                    chSkip ^= 1UL << i;
                    if (chLock == i) chLock = -1;
                    statusMsg = String("Kanal ") + String(i + 1) + ((chSkip & (1UL << i)) ? " pominiety" : " przywrocony");
                }
                break;
            case 13: case 183: case 'm': case 'M': {
                uint32_t hz = ch ? chFreq(scPause ? chSel : (chLock >= 0 ? chLock : chSel)) : detFreqSel();
                if (hz) meterEnter(hz);
                break;
            }
            case 'n': case 'N': scanEnter((scList + 1) % L_COUNT); break;
            case 'b': case 'B':
                setBw((bwIdx + 1) % BW_N);
                statusMsg = "Pasmo " + bwName();
                break;
            case 'g': case 'G':                     // dekoder radiosond na wybranym sygnale (albo ostatnia sonda; bylo R)
                if (!ch) {
                    uint32_t hz = detFreqSel();
                    sondeEnter(hz ? hz : snFreq, hz != 0);
                }
                break;
            case 27: case 8: backToSpectrum(); break;
            default: break;
        }
    }

    // ------------------------------------------------------------------ kolejka kulki

    volatile uint8_t joyQ[8];
    volatile uint8_t joyHead = 0, joyTail = 0;
    uint8_t     joyLastKey = 0;
    uint32_t    joyLastMs  = 0;

    void joystick(char key) {
        uint8_t k = (uint8_t)key;
        uint32_t t = millis();
        uint32_t gap = (k == 181 || k == 182) ? 130 : 400;    // gora/dol: znacznik/strojenie; lewo/prawo: wroc/wejdz
        if (k == joyLastKey && t - joyLastMs < gap) return;
        joyLastKey = k;
        joyLastMs  = t;
        uint8_t next = (joyHead + 1) & 7;
        if (next == joyTail) return;
        joyQ[joyHead] = k;
        joyHead = next;
    }

    // ------------------------------------------------------------------ API

    bool isActive() {
        return active;
    }

    void draw() {
        if (infoOn) {                           // 14.11: INFO na ekranie
            uiDirty = false;
            return;
        }
        if (screen == SCR_FOXMAP || screen == SCR_SONDEMAP) {     // mape lisa / sondy rysuje MAP_Utils
            uiDirty = false;
            return;
        }
        lastDrawMs = millis();
        uiDirty = false;
        #ifdef DEV_DIAG
            const uint32_t dr0 = millis();
        #endif
        if (statusMsg != statusShown) {         // nowy komunikat: od teraz 3 s
            statusShown = statusMsg;
            statusMs    = lastDrawMs;
        }
        ismDrawing = screen == SCR_ISM;
        // 15.11 ("duchy"): suwak wlaczony dopiero, gdy lista jest w buforze - inaczej nasluch dorysowywal go na starym
        // widoku (INFO, szczegoly) i wysylal na ekran; wylaczany pod blokada PRZED rysowaniem innego widoku
        const bool slideWant = screen == SCR_ISM && ismScan && !ismFskOnly() && !ismWx && !ismDetail && !infoOn &&
                               !ismAskClear && displayState;
        if (screen == SCR_ISM && !slideWant) ismSlideSet(false);
        switch (screen) {
            case SCR_SPEC:  drawSpectrum(); break;
            case SCR_METER: drawMeter(); break;
            case SCR_SCAN:  drawScan(); break;
            case SCR_FREQ:  drawFreq(); break;
            case SCR_SONDE: drawSonde(); break;
            case SCR_ISM:   drawIsm(); break;
            case SCR_FOXMAP: break;             // (wyzej: rysuje MAP_Utils)
            case SCR_SONDEMAP: break;
        }
        if (screen == SCR_ISM && ismAskClear) drawAsk("SKASOWAC LISTE ISM, WYKRESY I ZAPIS?");
        if (slideWant) ismSlideSet(true);       // lista narysowana: suwak od teraz
        ismDrawing  = false;
        #ifdef DEV_DIAG
            const uint32_t drMs = millis() - dr0;
        #endif
        if (ismTask) {                          // nasluch ISM trzyma szyne SPI: ekran najwyzej 25 ms czekania,
            bool got;                           // inaczej obraz przy nastepnym obiegu (petla nie stoi)
            const bool wake = ismUrgent;        // 16.11: po klawiszu ekran budzony (SLPOUT + DISPON)
            if (ismUrgent) {                    // po klawiszu / dotyku: nasluch oddaje szyne od razu
                ismWantBus = true;
                uint32_t w0 = millis();
                got = ismBusTake(1200);
                ismWantBus = false;
                ismUrgent  = false;
                #ifdef DEV_DIAG
                    ismBusWaitMs = millis() - w0;
                    ismDiagPush  = true;
                #endif
            } else {
                got = ismBusTake(25);
            }
            if (got) {
                #ifdef DEV_DIAG
                    const uint32_t pu0 = millis();
                #endif
                if (wake) displayWake();
                ismPushAll();                   // 15.11: caly obraz za jednym wzieciem szyny (suwak miedzy paskami)
                ismBusGive();
                ismPushPending = false;
                #ifdef DEV_DIAG                 // szyna dla ekranu + caly czas od klawisza do obrazu na ekranie
                    if (ismDiagPush) Serial.printf("#ISMD szyna po %u ms, obraz po %u ms od klawisza (rysowanie %u, wysylka %u)\n",
                                                   (unsigned)ismBusWaitMs, (unsigned)(millis() - ismKeyMs),
                                                   (unsigned)drMs, (unsigned)(millis() - pu0));
                    ismDiagPush = false;
                #endif
            } else {
                ismPushPending = true;
            }
        } else {
            TFTCANVAS_Utils::push();
        }
    }

    // 15.11 (uzytkownik: "gorny pasek, druga linijka lapie bledy"): obraz paskami po 40 wierszy z oddawaniem szyny
    // miedzy nimi - granica y=40 ciela linie licznikow (y 35-42), a nasluch potrafil trzymac szyne do 1 s: gora cyfr
    // nowa, dol stary. Teraz CALY obraz za jednym wzieciem szyny (spojny), paski dociete do granic linii tekstu, a
    // miedzy paskami petla sama wysyla suwak (nasluch czeka wtedy na szyne).
    void ismPushAll() {                         // szyna wzieta przez wolajacego
        static const int16_t Y[] = {0, 45, 87, 129, 171, 216, 240};
        displayNop();                           // 15.11: pierwszy zapis po radiu (patrz ismSlideTick)
        displayDispOn();                        // 16.11: obraz wlaczony (przeklamany bajt mogl go zgasic)
        for (int i = 0; i < 6; i++) {
            TFTCANVAS_Utils::pushRegion(0, Y[i], 320, Y[i + 1] - Y[i]);
            ISM_SHADOW(0, Y[i], 320, Y[i + 1] - Y[i], 4);
            if (ismSlideDue(2)) {               // suwak w trakcie wysylki obrazu
                ismSlideX = ismSlideMarkX();
                TFTCANVAS_Utils::pushRegion(74, 229, 60, 8);
                ISM_SHADOW(74, 229, 60, 8, 2);
                xSemaphoreGive(ismSlideLock);
            }
        }
    }

    void ismPushStrips() {                      // obraz czekajacy na szyne (wolane z petli)
        if (!ismBusTake(25)) {
            ismPushPending = true;
            return;
        }
        ismPushAll();
        ismBusGive();
        ismPushPending = false;
    }

    void ismBoost() {                           // 15.11: klawisz w ISM - petla przed dekoderami (priorytet 2 na 0,4 s)
        if (!ismTask) return;
        if (!ismBoostMs) vTaskPrioritySet(NULL, 2);
        ismBoostMs = millis() | 1;
    }

    void ismBoostEnd(bool force) {
        if (ismBoostMs && (force || millis() - ismBoostMs > 400)) {
            vTaskPrioritySet(NULL, 1);
            ismBoostMs = 0;
        }
    }

    void processKey(char key) {
        uint8_t k = (uint8_t)key;
        menuTime = millis();
        if (screen == SCR_ISM) ismBoost();      // 15.11: dekodery maja priorytet 1 - obraz po klawiszu bez czekania
        if (screen == SCR_ISM) ismUrgent = true;    // 15.11: po kazdym klawiszu obraz od razu (tez zamkniecie INFO)
        #ifdef DEV_DIAG
            ismKeyMs = millis();
        #endif
        if (infoOn) {                           // INFO: dowolny klawisz zamyka
            infoOn  = false;
            uiDirty = true;
            return;
        }
        if (screen == SCR_FREQ) {               // wpisywanie: W..C to cyfry, bez WASD i bez X = wyjscie
            if (k == 'q' || k == 'Q') k = 27;   // 14.11: Q = wstecz (anuluj wpisywanie)
            keyFreq(k);
            uiDirty = true;
            return;
        }
        #ifdef HAS_MAP
            if ((screen == SCR_FOXMAP || screen == SCR_SONDEMAP) && MAP_Utils::modal()) {
                MAP_Utils::processKey(key);     // INFO / pytanie na mapie: Backspace = "nie", nie wyjscie z mapy
                return;
            }
            if (screen == SCR_FOXMAP) {         // mapa lisa: klawisze mapy; Q / ESC / BKSP = powrot do miernika
                if (k == 27 || k == 8 || k == 'q' || k == 'Q') foxMapLeave();
                else MAP_Utils::processKey(key);
                return;
            }
            if (screen == SCR_SONDEMAP) {       // mapa sondy: klawisze mapy; Q / ESC / BKSP = powrot do SONDY
                if (k == 27 || k == 8 || k == 'q' || k == 'Q') sondeMapLeave();
                else MAP_Utils::processKey(key);
                return;
            }
        #endif
        if (screen == SCR_ISM && ismAskClear) {     // 15.11: pytanie o kasowanie - kazdy klawisz odpowiada (I, Q = nie)
            keyIsm(k);
            uiDirty = true;
            return;
        }
        if (k == 'i' || k == 'I' || k == '?') {     // 14.11 (uzytkownik): I = INFO na kazdym ekranie (? tez)
            infoOn = true;
            ismSlideSet(false);                 // 15.11: suwak nie rysuje sie na stronie INFO
            ismWantBus = true;                  // 15.11: nasluch oddaje szyne od razu (nagranie trwa do 1 s)
            bool got = ismBusTake(1200);        // INFO rysuje na ekranie (szyna SPI wspolna z nasluchem ISM)
            ismWantBus = false;
            if (got) {
                displayNop();                   // 15.11: pierwszy zapis po radiu (patrz ismSlideTick)
                INFO_Screen::show(screen == SCR_ISM ? INFO_Screen::INFO_ISM : INFO_Screen::INFO_WIDMO);
                if (screen == SCR_ISM) ISM_SHADOW(0, 0, 320, 240, 5);
                ismBusGive();
            } else {
                infoOn  = false;                // bez szyny nie ma INFO - nie udawaj, ze jest
                uiDirty = true;
            }
            return;
        }
        if (k == 'q' || k == 'Q') k = 27;       // 14.11: Q = wstecz na kazdym ekranie WIDMO (blokada: E/R)
        if (k != 13 && k != 27 && k != 8) statusMsg = "";
        // 21.11 (uzytkownik): SQL na A/D jak w APRS 2m i Radio70 - A wyzej, D nizej (przed zamiana WASD na strzalki;
        // kulka lewo/prawo bez zmian). Skaner/lista: prog dBm, miernik: margines nad szumem.
        if ((screen == SCR_SCAN || screen == SCR_METER) && (k == 'a' || k == 'A' || k == 'd' || k == 'D')) {
            const bool up = k == 'a' || k == 'A';
            if (screen == SCR_SCAN) scSql = up ? (scSql + 2 > -40 ? -40 : scSql + 2) : (scSql - 2 < -135 ? -135 : scSql - 2);
            else mMargin = up ? (mMargin + 2 > 40 ? 40 : mMargin + 2) : (mMargin - 2 < 2 ? 2 : mMargin - 2);
            uiDirty = true;
            return;
        }
        k = wasd(k);
        switch (screen) {
            case SCR_SPEC:  keySpec(k); break;
            case SCR_METER: keyMeter(k); break;
            case SCR_SCAN:  keyScan(k); break;
            case SCR_SONDE: keySonde(k); break;
            case SCR_ISM:   keyIsm(k); break;
            default: break;
        }
        uiDirty = true;
    }

    void buttonClick() {
        processKey((char)13);
    }

    void buttonLong() {
        processKey((char)27);
    }

    void buttonDouble() {
        processKey((char)27);
    }

    struct Saved {                              // ustawienia WIDMO po wyjsciu i wylaczeniu (11.11)
        uint8_t  ver, rangeIdx, bwIdx, hold, wf, toneOn, toneMode, mStep, scList;
        int8_t   dbBot, mMargin, scSql;
        uint8_t  dbRange;
        uint32_t mFreq;
        uint32_t fox[3];
    };
    bool        settingsLoaded = false;

    void loadSettings() {
        Preferences pr;
        Saved v;
        pr.begin("widmo", true);
        bool ok = pr.getBytesLength("cfg") == sizeof(v) && pr.getBytes("cfg", &v, sizeof(v)) == sizeof(v) && v.ver == 2;
        customLo = pr.getUInt("cLo", 0);
        customHi = pr.getUInt("cHi", 0);
        if (customLo < 150000000UL || customHi > 960000000UL || customHi < customLo + 50000UL) customLo = customHi = 0;
        uint32_t sHz = pr.getUInt("sHz", 0);
        if (sHz >= 150000000UL && sHz <= 960000000UL) snFreq = sHz;
        int16_t sCor = pr.getShort("sCor", 0);
        snCorr    = sCor >= -9000 && sCor <= 9000 ? sCor : 0;
        snTypeSel = pr.getUChar("sTyp", 0) % ST_N;
        snBw[ST_RS41] = pr.getUChar("sBwR", 2) % SN_BW_N;
        snBw[ST_M20]  = pr.getUChar("sBwM", 4) % SN_BW_N;
        snBw[ST_M10]  = pr.getUChar("sBw1", 4) % SN_BW_N;
        snBw[ST_DFM]  = pr.getUChar("sBwD", 2) % SN_BW_N;
        snVar     = pr.getUChar("sVar", SV_RS41_N) % SV_N;
        uint32_t iHz = pr.getUInt("iHz", 433920000UL);
        for (uint8_t i = 0; i < 4; i++) if (ISM_PRESET[i] == iHz) ismHz = iHz;
        ismBwIdx  = pr.getUChar("iBw", 2) % ISM_BW_N;
        ismTrigDb = pr.getChar("iTr", 10);
        if (ismTrigDb < 4 || ismTrigDb > 30) ismTrigDb = 10;
        ismScan   = pr.getBool("iSc", false);
        if (pr.isKey("iMd")) {                                  // 20.11: F = modulacja 0 OOK / 1 Bresser / 2 Ecowitt
            ismFskMode = pr.getUChar("iMd", 0) % 3;
        } else {                                                // stary klucz: 0 OOK, 1 Bresser, 2 OOK+Bresser, 3 Ecowitt
            const uint8_t fk = pr.getUChar("iFk", 0);
            ismFskMode = fk == 1 ? 1 : (fk == 3 ? 2 : 0);
            if (fk == 1 || fk == 3) ismHz = ISM_FSK_HZ;         // stare tryby FSK zawsze na 868,3
        }
        if (ismFskMode) ismScan = false;
        if (pr.getBytesLength("sLast") != sizeof(snSaved) || pr.getBytes("sLast", &snSaved, sizeof(snSaved)) != sizeof(snSaved) ||
            snSaved.ver != 1) snSaved.ver = 0;
        snSaved.id[sizeof(snSaved.id) - 1] = 0;
        pr.end();
        if (!ok) return;
        rangeIdx = v.rangeIdx % 4;
        if (rangeIdx == 3 && !customLo) rangeIdx = 0;
        bwIdx    = v.bwIdx % BW_N;
        spHold   = v.hold != 0;
        wfOn     = v.wf != 0;
        toneOn   = v.toneOn != 0;
        toneMode = v.toneMode % 2;
        mStepIdx = v.mStep & 3;
        scList   = v.scList % L_COUNT;
        dbBot    = v.dbBot >= -150 && v.dbBot <= -50 ? v.dbBot : -130;
        dbRange  = v.dbRange >= 20 && v.dbRange <= 120 ? v.dbRange : 90;
        mMargin  = v.mMargin >= 2 && v.mMargin <= 40 ? v.mMargin : 8;
        scSql    = v.scSql >= -135 && v.scSql <= -40 ? v.scSql : -105;
        if (v.mFreq >= 150000000UL && v.mFreq <= 960000000UL) mFreq = v.mFreq;
        for (uint8_t i = 0; i < 3; i++) foxes[i] = (v.fox[i] >= 150000000UL && v.fox[i] <= 960000000UL) ? v.fox[i] : 0;
    }

    void saveSettings() {
        Saved v = {};
        v.ver = 2;
        for (uint8_t i = 0; i < 3; i++) v.fox[i] = foxes[i];
        v.rangeIdx = rangeIdx;
        v.bwIdx = bwIdx;
        v.hold = spHold;
        v.wf = wfOn;
        v.toneOn = toneOn;
        v.toneMode = toneMode;
        v.mStep = mStepIdx;
        v.scList = scList;
        v.dbBot = (int8_t)dbBot;
        v.dbRange = (uint8_t)dbRange;
        v.mMargin = mMargin;
        v.scSql = scSql;
        v.mFreq = mFreq;
        Preferences pr;
        pr.begin("widmo", false);
        pr.putBytes("cfg", &v, sizeof(v));
        pr.putUInt("sHz", snFreq);
        pr.putUInt("cLo", customLo);
        pr.putUInt("cHi", customHi);
        pr.putShort("sCor", snCorr);
        pr.putUChar("sTyp", snTypeSel);
        pr.putUChar("sBwR", snBw[ST_RS41]);
        pr.putUChar("sBwM", snBw[ST_M20]);
        pr.putUChar("sBw1", snBw[ST_M10]);
        pr.putUChar("sBwD", snBw[ST_DFM]);
        pr.putUChar("sVar", snVar);
        pr.putUInt("iHz", ismHz);
        pr.putUChar("iBw", ismBwIdx);
        pr.putChar("iTr", (int8_t)ismTrigDb);
        pr.putBool("iSc", ismScan);
        pr.putUChar("iMd", ismFskMode);
        pr.end();
    }

    void enter() {
        if (active) return;
        infoOn = false;
        if (!settingsLoaded) {
            loadSettings();
            settingsLoaded = true;
        }
        if (!wf) wf = (uint8_t*)malloc(WF_ROWS * 320);     // wodospad tylko na czas WIDMO
        wfCount = 0;
        wfHead  = 0;
        active    = true;
        screen    = SCR_SPEC;
        statusMsg = "";
        detOn     = false;
        bwRaw     = 0;
        menuDisplay = 0;
        settleUs  = BW_US[bwIdx];
        if (rangeIdx == 3 && !customLo) rangeIdx = 0;
        if (radioInit(rangeIdx == 3 ? customLo : RANGES[rangeIdx].lo)) {
            spMark = -1;
            spApplyRange();
        } else {
            statusMsg = "BLAD RADIA";
        }
        TFTCANVAS_Utils::invalidate();
        uiDirty = true;
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "WIDMO", "Tryb WIDMO wlaczony (LoRa APRS wstrzymany)");
    }

    void enterIsm() {                           // 15.11: Dodatki -> Dekoder ISM albo skrot T na ekranie glownym
        int back = menuDisplay == 68 ? 68 : 0;
        enter();
        if (!active || !radioOk) return;
        ismEnter(true);
        ismBackMenu = back;
    }

    void exit() {
        if (!active) return;
        ismBoostEnd(true);
        ismStop();                              // 15.11: nasluch ISM w tle - koniec przed oddaniem radia LoRa
        ismSave(false);                         // 15.11: lista ISM do pliku (tylko po zmianie, w tle)
        if (sn.posMs && sn.posMs > snSavedMs) snSaveLast();
        #ifdef HAS_MAP
            if (screen == SCR_FOXMAP) MAP_Utils::foxEnd();
            if (screen == SCR_SONDEMAP) MAP_Utils::sondeEnd();
            MAP_Utils::foxSave();               // 15.11: kratki lisa zebrane w mierniku
        #endif
        saveSettings();
        toneStop();
        toneHz   = 0;
        active   = false;
        if (rtlReady) _setRawPulsesCallback(nullptr);      // 15.11: dekoder ISM nieaktywny
        if (rtlReady) {                         // 30.11: zadanie dekoderow (stos 11,5 KB RAM wewnetrznej) konczy sie;
            rtlTaskStop();                      // dekodery zostaja zarejestrowane, przy nastepnym ISM tylko nowe zadanie
            rtlReady = false;
        }
        radioOk  = false;
        detOn    = false;
        radio.standby();
        LoRa_Utils::setup();                    // radio z powrotem w LoRa APRS
        displayWake();                          // 16.11: ekran po WIDMO/ISM na pewno wlaczony
        operationDone = true;
        transmitFlag  = true;                   // nastepne receivePacket() uruchomi odbior LoRa
        menuDisplay   = 0;
        menuTime      = millis();
        TFTCANVAS_Utils::invalidate();
        refreshDisplayTime = 0;
        if (wf) {
            free(wf);
            wf = nullptr;
        }
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "WIDMO", "Powrot do LoRa APRS");
    }

    void loop() {
        if (!active) return;
        while (joyTail != joyHead) {
            uint8_t k = joyQ[joyTail];
            joyTail = (joyTail + 1) & 7;
            processKey((char)k);
            if (!active) return;
        }
        uint32_t now = millis();
        if (statusMsg.length() && statusMsg == statusShown && now - statusMs > 3000) {
            statusMsg = "";                     // po 3 s z powrotem legenda klawiszy
            uiDirty   = true;
        }
        if (radioOk) {
            switch (screen) {
                case SCR_SPEC:
                    spSweep(12000);
                    if (now - lastDrawMs > 150) uiDirty = true;
                    break;
                case SCR_METER:
                    meterStep();
                    #ifdef HAS_MAP
                        foxStep();              // 15.11 (uzytkownik): kratki lisa zbieraja sie w tle, mapa nie musi byc otwarta
                        MAP_Utils::foxTick();
                    #endif
                    if (now - lastDrawMs > 100) uiDirty = true;
                    break;
                case SCR_SCAN:
                    if (scList <= L_DPMR) chStep();
                    else spSweep(12000);
                    if (now - lastDrawMs > 200) uiDirty = true;
                    break;
                case SCR_SONDE:
                    sondeStep();                // pakiet zbiera radio, rysowanie nie przeszkadza
                    if (now - lastDrawMs > 300) uiDirty = true;
                    break;
                case SCR_ISM:                   // nasluch w zadaniu "ism" (rdzen 0); tu tylko wyniki i ekran
                    ismBoostEnd(false);
                    if (ismFskOnly()) ismFskStep();          // FSK ciagle (Bresser / Ecowitt) - radio w petli
                    ismDrain();
                    if (ismPushPending) ismPushStrips();    // obraz czekajacy na szyne SPI
                    {
                        // pelny obraz co 1 s tylko gdy cos liczy sie w sekundach (najnowszy wpis / nieznany < 60 s),
                        // inaczej co 5 s (uzytkownik 15.11: "suwak sie zacina" - pelny obraz to ~0,1 s przerwy suwaka)
                        const bool secs = (ismCount && now - ismMsgs[0].ms < 60000) || (ismUnk[0] && now - ismUnkMs < 60000);
                        if (now - lastDrawMs > (ismScan ? (secs ? 2000UL : 5000UL) : 1000UL)) uiDirty = true;
                    }
                    if (!(ismScan && !ismFskOnly() && !ismWx && !ismDetail && !infoOn && !ismAskClear && displayState))
                        ismSlideSet(false);             // wlacza go dopiero draw() po narysowaniu listy
                    if (now - ismExpMs >= 60000) {          // 15.11: znikanie po 24 h, poprawka zegara GPS
                        ismExpMs = now;
                        ismFixClock();
                        ismExpire();
                    }
                    if (ismDirty && now - ismSaveMs >= ISM_SAVE_MS && now - menuTime >= 10000)
                        ismSave(false);         // co 5 min gdy cos nowego, po 10 s bez klawisza / dotyku
                    delay(4);                   // czas procesora dla dekoderow rtl_433 (ten sam rdzen)
                    break;
                #ifdef HAS_MAP
                case SCR_SONDEMAP:
                    sondeStep();                // dekoder dziala dalej: kazda pozycja na mapie
                    if (now - sdTextMs >= 1000) sondeMapText();
                    if (!MAP_Utils::isActive()) {
                        screen = SCR_SONDE;
                        TFTCANVAS_Utils::invalidate();
                        uiDirty = true;
                    } else {
                        MAP_Utils::loop();
                    }
                    break;
                case SCR_FOXMAP:
                    meterStep();
                    foxStep();
                    if (!MAP_Utils::isActive()) {       // mapa zamknieta inna droga: z powrotem miernik
                        screen = SCR_METER;
                        TFTCANVAS_Utils::invalidate();
                        uiDirty = true;
                    } else {
                        MAP_Utils::loop();
                    }
                    break;
                #endif
                default:
                    break;
            }
        }
        if (uiDirty) draw();
    }

}

#endif
