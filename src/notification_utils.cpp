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

#include "notification_utils.h"
#include "configuration.h"
#include "board_pinout.h"

#ifdef SPK_I2S_PORT

// T-Deck Plus (SP9TKN 14.11): sygnaly trackera przez glosnik I2S (MAX98357A) zamiast brzeczyka na GPIO -
// domyslne piny brzeczyka 33/25 to na tym module linie PSRAM. Sekwencja tonow gra w osobnym zadaniu (petla
// trackera nie stoi); glosnik zajety przez GLOS / POCSAG / WIDMO = sygnal pominiety.
#include <driver/i2s.h>

extern Configuration    Config;
extern bool             digipeaterActive;

namespace NOTIFICATION_Utils {

    struct Note { uint16_t hz, ms; };
    static Note             seq[12];
    static uint8_t          seqN    = 0;
    static volatile bool    playing = false;

    static void beepTask(void*) {
        i2s_config_t c = {};
        c.mode                  = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX);
        c.sample_rate           = 16000;
        c.bits_per_sample       = I2S_BITS_PER_SAMPLE_16BIT;
        c.channel_format        = I2S_CHANNEL_FMT_RIGHT_LEFT;
        c.communication_format  = I2S_COMM_FORMAT_STAND_I2S;
        c.dma_buf_count         = 4;
        c.dma_buf_len           = 256;
        c.tx_desc_auto_clear    = true;
        if (i2s_driver_install(SPK_I2S_PORT, &c, 0, nullptr) != ESP_OK) {      // glosnik zajety
            #ifdef DEV_DIAG
                Serial.print("#BEEP glosnik zajety\n");
            #endif
            playing = false;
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
        #ifdef DEV_DIAG
            Serial.printf("#BEEP %u ton(y), pierwszy %u Hz\n", (unsigned)seqN, (unsigned)seq[0].hz);
        #endif
        static int16_t buf[2 * 256];
        size_t w = 0;
        float ph = 0.0f;
        for (uint8_t i = 0; i < seqN; i++) {
            const uint32_t total = (uint32_t)seq[i].ms * 16, ramp = 80;      // 16 probek/ms, narastanie 5 ms
            const float dph = 6.2831853f * seq[i].hz / 16000.0f;
            uint32_t s = 0;
            while (s < total) {
                uint32_t n = total - s < 256 ? total - s : 256;
                for (uint32_t k = 0; k < n; k++, s++) {
                    float env = 1.0f;
                    if (s < ramp) env = (float)s / ramp;
                    if (total - s < ramp) env = (float)(total - s) / ramp;
                    int16_t v = (int16_t)(6000.0f * env * sinf(ph));
                    ph += dph;
                    if (ph > 6.2831853f) ph -= 6.2831853f;
                    buf[2 * k] = v;
                    buf[2 * k + 1] = v;
                }
                i2s_write(SPK_I2S_PORT, buf, n * 4, &w, portMAX_DELAY);
            }
            memset(buf, 0, sizeof(buf));
            i2s_write(SPK_I2S_PORT, buf, sizeof(buf), &w, portMAX_DELAY);    // przerwa ~16 ms
        }
        memset(buf, 0, sizeof(buf));
        i2s_write(SPK_I2S_PORT, buf, sizeof(buf), &w, portMAX_DELAY);
        vTaskDelay(pdMS_TO_TICKS(40));
        i2s_driver_uninstall(SPK_I2S_PORT);
        playing = false;
        vTaskDelete(nullptr);
    }

    void speakerWaitFree(uint32_t maxMs) {
        uint32_t t0 = millis();
        while (playing && millis() - t0 < maxMs) delay(5);
    }

    static void playSeq(const uint16_t* hz, const uint16_t* ms, uint8_t n, bool wait) {
        #ifdef QUIET_SOUNDS
            return;                             // noc 17/18.11: ciche testy (wersja testowa z -D QUIET_SOUNDS)
        #endif
        if (playing) return;                    // poprzedni sygnal jeszcze gra
        if (n > 12) n = 12;
        for (uint8_t i = 0; i < n; i++) seq[i] = {hz[i], ms[i]};
        seqN    = n;
        playing = true;
        if (xTaskCreatePinnedToCore(beepTask, "sygnal", 3072, nullptr, 1, nullptr, 0) != pdPASS) {
            playing = false;
            return;
        }
        if (wait) speakerWaitFree(3000);
    }

    bool speakerBusy() {
        return playing;
    }

    void playTone(int frequency, uint8_t duration) {
        const uint16_t h = (uint16_t)frequency, d = duration;
        playSeq(&h, &d, 1, false);
    }

    void beaconTxBeep() {
        static const uint16_t h[2] = {1320, 1560}, d[2] = {100, 100};
        playSeq(h, d, digipeaterActive ? 2 : 1, false);
    }

    void messageBeep() {
        static const uint16_t h[2] = {1100, 1100}, d[2] = {100, 100};
        playSeq(h, d, 2, false);
    }

    void stationHeardBeep() {
        static const uint16_t h[2] = {1200, 600}, d[2] = {100, 100};
        playSeq(h, d, 2, false);
    }

    void shutDownBeep() {
        static const uint16_t h[3] = {1720, 880, 400}, d[3] = {60, 60, 200};
        playSeq(h, d, 3, true);                 // przed wylaczeniem: do konca
    }

    void lowBatteryBeep() {
        static const uint16_t h[4] = {1550, 650, 1550, 650}, d[4] = {100, 100, 100, 100};
        playSeq(h, d, 4, false);
    }

    void start() {
        static const uint16_t h[4] = {440, 880, 440, 1760}, d[4] = {100, 100, 100, 200};
        playSeq(h, d, 4, false);
    }

    void testBeep() {
        messageBeep();
    }

}

#else

uint8_t channel                 = 0;
uint8_t resolution              = 8;
uint8_t pauseDuration           = 20;

int     startUpSound[]          = {440, 880, 440, 1760};
uint8_t startUpSoundDuration[]  = {100, 100, 100, 200};

int     shutDownSound[]         = {1720, 880, 400};
uint8_t shutDownSoundDuration[] = {60, 60, 200};

extern Configuration    Config;
extern bool             digipeaterActive;

namespace NOTIFICATION_Utils {

    void playTone(int frequency, uint8_t duration) {
        ledcSetup(channel, frequency, resolution);
        ledcAttachPin(Config.notification.buzzerPinTone, 0);
        ledcWrite(channel, 128);
        delay(duration);
        ledcWrite(channel, 0);
        delay(pauseDuration);
    }

    void beaconTxBeep() {
        digitalWrite(Config.notification.buzzerPinVcc, HIGH);
        playTone(1320,100);
        if (digipeaterActive) {
            playTone(1560,100);
        }
        digitalWrite(Config.notification.buzzerPinVcc, LOW);
    }

    void messageBeep() {
        digitalWrite(Config.notification.buzzerPinVcc, HIGH);
        playTone(1100,100);
        playTone(1100,100);
        digitalWrite(Config.notification.buzzerPinVcc, LOW);
    }

    void stationHeardBeep() {
        digitalWrite(Config.notification.buzzerPinVcc, HIGH);
        playTone(1200,100);
        playTone(600,100);
        digitalWrite(Config.notification.buzzerPinVcc, LOW);
    }

    void shutDownBeep() {
        digitalWrite(Config.notification.buzzerPinVcc, HIGH);
        for (int i = 0; i < sizeof(shutDownSound) / sizeof(shutDownSound[0]); i++) {
            playTone(shutDownSound[i], shutDownSoundDuration[i]);
        }
        digitalWrite(Config.notification.buzzerPinVcc, LOW);
    }

    void lowBatteryBeep() {
        digitalWrite(Config.notification.buzzerPinVcc, HIGH);
        playTone(1550,100);
        playTone(650,100);
        playTone(1550,100);
        playTone(650,100);
        digitalWrite(Config.notification.buzzerPinVcc, LOW);
    }

    void testBeep() {
        messageBeep();
    }

    bool speakerBusy() {
        return false;
    }

    void speakerWaitFree(uint32_t) {}

    void start() {
        digitalWrite(Config.notification.buzzerPinVcc, HIGH);
        for (int i = 0; i < sizeof(startUpSound) / sizeof(startUpSound[0]); i++) {
            playTone(startUpSound[i], startUpSoundDuration[i]);
        }
        digitalWrite(Config.notification.buzzerPinVcc, LOW);
    }

}
#endif

#if defined(QUIET_SOUNDS) && defined(SPK_I2S_PORT)
#undef i2s_write
// Noc 18/19.11: wersja testowa bez dzwiekow - do glosnika ida zera o tej samej dlugosci (tempo DMA jak przy dzwieku).
esp_err_t quietI2sWrite(i2s_port_t port, const void* src, size_t size, size_t* written, TickType_t ticks) {
    if (port != SPK_I2S_PORT) return i2s_write(port, src, size, written, ticks);
    static const uint8_t zero[512] = {0};
    size_t done = 0;
    esp_err_t r = ESP_OK;
    while (done < size) {
        const size_t n = size - done < sizeof(zero) ? size - done : sizeof(zero);
        size_t w = 0;
        r = i2s_write(port, zero, n, &w, ticks);
        done += w;
        if (r != ESP_OK || w < n) break;
    }
    if (written) *written = done;
    return r;
}
#endif
