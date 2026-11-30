/* Tryb POCSAG 512/1200/2400 na SX1262 (LILYGO T-Deck Pro i T-Deck Plus) - SP9TKN 2026
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 *
 * Odbior: SX1262 w trybie FSK (dewiacja 4,5 kHz, bez ksztaltowania), slowo synchronizacji = FSC
 * 0x7CD215D8, pakiet o stalej dlugosci 64 B = jedna paczka (16 slow). Radio jest w ciaglym RX,
 * wiec po kazdej paczce samo szuka FSC nastepnej. Program poprawia do 2 bledow BCH w slowie
 * i sklada wiadomosci jak dekoder w egzumerze (adres, tresc, slowo IDLE / koniec nadania).
 * Detektor preambuly jest wylaczony: miedzy paczkami nie ma preambuly.
 * Nadawanie: preambula 576 bitow + FSC + do 3 paczek (limit pakietu SX1262 255 B).
 * Polaryzacja: AUTO szuka obu wariantow FSC i zapamietuje wykryty (dotyczy tez nadawania).
 */

#include "fs_check.h"                     // 23.11: zapis pliku z kontrola rozmiaru (SPIFFS ucina koncowke)
#include "info_screen.h"           // 14.11: strona INFO (klawisz I)
#include <Preferences.h>     // poza #ifdef: wyszukiwarka bibliotek PlatformIO nie widzi makr z board_pinout.h
#include "board_pinout.h"

#ifdef HAS_POCSAG

#include <RadioLib.h>
#include <SPIFFS.h>
#include <TimeLib.h>
#include <logger.h>
#include <vector>
#include "battery_utils.h"
#include "pocsag_utils.h"
#include "notification_utils.h"
#include "lora_utils.h"
#include "display.h"
#include "utils.h"                  // 15.11: czas UTC / PL wspolny (Konfiguracja > Czas)
#if defined(TTGO_T_DECK_GPS) || defined(TTGO_T_DECK_PLUS)
    #include "keyboard_utils.h"
#endif
#ifdef HAS_TCA8418_KEYBOARD
    #include "tdeckpro_keyboard.h"
#endif
#ifdef HAS_EPAPER                       // T-Deck Pro: e-papier 240x320
    #include "epaper_utils.h"
    namespace PSCR = EPAPER_Utils;
#else                                   // T-Deck Plus: kolorowy TFT 320x240
    #include "tft_canvas_utils.h"
    namespace PSCR = TFTCANVAS_Utils;
#endif
#ifndef RADIO_TCXO_VOLTAGE
    #define RADIO_TCXO_VOLTAGE  1.8     // jak lora_utils.cpp (T-Deck Plus: 1,8 V)
#endif
#if !defined(BOARD_MOTOR_PIN) && defined(HAS_I2S)
    #include <driver/i2s.h>             // T-Deck Plus: glosnik zamiast wibracji
#endif

extern SX1262           radio;
extern logging::Logger  logger;
extern bool             operationDone;
extern bool             transmitFlag;
extern int              menuDisplay;
extern uint32_t         menuTime;
extern bool             batteryConnected;
extern bool             displayState;
extern bool             displayEcoMode;
extern uint32_t         displayTime;
extern uint32_t         refreshDisplayTime;

namespace POCSAG_Utils {

    // ------------------------------------------------------------------ stale

    const uint32_t  FSC             = 0x7CD215D8UL;
    const uint32_t  IDLE_CW         = 0x7A89C197UL;
    const uint32_t  MAX_RIC         = 2097151UL;
    const uint8_t   BATCH_BYTES     = 64;
    const uint8_t   TX_MAX_CW       = 48;           // 3 paczki: 64 + 2*68 = 200 B
    const uint16_t  MSG_MAX_BITS    = 2000;         // 100 slow tresci
    const uint8_t   BAD_WORDS       = 4;            // 4*32 bitow = znaczniki 128 slow
    const size_t    HISTORY_MAX     = 50;
    const unsigned  TEXT_MAX        = 400;          // cyfrowa z 3 paczek: do 230 znakow, obce nadania dluzsze
    const char*     HISTORY_FILE    = "/pocsag_hist.txt";
    const uint16_t  BAUDS[3]        = {512, 1200, 2400};
    const float     RX_BW_TAB[5]    = {0.0f, 11.7f, 14.6f, 19.5f, 23.4f};
    const int8_t    POWER_TAB[7]    = {0, 5, 10, 14, 17, 20, 22};
    const char      NUM_CHARS[]     = "0123456789*U -)(";
#ifdef HAS_EPAPER
    const uint16_t  C_BAR           = 0x0000;       // gorny pasek
    const uint16_t  C_STATUS        = 0x0000;       // dolny pasek
    const uint16_t  C_SEL           = 0x0000;       // zaznaczenie
    const uint16_t  C_LINE          = 0x0000;       // kreski
    const bool      FAST_SCREEN     = false;        // e-papier: nie rysuj w trakcie odbioru paczek
#else
    const uint16_t  C_BAR           = 0xC8A2;       // czerwony jak naglowki CA2RXU
    const uint16_t  C_STATUS        = 0x39E7;       // ciemnoszary
    const uint16_t  C_SEL           = 0x0249;       // ciemnoniebieski
    const uint16_t  C_LINE          = 0x7BEF;       // szary
    const bool      FAST_SCREEN     = true;         // TFT rysuje sie ok. 30 ms: mozna w trakcie odbioru
#endif
    const uint8_t   SETTINGS_ITEMS  = 16;

    enum { F_BAD = 1, F_NUM = 2, F_MINE = 4, F_GROUP = 8, F_SENT = 16, F_NEW = 32 };   // F_NEW = nieprzeczytana
    enum Screen { SCR_LIST, SCR_DETAIL, SCR_COMPOSE, SCR_EDIT, SCR_SETTINGS, SCR_EXIT };
    enum EditTarget { ED_FREQ, ED_OWN, ED_GROUP, ED_CORR };

    // ------------------------------------------------------------------ ustawienia

    struct Settings {
        uint8_t     version;
        uint8_t     baudIdx;        // 0..2
        uint8_t     signature;      // 0 brak, 1 "(RIC) tresc", 2 "RIC: tresc"
        uint8_t     func;           // 0..3
        uint32_t    freqHz;
        uint32_t    ownRic;         // 0 = brak
        uint32_t    groupRic;       // "do wszystkich"
        int32_t     freqCorrHz;
        int8_t      txPower;
        uint8_t     polarity;       // 0 AUTO, 1 NORM, 2 ODWR
        int8_t      learnedInv;     // AUTO: -1 nieznana, 0/1 = czy odwracac bity w ukladzie
        uint8_t     rxBwIdx;        // 0 = auto
        uint8_t     vibrate;        // 0 wyl, 1 moje+grupa, 2 wszystkie
        bool        filterMine;
        bool        numericDefault;
        bool        localTime;      // czas PL (CET/CEST) zamiast UTC
        bool        active;
    };
    const uint8_t SETTINGS_VERSION = 1;

    struct Msg {
        uint32_t    time;           // UTC, 0 = nieznany
        uint32_t    ric;
        uint8_t     func;
        uint8_t     flags;
        int16_t     rssi;
        uint16_t    baud;
        String      text;
        String      alt;            // drugi odczyt (cyfry <-> tekst)
    };

    struct RxMsg {
        uint32_t    ric;
        uint8_t     func;
        bool        anyBad;
        uint16_t    nbits;
        uint32_t    bad[BAD_WORDS];
        uint8_t     data[MSG_MAX_BITS / 8];
    };

    struct Batch {
        uint8_t     data[BATCH_BYTES];
        int16_t     rssi;
        bool        inv;
        uint32_t    t;
    };

    Settings            cfg;
    Preferences         prefs;
    std::vector<Msg>    history;

    // odbior
    const uint8_t       QUEUE_LEN       = 8;
    Batch               queue[QUEUE_LEN];
    uint8_t             qHead           = 0;
    uint8_t             qTail           = 0;
    RxMsg               rx;
    bool                msgOpen         = false;
    int16_t             msgRssi         = 0;
    int16_t             curRssi         = 0;
    bool                active          = false;
    bool                radioOk         = false;
    bool                txActive        = false;
    bool                curInv          = true;     // AUTO bez wykrycia: wariant aktualnie szukany
    bool                rxInvActive     = true;
    uint32_t            syncSeenMs      = 0;
    uint32_t            lastBatchMs     = 0;
    uint32_t            lastPolSwitch   = 0;
    uint32_t            lastArmMs       = 0;        // ostatni start odbioru (startRx)
    uint32_t            lastDiagMs      = 0;        // ostatni wpis RXSTAN
    const uint32_t      DIAG_MS         = 10000;    // stan radia w logu co 10 s bez odbioru
    const uint32_t      REARM_MS        = 10000;    // ponowny start odbioru po 10 s bez zaczepu
    bool                inTx            = false;
    uint32_t            lastBatchProcMs = 0;
    uint8_t             txBatchCount    = 0;
    uint32_t            rxCount         = 0;

    // AFC programowe: kierunek poprawianych bitow -> odstrojenie (pomiar 05.11: 0->1 199x, 1->0 82x)
    const int16_t       AFC_STEP        = 300;      // Hz na krok
    const int32_t       AFC_LIMIT       = 4000;
    uint16_t            afcN01          = 0;        // w eterze 0, odebrane 1 (domena POCSAG)
    uint16_t            afcN10          = 0;
    uint16_t            afcWords        = 0;
    uint16_t            afcErrBits      = 0;
    bool                afcInv          = false;
    int8_t              afcSign         = 1;        // odwraca sie, gdy krok pogorszyl odbior
    int16_t             afcLastStep     = 0;
    float               afcLastErr      = -1.0f;
    bool                afcRetune       = false;

    // zapisy odlozone na cisze w eterze
    bool                histDirty       = false;
    bool                settingsDirty   = false;

    // wibracja
    uint8_t             vibPulses       = 0;
    uint16_t            vibOnMs         = 0;
    uint16_t            vibOffMs        = 0;
    bool                vibOn           = false;
    uint32_t            vibNext         = 0;

    // ekran
    Screen              screen          = SCR_LIST;
    bool textEntry() { return screen == SCR_COMPOSE || screen == SCR_EDIT; }     // 29.11: Kulka "tylko pisanie"
    bool                uiDirty         = true;
    uint32_t            lastKeyMs       = 0;
    uint32_t            lastDrawMs      = 0;
    int                 lastDrawMinute  = -1;
    uint8_t             lastMods        = 0;
    int                 sel             = 0;
    int                 scrollTop       = 0;
    bool                detailAlt       = false;
    String              statusMsg;
    String              statusShown;            // komunikat na dole: po 3 s wraca legenda klawiszy (11.11)
    bool                infoOn = false;         // 14.11: strona INFO (WIDMO: ?, inne: I)
    uint32_t            statusMs        = 0;
    uint8_t             composeStep     = 0;
    String              composeRicStr;
    bool                composeGroup    = false;
    bool                composeNum      = false;
    uint8_t             composeFunc     = 3;
    String              composeText;
    EditTarget          editTarget      = ED_FREQ;
    Screen              editReturn      = SCR_LIST;
    String              editBuf;
    String              editError;
    int                 setSel          = 0;
    int                 setTop          = 0;        // przewijanie ustawien (TFT 240 px: 12 z 16 pozycji)
    int                 detailTop       = 0;        // przewijanie dlugiej tresci w szczegolach (linie)
    int                 detailLines     = 0;
    int                 detailPerPage   = 14;
    uint32_t            clearAskMs      = 0;
    uint32_t            lastActivityMs  = 0;

    // kulka T-Deck Plus: przerwanie tylko wrzuca kierunek do kolejki, obsluga w loop()
    volatile uint8_t    joyQ[8];
    volatile uint8_t    joyHead         = 0;
    volatile uint8_t    joyTail         = 0;
    volatile uint8_t    joyLastKey      = 0;
    volatile uint32_t   joyLastMs       = 0;

    // ------------------------------------------------------------------ BCH(31,21) + parzystosc

    uint32_t parity32(uint32_t x) {
        x ^= x >> 16;
        x ^= x >> 8;
        x ^= x >> 4;
        x ^= x >> 2;
        x ^= x >> 1;
        return x & 1;
    }

    uint32_t bchRem(uint32_t v) {           // v = 31 bitow (slowo bez bitu parzystosci)
        for (int i = 30; i >= 10; i--) {
            if (v & (1UL << i)) v ^= 0x769UL << (i - 10);
        }
        return v;
    }

    bool cwOk(uint32_t cw) {
        return bchRem(cw >> 1) == 0 && !parity32(cw);
    }

    uint32_t bchEnc(uint32_t d21) {
        uint32_t v  = d21 << 10;
        uint32_t cw = (v | bchRem(v)) << 1;
        return cw | parity32(cw);
    }

    uint8_t cwFix(uint32_t* cw) {           // poprawia do 2 bledow; 3 = nie do poprawienia
        const uint32_t c = *cw;
        if (cwOk(c)) return 0;
        for (int i = 0; i < 32; i++) {
            const uint32_t t = c ^ (1UL << i);
            if (cwOk(t)) {
                *cw = t;
                return 1;
            }
            for (int j = 0; j < i; j++) {
                if (cwOk(t ^ (1UL << j))) {
                    *cw = t ^ (1UL << j);
                    return 2;
                }
            }
        }
        return 3;
    }

    // ------------------------------------------------------------------ ustawienia: zapis/odczyt

    void defaults() {
        cfg = Settings();
        cfg.version         = SETTINGS_VERSION;
        cfg.baudIdx         = 1;
        cfg.signature       = 1;
        cfg.func            = 3;
        cfg.freqHz          = 439987500UL;
        cfg.ownRic          = 0;
        cfg.groupRic        = 2000000UL;    // ramka 0: najkrotsze nadanie
        cfg.freqCorrHz      = 0;
        cfg.txPower         = 20;
        cfg.polarity        = 0;
        cfg.learnedInv      = -1;
        cfg.rxBwIdx         = 0;
        cfg.vibrate         = 1;
        cfg.filterMine      = false;
        cfg.numericDefault  = false;
        cfg.localTime       = true;
        cfg.active          = false;
    }

    void loadSettings() {
        defaults();
        Settings tmp;
        prefs.begin("pocsag", true);
        size_t n = prefs.getBytes("cfg", &tmp, sizeof(tmp));
        prefs.end();
        if (n != sizeof(tmp) || tmp.version != SETTINGS_VERSION) return;
        if (tmp.baudIdx > 2 || tmp.func > 3 || tmp.signature > 2 || tmp.polarity > 2 || tmp.rxBwIdx > 4 || tmp.vibrate > 2) return;
        if (tmp.ownRic > MAX_RIC || tmp.groupRic > MAX_RIC) return;
        if (tmp.freqHz < 150000000UL || tmp.freqHz > 960000000UL) return;
        cfg = tmp;
    }

    void saveSettings() {
        prefs.begin("pocsag", false);
        prefs.putBytes("cfg", &cfg, sizeof(cfg));
        prefs.end();
        settingsDirty = false;
    }

    // ------------------------------------------------------------------ czas

    time_t toLocal(time_t utc) {            // 15.11: wspolne ustawienie (Konfiguracja > Czas); cfg.localTime nieuzywane
        return Utils::toLocal(utc);
    }

    String two(int v) {
        return (v < 10) ? "0" + String(v) : String(v);
    }

    String hhmm(uint32_t utc) {
        if (utc == 0) return "--:--";
        time_t t = toLocal((time_t)utc);
        return two(hour(t)) + ":" + two(minute(t));
    }

    String fullDate(uint32_t utc) {
        if (utc == 0) return "czas nieznany (brak GPS)";
        time_t t = toLocal((time_t)utc);
        return two(day(t)) + "." + two(month(t)) + "." + String(year(t)) + " " + two(hour(t)) + ":" + two(minute(t)) + ":" + two(second(t)) + " " + String(Utils::tzName());
    }

    uint32_t nowUtc() {
        return (timeStatus() == timeNotSet) ? 0 : (uint32_t)now();
    }

    // ------------------------------------------------------------------ pomocnicze

    uint32_t batchMs() {
        return (544UL * 1000UL) / BAUDS[cfg.baudIdx];
    }

    // Odbior na sprzecie (pomiar 05.11, Icom + koder PC): uklad demoduluje dobrze (IDLE z 1 bledem), ale FSC
    // przychodzi z 2-4 bledami w dlugich ciagach bitow (11111, 000), a SX1262 przyjmuje slowo synchronizacji
    // tylko bez bledu. Dlatego uklad zaczepia sie o koniec preambuly + 4 pierwsze bity FSC (bez dlugich
    // ciagow), zbiera 3 paczki, a FSC miedzy paczkami szuka program z tolerancja.
    // DLUGIE NADANIA (06.11): pierwsze przechwycenie konczy sie 4 bity przed koncem 3. paczki (203 B; brakujace
    // bity ostatniego slowa odtwarza BCH), a uklad od razu przechodzi na zaczep = ostatnie 16 bitow FSC i bierze
    // kolejne paczki po jednej (64 B), dopoki sa czytelne. Na przelaczenie jest ~20 bitow (512: 39 ms).
    const uint32_t  SYNC_TAIL       = 0xAAAAA7UL;   // ...1010 1010 + 0111 (poczatek FSC), 24 bity
    const uint8_t   CAP_BYTES       = 203;          // 28 + 512 + 544 + 540 bitow = 1624
    const uint16_t  CONT_SYNC       = 0x15D8;       // ostatnie 16 bitow FSC (0x7CD215D8)
    const uint8_t   FSC_TOL         = 6;            // FSC miedzy paczkami: najwyzej tyle zlych bitow z 32 (pomiar: 2-4)
    bool            contMode        = false;        // uklad czeka na / zbiera kolejna paczke dlugiego nadania
    uint32_t        contUntilMs     = 0;            // do kiedy czekac na zaczep kolejnej paczki
    uint16_t        contBatches     = 0;            // ile kolejnych paczek w tym nadaniu (log)

    uint32_t captureMs() {                  // czas zbierania biezacego pakietu od zaczepu
        uint32_t bytes = contMode ? BATCH_BYTES : CAP_BYTES;
        return (bytes * 8UL * 1000UL) / BAUDS[cfg.baudIdx];
    }

    float rxBwKhz() {
        if (cfg.rxBwIdx > 0 && cfg.rxBwIdx < 5) return RX_BW_TAB[cfg.rxBwIdx];
        return 29.3f;                           // szeroko: odstrojenie nadajnika + dewiacja (sprawdzone na sprzecie)
    }

    float freqMHz() {
        int64_t hz = (int64_t)cfg.freqHz + cfg.freqCorrHz;
        return (float)((double)hz / 1000000.0);
    }

    String freqString(uint32_t hz) {
        char buf[16];
        snprintf(buf, sizeof(buf), "%u.%05u", (unsigned)(hz / 1000000UL), (unsigned)((hz % 1000000UL) / 10UL));
        String s(buf);
        int dot = s.indexOf('.');
        while (dot >= 0 && (int)s.length() - dot - 1 > 4 && s.endsWith("0")) s.remove(s.length() - 1);
        return s;
    }

    bool rxInv() {                          // odwracanie bitow w ukladzie przy odbiorze
        if (cfg.polarity == 1) return true;     // NORM: POCSAG (1 = nizsza czestotliwosc), uklad nadaje 1 jako wyzsza
        if (cfg.polarity == 2) return false;
        if (cfg.learnedInv >= 0) return cfg.learnedInv == 1;
        return curInv;
    }

    bool txInv() {
        if (cfg.polarity == 1) return true;
        if (cfg.polarity == 2) return false;
        if (cfg.learnedInv >= 0) return cfg.learnedInv == 1;
        return true;
    }

    String polarityLabel() {
        if (cfg.polarity == 1) return "NORM";
        if (cfg.polarity == 2) return "ODWR";
        if (cfg.learnedInv < 0) return "AUTO:?";
        return cfg.learnedInv == 1 ? "AUTO:N" : "AUTO:O";
    }

    bool rxBusy() {
        if (!active) return false;
        uint32_t nowMs = millis();
        uint32_t bm = batchMs();
        if (syncSeenMs && nowMs - syncSeenMs < captureMs() + 300) return true;   // uklad zbiera pakiet
        if (contMode && (int32_t)(contUntilMs - nowMs) > 0) return true;        // czeka na kolejna paczke
        if (lastBatchMs && nowMs - lastBatchMs < bm + bm / 2) return true;
        return false;
    }

    std::vector<String> wrapText(const String& text, int width, size_t maxLines, bool hard) {
        std::vector<String> out;
        String rest = text;
        while (rest.length() > 0 && out.size() < maxLines) {
            if ((int)rest.length() <= width) {
                out.push_back(rest);
                rest = "";
                break;
            }
            int cut = hard ? -1 : rest.lastIndexOf(' ', (unsigned int)width);
            if (cut <= 0) cut = width;
            out.push_back(rest.substring(0, cut));
            rest = rest.substring(cut);
            if (!hard && rest.startsWith(" ")) rest = rest.substring(1);
        }
        if (rest.length() > 0 && !out.empty()) {
            String& last = out.back();
            if ((int)last.length() > width - 3) last = last.substring(0, width - 3);
            last += "...";
        }
        return out;
    }

    // numer nadawcy z poczatku tresci: "(1234567) tresc" albo "1234567: tresc" (godzina 12:30 to nie numer)
    bool senderFromText(const String& text, uint32_t& ric) {
        String t = text;
        t.trim();
        if (t.startsWith("(")) {
            int k = t.indexOf(')');
            if (k >= 2 && k <= 8) {
                String num = t.substring(1, k);
                bool digits = true;
                for (unsigned i = 0; i < num.length(); i++) {
                    if (!isDigit(num[i])) digits = false;
                }
                if (digits && num.toInt() <= (long)MAX_RIC) {
                    ric = (uint32_t)num.toInt();
                    return true;
                }
            }
        }
        int k = t.indexOf(':');
        if (k >= 1 && k <= 7) {
            String num = t.substring(0, k);
            bool digits = true;
            for (unsigned i = 0; i < num.length(); i++) {
                if (!isDigit(num[i])) digits = false;
            }
            bool nextDigit = (unsigned)(k + 1) < t.length() && isDigit(t[k + 1]);
            if (digits && !nextDigit && num.toInt() <= (long)MAX_RIC) {
                ric = (uint32_t)num.toInt();
                return true;
            }
        }
        return false;
    }

    // ------------------------------------------------------------------ historia

    String cleanField(const String& s) {
        String r = s;
        r.replace("|", "/");
        r.replace("\n", " ");
        r.replace("\r", " ");
        return r;
    }

    void saveHistory() {
        MemOut f;                                   // 23.11: zapis z kontrola przez plik tymczasowy
        histDirty = false;
        for (size_t i = 0; i < history.size(); i++) {
            const Msg& m = history[i];
            String line = String(m.time) + "|" + String(m.ric) + "|" + String(m.func) + "|" + String(m.flags) + "|" +
                          String(m.rssi) + "|" + String(m.baud) + "|" + cleanField(m.text) + "|" + cleanField(m.alt) + "\n";
            f.print(line);
        }
        if (!f.saveAtomic(SPIFFS, HISTORY_FILE)) histDirty = true;
    }

    void loadHistory() {
        history.clear();
        if (!SPIFFS.exists(HISTORY_FILE)) return;
        File f = SPIFFS.open(HISTORY_FILE, "r");
        if (!f) return;
        while (f.available() && history.size() < HISTORY_MAX) {
            String line = f.readStringUntil('\n');
            int p[7];
            int from = 0;
            bool ok = true;
            for (int i = 0; i < 7; i++) {
                p[i] = line.indexOf('|', from);
                if (p[i] < 0) {
                    ok = false;
                    break;
                }
                from = p[i] + 1;
            }
            if (!ok) continue;
            Msg m;
            m.time  = (uint32_t)strtoul(line.substring(0, p[0]).c_str(), nullptr, 10);
            m.ric   = (uint32_t)strtoul(line.substring(p[0] + 1, p[1]).c_str(), nullptr, 10);
            m.func  = (uint8_t)line.substring(p[1] + 1, p[2]).toInt();
            m.flags = (uint8_t)line.substring(p[2] + 1, p[3]).toInt();
            m.rssi  = (int16_t)line.substring(p[3] + 1, p[4]).toInt();
            m.baud  = (uint16_t)line.substring(p[4] + 1, p[5]).toInt();
            m.text  = line.substring(p[5] + 1, p[6]);
            m.alt   = line.substring(p[6] + 1);
            history.push_back(m);
        }
        f.close();
    }

    void wakeScreen() {                     // TFT: podswietlenie po klawiszu / nowej wiadomosci
        lastActivityMs = millis();
#ifndef HAS_EPAPER
        if (!displayState) {
            displayToggle(true);
            displayState = true;
        }
        displayTime = millis();
#endif
    }

    void screenSaverTick() {                // TFT: wygaszanie jak w trackerze, gdy tryb ECO ekranu wlaczony
#ifndef HAS_EPAPER
        // ECO: po czasie z ustawien trackera (display.timeout), nie stalych 30 s (uzytkownik 07.11)
        if (displayEcoMode && displayState && millis() - lastActivityMs > displayTimeoutMs()) {
            displayToggle(false);
            displayState = false;
        }
#endif
    }

    // Nowa wiadomosc nie przestawia tego, co sie oglada: na przewinietej liscie i w szczegolach zaznaczenie
    // zostaje na tej samej wiadomosci (przesunela sie o jedna). Tylko lista na samej gorze pokazuje najnowsza.
    void addHistory(const Msg& m) {
        wakeScreen();
        bool atTop = sel == 0 && scrollTop == 0 && screen != SCR_DETAIL;
        bool wasEmpty = history.empty();
        history.insert(history.begin(), m);
        if (history.size() > HISTORY_MAX) history.pop_back();
        histDirty = true;
        if (!atTop && !wasEmpty) {
            if (sel + 1 < (int)history.size()) sel++;
            scrollTop++;                    // ten sam wycinek listy na ekranie (ensureVisible pilnuje granic)
        }
        uiDirty = true;
    }

    int newCount() {
        int n = 0;
        for (const Msg& h : history) {
            if (h.flags & F_NEW) n++;
        }
        return n;
    }

    void markRead(int i) {                  // przeczytana: kursor na niej albo otwarta
        if (i >= 0 && i < (int)history.size() && (history[i].flags & F_NEW)) {
            history[i].flags &= ~F_NEW;
            histDirty = true;
        }
    }

    // ------------------------------------------------------------------ alarm: wibracja (Pro) / ton (Plus)

#ifdef BOARD_MOTOR_PIN
    void alertInit() {
        pinMode(BOARD_MOTOR_PIN, OUTPUT);
        digitalWrite(BOARD_MOTOR_PIN, LOW);
    }

    void alertHw(bool on) {
        digitalWrite(BOARD_MOTOR_PIN, on ? HIGH : LOW);
    }

    void alertService() {}
#elif defined(HAS_I2S)
    // T-Deck Plus: ton 2 kHz z glosnika (wzmacniacz I2S). Uzytkownik 06.11: "wolalbym audio jakis ton" zamiast
    // migania. 05.11 I2S byl podejrzewany o zamrazanie TFT, ale jego wylaczenie nie pomoglo (przyczyna: stan
    // sterownika TFT, naprawione displayRecover). Dla pewnosci sterownik I2S jest instalowany tylko na czas
    // sygnalu i odinstalowany po ostatnim piknieciu - poza alarmem I2S nie pracuje.
    const uint32_t      SPK_RATE        = 16000;
    const uint16_t      SPK_FRAMES      = 128;      // 16 okresow 2 kHz
    const int16_t       SPK_AMPL        = 12000;
    int16_t             spkBuf[SPK_FRAMES * 2];     // stereo: ta sama probka w obu kanalach
    bool                spkInst         = false;
    bool                spkOn           = false;
    size_t              spkPos          = 0;

    void alertInit() {
        for (uint16_t i = 0; i < SPK_FRAMES; i++) {
            int16_t v = (int16_t)(sinf(2.0f * (float)PI * (float)(i % 8) / 8.0f) * SPK_AMPL);
            spkBuf[2 * i]       = v;
            spkBuf[2 * i + 1]   = v;
        }
    }

    bool spkInstall() {
        if (spkInst) return true;
        i2s_config_t c = {};
        c.mode                  = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX);
        c.sample_rate           = SPK_RATE;
        c.bits_per_sample       = I2S_BITS_PER_SAMPLE_16BIT;
        c.channel_format        = I2S_CHANNEL_FMT_RIGHT_LEFT;
        c.communication_format  = I2S_COMM_FORMAT_STAND_I2S;
        c.intr_alloc_flags      = 0;
        c.dma_buf_count         = 4;
        c.dma_buf_len           = 256;
        c.use_apll              = false;
        c.tx_desc_auto_clear    = true;             // brak danych = cisza, nie powtarzanie bufora
        NOTIFICATION_Utils::speakerWaitFree(600);  // sygnal trackera dogrywa sie przed POCSAG
        if (i2s_driver_install(SPK_I2S_PORT, &c, 0, nullptr) != ESP_OK) return false;
        i2s_pin_config_t pc = {};
        pc.mck_io_num   = I2S_PIN_NO_CHANGE;
        pc.bck_io_num   = DAC_I2S_BCK;
        pc.ws_io_num    = DAC_I2S_WS;
        pc.data_out_num = DAC_I2S_DOUT;
        pc.data_in_num  = I2S_PIN_NO_CHANGE;
        if (i2s_set_pin(SPK_I2S_PORT, &pc) != ESP_OK) {
            i2s_driver_uninstall(SPK_I2S_PORT);
            return false;
        }
        spkInst = true;
        return true;
    }

    void spkUninstall() {
        if (!spkInst) return;
        i2s_stop(SPK_I2S_PORT);
        i2s_driver_uninstall(SPK_I2S_PORT);
        spkInst = false;
    }

    void alertService() {
        if (spkOn) {
            const size_t total = sizeof(spkBuf);
            for (uint8_t guard = 0; guard < 8; guard++) {   // dokladanie bez czekania
                size_t written = 0;
                i2s_write(SPK_I2S_PORT, (const uint8_t*)spkBuf + spkPos, total - spkPos, &written, 0);
                if (written == 0) break;
                spkPos = (spkPos + written) % total;
            }
        } else if (spkInst && vibPulses == 0) {
            spkUninstall();                                 // po ostatnim piknieciu
        }
    }

    void alertHw(bool on) {
        if (on == spkOn) return;
        if (on) {
            if (!spkInstall()) return;
            spkOn  = true;
            spkPos = 0;
            i2s_start(SPK_I2S_PORT);
            alertService();
        } else {
            spkOn = false;
            if (spkInst) {
                i2s_stop(SPK_I2S_PORT);         // przerwa miedzy piknieciami: bez zegara wzmacniacz milknie
                i2s_zero_dma_buffer(SPK_I2S_PORT);
            }
        }
    }
#elif defined(HAS_TFT)
    void alertInit() {}

    void alertHw(bool on) {
        if (displayState) displayToggle(!on);
    }

    void alertService() {}
#else
    void alertInit() {}
    void alertHw(bool on) { (void)on; }
    void alertService() {}
#endif

    void vibrate(uint8_t pulses, uint16_t onMs, uint16_t offMs) {
        alertHw(false);                         // nowy alarm w trakcie poprzedniego: zacznij od przerwy
        vibPulses   = pulses;
        vibOnMs     = onMs;
        vibOffMs    = offMs;
        vibOn       = false;
        vibNext     = millis() + 150;
    }

    void vibrationTick() {
        alertService();
        if (vibPulses == 0 && !vibOn) return;
        uint32_t nowMs = millis();
        if ((int32_t)(nowMs - vibNext) < 0) return;
        if (vibOn) {
            alertHw(false);
            vibOn   = false;
            vibNext = nowMs + vibOffMs;
        } else if (vibPulses > 0) {
            alertHw(true);
            vibOn   = true;
            vibPulses--;
            vibNext = nowMs + vibOnMs;
        }
    }

    // ------------------------------------------------------------------ dekoder

    uint8_t mbits(const RxMsg& m, uint16_t pos, uint8_t n) {
        uint8_t v = 0;
        for (uint8_t k = 0; k < n; k++, pos++) {
            v |= ((m.data[pos >> 3] >> (pos & 7)) & 1) << k;
        }
        return v;
    }

    bool chunkBad(const RxMsg& m, unsigned chunk) {
        if (chunk >= BAD_WORDS * 32) return false;
        return (m.bad[chunk >> 5] >> (chunk & 31)) & 1;
    }

    void appendBits(uint32_t cw) {
        for (int i = 30; i >= 11; i--) {
            if (rx.nbits >= MSG_MAX_BITS) return;
            if (cw & (1UL << i)) rx.data[rx.nbits >> 3] |= 1 << (rx.nbits & 7);
            rx.nbits++;
        }
    }

    // zwraca true, gdy tekst konczy sie EOT/ETX, a za nim sa same zera (tak koncza tekst kodery: PC, egzumer, ten)
    bool decodeAlpha(const RxMsg& m, String& out, int& total, int& printable, int& letters) {
        for (uint16_t p = 0; p + 7 <= m.nbits && out.length() < TEXT_MAX; p += 7) {
            uint8_t c = mbits(m, p, 7);
            if (chunkBad(m, p / 20) || chunkBad(m, (p + 6) / 20)) {
                total++;                                // znak z nieczytelnego slowa: nie konczy tekstu
                printable++;
                out += '?';
                continue;
            }
            if (c == 3 || c == 4 || c == 0x17) {        // ETX / EOT / ETB
                bool zeroTail = true;
                for (uint16_t q = p + 7; q < m.nbits && zeroTail; q++) {
                    if ((m.data[q >> 3] >> (q & 7)) & 1) zeroTail = false;
                }
                return c != 0x17 && zeroTail;
            }
            if (c == 0) continue;
            total++;
            if (c >= 32 && c < 127) {
                printable++;
                if (((c | 32) >= 'a') && ((c | 32) <= 'z')) letters++;
            } else {
                c = '.';
            }
            out += (char)c;
        }
        return false;
    }

    void decodeNumeric(const RxMsg& m, String& out) {
        for (uint16_t p = 0; p + 4 <= m.nbits && out.length() < TEXT_MAX; p += 4) {
            out += chunkBad(m, p / 20) ? '?' : NUM_CHARS[mbits(m, p, 4)];
        }
        while (out.endsWith(" ")) out.remove(out.length() - 1);
    }

    void alertFor(uint8_t flags) {
        if (cfg.vibrate == 0) return;
        if (flags & (F_MINE | F_GROUP)) {
            vibrate(1, 240, 0);                 // do mnie / do wszystkich: jedno pikniecie 2x dluzsze (uzytkownik 07.11)
        } else if (cfg.vibrate == 2) {
            vibrate(1, 120, 0);
        }
    }

    void closeMsg() {
        if (!msgOpen) return;
        msgOpen = false;

        Msg m;
        m.time  = nowUtc();
        m.ric   = rx.ric;
        m.func  = rx.func;
        m.rssi  = msgRssi;
        m.baud  = BAUDS[cfg.baudIdx];
        m.flags = 0;

        String alpha, numeric;
        int total = 0, printable = 0, letters = 0;
        bool eotEnd = decodeAlpha(rx, alpha, total, printable, letters);
        decodeNumeric(rx, numeric);
        bool alphaOk = total > 0 && printable * 100 >= total * 85;
        // funkcja 0 = zwyczajowo cyfry; tekst tylko z pewnym zakonczeniem (EOT + zera). Dopelnienie cyfr spacjami
        // (0xC) czytane jako tekst daje drukowalne litery, wiec sam odsetek drukowalnych tu nie wystarcza.
        bool useNum;
        if (rx.nbits == 0) {
            useNum = false;                     // sam sygnal (bez tresci)
        } else if (rx.func == 0) {
            useNum = !(alphaOk && eotEnd && printable == total);
        } else {
            useNum = !alphaOk;
        }
        m.text = useNum ? numeric : alpha;
        m.alt  = useNum ? alpha : numeric;
        if (useNum) m.flags |= F_NUM;
        if (rx.anyBad) m.flags |= F_BAD;
        if (cfg.ownRic != 0 && rx.ric == cfg.ownRic) m.flags |= F_MINE;
        if (rx.ric == cfg.groupRic) m.flags |= F_GROUP;
        if (cfg.filterMine && !(m.flags & (F_MINE | F_GROUP))) return;     // filtr: nie do mnie
        m.flags |= F_NEW;

        rxCount++;
        addHistory(m);
        alertFor(m.flags);
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "POCSAG", "RX RIC %s F%d: %s", String(m.ric).c_str(), (int)m.func, m.text.c_str());
    }

    void handleCw(uint32_t cw, uint8_t e, uint8_t idx) {
        if (e > 2) {                            // nie do poprawienia: znaki z tego slowa beda jako '?'
            if (msgOpen) {
                rx.anyBad = true;
                unsigned chunk = rx.nbits / 20;
                if (chunk < BAD_WORDS * 32) rx.bad[chunk >> 5] |= 1UL << (chunk & 31);
                appendBits(cw);
            }
            return;
        }
        if (cw == IDLE_CW) {
            closeMsg();
            return;
        }
        if (!(cw & 0x80000000UL) && msgOpen && e >= 2) {   // "adres" z 2 poprawkami w srodku tresci:
            rx.anyBad = true;                               // najpewniej zle poprawione slowo danych
            unsigned chunk = rx.nbits / 20;
            if (chunk < BAD_WORDS * 32) rx.bad[chunk >> 5] |= 1UL << (chunk & 31);
            appendBits(cw);
            return;
        }
        if (!(cw & 0x80000000UL)) {             // slowo adresu
            closeMsg();
            memset(&rx, 0, sizeof(rx));
            rx.ric  = (((cw >> 13) & 0x3FFFFUL) << 3) | (idx >> 1);
            rx.func = (cw >> 11) & 3;
            msgOpen = true;
            msgRssi = curRssi;
            return;
        }
        if (msgOpen) appendBits(cw);
    }

    void processBatch(const Batch& b) {
        uint32_t bm = batchMs();
        bool cont = inTx && (b.t - lastBatchProcMs) < (bm * 16) / 10;
        if (!cont) {
            closeMsg();                         // poprzednie nadanie urwane albo skonczone
            txBatchCount = 0;
        }
        uint32_t cws[16];
        uint8_t errs[16];
        int good = 0;
        for (uint8_t i = 0; i < 16; i++) {
            uint32_t cw = ((uint32_t)b.data[4 * i] << 24) | ((uint32_t)b.data[4 * i + 1] << 16) |
                          ((uint32_t)b.data[4 * i + 2] << 8) | (uint32_t)b.data[4 * i + 3];
            if (b.inv) cw = ~cw;
            uint32_t raw = cw;
            errs[i] = cwFix(&cw);
            if (errs[i] <= 2) {                         // AFC: kierunek poprawionych bitow
                uint32_t d = raw ^ cw;
                afcN01 += (uint16_t)__builtin_popcount(d & raw);
                afcN10 += (uint16_t)__builtin_popcount(d & ~raw);
                afcWords++;
                afcErrBits += errs[i];
            }
            afcInv = b.inv;
            cws[i]  = cw;
            if (errs[i] <= 2) good++;
        }
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "POCSAG", "paczka: dobrych slow %d/16, wariant %s, RSSI %d", good, b.inv ? "N" : "O", (int)b.rssi);
        if (txBatchCount == 0 && good < 8) {    // pierwsza paczka prawie sama z bledow: szum
            inTx = false;
            return;
        }
        inTx            = true;
        lastBatchProcMs = b.t;
        txBatchCount++;
        curRssi         = b.rssi;
        for (uint8_t i = 0; i < 16; i++) handleCw(cws[i], errs[i], i);

        if (cfg.polarity == 0 && cfg.learnedInv < 0 && good >= 12) {
            cfg.learnedInv = b.inv ? 1 : 0;     // AUTO: wariant wykryty, zapamietaj (tez dla nadawania)
            settingsDirty  = true;
            uiDirty        = true;
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "POCSAG", "Polaryzacja wykryta: %s", b.inv ? "N" : "O");
        }
    }

    void processQueue() {
        while (qTail != qHead) {
            processBatch(queue[qTail]);
            qTail = (qTail + 1) % QUEUE_LEN;
        }
    }

    // ------------------------------------------------------------------ radio

    void startRx() {
        if (!radioOk) return;
        bool inv = rxInv();
        uint32_t pat = inv ? (~SYNC_TAIL & 0xFFFFFFUL) : SYNC_TAIL;
        uint8_t sw[3] = {(uint8_t)(pat >> 16), (uint8_t)(pat >> 8), (uint8_t)pat};
        radio.standby();
        radio.setSyncWord(sw, 3);
        // preambula tylko jako flaga do diagnostyki (RXSTAN), na DIO1 zostaje koniec pakietu i slowo synchr.
        radio.setDioIrqParams(RADIOLIB_SX126X_IRQ_RX_DONE | RADIOLIB_SX126X_IRQ_SYNC_WORD_VALID | RADIOLIB_SX126X_IRQ_PREAMBLE_DETECTED,
                              RADIOLIB_SX126X_IRQ_RX_DONE | RADIOLIB_SX126X_IRQ_SYNC_WORD_VALID);
        radio.setBufferBaseAddress(0, 0);
        // startReceive() z RadioLib ustawia wlasne parametry pakietu, dlatego podajemy je sami:
        // detektor preambuly 16 bitow, slowo 24 bity (koniec preambuly + poczatek FSC), stale 255 B
        radio.setPacketParamsFSK(0, RADIOLIB_SX126X_GFSK_PREAMBLE_DETECT_16, RADIOLIB_SX126X_GFSK_CRC_OFF, 24,
                                 RADIOLIB_SX126X_GFSK_ADDRESS_FILT_OFF, RADIOLIB_SX126X_GFSK_WHITENING_OFF,
                                 RADIOLIB_SX126X_GFSK_PACKET_FIXED, CAP_BYTES);
        radio.clearIrqStatus(RADIOLIB_SX126X_IRQ_ALL);
        radio.setRx(RADIOLIB_SX126X_RX_TIMEOUT_INF);
        rxInvActive = inv;
        syncSeenMs  = 0;
        lastArmMs   = millis();
        contMode    = false;
    }

    // kolejna paczka tego samego nadania: zaczep na ostatnich 16 bitach FSC, bez detektora preambuly, 64 B
    void contRx() {
        uint16_t pat = rxInvActive ? (uint16_t)~CONT_SYNC : CONT_SYNC;
        uint8_t sw[2] = {(uint8_t)(pat >> 8), (uint8_t)pat};
        radio.standby();
        radio.setSyncWord(sw, 2);
        radio.setPacketParamsFSK(0, RADIOLIB_SX126X_GFSK_PREAMBLE_DETECT_OFF, RADIOLIB_SX126X_GFSK_CRC_OFF, 16,
                                 RADIOLIB_SX126X_GFSK_ADDRESS_FILT_OFF, RADIOLIB_SX126X_GFSK_WHITENING_OFF,
                                 RADIOLIB_SX126X_GFSK_PACKET_FIXED, BATCH_BYTES);
        radio.clearIrqStatus(RADIOLIB_SX126X_IRQ_ALL);
        radio.setRx(RADIOLIB_SX126X_RX_TIMEOUT_INF);
        uint32_t nowMs = millis();
        contMode    = true;
        contUntilMs = nowMs + (64UL * 1000UL) / BAUDS[cfg.baudIdx] + 30;     // zaczep ma przyjsc po ~20 bitach
        syncSeenMs  = 0;
        lastArmMs   = nowMs;
    }

    // chwile, w ktorych rysowanie ekranu (kilkadziesiat ms) spozniloby przelaczenie na kolejna paczke
    bool radioCritical() {
        if (!active || !radioOk) return false;
        uint32_t nowMs = millis();
        if (contMode && !syncSeenMs) return true;
        if (syncSeenMs && nowMs - syncSeenMs + 150 > captureMs()) return true;
        return false;
    }

    // 06.11: przy czystym sygnale (zlapane paczki 16/16) czesc nadan nie dala zadnego zaczepu. Co 10 s bez
    // odbioru stan ukladu do logu (flagi: 0x0004 = preambula wykryta od ostatniego wpisu, RSSI chwilowe),
    // a po 10 s bez zaczepu ponowny start odbioru. Kazda obsluga konczy sie zapisem do radia (jak serviceRadio).
    void radioWatch(uint32_t nowMs) {
        if (!radioOk || txActive || rxBusy() || digitalRead(RADIO_DIO1_PIN) == HIGH) return;
        if (nowMs - lastDiagMs < DIAG_MS) return;
        lastDiagMs = nowMs;
        uint32_t irq = radio.getIrqFlags();
        int16_t rssi = (int16_t)radio.getRSSI(false);
        bool rearm = nowMs - lastArmMs >= REARM_MS && nowMs - lastBatchProcMs >= REARM_MS;
        if (rearm) {
            startRx();
        } else {
            radio.clearIrqStatus(RADIOLIB_SX126X_IRQ_PREAMBLE_DETECTED);
        }
        Serial.printf("RXSTAN irq=%04X preambula=%d rssi=%d korekta=%d%s\r\n", (unsigned)irq,
                      (irq & RADIOLIB_SX126X_IRQ_PREAMBLE_DETECTED) ? 1 : 0, (int)rssi, (int)cfg.freqCorrHz,
                      rearm ? " ponowny start RX" : "");
    }

    bool radioInit() {
        int16_t state = radio.beginFSK(freqMHz(), BAUDS[cfg.baudIdx] / 1000.0f, 4.5f, rxBwKhz(),
                                       LoRa_Utils::validPower(cfg.txPower), 576, RADIO_TCXO_VOLTAGE);
        if (state != RADIOLIB_ERR_NONE) {
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_ERROR, "POCSAG", "beginFSK blad %d", (int)state);
            radioOk     = false;
            statusMsg   = "BLAD RADIA " + String(state);
            return false;
        }
        radio.setDio2AsRfSwitch(true);
        radio.setRxBoostedGainMode(true);
        radio.setCurrentLimit(140);
        radio.setDataShaping(RADIOLIB_SHAPING_NONE);
        radio.setCRC(0);
        radio.setWhitening(false);
        radio.fixedPacketLengthMode(BATCH_BYTES);
        radioOk = true;
        qHead = qTail = 0;
        inTx        = false;
        lastBatchMs = 0;
        startRx();
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "POCSAG", "RX %s MHz %d bit/s", freqString(cfg.freqHz).c_str(), (int)BAUDS[cfg.baudIdx]);
        return true;
    }

    uint32_t capWord(const uint8_t* d, uint16_t pos) {     // 32 bity od pozycji pos (MSB pierwszy)
        uint32_t w = 0;
        for (uint8_t i = 0; i < 32; i++, pos++) w = (w << 1) | ((d[pos >> 3] >> (7 - (pos & 7))) & 1);
        return w;
    }

    uint8_t bitDiff(uint32_t a, uint32_t b) {
        uint32_t x = a ^ b;
        uint8_t n = 0;
        while (x) {
            x &= x - 1;
            n++;
        }
        return n;
    }

    // slowo z brakujacymi ostatnimi bitami (koniec przechwycenia): brakujace bity dobrane tak, zeby BCH
    // potrzebowal najmniej poprawek (bity 0-3 slowa to kontrola BCH i parzystosc, tresc jest cala)
    uint32_t capWordTail(const uint8_t* d, uint16_t pos, uint16_t nbits, bool inv) {
        uint8_t have = (uint8_t)(nbits - pos), miss = 32 - have;
        uint32_t w = 0;
        for (uint8_t i = 0; i < have; i++, pos++) w = (w << 1) | ((d[pos >> 3] >> (7 - (pos & 7))) & 1);
        w <<= miss;
        uint32_t best = w;
        uint8_t bestE = 255;
        for (uint32_t f = 0; f < (1UL << miss); f++) {
            uint32_t c = w | f;
            uint32_t n = inv ? ~c : c;
            uint8_t e = cwFix(&n);
            if (e < bestE) {
                bestE = e;
                best = c;
            }
        }
        return best;
    }

    // przechwycenie po preambule (203 B): bity 4..31 FSC, paczka, [FSC, paczka]... -> paczki do kolejki
    void captureToBatches(const uint8_t* d, bool inv, int16_t rssi, uint32_t t) {
        const uint16_t nbits = CAP_BYTES * 8;
        uint32_t fscRest = capWord(d, 0) >> 4;             // 28 bitow
        if (inv) fscRest = ~fscRest;
        Serial.printf("RXHEX %s RSSI %d FSC-reszta zlych %d\r\n", inv ? "N" : "O", (int)rssi,
                      (int)bitDiff(fscRest & 0x0FFFFFFFUL, FSC & 0x0FFFFFFFUL));
        for (int i = 0; i < CAP_BYTES; i += 32) {          // surowe bity do analizy (log szeregowy)
            Serial.print("RXHEX ");
            for (int k = i; k < i + 32 && k < CAP_BYTES; k++) Serial.printf("%02X", d[k]);
            Serial.print("\r\n");
        }
        if (bitDiff(fscRest & 0x0FFFFFFFUL, FSC & 0x0FFFFFFFUL) > 6) return;     // falszywy zaczep
        uint16_t pos = 28;
        for (uint8_t k = 0; k < 4; k++) {
            if (k > 0) {                                    // FSC przed kolejna paczka
                if (pos + 32 > nbits) break;
                uint32_t f = capWord(d, pos);
                if (inv) f = ~f;
                if (bitDiff(f, FSC) > FSC_TOL) break;       // koniec nadania
                pos += 32;
            }
            if (pos + 32 > nbits) break;
            uint8_t next = (qHead + 1) % QUEUE_LEN;
            Batch& b = queue[qHead];
            bool partial = false;
            for (uint8_t i = 0; i < 16; i++) {
                uint32_t w;
                if (pos + 32 <= nbits) {
                    w = capWord(d, pos);
                    pos += 32;
                } else if (pos + 28 <= nbits && pos < nbits) {      // ostatnie slowo bez 1-4 bitow
                    w = capWordTail(d, pos, nbits, inv);
                    pos = nbits;
                    partial = true;
                } else {
                    w = inv ? ~IDLE_CW : IDLE_CW;           // reszta paczki poza zebranymi bitami
                    partial = true;
                }
                b.data[4 * i]     = (uint8_t)(w >> 24);
                b.data[4 * i + 1] = (uint8_t)(w >> 16);
                b.data[4 * i + 2] = (uint8_t)(w >> 8);
                b.data[4 * i + 3] = (uint8_t)w;
            }
            if (k > 0) {                                    // kolejna paczka: musi byc w wiekszosci czytelna (nie szum)
                int good = 0;
                for (uint8_t i = 0; i < 16; i++) {
                    uint32_t w = ((uint32_t)b.data[4 * i] << 24) | ((uint32_t)b.data[4 * i + 1] << 16) |
                                 ((uint32_t)b.data[4 * i + 2] << 8) | (uint32_t)b.data[4 * i + 3];
                    if (inv) w = ~w;
                    if (cwFix(&w) <= 2) good++;
                }
                if (good < 8) break;
            }
            b.rssi  = rssi;
            b.inv   = inv;
            b.t     = t;
            if (next != qTail) qHead = next;
            Serial.printf("RXHEX paczka %u do dekodera\r\n", (unsigned)(k + 1));
            if (partial) break;
        }
    }

    bool contToBatch(const uint8_t* d, bool inv, int16_t rssi, uint32_t t);

    // Radio czytane przez SPI tylko na zdarzenie (DIO1 = RX_DONE lub SYNC_WORD_VALID), nie co kilka ms,
    // i kazda obsluga konczy sie zapisem do radia (czyszczenie flag).
    void serviceRadio() {
        if (!active || !radioOk || txActive) return;
        if (digitalRead(RADIO_DIO1_PIN) != HIGH) return;
        uint32_t nowMs = millis();
        uint32_t irq = radio.getIrqFlags();
        if (irq & RADIOLIB_SX126X_IRQ_RX_DONE) {
            uint8_t offset = 0;
            radio.getPacketLength(true, &offset);
            static uint8_t raw[CAP_BYTES];
            bool wasCont = contMode;
            radio.readBuffer(raw, wasCont ? BATCH_BYTES : CAP_BYTES, offset);
            int16_t rssi = (int16_t)radio.getRSSI(true);
            // najpierw zaczep na kolejna paczke (zostaje ~20 bitow), dopiero potem dekodowanie i log.
            // 06.11 (RXSTAN): po pakiecie uklad w trybie ciaglym czasem przestawal wykrywac preambule
            // (silny sygnal -46 dBm, flaga preambuly 0) az do ponownego startu - wiec start po kazdym pakiecie
            contRx();
            if (!wasCont) {
                contBatches = 0;
                captureToBatches(raw, rxInvActive, rssi, nowMs);
            } else if (contToBatch(raw, rxInvActive, rssi, nowMs)) {
                contBatches++;
            } else {
                startRx();                      // nieczytelna: koniec nadania
            }
            lastBatchMs = nowMs;
        } else if (irq & RADIOLIB_SX126X_IRQ_SYNC_WORD_VALID) {
            syncSeenMs = nowMs;                 // uklad zbiera 255 B (rxBusy pilnuje czasu)
            radio.clearIrqStatus(RADIOLIB_SX126X_IRQ_SYNC_WORD_VALID);
        } else {
            radio.clearIrqStatus(RADIOLIB_SX126X_IRQ_ALL);
        }
    }

    // kolejna paczka dlugiego nadania (64 B = 16 slow od razu po FSC) -> kolejka; false = szum (koniec nadania)
    bool contToBatch(const uint8_t* d, bool inv, int16_t rssi, uint32_t t) {
        int good = 0;
        for (uint8_t i = 0; i < 16; i++) {
            uint32_t w = ((uint32_t)d[4 * i] << 24) | ((uint32_t)d[4 * i + 1] << 16) | ((uint32_t)d[4 * i + 2] << 8) | d[4 * i + 3];
            if (inv) w = ~w;
            if (cwFix(&w) <= 2) good++;
        }
        Serial.printf("RXHEX dalsza paczka %u: dobrych slow %d/16\r\n", (unsigned)(contBatches + 4), good);
        if (good < 8) return false;
        uint8_t next = (qHead + 1) % QUEUE_LEN;
        Batch& b = queue[qHead];
        memcpy(b.data, d, BATCH_BYTES);
        b.rssi = rssi;
        b.inv  = inv;
        b.t    = t;
        if (next != qTail) qHead = next;
        return true;
    }

    void busyService() {                        // w trakcie odswiezania e-papieru
#ifdef HAS_TCA8418_KEYBOARD
        TDECKPRO_Keyboard::poll();
#endif
        serviceRadio();
    }

    // ------------------------------------------------------------------ nadawanie

    uint8_t numSym(char c) {
        if (c >= '0' && c <= '9') return c - '0';
        switch (c) {
            case '*': return 0xA;
            case 'U': case 'u': return 0xB;
            case '-': return 0xD;
            case ')': return 0xE;
            case '(': return 0xF;
            default: return 0xC;                // spacja
        }
    }

    uint8_t buildMessage(uint32_t* cw, uint32_t ric, uint8_t func, bool numeric, const String& text) {
        uint8_t n = 0, nb = 0;
        uint32_t acc = 0;
        while (n < (ric & 7) * 2) cw[n++] = IDLE_CW;
        cw[n++] = bchEnc(((ric >> 3) << 2) | (func & 3));
        unsigned len = text.length();
        if (len > 0) {
            for (unsigned i = 0; i <= len; i++) {
                uint8_t sym, bits;
                if (numeric) {
                    if (i == len) break;
                    sym  = numSym(text[i]);
                    bits = 4;
                } else {
                    sym  = (i == len) ? 4 : ((uint8_t)text[i] & 0x7F);     // EOT na koncu, jak koder na PC
                    bits = 7;
                }
                for (uint8_t b = 0; b < bits; b++) {
                    acc = (acc << 1) | ((sym >> b) & 1);
                    if (++nb == 20) {
                        if (n >= TX_MAX_CW) return 0;
                        cw[n++] = bchEnc((1UL << 20) | acc);
                        acc = 0;
                        nb  = 0;
                    }
                }
            }
            if (nb) {                           // dopelnienie: cyfry spacjami (0xC), tekst zerami
                for (; nb < 20; nb++) acc = (acc << 1) | (numeric ? ((0xCU >> (nb & 3)) & 1) : 0);
                if (n >= TX_MAX_CW) return 0;
                cw[n++] = bchEnc((1UL << 20) | acc);
            }
        }
        if (n >= TX_MAX_CW) return 0;
        cw[n++] = IDLE_CW;
        while (n % 16) cw[n++] = IDLE_CW;
        return n;
    }

    int signatureLength(bool numeric) {
        if (cfg.ownRic == 0 || cfg.signature == 0) return 0;
        if (cfg.signature == 2 && numeric) return 0;            // dwukropka nie ma w alfabecie cyfr
        return String(cfg.ownRic).length() + (cfg.signature == 1 ? 3 : 2);
    }

    String withSignature(const String& text, bool numeric) {
        if (text.length() == 0 || signatureLength(numeric) == 0) return text;
        if (cfg.signature == 1) return "(" + String(cfg.ownRic) + ") " + text;
        return String(cfg.ownRic) + ": " + text;
    }

    int capacity(uint32_t ric, bool numeric) {
        int avail = TX_MAX_CW - 2 * (int)(ric & 7) - 2;         // slowo adresu + co najmniej jedno IDLE
        int chars = numeric ? avail * 5 : (avail * 20) / 7 - 1;
        return chars - signatureLength(numeric);
    }

    void put32(uint8_t* p, uint32_t v) {
        p[0] = v >> 24;
        p[1] = v >> 16;
        p[2] = v >> 8;
        p[3] = v;
    }

    void drawTxScreen(uint32_t ric, uint16_t bytes);

    bool transmit(uint32_t ric, uint8_t func, bool numeric, const String& text, String& err) {
        uint32_t cw[TX_MAX_CW];
        uint8_t n = buildMessage(cw, ric, func, numeric, text);
        if (n == 0) {
            err = "ZA DLUGA WIADOMOSC";
            return false;
        }
        if (!radioOk) {
            err = "RADIO NIE DZIALA";
            return false;
        }
        uint8_t buf[255];
        uint16_t len = 0;
        for (uint8_t b = 0; b < n / 16; b++) {
            if (b > 0) {
                put32(buf + len, FSC);
                len += 4;
            }
            for (uint8_t i = 0; i < 16; i++) {
                put32(buf + len, cw[b * 16 + i]);
                len += 4;
            }
        }
        bool inv = txInv();
        if (inv) {
            for (uint16_t i = 0; i < len; i++) buf[i] ^= 0xFF;
        }

        uint32_t t0 = millis();                 // nie wchodz w cudze nadanie
        while (rxBusy() && millis() - t0 < 8000) {
            serviceRadio();
            processQueue();
            delay(5);
        }

        drawTxScreen(ric, len);

        // preambula ukladu (0x55) 544 bity + w slowie synchronizacji 32 bity 1010 i FSC: koniec preambuly
        // "...1010 0111" jak u koderow PC i egzumera (na nim zaczepia sie odbior), razem 576 bitow preambuly
        uint8_t sw[8] = {0xAA, 0xAA, 0xAA, 0xAA, (uint8_t)(FSC >> 24), (uint8_t)(FSC >> 16), (uint8_t)(FSC >> 8), (uint8_t)FSC};
        if (inv) {
            for (uint8_t i = 0; i < 8; i++) sw[i] ^= 0xFF;
        }
        txActive = true;
        radio.standby();
        radio.setSyncWord(sw, 8);
        radio.setPreambleLength(544);
        radio.setOutputPower(LoRa_Utils::validPower(cfg.txPower));
        int16_t state = radio.transmit(buf, len);
        txActive = false;
        startRx();
        if (state != RADIOLIB_ERR_NONE) {
            err = "BLAD NADAWANIA " + String(state);
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_ERROR, "POCSAG", "TX blad %d", (int)state);
            return false;
        }
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "POCSAG", "TX RIC %s F%d: %s", String(ric).c_str(), (int)func, text.c_str());
        return true;
    }

    // ------------------------------------------------------------------ rysowanie

    Adafruit_GFX& g() {
        return PSCR::gfx();
    }

    int W() {
        return PSCR::width();
    }

    int H() {
        return PSCR::height();
    }

    int charsNormal() {                     // FreeMonoBold9pt: 11 px na znak (Pro 21, Plus 28)
        return (W() - 2) / 11;
    }

    int charsSmall() {                      // 6x8: Pro 40, Plus 53
        return W() / 6;
    }

    void smallAt(int x, int yTop, const String& text, bool inverted = false) {
        PSCR::fontSmall();
        PSCR::textAt(x, yTop, text, inverted);
    }

    void normalAt(int x, int baseline, const String& text, bool inverted = false) {
        PSCR::fontNormal();
        PSCR::textAt(x, baseline, text, inverted);
    }

    // klawisze w podpowiedziach: Pro (TCA8418, Alt/Sym, przycisk z boku) / Plus (klawiatura + kulka)
#ifdef HAS_EPAPER
    const char*     K_ESC           = "ESC";
    const char*     K_BACK          = "ESC";
    const char*     K_DIGITS        = "Sym+litera";
    const char*     K_SELECT        = "Alt+E/X wybor";
    const char*     BOARD_NAME      = "T-Deck Pro";
#else
    const char*     K_ESC           = "kulka w lewo";
    const char*     K_BACK          = "Q/kulka w lewo";      // 14.11: Q = wstecz (poza pisaniem)
    const char*     K_DIGITS        = "Alt+litera";
    const char*     K_SELECT        = "kulka wybor";
    const char*     BOARD_NAME      = "T-Deck Plus";
#endif

    String batteryText() {
        if (!batteryConnected) return "";
        String v = BATTERY_Utils::getBatteryInfoVoltage();
        return BATTERY_Utils::getPercentVoltageBattery(v.toFloat()) + "%";
    }

    void drawTop(const String& left) {
        g().fillRect(0, 0, W(), 22, C_BAR);
        normalAt(3, 16, left, true);
        String tm = hhmm(nowUtc());
        normalAt(W() - 5 * 11 - 3, 16, tm, true);
    }

    void drawStatusLine() {
        String s = String(BAUDS[cfg.baudIdx]) + " R:" + (cfg.ownRic ? String(cfg.ownRic) : String("-")) +
                   " G:" + String(cfg.groupRic) + " " + (cfg.filterMine ? "MOJE" : "WSZ") + " " + batteryText();
        smallAt(2, 25, s.substring(0, charsSmall()));
        g().drawFastHLine(0, 35, W(), C_LINE);
    }

    void drawBottom(const String& text) {
        g().fillRect(0, H() - 12, W(), 12, C_STATUS);
        smallAt(2, H() - 10, text.substring(0, charsSmall()), true);
    }

    // nadawca z podpisu "(100) tresc" / "100: tresc" - tylko w wiadomosci tekstowej (w cyfrowej nawias to znak)
    bool msgSender(const Msg& m, uint32_t& from) {
        return !(m.flags & F_NUM) && m.text.length() && senderFromText(m.text, from);
    }

    // tresc bez podpisu nadawcy (nadawca w naglowku jako "100>102": uzytkownik 07.11 "relacja", "uzyj znakow")
    String textNoSender(const Msg& m) {
        uint32_t from;
        if (!msgSender(m, from)) return m.text;
        String t = m.text;
        t.trim();
        int k = t.startsWith("(") ? t.indexOf(')') : t.indexOf(':');
        String rest = t.substring(k + 1);
        rest.trim();
        return rest;
    }

    String msgHeader(const Msg& m) {
        String s = (m.flags & F_NEW) ? String("*") : String("");
        s += hhmm(m.time) + " ";
        uint32_t from;
        if (msgSender(m, from)) {
            s += String(from) + ">" + String(m.ric);
        } else {
            if (m.flags & F_SENT) s += ">";
            s += String(m.ric);
        }
        s += " F" + String(m.func);
        if (m.flags & F_SENT) {
            s += " NADANA";
        } else {
            s += " " + String(m.rssi) + "dB";
            if (m.flags & F_MINE) s += " MOJ";
            if (m.flags & F_GROUP) s += " GRP";
            if (m.flags & F_BAD) s += " !";
        }
        return s;
    }

    String msgBody(const Msg& m) {
        if (m.text.length() == 0) return (m.flags & F_SENT) ? String("(bez tresci)") : String("(sam sygnal)");
        String t = textNoSender(m);
        return t.length() ? t : String("(bez tresci)");
    }

    // lista: PELNE wiadomosci (uzytkownik 06.11), gesciej (linia 15 px) i do samego paska na dole, zeby
    // 3 najnowsze po 3 linie (np. 64 znaki) zmiescily sie na ekranie Plusa: 3 x 61 = 183 px z 189
    const size_t LIST_LINES = 9;            // tresc do 240 znakow = najwyzej 9 linii po 28
    const int    LINE_H     = 15;

    int blockHeight(const Msg& m) {
        size_t lines = wrapText(msgBody(m), charsNormal(), LIST_LINES, false).size();
        if (lines == 0) lines = 1;
        return 11 + (int)lines * LINE_H + 5;
    }

    const int LIST_TOP      = 38;
    int listBottom() { return H() - 13; }   // tuz nad paskiem na dole (H - 12)

    void ensureVisible() {
        if (sel < 0) sel = 0;
        if (sel >= (int)history.size()) sel = (int)history.size() - 1;
        if (sel < 0) sel = 0;
        if (scrollTop > sel) scrollTop = sel;
        while (scrollTop < sel) {
            int y = LIST_TOP;
            for (int i = scrollTop; i <= sel; i++) y += blockHeight(history[i]);
            if (y <= listBottom()) break;
            scrollTop++;
        }
    }

    void drawList() {
        int nNew = newCount();
        drawTop(freqString(cfg.freqHz) + " MHz" + (nNew ? "  nowe " + String(nNew) : String("")));
        drawStatusLine();
        if (history.empty()) {
            normalAt(4, 64, "Brak wiadomosci");
            int y = 80;
            const char* help[] = {
                "N      nowa wiadomosc",
                "C      czestotliwosc (MHz, P13=PMR)",
                "B      predkosc 512/1200/2400",
                "U      ustawienia (RIC, moc...)",
                "Q / X  wyjscie do LoRa APRS",
                "",
#ifdef HAS_EPAPER
                "Alt+E / Alt+X  w gore / w dol",
                "ENTER  otworz,  O lub #  odpowiedz",
                "Sym+litera = cyfry i znaki",
                "Shift 2x = CAPS LOCK",
                "",
                "Przycisk z boku: 1x dol, 2x wstecz,",
                "dlugo = wybierz"
#else
                "kulka gora / dol, klik = w dol",
                "spacja   do najnowszej",
                "ENTER / kulka w prawo   otworz",
                "Q / kulka w lewo   wstecz",
                "O lub #   odpowiedz",
                "Alt+litera = cyfry i znaki",
                "nadawanie dziala tez bez GPS"
#endif
            };
            for (size_t i = 0; i < sizeof(help) / sizeof(help[0]); i++) {
                smallAt(4, y, help[i]);
                y += 11;
            }
        } else {
            ensureVisible();
            int y = LIST_TOP;
            for (int i = scrollTop; i < (int)history.size(); i++) {
                const Msg& m = history[i];
                int h = blockHeight(m);
                if (y + h > listBottom() && i != scrollTop) break;
                if (i == sel) g().fillRect(0, y, W(), 10, C_SEL);
                smallAt(2, y + 1, msgHeader(m).substring(0, charsSmall()), i == sel);
                y += 11;
                std::vector<String> lines = wrapText(msgBody(m), charsNormal(), LIST_LINES, false);
                for (size_t l = 0; l < lines.size(); l++) {
                    if (y + LINE_H > listBottom()) break;       // tylko pierwsza, dluzsza niz ekran (reszta: ENTER)
                    normalAt(2, y + 12, lines[l]);
                    y += LINE_H;
                }
                if (lines.empty()) y += LINE_H;
                y += 2;
                g().drawFastHLine(0, y, W(), C_LINE);
                y += 3;
            }
        }
        String bottom = statusMsg.length() ? statusMsg : String("N nowa O odp C czest U ust I info Q/X wyjscie");
        int newAbove = 0;                   // nieprzeczytane nad widokiem (przewinieta lista)
        for (int i = 0; i < scrollTop && i < (int)history.size(); i++) {
            if (history[i].flags & F_NEW) newAbove++;
        }
        if (!statusMsg.length() && newAbove) bottom = "Wyzej nowe: " + String(newAbove) + "  SPACJA = najnowsza";
        if (!statusMsg.length() && !history.empty()) bottom += " " + String(sel + 1) + "/" + String(history.size());
        drawBottom(bottom);
    }

    void drawDetail() {
        if (history.empty()) {
            screen = SCR_LIST;
            drawList();
            return;
        }
        if (sel >= (int)history.size()) sel = (int)history.size() - 1;
        const Msg& m = history[sel];
        drawTop("WIAD. " + String(sel + 1) + "/" + String(history.size()));
        int y = 26;
        smallAt(2, y, fullDate(m.time));
        y += 11;
        uint32_t from;
        if (msgSender(m, from)) {
            smallAt(2, y, String(from) + " > " + String(m.ric) + "  F" + String(m.func) + "  " + String(m.baud) + " bit/s");
        } else {
            smallAt(2, y, "RIC " + String(m.ric) + "  F" + String(m.func) + "  " + String(m.baud) + " bit/s");
        }
        y += 11;
        String info;
        if (m.flags & F_SENT) {
            info = "NADANA";
        } else {
            info = "RSSI " + String(m.rssi) + " dBm";
            if (m.flags & F_MINE) info += "  DO MNIE";
            if (m.flags & F_GROUP) info += "  DO WSZYSTKICH";
            if (m.flags & F_BAD) info += "  BLEDY";
        }
        smallAt(2, y, info);
        y += 11;
        bool numShown = ((m.flags & F_NUM) != 0) != detailAlt;
        smallAt(2, y, String("Odczyt: ") + (numShown ? "CYFRY" : "TEKST") + "  (T = zmien)");
        y += 12;
        g().drawFastHLine(0, y, W(), C_LINE);
        y += 4;
        String body = detailAlt ? m.alt : textNoSender(m);
        if (body.length() == 0) body = "(brak)";
        std::vector<String> lines = wrapText(body, charsNormal(), 100, false);
        detailPerPage = (H() - 12 - y) / 16;                  // Pro 14 linii, Plus 9
        if (detailPerPage < 1) detailPerPage = 1;
        detailLines = (int)lines.size();
        if (detailTop >= detailLines) detailTop = 0;
        for (int l = detailTop; l < detailLines && l < detailTop + detailPerPage; l++) {
            normalAt(2, y + 12, lines[l]);
            y += 16;
        }
        String bottom = String("O odp T txt/cyf K usun ") + K_BACK + " wroc";
        if (detailLines > detailPerPage) {                    // dluga tresc: strony pod ENTER
            int pages = (detailLines + detailPerPage - 1) / detailPerPage;
            bottom = "str " + String(detailTop / detailPerPage + 1) + "/" + String(pages) + "  ENTER dalej  O odp  " + K_BACK + " wroc";
        }
        drawBottom(statusMsg.length() ? statusMsg : bottom);
    }

    uint32_t composeRic() {
        return composeGroup ? cfg.groupRic : (uint32_t)strtoul(composeRicStr.c_str(), nullptr, 10);
    }

    void drawCompose() {
        drawTop("NOWA " + freqString(cfg.freqHz));
        String to = composeGroup ? String("WSZYSCY") : composeRicStr;
        if (composeStep == 0 && !composeGroup) to += "_";
        normalAt(2, 42, "Do: " + to);
        String info = "F" + String(composeFunc) + " " + (composeNum ? "CYFRY" : "TEKST") + " " + String(BAUDS[cfg.baudIdx]) + " bit/s";
        if (composeGroup) info += " RIC " + String(cfg.groupRic);
        smallAt(2, 50, info);
        g().drawFastHLine(0, 61, W(), C_LINE);
        if (composeStep == 0) {
            int y = 70;
            const char* help[] = {
                "Wpisz RIC (1-7 cyfr):",
#ifdef HAS_EPAPER
                "Sym+litera albo od razu",
                "W E R S D F Z X C = 1..9, mikrofon = 0",
#else
                "Alt+litera albo od razu litery",
                "W E R S D F Z X C = 1..9, O = 0",
#endif
                "",
                "G lub #  do wszystkich (grupa)",
                "K        funkcja 0-3",
                "T        tekst / cyfry",
                "ENTER    dalej do tresci",
#ifdef HAS_EPAPER
                "ESC      anuluj (Alt+Q)"
#else
                "kulka w lewo / 2x klik   anuluj"
#endif
            };
            for (size_t i = 0; i < sizeof(help) / sizeof(help[0]); i++) {
                smallAt(4, y, help[i]);
                y += 11;
            }
            drawBottom(statusMsg.length() ? statusMsg : String("ENTER dalej  ") + K_ESC + " anuluj");
            return;
        }
        int sig = signatureLength(composeNum);
        if (sig > 0) smallAt(2, 66, "Podpis: " + withSignature("...", composeNum));
        int maxLines = (H() - 14 - 78) / 16;                    // Pro 14 (najwyzej 12), Plus 9
        if (maxLines > 12) maxLines = 12;
        std::vector<String> lines = wrapText(composeText + "_", charsNormal(), maxLines, true);
        int y = 78;
        for (size_t l = 0; l < lines.size(); l++) {
            normalAt(2, y + 12, lines[l]);
            y += 16;
        }
        int left = capacity(composeRic(), composeNum) - (int)composeText.length();
#ifdef HAS_EPAPER
        String bottom = statusMsg.length() ? statusMsg : ("zostalo " + String(left) + "  ENTER nadaj ESC anuluj");
#else
        String bottom = statusMsg.length() ? statusMsg : ("zostalo " + String(left) + "  ENTER nadaj  2x klik anuluj");
#endif
#ifdef HAS_TCA8418_KEYBOARD
        if (TDECKPRO_Keyboard::modifiers() & TDECKPRO_Keyboard::MOD_CAPS) bottom = "CAPS " + bottom;
#endif
        drawBottom(bottom);
    }

    String editTitle() {
        switch (editTarget) {
            case ED_FREQ:   return "CZESTOTLIWOSC";
            case ED_OWN:    return "MOJ RIC";
            case ED_GROUP:  return "RIC GRUPOWY";
            default:        return "KOREKTA Hz";
        }
    }

    void drawEdit() {
        drawTop(editTitle());
        normalAt(2, 50, editBuf + "_");
        g().drawFastHLine(0, 58, W(), C_LINE);
        int y = 66;
        std::vector<String> help;
        switch (editTarget) {
            case ED_FREQ:
                help = {"MHz, np. 439.9875 albo 446.15625", "P1..P16 = kanal PMR446 (P13)",
#ifdef HAS_EPAPER
                        "cyfry: Sym+litera lub W..C, M = kropka",
#else
                        "cyfry: Alt+litera lub W..C, O = 0, M = kropka",
#endif
                        "zakres SX1262: 150-960 MHz",
                        String("antena ") + BOARD_NAME + ": wersja 433 MHz", "albo 868/915 - poza pasmem slabo",
                        "teraz: " + freqString(cfg.freqHz) + " MHz"};
                break;
            case ED_OWN:
                help = {"1-7 cyfr (0..2097151), 0 = brak", "RIC dopisywany jako podpis nadawcy",
                        "i podswietlany przy odbiorze"};
                break;
            case ED_GROUP:
                help = {"RIC \"do wszystkich\" (0..2097151)", "domyslnie 2000000 (ramka 0)"};
                break;
            default:
                help = {"Hz, np. -1200 albo 350", "zakres +-20000, dodawana do", "odbioru i nadawania",
                        "minus: " + String(K_DIGITS).substring(0, 3) + "+I"};     // Sym+I / Alt+I
                break;
        }
        for (size_t i = 0; i < help.size(); i++) {
            smallAt(4, y, help[i]);
            y += 11;
        }
        if (editError.length()) {
            y += 6;
            normalAt(4, y + 12, editError);
        }
        drawBottom(String("ENTER zapisz  ") + K_ESC + " anuluj");
    }

    String settingValue(int i) {
        switch (i) {
            case 0:  return freqString(cfg.freqHz);
            case 1:  return String(BAUDS[cfg.baudIdx]);
            case 2:  return cfg.ownRic ? String(cfg.ownRic) : String("brak");
            case 3:  return String(cfg.groupRic);
            case 4:  return cfg.filterMine ? "MOJE+GRUPA" : "WSZYSTKIE";
            case 5:  return cfg.signature == 1 ? "(RIC)" : (cfg.signature == 2 ? "RIC:" : "BRAK");
            case 6:  return cfg.numericDefault ? "CYFRY" : "TEKST";
            case 7:  return String(cfg.func);
            case 8:  return String((int)cfg.txPower) + " dBm";
            case 9:  return polarityLabel();
            case 10: return cfg.rxBwIdx ? String(RX_BW_TAB[cfg.rxBwIdx], 1) + "k" : "AUTO " + String(rxBwKhz(), 1);
            case 11: return (cfg.freqCorrHz > 0 ? "+" : "") + String(cfg.freqCorrHz) + " Hz";
            case 12: return cfg.vibrate == 0 ? "WYL" : (cfg.vibrate == 1 ? "MOJE" : "WSZYSTKIE");
            case 13: return Utils::tzName();
            default: return "";
        }
    }

    const char* settingLabel(int i) {
        static const char* labels[SETTINGS_ITEMS] = {
            "Czest.", "Bit/s", "Moj RIC", "Grupa", "Odbior", "Podpis", "Typ", "Funkcja",
#ifdef BOARD_MOTOR_PIN
            "Moc", "Polar.", "Pasmo", "Korekta", "Wibr.", "Czas", "Kasuj historie", "Wyjdz do APRS"
#else
            "Moc", "Polar.", "Pasmo", "Korekta", "Dzwiek", "Czas", "Kasuj historie", "Wyjdz do APRS"
#endif
        };
        return (i >= 0 && i < SETTINGS_ITEMS) ? labels[i] : "";
    }

    void drawSettings() {
        drawTop("USTAWIENIA");
        int rows = (H() - 14 - 38) / 16 + 1;                    // Pro 17 (wszystkie 16), Plus 12
        if (rows > SETTINGS_ITEMS) rows = SETTINGS_ITEMS;
        if (setSel < setTop) setTop = setSel;
        if (setSel >= setTop + rows) setTop = setSel - rows + 1;
        if (setTop > SETTINGS_ITEMS - rows) setTop = SETTINGS_ITEMS - rows;
        if (setTop < 0) setTop = 0;
        PSCR::fontNormal();
        for (int i = setTop; i < SETTINGS_ITEMS && i < setTop + rows; i++) {
            int baseline = 38 + (i - setTop) * 16;
            String label = settingLabel(i);
            String line = label;
            String value = settingValue(i);
            if (value.length()) {
                while (line.length() < 8) line += " ";
                line += value;
            }
            if (i == setSel) g().fillRect(0, baseline - 12, rows < SETTINGS_ITEMS ? W() - 7 : W(), 16, C_SEL);
            normalAt(2, baseline, line.substring(0, charsNormal()), i == setSel);
        }
        if (rows < SETTINGS_ITEMS) {            // pasek przewijania: widac, ze lista ciagnie sie nizej
            int y0 = 26, h = rows * 16;
            g().drawRect(W() - 5, y0, 5, h, C_LINE);
            int th = h * rows / SETTINGS_ITEMS;
            g().fillRect(W() - 5, y0 + h * setTop / SETTINGS_ITEMS, 5, th < 6 ? 6 : th, C_LINE);
        }
        String bottom = String("ENTER zmien  ") + K_SELECT + "  " + K_BACK;
        if (rows < SETTINGS_ITEMS) bottom += "  " + String(setSel + 1) + "/" + String(SETTINGS_ITEMS);
        drawBottom(statusMsg.length() ? statusMsg : bottom);
    }

    void drawExit() {
        drawTop("POCSAG");
        normalAt(4, 80, "Wyjsc do LoRa APRS?");
        smallAt(4, 100, "Odbior POCSAG zostanie wylaczony,");
        smallAt(4, 111, "radio wroci do LoRa APRS.");
        smallAt(4, 133, "Odebrano w tej sesji: " + String(rxCount));
        drawBottom(String("ENTER tak   ") + K_BACK + " nie");
    }

    void drawTxScreen(uint32_t ric, uint16_t bytes) {
        PSCR::clear();
        drawTop("NADAJE");
        PSCR::fontBig();
        PSCR::textAt(30, 120, "NADAJE...");
        smallAt(10, 150, "RIC " + String(ric) + "  " + String(BAUDS[cfg.baudIdx]) + " bit/s");
        smallAt(10, 162, freqString(cfg.freqHz) + " MHz  " + String((int)cfg.txPower) + " dBm");
        uint32_t ms = ((576UL + 32UL + bytes * 8UL) * 1000UL) / BAUDS[cfg.baudIdx];
        smallAt(10, 174, "czas nadania ok. " + String(ms / 100 / 10.0, 1) + " s");
        PSCR::push();
    }

    void draw() {
        if (infoOn) return;                     // 14.11: INFO na ekranie
        if (statusMsg != statusShown) {         // nowy komunikat: od teraz 3 s
            statusShown = statusMsg;
            statusMs    = millis();
        }
        PSCR::clear();
        switch (screen) {
            case SCR_DETAIL:    drawDetail(); break;
            case SCR_COMPOSE:   drawCompose(); break;
            case SCR_EDIT:      drawEdit(); break;
            case SCR_SETTINGS:  drawSettings(); break;
            case SCR_EXIT:      drawExit(); break;
            default:            drawList(); break;
        }
        PSCR::push();
        lastDrawMs = millis();
        time_t t = toLocal(now());
        lastDrawMinute = minute(t);
    }

    // ------------------------------------------------------------------ akcje

    void startCompose(uint32_t ric, bool group, bool numeric, uint8_t func, uint8_t step) {
        composeRicStr   = ric ? String(ric) : String("");
        composeGroup    = group;
        composeNum      = numeric;
        composeFunc     = func;
        composeText     = "";
        composeStep     = step;
        screen          = SCR_COMPOSE;
    }

    void newMessage() {
        uint32_t last = 0;
        for (size_t i = 0; i < history.size(); i++) {      // ostatni adresat, do ktorego nadawalismy
            if (history[i].flags & F_SENT) {
                last = history[i].ric;
                break;
            }
        }
        bool group = last != 0 && last == cfg.groupRic;
        startCompose(group ? 0 : last, group, cfg.numericDefault, cfg.func, 0);
    }

    // ODPOWIEDZ: adresat z podpisu na poczatku tresci, bez podpisu wg RIC, na ktory przyszla
    void reply() {
        if (history.empty()) return;
        const Msg& m = history[sel];
        bool numeric = (m.flags & F_NUM) != 0;
        uint32_t ric = 0;
        if (m.flags & F_SENT) {
            ric = m.ric;
        } else if (senderFromText(m.text, ric)) {
            // podpis nadawcy
        } else if (m.flags & F_GROUP) {
            startCompose(0, true, numeric, m.func, 1);
            return;
        } else if (m.flags & F_MINE) {
            startCompose(0, false, numeric, m.func, 0);         // nadawca nieznany: wpisz RIC
            statusMsg = "Brak podpisu - wpisz RIC";
            return;
        } else {
            ric = m.ric;                                        // podsluch: do tego pagera
        }
        startCompose(ric, ric == cfg.groupRic, numeric, m.func, 1);
    }

    void sendCompose() {
        String text = composeText;
        text.trim();
        String full = withSignature(text, composeNum);
        uint32_t ric = composeRic();
        String err;
        bool ok = transmit(ric, composeFunc, composeNum, full, err);
        if (ok) {
            Msg m;
            m.time  = nowUtc();
            m.ric   = ric;
            m.func  = composeFunc;
            m.flags = F_SENT | (composeNum ? F_NUM : 0) | (composeGroup ? F_GROUP : 0);
            m.rssi  = 0;
            m.baud  = BAUDS[cfg.baudIdx];
            m.text  = full;
            m.alt   = "";
            screen  = SCR_LIST;
            addHistory(m);
            statusMsg = "Nadano do " + (composeGroup ? String("WSZYSCY") : String(ric));
        } else {
            statusMsg = err;
        }
        uiDirty = true;
    }

    void startEdit(EditTarget target, Screen back) {
        editTarget  = target;
        editReturn  = back;
        editError   = "";
        switch (target) {
            case ED_FREQ:   editBuf = freqString(cfg.freqHz); break;
            case ED_OWN:    editBuf = cfg.ownRic ? String(cfg.ownRic) : String(""); break;
            case ED_GROUP:  editBuf = String(cfg.groupRic); break;
            default:        editBuf = String(cfg.freqCorrHz); break;
        }
        screen = SCR_EDIT;
    }

    bool parseFreq(const String& in, uint32_t& hz) {
        String s = in;
        s.trim();
        s.replace(",", ".");
        if (s.startsWith("p") || s.startsWith("P")) {
            long ch = s.substring(1).toInt();
            if (ch < 1 || ch > 16) return false;
            hz = 446006250UL + (uint32_t)(ch - 1) * 12500UL;
            return true;
        }
        if (s.length() == 0) return false;
        int dot = s.indexOf('.');
        String whole = dot >= 0 ? s.substring(0, dot) : s;
        String frac  = dot >= 0 ? s.substring(dot + 1) : String("");
        for (unsigned i = 0; i < whole.length(); i++) if (!isDigit(whole[i])) return false;
        for (unsigned i = 0; i < frac.length(); i++) if (!isDigit(frac[i])) return false;
        while (frac.length() < 6) frac += "0";
        frac = frac.substring(0, 6);
        uint32_t mhz = (uint32_t)whole.toInt();
        hz = mhz * 1000000UL + (uint32_t)frac.toInt();
        return hz >= 150000000UL && hz <= 960000000UL;
    }

    void applyEdit() {
        editError = "";
        if (editTarget == ED_FREQ) {
            uint32_t hz;
            if (!parseFreq(editBuf, hz)) {
                editError = "Zla czestotliwosc";
                return;
            }
            cfg.freqHz = hz;
            radioInit();
            statusMsg = "RX " + freqString(hz) + " MHz";
        } else if (editTarget == ED_OWN || editTarget == ED_GROUP) {
            for (unsigned i = 0; i < editBuf.length(); i++) {
                if (!isDigit(editBuf[i])) {
                    editError = "Tylko cyfry";
                    return;
                }
            }
            uint32_t v = (uint32_t)strtoul(editBuf.c_str(), nullptr, 10);
            if (editBuf.length() > 7 || v > MAX_RIC) {
                editError = "Max 2097151";
                return;
            }
            if (editTarget == ED_OWN) {
                cfg.ownRic = v;
            } else {
                cfg.groupRic = v;
            }
        } else {
            long v = editBuf.toInt();
            if (v < -20000 || v > 20000) {
                editError = "Zakres +-20000 Hz";
                return;
            }
            cfg.freqCorrHz = (int32_t)v;
            radioInit();
        }
        settingsDirty = true;
        screen = editReturn;
    }

    void activateSetting(int i) {
        statusMsg = "";
        switch (i) {
            case 0:  startEdit(ED_FREQ, SCR_SETTINGS); return;
            case 1:
                cfg.baudIdx = (cfg.baudIdx + 1) % 3;
                radioInit();
                break;
            case 2:  startEdit(ED_OWN, SCR_SETTINGS); return;
            case 3:  startEdit(ED_GROUP, SCR_SETTINGS); return;
            case 4:  cfg.filterMine = !cfg.filterMine; break;
            case 5:  cfg.signature = (cfg.signature == 1) ? 2 : (cfg.signature == 2 ? 0 : 1); break;
            case 6:  cfg.numericDefault = !cfg.numericDefault; break;
            case 7:  cfg.func = (cfg.func + 1) % 4; break;
            case 8: {
                int k = 0;
                while (k < 7 && POWER_TAB[k] <= cfg.txPower) k++;
                cfg.txPower = POWER_TAB[k % 7];
                break;
            }
            case 9:
                cfg.polarity = (cfg.polarity + 1) % 3;
                if (cfg.polarity == 0) cfg.learnedInv = -1;     // AUTO od nowa
                startRx();
                break;
            case 10:
                cfg.rxBwIdx = (cfg.rxBwIdx + 1) % 5;
                radioInit();
                break;
            case 11: startEdit(ED_CORR, SCR_SETTINGS); return;
            case 12:
                cfg.vibrate = (cfg.vibrate + 1) % 3;
                if (cfg.vibrate) vibrate(1, 200, 0);
                break;
            case 13: Utils::setTimePL(!Utils::timePL()); break;     // to samo co Konfiguracja > Czas
            case 14:
                if (clearAskMs && millis() - clearAskMs < 5000) {
                    history.clear();
                    sel = scrollTop = 0;
                    histDirty   = true;
                    clearAskMs  = 0;
                    statusMsg   = "Historia skasowana";
                } else {
                    clearAskMs  = millis();
                    statusMsg   = "ENTER jeszcze raz = kasuj";
                }
                return;
            case 15: exit(); return;
            default: return;
        }
        settingsDirty = true;
    }

    // ------------------------------------------------------------------ klawisze

    void keyList(uint8_t k) {
        switch (k) {
            case 181:
                if (sel > 0) sel--;
                markRead(sel);
                break;
            case 182:
                if (sel + 1 < (int)history.size()) sel++;
                markRead(sel);
                break;
            case ' ':                               // do najnowszej
                sel         = 0;
                scrollTop   = 0;
                markRead(sel);
                break;
            case 13: case 183:
                if (!history.empty()) {
                    markRead(sel);
                    detailAlt   = false;
                    detailTop   = 0;
                    screen      = SCR_DETAIL;
                }
                break;
            case 'n': case 'N':
                newMessage();
                break;
            case 'o': case 'O': case '#': case 'r': case 'R':
                reply();
                break;
            case 'c': case 'C': case 'f': case 'F':
                startEdit(ED_FREQ, SCR_LIST);
                break;
            case 'u': case 'U':                         // (S = dol, WASD)
                setSel = 0;
                screen = SCR_SETTINGS;
                break;
            case 'b': case 'B':
                cfg.baudIdx = (cfg.baudIdx + 1) % 3;
                radioInit();
                settingsDirty = true;
                statusMsg = "Predkosc " + String(BAUDS[cfg.baudIdx]) + " bit/s";
                break;
            case 'x': case 'X': case 27:            // od razu do LoRa APRS (bez pytania), jak w VOICE
                exit();
                break;
            default:
                break;
        }
    }

    void keyDetail(uint8_t k) {
        switch (k) {
            case 27: case 180: case 8:
                screen = SCR_LIST;
                break;
            case 181:
                if (sel > 0) sel--;
                markRead(sel);
                detailAlt = false;
                detailTop = 0;
                break;
            case 182:
                if (sel + 1 < (int)history.size()) sel++;
                markRead(sel);
                detailAlt = false;
                detailTop = 0;
                break;
            case 13: case 183: case ' ':           // nastepna strona dlugiej tresci (po ostatniej: od poczatku)
                detailTop += detailPerPage;
                if (detailTop >= detailLines) detailTop = 0;
                break;
            case 'o': case 'O': case '#': case 'r': case 'R':
                reply();
                break;
            case 't': case 'T':
                detailAlt = !detailAlt;
                detailTop = 0;
                break;
            case 'k': case 'K':                         // usun (D = dalej, WASD)
                if (!history.empty()) {
                    history.erase(history.begin() + sel);
                    histDirty = true;
                    if (sel >= (int)history.size()) sel = (int)history.size() - 1;
                    if (sel < 0) sel = 0;
                    statusMsg = "Usunieta";
                    screen = SCR_LIST;
                }
                break;
            default:
                break;
        }
    }

    bool numericAllowed(char c) {
        return (c >= '0' && c <= '9') || c == '*' || c == 'U' || c == ' ' || c == '-' || c == '(' || c == ')';
    }

    // litera z cyfra na klawiszu -> cyfra (w=1 ... c=9, o=0 dla Plusa bez pewnego 0, m=.), inne bez zmian
    char keyDigit(char c) {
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
            case 'm': case 'M': return '.';
            default: return c;
        }
    }

    void keyCompose(uint8_t k) {
        char c = (char)k;
        if (composeStep == 0) {
            char d = keyDigit(c);
            if (d >= '0' && d <= '9') {
                String next = composeRicStr + d;
                if (next.length() <= 7 && strtoul(next.c_str(), nullptr, 10) <= MAX_RIC) composeRicStr = next;
                composeGroup = false;
            } else if (k == 8) {
                if (composeGroup) {
                    composeGroup = false;
                } else if (composeRicStr.length()) {
                    composeRicStr.remove(composeRicStr.length() - 1);
                }
            } else if (c == 'g' || c == 'G' || c == '#') {
                composeGroup = !composeGroup;
            } else if (c == 'k' || c == 'K') {
                composeFunc = (composeFunc + 1) % 4;
            } else if (c == 't' || c == 'T') {
                composeNum = !composeNum;
            } else if (k == 13 || k == 183) {
                if (composeGroup || composeRicStr.length()) {
                    composeStep = 1;
                } else {
                    statusMsg = "Wpisz RIC albo G = grupa";
                }
            } else if (k == 27 || k == 180) {
                screen = SCR_LIST;
            }
            return;
        }
        if (k == 13) {
            sendCompose();
            return;
        }
        if (k == 27) {
            screen = SCR_LIST;
            return;
        }
        if (k == 180) {
            composeStep = 0;
            return;
        }
        if (k == 8) {
            if (composeText.length()) {
                composeText.remove(composeText.length() - 1);
            } else {
                composeStep = 0;
            }
            return;
        }
        if (k < 32 || k > 126) return;
        if (composeNum) {
            c = keyDigit(c);
            if (c == 'u') c = 'U';
            if (!numericAllowed(c)) return;
        }
        if ((int)composeText.length() >= capacity(composeRic(), composeNum)) {
            statusMsg = "Limit 3 paczek - koniec miejsca";
            return;
        }
        composeText += c;
    }

    void keyEdit(uint8_t k) {
        char c = (char)k;
        if (k == 13 || k == 183) {
            applyEdit();
            return;
        }
        if (k == 27 || k == 180) {
            screen = editReturn;
            return;
        }
        if (k == 8) {
            if (editBuf.length()) editBuf.remove(editBuf.length() - 1);
            return;
        }
        if (editTarget == ED_FREQ && (c == 'p' || c == 'P')) {
            editBuf = "P";
            return;
        }
        char d = keyDigit(c);
        if (d == ',') d = '.';
        bool ok = (d >= '0' && d <= '9') || (editTarget == ED_FREQ && d == '.') || (editTarget == ED_CORR && d == '-' && editBuf.length() == 0);
        if (ok && editBuf.length() < 12) editBuf += d;
    }

    void keySettings(uint8_t k) {
        switch (k) {
            case 181:
                setSel = (setSel + SETTINGS_ITEMS - 1) % SETTINGS_ITEMS;
                statusMsg = "";
                break;
            case 182:
                setSel = (setSel + 1) % SETTINGS_ITEMS;
                statusMsg = "";
                break;
            case 13: case 183:
                activateSetting(setSel);
                break;
            case 27: case 180: case 8:
                screen = SCR_LIST;
                statusMsg = "";
                break;
            default:
                break;
        }
    }

    // ------------------------------------------------------------------ API

    bool isActive() {
        return active;
    }


    // WASD = kulka (11.11): W gora, S dol, A wstecz, D dalej; ENTER bez zmian. Tylko poza wpisywaniem tekstu.
    uint8_t wasdKey(uint8_t k) {
        switch (k) {
            case 'w': case 'W': return 181;
            case 's': case 'S': return 182;
            case 'a': case 'A': return 180;
            case 'd': case 'D': return 183;
            default: return k;
        }
    }

    void processKey(char key) {
        uint8_t k = (uint8_t)key;
        if (infoOn) {                       // INFO: dowolny klawisz zamyka
            infoOn  = false;
            uiDirty = true;
            return;
        }
        if (screen != SCR_COMPOSE && screen != SCR_EDIT) k = wasdKey(k);    // przy pisaniu litery zostaja literami
        if (screen != SCR_COMPOSE && screen != SCR_EDIT && (k == 'i' || k == 'I')) {
            infoOn = true;
            INFO_Screen::show(INFO_Screen::INFO_POCSAG);
            return;
        }
        if (screen != SCR_COMPOSE && screen != SCR_EDIT && (k == 'q' || k == 'Q')) k = 27;   // 14.11: Q = wstecz
        wakeScreen();
        lastKeyMs   = millis();
        menuTime    = millis();
        uiDirty     = true;
        if (screen != SCR_COMPOSE || k == 13 || k == 27) statusMsg = "";
        switch (screen) {
            case SCR_LIST:      keyList(k); break;
            case SCR_DETAIL:    keyDetail(k); break;
            case SCR_COMPOSE:   keyCompose(k); break;
            case SCR_EDIT:      keyEdit(k); break;
            case SCR_SETTINGS:  keySettings(k); break;
            case SCR_EXIT:
                if (k == 13 || k == 183) {
                    exit();
                    return;
                }
                if (k == 27 || k == 180 || k == 8 || k == 'n' || k == 'N') screen = SCR_LIST;
                break;
        }
    }

    void buttonSingle() {                   // Plus: klik kulki, Pro: przycisk z boku = w dol (ENTER tylko z klawiatury)
        if (screen == SCR_COMPOSE || screen == SCR_EDIT) return;
        processKey((char)182);
    }

    void joystick(char key) {               // z przerwania kulki: tylko do kolejki
        uint8_t k = (uint8_t)key;
        uint32_t t = millis();
        uint32_t gap = (k == 181 || k == 182) ? 130 : 250;    // jak blokada w joystick_utils     // toczenie daje serie impulsow
        if (k == joyLastKey && t - joyLastMs < gap) return;
        if (k != joyLastKey && t - joyLastMs < 60) return;     // drgniecie w bok przy toczeniu
        joyLastKey  = k;
        joyLastMs   = t;
        uint8_t next = (joyHead + 1) & 7;
        if (next == joyTail) return;
        joyQ[joyHead] = k;
        joyHead = next;
    }

    void buttonDouble() {
        if (screen == SCR_LIST) return;     // na liscie 2x nie wychodzi z POCSAG przez przypadek
        processKey((char)27);
    }

    void buttonLong() {
        processKey((char)13);
    }

    void enter() {
        if (active) return;
        infoOn      = false;
        active      = true;
        cfg.active  = true;
        saveSettings();
        screen      = SCR_LIST;
        sel         = 0;
        scrollTop   = 0;
        statusMsg   = "";
        curInv      = true;
        lastPolSwitch = millis();
        radioInit();
        menuDisplay = 0;
        PSCR::invalidate();
        uiDirty     = true;
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "POCSAG", "Tryb POCSAG wlaczony");
    }

    void exit() {
        if (!active) return;
        closeMsg();
        if (histDirty) saveHistory();
        active      = false;
        radioOk     = false;
        cfg.active  = false;
        saveSettings();
        alertHw(false);
        vibPulses   = 0;
        vibOn       = false;
        radio.standby();
        LoRa_Utils::setup();                    // radio z powrotem w LoRa APRS
        operationDone = true;
        transmitFlag  = true;                   // nastepne receivePacket() uruchomi odbior LoRa
        menuDisplay   = 0;
        menuTime      = millis();
        PSCR::invalidate();
        refreshDisplayTime = 0;                 // ekran trackera od razu (bez komunikatu z 1 s czekania)
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "POCSAG", "Powrot do LoRa APRS");
    }

    void afcEvaluate() {                    // po nadaniu: przechyl poprawek -> krok korekty czestotliwosci
        uint16_t n = afcN01 + afcN10;
        float errAvg = afcWords ? (float)afcErrBits / afcWords : 0.0f;
        if (afcLastStep != 0 && afcLastErr >= 0.0f && afcWords >= 8 && errAvg > afcLastErr * 1.3f + 0.05f) {
            afcSign = -afcSign;                 // poprzedni krok pogorszyl: zly kierunek, cofnij
            cfg.freqCorrHz -= afcLastStep;
            afcLastStep = 0;
            settingsDirty = true;
            afcRetune = true;
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "POCSAG", "AFC: gorzej (%.2f > %.2f), cofam, korekta %d Hz",
                       errAvg, afcLastErr, (int)cfg.freqCorrHz);
        } else if (n >= 12 && (afcN01 >= 2 * afcN10 || afcN10 >= 2 * afcN01)) {
            int dir = (afcN01 > afcN10) ? 1 : -1;       // za duzo 1: sygnal wyzej niz strojenie (uklad: 1 = wyzsza)
            if (afcInv) dir = -dir;
            int16_t step = (int16_t)(dir * afcSign * AFC_STEP);
            int32_t next = cfg.freqCorrHz + step;
            if (next >= -AFC_LIMIT && next <= AFC_LIMIT) {
                cfg.freqCorrHz = next;
                afcLastStep = step;
                settingsDirty = true;
                afcRetune = true;
                logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "POCSAG", "AFC: 0->1 %u, 1->0 %u, bledow/slowo %.2f -> korekta %d Hz",
                           (unsigned)afcN01, (unsigned)afcN10, errAvg, (int)cfg.freqCorrHz);
            }
        } else {
            afcLastStep = 0;
        }
        if (afcWords >= 8) afcLastErr = errAvg;
        afcN01 = afcN10 = afcWords = afcErrBits = 0;
    }

    void loop() {
        if (!active) return;
        serviceRadio();
        processQueue();
        uint32_t nowMs = millis();
        if (statusMsg.length() && statusMsg == statusShown && nowMs - statusMs > 3000) {
            statusMsg  = "";                    // po 3 s legenda; potwierdzenie kasowania tez wygasa
            clearAskMs = 0;
            uiDirty    = true;
        }
        uint32_t bm = batchMs();

        if (inTx && nowMs - lastBatchProcMs > (bm * 16) / 10) {    // koniec nadania
            closeMsg();
            inTx = false;
            afcEvaluate();
        }
        if (afcRetune && !rxBusy() && !txActive) {
            afcRetune = false;
            radioInit();
        }
        if (lastBatchMs && nowMs - lastBatchMs > 4 * bm) lastBatchMs = 0;
        if (contMode && !syncSeenMs && (int32_t)(nowMs - contUntilMs) > 0 && !txActive) startRx();   // nadanie skonczone
        radioWatch(nowMs);

        if (cfg.polarity == 0 && cfg.learnedInv < 0 && !rxBusy() && radioOk) {   // AUTO: szukaj obu wariantow
            if (nowMs - lastPolSwitch > (bm * 5) / 2 + 100) {
                curInv = !curInv;
                startRx();
                lastPolSwitch = nowMs;
            }
        }

        vibrationTick();

        while (joyTail != joyHead) {                // kulka (T-Deck Plus)
            uint8_t k = joyQ[joyTail];
            joyTail = (joyTail + 1) & 7;
            processKey((char)k);
            if (!active) return;                    // wyjscie do APRS z ekranu potwierdzenia
        }

        bool quiet = !rxBusy() && (lastBatchMs == 0 || nowMs - lastBatchMs > 500);
        if (quiet && histDirty) saveHistory();
        if (quiet && settingsDirty) saveSettings();

#ifdef HAS_TCA8418_KEYBOARD
        uint8_t mods = TDECKPRO_Keyboard::modifiers() & TDECKPRO_Keyboard::MOD_CAPS;
        if (mods != lastMods) {
            lastMods = mods;
            if (screen == SCR_COMPOSE) uiDirty = true;
        }
#endif

        if (!uiDirty && screen == SCR_LIST && nowMs - lastKeyMs > 5000 && timeStatus() != timeNotSet) {
            time_t t = toLocal(now());
            if (minute(t) != lastDrawMinute) uiDirty = true;           // zegar na gornym pasku
        }

        screenSaverTick();

        if (uiDirty && ((FAST_SCREEN && !radioCritical()) || !rxBusy()) && nowMs - lastKeyMs > (FAST_SCREEN ? 20u : 60u)) {
            uiDirty = false;
            draw();
            serviceRadio();
        }
    }

    void setup() {
        alertInit();
        lastActivityMs = millis();
        loadSettings();
        loadHistory();
        PSCR::setBusyService(busyService);
        if (cfg.active) {                   // po wlaczeniu zawsze zwykly tracker CA2RXU (POCSAG z menu / klawisz P)
            cfg.active = false;
            saveSettings();
        }
    }

}

#endif
