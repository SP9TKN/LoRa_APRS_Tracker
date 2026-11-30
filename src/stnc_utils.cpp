/* MODEM STNC: T-Deck <-> modem NPRv2 protokolem STNC - SP9TKN 2026. Opis: stnc_utils.h
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 *
 * Zgodnosc z modemem NPRv2 w trybie STNC (format ramek w eterze, sesja, profile radiowe, FEC):
 *  - sesja: OTWARCIE (typ 0x00, flaga KIERUNEK, numer sesji nieparzysty z zegara, tresc "od\0do\0\0profil opcje"),
 *    PRZYJETE (0x10, bez tresci), DANE (0x20, numery od 0, flaga OSTATNIA = prosba o kwit - stawiamy na kazdej),
 *    KWIT (0x30, numer ostatniej dobrej, tresc 3 B: RSSI 0-255, % zlych, % napraw FEC), POWTORZ (0x40, odpowiedz
 *    KWIT), ZAMKNIECIE (0x60), PROFIL (0x70, 1 B, nadawany 2x), TOZSAMOSC (0x50) i WIADOMOSC (0x80) bez sesji:
 *    "znak\0tekst". Ramki od wywolujacego maja flage 0x08, od wywolywanego nie maja.
 *  - powtorka bajt w bajt po 1 s ciszy, zgon po 20 s; strona nadajaca po 2 nieudanych probach i strona sluchajaca
 *    po 3 s ciszy wracaja na dno drabinki (kanal wywolawczy); sesja bezczynna 10 s -> dno, zaczepka co 30 s, 90 s
 *    ciszy = koniec.
 *  - FEC NPR-70 (3 bloki + XOR + sumy blokow): odbior samoopisujacy (najpierw proba dekodu), nadawanie bez FEC.
 *
 * Strumien sesji (warstwa T-Decka, modem przenosi go przezroczyscie): tekst = linie zakonczone '\n'; plik =
 * 0x01 'F' nazwa '\t' rozmiar '\t' crc32(hex) '\n' + surowe bajty.
 */

#include "stnc_utils.h"

#ifdef HAS_STNC

#include <RadioLib.h>
#include <logger.h>
#include <Preferences.h>
#include <ESPAsyncWebServer.h>
#include <esp_heap_caps.h>
#include <esp_system.h>
#include <mutex>
#include <deque>
#include <vector>
#include <memory>
#include <algorithm>
#include "configuration.h"
#include "lora_utils.h"
#include "tft_canvas_utils.h"

#ifndef RADIO_TCXO_VOLTAGE
    #define RADIO_TCXO_VOLTAGE  1.8
#endif

extern SX1262           radio;
extern logging::Logger  logger;
extern bool             operationDone;
extern bool             transmitFlag;
extern Beacon*          currentBeacon;
extern int              menuDisplay;
void displayWake();

namespace STNC_Utils {

    namespace {

        // pliki i kolejki w PSRAM (wewnetrzny RAM ~95 KB - plik kilkadziesiat KB by go zjadl)
        template <class T> struct PsAlloc {
            typedef T value_type;
            PsAlloc() = default;
            template <class U> PsAlloc(const PsAlloc<U>&) {}
            T* allocate(size_t n) { return (T*)heap_caps_malloc(n * sizeof(T), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT); }
            void deallocate(T* p, size_t) { heap_caps_free(p); }
        };
        template <class T, class U> bool operator==(const PsAlloc<T>&, const PsAlloc<U>&) { return true; }
        template <class T, class U> bool operator!=(const PsAlloc<T>&, const PsAlloc<U>&) { return false; }
        typedef std::vector<uint8_t, PsAlloc<uint8_t>> PsVec;

        // ------------------------------------------------------------------ profile (tylko 2GFSK / GMSK)

        struct Prof {
            uint8_t     idx;
            const char* name;
            uint32_t    bps;
            float       devKhz;
            float       bwKhz;          // filtr SX1262 z zapasem na odchylke kwarcow (modem: +-10 ppm)
        };

        const Prof PROFS[] = {
            {25, "2GFSK 6,25k 3,1kb/s",  3125,   1.5625f, 19.5f},
            { 0, "2GFSK 12,5k 6,25kb/s", 6250,   3.125f,  23.4f},
            { 2, "2GFSK 25k 12,5kb/s",   12500,  6.25f,   39.0f},
            {22, "GMSK 25k 16kb/s",      16000,  4.0f,    39.0f},
            { 4, "2GFSK 50k 25kb/s",     25000,  12.5f,   78.2f},
            {23, "GMSK 50k 32kb/s",      32000,  8.0f,    78.2f},
            { 6, "2GFSK 100k 50kb/s",    50000,  25.0f,   117.3f},
            {24, "GMSK 100k 64kb/s",     64000,  16.0f,   117.3f},
            {10, "2GFSK 200k 100kb/s",   100000, 50.0f,   234.3f},
            {26, "GMSK 200k 128kb/s",    128000, 32.0f,   234.3f},
        };
        const int     NPROF = sizeof(PROFS) / sizeof(PROFS[0]);
        const uint8_t DNO = 25;                         // kanal wywolawczy NPRv2 (wspolny dla wszystkich grup)

        const Prof* prof(uint8_t idx) {
            for (int i = 0; i < NPROF; i++)
                if (PROFS[i].idx == idx) return &PROFS[i];
            return nullptr;
        }

        // ------------------------------------------------------------------ stale protokolu

        const uint8_t T_OTW = 0x00, T_PRZ = 0x10, T_DANE = 0x20, T_KWIT = 0x30, T_POWT = 0x40, T_TOZ = 0x50,
                      T_ZAMK = 0x60, T_PROF = 0x70, T_WIAD = 0x80;
        const uint8_t F_OSTATNIA = 0x01, F_PYTANIE = 0x04, F_KIER = 0x08, F_DOKLEJKA = 0x01;
        const uint32_t CISZA_MS = 1000, AGONIA_MS = 20000, BEZCZYNNA_NA_DNO_MS = 10000, ZACZEPKA_MS = 30000,
                       ZERWANE_MS = 90000, DOKLEJKA_OKNO_MS = 250, PO_ZMIANIE_MS = 150, OTW_CO_MS = 1500;
        const int      OTW_PROB = 5;
        const uint16_t POLE_MAX = 255;                  // pakiet SX1262
        const uint16_t RAMKA_MAX = POLE_MAX - 2;        // ramka STNC (z naglowkiem i CRC)
        const uint16_t TRESC_MAX = RAMKA_MAX - 8;       // tresc DANE
        const uint16_t REG_PLD_LEN = 0x06BB, REG_RX_PTR = 0x0803;

        // ------------------------------------------------------------------ nastawy

        struct Cfg {
            uint32_t freq   = 434150000UL;              // fabryczna czestotliwosc NPRv2
            int32_t  corr   = 0;                        // poprawka Hz (kwarc modemu +-4 kHz)
            uint8_t  prof   = DNO;                      // profil sesji (reczny); dno = kanal wywolawczy
            int8_t   dbm    = 10;
            uint8_t  txdMs  = 50;                       // preambula w ms (NPRv2: TXDELAY 5 = 50 ms)
            char     call[12] = "";                     // pusty = znak trackera
        } cfg;

        void cfgLoad() {
            Preferences p;
            if (!p.begin("stnc", true)) return;
            cfg.freq  = p.getULong("freq", cfg.freq);
            cfg.corr  = p.getLong("corr", cfg.corr);
            cfg.prof  = p.getUChar("prof", cfg.prof);
            cfg.dbm   = p.getChar("dbm", cfg.dbm);
            cfg.txdMs = p.getUChar("txd", cfg.txdMs);
            String c  = p.getString("call", "");
            p.end();
            strncpy(cfg.call, c.c_str(), sizeof(cfg.call) - 1);
            if (!prof(cfg.prof)) cfg.prof = DNO;
            if (cfg.dbm < -9) cfg.dbm = -9;
            if (cfg.dbm > 15) cfg.dbm = 15;             // zgoda uzytkownika do 15 dBm
            if (cfg.txdMs < 10) cfg.txdMs = 10;
        }

        void cfgSave() {
            Preferences p;
            if (!p.begin("stnc", false)) return;
            p.putULong("freq", cfg.freq);
            p.putLong("corr", cfg.corr);
            p.putUChar("prof", cfg.prof);
            p.putChar("dbm", cfg.dbm);
            p.putUChar("txd", cfg.txdMs);
            p.putString("call", cfg.call);
            p.end();
        }

        String myCall() {
            String c = cfg.call[0] ? String(cfg.call) : (currentBeacon ? currentBeacon->callsign : String("NOCALL"));
            c.trim();
            c.toUpperCase();
            if (c.length() > 9) c = c.substring(0, 9);
            return c;
        }

        // ------------------------------------------------------------------ PN9, CRC, FEC

        uint8_t PN9[256];

        void pn9Init() {                                // TI DN509 / Si446x domyslnie: FF E1 1D 9A ED 85 ...
            uint16_t st = 0x1FF;
            for (int i = 0; i < 256; i++) {
                PN9[i] = (uint8_t)(st & 0xFF);
                for (int k = 0; k < 8; k++) {
                    const uint16_t fb = ((st >> 5) ^ st) & 1;
                    st = (uint16_t)((st >> 1) | (fb << 8));
                }
            }
        }

        uint16_t crc16(const uint8_t* d, size_t n) {
            uint16_t c = 0xFFFF;
            for (size_t i = 0; i < n; i++) {
                c ^= (uint16_t)d[i] << 8;
                for (int k = 0; k < 8; k++) c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x1021) : (uint16_t)(c << 1);
            }
            return c;
        }

        uint32_t crc32(const uint8_t* d, size_t n) {
            uint32_t c = 0xFFFFFFFFUL;
            for (size_t i = 0; i < n; i++) {
                c ^= d[i];
                for (int k = 0; k < 8; k++) c = (c & 1) ? (c >> 1) ^ 0xEDB88320UL : (c >> 1);
            }
            return ~c;
        }

        // FEC NPR-70 (npr_fec.c NPRv2, F4HDK): dekod - 0 = nie, inaczej dlugosc danych (z dopelnieniem)
        int fecDecode(const uint8_t* in, int n, uint8_t* out, int& repaired) {
            repaired = 0;
            if (n < 8 || (n % 4)) return 0;
            const int b1 = n / 4, b = b1 - 1;
            uint8_t c[4] = {0, 0, 0, 0};
            for (int i = 0; i < b1; i++)
                for (int k = 0; k < 4; k++) c[k] ^= in[k * b1 + i];
            int bad = 0, which = -1;
            for (int k = 0; k < 4; k++)
                if (c[k]) {
                    bad++;
                    which = k;
                }
            if (bad > 1) return 0;
            repaired = bad;
            for (int k = 0; k < 3; k++)
                for (int i = 0; i < b; i++) {
                    if (which != k) out[k * b + i] = in[k * b1 + i];
                    else {
                        uint8_t x = in[3 * b1 + i];
                        for (int j = 0; j < 3; j++)
                            if (j != k) x ^= in[j * b1 + i];
                        out[k * b + i] = x;
                    }
                }
            return 3 * b;
        }

        // ------------------------------------------------------------------ dziennik (strona + ekran)

        struct LogLine { uint32_t id; uint32_t ms; char kind; String text; };     // kind: R odebr., T nadane, I info
        std::mutex              logLock;
        std::deque<LogLine>     logs;
        uint32_t                logId = 0;
        volatile bool           uiDirty = true;

        void addLog(char kind, const String& t) {
            {
                std::lock_guard<std::mutex> g(logLock);
                logs.push_back({++logId, millis(), kind, t});
                while (logs.size() > 120) logs.pop_front();
            }
            uiDirty = true;
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "STNC", "%c %s", kind, t.c_str());
            #ifdef DEV_DIAG
                Serial.printf("#STNCLOG %c %s\n", kind, t.c_str());
            #endif
        }

        // ------------------------------------------------------------------ pliki odebrane (PSRAM)

        struct RxFile { uint32_t id; String name; std::shared_ptr<PsVec> data; bool ok; };
        std::mutex              fileLock;
        std::deque<RxFile>      rxFiles;
        uint32_t                fileId = 0;

        // ------------------------------------------------------------------ strumien wychodzacy (PSRAM, pierscien)

        uint8_t*    txq = nullptr;
        const size_t TXQ_CAP = 1600 * 1024;
        size_t      txqHead = 0, txqLen = 0;
        String      txFileName;                         // biezacy plik w kolejce (stan dla strony)
        uint32_t    txFileLeft = 0, txFileSize = 0;

        bool txqPush(const uint8_t* p, size_t n) {
            if (!txq || txqLen + n > TXQ_CAP) return false;
            for (size_t i = 0; i < n; i++) txq[(txqHead + txqLen + i) % TXQ_CAP] = p[i];
            txqLen += n;
            return true;
        }

        size_t txqPeek(uint8_t* out, size_t n) {
            if (n > txqLen) n = txqLen;
            for (size_t i = 0; i < n; i++) out[i] = txq[(txqHead + i) % TXQ_CAP];
            return n;
        }

        void txqDrop(size_t n) {
            if (n > txqLen) n = txqLen;
            txqHead = (txqHead + n) % TXQ_CAP;
            txqLen -= n;
            if (txFileLeft) txFileLeft = n >= txFileLeft ? 0 : txFileLeft - n;
        }

        // ------------------------------------------------------------------ stan radia i sesji

        bool        active = false;
        uint8_t     curProf = DNO;
        bool        radioOk = false;
        uint32_t    holdUntil = 0;                      // nie nadawac do (doklejka, zmiana profilu)

        enum SState : uint8_t { S_DISC, S_CALL, S_CONN };
        struct Sess {
            SState   st = S_DISC;
            char     peer[12] = "";
            uint8_t  id = 0;
            bool     caller = false;
            uint8_t  hops = 0;
            uint8_t  prof = DNO;                        // profil sesji
            bool     fec = false;
            uint8_t  vs = 0, vr = 0;
            bool     waitAck = false;
            uint32_t sentAt = 0, firstTry = 0;
            uint8_t  tries = 0;
            uint8_t  last[POLE_MAX];
            uint16_t lastLen = 0;
            uint16_t lastPayload = 0;
            uint32_t lastRx = 0, lastAct = 0, probeAt = 0;
            int      otwTries = 0;
            uint8_t  repRssi = 0, repBad = 0;
            uint32_t rxOk = 0, rxBad = 0, rxRep = 0, txFrames = 0, retx = 0, bytesTx = 0, bytesRx = 0;
        } ss;

        // statystyki toru
        uint32_t stSync = 0, stDone = 0, stCrcOk = 0, stCrcBad = 0, stLong = 0, stFec = 0, stTx = 0, stTrim = 0, stFalse = 0;
        uint32_t lastRxDurMs = 0, lastRxBytes = 0, lastRxPayLen = 0;      // test przyciecia dlugosci (0x06BB)
        uint32_t tAckMs = 0, gapAckSum = 0, gapAckN = 0;                  // kwit -> nastepna ramka (nadawca)
        uint32_t tDaneMs = 0, gapKwSum = 0, gapKwN = 0;                   // ramka -> nasz kwit (odbiorca)
        uint32_t txMsSum = 0, txAirSum = 0, txN = 0;                      // czas nadania vs teoria
        int      lastRssi = 0;
        String   lastErr;

        // ------------------------------------------------------------------ radio

        float freqMHz() { return (float)((double)(cfg.freq + cfg.corr) / 1e6); }

        uint16_t preBits(const Prof* p) {
            uint32_t b = (uint32_t)cfg.txdMs * p->bps / 1000UL;
            if (b < 32) b = 32;
            if (b > 60000) b = 60000;
            return (uint16_t)b;
        }

        uint32_t airMs(uint16_t fieldBytes, const Prof* p) {
            return (uint32_t)(((uint64_t)(preBits(p) + 16 + 8UL * fieldBytes) * 1000ULL) / p->bps) + 2;
        }

        void rxArm();

        bool phy(uint8_t idx) {
            const Prof* p = prof(idx);
            if (!p) return false;
            radio.standbyXOSC = false;
            int16_t s = radio.beginFSK(freqMHz(), p->bps / 1000.0f, p->devKhz, p->bwKhz, cfg.dbm, preBits(p),
                                       RADIO_TCXO_VOLTAGE);
            if (s != RADIOLIB_ERR_NONE) {
                lastErr = "beginFSK " + String(s);
                radioOk = false;
                return false;
            }
            radio.setDio2AsRfSwitch(true);
            radio.setRxBoostedGainMode(true);
            uint8_t sw[2] = {0x2D, 0xD4};
            radio.setSyncWord(sw, 2);                   // detektor preambuly 16 bitow (RadioLib: min(slowo, preambula))
            radio.setCRC(0);
            radio.setWhitening(false);                  // wybielanie programowe (PN9 jak Si446x)
            radio.setDataShaping(RADIOLIB_SHAPING_0_5);
            radio.fixedPacketLengthMode(POLE_MAX);
            curProf = idx;
            radioOk = true;
            rxArm();
            return true;
        }

        // odbior
        bool     rxIn = false;                          // trwa ramka (po slowie synchronizacji)
        uint32_t rxSyncMs = 0;
        uint8_t  rxStartPtr = 0;
        uint16_t rxExpect = 0;                          // 0 = jeszcze nie znamy dlugosci
        uint8_t  rbuf[POLE_MAX];

        void pldLen(uint8_t v) { radio.writeRegister(REG_PLD_LEN, &v, 1); }

        void rxArm() {
            if (!radioOk) return;
            const Prof* p = prof(curProf);
            radio.standby();
            radio.setPacketParamsFSK(preBits(p), RADIOLIB_SX126X_GFSK_PREAMBLE_DETECT_16, RADIOLIB_SX126X_GFSK_CRC_OFF, 16,
                                     RADIOLIB_SX126X_GFSK_ADDRESS_FILT_OFF, RADIOLIB_SX126X_GFSK_WHITENING_OFF,
                                     RADIOLIB_SX126X_GFSK_PACKET_FIXED, POLE_MAX);
            const uint16_t irq = RADIOLIB_SX126X_IRQ_RX_DONE | RADIOLIB_SX126X_IRQ_SYNC_WORD_VALID |
                                 RADIOLIB_SX126X_IRQ_PREAMBLE_DETECTED | RADIOLIB_SX126X_IRQ_TIMEOUT;
            radio.setDioIrqParams(irq, RADIOLIB_SX126X_IRQ_RX_DONE | RADIOLIB_SX126X_IRQ_SYNC_WORD_VALID);
            radio.setBufferBaseAddress(0, 0);
            radio.clearIrqStatus();
            pldLen(POLE_MAX);
            radio.setRx(RADIOLIB_SX126X_RX_TIMEOUT_INF);
            rxIn = false;
            rxExpect = 0;
        }

        void frameIn(const uint8_t* f, uint16_t n, int rssiDbm, bool viaFec, int rep);

        void rxPoll() {
            if (!radioOk) return;
            const uint32_t now = millis();
            if (rxIn && !rxExpect) {                    // dlugosc z dwoch pierwszych bajtow -> przyciecie odbioru
                uint8_t p = 0;
                radio.readRegister(REG_RX_PTR, &p, 1);
                if ((uint8_t)(p - rxStartPtr) >= 2) {
                    uint8_t h[2];
                    radio.readBuffer(h, 2, rxStartPtr);
                    const uint16_t L = (uint16_t)(((h[0] ^ PN9[0]) << 8) | (h[1] ^ PN9[1]));
                    if (L >= 8 && L + 2 <= POLE_MAX) {
                        rxExpect = L + 2;
                        pldLen((uint8_t)rxExpect);
                        stTrim++;
                    } else {
                        // dluga ramka modemu (dlugosc auto > 253 B - SX1262 jej nie zmiesci) albo falszywa synchronizacja
                        // na szumie: przerwac od razu, inaczej 255 B smieci zaslania kwit drugiej strony
                        if (L > RAMKA_MAX && L < 2100) {
                            stLong++;
                            if (stLong == 1 || stLong % 20 == 0)
                                addLog('I', String("ramka ") + L + " B - za dluga dla SX1262 (w modemie: set stnc-dlugosc 2)");
                        } else stFalse++;
                        rxArm();
                        return;
                    }
                }
            }
            if (rxIn && now - rxSyncMs > 3000) rxArm();  // urwana ramka
            if (digitalRead(RADIO_DIO1_PIN) != HIGH) return;
            const uint32_t irq = radio.getIrqFlags();
            if (irq & RADIOLIB_SX126X_IRQ_RX_DONE) {
                stDone++;
                uint8_t off = 0;
                size_t n = radio.getPacketLength(true, &off);
                lastRxDurMs = now - rxSyncMs;
                lastRxPayLen = n;
                lastRxBytes = rxExpect;
                if (rxExpect && rxExpect <= n) n = rxExpect;
                if (n > POLE_MAX) n = POLE_MAX;
                radio.readBuffer(rbuf, (uint8_t)n, off);
                const float rs = radio.getRSSI(true);
                radio.clearIrqStatus();
                pldLen(POLE_MAX);
                rxIn = false;
                rxExpect = 0;
                for (size_t i = 0; i < n; i++) rbuf[i] ^= PN9[i];
                lastRssi = (int)rs;
                const uint16_t L = (uint16_t)((rbuf[0] << 8) | rbuf[1]);
                if (L < 8 || L + 2 > n) {
                    stCrcBad++;
                    return;
                }
                // FEC samoopisujacy: najpierw dekod, potem jawnie
                static uint8_t dec[POLE_MAX];
                int rep = 0;
                const int dn = fecDecode(rbuf + 2, L, dec, rep);
                if (dn >= 8) {
                    const uint16_t inner = (uint16_t)(8 + ((dec[4] << 8) | dec[5]));
                    if (inner <= dn && crc16(dec, inner - 2) == (uint16_t)((dec[inner - 2] << 8) | dec[inner - 1])) {
                        stFec++;
                        frameIn(dec, inner, (int)rs, true, rep);
                        return;
                    }
                }
                frameIn(rbuf + 2, L, (int)rs, false, 0);
                return;
            }
            if (irq & RADIOLIB_SX126X_IRQ_SYNC_WORD_VALID) {
                radio.clearIrqStatus(RADIOLIB_SX126X_IRQ_SYNC_WORD_VALID | RADIOLIB_SX126X_IRQ_PREAMBLE_DETECTED);
                uint8_t p = 0;
                radio.readRegister(REG_RX_PTR, &p, 1);
                rxStartPtr = p;
                rxIn = true;
                rxSyncMs = now;
                rxExpect = 0;
                stSync++;
                return;
            }
            radio.clearIrqStatus();
        }

        bool txField(const uint8_t* frame, uint16_t n) {
            if (!radioOk || n + 2 > POLE_MAX) return false;
            // nasluch przed nadaniem: nie wchodzimy w cudza ramke
            const uint32_t t0 = millis();
            while (rxIn && millis() - t0 < 2500) {
                rxPoll();
                delay(1);
            }
            while ((int32_t)(holdUntil - millis()) > 0 && millis() - t0 < 2500) {
                rxPoll();
                delay(1);
            }
            static uint8_t f[POLE_MAX];
            f[0] = (uint8_t)(n >> 8);
            f[1] = (uint8_t)(n & 0xFF);
            memcpy(f + 2, frame, n);
            for (uint16_t i = 0; i < n + 2; i++) f[i] ^= PN9[i];
            radio.standby();
            const uint32_t tx0 = millis();
            const int16_t s = radio.transmit(f, n + 2);
            txMsSum += millis() - tx0;
            txAirSum += airMs(n + 2, prof(curProf));
            txN++;
            stTx++;
            rxArm();
            if (s != RADIOLIB_ERR_NONE) {
                lastErr = "tx " + String(s);
                return false;
            }
            return true;
        }

        uint16_t build(uint8_t* b, uint8_t typ, uint8_t flags, uint8_t sesja, uint8_t hopsDone, uint8_t hopsMax,
                       uint8_t num, const uint8_t* t, uint16_t tl) {
            b[0] = (uint8_t)((typ & 0xF0) | (flags & 0x0F));
            b[1] = sesja;
            b[2] = (uint8_t)(((hopsDone & 0x0F) << 4) | (hopsMax & 0x0F));
            b[3] = num;
            b[4] = (uint8_t)(tl >> 8);
            b[5] = (uint8_t)(tl & 0xFF);
            if (tl) memcpy(b + 6, t, tl);
            const uint16_t c = crc16(b, 6 + tl);
            b[6 + tl] = (uint8_t)(c >> 8);
            b[7 + tl] = (uint8_t)(c & 0xFF);
            return (uint16_t)(8 + tl);
        }

        uint8_t dirFlag() { return ss.caller ? F_KIER : 0; }

        void switchProf(uint8_t idx, const char* why) {
            if (idx == curProf) return;
            if (!prof(idx)) return;
            phy(idx);
            holdUntil = millis() + PO_ZMIANIE_MS;
            addLog('I', String("profil ") + idx + " (" + prof(idx)->name + ") - " + why);
        }

        // ------------------------------------------------------------------ sesja

        uint8_t rssi255(int dbm) {
            int v = (dbm + 134) * 2;
            if (v < 0) v = 0;
            if (v > 255) v = 255;
            return (uint8_t)v;
        }

        void sendKwit(uint8_t num) {
            if (tDaneMs) {
                gapKwSum += millis() - tDaneMs;
                gapKwN++;
                tDaneMs = 0;
            }
            uint8_t rep[3];
            const uint32_t all = ss.rxOk + ss.rxBad;
            rep[0] = rssi255(lastRssi);
            rep[1] = (uint8_t)(all ? 100 * ss.rxBad / all : 0);
            rep[2] = (uint8_t)(all ? 100 * ss.rxRep / all : 0);
            uint8_t b[16];
            const uint16_t n = build(b, T_KWIT, dirFlag(), ss.id, 0, ss.hops, num, rep, 3);
            txField(b, n);
        }

        void sessEnd(const String& why) {
            if (ss.st != S_DISC) addLog('I', "koniec sesji z " + String(ss.peer) + ": " + why);
            ss.st = S_DISC;
            ss.waitAck = false;
            switchProf(DNO, "kanal wywolawczy");
            uiDirty = true;
        }

        void sendSimple(uint8_t typ, uint8_t flags) {
            uint8_t b[16];
            const uint16_t n = build(b, typ, flags | dirFlag(), ss.id, 0, ss.hops, 0, nullptr, 0);
            txField(b, n);
        }

        bool sendBroadcast(uint8_t typ, const String& text) {   // TOZSAMOSC / WIADOMOSC: "znak\0tekst"
            const String c = myCall();
            uint8_t t[RAMKA_MAX];
            uint16_t tl = 0;
            memcpy(t, c.c_str(), c.length());
            tl = c.length();
            t[tl++] = 0;
            uint16_t m = text.length();
            if (tl + m > TRESC_MAX) m = TRESC_MAX - tl;
            memcpy(t + tl, text.c_str(), m);
            tl += m;
            uint8_t b[POLE_MAX];
            const uint16_t n = build(b, typ, 0, 0, 0, 0, 0, t, tl);
            const bool ok = txField(b, n);
            addLog('T', String(typ == T_WIAD ? "[wszyscy] " : "[ID] ") + c + (m ? ": " + text.substring(0, m) : String("")) +
                       (ok ? "" : " (blad nadania)"));
            return ok;
        }

        bool sessCall(const String& peerIn) {
            String peer = peerIn;
            peer.trim();
            peer.toUpperCase();
            if (!peer.length() || peer.length() > 9) return false;
            if (ss.st != S_DISC) sessEnd("nowe wywolanie");
            ss = Sess();
            strncpy(ss.peer, peer.c_str(), sizeof(ss.peer) - 1);
            ss.id = (uint8_t)((millis() & 0xFE) | 1);
            ss.caller = true;
            ss.prof = cfg.prof;
            ss.st = S_CALL;
            ss.otwTries = 0;
            ss.sentAt = 0;
            switchProf(DNO, "wywolanie na kanale wywolawczym");
            addLog('I', "wywolanie " + peer + ", profil sesji " + String(ss.prof));
            uiDirty = true;
            return true;
        }

        void sendOtw() {
            const String c = myCall();
            uint8_t t[64];
            uint16_t tl = 0;
            memcpy(t + tl, c.c_str(), c.length());
            tl += c.length();
            t[tl++] = 0;
            memcpy(t + tl, ss.peer, strlen(ss.peer));
            tl += strlen(ss.peer);
            t[tl++] = 0;
            t[tl++] = 0;                                // pusta lista przemiennikow
            t[tl++] = ss.prof;
            t[tl++] = 0;                                // opcje: bez FEC
            uint8_t b[96];
            const uint16_t n = build(b, T_OTW, F_KIER, ss.id, 0, 0, 0, t, tl);
            txField(b, n);
            ss.otwTries++;
            ss.sentAt = millis();
        }

        void sendData() {
            uint8_t pay[TRESC_MAX];
            const size_t k = txqPeek(pay, TRESC_MAX);
            if (!k) return;
            if (tAckMs) {
                gapAckSum += millis() - tAckMs;
                gapAckN++;
                tAckMs = 0;
            }
            const uint16_t n = build(ss.last, T_DANE, F_OSTATNIA | dirFlag(), ss.id, 0, ss.hops, ss.vs, pay, (uint16_t)k);
            ss.lastLen = n;
            ss.lastPayload = (uint16_t)k;
            txField(ss.last, n);
            ss.waitAck = true;
            ss.sentAt = millis();
            ss.firstTry = ss.sentAt;
            ss.tries = 1;
            ss.txFrames++;
            ss.lastAct = ss.sentAt;
        }

        // ------------------------------------------------------------------ strumien przychodzacy (tekst / pliki)

        enum InMode : uint8_t { IN_TEXT, IN_HDR, IN_BIN };
        InMode   inMode = IN_TEXT;
        String   inLine, inHdr;
        String   inName;
        uint32_t inSize = 0, inCrc = 0;
        std::shared_ptr<PsVec> inData;

        void streamIn(const uint8_t* p, uint16_t n) {
            for (uint16_t i = 0; i < n; i++) {
                const uint8_t c = p[i];
                if (inMode == IN_BIN) {
                    inData->push_back(c);
                    if (inData->size() >= inSize) {
                        const bool ok = crc32(inData->data(), inData->size()) == inCrc;
                        {
                            std::lock_guard<std::mutex> g(fileLock);
                            rxFiles.push_back({++fileId, inName, inData, ok});
                            size_t tot = 0;
                            for (auto& f : rxFiles) tot += f.data->size();
                            while (rxFiles.size() > 12 || tot > 3UL * 1024 * 1024) {
                                tot -= rxFiles.front().data->size();
                                rxFiles.pop_front();
                            }
                        }
                        addLog('R', String("plik od ") + ss.peer + ": " + inName + " (" + inSize + " B)" +
                                        (ok ? " - CRC zgodne" : " - BLAD CRC"));
                        inData.reset();
                        inMode = IN_TEXT;
                    }
                    continue;
                }
                if (inMode == IN_HDR) {
                    if (c == '\n') {
                        // "Fnazwa\trozmiar\tcrc"
                        const int t1 = inHdr.indexOf('\t'), t2 = inHdr.indexOf('\t', t1 + 1);
                        if (inHdr.length() > 1 && inHdr[0] == 'F' && t1 > 1 && t2 > t1) {
                            inName = inHdr.substring(1, t1);
                            inSize = (uint32_t)inHdr.substring(t1 + 1, t2).toInt();
                            inCrc  = (uint32_t)strtoul(inHdr.substring(t2 + 1).c_str(), nullptr, 16);
                            if (inSize > 0 && inSize <= 1500UL * 1024) {
                                inData = std::make_shared<PsVec>();
                                inData->reserve(inSize);
                                inMode = IN_BIN;
                                addLog('I', String("odbieram plik ") + inName + " (" + inSize + " B)");
                                continue;
                            }
                        }
                        inMode = IN_TEXT;
                        continue;
                    }
                    if (inHdr.length() < 200) inHdr += (char)c;
                    continue;
                }
                if (c == 0x01 && inLine.length() == 0) {
                    inMode = IN_HDR;
                    inHdr = "";
                    continue;
                }
                if (c == '\n' || inLine.length() >= 300) {
                    if (inLine.length()) addLog('R', String(ss.peer) + ": " + inLine);
                    inLine = "";
                    continue;
                }
                if (c != '\r') inLine += (char)c;
            }
        }

        // ------------------------------------------------------------------ odebrana ramka

        void frameIn(const uint8_t* f, uint16_t n, int rssiDbm, bool viaFec, int rep) {
            if (n < 8) return;
            const uint16_t tl = (uint16_t)((f[4] << 8) | f[5]);
            if ((uint32_t)tl + 8 != n || crc16(f, 6 + tl) != (uint16_t)((f[6 + tl] << 8) | f[7 + tl])) {
                stCrcBad++;
                if (ss.st == S_CONN) ss.rxBad++;
                return;
            }
            stCrcOk++;
            const uint8_t typ = f[0] & 0xF0, flg = f[0] & 0x0F, sid = f[1], num = f[3];
            const uint8_t hopsMax = f[2] & 0x0F;
            const uint8_t* t = f + 6;
            const uint32_t now = millis();

            if (typ == T_WIAD || typ == T_TOZ) {
                String from, txt;
                uint16_t i = 0;
                while (i < tl && t[i]) from += (char)t[i++];
                if (i < tl) i++;
                while (i < tl) txt += (char)t[i++];
                addLog('R', String(typ == T_WIAD ? "[wszyscy] " : "[ID] ") + from + (txt.length() ? ": " + txt : String("")) +
                                " (" + rssiDbm + " dBm)");
                return;
            }
            if (typ == T_OTW) {
                String from, to;
                uint16_t i = 0;
                while (i < tl && t[i]) from += (char)t[i++];
                i++;
                while (i < tl && t[i]) to += (char)t[i++];
                i++;
                while (i < tl && t[i]) {                // przemienniki - pomijamy
                    while (i < tl && t[i]) i++;
                    i++;
                }
                i++;
                const uint8_t pr = i < tl ? t[i] : DNO;
                const uint8_t opt = i + 1 < tl ? t[i + 1] : 0;
                if (from == myCall()) return;
                if (to != myCall()) {
                    addLog('I', "slysze wywolanie " + from + " -> " + to);
                    return;
                }
                if (ss.st != S_DISC && from != String(ss.peer)) {
                    addLog('I', "odrzucam wywolanie " + from + " (zajety)");
                    return;
                }
                if (!prof(pr)) {
                    addLog('I', "wywolanie " + from + " na profilu " + pr + " - T-Deck go nie ma (4GFSK?)");
                    return;
                }
                const bool fresh = !(ss.st == S_CONN && ss.id == sid);
                ss = fresh ? Sess() : ss;
                strncpy(ss.peer, from.c_str(), sizeof(ss.peer) - 1);
                ss.id = sid;
                ss.caller = false;
                ss.hops = hopsMax;
                ss.prof = pr;
                ss.fec = opt & 1;
                ss.st = S_CONN;
                ss.lastRx = now;
                ss.lastAct = now;
                sendSimple(T_PRZ, 0);
                if (fresh) addLog('I', "polaczony z " + from + " (przyjete), profil " + String(pr) + (ss.fec ? ", FEC" : ""));
                switchProf(pr, "profil sesji");
                uiDirty = true;
                return;
            }
            // reszta tylko w naszej sesji, od drugiej strony
            if (ss.st == S_DISC || sid != ss.id) return;
            if (((flg & F_KIER) != 0) == ss.caller) return;
            ss.lastRx = now;
            switch (typ) {
                case T_PRZ:
                    if (ss.st == S_CALL) {
                        ss.st = S_CONN;
                        ss.lastAct = now;
                        addLog('I', String("polaczony z ") + ss.peer + ", profil " + ss.prof);
                        switchProf(ss.prof, "profil sesji");
                        uiDirty = true;
                    }
                    break;
                case T_DANE:
                    if (ss.st != S_CONN) break;
                    ss.lastAct = now;
                    ss.rxOk++;
                    if (rep) ss.rxRep++;
                    if (num == ss.vr) {
                        tDaneMs = now;
                        if (flg & F_OSTATNIA) sendKwit(num);
                        ss.vr++;
                        ss.bytesRx += tl;
                        streamIn(t, tl);
                    } else if ((uint8_t)(ss.vr - 1 - num) < 3) {
                        sendKwit((uint8_t)(ss.vr - 1));     // duplikat (zginal nasz kwit)
                    } else {
                        sendKwit((uint8_t)(ss.vr - 1));
                    }
                    (void)viaFec;
                    break;
                case T_KWIT:
                    if (flg & F_DOKLEJKA) holdUntil = now + DOKLEJKA_OKNO_MS;
                    if (tl >= 2) {
                        ss.repRssi = t[0];
                        ss.repBad = t[1];
                    }
                    if (ss.waitAck && num == ss.vs) {
                        tAckMs = now;
                        ss.waitAck = false;
                        ss.bytesTx += ss.lastPayload;
                        txqDrop(ss.lastPayload);
                        ss.vs++;
                        ss.lastAct = now;
                    }
                    break;
                case T_POWT:
                    if (ss.st == S_CONN) sendKwit((uint8_t)(ss.vr - 1));
                    break;
                case T_ZAMK:
                    sessEnd("druga strona zamknela");
                    break;
                case T_PROF:
                    if (tl >= 1) {
                        if (prof(t[0])) {
                            ss.prof = t[0];
                            switchProf(t[0], "na prosbe drugiej strony");
                        } else {
                            addLog('I', String("druga strona chce profil ") + t[0] + " - T-Deck go nie ma (4GFSK)");
                        }
                    }
                    break;
                default:
                    break;
            }
        }

        // ------------------------------------------------------------------ zegary sesji

        void sessTick() {
            const uint32_t now = millis();
            if (ss.st == S_CALL) {
                if (!ss.sentAt || now - ss.sentAt > OTW_CO_MS + (esp_random() % 400)) {
                    if (ss.otwTries >= OTW_PROB) {
                        addLog('I', String("brak odpowiedzi od ") + ss.peer + " (LINKFAIL)");
                        ss.st = S_DISC;
                        uiDirty = true;
                        return;
                    }
                    sendOtw();
                }
                return;
            }
            if (ss.st != S_CONN) return;
            const Prof* p = prof(curProf);
            const uint32_t ackTo = CISZA_MS + airMs(16, p);
            if (ss.waitAck) {
                if (now - ss.sentAt > ackTo + (esp_random() % 200)) {
                    if (now - ss.firstTry > AGONIA_MS) {
                        sessEnd("brak kwitu przez 20 s (LINKFAIL)");
                        return;
                    }
                    if (ss.tries >= 2 && curProf != DNO) switchProf(DNO, "2 proby bez kwitu - powrot na dno");
                    txField(ss.last, ss.lastLen);       // powtorka bajt w bajt
                    ss.tries++;
                    ss.retx++;
                    ss.sentAt = millis();
                }
                return;
            }
            if (txqLen > 0) {
                if (curProf != ss.prof && prof(ss.prof)) {
                    // po powrocie na dno: PROFIL 2x na biezacym profilu i przelaczenie (jak NPRv2 przy wspinaczce)
                    uint8_t np = ss.prof, b[16];
                    const uint16_t n = build(b, T_PROF, dirFlag(), ss.id, 0, ss.hops, 0, &np, 1);
                    txField(b, n);
                    txField(b, n);
                    switchProf(ss.prof, "dane - z powrotem na profil sesji (PROFIL)");
                }
                sendData();
                return;
            }
            // bezczynnosc
            if (curProf != DNO && now - ss.lastRx > 3 * ackTo && now - ss.lastAct > 3 * ackTo)
                switchProf(DNO, "cisza - powrot na dno");
            if (now - ss.lastAct > BEZCZYNNA_NA_DNO_MS && curProf != DNO) switchProf(DNO, "sesja bezczynna");
            if (now - ss.lastRx > ZERWANE_MS) {
                sessEnd("90 s ciszy");
                return;
            }
            if (ss.caller && now - ss.lastAct > ZACZEPKA_MS && now - ss.probeAt > ZACZEPKA_MS) {
                ss.probeAt = now;
                sendSimple(T_POWT, F_PYTANIE);          // "powiedz, co dostales" - odpowiedzia jest KWIT
            }
        }

        // ------------------------------------------------------------------ polecenia (strona, ekran, USB)

        struct Cmd { String c, a, b; std::shared_ptr<PsVec> data; };
        std::mutex       cmdLock;
        std::deque<Cmd>  cmds;

        void queueText(const String& line) {
            String l = line + "\n";
            if (!txqPush((const uint8_t*)l.c_str(), l.length())) addLog('I', "kolejka pelna");
        }

        void queueFile(const String& name, const uint8_t* d, size_t n) {
            char hdr[96];
            String nm = name;
            nm.replace("\t", " ");
            nm.replace("\n", " ");
            if (nm.length() > 60) nm = nm.substring(nm.length() - 60);
            const int hl = snprintf(hdr, sizeof(hdr), "\x01" "F%s\t%u\t%08lx\n", nm.c_str(), (unsigned)n,
                                    (unsigned long)crc32(d, n));
            if (!txq || txqLen + hl + n > TXQ_CAP) {
                addLog('I', "plik za duzy dla kolejki");
                return;
            }
            txqPush((const uint8_t*)hdr, hl);
            txqPush(d, n);
            txFileName = nm;
            txFileSize = n;
            txFileLeft = hl + n;
            addLog('T', String("plik do ") + ss.peer + ": " + nm + " (" + n + " B) w kolejce");
        }

        void runCmd(const Cmd& k) {
            if (k.c == "wlacz") {
                if (!active) enter();
                return;
            }
            if (!active && k.c != "nastaw") return;     // nastawy zapisujemy tez przy wylaczonym modemie
            if (k.c == "wylacz") exit();
            else if (k.c == "msg") sendBroadcast(T_WIAD, k.a);
            else if (k.c == "beacon") sendBroadcast(T_TOZ, k.a);
            else if (k.c == "polacz") {
                if (!sessCall(k.a)) addLog('I', "zly znak: " + k.a);
            } else if (k.c == "rozlacz") {
                if (ss.st != S_DISC) {
                    sendSimple(T_ZAMK, 0);
                    sessEnd("rozlaczono");
                    sendBroadcast(T_TOZ, "");           // identyfikacja na koniec lacznosci
                }
            } else if (k.c == "tx") {
                if (ss.st != S_CONN) addLog('I', "brak sesji - napisz do wszystkich albo polacz sie");
                else {
                    queueText(k.a);
                    addLog('T', myCall() + ": " + k.a);
                }
            } else if (k.c == "plik") {
                if (ss.st != S_CONN) addLog('I', "brak sesji - plik idzie tylko w sesji");
                else if (k.data) queueFile(k.a, k.data->data(), k.data->size());
            } else if (k.c == "nastaw") {
                // a = "klucz", b = wartosc
                if (!active) cfgLoad();
                if (k.a == "f") {
                    const uint32_t f = (uint32_t)strtoul(k.b.c_str(), nullptr, 10);
                    if (f >= 430000000UL && f <= 440000000UL) cfg.freq = f;
                } else if (k.a == "p") {
                    const int p = k.b.toInt();
                    if (prof((uint8_t)p)) cfg.prof = (uint8_t)p;
                } else if (k.a == "m") {
                    int m = k.b.toInt();
                    cfg.dbm = (int8_t)constrain(m, -9, 15);
                } else if (k.a == "k") {
                    cfg.corr = (int32_t)k.b.toInt();
                    if (cfg.corr < -20000 || cfg.corr > 20000) cfg.corr = 0;
                } else if (k.a == "t") {
                    cfg.txdMs = (uint8_t)constrain(k.b.toInt(), 10, 250);
                } else if (k.a == "c") {
                    String c = k.b;
                    c.trim();
                    c.toUpperCase();
                    strncpy(cfg.call, c.c_str(), sizeof(cfg.call) - 1);
                    cfg.call[sizeof(cfg.call) - 1] = 0;
                }
                cfgSave();
                if (active && ss.st == S_DISC) phy(DNO);
                addLog('I', String("nastawy: ") + (cfg.freq / 1000) + " kHz, poprawka " + cfg.corr + " Hz, profil sesji " +
                                cfg.prof + ", moc " + cfg.dbm + " dBm, preambula " + cfg.txdMs + " ms, znak " + myCall());
            }
        }

        // ------------------------------------------------------------------ ekran

        uint32_t drawnAt = 0;

        const char* stName() { return ss.st == S_CONN ? "SESJA" : ss.st == S_CALL ? "WYWOLUJE" : "NASLUCH"; }

        void draw() {
            Adafruit_GFX& g = TFTCANVAS_Utils::gfx();
            TFTCANVAS_Utils::clear();
            TFTCANVAS_Utils::bar(0, 16, "MODEM STNC (NPRv2)", true);
            TFTCANVAS_Utils::fontSmall();
            const Prof* p = prof(curProf);
            char b[64];
            g.setTextColor(0xFFFF);
            snprintf(b, sizeof(b), "%s %.4f MHz %d dBm", myCall().c_str(), cfg.freq / 1e6, (int)cfg.dbm);
            g.setCursor(2, 20);
            g.print(b);
            snprintf(b, sizeof(b), "profil %u %s", (unsigned)curProf, p ? p->name : "?");
            g.setCursor(2, 30);
            g.print(b);
            g.setTextColor(ss.st == S_CONN ? 0x07E0 : 0xFFE0);
            if (ss.st == S_DISC) snprintf(b, sizeof(b), "%s  (sesja: profil %u)", stName(), (unsigned)cfg.prof);
            else snprintf(b, sizeof(b), "%s %s  tx %lu B rx %lu B", stName(), ss.peer, (unsigned long)ss.bytesTx,
                          (unsigned long)ss.bytesRx);
            g.setCursor(2, 40);
            g.print(b);
            g.setTextColor(0x8410);
            snprintf(b, sizeof(b), "kolejka %u B  rssi %d dBm  ramek %lu/%lu", (unsigned)txqLen, lastRssi,
                     (unsigned long)stCrcOk, (unsigned long)stDone);
            g.setCursor(2, 50);
            g.print(b);
            g.drawFastHLine(0, 59, 320, 0x4208);
            std::vector<LogLine> v;
            {
                std::lock_guard<std::mutex> lg(logLock);
                const int n = (int)logs.size();
                for (int i = std::max(0, n - 16); i < n; i++) v.push_back(logs[i]);
            }
            int y = 62;
            for (auto& l : v) {
                g.setTextColor(l.kind == 'R' ? 0x07FF : l.kind == 'T' ? 0xFFE0 : 0xBDF7);
                String s = l.text;
                if (s.length() > 53) s = s.substring(0, 53);
                g.setCursor(2, y);
                g.print(s);
                y += 10;
                if (y > 222) break;
            }
            TFTCANVAS_Utils::bar(228, 12, "strona WWW: /modem   B ID   R rozlacz   Q wyjscie", true);
            TFTCANVAS_Utils::push();
            uiDirty = false;
            drawnAt = millis();
        }

        // ------------------------------------------------------------------ strona WWW

        const char MODEM_HTML[] PROGMEM = R"HTML(<!doctype html><html lang="pl"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Modem STNC</title>
<style>
body{font-family:system-ui,Segoe UI,Arial,sans-serif;margin:0;background:#11161c;color:#e6e6e6}
header{background:#1f6f8b;padding:8px 12px;display:flex;gap:12px;align-items:center;flex-wrap:wrap}
header b{font-size:18px}header a{color:#fff}
main{display:grid;grid-template-columns:2fr 1fr;gap:10px;padding:10px}
@media(max-width:820px){main{grid-template-columns:1fr}}
.card{background:#1a2129;border-radius:8px;padding:10px}
h3{margin:0 0 8px 0;font-size:15px;color:#9fd3e6}
#log{height:52vh;overflow:auto;font-family:Consolas,monospace;font-size:13px;white-space:pre-wrap;background:#0d1116;padding:6px;border-radius:6px}
.R{color:#7fe3ff}.T{color:#ffe27a}.I{color:#a9b4bf}
input,select,button{font-size:14px;padding:6px;border-radius:5px;border:1px solid #3a4652;background:#0f141a;color:#eee}
button{background:#2b7a96;border:0;cursor:pointer}button:hover{background:#3592b3}
.row{display:flex;gap:6px;margin:6px 0;flex-wrap:wrap}.row input{flex:1;min-width:120px}
table{width:100%;border-collapse:collapse;font-size:13px}td{padding:3px;border-bottom:1px solid #2a333d}
.small{font-size:12px;color:#9aa5af}#st{font-family:Consolas,monospace;font-size:13px}
</style></head><body>
<header><b>Modem STNC</b><span id="hd">...</span><a href="/">&larr; T-Deck</a></header>
<main>
<section class="card"><h3>Terminal</h3><div id="log"></div>
<div class="row"><input id="txt" placeholder="wiadomość" autocomplete="off">
<button id="bSes" title="w sesji z połączoną stacją">Wyślij w sesji</button>
<button id="bAll" title="czat ogólny, bez sesji (WIADOMOŚĆ)">Do wszystkich</button></div>
<div class="small">Enter = w sesji, gdy połączony; inaczej do wszystkich.</div></section>
<section>
<div class="card"><h3>Stan</h3><div id="st"></div>
<div class="row"><button id="bOn">Włącz modem</button><button id="bOff">Wyłącz modem</button><button id="bId">Identyfikacja</button></div></div>
<div class="card" style="margin-top:10px"><h3>Sesja</h3>
<div class="row"><input id="peer" placeholder="znak stacji, np. SP0XYZ-1"><button id="bCall">Połącz</button><button id="bDisc">Rozłącz</button></div></div>
<div class="card" style="margin-top:10px"><h3>Pliki</h3>
<div class="row"><input type="file" id="file"><button id="bFile">Wyślij plik</button></div>
<div class="small" id="fst"></div><table id="files"></table></div>
<div class="card" style="margin-top:10px"><h3>Nastawy</h3>
<div class="row"><input id="fq" placeholder="częstotliwość Hz"><button data-k="f">ustaw</button></div>
<div class="row"><select id="pr"></select><button data-k="p">profil sesji</button></div>
<div class="row"><input id="mc" placeholder="moc dBm (-9..15)"><button data-k="m">ustaw</button></div>
<div class="row"><input id="kr" placeholder="poprawka Hz"><button data-k="k">ustaw</button></div>
<div class="row"><input id="zn" placeholder="znak (puste = z trackera)"><button data-k="c">ustaw</button></div>
<div class="small">Modem NPRv2: kanał wywoławczy = profil 25, częstotliwość fabryczna 434,150 MHz. T-Deck ma tylko profile 2GFSK/GMSK.
Ramki modemu dłuższe niż 253 B (stnc-dlugosc auto) nie wchodzą - w modemie: set stnc-dlugosc 2.</div></div>
</section></main>
<script>
const $=s=>document.querySelector(s);let od=0,st={};
const PR=[[25,'25 2GFSK 6,25k 3,1kb/s (dno)'],[0,'0 2GFSK 12,5k 6,25kb/s'],[2,'2 2GFSK 25k 12,5kb/s'],[22,'22 GMSK 25k 16kb/s'],[4,'4 2GFSK 50k 25kb/s'],[23,'23 GMSK 50k 32kb/s'],[6,'6 2GFSK 100k 50kb/s'],[24,'24 GMSK 100k 64kb/s'],[10,'10 2GFSK 200k 100kb/s'],[26,'26 GMSK 200k 128kb/s']];
PR.forEach(p=>{const o=document.createElement('option');o.value=p[0];o.textContent=p[1];$('#pr').appendChild(o)});
function cmd(c,a,b){const f=new URLSearchParams();f.set('c',c);if(a!==undefined)f.set('a',a);if(b!==undefined)f.set('b',b);return fetch('/modem-cmd',{method:'POST',body:f}).then(r=>r.text())}
function esc(s){return s.replace(/[&<>]/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;'}[c]))}
function poll(){fetch('/modem-stan?od='+od).then(r=>r.json()).then(j=>{st=j;
$('#hd').textContent=j.akt?(j.znak+'  '+(j.f/1e6).toFixed(4)+' MHz  '+j.stan+(j.peer?' '+j.peer:'')):'modem wyłączony';
$('#st').innerHTML='aktywny: '+(j.akt?'tak':'nie')+'<br>stan: '+j.stan+(j.peer?' z '+esc(j.peer):'')+'<br>profil radia: '+j.prof+' (sesja '+j.psesji+')<br>moc: '+j.dbm+' dBm, poprawka '+j.korekta+' Hz<br>RSSI ost.: '+j.rssi+' dBm<br>kolejka: '+j.kolejka+' B, wysłano '+j.btx+' B, odebrano '+j.brx+' B<br>ramki: dobre '+j.ok+', złe '+j.zle+', powtórki '+j.retx+(j.blad?'<br>błąd: '+esc(j.blad):'');
if(j.plikTx)$('#fst').textContent='wysyłanie: '+j.plikTx+' - zostało '+j.plikZost+' B z '+j.plikRozm;else $('#fst').textContent='';
const L=$('#log'),bottom=L.scrollTop+L.clientHeight>=L.scrollHeight-20;
j.log.forEach(l=>{od=l.i;const d=document.createElement('div');d.className=l.k;d.textContent=l.c+' '+l.t;L.appendChild(d)});
while(L.childNodes.length>400)L.removeChild(L.firstChild);if(bottom)L.scrollTop=L.scrollHeight;
const T=$('#files');T.innerHTML='';j.pliki.forEach(p=>{const r=T.insertRow();r.insertCell().textContent=p.n;r.insertCell().textContent=p.s+' B'+(p.ok?'':' (zły CRC)');
const a=document.createElement('a');a.href='/modem-plik?i='+p.i;a.textContent='pobierz';a.download=p.n;r.insertCell().appendChild(a)});
}).catch(()=>{$('#hd').textContent='brak połączenia z T-Deckiem'}).finally(()=>setTimeout(poll,800))}
function send(all){const t=$('#txt').value;if(!t)return;cmd(all?'msg':'tx',t);$('#txt').value=''}
$('#bSes').onclick=()=>send(false);$('#bAll').onclick=()=>send(true);
$('#txt').onkeydown=e=>{if(e.key==='Enter')send(st.stan!=='SESJA')};
$('#bOn').onclick=()=>cmd('wlacz');$('#bOff').onclick=()=>cmd('wylacz');$('#bId').onclick=()=>cmd('beacon','');
$('#bCall').onclick=()=>cmd('polacz',$('#peer').value);$('#bDisc').onclick=()=>cmd('rozlacz');
document.querySelectorAll('button[data-k]').forEach(b=>b.onclick=()=>{const k=b.dataset.k;const v={f:'#fq',p:'#pr',m:'#mc',k:'#kr',c:'#zn'}[k];cmd('nastaw',k,$(v).value)});
$('#bFile').onclick=()=>{const f=$('#file').files[0];if(!f)return;$('#fst').textContent='wgrywam do T-Decka...';
fetch('/modem-upload?name='+encodeURIComponent(f.name),{method:'POST',body:f}).then(r=>r.text()).then(t=>$('#fst').textContent=t)};
poll();
</script></body></html>)HTML";

        String jsonEsc(const String& s) {
            String o;
            o.reserve(s.length() + 8);
            for (size_t i = 0; i < s.length(); i++) {
                const char c = s[i];
                if (c == '"' || c == '\\') {
                    o += '\\';
                    o += c;
                } else if ((uint8_t)c < 0x20) {
                    char b[8];
                    snprintf(b, sizeof(b), "\\u%04x", (unsigned)(uint8_t)c);
                    o += b;
                } else o += c;
            }
            return o;
        }

        void pushCmd(const Cmd& k) {
            std::lock_guard<std::mutex> g(cmdLock);
            if (cmds.size() < 32) cmds.push_back(k);
        }

    }   // namespace

    // ====================================================================== interfejs

    bool isActive() { return active; }

    void enter() {
        if (active) return;
        cfgLoad();
        pn9Init();
        if (!txq) txq = (uint8_t*)heap_caps_malloc(TXQ_CAP, MALLOC_CAP_SPIRAM);
        txqHead = txqLen = 0;
        txFileLeft = 0;
        ss = Sess();
        inMode = IN_TEXT;
        inLine = "";
        radio.standby();
        if (!phy(DNO)) {
            addLog('I', "radio nie wstalo: " + lastErr);
            LoRa_Utils::setup();
            operationDone = true;
            transmitFlag  = true;
            return;
        }
        active = true;
        menuDisplay = 0;
        addLog('I', String("modem STNC wlaczony: ") + myCall() + ", " + String(cfg.freq / 1e6, 4) + " MHz, nasluch na profilu " +
                        DNO + " (kanal wywolawczy), sesja na profilu " + cfg.prof);
        uiDirty = true;
    }

    void exit() {
        if (!active) return;
        if (ss.st != S_DISC) {
            sendSimple(T_ZAMK, 0);
            ss.st = S_DISC;
        }
        active = false;
        radio.standby();
        radioOk = false;
        LoRa_Utils::setup();                        // radio z powrotem w LoRa APRS
        operationDone = true;
        transmitFlag  = true;
        displayWake();
        TFTCANVAS_Utils::invalidate();
        addLog('I', "modem STNC wylaczony");
    }

    void loop() {
        if (!active) return;
        rxPoll();
        webPoll();
        if (!active) return;
        sessTick();
        rxPoll();
        // ekran (~0,1 s z wyslaniem) nie miedzy kwitem a nastepna ramka: w czasie transferu co 3 s, tylko gdy czekamy
        const bool xfer = ss.st == S_CONN && (ss.waitAck || txqLen > 0);
        if (xfer) {
            if (ss.waitAck && millis() - drawnAt > 3000 && !rxIn && millis() - ss.sentAt < 300) draw();
        } else if (!rxIn && ((uiDirty && millis() - drawnAt > 250) || millis() - drawnAt > 2000)) draw();
    }

    void processKey(char key) {
        if (key == 'q' || key == 'Q' || key == 27 || key == 8) {
            exit();
            return;
        }
        if (key == 'b' || key == 'B') pushCmd({"beacon", "", "", nullptr});
        if (key == 'r' || key == 'R') pushCmd({"rozlacz", "", "", nullptr});
    }

    void webPoll() {
        for (int k = 0; k < 4; k++) {
            Cmd c;
            {
                std::lock_guard<std::mutex> g(cmdLock);
                if (cmds.empty()) return;
                c = cmds.front();
                cmds.pop_front();
            }
            runCmd(c);
        }
    }

    void webRoutes(AsyncWebServer& server) {
        server.on("/modem", HTTP_GET, [](AsyncWebServerRequest* r) { r->send(200, "text/html", MODEM_HTML); });
        server.on("/modem-cmd", HTTP_POST, [](AsyncWebServerRequest* r) {
            Cmd k;
            k.c = r->hasParam("c", true) ? r->getParam("c", true)->value() : String("");
            k.a = r->hasParam("a", true) ? r->getParam("a", true)->value() : String("");
            k.b = r->hasParam("b", true) ? r->getParam("b", true)->value() : String("");
            if (!k.c.length()) {
                r->send(400, "text/plain", "brak polecenia");
                return;
            }
            pushCmd(k);
            r->send(200, "text/plain", "ok");
        });
        server.on("/modem-stan", HTTP_GET, [](AsyncWebServerRequest* r) {
            const uint32_t od = r->hasParam("od") ? (uint32_t)r->getParam("od")->value().toInt() : 0;
            String j;
            j.reserve(2048);
            j += "{\"akt\":";
            j += active ? "true" : "false";
            j += ",\"znak\":\"" + jsonEsc(myCall()) + "\",\"f\":" + String(cfg.freq) + ",\"korekta\":" + String(cfg.corr) +
                 ",\"dbm\":" + String(cfg.dbm) + ",\"prof\":" + String(curProf) + ",\"psesji\":" + String(cfg.prof) +
                 ",\"stan\":\"" + String(stName()) + "\",\"peer\":\"" + jsonEsc(ss.st != S_DISC ? String(ss.peer) : String("")) +
                 "\",\"rssi\":" + String(lastRssi) + ",\"kolejka\":" + String((unsigned)txqLen) + ",\"btx\":" +
                 String(ss.bytesTx) + ",\"brx\":" + String(ss.bytesRx) + ",\"ok\":" + String(stCrcOk) + ",\"zle\":" +
                 String(stCrcBad) + ",\"retx\":" + String(ss.retx) + ",\"blad\":\"" + jsonEsc(lastErr) + "\"";
            if (txFileLeft) j += ",\"plikTx\":\"" + jsonEsc(txFileName) + "\",\"plikZost\":" + String(txFileLeft) +
                                 ",\"plikRozm\":" + String(txFileSize);
            j += ",\"log\":[";
            {
                std::lock_guard<std::mutex> g(logLock);
                bool first = true;
                int cnt = 0;
                for (auto& l : logs) {
                    if (l.id <= od) continue;
                    if (++cnt > 60) break;
                    char tb[16];
                    const uint32_t s = l.ms / 1000;
                    snprintf(tb, sizeof(tb), "%02lu:%02lu:%02lu", (unsigned long)(s / 3600 % 24), (unsigned long)(s / 60 % 60),
                             (unsigned long)(s % 60));
                    if (!first) j += ",";
                    first = false;
                    j += "{\"i\":" + String(l.id) + ",\"k\":\"" + String(l.kind) + "\",\"c\":\"" + tb + "\",\"t\":\"" +
                         jsonEsc(l.text) + "\"}";
                }
            }
            j += "],\"pliki\":[";
            {
                std::lock_guard<std::mutex> g(fileLock);
                bool first = true;
                for (auto& f : rxFiles) {
                    if (!first) j += ",";
                    first = false;
                    j += "{\"i\":" + String(f.id) + ",\"n\":\"" + jsonEsc(f.name) + "\",\"s\":" + String((unsigned)f.data->size()) +
                         ",\"ok\":" + (f.ok ? "true" : "false") + "}";
                }
            }
            j += "]}";
            r->send(200, "application/json", j);
        });
        server.on("/modem-plik", HTTP_GET, [](AsyncWebServerRequest* r) {
            const uint32_t id = r->hasParam("i") ? (uint32_t)r->getParam("i")->value().toInt() : 0;
            std::shared_ptr<PsVec> d;
            String name;
            {
                std::lock_guard<std::mutex> g(fileLock);
                for (auto& f : rxFiles)
                    if (f.id == id) {
                        d = f.data;
                        name = f.name;
                    }
            }
            if (!d) {
                r->send(404, "text/plain", "nie ma pliku");
                return;
            }
            AsyncWebServerResponse* resp = r->beginResponse(
                String("application/octet-stream"), d->size(),
                [d](uint8_t* buf, size_t maxLen, size_t index) -> size_t {
                    if (index >= d->size()) return 0;
                    const size_t n = std::min(maxLen, d->size() - index);
                    memcpy(buf, d->data() + index, n);
                    return n;
                });
            resp->addHeader("Content-Disposition", "attachment; filename=\"" + name + "\"");
            r->send(resp);
        });
        server.on("/modem-upload", HTTP_POST, [](AsyncWebServerRequest* r) {
                // r->_tempObject: [0] = odebrane, [1] = calosc, [2..] dane (PSRAM; serwer zwalnia go sam przez free)
                uint32_t* h = (uint32_t*)r->_tempObject;
                if (!h || h[0] != h[1] || !h[1]) {
                    r->send(200, "text/plain", "blad: niepelne dane (max 1 MB)");
                    return;
                }
                Cmd k;
                k.c = "plik";
                k.a = r->hasParam("name") ? r->getParam("name")->value() : String("plik.bin");
                k.data = std::make_shared<PsVec>((uint8_t*)(h + 2), (uint8_t*)(h + 2) + h[1]);
                pushCmd(k);
                r->send(200, "text/plain", "plik w T-Decku (" + String((unsigned)h[1]) + " B) - idzie do kolejki sesji");
            }, nullptr,
            [](AsyncWebServerRequest* r, uint8_t* data, size_t len, size_t index, size_t total) {
                if (index == 0) {                       // jak /sstv-upload: dane do PSRAM, plik przejmie petla glowna
                    free(r->_tempObject);
                    r->_tempObject = (total && total <= 1024UL * 1024) ? heap_caps_malloc(total + 8, MALLOC_CAP_SPIRAM) : nullptr;
                    if (r->_tempObject) {
                        ((uint32_t*)r->_tempObject)[0] = 0;
                        ((uint32_t*)r->_tempObject)[1] = total;
                    }
                }
                uint32_t* h = (uint32_t*)r->_tempObject;
                if (!h || index + len > h[1]) return;
                memcpy((uint8_t*)(h + 2) + index, data, len);
                h[0] += len;
            });
    }

    // USB w wersji testowej nie czeka (setTxTimeoutMs(0)) - dluga linia ginela; dopychamy kawalkami
    static void say(const char* s) {
        size_t n = strlen(s), off = 0;
        const uint32_t t0 = millis();
        while (off < n && millis() - t0 < 2000) {
            const size_t k = Serial.write((const uint8_t*)s + off, n - off > 128 ? 128 : n - off);
            off += k;
            if (!k) delay(2);
        }
    }

    void serialCommand(const String& l) {
        if (l == "#STNC") {
            char b[320];
            snprintf(b, sizeof(b), "#STNC akt=%d radio=%d znak=%s f=%lu kor=%ld prof=%u psesji=%u dbm=%d txd=%u stan=%s peer=%s "
                     "id=%u vs=%u vr=%u czeka=%d kolejka=%u btx=%lu brx=%lu\n",
                     active ? 1 : 0, radioOk ? 1 : 0, myCall().c_str(), (unsigned long)cfg.freq, (long)cfg.corr,
                     (unsigned)curProf, (unsigned)cfg.prof, (int)cfg.dbm, (unsigned)cfg.txdMs, stName(), ss.peer,
                     (unsigned)ss.id, (unsigned)ss.vs, (unsigned)ss.vr, ss.waitAck ? 1 : 0, (unsigned)txqLen,
                     (unsigned long)ss.bytesTx, (unsigned long)ss.bytesRx);
            say(b);
            snprintf(b, sizeof(b), "#STNC2 sync=%lu done=%lu ok=%lu zle=%lu dlugie=%lu falszywe=%lu fec=%lu przyciete=%lu tx=%lu "
                     "retx=%lu rssi=%d blad=%s\n", (unsigned long)stSync, (unsigned long)stDone, (unsigned long)stCrcOk,
                     (unsigned long)stCrcBad, (unsigned long)stLong, (unsigned long)stFalse, (unsigned long)stFec,
                     (unsigned long)stTrim, (unsigned long)stTx, (unsigned long)ss.retx, lastRssi, lastErr.c_str());
            say(b);
            snprintf(b, sizeof(b), "#STNC3 ost_odbior=%lu ms bajtow=%lu dl_ukladu=%lu kwit_do_ramki=%lu ms ramka_do_kwitu=%lu ms "
                     "nadanie=%lu/%lu ms\n", (unsigned long)lastRxDurMs, (unsigned long)lastRxBytes,
                     (unsigned long)lastRxPayLen, (unsigned long)(gapAckN ? gapAckSum / gapAckN : 0),
                     (unsigned long)(gapKwN ? gapKwSum / gapKwN : 0), (unsigned long)(txN ? txMsSum / txN : 0),
                     (unsigned long)(txN ? txAirSum / txN : 0));
            say(b);
            std::lock_guard<std::mutex> g(fileLock);
            for (auto& f : rxFiles) {
                snprintf(b, sizeof(b), "#STNCPLIK %lu %s %u ok=%d crc=%08lx\n", (unsigned long)f.id, f.name.c_str(),
                         (unsigned)f.data->size(), f.ok ? 1 : 0, (unsigned long)crc32(f.data->data(), f.data->size()));
                say(b);
            }
            return;
        }
        if (l == "#STNCON") {
            pushCmd({"wlacz", "", "", nullptr});
            return;
        }
        if (l == "#STNCOFF") {
            pushCmd({"wylacz", "", "", nullptr});
            return;
        }
        if (l.startsWith("#STNCMSG ")) {
            pushCmd({"msg", l.substring(9), "", nullptr});
            return;
        }
        if (l.startsWith("#STNCID")) {
            pushCmd({"beacon", l.length() > 8 ? l.substring(8) : String(""), "", nullptr});
            return;
        }
        if (l.startsWith("#STNCCALL ")) {
            pushCmd({"polacz", l.substring(10), "", nullptr});
            return;
        }
        if (l == "#STNCDISC") {
            pushCmd({"rozlacz", "", "", nullptr});
            return;
        }
        if (l.startsWith("#STNCTX ")) {
            pushCmd({"tx", l.substring(8), "", nullptr});
            return;
        }
        if (l.startsWith("#STNCSET ")) {            // #STNCSET klucz wartosc (f p m k t c)
            const String a = l.substring(9);
            const int sp = a.indexOf(' ');
            pushCmd({"nastaw", sp > 0 ? a.substring(0, sp) : a, sp > 0 ? a.substring(sp + 1) : String(""), nullptr});
            return;
        }
        if (l.startsWith("#STNCFILE ")) {           // #STNCFILE n - plik testowy n bajtow (pseudolosowy)
            const int n = l.substring(10).toInt();
            if (n < 1 || n > 1024 * 1024) return;
            auto d = std::make_shared<PsVec>(n);
            uint32_t s = 0x12345678UL;
            for (int i = 0; i < n; i++) {
                s ^= s << 13;
                s ^= s >> 17;
                s ^= s << 5;
                (*d)[i] = (uint8_t)s;
            }
            Serial.printf("#STNCFILE %d B crc=%08lx\n", n, (unsigned long)crc32(d->data(), n));
            pushCmd({"plik", "test_" + String(n) + ".bin", "", d});
            return;
        }
    }

}

#endif
