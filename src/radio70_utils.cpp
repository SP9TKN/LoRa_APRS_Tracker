/* Radio70 - proba radia FM 70 cm / PMR na SX1262 (T-Deck Plus) - SP9TKN 2026
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 *
 * WERSJA DO PROB (17.11, uzytkownik: "robimy testowo ... chce zbadac mozliwosci z innymi radiami").
 * Nadawanie: nosna CW (transmitDirect) i zapis rejestrow czestotliwosci SX1262 0x088B-0x088E (FRF) 32 000 razy
 * na sekunde. Pomiar RSP1B 17.11: czyste FM (SINAD ~30 dB); komenda SetRfFrequency zrywa PLL na ~38 us przy
 * kazdym wywolaniu (nie do uzytku).
 * Odbior: detekcja na zboczu filtra - odbiornik FSK odstrojony od kanalu tak, ze sygnal lezy na zboczu filtra,
 * RSSI (GetRssiInst) 32 000 razy na sekunde, zmiany poziomu = fonia. Chip odswieza RSSI blokami (okres ~1400 us/kHz
 * szerokosci filtra: 29,3 kHz = 54 us). 18.11 po poludniu: kanal 12,5 kHz na filtrze 39 kHz / 24,5 kHz (dwa tony
 * glosno 25 dB zamiast 21, odstrojony nadajnik +-2 kHz bez zalamania; czulosc ~3 dB gorsza). Nadajnik T-Decka
 * sprawdzony RSP1B (zwykla demodulacja FM): dewiacja zgodna, ton SINAD 44 dB, bez AM - znieksztalcenia sa w odbiorze.
 * AFC: przy pojawieniu sie nosnej pomiar RSSI po obu stronach filtra (~25 ms, przed otwarciem fonii) -> odbiornik
 * dostraja sie do nadajnika (radiotelefony PMR bywaja odstrojone o +-1,5 kHz, a punkt pracy na zboczu jest czuly).
 * Radio i ekran sa na jednej szynie SPI: zadanie "r70" na rdzeniu 0 trzyma szyne, wiersze ekranu (S-metr) wysyla
 * kawalkami miedzy probkami RSSI; pelne przerysowanie (klawisz) = przerwa. Nadawanie trzyma szyne (ekran stoi).
 * Automatyka wzmocnienia SX1262 pracuje (zamrozenie rejestrem 0x08A7 tylko do prob: po silnym sygnale zostaje na
 * najnizszym stopniu). W petli odbioru NIE czytac rejestrow (ReadRegister pobudza automatyke do przelaczen = RSSI
 * zamrozone ~0,5 ms).
 * Tracker LoRa APRS stoi (jak POCSAG / GLOS), po wyjsciu wraca.
 */

#include "radio70_utils.h"

#ifdef HAS_RADIO70

#include <RadioLib.h>
#include <SPI.h>
#include <Wire.h>
#include <Preferences.h>
#include <driver/i2s.h>
#include <driver/gpio.h>
#include <soc/gpio_struct.h>
#include <esp_heap_caps.h>
#include <mbedtls/base64.h>
#include <logger.h>
#include "es7210.h"
#include "tft_canvas_utils.h"
#include "notification_utils.h"
#include "lora_utils.h"
#include <TFT_eSPI.h>
#include <soc/spi_struct.h>
#ifdef HAS_SAT
    #include "sat_utils.h"
#endif
#ifdef HAS_APRS2
    #include "aprs2_utils.h"            // 21.11: dekoder APRS w tle na fonii Radio70
#endif

#ifndef RADIO_TCXO_VOLTAGE
    #define RADIO_TCXO_VOLTAGE  1.8     // jak lora_utils.cpp (T-Deck Plus: 1,8 V)
#endif

extern SX1262           radio;
extern logging::Logger  logger;
extern int              menuDisplay;
extern bool             operationDone;
extern bool             transmitFlag;
extern bool             bluetoothActive;
extern TFT_eSPI         tft;                        // display.cpp (test #R70SPICHK)
void displayWake();                                 // display.cpp: SLPOUT + DISPON
void displayNop();                                  // display.cpp: NOP ST7789 (pierwszy zapis po radiu na wspolnej szynie)
void displayPushRegion(int x, int y, int w, int h); // display.cpp: prostokat bufora ekranu -> TFT
extern volatile uint32_t g_framePushN;          // display.cpp: licznik zmian obrazu (strona WWW)

namespace RADIO70_Utils {

    // ------------------------------------------------------------------ stale

    const uint32_t  F_MIN = 430000000UL, F_MAX = 447000000UL;       // uzytkownik 17.11: "430-447"
    // 21.11 (APRS 2m): odbior 144-148 MHz tylko w trybie ext (moduly), SX1262 poza specyfikacja (od 150 MHz) -
    // RadioLib tego nie przepuszcza, wiec FRF i kalibracja obrazu ustawiane wprost. NADAWANIE ponizej 300 MHz ZABLOKOWANE.
    const uint32_t  F2_MIN = 144000000UL, F2_MAX = 148000000UL;
    inline bool fOk(uint32_t hz) { return (hz >= F_MIN && hz <= F_MAX) || (hz >= F2_MIN && hz <= F2_MAX); }
    uint8_t         band = 0;                       // 21.11 (uzytkownik: "osobny modul RX dla radio2m (tak jak radio70) ale bez
                                                    // nadawania"): 0 = Radio70 (430-447 MHz), 1 = Radio 2m (144-148, tylko odbior)
    inline uint32_t bMin() { return band ? F2_MIN : F_MIN; }
    inline uint32_t bMax() { return band ? F2_MAX : F_MAX; }
    const uint8_t   W_N = 6;                                // 0 = 6,25  1 = 12,5  2 = 25  3 = 9  4 = 15  5 = 20 kHz
    const uint16_t  W_HZ[W_N]   = {6250, 12500, 25000, 9000, 15000, 20000};    // szerokosc kanalu
    const uint8_t   W_NEXT[W_N] = {3, 4, 0, 1, 5, 2};       // klawisz X: 6,25 -> 9 -> 12,5 -> 15 -> 20 -> 25 -> 6,25
    const float     W_BW[W_N]   = {14.6f, 39.0f, 39.0f, 29.3f, 39.0f, 39.0f};  // filtr odbiornika FSK (kHz); pomiar 18.11
    const uint16_t  W_OFF[W_N]  = {8850, 22250, 25000, 17500, 25000, 25000};   // odstrojenie: kanal na zboczu filtra.
                                                            // 19.11: 6,25 kHz 8,5 -> 8,85 kHz (filtr 14,6: R = 10,605 kHz,
                                                            // 8,5 = strefa prazka m1 -> gwizd 1,86 kHz; okno m1/m2 8,70-8,90,
                                                            // trafiane dzieki AFC ze strefa martwa 150 Hz - stromo = dokladnie)
                                                            // 19.11 (noc): 12,5 kHz 24,5 -> 22,25 kHz. SX1262 liczy RSSI
                                                            // z przyblizenia modulu I/Q (tetnienie 4m x IF) raz na blok
                                                            // (R = 27,775 kHz przy 39 kHz) -> prazki |4m*IF - k*R| w fonii.
                                                            // 24,5 kHz = srodek strefy m=2 (7R/8 = 24,3): gwizd ~1,2 kHz
                                                            // w przerwach. Okno bez prazkow m1-m3: 21,58-22,90 kHz (nadajnik
                                                            // +-650 Hz); przy modulacji jakosc jak przy 24,5 (cicho +0,5..2,
                                                            // glosno -1..1,5 dB), sygnal na zboczu +6 dB (czulosc)
                                                            // 9 kHz: 29,3/17,5 (wezszy = czulszy, dwa tony 21-23 dB);
                                                            // 15/20 kHz: jak 25 (39/25: dwa tony +-4 kHz 24/25 dB);
                                                            // 12,5 kHz: 39/24,5
                                                            // (dwa tony glosno/cicho 25,3/21,2 dB; 29,3/17 dawal 21,6/20,6
                                                            // i zalamywal sie przy nadajniku odstrojonym o 1 kHz); 25 kHz:
                                                            // 58,6 kHz lepszy o 2 dB, ale szum -93 zamiast -99 dBm
    const uint16_t  W_DEV[W_N]  = {1250, 2500, 5000, 1800, 3000, 4000};    // dewiacja szczytowa nadawania (szer./5)
    const float     W_NOISE[W_N] = {-105.0f, -101.0f, -101.0f, -104.0f, -101.0f, -101.0f};  // tlo szumow RSSI (srednia)
    float           W_C2[W_N]   = {0.015f, 0.012f, 0.005f, 0.010f, 0.005f, 0.005f};    // korekta krzywizny zbocza
                                                            // (19.11: 6,25 kHz przy 8,85 kHz 0,015)
                                                            // (12,5 kHz przy 22,25 kHz: 0,012, pomiar dwoch tonow 19.11)
    const float     W_SQADJ[W_N] = {0.0f, 3.0f, 3.0f, 0.0f, 3.0f, 3.0f};  // filtr 39 kHz szumi o ~3 dB wiecej: S-metr i blokada
                                                            // liczone od RSSI - poprawka (SQL -96 dziala jak dotad)
    const float     W_SLOPE[W_N] = {9.5f, 3.6f, 3.7f, 4.5f, 3.6f, 3.7f};  // nachylenie zbocza w punkcie pracy (dB/kHz)
                                                            // 19.11: 6,25 kHz 3,6 -> 9,5 (zmierzone; AFC przekorygowywalo x2,6
                                                            // i oscylowalo -741 / -65 / -652 Hz)
    const float     W_AG[W_N]   = {0.82f, 1.28f, 0.58f, 1.31f, 0.99f, 0.72f};  // wyrownanie glosnosci: nadajnik z dewiacja
                                                            // (19.11: 6,25 kHz przy 8,85 kHz glosniej o 2,1 dB -> 0,82)
                                                            // pasujaca do szerokosci brzmi tak glosno jak 12,5 kHz "glos 6"
                                                            // (nachylenie x dewiacja, 6,25 zmierzone; jak W/N w radiotelefonach)
    const char*     W_NAME[W_N] = {"6,25", "12,5", "25", "9", "15", "20"};
    const uint8_t   ST_N = 7;                               // 18.11 (uzytkownik): krok strojenia niezalezny od szerokosci
    const uint32_t  ST_HZ[ST_N] = {1000, 5000, 6250, 10000, 12500, 15000, 25000};
    const char*     ST_NAME[ST_N] = {"1", "5", "6,25", "10", "12,5", "15", "25"};
    const int       PMR_N = 16;                             // PMR446: 446,00625 + n * 12,5 kHz
    const int       MEM_N = 20;                             // wlasne M1..M20
    const uint32_t  TX_MAX_MS = 180000;                     // bezpiecznik: najdluzej 3 min nadawania
    const int       CHUNK = 256;                            // porcja probkowania RSSI (8 ms przy 32 kHz)
    const int       MY = 136, MH = 18;                      // pasek S-metra (odswiezany sam); 18.11: ustawienia w 2 wierszach
    const int       SET_Y0 = 90, SET_Y1 = 132;              // wiersze ekranu z ustawieniami (moc/mik, glosnik/SQL)
    const int       CT_N = 38;                              // CTCSS: 38 tonow EIA = kody prywatnosci PMR 1-38
    const float     CT_HZ[CT_N] = {67.0f, 71.9f, 74.4f, 77.0f, 79.7f, 82.5f, 85.4f, 88.5f, 91.5f, 94.8f, 97.4f, 100.0f,
                                   103.5f, 107.2f, 110.9f, 114.8f, 118.8f, 123.0f, 127.3f, 131.8f, 136.5f, 141.3f, 146.2f,
                                   151.4f, 156.7f, 162.2f, 167.9f, 173.8f, 179.9f, 186.2f, 192.8f, 203.5f, 210.7f, 218.1f,
                                   225.7f, 233.6f, 241.8f, 250.3f};

    struct Mem { uint32_t hz; uint8_t w; uint8_t ct; uint8_t pad[2]; };     // ct: CTCSS 0 = bez, 1-38 (dawne pad[0])

    // ------------------------------------------------------------------ ustawienia (NVS "r70")

    uint32_t        freqHz  = 433500000UL;
    uint8_t         wIdx    = 1;
    int8_t          pwrDbm  = 10;
    int16_t         sqDbm   = -96;                          // prog blokady szumow (RSSI na zboczu), -130 = otwarta
    uint8_t         vol     = 6;                            // 0-10
    uint8_t         stIdx   = 4;                            // krok strojenia ST_HZ (domyslnie 12,5 kHz), NVS "st"
    uint8_t         micLvl  = 5;                            // 18.11: czulosc mikrofonu 1-10 (uzytkownik: "czulosc mikrofonu
                                                            // na 1 jest zbyt duza" - wczesniej stala = dzisiejsze 10)
    uint8_t         ctIdx   = 0;                            // CTCSS: 0 = wyl., 1-38 = ton CT_HZ[ctIdx - 1] (kod PMR)
    Mem             mem[MEM_N];
    int16_t         memIdx  = -1;                           // strojenie z listy (PMR 0-15, M 16-35), -1 = recznie
    bool            loaded  = false;

    // ------------------------------------------------------------------ stan

    bool            active  = false;
    bool            startReq = false;                       // 18.11: enter() zglasza, start() w nastepnym obiegu petli
    uint32_t        enterMs  = 0;
    enum Scr : uint8_t { SCR_MAIN, SCR_MEM, SCR_FREQ, SCR_INFO };
    Scr             screen  = SCR_MAIN;
    bool textEntry() { return screen == SCR_FREQ; }                                // 29.11: Kulka "tylko pisanie"
    int             memSel  = 0;
    String          freqBuf;
    String          msg;
    uint32_t        msgMs   = 0;
    uint32_t        lastMeterMs = 0;
    bool            dirty   = true;

    enum Mode : uint8_t { M_IDLE, M_RX, M_TX };
    volatile Mode   mode    = M_IDLE;                       // zadany przez petle glowna
    volatile Mode   engMode = M_IDLE;                       // wykonywany w zadaniu
    volatile bool   engQuit = false;
    volatile bool   engDone = true;
    volatile bool   retune  = false;
    volatile bool   retuneSoft = false;             // 21.11: krok Dopplera satelity - bez zerowania toru i AFC (jak AFC)
    bool            afcKeep = false;                // rxRadio: AFC przesuniete o krok zamiast od zera
    volatile bool   uiWants = false;                        // petla glowna czeka na szyne (ekran)
    TaskHandle_t    engTask = nullptr;
    SemaphoreHandle_t bus   = nullptr;
    volatile float  volG    = 3840.0f;
    // 19.11: x2 (+6 dB). Przy 10 mowa ~RMS 2400 = ok. 14 dB ciszej niz GLOS przy 10; szczyty pilnuje ogranicznik nizej
    const float     VOL_K   = 640.0f;                       // wzmocnienie na stopien glosnosci (0-10)
    const float     LIM_T   = 28000.0f;

    // 19.11 OGRANICZNIK GLOSNIKA Z WYPRZEDZENIEM zamiast kolana 20000 (1:3,3, ksztalt fali zgniatany): obie sciezki
    // fonii maja linie 3 ms (48 probek 16 kHz) - potrzebne wzmocnienie liczone z fonii NIEOPOZNIONEJ, najmniejsze
    // trzymane 48 probek (az szczyt przejdzie przez linie), w dol ~0,6 ms, w gore ~40 ms. Glosne stacje (nadmierna
    // dewiacja) bez znieksztalcen; zwykla mowa przy 10 ponizej progu.
    struct SpkLim {
        float need = 1.0f, g = 1.0f;
        int   hold = 0;
        void reset() { need = 1.0f; g = 1.0f; hold = 0; }
        inline float run(float aheadAbs, float delayed) {
            const float nd = aheadAbs > LIM_T ? LIM_T / aheadAbs : 1.0f;
            if (nd <= need) { need = nd; hold = 48; }
            else if (hold > 0) hold--;
            else need = nd;
            g += (need - g) * (need < g ? 0.3f : 0.0015f);
            float o = delayed * g;
            if (o > 32000.0f) o = 32000.0f;
            else if (o < -32000.0f) o = -32000.0f;
            return o;
        }
    };

    volatile float    rssiMean = -130.0f;
    volatile bool     sqOpen   = false;
    volatile uint32_t nChunks = 0, nGaps = 0, nGapSamples = 0, nI2sDrop = 0;
    volatile uint32_t txUpd = 0, txLate = 0, txStartMs = 0, micUnder = 0;
    volatile bool     txTimedOut = false;
    volatile uint32_t stBusWaitMax = 0, stLateIn = 0, stLateInMax = 0, stBusyN = 0, stBusyMax = 0;
    volatile uint32_t stBusyTo = 0;                 // 21.11: BUSY ponad 10 ms (uklad nie odpowiada - np. 2 m poza specyfikacja)
    volatile uint32_t stGap[4] = {0, 0, 0, 0};
    volatile uint32_t uiPushTry = 0, uiPushOk = 0;
    volatile uint32_t stPieces = 0, stPieceMax = 0, stMissEv = 0, stPieceSum = 0, stProcMax = 0, stProcSum = 0, stProcN = 0;
    const int         PW = 20;                      // kawalek wiersza ekranu (piksele) wysylany miedzy probkami RSSI
    const int32_t     PIECE_Q = 4 * 15;             // ... gdy do nastepnej probki zostalo >= 15 us (spoznienie o kilka
                                                    // us bez znaczenia: RSSI odswiezane co ~72 us)
    volatile int16_t  stripY = -1, stripEnd = 0;    // wiersze ekranu wysylane przez zadanie radia (po 1 na porcje)
    volatile int16_t  stripX0 = 0, stripX1 = 320;   // 18.11: kolumny (prostokat) - przy nadawaniu SSTV liczy sie kazdy kawalek
    volatile int16_t  sendRow = -1;                 // wiersz wlasnie wysylany kawalkami (-1 = nic)
    portMUX_TYPE      stripMux = portMUX_INITIALIZER_UNLOCKED;
    // 18.11 (uzytkownik: "jak sie naciska ... zmienia moc czy mic gain, to suwak dBm szwankuje"): zmiana ustawienia
    // przerysowywala CALY bufor (clear + wszystko), a zadanie radia w tym czasie wysylalo z niego wiersze S-metra =
    // na ekran szly czarne / niedorysowane kawalki. Teraz kazdy obszar czysci i rysuje tylko swoje wiersze.
    enum : uint8_t { P_LABEL = 1, P_SET = 2, P_CT = 4, P_AFC = 8, P_HELP = 16, P_FREQ = 32 };
    uint8_t           partMask = 0;                 // obszary do przerysowania i wyslania (petla glowna)
    bool              partial  = false;

    void partialArea(uint8_t m) {
        partMask |= m;
        partial = true;
    }

    void requestRect(int x0, int x1, int y0, int y1) {  // prostokat bufora ekranu do wyslania bez luki w fonii
        g_framePushN = g_framePushN + 1;        // 22.11: strona WWW - ekran zmieniony (silnik wysle wiersze)
        if (x0 < 0) x0 = 0;
        if (x1 > 320) x1 = 320;
        if (x1 <= x0 || y1 <= y0) return;
        portENTER_CRITICAL(&stripMux);
        if (stripY < 0) {
            stripY = (int16_t)y0;
            stripEnd = (int16_t)y1;
            stripX0 = (int16_t)x0;
            stripX1 = (int16_t)x1;
        } else {
            if (y0 < stripY) stripY = (int16_t)y0;
            if (y1 > stripEnd) stripEnd = (int16_t)y1;
            if (x0 < stripX0) stripX0 = (int16_t)x0;
            if (x1 > stripX1) stripX1 = (int16_t)x1;
        }
        portEXIT_CRITICAL(&stripMux);
    }

    void requestRows(int y0, int y1) {              // wiersze bufora ekranu do wyslania bez luki w fonii
        requestRect(0, 320, y0, y1);
    }

    // 18.11 nadawanie SSTV: kolejka prostokatow (kazdy osobno, kilka ms) - suma wszystkich zmian w jeden duzy prostokat
    // szla ~1 s i w tym czasie bufor sie zmienial (uzytkownik: "pasek mial rozne grubosci", odliczanie nie nadazalo)
    struct QRect { int16_t x0, x1, y0, y1; };
    const int         TXQ_N = 16;
    QRect             txQ[TXQ_N];
    volatile uint8_t  txQH = 0, txQT = 0;

    void txQueue(int x0, int x1, int y0, int y1) {
        if (x0 < 0) x0 = 0;
        if (x1 > 320) x1 = 320;
        if (y0 < 0) y0 = 0;
        if (y1 > 240) y1 = 240;
        if (x1 <= x0 || y1 <= y0) return;
        portENTER_CRITICAL(&stripMux);
        const uint8_t n = (uint8_t)((txQH + 1) % TXQ_N);
        if (n != txQT) {
            txQ[txQH] = {(int16_t)x0, (int16_t)x1, (int16_t)y0, (int16_t)y1};
            txQH = n;
        } else {                                    // pelna: dolacz do ostatniego (rzadkie)
            QRect& q = txQ[(txQH + TXQ_N - 1) % TXQ_N];
            if (x0 < q.x0) q.x0 = (int16_t)x0;
            if (x1 > q.x1) q.x1 = (int16_t)x1;
            if (y0 < q.y0) q.y0 = (int16_t)y0;
            if (y1 > q.y1) q.y1 = (int16_t)y1;
        }
        portEXIT_CRITICAL(&stripMux);
    }
    volatile bool     recRaw = false;               // nagranie surowego RSSI (32 kHz, bajty) zamiast fonii
    volatile uint8_t  rssiAvg = 0;                  // 0x089B
    volatile bool     meterOn = true;               // test: S-metr na ekranie (male luki od wysylki wierszy)
    volatile bool     rxBoost = true;               // test: wzmocniony tryb odbiornika
    float             bwOver = 0;                   // test: inny filtr (kHz) / odstrojenie (Hz) niz z tabeli
    long              offOver = 0;
    uint8_t           wIdxTx = 1;
    bool              spkOn = false;
    bool              micOn = false;

    // test (DEV_DIAG): zrodlo nadawania 0 mikrofon, 1 plik z USB (mu-law 8 kHz), 2 ton 1 kHz; nagranie odbioru
    volatile uint8_t  txSrc = 0;
    uint8_t*          upBuf = nullptr;
    uint32_t          upLen = 0, upErr = 0;
    const uint32_t    UP_MAX = 60UL * 8000UL;
    int16_t*          recBuf = nullptr;
    uint32_t          recAlloc = 0;
    volatile uint32_t recLen = 0, recCap = 0;
    volatile bool     recOn = false;

    volatile char     joyQ[8];
    volatile uint8_t  joyH = 0, joyT = 0;

    // 18.11: SSTV (sstv_utils) korzysta z silnika radia bez ekranu i klawiszy Radio70 ("ext"): odczep fonii odbioru
    // (16 kHz) do pierscienia, generator probek nadawania, mikrofon czytany w osobnym zadaniu. W trybie ext: blokada szumow
    // otwarta, bez ekspandera i bez prob drugiej strony LO (kazda probka fonii = 1/16000 s - dekoder SSTV liczy czas probkami).
    volatile bool     extOn  = false;
    volatile bool     extTap = false;
    uint8_t           extSrc = 0;                   // 0 = odbiornik, 1 = mikrofon
    const uint32_t    TAP_N  = 16384;               // ~1 s przy 16 kHz (PSRAM)
    int16_t*          tapBuf = nullptr;
    volatile uint32_t tapW = 0, tapR = 0, tapOver = 0;
    float           (*extGen)(void*) = nullptr;     // generator nadawania: probka audio -1..1 przy 16 kHz, NAN = koniec
    void*             extCtx = nullptr;
    volatile bool     extGenEnd = false;
    uint32_t          bkF = 0;                      // ustawienia Radio70 na czas SSTV (SSTV ma wlasna czestotliwosc i moc)
    uint8_t           bkW = 1, bkV = 6, bkCt = 0;
    int8_t            bkP = 10;
    int16_t           bkSq = -96;
    bool              bkSide = true;
    volatile bool     micTaskRun = false, micTaskDone = true;
    volatile int16_t  extSqDbm = -130;              // blokada szumow SSTV (-130 = otwarta)

    // 18.11 wieczor (uzytkownik: "odbior szumi / syczy, znieksztalcony", "t deck kiepsko odbiera"): szum odbioru na zboczu
    // filtra jest prawie staly (szum fazowy syntezera SX1262) i slychac go tez POD mowa - ekspander dziala tylko w przerwach.
    // Widmowa redukcja szumu: STFT 256 (16 ms) co 128 probek, okno sqrt-Hanna, szum = minimum wygladzonej mocy w kazdym
    // pasmie (w gore ~3 dB/s), wzmocnienie Wienera z decyzja kierowana (Ephraim-Malah: malo "muzycznego" szumu), najwyzej
    // -18 dB. Liczy zadanie "r70nr" na rdzeniu 1 (rdzen 0 probkuje RSSI bez przerw) i ono pisze do glosnika. Wejscie NR
    // bez ekspandera (ekspander zanizalby szum w przerwach = za slabe odejmowanie pod mowa). Klawisz N, NVS "nr".
    volatile bool     nrOn = true;
    const int         NR_N = 256, NR_H = 128, NR_RING = 4096;
    float*            nrRing = nullptr;
    volatile uint32_t nrW = 0, nrR = 0;
    volatile uint8_t  nrHopLive[NR_RING / NR_H];    // 19.11: bit 0 = porcja 128 probek z bramka w pelni otwarta (ocena
    bool              nrHopDead = false;            // szumu), bit 1 = w porcji blokada zamknieta (wyjscie NR wygaszane)
    bool              nrHopClosed = false;
    volatile bool     nrRun = false, nrDone = true, nrActive = false;
    TaskHandle_t      nrTask = nullptr;
    volatile bool     recPost = false;              // #R70RECN: nagranie testowe PO redukcji szumu
    volatile bool     recPreExp = false;            // 19.11 #R70RECM: po NR, przed ekspanderem (diagnoza)
    volatile bool     recSpk = false;               // 19.11 #R70RECS: wyjscie na glosnik (glosnosc + ogranicznik)
    volatile uint32_t stNrFrames = 0, stNrMaxUs = 0, stNrDrop = 0;
    volatile float    stXgMax = 0, stVMax = 0, stOutMax = 0, stDdMax = 0;  // 19.11 diagnoza ekspandera za NR
    volatile uint32_t stLoud = 0;                   // 19.11: probki glosnika > 16000 (sciezka NR)
    volatile float    stLimMin = 1.0f;              // 19.11: najmniejsze wzmocnienie ogranicznika (sciezka NR)
    volatile uint32_t stNan = 0;
    volatile float    rxU = 0.0f, rxULast = 0.0f;   // fonia przed glosnoscia i ekspanderem (wejscie NR)

    uint32_t        (*extQuiet)(void*) = nullptr;   // generator: ile us zostalo stalego tonu (0 = piksele) - kawalki ekranu
    volatile uint32_t stTxPieces = 0;
    volatile uint32_t beepN = 0, beepPh = 0, beepInc = 0;  // sygnal przez glosnik silnika (SSTV: koniec obrazu / nadawania)

    inline void tapPut(int16_t v) {                 // jeden pisarz (zadanie), jeden czytelnik (petla glowna)
        const uint32_t w = tapW;
        if (w - tapR >= TAP_N) {
            tapOver++;
            return;
        }
        tapBuf[w & (TAP_N - 1)] = v;
        __sync_synchronize();
        tapW = w + 1;
    }

    // ------------------------------------------------------------------ pomocnicze

    bool engineStart();
    void engineStop();

    uint32_t frfOf(uint32_t hz) {
        return (uint32_t)(((uint64_t)hz << 25) / 32000000ULL);
    }

    uint32_t pmrHz(int i) {
        return 446006250UL + (uint32_t)i * 12500UL;
    }

    String mhz(uint32_t hz) {
        char b[16];
        snprintf(b, sizeof(b), "%u.%05u", (unsigned)(hz / 1000000UL), (unsigned)((hz % 1000000UL) / 10UL));
        return String(b);
    }

    String ctStr(int k) {                           // 1-38 -> "88,5"
        char b[24];
        const int v = (int)lroundf(CT_HZ[(k - 1) % CT_N] * 10.0f);
        snprintf(b, sizeof(b), "%d,%d", v / 10, v % 10);
        return String(b);
    }

    String memName(int k) {
        return k < PMR_N ? "PMR " + String(k + 1) : "M" + String(k - PMR_N + 1);
    }

    bool memGet(int k, uint32_t& hz, uint8_t& w) {
        if (k < 0) return false;
        if (k < PMR_N) {
            hz = pmrHz(k);
            w  = 1;
            return true;
        }
        if (k >= PMR_N + MEM_N || mem[k - PMR_N].hz == 0) return false;
        hz = mem[k - PMR_N].hz;
        w  = mem[k - PMR_N].w % W_N;
        return true;
    }

    void note(const String& s) {
        msg   = s;
        msgMs = millis();
        dirty = true;
    }

    bool     bgOn = false;                          // 21.11: dekoder APRS w tle (odczep 16 kHz jak dla SSTV)
    uint32_t bgSeen = 0;

    void loadSettings() {
        memset(mem, 0, sizeof(mem));
        Preferences p;
        if (!p.begin("r70", true)) return;
        freqHz = p.getUInt("f", 433500000UL);
        wIdx   = p.getUChar("w", 1) % W_N;
        pwrDbm = p.getChar("p", 10);
        sqDbm  = p.getShort("sq2", -96);         // 17.11: int16 (stary klucz "sq" int8 przepelnial sie przy -130)
        vol    = p.getUChar("v", 6);
        micLvl = p.getUChar("mk", 5);
        stIdx  = p.getUChar("st", 4);
        nrOn   = p.getBool("nr", true);
        ctIdx  = p.getUChar("ct", 0);
        memIdx = p.getShort("mi", -1);
        if (p.getBytes("mem", mem, sizeof(mem)) != sizeof(mem)) memset(mem, 0, sizeof(mem));
        p.end();
        if (freqHz < F_MIN || freqHz > F_MAX) freqHz = 433500000UL;
        if (pwrDbm < -9 || pwrDbm > 22) pwrDbm = 10;
        if (sqDbm < -130 || sqDbm > -40) sqDbm = -96;
        if (vol > 10) vol = 6;
        if (micLvl < 1 || micLvl > 10) micLvl = 5;
        if (stIdx >= ST_N) stIdx = 4;
        if (ctIdx > CT_N) ctIdx = 0;
    }

    void saveSettings() {                           // NVS = zapis flash: oba rdzenie stoja chwile (tylko na zadanie)
        Preferences p;
        if (!p.begin("r70", false)) return;
        p.putUInt("f", freqHz);
        p.putUChar("w", wIdx);
        p.putChar("p", pwrDbm);
        p.putShort("sq2", sqDbm);
        p.putUChar("v", vol);
        p.putUChar("mk", micLvl);
        p.putUChar("st", stIdx);
        p.putBool("nr", nrOn);
        p.putUChar("ct", ctIdx);
        p.putShort("mi", memIdx);
        p.putBytes("mem", mem, sizeof(mem));
        p.end();
    }

    // ------------------------------------------------------------------ SPI radia bez RadioLib (szybko)

    uint32_t divR = 0, divT = 0, divX = 0;          // dzielniki zegara SPI: radio 8 MHz, ekran (SPI_FREQUENCY), nadawanie 16 MHz

    inline void busyWait() {                        // 21.11: BUSY z limitem 10 ms (zwykle us) - bez zawieszenia zadania z szyna
        if (!gpio_get_level((gpio_num_t)RADIO_BUSY_PIN)) return;
        const uint32_t t = micros();
        while (gpio_get_level((gpio_num_t)RADIO_BUSY_PIN))
            if (micros() - t > 10000) {
                stBusyTo++;
                return;
            }
    }

    inline void spiCmd(const uint8_t* tx, uint8_t* rx, int n) {     // zawsze wewnatrz transakcji (bez blokady)
        busyWait();
        GPIO.out_w1tc = (1UL << RADIO_CS_PIN);
        spiTransferBytesNL(SPI.bus(), tx, rx, n);
        GPIO.out_w1ts = (1UL << RADIO_CS_PIN);
    }

    inline void radioBegin() {                      // transakcja radia bez liczenia dzielnika (SPIClass liczy w petli)
        spiTransaction(SPI.bus(), divR, SPI_MODE0, SPI_MSBFIRST);
    }

    inline void radioEnd() {                        // ... i dzielnik ekranu z powrotem (TFT_eSPI nie liczy go od nowa)
        spiEndTransaction(SPI.bus());
        spiSetClockDiv(SPI.bus(), divT);
    }

    // kawalek wiersza ekranu wprost do ST7789 (tryb SPI 3 jak TFT_eSPI dla ST7789): okno 1 wiersz + piksele z bufora
    // sprite (bajty juz zamienione jak w TFT_eSprite = kolejnosc na przewodzie); wolac poza transakcja radia
    inline void tftPiece(const uint16_t* fb, int x, int y, int w) {     // okno 1 wiersz (x .. x+w-1) + RAMWR
        spi_t* s = SPI.bus();
        alignas(4) const uint8_t ca[4] = {(uint8_t)(x >> 8), (uint8_t)x, (uint8_t)((x + w - 1) >> 8), (uint8_t)(x + w - 1)};
        alignas(4) const uint8_t ra[4] = {(uint8_t)(y >> 8), (uint8_t)y, (uint8_t)(y >> 8), (uint8_t)y};
        spiTransaction(s, divT, SPI_MODE3, SPI_MSBFIRST);
        // 18.11 (uzytkownik: "pasek dBm stoi", "moc/SQL/glos zmienia sie dopiero przy nadawaniu"): radio pracuje w
        // trybie 0 (zegar spoczynkowo nisko), ekran w trybie 3 (wysoko). Nowy poziom spoczynkowy zegara pojawia sie
        // na linii dopiero przy pierwszym przesylaniu - przy CS ekranu w dole bylo to dodatkowe zbocze narastajace =
        // dodatkowy bit, caly kawalek przesuniety o 1 bit i odrzucony (bufor dobry, na ekranie stary obraz; pelny
        // obraz szedl dobrze, bo displayRecover() zaczyna od polecen, ktore "zjadaly" to zbocze - jak NOP w ISM).
        // Pusty bajt przy wszystkich CS w gorze ustawia zegar wysoko, dopiero potem CS ekranu w dol.
        spiWriteByteNL(s, 0x00);
        GPIO.out_w1tc = (1UL << TFT_CS);
        GPIO.out_w1tc = (1UL << TFT_DC);
        spiWriteByteNL(s, 0x2A);                    // CASET
        GPIO.out_w1ts = (1UL << TFT_DC);
        spiWriteNL(s, ca, 4);
        GPIO.out_w1tc = (1UL << TFT_DC);
        spiWriteByteNL(s, 0x2B);                    // RASET
        GPIO.out_w1ts = (1UL << TFT_DC);
        spiWriteNL(s, ra, 4);
        GPIO.out_w1tc = (1UL << TFT_DC);
        spiWriteByteNL(s, 0x2C);                    // RAMWR
        GPIO.out_w1ts = (1UL << TFT_DC);
        spiWriteNL(s, fb + y * 320 + x, (uint32_t)w * 2);
        GPIO.out_w1ts = (1UL << TFT_CS);
        spiEndTransaction(s);
    }

    // 18.11 nadawanie SSTV: ekran porcjami miedzy zapisami FRF (32 tys./s). Poprzednio kawalki 20 px (~55 us) zatrzymywaly
    // czestotliwosc nawet na polowe czasu stalych tonow -> VIS nie do odebrania, zerwana synchronizacja (pomiar RSP1B 18.11).
    // Teraz: tryb / zegar SPI wprost rejestrami (bez semafora SPI - transakcja radia trwa), pusty bajt przy wszystkich CS
    // w gorze (zegar spoczynkowo wysoko), okno CASET/RASET/RAMWR raz na prostokat, dalej RAMWRC (0x3C) + do 4 pikseli.
    // Porcja ~5 us, tylko gdy do nastepnego zapisu FRF zostalo >= 12 us (okno: >= 20 us) - czestotliwosc nie stoi.
    inline void fastMode(uint32_t clk, bool mode3) {
        GPSPI2.clock.val = clk;
        GPSPI2.misc.ck_idle_edge = mode3 ? 1 : 0;
        GPSPI2.user.ck_out_edge = 0;
        GPSPI2.cmd.update = 1;
        while (GPSPI2.cmd.update) {}
    }

    inline void fastXfer(const uint8_t* d, int n) {         // 1..64 bajty, szyna i transakcja SPI juz w reku
        uint32_t w[16];
        memcpy(w, d, n);
        GPSPI2.ms_dlen.ms_data_bitlen = n * 8 - 1;
        for (int i = 0; i < (n + 3) / 4; i++) GPSPI2.data_buf[i] = w[i];
        GPSPI2.cmd.update = 1;
        while (GPSPI2.cmd.update) {}
        GPSPI2.cmd.usr = 1;
        while (GPSPI2.cmd.usr) {}
    }

    inline void fastCmd(uint8_t c) {                        // bajt polecenia ST7789 (DC nisko)
        GPIO.out_w1tc = (1UL << TFT_DC);
        fastXfer(&c, 1);
        GPIO.out_w1ts = (1UL << TFT_DC);
    }

    inline uint8_t rssiRaw() {                      // GetRssiInst: RSSI = -wartosc/2 dBm
        if (gpio_get_level((gpio_num_t)RADIO_BUSY_PIN)) {           // pomiar: chip zajety przy odczycie
            const uint32_t t = micros();
            busyWait();
            const uint32_t b = micros() - t;
            stBusyN++;
            if (b > stBusyMax) stBusyMax = b;
        }
        uint8_t tx[3] = {0x15, 0, 0}, rx[3];
        spiCmd(tx, rx, 3);
        return rx[2];
    }

    void writeReg(uint16_t a, uint8_t v) {
        const uint8_t tx[4] = {0x0D, (uint8_t)(a >> 8), (uint8_t)a, v};
        spiCmd(tx, nullptr, 4);
    }

    void readRegs(uint16_t a, uint8_t* out, int n) {    // ReadRegister 0x1D: adres, NOP (status), dane (n <= 512)
        static uint8_t tx[4 + 512], rx[4 + 512];
        memset(tx, 0, 4 + n);
        tx[0] = 0x1D;
        tx[1] = (uint8_t)(a >> 8);
        tx[2] = (uint8_t)a;
        spiCmd(tx, rx, 4 + n);
        memcpy(out, rx + 4, n);
    }

    uint16_t          xA[8];                        // test: rejestry ustawiane po kazdym wejsciu w odbior
    uint8_t           xV[8];
    volatile uint8_t  xN = 0;
    volatile bool     rfSw = true;                  // test: przelacznik antenowy DIO2 w nadawaniu (0 = przeciek, <= 0 dBm)
    volatile bool     agcFrz = false;               // test: automatyka wzmocnienia zamrozona (08A7 bit 0), patrz rxSquelch
    volatile bool     txFs = false;                 // test: nadawanie w trybie syntezy (slaby przeciek do prob czulosci)

    // ------------------------------------------------------------------ filtry

    struct BQ {
        float b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1 = 0, z2 = 0;
        void set(bool high, float fc, float fs, float q) {
            const float w = 6.2831853f * fc / fs, cs = cosf(w), al = sinf(w) / (2.0f * q), a0 = 1.0f + al;
            if (high) {
                b0 = (1.0f + cs) * 0.5f / a0;
                b1 = -(1.0f + cs) / a0;
            } else {
                b0 = (1.0f - cs) * 0.5f / a0;
                b1 = (1.0f - cs) / a0;
            }
            b2 = b0;
            a1 = -2.0f * cs / a0;
            a2 = (1.0f - al) / a0;
            z1 = z2 = 0;
        }
        void notch(float f0, float fs, float q) {   // wycinajacy (RBJ)
            const float w = 6.2831853f * f0 / fs, cs = cosf(w), al = sinf(w) / (2.0f * q), a0 = 1.0f + al;
            b0 = 1.0f / a0;
            b1 = -2.0f * cs / a0;
            b2 = b0;
            a1 = b1;
            a2 = (1.0f - al) / a0;
            z1 = z2 = 0;
        }
        void pass() {
            b0 = 1;
            b1 = b2 = a1 = a2 = 0;
            z1 = z2 = 0;
        }
        inline float run(float x) {
            const float y = b0 * x + z1;
            z1 = b1 * x - a1 * y + z2;
            z2 = b2 * x - a2 * y;
            return y;
        }
    };

    // ------------------------------------------------------------------ glosnik (I2S0, MAX98357A)

    int16_t spkBuf[2 * 128];
    int     spkN = 0;

    bool spkOpen() {
        NOTIFICATION_Utils::speakerWaitFree(600);
        i2s_config_t c = {};
        c.mode                  = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX);
        c.sample_rate           = 16000;
        c.bits_per_sample       = I2S_BITS_PER_SAMPLE_16BIT;
        c.channel_format        = I2S_CHANNEL_FMT_RIGHT_LEFT;
        c.communication_format  = I2S_COMM_FORMAT_STAND_I2S;
        c.intr_alloc_flags      = 0;
        c.dma_buf_count         = 8;
        c.dma_buf_len           = 256;
        c.use_apll              = false;
        c.tx_desc_auto_clear    = true;
        if (i2s_driver_install(SPK_I2S_PORT, &c, 0, nullptr) != ESP_OK) return false;
        i2s_pin_config_t p = {};
        p.mck_io_num    = I2S_PIN_NO_CHANGE;
        p.bck_io_num    = DAC_I2S_BCK;
        p.ws_io_num     = DAC_I2S_WS;
        p.data_out_num  = DAC_I2S_DOUT;
        p.data_in_num   = I2S_PIN_NO_CHANGE;
        if (i2s_set_pin(SPK_I2S_PORT, &p) != ESP_OK) {
            i2s_driver_uninstall(SPK_I2S_PORT);
            return false;
        }
        spkN = 0;
        return true;
    }

    inline void spkPut(int16_t s) {
        spkBuf[2 * spkN]     = s;
        spkBuf[2 * spkN + 1] = s;
        if (++spkN == 128) {
            size_t w = 0;
            i2s_write(SPK_I2S_PORT, spkBuf, sizeof(spkBuf), &w, 0);
            if (w < sizeof(spkBuf)) nI2sDrop++;
            spkN = 0;
        }
    }

    // ------------------------------------------------------------------ mikrofon (ES7210, I2S1, tylko MIC1)

    bool micOpen() {                                // z petli glownej (I2C wspolne z klawiatura)
        if (micOn) return true;
        i2s_config_t c = {};
        c.mode                  = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX);
        c.sample_rate           = 16000;
        c.bits_per_sample       = I2S_BITS_PER_SAMPLE_16BIT;
        c.channel_format        = I2S_CHANNEL_FMT_ALL_LEFT;
        c.communication_format  = I2S_COMM_FORMAT_STAND_I2S;
        c.intr_alloc_flags      = ESP_INTR_FLAG_LEVEL1;
        c.dma_buf_count         = 8;
        c.dma_buf_len           = 128;
        c.use_apll              = false;
        c.tx_desc_auto_clear    = true;
        c.mclk_multiple         = I2S_MCLK_MULTIPLE_256;
        c.bits_per_chan         = I2S_BITS_PER_CHAN_16BIT;
        c.chan_mask             = (i2s_channel_t)(I2S_TDM_ACTIVE_CH0 | I2S_TDM_ACTIVE_CH1);
        if (i2s_driver_install(MIC_I2S_PORT, &c, 0, nullptr) != ESP_OK) return false;
        i2s_pin_config_t p = {};
        p.mck_io_num    = BOARD_ES7210_MCLK;
        p.bck_io_num    = BOARD_ES7210_SCK;
        p.ws_io_num     = BOARD_ES7210_LRCK;
        p.data_in_num   = BOARD_ES7210_DIN;
        p.data_out_num  = I2S_PIN_NO_CHANGE;
        if (i2s_set_pin(MIC_I2S_PORT, &p) != ESP_OK) {
            i2s_driver_uninstall(MIC_I2S_PORT);
            return false;
        }
        i2s_zero_dma_buffer(MIC_I2S_PORT);
        delay(20);                                  // ES7210 konfigurowany przy pracujacych zegarach I2S (jak GLOS)
        audio_hal_codec_config_t cc = {};
        cc.adc_input            = AUDIO_HAL_ADC_INPUT_ALL;
        cc.codec_mode           = AUDIO_HAL_CODEC_MODE_ENCODE;
        cc.i2s_iface.mode       = AUDIO_HAL_MODE_SLAVE;
        cc.i2s_iface.fmt        = AUDIO_HAL_I2S_NORMAL;
        cc.i2s_iface.samples    = AUDIO_HAL_16K_SAMPLES;
        cc.i2s_iface.bits       = AUDIO_HAL_BIT_LENGTH_16BITS;
        if (es7210_adc_init(&Wire, &cc) != ESP_OK) {
            i2s_driver_uninstall(MIC_I2S_PORT);
            return false;
        }
        es7210_adc_config_i2s(cc.codec_mode, &cc.i2s_iface);
        es7210_set_out_mode(0);                     // SDOUT1 = MIC1 (L) / MIC2 (P)
        es7210_adc_set_gain((es7210_input_mics_t)(ES7210_INPUT_MIC1 | ES7210_INPUT_MIC2 | ES7210_INPUT_MIC3 | ES7210_INPUT_MIC4),
                            GAIN_37_5DB);
        es7210_adc_ctrl_state(AUDIO_HAL_CODEC_MODE_ENCODE, AUDIO_HAL_CTRL_START);
        micOn = true;
        return true;
    }

    void micClose() {
        if (!micOn) return;
        es7210_adc_ctrl_state(AUDIO_HAL_CODEC_MODE_ENCODE, AUDIO_HAL_CTRL_STOP);
        i2s_driver_uninstall(MIC_I2S_PORT);
        micOn = false;
    }

    // ------------------------------------------------------------------ odbior: zbocze filtra

    const int         CT_BUF = 1024, CT_WIN = 800;  // CTCSS: probki 2 kHz, okno 0,4 s (rozdzielczosc 2,5 Hz)
    float             ctBuf[CT_BUF];
    volatile uint32_t ctW = 0;                      // pisze zadanie radia
    volatile bool     ctOk = false;                 // odebrany ton == ustawiony
    volatile uint8_t  ctDet = 0;                    // odebrany ton 1-38 (0 = brak)
    volatile bool     sigOpen = false;              // blokada RSSI otwarta (sygnal jest)
    float             ctRatio = 0;
    volatile float    ctNotchHz = 0;                // ton CTCSS wycinany z fonii (ustawiony albo rozpoznany), 0 = brak
    uint32_t          ctMs = 0;

    struct RxDsp {
        BQ      lp1, lp2, hp, hp2;
        float   dcX = 0, dcY = 0, de = 0, mean = -130.0f, fast = -130.0f, gate = 0, gateT = 0, aud = 0;
        float   lastV = -130.0f;                    // 19.11: ostatnia probka RSSI (dBm) - start toru fonii przy otwarciu
        bool    cut = false;
        int     cutHold = 0, dlp = 0, cutBlock = 0;   // 19.11: cutBlock = porcje bez ponownego otwarcia po zaniku
        float   dl[48];                             // fonia opozniona o 3 ms: wyciszenie ogona wyprzedza stukniecie
        float   xEnv = 0, xNf = 0.03f, xG = 1.0f;   // ekspander: obwiednia, podloga szumu, wzmocnienie
        SpkLim  lim;                                // 19.11: ogranicznik glosnika (sciezka bez NR)
        BQ      n1, n2;                             // wycinanie tonu CTCSS i jego 2. harmonicznej z fonii
        float   nHz = 0;
        int     dec = 0, hang = 0, ctDec = 0;
        BQ      ct1, ct2;
        bool    rsOpen = false;
        int16_t lastOut = 0, lastRec = 0;
        void init() {
            lp1.set(false, 3000.0f, 32000.0f, 0.5412f);     // 3 kHz, Butterworth 4. rzedu
            lp2.set(false, 3000.0f, 32000.0f, 1.3066f);
            hp.set(true, 300.0f, 16000.0f, 0.5412f);         // bez CTCSS i burczenia (4. rzad: ton 88,5 Hz -42 dB)
            hp2.set(true, 300.0f, 16000.0f, 1.3066f);
            dcX = dcY = de = 0;
            mean = fast = -130.0f;
            aud = 0;
            cut = false;
            cutHold = dlp = cutBlock = 0;
            memset(dl, 0, sizeof(dl));
            xEnv = 0;
            xNf = 0.03f;
            xG = 1.0f;
            lim.reset();
            n1.pass();
            n2.pass();
            nHz = 0;
            gate = gateT = 0;
            dec = hang = ctDec = 0;
            ct1.set(false, 300.0f, 16000.0f, 0.5412f);      // CTCSS: ponizej 300 Hz, potem co 8. probka (2 kHz)
            ct2.set(false, 300.0f, 16000.0f, 1.3066f);
            rsOpen = false;
            lastOut = lastRec = 0;
        }
    };
    const float DC_A = 0.99608f;                    // bez skladowej stalej (~20 Hz przy 32 kHz)
    volatile float rxC2 = 0.0f;                     // korekta krzywizny biezacej szerokosci (W_C2, ustawiana w rxRadio)
    volatile float rxAG = 1.0f;                     // wyrownanie glosnosci biezacej szerokosci (W_AG)
    const float DE_B = 0.1111f;                     // deemfaza 1. rzedu 300 Hz przy 16 kHz (nadajniki FM maja preemfaze)
    const float DE_G = 3.48f;                       // ... poziom wyrownany na 1 kHz
    volatile bool expOn = true;                     // ekspander (#R70EXP 0/1)

    volatile bool tapNoGate = false;                // 21.11: odczep bez blokady (dekoder APRS 2m slyszy slabe ramki)

    inline bool rxFeed(RxDsp& d, uint8_t raw, int16_t& out) {
        const float v = -0.5f * (float)raw;         // dBm
        d.lastV = v;
        d.mean += (v - d.mean) * 0.0016f;           // srednia ~20 ms: S-metr i blokada szumow
        d.fast += (v - d.fast) * 0.01f;             // ~3 ms (modulacja na zboczu najwyzej +-3 dB)
        if (d.gateT > 0.5f && d.fast < d.mean - 20.0f) {    // nosna zniknela (koniec nadawania): cisza od razu, bez
            d.gateT = 0.0f;                                 // ogona szumu i stukniecia; rxSquelch zamyka blokade
            d.gate = 0.0f;
            d.mean = d.fast;
            d.cut = true;
        }
        const float y = DC_A * (d.dcY + v - d.dcX);
        d.dcX = v;
        d.dcY = y;
        const float l = d.lp2.run(d.lp1.run(y + rxC2 * y * y));    // korekta krzywizny zbocza
        if (++d.dec < 2) return false;              // 32 -> 16 kHz
        d.dec = 0;
        const float cs = d.ct2.run(d.ct1.run(l));   // CTCSS
        if (++d.ctDec >= 8) {
            d.ctDec = 0;
            ctBuf[ctW & (CT_BUF - 1)] = cs;
            ctW = ctW + 1;
        }
        const float h = d.n2.run(d.n1.run(d.hp2.run(d.hp.run(l))));    // bez tonu CTCSS (dekoder bierze sygnal wyzej)
        d.de += (h - d.de) * DE_B;
        // 18.11 ekspander: szum odbioru na zboczu (staly, ~-31 dB wzgl. glosnej mowy; pomiar wzgledem RSP1B) cichnie
        // w przerwach o 7-9 dB, mowa bez zmian. Obwiednia z nieopoznionej fonii = 3 ms wyprzedzenia (poczatki slow
        // nieobciete); prog 9,5 dB nad podloga (minimum obwiedni: szybko w dol, ~3 dB/s w gore), ponizej 1:3, najwyzej -20 dB
        // (pomiar wzgledem RSP1B: przerwy -7,5 dB, blad w mowie +0,6 dB, SDR 12,1 -> 13,1 dB).
        if (expOn && !extOn) {                      // SSTV: bez ekspandera (staly poziom tonow)
            const float ax = fabsf(d.de);
            d.xEnv += (ax - d.xEnv) * (ax > d.xEnv ? 0.03f : 0.0015f);
            if (d.gateT < 0.5f) d.xNf = 0.03f;      // blokada zamknieta: podloga od nowa (szum bez nosnej jej nie podbija -
                                                    // mowa od razu po PTT nie bylaby przyciszona do pierwszej przerwy)
            else if (d.xEnv < d.xNf) d.xNf += (d.xEnv - d.xNf) * 0.01f;
            else d.xNf *= 1.00002f;
            const float thr = d.xNf * 3.0f;
            float gt = 1.0f;
            if (d.xEnv < thr) {
                const float q = d.xEnv / thr;
                gt = q * q;
                if (gt < 0.1f) gt = 0.1f;
            }
            d.xG += (gt - d.xG) * (gt > d.xG ? 0.05f : 0.002f);
        } else {
            d.xG = 1.0f;
        }
        const float dd = d.dl[d.dlp];               // 48 probek 16 kHz = 3 ms wczesniej
        d.dl[d.dlp] = d.de;
        if (++d.dlp >= 48) d.dlp = 0;
        d.aud += (fabsf(d.de) - d.aud) * 0.001f;    // srednia |fonia| ~60 ms
        d.gate += (d.gateT - d.gate) * 0.004f;
        rxU = dd * DE_G * rxAG * d.gate;            // wejscie redukcji szumu (bez ekspandera, bez glosnosci)
        float r = dd * DE_G * rxAG * 1200.0f * (tapNoGate ? 1.0f : d.gate) * d.xG;  // nagranie / odczep: stale wzmocnienie
                                                    // (jak glosnosc 6); 21.11 APRS 2m: dekoder bez blokady (SQL tylko glosnik)
        if (r > 30000.0f) r = 30000.0f;
        else if (r < -30000.0f) r = -30000.0f;
        d.lastRec = (int16_t)r;
        const float gk = DE_G * rxAG * volG * d.gate * d.xG;
        const float a = d.lim.run(fabsf(d.de * gk), dd * gk);   // 19.11: ogranicznik z wyprzedzeniem (bylo kolano 20000)
        out = (int16_t)a;
        d.lastOut = out;
        return true;
    }

    inline void nrPush(float u, bool live, bool closed) {   // zadanie radia (rdzen 0) -> zadanie NR (rdzen 1)
        const uint32_t w = nrW;
        if (w - nrR >= (uint32_t)NR_RING) {
            stNrDrop++;
            return;
        }
        nrRing[w & (NR_RING - 1)] = u;
        if (!live) nrHopDead = true;
        if (closed) nrHopClosed = true;
        if (((w + 1) & (NR_H - 1)) == 0) {
            nrHopLive[(w / NR_H) & (NR_RING / NR_H - 1)] = (nrHopDead ? 0 : 1) | (nrHopClosed ? 2 : 0);
            nrHopDead = false;
            nrHopClosed = false;
        }
        __sync_synchronize();
        nrW = w + 1;
        if (((w + 1) & (NR_H - 1)) == 0 && nrTask) xTaskNotifyGive(nrTask);
    }

    float    nrC[NR_N / 2], nrS[NR_N / 2], nrWin[NR_N];
    uint16_t nrRev[NR_N];

    void nrInitTables() {
        for (int k = 0; k < NR_N / 2; k++) {
            nrC[k] = cosf(6.2831853f * k / NR_N);
            nrS[k] = sinf(6.2831853f * k / NR_N);
        }
        for (int n = 0; n < NR_N; n++) {
            nrWin[n] = sqrtf(0.5f - 0.5f * cosf(6.2831853f * n / NR_N));     // sqrt-Hann (okresowe): suma przy 50 % = 1
            int r = 0;
            for (int b = 0; b < 8; b++) if (n & (1 << b)) r |= 1 << (7 - b);
            nrRev[n] = (uint16_t)r;
        }
    }

    void nrFft(float* re, float* im, bool inv) {   // radix-2, N = 256 (odwrotna bez dzielenia przez N)
        for (int n = 0; n < NR_N; n++) {
            const int r = nrRev[n];
            if (r > n) {
                float t = re[n]; re[n] = re[r]; re[r] = t;
                t = im[n]; im[n] = im[r]; im[r] = t;
            }
        }
        for (int len = 2; len <= NR_N; len <<= 1) {
            const int half = len >> 1, step = NR_N / len;
            for (int i = 0; i < NR_N; i += len) {
                for (int j = 0; j < half; j++) {
                    const float wr = nrC[j * step], wi = inv ? nrS[j * step] : -nrS[j * step];
                    const int a = i + j, b = a + half;
                    const float tr = wr * re[b] - wi * im[b], ti = wr * im[b] + wi * re[b];
                    re[b] = re[a] - tr;
                    im[b] = im[a] - ti;
                    re[a] += tr;
                    im[a] += ti;
                }
            }
        }
    }

    struct NrState {
        float in[NR_N], ola[NR_N];
        float S[NR_N / 2 + 1], Nz[NR_N / 2 + 1], Gp[NR_N / 2 + 1], Pp[NR_N / 2 + 1];
        bool  init;
        int   liveFrames;                           // ramki z sygnalem od poczatku relacji (szybkie dochodzenie oceny szumu)
        bool  wasLive;                              // 19.11: poprzednia ramka na zywo (poczatek relacji = szybka faza od nowa)
    };

    void nrFrame(NrState& s, float* out, bool hopLive) {    // 128 nowych probek w s.in[128..255] -> 128 probek wyjscia
        static float re[NR_N], im[NR_N];
        float e = 0;
        for (int n = 0; n < NR_N; n++) {
            re[n] = s.in[n] * nrWin[n];
            im[n] = 0.0f;
            e += s.in[n] * s.in[n];
        }
        // 19.11: ocena szumu tylko przy bramce w pelni otwartej - wygasanie bramki po koncu relacji sciagalo minimum
        // w dol (kolejna relacja bez redukcji); poczatek relacji = szybka faza od nowa (ocena z poprzedniej relacji zostaje)
        const bool live = hopLive && e > 1e-6f;
        nrFft(re, im, false);
        if (live && !s.wasLive) s.liveFrames = 0;
        s.wasLive = live;
        if (live && s.liveFrames < 100000) s.liveFrames++;
        const bool first = live && !s.init;         // ocena szumu od pierwszej ramki Z SYGNALEM (nie od ciszy)
        const float rise = s.liveFrames < 94 ? 1.055f : 1.0055f;     // pierwsze 1,5 s +30 dB/s, potem +3 dB/s
        for (int k = 0; k <= NR_N / 2; k++) {
            const float P = re[k] * re[k] + im[k] * im[k] + 1e-12f;
            if (first) {
                s.S[k] = s.Nz[k] = s.Pp[k] = P;
                s.Gp[k] = 1.0f;
            }
            if (!s.init && !first) {                // 19.11: jeszcze bez oceny szumu (pierwsza relacja, bramka narasta ~50 ms):
                re[k] *= 0.1f;                      // tlumienie jak minimum NR zamiast przepuszczania (bylo slychac
                im[k] *= 0.1f;                      // krotki szum na starcie pierwszej relacji po wejsciu w Radio70)
                if (k > 0 && k < NR_N / 2) {
                    re[NR_N - k] *= 0.1f;
                    im[NR_N - k] *= 0.1f;
                }
                continue;
            }
            s.S[k] = 0.75f * s.S[k] + 0.25f * P;
            if (live) {
                if (s.S[k] < s.Nz[k]) s.Nz[k] = s.S[k];
                else s.Nz[k] *= rise;
            }
            const float N = 1.6f * s.Nz[k] + 1e-12f;   // 19.11: 1,4 -> 1,6 (przerwy -1,1 dB, mowa bez zmian)
            const float post = P / N;
            const float prio = 0.98f * s.Gp[k] * s.Gp[k] * s.Pp[k] / N + 0.02f * (post > 1.0f ? post - 1.0f : 0.0f);
            float G = prio / (1.0f + prio);
            if (G < 0.1f) G = 0.1f;                 // najwyzej -20 dB
            s.Gp[k] = G;
            s.Pp[k] = P;
            re[k] *= G;
            im[k] *= G;
            if (k > 0 && k < NR_N / 2) {
                re[NR_N - k] *= G;
                im[NR_N - k] *= G;
            }
        }
        if (first) s.init = true;
        nrFft(re, im, true);
        for (int n = 0; n < NR_N; n++) s.ola[n] += re[n] * (1.0f / NR_N) * nrWin[n];
        for (int n = 0; n < NR_H; n++) out[n] = s.ola[n];
        memmove(s.ola, s.ola + NR_H, NR_H * sizeof(float));
        memset(s.ola + NR_H, 0, NR_H * sizeof(float));
    }

    int16_t beepMix(int16_t a);

    void nrTaskFn(void*) {                          // rdzen 1: redukcja szumu + glosnik
        static NrState s;
        static float out[NR_H];
        static int16_t pcm[2 * NR_H];
        static float xdl[48];                       // 19.11: ekspander na wyjsciu NR (jak w rxFeed): obwiednia z fonii
        static SpkLim lim;                          // 19.11: ogranicznik glosnika (linia xdl = wyprzedzenie 3 ms)
        memset(&s, 0, sizeof(s));                   // bez opoznienia, wzmocnienie na fonii opoznionej o 3 ms
        memset(xdl, 0, sizeof(xdl));
        lim.reset();
        float xEnv = 0.0f, xNf = 0.03f, xG = 1.0f;
        int xp = 0;
        bool nrWasClosed = false;
        while (nrRun) {
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));
            while (nrRun && nrW - nrR >= (uint32_t)NR_H) {
                const uint32_t t0 = micros();
                memmove(s.in, s.in + NR_H, NR_H * sizeof(float));
                for (int i = 0; i < NR_H; i++) s.in[NR_H + i] = nrRing[(nrR + i) & (NR_RING - 1)];
                const uint8_t hopFl = nrHopLive[(nrR / NR_H) & (NR_RING / NR_H - 1)];
                const bool hopLive = (hopFl & 1) != 0;
                const bool hopClosed = (hopFl & 2) != 0;
                __sync_synchronize();
                nrR += NR_H;
                nrFrame(s, out, hopLive);
                if (!hopLive) xNf = 0.03f;          // 19.11: ekspander za NR - podloga od nowa (jak w zwyklej sciezce)
                for (int i = 0; i < NR_H; i++) {
                    const float v = out[i];
                    if (expOn) {
                        const float ax = fabsf(v);
                        xEnv += (ax - xEnv) * (ax > xEnv ? 0.03f : 0.0015f);
                        if (v == 0.0f && xEnv < 1e-6f) xNf = 0.03f;   // blokada zamknieta (cisza): podloga od nowa
                        else if (xEnv < xNf) xNf += (xEnv - xNf) * 0.01f;
                        else xNf *= 1.00002f;
                        const float thr = xNf * 3.0f;
                        float gt = 1.0f;
                        if (xEnv < thr) {
                            const float q = xEnv / thr;
                            gt = q * q;
                            if (gt < 0.1f) gt = 0.1f;
                        }
                        xG += (gt - xG) * (gt > xG ? 0.05f : 0.002f);
                    } else {
                        xG = 1.0f;
                    }
                    const float dd = xdl[xp];
                    xdl[xp] = v;                    // (wygaszanie przy zamknietej blokadzie nizej)
                    if (++xp >= 48) xp = 0;
                    out[i] = dd * xG;
                    // 19.11: blokada zamknieta (koniec relacji) - wyjscie wygaszone w 2 ms i dalej zero. Ogon ramek NR po
                    // ucieciu szumu bramka dawal czasem prazek (Gibbs na krawedzi, do 2,0 przy szumie +-0,35) = trzask
                    if (hopClosed) out[i] *= nrWasClosed ? 0.0f : (i < 32 ? 1.0f - (float)i / 32.0f : 0.0f);
                    if (!(fabsf(out[i]) < 1e30f) || !(fabsf(v) < 1e30f) || !(fabsf(xG) < 1e30f)) stNan++;
                    if (xG > stXgMax) stXgMax = xG;
                    if (fabsf(v) > stVMax) stVMax = fabsf(v);
                    if (fabsf(dd) > stDdMax) stDdMax = fabsf(dd);
                    if (fabsf(out[i]) > stOutMax) stOutMax = fabsf(out[i]);
                    const float a = lim.run(fabsf(v) * xG * volG, out[i] * volG);   // 19.11: ogranicznik (bylo kolano)
                    if (a < -16000.0f || a > 16000.0f) stLoud++;
                    if (lim.g < stLimMin) stLimMin = lim.g;
                    const int16_t pv = beepMix((int16_t)a);
                    pcm[2 * i] = pv;
                    pcm[2 * i + 1] = pv;
                    if (recPost && recOn && !recRaw) {
                        float r = recSpk ? a : (recPreExp ? v : out[i]) * 1200.0f;
                        if (r > 30000.0f) r = 30000.0f;
                        else if (r < -30000.0f) r = -30000.0f;
                        if (recLen < recCap) recBuf[recLen++] = (int16_t)r;
                        else recOn = false;
                    }
                }
                nrWasClosed = hopClosed;
                size_t w = 0;
                i2s_write(SPK_I2S_PORT, pcm, sizeof(pcm), &w, pdMS_TO_TICKS(30));
                const uint32_t dt = micros() - t0;
                stNrFrames++;
                if (dt > stNrMaxUs) stNrMaxUs = dt;
            }
        }
        nrDone = true;
        vTaskDelete(nullptr);
    }

    void nrStart() {                                // z zadania radia (po otwarciu glosnika)
        // 30.11 (uzytkownik: "w trybie radio 70 panel www nie dzialal"): pierscien 16 KB w PSRAM (byl w RAM wewnetrznym).
        // Silnik + WiFi strony zostawialy ~10 KB, przy ruchu WiFi minimum 0,8 KB = stos sieci martwy do restartu WiFi.
        // Zapis: silnik (rdzen 0), odczyt: zadanie NR (rdzen 1); S3 = wspolna pamiec podreczna PSRAM, bariera w nrPush.
        if (!nrRing) nrRing = (float*)heap_caps_malloc(NR_RING * sizeof(float), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!nrRing) nrRing = (float*)heap_caps_malloc(NR_RING * sizeof(float), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        if (!nrRing) return;
        static bool tab = false;
        if (!tab) {
            nrInitTables();
            tab = true;
        }
        nrW = nrR = 0;
        nrHopDead = false;
        nrHopClosed = false;
        memset((void*)nrHopLive, 0, sizeof(nrHopLive));
        nrRun = true;
        nrDone = false;
        if (xTaskCreatePinnedToCore(nrTaskFn, "r70nr", 4096, nullptr, 2, &nrTask, 1) != pdPASS) {
            nrRun = false;
            nrDone = true;
            nrTask = nullptr;
            return;
        }
        nrActive = true;
    }

    void nrStop() {
        nrActive = false;
        if (!nrTask) return;
        nrRun = false;
        xTaskNotifyGive(nrTask);
        const uint32_t t0 = millis();
        while (!nrDone && millis() - t0 < 300) vTaskDelay(1);
        nrTask = nullptr;
        if (nrDone && nrRing) {                     // 20.11: 16 KB RAM wewnetrznej z powrotem (GLOS potrzebuje 24 KB w jednym
            heap_caps_free(nrRing);                 // kawalku na stos zadania; zostawal na stale po pierwszym Radio70)
            nrRing = nullptr;
        }
    }

    inline int16_t beepMix(int16_t a) {             // 18.11: ton zamiast fonii (sygnal SSTV), ~30 % pelnej skali
        if (!beepN) return a;
        beepN--;
        beepPh += beepInc;
        return (int16_t)(9000.0f * sinf((float)beepPh * (6.2831853f / 4294967296.0f)));
    }

    inline void rxOut(RxDsp& d, uint8_t raw) {
        int16_t a;
        if (!rxFeed(d, raw, a)) return;
        if (nrOn && nrActive && !extOn) nrPush(rxU, d.gateT > 0.5f && d.gate > 0.95f, d.gateT < 0.5f);   // NR (rdzen 1); SSTV bez NR
        else if (spkOn) spkPut(beepMix(a));
        rxULast = rxU;
        if (extTap) tapPut(d.lastRec);
        if (recOn && !recRaw && !recPost) {
            if (recLen < recCap) recBuf[recLen++] = d.lastRec;
            else recOn = false;
        }
    }

    void rxHold(RxDsp& d, int miss) {               // luka (szyna u ekranu): ostatnia probka fonii, bez filtrow
        const int n = (miss + d.dec) / 2;
        d.dec = (miss + d.dec) & 1;
        for (int k = 0; k < n; k++) {
            // 19.11: do NR wygaszenie do zera w 2 ms zamiast trzymania ostatniej probki (stala skladowa przez 25 ms dawala
            // "pykniecie" przy probie strony / AFC; po luce i tak fonia wchodzi lagodnie od zera)
            if (nrOn && nrActive && !extOn) nrPush(k < 32 ? rxULast * (1.0f - (float)k / 32.0f) : 0.0f, false, false);
            else if (spkOn) spkPut(beepMix(d.lastOut));
            if (extTap) tapPut(d.lastRec);
            if (recOn && !recRaw && !recPost) {
                if (recLen < recCap) recBuf[recLen++] = d.lastRec;
                else recOn = false;
            }
        }
    }

    volatile uint32_t stRearm = 0, stCut = 0, stAgcFix = 0, stOpenReset = 0;
    volatile uint8_t  agcStep = 12;
    volatile int8_t   side = -1;                    // -1: LO = f - odstrojenie, +1: LO = f + odstrojenie
    volatile bool     autoSide = true;              // automatyczny wybor strony (sasiedni kanal w pasmie filtra)
    volatile float    audSilent = 0.08f;            // prog "bez fonii" (srednia |fonia| w dB; pomiar: nosna 0,02-0,03,
                                                    // CTCSS w ciszy 0,05, przerwy w mowie 0,02-0,05, mowa do 0,7)
    volatile uint32_t stSideSw = 0, stProbe = 0;
    volatile float    stProbeCur = 0, stProbeOther = 0, audNow = 0;

    volatile bool     afcOn = true;                 // 19.11: DOMYSLNIE WL. - nadajnik odstrojony o > 650 Hz wpychal IF w strefe
                                                    // prazkow m=1 (gwizd, dwa tony cicho 12,6 dB); z AFC 19,6-20,9 dB.
                                                    // AFC: dostrojenie do nadajnika (pomiar obu stron filtra); 18.11 przy
                                                    // filtrze 39/24,5 bez zysku (nadajnik +-1,5 kHz: 25-26 dB i tak) - test
    volatile int32_t  afcHz = 0;                    // poprawka odbiornika (Hz): + = nadajnik wyzej
    volatile bool     afcReq = false;
    volatile uint32_t stAfc = 0, stAfcSkip = 0, stAfcSmall = 0, stAfcNoQuiet = 0;
    volatile float    stAfcD = 0, stAfcCur = 0, stAfcOther = 0;
    volatile uint16_t afcNoCar = 1000;              // porcje bez nosnej (pojawienie sie nosnej po >= 200 ms = pomiar AFC)

    volatile bool     strongOn = false;             // 21.11 APRS 2m: silna nosna - punkt pracy dalej na zboczu
    volatile uint32_t stStrong = 0, stStrongFrz = 0;
    volatile int32_t  strongAdd = 10000;            // Hz dalej od pasma przepustowego (#R70STR; 6 kHz nie wystarczalo)
    volatile float    strongOnDbm = -62.0f, strongOffDbm = -100.0f;
    volatile bool     strongFrz = true;             // ARW zamrozona na czas silnej nosnej (bez przelaczen w rytm tonow)
    volatile bool     strongFrzReq = false, strongUnfrzReq = false;
    uint8_t           strongFrzIn = 0;
    float             strongPk = -200.0f;           // szczyt sredniej po ustaleniu (koniec nadawania = spadek o 20 dB)
    uint16_t          strongT = 0;                  // porcje 8 ms od wlaczenia (twardy limit 5 s)
    uint8_t           agcReg08A7 = 0;               // wartosc domyslna rejestru ARW (czytana raz, poza petla odbioru)
    bool              agcRegRead = false;

    inline uint32_t loHz() {                        // czestotliwosc odbiornika (kanal na zboczu filtra)
        const int32_t off = (int32_t)(offOver > 0 ? (uint32_t)offOver : W_OFF[wIdx]) + (strongOn ? strongAdd : 0);
        return (uint32_t)((int32_t)freqHz + afcHz + (int32_t)side * off);
    }

    void rxSquelch(RxDsp& d) {                      // co porcje (8 ms)
        const float adj = W_SQADJ[wIdx];
        rssiMean = d.mean - adj;
        static uint16_t afcArm = 0;                 // 19.11: porcje od pojawienia sie nosnej (0 = nie czeka)
        if (d.mean > W_NOISE[wIdx] + 15.0f) {       // AFC: nosna pojawila sie po >= 200 ms przerwy
            if (afcNoCar >= 25) afcArm = 1;
            afcNoCar = 0;
        } else if (d.mean < W_NOISE[wIdx] + 10.0f && afcNoCar < 60000) {
            afcNoCar++;
            afcArm = 0;
        }
        // 19.11: pomiar AFC dopiero w ciszy (sama nosna, fonia < progu "bez fonii"), >= 48 ms po pojawieniu sie nosnej
        // (stan nieustalony filtra skladowej stalej), najdalej 2 s - z modulacja roznica obu stron byla przeklamana
        // (test ciagly z tonami od poczatku: poprawka skakala -780..+320 Hz)
        if (afcArm) {
            if (afcArm >= 6 && d.aud < audSilent) {
                afcReq = true;
                afcArm = 0;
            } else if (++afcArm > 250) {
                afcArm = 0;
                stAfcNoQuiet++;
            }
        }
        // automatyka wzmocnienia zamrozona na pelnym (po setRx); bardzo silny sygnal (~-30 dBm) zbija ja na najnizsze i tak
        // zostaje -> ponowne uzbrojenie (wejscie w odbior) 200 ms po zamknieciu blokady szumow albo po 1 s ciszy (< -95 dBm)
        // po sygnale (> -85 dBm) przy otwartej blokadzie; w ciszy, wiec przerwa nieslyszalna
        static bool     wasOpen = false, quietArm = false;
        static uint16_t rearmIn = 0, quietN = 0;
        if (agcFrz) {
            if (wasOpen && !d.rsOpen) rearmIn = 25;
            if (rearmIn && --rearmIn == 0 && !d.rsOpen) {
                retune = true;
                stRearm++;
            }
            if (d.mean > -85.0f) {
                quietArm = true;
                quietN = 0;
            } else if (quietArm && d.mean < -95.0f && ++quietN > 125) {
                quietArm = false;
                quietN = 0;
                retune = true;
                stRearm++;
            }
        }
        wasOpen = d.rsOpen;
        if (d.cut) {                                // koniec nadawania wykryty w obrobce probek
            d.cut = false;
            d.rsOpen = false;
            d.hang = 0;
            d.cutHold = 25;                         // 200 ms: otwarcie tylko gdy szybka srednia wroci nad prog
            d.cutBlock = 3;                         // 19.11: 24 ms bez otwarcia (szybka srednia jeszcze opada)
            stCut++;
        }
        const int   sq  = extOn ? extSqDbm : sqDbm;   // SSTV: wlasny prog (uzytkownik 18.11: "na sstv tez squelch")
        const float lvl = (d.cutHold ? d.fast : d.mean) - adj;
        if (d.cutHold) d.cutHold--;
        if (d.cutBlock) {
            d.cutBlock--;
            d.rsOpen = false;
            d.hang = 0;
        } else if (sq <= -130) {
            d.rsOpen = true;
            d.hang   = 0;
        } else if (lvl > sq + 1.5f) {
            d.rsOpen = true;
            d.hang   = 12;                          // ~100 ms podtrzymania (krotszy szum na koncu)
        } else if (lvl < sq - 1.5f) {
            if (d.hang > 0) d.hang--;
            else d.rsOpen = false;
        }
        sigOpen = d.rsOpen;
        // 21.11 (APRS 2m, odczep bez blokady): bardzo silny nadajnik (np. domowy -44 dBm, +-5 kHz) wchodzil wierzcholkami w
        // pasmo przepustowe (plaskie), AGC przelaczalo sie co okres tonu - fonia z harmonicznymi, ramki nie przechodzily.
        // Silna nosna = punkt pracy 6 kHz dalej na zboczu (miekko, w czasie flag na poczatku ramki); koniec = z powrotem.
        if (tapNoGate) {
            if (!strongOn && d.mean > strongOnDbm) {
                strongOn = true;
                stStrong++;
                retuneSoft = true;
                retune = true;
                strongFrzIn = strongFrz ? 3 : 0;    // 21.11: ~24 ms po przestrojeniu ARW ustalona na szczytach -> zamrozenie
                strongT = 0;
                strongPk = -200.0f;
            } else if (strongOn && (d.mean < strongOffDbm || (strongT > 12 && d.mean < strongPk - 20.0f) || strongT > 625)) {
                // koniec: ponizej progu, spadek 20 dB od szczytu (przy zamrozonej ARW tlo bywa wyzej niz -100) albo 5 s
                strongOn = false;
                strongFrzIn = 0;
                if (strongFrz) {                    // odmrozenie + pelne strojenie (ARW od nowa, czula na slabe)
                    strongUnfrzReq = true;
                    retuneSoft = false;
                } else {
                    retuneSoft = true;
                }
                retune = true;
            }
            if (strongFrzIn && --strongFrzIn == 0 && strongOn) strongFrzReq = true;
            if (strongOn) {
                if (strongT < 60000) strongT++;
                if (strongT == 12) strongPk = d.mean;           // 100 ms po przestrojeniu (srednia ustalona)
                else if (strongT > 12 && d.mean > strongPk) strongPk = d.mean;
            }
        } else if (strongOn) {
            strongOn = false;
            strongFrzIn = 0;
            if (strongFrz) strongUnfrzReq = true;
            retune = true;
        }
        const bool open = d.rsOpen && (ctIdx == 0 || ctOk);     // blokada tonowa CTCSS jak w PMR
        if (open && d.gateT < 0.5f && !tapNoGate) { // 19.11: otwarcie blokady = tor fonii od nowa. Skok RSSI przy pojawieniu
            d.dcX = d.lastV;                        // sie nosnej (~47 dB) szedl przez filtr skladowej stalej i filtry fonii,
            d.dcY = 0.0f;                           // a bramka zdazyla sie czesciowo otworzyc: trzask na poczatku kazdej
            d.lp1.z1 = d.lp1.z2 = d.lp2.z1 = d.lp2.z2 = 0.0f;  // relacji (z NR do ~6000 przy tle 1-2, bez NR ~2500/250)
            d.hp.z1 = d.hp.z2 = d.hp2.z1 = d.hp2.z2 = 0.0f;
            d.n1.z1 = d.n1.z2 = d.n2.z1 = d.n2.z2 = 0.0f;
            d.ct1.z1 = d.ct1.z2 = d.ct2.z1 = d.ct2.z2 = 0.0f;
            d.de = 0.0f;
            memset(d.dl, 0, sizeof(d.dl));
            d.gate = 0.0f;
            stOpenReset++;
        }
        d.gateT = open ? 1.0f : 0.0f;
        sqOpen  = open;
    }

    uint8_t calBand = 0;                            // 21.11: kalibracja obrazu: 0 = 70 cm, 1 = 2 m

    void rxRadio() {                                // wolane z szyna SPI w reku
        rxC2 = bwOver > 0 ? 0.0f : W_C2[wIdx];      // przy filtrze testowym (#R70BW) bez korekty
        rxAG = W_AG[wIdx];
        static uint32_t afcF = 0;
        static uint8_t  afcW = 255;
        if (freqHz != afcF || wIdx != afcW) {       // inny kanal / szerokosc: AFC od zera
            if (afcKeep && wIdx == afcW) {          // 21.11: krok Dopplera - poprawka AFC przesunieta o ten krok
                int32_t a = afcHz - (int32_t)(freqHz - afcF);
                if (a > 3000) a = 3000;
                if (a < -3000) a = -3000;
                afcHz = a;
            } else {
                afcHz = 0;
                afcNoCar = 1000;
            }
            afcF = freqHz;
            afcW = wIdx;
        }
        radio.standby();
        const uint8_t band = freqHz < 300000000UL ? 1 : 0;      // 21.11: zmiana pasma (2 m <-> 70 cm) = nowa kalibracja
        if (band != calBand) {
            if (band) radio.calibrateImageRejection(143.0f, 147.0f);
            else radio.calibrateImageRejection(429.0f, 448.0f);
            calBand = band;
        }
        radio.setRxBoostedGainMode(rxBoost);
        radio.setRxBandwidth(bwOver > 0 ? bwOver : W_BW[wIdx]);
        radio.standby(RADIOLIB_SX126X_STANDBY_XOSC);
        radio.setRfFrequency(frfOf(loHz()));        // kanal na zboczu filtra (strona: side)
        radio.setRx(RADIOLIB_SX126X_RX_TIMEOUT_INF);
        delayMicroseconds(300);
        SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
        if (!agcRegRead && !agcFrz) {               // 21.11: domyslna wartosc rejestru ARW (raz; przy strojeniu, nie w petli)
            readRegs(0x08A7, &agcReg08A7, 1);
            agcReg08A7 &= (uint8_t)~0x01;
            agcRegRead = true;
        }
        writeReg(0x089B, rssiAvg);                  // 0 = szybkie odswiezanie RSSI (jak dekoder ISM)
        if (agcFrz) writeReg(0x08A7, 0x01);         // automatyka stoi: bez zamrozen RSSI przy zmianach stopnia
        for (int i = 0; i < xN; i++) writeReg(xA[i], xV[i]);
        SPI.endTransaction();
    }

    uint8_t lastRaw = 220;

    float rssiMeanN(int n) {                        // srednia RSSI z n odczytow co ~40 us (szyna w reku)
        float acc = 0;
        for (int k = 0; k < n; k++) {
            acc += -0.5f * (float)rssiRaw();
            const uint32_t t1 = micros();
            while (micros() - t1 < 35) {}
        }
        return acc / (float)n;
    }

    inline void waitUs(uint32_t us) {
        const uint32_t t0 = micros();
        while (micros() - t0 < us) {}
    }

    inline void rxIn(RxDsp& d, uint8_t r) {         // probka RSSI (prawdziwa albo z interpolacji luki)
        if (recRaw && recOn) {
            if (recLen < recCap) ((uint8_t*)recBuf)[recLen++] = r;
            else recOn = false;
        }
        lastRaw = r;
        rxOut(d, r);
    }

    // 18.11: probkowanie bez luk. Pomiar (ton 1 kHz, 2 kHz odchylki): wysylka calego wiersza S-metra (~0,25 ms) co porcje
    // i oddawanie szyny na granicy porcji gubily ~2 % probek (interpolacja) = tlo -22 dB; bez S-metra -28 dB (SINAD 18,8
    // -> 20,5 dB). Teraz szyna zostaje w zadaniu (oddawana tylko na prosbe ekranu = pelne przerysowanie po klawiszu),
    // wiersze ekranu ida kawalkami po PW pikseli w wolnym czasie miedzy probkami (odczyt + obrobka ~15 us z 31,25 us),
    // spoznienie o >= 1 okres w dowolnym miejscu = odczyt teraz i interpolacja brakujacych chwil.
    void rxRun() {
        xSemaphoreTake(bus, portMAX_DELAY);
        rxRadio();
        static RxDsp d;
        d.init();
        afcNoCar = 1000;                            // nosna juz jest przy wejsciu w odbior - tez pomiar AFC
        int16_t  curRow = -1, pieceX = 0, rowX1 = 320;
        bool     rowWin = false;                    // 19.11: okno CASET/RASET/RAMWR biezacego wiersza juz wyslane
        const uint16_t* fb = TFTCANVAS_Utils::frame();
        radioBegin();
        uint32_t nextQ = micros() << 2;             // czas w 1/4 us: probka co 125 = 31,25 us (32 kHz)
        while (mode == M_RX && !engQuit) {
            if (retune) {
                retune = false;
                const bool soft = retuneSoft;
                retuneSoft = false;
                radioEnd();
                afcKeep = soft;
                rxRadio();
                afcKeep = false;
                radioBegin();
                if (soft) {                         // 21.11 (uzytkownik: "cos cyklicznie przycina"): krok Dopplera jak
                    waitUs(4000);                   // przestrojenie AFC - tor odbioru bez zerowania (bylo d.init() co krok)
                    const float now = rssiMeanN(100);
                    d.mean = d.fast = now;
                    d.dcX = now;
                    d.dcY = 0.0f;
                } else {
                    d.init();
                }
                nextQ = micros() << 2;
                rowWin = false;
            }
            if (uiWants) {                          // ekran prosi o szyne (pelne przerysowanie): najwyzej 30 ms
                rowWin = false;                     // TFT_eSPI przestawi wskaznik zapisu ekranu - okno od nowa
                radioEnd();
                xSemaphoreGive(bus);
                const uint32_t t = micros();
                while (uiWants && micros() - t < 30000) {}
                const uint32_t w0 = micros();
                xSemaphoreTake(bus, portMAX_DELAY);
                const uint32_t bw = micros() - w0;
                if (bw > stBusWaitMax) stBusWaitMax = bw;
                radioBegin();
            }
            for (int i = 0; i < CHUNK; i++) {
                int32_t lt;
                while ((lt = (int32_t)((micros() << 2) - nextQ)) < 0) {}
                if (lt >= 125) {                    // spoznienie o >= 1 okres: brakujace chwile
                    const int miss = lt / 125;
                    stMissEv++;
                    nextQ += (uint32_t)miss * 125U;
                    if (miss > 64) {                // duza luka (pelne odswiezenie ekranu): ostatnia probka fonii
                        nGaps++;
                        nGapSamples += miss;
                        stGap[3]++;
                        rxHold(d, miss > 6400 ? 6400 : miss);
                        if (recRaw && recOn)
                            for (int k = 0; k < miss && recLen < recCap; k++) ((uint8_t*)recBuf)[recLen++] = lastRaw;
                    } else {                        // odczyt teraz, brakujace chwile z interpolacji RSSI
                        stGap[miss < 4 ? 0 : (miss < 16 ? 1 : 2)]++;
                        const uint8_t r1 = rssiRaw();
                        for (int k = 1; k <= miss; k++)
                            rxIn(d, (uint8_t)(((int)lastRaw * (miss + 1 - k) + (int)r1 * k) / (miss + 1)));
                        lastRaw = r1;
                    }
                }
                nextQ += 125;
                const uint32_t tp0 = micros();
                rxIn(d, rssiRaw());
                if ((i & 15) == 0) {                // pomiar: odczyt RSSI + obrobka
                    const uint32_t tp = micros() - tp0;
                    stProcSum += tp;
                    stProcN++;
                    if (tp > stProcMax) stProcMax = tp;
                }
                if (curRow < 0 && stripY >= 0) {    // nastepny wiersz ekranu do wyslania
                    portENTER_CRITICAL(&stripMux);
                    if (stripY >= 0) {
                        curRow = stripY;
                        stripY = (stripY + 1 >= stripEnd) ? -1 : (int16_t)(stripY + 1);
                    }
                    pieceX = stripX0;
                    rowX1  = stripX1;
                    sendRow = curRow;
                    rowWin = false;
                    portEXIT_CRITICAL(&stripMux);
                }
                // 19.11: szybka sciezka jak przy nadawaniu SSTV (rejestry SPI2 wprost, transakcja radia trwa): pusty bajt
                // przy wszystkich CS w gorze, okno raz na wiersz, dalej RAMWRC (0x3C) + do 4 pikseli (~5 us). Poprzednio
                // kawalek 20 px przez HAL ~60 us (max 124) = kazdy kawalek S-metra spoznial odczyt o 1-3 probki
                // (interpolacja 2,5 % probek, paczkami co 0,5 s).
                // po odczycie i obrobce (srednio ~19,5 us) do nastepnej probki zostaje ~11 us: okno wiersza + 2 px (>= 10 us,
                // moze spoznic odczyt o kilka us - 36 razy/s), dalej RAMWRC + 2-4 px (>= 7 us / >= 9 us)
                const int32_t left = (int32_t)(nextQ - (micros() << 2));
                if (curRow >= 0 && fb && left >= (rowWin ? 28 : 40)) {
                    const uint32_t t0 = micros();
                    static const uint8_t z0 = 0;
                    fastMode(divT, true);
                    fastXfer(&z0, 1);               // zegar wysoko przy wszystkich CS w gorze
                    GPIO.out_w1tc = (1UL << TFT_CS);
                    int k = left >= 36 ? 4 : 2;
                    if (!rowWin) {                  // okno CASET/RASET/RAMWR + od razu pierwsze 2 piksele (jak przy SSTV:
                        k = 2;                      // RAMWR zawsze z danymi w tym samym CS)
                        const uint8_t ca[4] = {(uint8_t)(pieceX >> 8), (uint8_t)pieceX, (uint8_t)((rowX1 - 1) >> 8),
                                               (uint8_t)(rowX1 - 1)};
                        const uint8_t ra[4] = {(uint8_t)(curRow >> 8), (uint8_t)curRow, (uint8_t)(curRow >> 8), (uint8_t)curRow};
                        fastCmd(0x2A);
                        fastXfer(ca, 4);
                        fastCmd(0x2B);
                        fastXfer(ra, 4);
                        fastCmd(0x2C);              // RAMWR
                        rowWin = true;
                    } else {
                        fastCmd(0x3C);              // RAMWRC: dalej od ostatniego piksela
                    }
                    if (k > rowX1 - pieceX) k = rowX1 - pieceX;
                    fastXfer((const uint8_t*)(fb + curRow * 320 + pieceX), 2 * k);        // bajty juz w kolejnosci przewodu
                    GPIO.out_w1ts = (1UL << TFT_CS);
                    fastMode(divR, false);
                    pieceX += k;
                    if (pieceX >= rowX1) {
                        curRow  = -1;
                        sendRow = -1;
                        rowWin  = false;
                    }
                    const uint32_t dt = micros() - t0;
                    stPieces++;
                    stPieceSum += dt;
                    if (dt > stPieceMax) stPieceMax = dt;
                }
                if ((i & 31) == 31 && (mode != M_RX || engQuit || retune || uiWants)) break;
            }
            rxSquelch(d);
            if (strongFrzReq) {                     // 21.11: silna nosna - ARW stoi (zapis w transakcji radia)
                strongFrzReq = false;
                writeReg(0x08A7, (uint8_t)(agcReg08A7 | 0x01));
                stStrongFrz++;
            }
            if (strongUnfrzReq) {
                strongUnfrzReq = false;
                writeReg(0x08A7, (uint8_t)(agcReg08A7 & ~0x01));
            }
            nChunks++;
            if (ctNotchHz != d.nHz) {               // wycinanie CTCSS: nowy ton (ustawiony / rozpoznany)
                d.nHz = ctNotchHz;
                if (d.nHz > 0) {
                    d.n1.notch(d.nHz, 16000.0f, 5.0f);
                    d.n2.notch(2.0f * d.nHz, 16000.0f, 10.0f);
                } else {
                    d.n1.pass();
                    d.n2.pass();
                }
            }
            audNow = d.aud;
            if (afcReq && !retune && !uiWants) {    // AFC: nosna sie pojawila - pomiar obu stron, dostrojenie (~25 ms,
                afcReq = false;                     // fonia jeszcze wyciszona albo dopiero sie otwiera)
                if (afcOn && offOver <= 0) {
                    const float cur = rssiMeanN(200);
                    side = (int8_t)-side;
                    radioEnd();
                    rxRadio();
                    radioBegin();
                    waitUs(4000);
                    const float other = rssiMeanN(200);
                    side = (int8_t)-side;
                    const float D = cur - other;    // nadajnik wyzej o x kHz: strona -1 widzi go dalej na zboczu
                    stAfc++;
                    stAfcD = D;
                    stAfcCur = cur;
                    stAfcOther = other;
                    const float lim = 2.0f * W_SLOPE[wIdx] * 2.5f;
                    if (fabsf(D) < lim && cur > W_NOISE[wIdx] + 15.0f && other > W_NOISE[wIdx] + 15.0f) {
                        const int32_t corr = (int32_t)((float)side * D / (2.0f * W_SLOPE[wIdx]) * 1000.0f * 0.8f);
                        // 19.11: strefa martwa 500 Hz - pomiar ma przesuniecie ~250-450 Hz (niesymetryczne zbocza, modulacja),
                        // a poprawki sie sumuja: test ciagly TKN-6 -278 -> -781 Hz w 6 nadaniach (prawdziwy blad -350).
                        // Nadajnik do +-650 Hz i tak w oknie bez prazkow; korekta tylko duzych bledow (radiotelefony).
                        const int32_t dead = wIdx == 0 ? 150 : 500;   // 6,25 kHz: waskie okno bez prazkow, stromo = dokladnie
                        if (corr >= dead || corr <= -dead) afcHz = constrain(afcHz + corr, (int32_t)-3000, (int32_t)3000);
                        else stAfcSmall++;
                    } else {
                        stAfcSkip++;                // zaklocenie po jednej stronie albo za slabo - bez zmiany
                    }
                    radioEnd();
                    rxRadio();
                    radioBegin();
                    waitUs(4000);
                    const float now = rssiMeanN(100);
                    d.mean = d.fast = now;
                    d.dcX = now;                    // bez skoku przez filtr skladowej stalej
                    d.dcY = 0.0f;
                    d.gate = 0.0f;                  // fonia wraca lagodnie
                    nextQ = micros() << 2;
                }
            }
            static uint16_t calm = 0, since = 0;    // automat strony: cisza (blokada zamknieta albo bez fonii) >= 2 s,
            if (since < 60000) since++;             // proba drugiej strony co >= 10 s (~25 ms, w ciszy)
            calm = (!d.rsOpen || d.aud < audSilent) ? (uint16_t)(calm < 60000 ? calm + 1 : calm) : 0;
            if (autoSide && !extOn && calm >= 250 && since >= 1250 && !retune && !uiWants) {
                since = 0;
                stProbe++;
                const float cur = d.mean;
                side = (int8_t)-side;
                radioEnd();
                rxRadio();
                radioBegin();
                const uint32_t t0 = micros();
                while (micros() - t0 < 4000) {}     // ustalenie RSSI po wejsciu w odbior
                float acc = 0;
                for (int k = 0; k < 400; k++) {     // ~16 ms sredniej
                    acc += -0.5f * (float)rssiRaw();
                    const uint32_t t1 = micros();
                    while (micros() - t1 < 35) {}
                }
                const float other = acc / 400.0f;
                stProbeCur = cur;
                stProbeOther = other;
                const bool otherQuiet = other < W_NOISE[wIdx] + 6.0f;
                if ((otherQuiet && cur > other + 6.0f) || cur > other + 30.0f) {    // zaklocenie tylko po tej stronie
                    stSideSw++;
                    d.mean = d.fast = other;
                    d.dcX = other;                  // bez skoku przez filtr skladowej stalej (stukniecie)
                    d.dcY = 0.0f;
                    d.gate = 0.0f;                  // fonia wraca lagodnie (~16 ms)
                } else {
                    side = (int8_t)-side;
                    radioEnd();
                    rxRadio();
                    radioBegin();
                    // 19.11: powrot bez trzasku (byl skok poziomu przez filtr skladowej stalej ~14000 przy tle ~60 w
                    // dlugiej przerwie przy otwartej blokadzie): ustalenie ARW, poziom, filtr od nowa, fonia lagodnie
                    waitUs(4000);
                    const float now = rssiMeanN(50);
                    d.mean = d.fast = now;
                    d.dcX = now;
                    d.dcY = 0.0f;
                    d.gate = 0.0f;
                }
                nextQ = micros() << 2;
            }
            static uint8_t agcChk = 0;
            if (++agcChk >= 125 && !agcFrz && d.mean < -70.0f) {   // ~1 s, tylko przy slabym poziomie
                agcChk = 0;
                uint8_t g8 = 12 << 3;
                readRegs(0x08BF, &g8, 1);
                const int g = (g8 >> 3) & 15;
                agcStep = (uint8_t)g;
                if (g < 12 && d.mean < -96.0f + 2.0f * (12 - g)) {     // g=1: < -74 dBm, g=8: < -88, g=11: < -94
                    retune = true;
                    stAgcFix++;
                }
            }
        }
        radioEnd();
        xSemaphoreGive(bus);
    }

    // ------------------------------------------------------------------ nadawanie: PLL przez rejestr FRF

    float   firC[31];
    bool    firOk = false;

    void firInit() {                                // 8 -> 16 kHz (plik testowy), 3,4 kHz, okno Hamminga
        if (firOk) return;
        const float fc = 3400.0f / 16000.0f;
        float sum = 0;
        for (int n = 0; n < 31; n++) {
            const int m = n - 15;
            float h = (m == 0) ? 2.0f * fc : sinf(2.0f * (float)PI * fc * m) / ((float)PI * m);
            h *= 0.54f - 0.46f * cosf(2.0f * (float)PI * n / 30.0f);
            firC[n] = h;
            sum += h;
        }
        for (int n = 0; n < 31; n++) firC[n] /= sum;
        firOk = true;
    }

    inline int16_t muDec(uint8_t u) {               // G.711 mu-law
        u = ~u;
        int t = ((u & 0x0F) << 3) + 0x84;
        t <<= (u & 0x70) >> 4;
        return (int16_t)((u & 0x80) ? (0x84 - t) : (t - 0x84));
    }

    // 18.11: czulosc mikrofonu 1-10 = poziom, do ktorego automatyka doprowadza mowe (co 2 dB) i najwieksze wzmocnienie
    // (co 3 dB - mniej podbija tlo). 10 = dawne stale ustawienie (obwiednia 0,7, do x100: mowa caly czas na
    // ograniczniku); 5 = mowa ~-10 dB, szczyty dochodza do ogranicznika jak w zwyklym radiotelefonie.
    // 18.11 wieczor: poziom mowy prawie staly (co 1 dB) - odbiornik T-Decka ma staly szum wlasny, wiec cicha modulacja = szum
    // pod mowa na drugim T-Decku ("odbior szumi"). mic = czulosc: ile wzmacniac ciche dzwieki i tlo (MIC_G co 3 dB).
    const float MIC_T[10] = {0.30f, 0.33f, 0.36f, 0.40f, 0.44f, 0.48f, 0.53f, 0.58f, 0.64f, 0.70f};
    const float MIC_G[10] = {4.5f, 6.3f, 8.9f, 12.6f, 17.8f, 25.1f, 35.5f, 50.1f, 70.8f, 100.0f};

    struct TxDsp {
        BQ       hp1, lp1, lp2;
        float    pre = 0, agcG = 8.0f, agcE = 0, ph = 0, ph2 = 0, ctPh = 0, nf = 0, gx = 1.0f;
        uint32_t rnd = 12345;
        uint32_t n = 0, up = 0;
        float    fh[31];
        int      fp = 0;
        bool     odd = false;
        bool     ctTail = false;                    // koniec nadawania: sam ton CTCSS z odwrocona faza
        int16_t  mb[2 * 64];
        int      mpos = 0, mlen = 0;
        int16_t  mlast = 0;
        void init() {
            hp1.set(true, 300.0f, 16000.0f, 0.7071f);
            lp1.set(false, 3000.0f, 16000.0f, 0.5412f);
            lp2.set(false, 3000.0f, 16000.0f, 1.3066f);
            pre = 0;
            agcG = MIC_G[(micLvl - 1) % 10] < 20.0f ? MIC_G[(micLvl - 1) % 10] : 20.0f;
            agcE = 0;
            nf = 0;
            gx = 1.0f;
            ph = 0;
            ph2 = 0;
            ctPh = 0;
            ctTail = false;
            n = up = 0;
            memset(fh, 0, sizeof(fh));
            fp = 0;
            odd = false;
            mpos = mlen = 0;
            mlast = 0;
        }
    };

    inline float fileNext(TxDsp& t) {               // plik 8 kHz -> 16 kHz (zero co druga + FIR), w petli
        float in = 0;
        if (!t.odd && upLen) {
            in = (float)muDec(upBuf[t.up]) * 2.0f;
            if (++t.up >= upLen) t.up = 0;
        }
        t.odd = !t.odd;
        t.fh[t.fp] = in;
        t.fp = (t.fp + 1) % 31;
        float acc = 0;
        for (int k = 0; k < 31; k++) acc += firC[k] * t.fh[(t.fp + k) % 31];
        return acc / 32768.0f;
    }

    inline float micNext(TxDsp& t) {
        if (t.mpos >= t.mlen) {
            size_t got = 0;
            i2s_read(MIC_I2S_PORT, t.mb, sizeof(t.mb), &got, 0);
            t.mlen = (int)(got / 4);                // ramka = 2 x 16 bit
            t.mpos = 0;
            if (t.mlen == 0) {
                micUnder++;
                return t.mlast / 32768.0f;
            }
        }
        t.mlast = t.mb[2 * t.mpos++];
        return t.mlast / 32768.0f;
    }

    float txNext(TxDsp& t) {                        // nastepna probka 16 kHz -> odchylka w Hz
        const float dmax = (float)W_DEV[wIdxTx];
        if (t.ctTail && ctIdx) {                    // koniec: sam ton CTCSS (faza odwrocona przy wejsciu), mowa wyciszona
            t.ctPh += CT_HZ[ctIdx - 1] / 16000.0f;
            if (t.ctPh >= 1.0f) t.ctPh -= 1.0f;
            return 0.15f * dmax * sinf(6.2831853f * t.ctPh);
        }
        if (txSrc == 3) return 0.0f;                // nosna bez modulacji (pomiar charakterystyki filtra)
        if (txSrc == 2) {                           // ton 1 kHz, 80 % dewiacji (pomiar)
            t.ph += 1000.0f / 16000.0f;
            if (t.ph >= 1.0f) t.ph -= 1.0f;
            return 0.8f * dmax * sinf(6.2831853f * t.ph);
        }
        if (txSrc == 5 || txSrc == 6) {             // dwa tony 700 + 1900 Hz (intermodulacja), 2 x 40 % / 2 x 15 %
            t.ph += 700.0f / 16000.0f;
            if (t.ph >= 1.0f) t.ph -= 1.0f;
            t.ph2 += 1900.0f / 16000.0f;
            if (t.ph2 >= 1.0f) t.ph2 -= 1.0f;
            return (txSrc == 5 ? 0.4f : 0.15f) * dmax * (sinf(6.2831853f * t.ph) + sinf(6.2831853f * t.ph2));
        }
        float x;
        if (txSrc == 8) {                           // 18.11: SSTV (generator z sstv_utils; preemfaza/ogranicznik/3 kHz jak mowa)
            x = 0.0f;
            if (extGen && !extGenEnd) {
                x = extGen(extCtx);
                if (x != x) {                       // NAN = koniec obrazu
                    extGenEnd = true;
                    x = 0.0f;
                    mode = M_RX;
                }
            }
        } else {
            x = (txSrc == 1 || txSrc == 4 || txSrc == 7) ? fileNext(t) : micNext(t);
        }
        if (txSrc == 7) x *= 3.0f;                  // test: glosno (ogranicznik pracuje jak przy mikrofonie)
        if (txSrc == 4) {                           // test: plik jak z mikrofonu (cicho + szum wlasny)
            t.rnd = t.rnd * 1664525u + 1013904223u;
            x = x * 0.01f + (float)((int32_t)t.rnd >> 16) * (0.0003f / 32768.0f);
        }
        t.n++;
        x = t.hp1.run(x);
        if (txSrc == 0 || txSrc == 4) {             // mikrofon T-Decka jest cichy: automatyka poziomu
            const float a = fabsf(x);
            t.agcE += (a > t.agcE) ? (a - t.agcE) * 0.01f : -t.agcE * 0.0005f;     // obwiednia 6 ms / 125 ms
            if (t.n < 4000) {                       // start ES7210: ~0,25 s pisku i trzaskow - bez nauki
                t.nf = t.agcE;
                x = 0;
            } else {
                if (t.agcE < t.nf) t.nf = t.agcE;   // tlo: szybko w dol, w gore ~1,4 dB/s
                else t.nf *= 1.00001f;
                if (t.nf < 1e-5f) t.nf = 1e-5f;
                if (t.agcE > 4.0f * t.nf) {         // poziom uczony tylko na mowie (>= 12 dB nad tlem), jak GLOS
                    const uint8_t ml = (uint8_t)((micLvl - 1) % 10);
                    float want = MIC_T[ml] / (t.agcE > 0.003f ? t.agcE : 0.003f);
                    if (want > MIC_G[ml]) want = MIC_G[ml];
                    if (want < 0.25f) want = 0.25f;
                    t.agcG += (want - t.agcG) * (want < t.agcG ? 0.01f : 0.0005f);
                }
                const float gt = t.agcE > 3.0f * t.nf ? 1.0f : (t.agcE < 1.5f * t.nf ? 0.15f : 0.15f + 0.85f * (t.agcE / t.nf - 1.5f) / 1.5f);
                t.gx += (gt - t.gx) * 0.002f;       // przerwy -16 dB (ekspander), plynnie ~4 ms
                x *= t.agcG * t.gx;
            }
        }
        const float p = 2.6f * (x - 0.9f * t.pre);  // preemfaza 6 dB/okt. (poziom 1 kHz bez zmian)
        t.pre = x;
        float c = p > 1.0f ? 1.0f : (p < -1.0f ? -1.0f : p);    // ogranicznik dewiacji
        c = t.lp2.run(t.lp1.run(c));                // 3 kHz po ograniczniku (bez rozprysku na sasiednie kanaly)
        if (!ctIdx) return 0.95f * dmax * c;
        t.ctPh += CT_HZ[ctIdx - 1] / 16000.0f;      // CTCSS: 15 % dewiacji, bez preemfazy i filtrow mowy
        if (t.ctPh >= 1.0f) t.ctPh -= 1.0f;
        return dmax * (0.85f * c + 0.15f * sinf(6.2831853f * t.ctPh));
    }

    void txRun() {
        if (freqHz < 300000000UL) {                 // 21.11: 2 m - nigdy nie nadaje (kazda sciezka nadawania)
            mode = M_RX;
            return;
        }
        static TxDsp t;
        t.init();
        firInit();
        wIdxTx = wIdx;
        xSemaphoreTake(bus, portMAX_DELAY);         // nadawanie trzyma szyne (ekran stoi)
        radio.standby();
        if (!rfSw) radio.setDio2AsRfSwitch(false);  // test slabego sygnalu: przelacznik zostaje na odbiorze
        radio.setOutputPower(rfSw ? pwrDbm : (pwrDbm > 0 ? 0 : pwrDbm));
        const uint32_t f0 = frfOf(freqHz);
        if (txFs) {                                 // test: tryb syntezy (bez wzmacniacza mocy)
            radio.setRfFrequency(f0);
            const uint8_t fs[1] = {0xC1};
            SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
            spiCmd(fs, nullptr, 1);
            SPI.endTransaction();
        } else {
            radio.transmitDirect(f0);
        }
        spiTransaction(SPI.bus(), divX, SPI_MODE0, SPI_MSBFIRST);      // 16 MHz (bez SPIClass: kawalki ekranu nizej)
        while (gpio_get_level((gpio_num_t)RADIO_BUSY_PIN)) {}      // start nadajnika (kalibracja ~5 ms)
        const uint16_t* fbT = TFTCANVAS_Utils::frame();
        txQT = txQH;                                // stare zgloszenia z odbioru nie dotycza ekranu nadawania
        int16_t rx0 = 0, rx1 = 0, ry0 = 0, ry1 = 0;     // prostokat ekranu w trakcie wysylki (porcjami)
        int32_t rPos = -1, rLen = 0;
        bool    rWin = false;
        txStartMs = millis();
        txUpd = 0;
        txLate = 0;
        uint32_t nextQ = micros() << 2;
        float prev = 0, cur = 0;
        bool half = false;
        uint32_t tailLeft = 0;                      // probki 16 kHz odwroconej fazy CTCSS (150 ms = 2400)
        while (!engQuit) {
            if (mode != M_TX && !t.ctTail) {        // koniec nadawania: z CTCSS jeszcze 150 ms odwroconej fazy
                if (!ctIdx || txTimedOut) break;
                t.ctTail = true;
                t.ctPh += 0.5f;
                if (t.ctPh >= 1.0f) t.ctPh -= 1.0f;
                tailLeft = 2400;
            }
            if (t.ctTail && tailLeft == 0) break;
            if (!half) {
                prev = cur;
                cur = txNext(t);
                if (t.ctTail && tailLeft) tailLeft--;
            }
            const float dv = half ? cur : 0.5f * (prev + cur);    // 16 kHz -> 32 kHz (interpolacja)
            half = !half;
            int32_t lag = (int32_t)((micros() << 2) - nextQ);
            while (lag < 0) lag = (int32_t)((micros() << 2) - nextQ);
            if (lag > 125) {
                txLate++;
                if (lag > 1250 && txSrc != 8) nextQ = micros() << 2;   // SSTV: bez zgubienia czasu (nadrabia)
            }
            nextQ += 125;
            const uint32_t frf = f0 + (uint32_t)(int32_t)lroundf(dv * 1.048576f);
            const uint8_t c[7] = {0x0D, 0x08, 0x8B, (uint8_t)(frf >> 24), (uint8_t)(frf >> 16), (uint8_t)(frf >> 8),
                                  (uint8_t)frf};
            spiCmd(c, nullptr, 7);
            txUpd++;
            // 18.11 (uzytkownik: "brakuje mi paska jak idzie nadawanie", "licznik nie dziala"): ekran porcjami (fastMode)
            if (txSrc == 8 && fbT) {
                if (rPos < 0 && txQT != txQH) {     // nastepny prostokat z kolejki
                    portENTER_CRITICAL(&stripMux);
                    const QRect q = txQ[txQT];
                    txQT = (uint8_t)((txQT + 1) % TXQ_N);
                    portEXIT_CRITICAL(&stripMux);
                    rx0 = q.x0;
                    rx1 = q.x1;
                    ry0 = q.y0;
                    ry1 = q.y1;
                    rLen = (int32_t)(rx1 - rx0) * (ry1 - ry0);
                    rPos = rLen > 0 ? 0 : -1;
                    rWin = false;
                }
                if (rPos >= 0 && (int32_t)(nextQ - (micros() << 2)) >= (rWin ? 48 : 80)) {
                    static const uint8_t z0 = 0;
                    fastMode(divT, true);
                    fastXfer(&z0, 1);               // zegar wysoko przy wszystkich CS w gorze
                    GPIO.out_w1tc = (1UL << TFT_CS);
                    if (!rWin) {                    // okno raz na prostokat
                        const uint8_t ca[4] = {(uint8_t)(rx0 >> 8), (uint8_t)rx0, (uint8_t)((rx1 - 1) >> 8), (uint8_t)(rx1 - 1)};
                        const uint8_t ra[4] = {(uint8_t)(ry0 >> 8), (uint8_t)ry0, (uint8_t)((ry1 - 1) >> 8), (uint8_t)(ry1 - 1)};
                        fastCmd(0x2A);
                        fastXfer(ca, 4);
                        fastCmd(0x2B);
                        fastXfer(ra, 4);
                        fastCmd(0x2C);              // RAMWR
                        rWin = true;
                    } else {
                        fastCmd(0x3C);              // RAMWRC: dalej od ostatniego piksela
                    }
                    uint8_t px[8];
                    int k = 0;
                    const int wr = rx1 - rx0;
                    while (k < 4 && rPos < rLen) {
                        const uint16_t v = fbT[(ry0 + rPos / wr) * 320 + rx0 + rPos % wr];
                        memcpy(px + 2 * k, &v, 2);  // bufor ekranu: bajty juz w kolejnosci na przewodzie
                        k++;
                        rPos++;
                    }
                    fastXfer(px, 2 * k);
                    GPIO.out_w1ts = (1UL << TFT_CS);
                    fastMode(divX, false);
                    stTxPieces++;
                    if (rPos >= rLen) rPos = -1;
                }
            }
            if ((txUpd & 0x1FFF) == 0 && millis() - txStartMs > TX_MAX_MS) {
                txTimedOut = true;
                mode = M_RX;
            }
        }
        spiEndTransaction(SPI.bus());
        spiSetClockDiv(SPI.bus(), divT);
        radio.standby();
        if (!rfSw) radio.setDio2AsRfSwitch(true);
        xSemaphoreGive(bus);
    }

    // ------------------------------------------------------------------ zadanie radia (rdzen 0)

    void engineFn(void*) {
        spkOn = spkOpen();
        if (spkOn) for (int i = 0; i < 640; i++) spkPut(0);         // 40 ms ciszy na start
        if (spkOn) nrStart();                       // redukcja szumu (rdzen 1) - gra tylko przy nrOn
        while (!engQuit) {
            const Mode m = mode;
            engMode = m;
            if (m == M_RX) rxRun();
            else if (m == M_TX) txRun();
            else vTaskDelay(pdMS_TO_TICKS(5));
        }
        nrStop();
        if (spkOn) {
            i2s_zero_dma_buffer(SPK_I2S_PORT);
            vTaskDelay(pdMS_TO_TICKS(20));
            i2s_driver_uninstall(SPK_I2S_PORT);
            spkOn = false;
        }
        engMode = M_IDLE;
        engDone = true;
        vTaskDelete(nullptr);
    }

    // ------------------------------------------------------------------ ekran

    Adafruit_GFX& g() { return TFTCANVAS_Utils::gfx(); }

    void txt(int x, int y, const String& t, uint16_t col, int font) {  // font 0: y = gora (6x8), inne: y = linia bazowa
        if (font == 0) TFTCANVAS_Utils::fontSmall();
        else if (font == 1) TFTCANVAS_Utils::fontNormal();
        else if (font == 2) TFTCANVAS_Utils::fontBig();
        else TFTCANVAS_Utils::fontHuge();
        g().setTextColor(col);
        g().setCursor(x, y);
        g().print(t);
    }

    bool busTake(uint32_t ms) {
        if (!bus) return true;
        uiWants = true;
        const bool ok = xSemaphoreTake(bus, pdMS_TO_TICKS(ms)) == pdTRUE;
        uiWants = false;
        return ok;
    }

    void busGive() {
        if (bus) xSemaphoreGive(bus);
    }

    void pushAll() {
        uiPushTry++;
        if (!busTake(200)) return;
        uiPushOk++;
        TFTCANVAS_Utils::push();
        busGive();
    }

    void pushStrip(int y, int h) {
        uiPushTry++;
        if (!busTake(20)) return;
        uiPushOk++;
        TFTCANVAS_Utils::pushRegion(0, y, 320, h);
        busGive();
    }

    String sqStr() {
        return sqDbm <= -130 ? String("otw.") : String(sqDbm);
    }

    void bottom(const String& a, const String& b) {    // szary pasek pomocy jak na mapie / w WIDMIE (2 linie 6x8)
        g().fillRect(0, 216, 320, 24, 0x39E7);
        txt(2, 218, a.substring(0, 53), 0xFFFF, 0);
        txt(2, 229, b.substring(0, 53), 0xFFFF, 0);
    }

    String msgOr(const String& def) {
        return (msg.length() && millis() - msgMs < 4000) ? msg : def;
    }

    void header(const String& title, bool tx) {
        g().fillRect(0, 0, 320, 18, tx ? 0xF800 : 0x0410);
        txt(4, 14, title, 0xFFFF, 1);
    }

    void drawMeter() {
        g().fillRect(0, MY, 320, MH, 0x0000);
        const float r = rssiMean;
        char b[16];
        snprintf(b, sizeof(b), "%4.0f dBm", r);
        txt(4, MY + 14, b, 0xFFFF, 1);
        const int x0 = 112, x1 = 314;
        g().drawRect(x0, MY + 2, x1 - x0, MH - 4, 0x8410);
        auto px = [&](float dbm) {
            float t = (dbm + 130.0f) / 90.0f;
            t = t < 0 ? 0 : (t > 1 ? 1 : t);
            return x0 + (int)(t * (float)(x1 - x0));
        };
        const int w = px(r) - x0 - 1;
        if (w > 0) g().fillRect(x0 + 1, MY + 3, w, MH - 6, sqOpen ? 0x07E0 : 0x4208);
        if (sqDbm > -130) g().drawFastVLine(px(sqDbm), MY, MH, 0xFFE0);
    }

    // obszary ekranu glownego (wiersze): kazdy czysci tylko swoje (patrz partialArea)
    bool     satMode = false;
    uint32_t satTuned = 0, satTickMs = 0, satLineMs = 0;
    uint32_t sbF = 0;
    uint8_t  sbW = 1, sbCt = 0;
    int16_t  sbSq = -96, sbMem = -1;
    bool     sbNr = true;
    uint32_t satShowHz = 0;                         // czestotliwosc z Dopplerem na duzym polu (co 1 s)
    String   satLine;

    bool satRestore() {                             // true = byl tryb satelity (po wyjsciu: szczegoly satelity)
        if (!satMode) return false;
        freqHz = sbF;
        wIdx = sbW;
        sqDbm = sbSq;
        memIdx = sbMem;
        ctIdx = sbCt;
        nrOn = sbNr;
        satMode = false;
        #ifdef HAS_SAT
            SAT_Utils::trackEnd();
        #endif
        return true;
    }

    const int A_LABEL0 = 70, A_LABEL1 = 92, A_SET0 = 92, A_SET1 = 134, A_CT0 = 155, A_CT1 = 178, A_AFC0 = 178, A_AFC1 = 200,
              A_HELP0 = 216, A_HELP1 = 240;

    void drawLabel() {
        g().fillRect(0, A_LABEL0, 320, A_LABEL1 - A_LABEL0, 0x0000);
        int li = memIdx;
        if (li < 0) {
            for (int k = 0; k < PMR_N + MEM_N && li < 0; k++) {
                uint32_t hz;
                uint8_t w;
                if (memGet(k, hz, w) && hz == freqHz) li = k;
            }
        }
        String lab = li >= 0 ? memName(li) + "  " : String("");
        if (satMode) lab = "SATELITA  ";
        lab += String(W_NAME[wIdx]) + " kHz";
        if (satMode) lab += "  Doppler";
        if (ctIdx) lab += "  CT" + String(ctIdx) + " " + ctStr(ctIdx);    // kod PMR + ton
        txt(6, 86, lab, 0xFFE0, 1);
    }

    void drawSet() {                                // 18.11: dwa wiersze, trzy kolumny; "glosnik" (H/J) osobno od "mic"
        g().fillRect(0, A_SET0, 320, A_SET1 - A_SET0, 0x0000);     // (uzytkownik bral "glos" za mikrofon; "pisz mic nie mik")
        if (band) {
            txt(6, 106, "tylko odbior", 0x07FF, 1);     // 21.11: Radio 2m - bez mocy i mikrofonu
        } else {
            txt(6, 106, "moc " + String(pwrDbm) + "dBm", 0xFFFF, 1);
            txt(126, 106, "mic " + String(micLvl), 0xFFFF, 1);
        }
        txt(204, 106, "krok " + String(ST_NAME[stIdx % ST_N]), 0xFFFF, 1);
        txt(6, 126, "glosnik " + String(vol), 0xFFFF, 1);
        txt(126, 126, "SQL " + sqStr(), 0xFFFF, 1);
        txt(226, 126, nrOn ? "NR wl" : "NR --", nrOn ? 0x07E0 : 0x8410, 1);
    }

    void drawCt() {
        g().fillRect(0, A_CT0, 320, A_CT1 - A_CT0, 0x0000);
        if (satMode) {                              // 21.11: satelita - elewacja, Doppler, czestotliwosc odbioru
            txt(6, A_CT0 + 8, satLine.length() ? satLine : String("satelita: licze Doppler..."), 0x07FF, 0);
            return;
        }
        if (ctDet) {
            const bool same = !ctIdx || ctDet == ctIdx;
            txt(6, 172, "odbierany CT" + String(ctDet) + " " + ctStr(ctDet) + " Hz" + (ctIdx ? (same ? " OK" : " inny") : ""),
                same ? 0x07E0 : 0xFFE0, 1);
        }
    }

    void drawAfc() {
        g().fillRect(0, A_AFC0, 320, A_AFC1 - A_AFC0, 0x0000);
        if (afcHz != 0) {                           // dostrojenie do nadajnika (AFC)
            char b[24];
            snprintf(b, sizeof(b), "AFC %+.1f kHz", (double)afcHz / 1000.0);
            String s = b;
            s.replace(".", ",");
            txt(6, 194, s, 0x8410, 1);
        }
    }

    void drawHelp() {
        if (band) {                                 // 21.11: Radio 2m - bez nadawania i pamieci
            bottom(msgOr("TYLKO ODBIOR  W/S kanal  F MHz  I info  Q"),
                   "X szer T krok H/J glosnik A/D SQL N NR C/V CTCSS");
            return;
        }
        if (satMode) {
            bottom(msgOr("SATELITA: Doppler stroi sam   H/J glosnik  A/D SQL"),
                   "X szerokosc  N NR  I info  Q powrot do satelity");
            return;
        }
        bottom(msgOr("SPACJA nadaj  W/S kanal  F MHz  ENT pamieci  I Q"),
               "X szer T krok H/J gl. E/R mic A/D SQL O/P moc N NR");
    }

    const int A_FREQ0 = 22, A_FREQ1 = 70;           // 21.11: pas duzej czestotliwosci (Doppler satelity)

    void drawBigFreq(bool tx) {
        g().fillRect(0, A_FREQ0, 320, A_FREQ1 - A_FREQ0, 0x0000);
        const String f = mhz(satMode && satShowHz ? satShowHz : freqHz);    // satelita: z poprawka Dopplera, zmienia sie
        TFTCANVAS_Utils::fontHuge();
        int16_t bx, by;
        uint16_t bw, bh;
        g().getTextBounds(f, 0, 60, &bx, &by, &bw, &bh);
        txt((320 - (int)bw) / 2 - bx, 62, f, tx ? 0xF800 : (satMode ? 0x07FF : 0xFFFF), 3);
    }

    void drawMain(bool tx) {
        TFTCANVAS_Utils::clear();
        header(band ? "RADIO 2M" : "RADIO70", tx);
        txt(196, 14, tx ? "NADAWANIE" : "ODBIOR", tx ? 0xFFFF : 0x07E0, 1);
        drawBigFreq(tx);
        drawLabel();
        drawSet();
        if (tx) {
            txt(6, 150, "SPACJA = koniec nadawania", 0xFFE0, 1);
            static const char* const SRCN[8] = {"mikrofon T-Decka", "zrodlo: plik testowy", "zrodlo: ton 1 kHz",
                                                "zrodlo: nosna", "zrodlo: plik przez tor mikr.", "zrodlo: dwa tony (glosno)",
                                                "zrodlo: dwa tony (cicho)", "zrodlo: plik glosno"};
            txt(6, 170, SRCN[txSrc & 7], 0x8410, 1);
            if (ctIdx) txt(6, 190, "CTCSS kod " + String(ctIdx) + " = " + ctStr(ctIdx) + " Hz", 0x8410, 1);
        } else {
            drawMeter();
            drawCt();
            drawAfc();
        }
        drawHelp();
    }

    void drawMem() {
        TFTCANVAS_Utils::clear();
        header("PAMIECI", false);
        const int N = PMR_N + MEM_N, ROWS = 10;
        int top = memSel - ROWS / 2;
        if (top > N - ROWS) top = N - ROWS;
        if (top < 0) top = 0;
        for (int i = 0; i < ROWS; i++) {
            const int k = top + i, y = 22 + i * 17;
            if (k == memSel) g().fillRect(0, y, 320, 17, 0x0410);
            uint32_t hz;
            uint8_t w;
            const bool has = memGet(k, hz, w);
            txt(6, y + 13, memName(k), 0xFFE0, 1);
            txt(92, y + 13, has ? mhz(hz) : String("---"), 0xFFFF, 1);
            if (has) txt(232, y + 13, String(W_NAME[w]), 0x8410, 1);
            if (has && k >= PMR_N && mem[k - PMR_N].ct && mem[k - PMR_N].ct <= CT_N)
                txt(276, y + 13, "CT" + String(mem[k - PMR_N].ct), 0x8410, 1);
        }
        bottom(msgOr("W/S wybor  ENTER strojenie  Z zapisz tu (M1-M20)"), "Backspace kasuj (M1-M20)  Q powrot");
    }

    void drawFreq() {
        TFTCANVAS_Utils::clear();
        header("WPISZ CZESTOTLIWOSC", false);
        txt(10, 80, "MHz: " + freqBuf + "_", 0xFFFF, 2);
        bottom(msgOr("cyfry (sym + klawisz), kropka, ENTER = ustaw"),
               band ? "Backspace kasuj  Q anuluj  zakres 144-148 MHz" : "Backspace kasuj  Q anuluj  zakres 430-447 MHz");
    }

    void drawInfo() {
        TFTCANVAS_Utils::clear();
        if (band) {                                 // 21.11: Radio 2m - tylko odbior
            header("RADIO 2M - INFO", false);
            const char* L2[] = {
                "Odbiornik FM 2 m (144-148 MHz) na SX1262 - proba:",
                " uklad od 150 MHz, antena 433 - slabe stacje odpadna.",
                "TYLKO ODBIOR - T-Deck nigdy nie nadaje na 2 m.",
                "W / S   kanal +/- 1 krok   kulka </>  10 krokow",
                "F       wpisz MHz 144-148 (cyfry z sym)",
                "X       szerokosc 6,25/9/12,5/15/20/25 kHz",
                "T       krok strojenia 1/5/6,25/10/12,5/15/25 kHz",
                "H / J   glosnik 0-10 (osobny od Radio70)",
                "N       redukcja szumu odbioru wl./wyl. (NR)",
                "A / D   SQL wyzej / nizej (dBm)",
                "C / V   CTCSS (kody 1-38) / wyl.",
                "W tle dekoder APRS: ramki na pasku i w APRS 2m (A).",
                "Nastawy 2 m osobno od Radio70 (70 cm).",
                "Q       wyjscie (tracker APRS wraca)",
                "Pasek: sila sygnalu, kreska = SQL, zielony = slychac",
                "AFC +-x,x kHz: dostrojenie do odbieranej stacji",
                "Dowolny klawisz = powrot",
            };
            for (int i = 0; i < 17; i++) txt(4, 24 + i * 12, L2[i], i < 3 ? 0xFFE0 : 0xFFFF, 0);
            return;
        }
        header("RADIO70 - INFO", false);
        const char* L[] = {                         // 19.11: + NR/AFC; krok T obok X; pasek w 1 wierszu (do 52 znakow)
            "Radio FM 70 cm na chipie LoRa SX1262 (proba).",
            "Odbior: zbocze filtra + NR + AFC, nadaw.: PLL 32k/s",
            "SPACJA  nadawanie wl./wyl. (najwyzej 3 min)",
            "W / S   kanal +/- 1 krok   kulka </>  10 krokow",
            "F       wpisz MHz 430-447 (cyfry z sym)",
            "ENTER/M pamieci PMR 1-16, M1-M20; Z zapisz",
            "X       szerokosc 6,25/9/12,5/15/20/25 kHz",
            "T       krok strojenia 1/5/6,25/10/12,5/15/25 kHz",
            "H / J   glosnik: glosnosc odbioru 0-10",
            "E / R   mic: czulosc mikrofonu 1-10 (1 = malo)",
            "N       redukcja szumu odbioru wl./wyl. (NR)",
            "A / D   SQL wyzej / nizej (dBm)",
            "O / P   moc nadawania -9 ... 22 dBm",
            "C / V   ton CTCSS (kody PMR 1-38) / wyl.",
            "Q       wyjscie (tracker APRS wraca)",
            "Pasek: sila sygnalu, kreska = SQL, zielony = slychac",
            "AFC +-x,x kHz: dostrojenie do odbieranej stacji",
            "Dowolny klawisz = powrot",
        };
        for (int i = 0; i < 17; i++) txt(4, 24 + i * 12, L[i], i < 2 ? 0xFFE0 : 0xFFFF, 0);
    }

    void draw() {
        switch (screen) {
            case SCR_MEM:  drawMem(); break;
            case SCR_FREQ: drawFreq(); break;
            case SCR_INFO: drawInfo(); break;
            default:       drawMain(mode == M_TX); break;
        }
    }

    // ------------------------------------------------------------------ obsluga

    bool isActive() {
        return active;
    }

    void joystick(char key) {
        const uint8_t n = (uint8_t)((joyH + 1) & 7);
        if (n != joyT) {
            joyQ[joyH] = key;
            joyH = n;
        }
    }

    void step(int n) {
        int64_t f = (int64_t)freqHz + (int64_t)n * (int64_t)ST_HZ[stIdx % ST_N];
        if (f < (int64_t)bMin()) f = bMin();       // 21.11: pasmo biezacego modulu (Radio70 / Radio 2m)
        if (f > (int64_t)bMax()) f = bMax();
        freqHz = (uint32_t)f;
        memIdx = -1;
        retune = true;
    }

    void toggleTx() {
        if (mode == M_TX) {
            mode = M_RX;
            note("koniec nadawania");
            return;
        }
        if (mode != M_RX) return;
        if (txSrc == 0 && !micOpen()) {
            note("BLAD MIKROFONU (ES7210)");
            return;
        }
        if (freqHz < 300000000UL) {                 // 21.11: 2 m - T-Deck NIGDY nie nadaje (filtr 433 przepuszcza harmoniczne)
            note("2 m: TYLKO ODBIOR");
            return;
        }
        txTimedOut = false;
        screen = SCR_MAIN;
        drawMain(true);                             // obraz nadawania przed zajeciem szyny przez nadajnik
        pushAll();
        mode = M_TX;
    }

    void saveToFree() {
        for (int i = 0; i < MEM_N; i++) {
            if (mem[i].hz == 0) {
                mem[i].hz = freqHz;
                mem[i].w  = wIdx;
                mem[i].ct = ctIdx;
                memIdx = PMR_N + i;
                saveSettings();
                note("zapisano " + memName(PMR_N + i) + " " + mhz(freqHz));
                return;
            }
        }
        note("pamiec pelna - zapisz w liscie na wybranej M");
    }

    void keyFreq(char c) {
        if (c == 13) {
            const double v = freqBuf.toDouble();
            if (v * 1e6 >= (double)bMin() && v * 1e6 <= (double)bMax()) {
                freqHz = (uint32_t)llround(v * 1e6);
                memIdx = -1;
                retune = true;
                screen = SCR_MAIN;
            } else {
                note(band ? "zla czestotliwosc (144-148 MHz)" : "zla czestotliwosc (430-447 MHz)");
            }
            dirty = true;
            return;
        }
        if (c == 8) {
            if (freqBuf.length()) freqBuf.remove(freqBuf.length() - 1);
            else screen = SCR_MAIN;
            dirty = true;
            return;
        }
        if (c == 'q' || c == 'Q' || c == 27) {
            screen = SCR_MAIN;
            dirty = true;
            return;
        }
        if (c == ',') c = '.';
        if (((c >= '0' && c <= '9') || (c == '.' && freqBuf.indexOf('.') < 0)) && freqBuf.length() < 10) {
            freqBuf += c;
            dirty = true;
        }
    }

    void keyMem(char c) {
        const int N = PMR_N + MEM_N;
        switch (c) {
            case 'w': case 'W': case (char)181:
                memSel = (memSel + N - 1) % N;
                break;
            case 's': case 'S': case (char)182:
                memSel = (memSel + 1) % N;
                break;
            case 13: case 'd': case 'D': case (char)183: {
                uint32_t hz;
                uint8_t w;
                if (memGet(memSel, hz, w)) {
                    freqHz = hz;
                    wIdx   = w;
                    memIdx = memSel;
                    if (memSel >= PMR_N && mem[memSel - PMR_N].ct <= CT_N) ctIdx = mem[memSel - PMR_N].ct;
                    ctOk = false;
                    retune = true;
                    screen = SCR_MAIN;
                } else {
                    note("pusta pozycja");
                }
                break;
            }
            case 'z': case 'Z':
                if (memSel >= PMR_N) {
                    mem[memSel - PMR_N].hz = freqHz;
                    mem[memSel - PMR_N].w  = wIdx;
                    mem[memSel - PMR_N].ct = ctIdx;
                    saveSettings();
                    note("zapisano " + memName(memSel) + " " + mhz(freqHz));
                } else {
                    note("PMR sa stale - wybierz M1-M20");
                }
                break;
            case 8:
                if (memSel >= PMR_N && mem[memSel - PMR_N].hz) {
                    mem[memSel - PMR_N].hz = 0;
                    if (memIdx == memSel) memIdx = -1;
                    saveSettings();
                    note("usunieto " + memName(memSel));
                }
                break;
            case 'q': case 'Q': case 27: case 'a': case 'A': case (char)180:
                screen = SCR_MAIN;
                break;
            default:
                return;
        }
        dirty = true;
    }

    void processKey(char key) {
        if (!active) return;
        if (startReq) {                             // ulamek sekundy przed startem: tylko wyjscie
            if (key == 'q' || key == 'Q' || key == 27 || key == 8) exit();
            return;
        }
        if (screen == SCR_FREQ) {
            keyFreq(key);
            return;
        }
        if (screen == SCR_MEM) {
            keyMem(key);
            return;
        }
        if (screen == SCR_INFO) {
            screen = SCR_MAIN;
            dirty = true;
            return;
        }
        if (satMode) {                              // 21.11: odbior satelity - bez nadawania i recznego strojenia
            switch (key) {
                case (char)180: exit(); return;     // kulka w lewo = powrot do satelity
                case ' ': case 'w': case 'W': case (char)181: case 's': case 'S': case (char)182:
                case 'd': case 'D': case (char)183: case 'a': case 'A': case 'f': case 'F': case 'm': case 'M':
                case 13: case 'c': case 'C': case 'v': case 'V':
                    note("satelita: Doppler stroi sam, bez nadawania");
                    return;
                default: break;
            }
        }
        if (band) {                                 // 21.11: Radio 2m - tylko odbior, bez pamieci 70 cm
            switch (key) {
                case ' ': case 'e': case 'E': case 'r': case 'R': case 'o': case 'O': case 'p': case 'P':
                    note("Radio 2m: tylko odbior (T-Deck nie nadaje na 2 m)");
                    return;
                case 'm': case 'M': case 13: case 'z': case 'Z':
                    note("Radio 2m: bez pamieci (F = MHz, W/S kanal)");
                    return;
                default: break;
            }
        }
        if (key == ' ') {                           // uzytkownik 17.11: "nadawanie zrob pod spacja"
            toggleTx();
            return;
        }
        if (key == 'q' || key == 'Q' || key == 27 || key == 8) {
            exit();
            return;
        }
        if (mode == M_TX) return;                   // w czasie nadawania tylko spacja i Q
        switch (key) {
            case 'w': case 'W': case (char)181: step(1); break;
            case 's': case 'S': case (char)182: step(-1); break;
            case (char)183: step(10); break;            // 21.11: x10 tylko kulka lewo/prawo (A/D = SQL)
            case (char)180: step(-10); break;
            case 'f': case 'F':
                freqBuf = "";
                screen = SCR_FREQ;
                break;
            case 'm': case 'M': case 13:
                memSel = memIdx >= 0 ? memIdx : 0;
                screen = SCR_MEM;
                break;
            case 'z': case 'Z': saveToFree(); break;
            case 'x': case 'X':
                wIdx = W_NEXT[wIdx % W_N];
                memIdx = -1;
                retune = true;
                break;
            case 'h': case 'H': if (vol > 0) vol--; volG = VOL_K * vol; partialArea(P_SET); return;
            case 'j': case 'J': if (vol < 10) vol++; volG = VOL_K * vol; partialArea(P_SET); return;
            case 'e': case 'E': if (micLvl > 1) micLvl--; partialArea(P_SET); return;     // 18.11: mikrofon
            case 'r': case 'R': if (micLvl < 10) micLvl++; partialArea(P_SET); return;
            // 21.11 (uzytkownik): SQL na A/D jak w APRS 2m - A wyzej (-120 -> -119), D nizej; K/L zostaja (ten sam kierunek)
            case 'd': case 'D': case 'k': case 'K': if (sqDbm > -130) sqDbm--; partialArea(P_SET); return;
            case 'a': case 'A': case 'l': case 'L': if (sqDbm < -40) sqDbm++; partialArea(P_SET); return;
            case 'o': case 'O': if (pwrDbm > -9) pwrDbm--; partialArea(P_SET); return;
            case 'p': case 'P': if (pwrDbm < 22) pwrDbm++; partialArea(P_SET); return;
            case 't': case 'T': stIdx = (uint8_t)((stIdx + 1) % ST_N); partialArea(P_SET); return;     // 18.11: krok
            case 'n': case 'N': nrOn = !nrOn; partialArea(P_SET); return;     // 18.11: redukcja szumu wl./wyl.
            case 'c': case 'C':                     // CTCSS nastepny (0 = wyl.)
                ctIdx = (uint8_t)((ctIdx + 1) % (CT_N + 1));
                ctOk = false;
                partialArea(P_LABEL);
                return;
            case 'v': case 'V':                     // CTCSS poprzedni
                ctIdx = (uint8_t)((ctIdx + CT_N) % (CT_N + 1));
                ctOk = false;
                partialArea(P_LABEL);
                return;
            case 'i': case 'I': screen = SCR_INFO; break;
            default: return;
        }
        dirty = true;
    }

    uint32_t b7F = 0;                               // 21.11: nastawy 70 cm na czas Radio 2m (2 m zapisuje sie osobno: "r2m")
    uint8_t  b7W = 1, b7St = 4, b7Ct = 0, b7V = 6;  // 21.11: tez glosnosc (2 m niezalezne od 70 cm)
    int16_t  b7Sq = -96, b7Mem = -1;
    bool     b7Nr = true;

    bool is2m() { return band == 1; }

    void band2mSave() {
        Preferences p;
        if (!p.begin("r2m", false)) return;
        p.putUInt("f", freqHz);
        p.putUChar("w", wIdx);
        p.putShort("sq", sqDbm);
        p.putUChar("st", stIdx);
        p.putBool("nr", nrOn);
        p.putUChar("ct", ctIdx);
        p.putUChar("v", vol);
        p.end();
    }

    bool band2mRestore() {                          // wyjscie z Radio 2m: zapis 2 m, nastawy 70 cm z powrotem (przed saveSettings)
        if (band != 1) return false;
        band2mSave();
        freqHz = b7F;
        wIdx = b7W;
        stIdx = b7St;
        ctIdx = b7Ct;
        sqDbm = b7Sq;
        memIdx = b7Mem;
        nrOn = b7Nr;
        vol = b7V;
        volG = VOL_K * vol;
        band = 0;
        return true;
    }

    void enter();

    void enter2m() {                                // 21.11: Radio 2m - domyslnie 145,500 MHz, 25 kHz, krok 12,5 kHz
        if (active || extOn) return;
        if (!loaded) {
            loadSettings();
            loaded = true;
        }
        b7F = freqHz;
        b7W = wIdx;
        b7St = stIdx;
        b7Ct = ctIdx;
        b7Sq = sqDbm;
        b7Mem = memIdx;
        b7Nr = nrOn;
        b7V = vol;
        uint32_t f = 145500000UL;
        uint8_t w = 2, st = 4, ct = 0, v = 6;
        int16_t sq = -96;
        bool nr = nrOn;
        Preferences p;
        if (p.begin("r2m", true)) {
            f = p.getUInt("f", f);
            w = p.getUChar("w", w);
            sq = p.getShort("sq", sq);
            st = p.getUChar("st", st);
            nr = p.getBool("nr", nr);
            ct = p.getUChar("ct", ct);
            v = p.getUChar("v", v);
            p.end();
        }
        vol = v > 10 ? 6 : v;                       // 21.11 (uzytkownik): 2 m niezalezne od 70 cm - tez glosnosc
        volG = VOL_K * vol;
        freqHz = (f < F2_MIN || f > F2_MAX) ? 145500000UL : f;
        wIdx = w % W_N;
        sqDbm = (sq < -130 || sq > -40) ? -96 : sq;
        stIdx = st % ST_N;
        nrOn = nr;
        ctIdx = ct > CT_N ? 0 : ct;
        memIdx = -1;
        band = 1;
        enter();
        if (!active) band2mRestore();
    }

    void enter() {
        if (active || extOn) return;
        if (txSrc == 8) txSrc = 0;                  // po SSTV: zwykle nadawanie z mikrofonu
        if (!loaded) {
            loadSettings();
            loaded = true;
        }
        // 18.11 (uzytkownik: "modul radia uruchamia sie 1-5-10 s, ma natychmiast"): enter() wolane z klawiatury W SRODKU
        // obiegu petli trackera - po powrocie szly jeszcze odbior LoRa, kolejka wiadomosci APRS i ekran trackera, a
        // zadanie radia juz trzymalo szyne SPI: ekran trackera czekal na nia do pierwszej proby drugiej strony LO
        // (do ~10 s ciszy, licznik zostawal z poprzedniego wejscia - stad raz 1 s, raz 10 s). Teraz tylko zgloszenie;
        // start() na poczatku nastepnego obiegu w galezi Radio70: najpierw obraz, potem radio i zadanie.
        enterMs     = millis();
        active      = true;
        startReq    = true;
        screen      = SCR_MAIN;
        msg         = "";
        mode        = M_IDLE;
        menuDisplay = 0;
    }

    void start() {                                  // z loop() (galaz Radio70 petli glownej), zadanie radia jeszcze nie dziala
        startReq = false;
        volG = VOL_K * vol;
        TFTCANVAS_Utils::invalidate();              // stan ST7789 od nowa (szyna wolna: radio jeszcze w LoRa, bez zadania)
        drawMain(false);
        TFTCANVAS_Utils::push();                    // obraz Radio70 od razu, przed konfiguracja radia
        if (!engineStart()) {
            active = false;
            TFTCANVAS_Utils::invalidate();
            return;
        }
        #ifdef HAS_APRS2                            // 21.11: dekoder APRS w tle na tej samej fonii (ramki do modulu APRS 2m)
            if (!tapBuf) tapBuf = (int16_t*)heap_caps_malloc(TAP_N * sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
            if (tapBuf) {
                tapR = tapW = 0;
                #ifdef HAS_SAT
                    APRS2_Utils::bgBegin(satMode ? APRS2_Utils::SRC_SAT : APRS2_Utils::SRC_R70,
                                         satMode ? SAT_Utils::trackName() : (band ? "Radio2m" : "Radio70"));
                #else
                    APRS2_Utils::bgBegin(APRS2_Utils::SRC_R70, band ? "Radio2m" : "Radio70");
                #endif
                bgSeen = 0;
                bgOn = true;
                extTap = true;
            }
        #endif
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "R70", "Radio70 wlaczone (LoRa APRS wstrzymany)");
        #ifdef DEV_DIAG
            Serial.printf("#R70START %lu ms od klawisza\n", (unsigned long)(millis() - enterMs));
        #endif
    }

    bool engineStart() {                            // radio FSK + zadanie "r70" w odbiorze (z petli glownej, szyna wolna)
        const float f0 = freqHz < 150000000UL ? 433.0f : freqHz / 1000000.0f;   // 21.11: 2 m - RadioLib odrzuca < 150 MHz
        const int16_t st = radio.beginFSK(f0, 4.8f, 5.0f, W_BW[wIdx], 0, 16, RADIO_TCXO_VOLTAGE);
        if (st != RADIOLIB_ERR_NONE) {
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_ERROR, "R70", "beginFSK blad %d", (int)st);
            LoRa_Utils::setup();
            return false;
        }
        radio.setDio2AsRfSwitch(true);
        radio.setRxBoostedGainMode(true);
        radio.setCRC(0);
        radio.setWhitening(false);
        radio.setDataShaping(RADIOLIB_SHAPING_NONE);
        radio.standby();
        if (freqHz < 300000000UL) radio.calibrateImageRejection(143.0f, 147.0f);    // 21.11: 2 m (eksperyment)
        else radio.calibrateImageRejection(429.0f, 448.0f);
        calBand = freqHz < 300000000UL ? 1 : 0;
        if (!bus) bus = xSemaphoreCreateMutex();
        divR = spiFrequencyToClockDiv(8000000);
        divX = spiFrequencyToClockDiv(16000000);
        divT = spiFrequencyToClockDiv(SPI_FREQUENCY);
        dirty   = false;                            // obraz juz jest (wyzej); S-metr dochodzi kawalkami z zadania
        partial = false;
        partMask = 0;
        stripY  = -1;
        sendRow = -1;
        lastMeterMs = millis();
        nChunks = nGaps = nGapSamples = nI2sDrop = 0;
        engQuit = false;
        engDone = false;
        retune  = false;
        mode    = M_RX;
        disableCore0WDT();                          // zadanie probkuje bez przerwy (IDLE0 nie dostaje czasu)
        if (xTaskCreatePinnedToCore(engineFn, "r70", 6144, nullptr, 3, &engTask, 0) != pdPASS) {
            enableCore0WDT();
            engDone = true;
            mode = M_IDLE;
            LoRa_Utils::setup();
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_ERROR, "R70", "brak pamieci na zadanie radia");
            return false;
        }
        return true;
    }

    void engineStop() {                             // zadanie stop, radio z powrotem w LoRa APRS
        mode    = M_IDLE;
        engQuit = true;
        const uint32_t t0 = millis();
        while (!engDone && millis() - t0 < 1500) delay(5);
        engTask = nullptr;
        micClose();
        enableCore0WDT();
        recOn  = false;
        radio.standby();
        LoRa_Utils::setup();
        displayWake();
        operationDone = true;
        transmitFlag  = true;
    }

    void exit() {
        if (!active) return;
        if (startReq) {                             // wyjscie przed startem (radio jeszcze w LoRa APRS, bez zadania)
            startReq = false;
            active   = false;
            menuDisplay = 0;
            TFTCANVAS_Utils::invalidate();
            band2mRestore();                        // 21.11: Radio 2m - nastawy 70 cm wracaja
            const bool ws = satRestore();
            (void)ws;
            #ifdef HAS_SAT
                if (ws) SAT_Utils::resumeDetail();
            #endif
            return;
        }
        engineStop();
        #ifdef HAS_APRS2
            if (bgOn) {
                bgOn = false;
                extTap = false;
                APRS2_Utils::bgEnd();
            }
        #endif
        active = false;
        band2mRestore();                            // 21.11: Radio 2m - zapis 2 m osobno, nastawy 70 cm wracaja
        const bool ws = satRestore();               // nastawy uzytkownika przed zapisem (nie czestotliwosc satelity)
        (void)ws;
        saveSettings();
        menuDisplay   = 0;
        TFTCANVAS_Utils::invalidate();
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "R70", "Radio70 wylaczone");
        #ifdef HAS_SAT
            if (ws) SAT_Utils::resumeDetail();      // 21.11: powrot do szczegolow satelity
        #endif
    }

    // ------------------------------------------------------------------ usluga dla SSTV (ext)

    void micTaskFn(void*) {                         // mikrofon -> pierscien (zadanie: petla glowna nie gubi probek)
        static int16_t mb[2 * 128];
        while (micTaskRun) {
            size_t got = 0;
            i2s_read(MIC_I2S_PORT, mb, sizeof(mb), &got, pdMS_TO_TICKS(50));
            const int n = (int)(got / 4);           // ramka = MIC1 + MIC2 po 16 bit
            for (int i = 0; i < n; i++) {
                int32_t v = (int32_t)mb[2 * i] * 4;  // mikrofon T-Decka jest cichy: x4 (z nasyceniem)
                if (v > 32767) v = 32767;
                else if (v < -32768) v = -32768;
                tapPut((int16_t)v);
            }
        }
        micTaskDone = true;
        vTaskDelete(nullptr);
    }

    uint8_t userVol() {                             // 21.11 (uzytkownik: "glosnosc skala tak samo jak w radio 70")
        if (!loaded) {
            loadSettings();
            loaded = true;
        }
        return extOn ? bkV : vol;
    }

    void setUserVol(uint8_t v) {
        if (!loaded) {
            loadSettings();
            loaded = true;
        }
        if (v > 10) v = 10;
        if (extOn) bkV = v;                         // po wyjsciu z modulu Radio70 wroci z ta glosnoscia
        else vol = v;
        Preferences p;
        if (p.begin("r70", false)) {
            p.putUChar("v", v);
            p.end();
        }
    }

    bool extBegin(uint32_t hz, uint8_t w, int8_t pwr, uint8_t volume, uint8_t src) {
        if (active || extOn) return false;
        if (!loaded) {
            loadSettings();
            loaded = true;
        }
        if (!tapBuf) tapBuf = (int16_t*)heap_caps_malloc(TAP_N * sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!tapBuf) return false;
        bkF = freqHz; bkW = wIdx; bkP = pwrDbm; bkSq = sqDbm; bkV = vol; bkCt = ctIdx; bkSide = autoSide;
        freqHz = fOk(hz) ? hz : 433400000UL;        // 21.11: tez 2 m (tylko odbior, APRS 2m)
        wIdx   = w % W_N;
        pwrDbm = pwr;
        vol    = volume;
        volG   = VOL_K * vol;
        ctIdx  = 0;
        tapR = tapW = 0;
        tapOver = 0;
        extSrc = src;
        extOn  = true;
        bool ok;
        if (src == 1) {                             // mikrofon: radio zostaje w LoRa (bez zadania radia)
            ok = micOpen();
            if (!ok) logger.log(logging::LoggerLevel::LOGGER_LEVEL_ERROR, "R70", "SSTV: mikrofon (ES7210 / I2S1) nie ruszyl");
            if (ok) {
                micTaskRun  = true;
                micTaskDone = false;
                if (xTaskCreatePinnedToCore(micTaskFn, "r70mic", 3072, nullptr, 2, nullptr, 0) != pdPASS) {
                    micTaskRun = false;
                    micTaskDone = true;
                    micClose();
                    ok = false;
                }
            }
        } else {
            ok = engineStart();
        }
        if (ok) {
            extTap = true;
            return true;
        }
        extOn = false;
        freqHz = bkF; wIdx = bkW; pwrDbm = bkP; sqDbm = bkSq; vol = bkV; ctIdx = bkCt;
        return false;
    }

    void extEnd() {
        if (!extOn) return;
        extTap = false;
        tapNoGate = false;
        if (extSrc == 1) {
            micTaskRun = false;
            const uint32_t t0 = millis();
            while (!micTaskDone && millis() - t0 < 500) delay(5);
            micClose();
        } else {
            engineStop();
        }
        extGen = nullptr;
        extOn  = false;
        if (txSrc == 8) txSrc = 0;
        freqHz = bkF; wIdx = bkW; pwrDbm = bkP; sqDbm = bkSq; vol = bkV; ctIdx = bkCt; autoSide = bkSide;
        volG = VOL_K * vol;
    }

    bool extActive()                { return extOn; }
    uint8_t extSource()             { return extSrc; }
    void extTune(uint32_t hz, uint8_t w) {
        if (!extOn) return;
        freqHz = fOk(hz) ? hz : freqHz;
        wIdx   = w % W_N;
        retune = true;
    }

    void extTuneDoppler(uint32_t hz) {              // 21.11: SSTV z satelity - krok Dopplera bez zerowania toru odbioru
        if (!extOn || !fOk(hz)) return;
        freqHz = hz;
        retuneSoft = true;
        retune = true;
    }
    void extSetVol(uint8_t v)       { vol = v > 10 ? 10 : v; volG = VOL_K * vol; }
    void extSetPwr(int8_t p)        { pwrDbm = p < -9 ? -9 : (p > 22 ? 22 : p); }
    float extRssi()                 { return rssiMean; }
    bool extSignal()                { return sigOpen; }
    bool extSqOpen()                { return sqOpen; }
    void extSetSql(int16_t dbm)     { extSqDbm = dbm < -130 ? -130 : (dbm > -40 ? -40 : dbm); }
    void extTapNoSql(bool on)       { tapNoGate = on; }
    uint32_t extOverruns()          { return tapOver; }

    int extRead(int16_t* out, int maxN) {           // probki odczepu (16 kHz) od ostatniego odczytu
        if (!tapBuf) return 0;
        uint32_t r = tapR;
        const uint32_t w = tapW;
        __sync_synchronize();
        int n = 0;
        while (r != w && n < maxN) out[n++] = tapBuf[(r++) & (TAP_N - 1)];
        tapR = r;
        return n;
    }

    bool extTx(float (*gen)(void*), void* ctx, uint32_t (*quiet)(void*)) {   // nadawanie z generatora (tylko odbiornik)
        if (!extOn || extSrc != 0 || mode != M_RX) return false;
        if (freqHz < 300000000UL) return false;     // 21.11: 2 m - T-Deck NIGDY nie nadaje (filtr 433 przepuszcza harmoniczne)
        extQuiet  = quiet;
        extGen    = gen;
        extCtx    = ctx;
        extGenEnd = false;
        txSrc     = 8;
        txTimedOut = false;
        mode      = M_TX;
        return true;
    }
    bool extTxBusy()                { return extOn && (mode == M_TX || engMode == M_TX); }
    void extTxStop()                { if (mode == M_TX) mode = M_RX; }
    bool extTxDone()                { return extGenEnd; }

    void extRect(int x0, int x1, int y0, int y1) {  // prostokat ekranu: odbior / nadawanie SSTV - zadanie, mikrofon - od razu
        g_framePushN = g_framePushN + 1;        // 22.11: strona WWW - ekran zmieniony (silnik wysle wiersze)
        if (!extOn) return;
        if (extSrc == 0) {
            if (txSrc == 8 && (mode == M_TX || engMode == M_TX)) txQueue(x0, x1, y0, y1);
            else if (mode == M_RX && engMode == M_RX) requestRect(x0, x1, y0, y1);
        } else {
            TFTCANVAS_Utils::pushRegion(x0, y0, x1 - x0, y1 - y0);   // mikrofon: szyna wolna
        }
    }

    void extRows(int y0, int y1) {                  // wiersze ekranu: przy odbiorze wysyla zadanie (bez luk w fonii)
        extRect(0, 320, y0, y1);
    }

    // 20.11 (uzytkownik: "na ekranie SSTV glosnosc, moc, sql i inne parametry sie nie zmieniaja do czasu nadania"):
    // prostokat od razu przez szyne SPI - ta sama droga co pelny obraz po nadawaniu (on pokazywal nowe wartosci); przy
    // odbiorze luka w fonii na czas wysylki (kolumna ustawien SSTV ~6 ms), tylko po klawiszu
    void extPushRect(int x0, int x1, int y0, int y1) {
        g_framePushN = g_framePushN + 1;        // 22.11: strona WWW - ekran zmieniony (silnik wysle wiersze)
        if (!extOn) return;
        if (extSrc == 0 && engTask && mode == M_RX && engMode == M_RX) {
            if (!busTake(60)) {
                requestRect(x0, x1, y0, y1);        // szyna nie przyszla: zwykla droga przez zadanie
                return;
            }
            uiPushOk++;
            displayNop();                           // zbocze zegara po radiu "zjada" NOP, nie obraz
            TFTCANVAS_Utils::pushRegion(x0, y0, x1 - x0, y1 - y0);
            busGive();
        } else if (extSrc == 1) {
            TFTCANVAS_Utils::pushRegion(x0, y0, x1 - x0, y1 - y0);   // mikrofon: szyna wolna
        } else {
            extRect(x0, x1, y0, y1);
        }
    }

    bool extBusHeld = false;

    bool extBusTake(uint32_t ms) {                  // szyna SPI dla petli glownej (karta SD) - przy odbiorze luka w fonii
        if (!extOn || extSrc != 0 || !engTask) return true;         // bez silnika radia szyna wolna
        if (mode == M_TX || engMode == M_TX) return false;          // nadajnik trzyma szyne
        extBusHeld = busTake(ms);
        return extBusHeld;
    }

    void extBusGive() {
        if (!extBusHeld) return;
        extBusHeld = false;
        busGive();
    }

    void extBeep(uint16_t hz, uint16_t ms) {        // ton przez glosnik silnika (odbiornik); bez silnika - zwykly sygnal
        if (extOn && extSrc == 0 && spkOn) {
            beepInc = (uint32_t)((float)hz * 268435.456f);
            beepPh  = 0;
            beepN   = (uint32_t)ms * 16;
        } else {
            NOTIFICATION_Utils::playTone(hz, (uint8_t)(ms > 250 ? 250 : ms));
        }
    }

    uint32_t extTxPieces()          { return stTxPieces; }
    uint32_t extTapCount()          { return tapW; }
    bool extMicOk()                 { return micOn && !micTaskDone; }
    bool extRowsIdle()              { return stripY < 0 && sendRow < 0; }

    void extPushAll() {                             // pelny obraz (przy odbiorze: luka ~40 ms w fonii)
        g_framePushN = g_framePushN + 1;        // 22.11: strona WWW - ekran zmieniony (silnik wysle wiersze)
        if (extOn && extSrc == 0 && engTask) pushAll();
        else TFTCANVAS_Utils::push();
    }

    // 20.11 (uzytkownik: "wpisujac freq do SSTV chcialbym miec odnosnik do pamieci M ... te same pamieci co na radio70")
    int memCount() { return PMR_N + MEM_N; }

    bool memEntry(int k, uint32_t& hz, uint8_t& w, String& name) {
        if (!loaded) {
            loadSettings();
            loaded = true;
        }
        name = (k >= 0 && k < PMR_N + MEM_N) ? memName(k) : String("");
        return memGet(k, hz, w);
    }

    // 20.11 (uzytkownik: "na ekranie skanera pmr ... dodaj skrot r na danej transmisji ... przelaczy ze skanera na radio70
    // na dany kanal"): czestotliwosc i szerokosc z WIDMA, CTCSS wylaczony (skaner slyszy kazdy ton), etykieta PMR n / Mn
    // sama z czestotliwosci (drawLabel); dalej jak wejscie z menu (start w nastepnym obiegu petli)
    // 21.11 (uzytkownik: "do satelit, oprocz z odbior sstv chcialbym miec dodane r jak radio, aby tez sluchac satelity"):
    // Radio70 na czestotliwosci satelity, Doppler z SAT_Utils::trackHz co 0,5 s (przestrojenie od 500 Hz - kazde to
    // krotka przerwa odbioru), SQL otwarty, bez CTCSS, BEZ nadawania i recznego strojenia. Nastawy uzytkownika
    // (czestotliwosc, szerokosc, SQL, pamiec, CTCSS) wracaja po wyjsciu; Q wraca do szczegolow satelity.
    void enterSat(uint32_t hz, uint8_t w) {
        if (active || extOn) return;
        if (!loaded) {
            loadSettings();
            loaded = true;
        }
        if (!fOk(hz)) return;                       // 21.11: tez 2 m (ISS 145,8 - tylko odbior)
        sbF = freqHz;
        sbW = wIdx;
        sbSq = sqDbm;
        sbMem = memIdx;
        sbCt = ctIdx;
        sbNr = nrOn;
        nrOn = false;                               // 21.11: NR na samym szumie (otwarty SQL) "smiesznie gra" - N wlacza
        satShowHz = hz;
        satMode = true;
        freqHz = hz;
        wIdx = w % W_N;
        memIdx = -1;
        ctIdx = 0;
        ctOk = false;
        sqDbm = -130;                               // sygnal slaby i zmienny: blokada otwarta (K/L zmienia)
        satTuned = hz;
        satTickMs = satLineMs = 0;
        satLine = "";
        enter();
    }

    void enterAt(uint32_t hz, uint8_t w) {
        if (active || extOn) return;
        if (!loaded) {
            loadSettings();
            loaded = true;
        }
        if (hz >= F_MIN && hz <= F_MAX) {
            freqHz = hz;
            wIdx   = w % W_N;
            memIdx = -1;
            ctIdx  = 0;
            ctOk   = false;
        }
        enter();
    }

    void ctDetect() {                               // petla glowna co 200 ms (~0,3 ms obliczen, rdzen 1)
        static float   x[CT_WIN];
        static uint8_t miss = 0;
        const uint32_t w = ctW;
        if (w < (uint32_t)CT_WIN) return;
        float mean = 0;
        for (int i = 0; i < CT_WIN; i++) {
            x[i] = ctBuf[(w - CT_WIN + i) & (CT_BUF - 1)];
            mean += x[i];
        }
        mean /= CT_WIN;
        float tot = 0;
        for (int i = 0; i < CT_WIN; i++) {
            x[i] -= mean;
            tot += x[i] * x[i];
        }
        int   best = 0;
        float bp = 0;
        for (int k = 0; k < CT_N; k++) {
            const float cf = 2.0f * cosf(6.2831853f * CT_HZ[k] / 2000.0f);
            float s1 = 0, s2 = 0;
            for (int i = 0; i < CT_WIN; i++) {
                const float s0 = x[i] + cf * s1 - s2;
                s2 = s1;
                s1 = s0;
            }
            const float p = s1 * s1 + s2 * s2 - cf * s1 * s2;
            if (p > bp) {
                bp = p;
                best = k + 1;
            }
        }
        ctRatio = tot > 1e-12f ? bp / (tot * (CT_WIN / 2.0f)) : 0;  // czysty ton = 1
        if (ctRatio > 0.4f && sigOpen) {
            ctDet = (uint8_t)best;
            miss = 0;
        } else if (++miss >= 2) {
            ctDet = 0;
        }
        ctOk = ctIdx && ctDet == ctIdx;
    }

    void loop() {
        if (!active) return;
        if (startReq) {
            start();
            return;
        }
        while (joyT != joyH) {
            const char k = joyQ[joyT];
            joyT = (uint8_t)((joyT + 1) & 7);
            processKey(k);
            if (!active) return;
        }
        if (micOn && mode != M_TX && engMode != M_TX) micClose();
        if (txTimedOut && mode != M_TX) {
            txTimedOut = false;
            note("limit 3 min - koniec nadawania");
        }
        if (mode == M_TX || engMode == M_TX) return;        // szyna u nadajnika
        #ifdef HAS_APRS2
            if (bgOn) {                             // 21.11: APRS w tle - ramki do modulu APRS 2m, napis na pasku pomocy
                static int16_t ab[512];
                int n, guard = 0;
                while ((n = extRead(ab, 512)) > 0 && guard++ < 48) APRS2_Utils::bgFeed(ab, n);
                if (APRS2_Utils::bgFrames() != bgSeen) {
                    bgSeen = APRS2_Utils::bgFrames();
                    msg = "APRS: " + APRS2_Utils::bgLast();
                    msgMs = millis();
                    if (screen == SCR_MAIN && !dirty) partialArea(P_HELP);     // bez pelnego przerysowania (luka w fonii)
                    else dirty = true;
                }
            }
        #endif
        #ifdef HAS_SAT
            if (satMode && mode == M_RX && millis() - satTickMs >= 500) {    // 21.11: Doppler satelity
                satTickMs = millis();
                uint32_t hz;
                if (SAT_Utils::trackHz(hz)) {
                    if (labs((long)hz - (long)satTuned) >= 500 && fOk(hz)) {
                        freqHz = hz;
                        satTuned = hz;
                        retuneSoft = true;
                        retune = true;
                    }
                    if (millis() - satLineMs >= 1000) {     // 21.11: duza czestotliwosc z Dopplerem + linia el / Doppler
                        satLineMs = millis();               // (tylko te pasy ekranu - bez luki w fonii)
                        satShowHz = hz;
                        satLine = SAT_Utils::trackText() + "  nominalna " + mhz(SAT_Utils::trackF0());
                        if (screen == SCR_MAIN) partialArea(P_CT | P_FREQ);
                    }
                }
            }
        #endif
        if (msg.length() && millis() - msgMs > 4000) {
            msg = "";
            if (screen == SCR_MAIN && !dirty) {     // tylko pasek pomocy (bez pelnego przerysowania = luki w fonii)
                partialArea(P_HELP);
            } else {
                dirty = true;
            }
        }
        if (dirty) {
            dirty = false;
            partial = false;
            partMask = 0;
            draw();
            pushAll();
            lastMeterMs = millis();
            return;
        }
        if (mode == M_RX && millis() - ctMs >= 200) {   // CTCSS: rozpoznanie tonu co 200 ms (okno 0,4 s)
            ctMs = millis();
            const uint8_t prev = ctDet;
            ctDetect();
            const uint8_t ctn = ctIdx ? ctIdx : ctDet;  // ton do wyciecia z fonii
            ctNotchHz = ctn ? CT_HZ[ctn - 1] : 0.0f;
            if (ctDet != prev && screen == SCR_MAIN) partialArea(P_CT);
            static int32_t afcShown = 0;
            if (afcHz != afcShown && screen == SCR_MAIN) {
                afcShown = afcHz;
                partialArea(P_AFC);
            }
        }
        // 20.11 (uzytkownik: "na ekranie radio70 ... jak zmieniam parametry to wystepuja bugi podczas rysowania, w roznych
        // miejscach skacze lekko ekran"): obszar byl czyszczony i rysowany od razu, a zadanie radia w tym samym czasie
        // wysylalo z bufora wiersze (poprzedniej zmiany albo S-metra) = na ekran szly wiersze w polowie narysowane. Teraz
        // jak S-metr: rysowanie dopiero, gdy zadanie nic nie wysyla (najdalej ~0,2 s po klawiszu).
        if (partial && screen == SCR_MAIN && mode != M_TX && (!engTask || (stripY < 0 && sendRow < 0))) {
            const uint8_t m = partMask;
            partMask = 0;
            partial  = false;
            if (m & P_LABEL) { drawLabel(); requestRows(A_LABEL0, A_LABEL1); }
            if (m & P_SET)   { drawSet();   requestRows(A_SET0, A_SET1); }
            if (m & P_CT)    { drawCt();    requestRows(A_CT0, A_CT1); }
            if (m & P_FREQ)  { drawBigFreq(false); requestRows(A_FREQ0, A_FREQ1); }
            if (m & P_AFC)   { drawAfc();   requestRows(A_AFC0, A_AFC1); }
            if (m & P_HELP)  { drawHelp();  requestRows(A_HELP0, A_HELP1); }
        } else if (partial && screen != SCR_MAIN) {
            partMask = 0;
            partial  = false;
        }
        // S-metr: dopiero gdy zadanie nic nie wysyla (inaczej przerysowanie w trakcie wysylki = poszarpany pasek)
        if (screen == SCR_MAIN && meterOn && millis() - lastMeterMs > 500 && stripY < 0 && sendRow < 0) {
            lastMeterMs = millis();
            drawMeter();                            // do bufora; wysyla zadanie radia po 1 wierszu
            uiPushTry++;
            requestRows(MY, MY + MH);
        }
    }

    // ------------------------------------------------------------------ test przez USB (DEV_DIAG)

    void serialCommand(const String& l) {
        if (l == "#R70") {
            Serial.printf("#R70T szyna_max=%lu us spozn_w_porcji=%lu (max %lu us) busy=%lu (max %lu us) busy_10ms=%lu luki 1-3/4-15/16-63/64+ "
                          "= %lu/%lu/%lu/%lu ekran %lu/%lu kawalki %lu (max %lu us) spoznienia %lu bt=%d\n",
                          (unsigned long)stBusWaitMax, (unsigned long)stLateIn,
                          (unsigned long)stLateInMax, (unsigned long)stBusyN, (unsigned long)stBusyMax, (unsigned long)stBusyTo, (unsigned long)stGap[0],
                          (unsigned long)stGap[1], (unsigned long)stGap[2], (unsigned long)stGap[3], (unsigned long)uiPushOk,
                          (unsigned long)uiPushTry, (unsigned long)stPieces, (unsigned long)stPieceMax, (unsigned long)stMissEv,
                          bluetoothActive ? 1 : 0);
            Serial.printf("#R70CTS ct=%u det=%u ok=%d wsk=%.2f sygnal=%d ogony=%lu\n", (unsigned)ctIdx, (unsigned)ctDet,
                          ctOk ? 1 : 0, (double)ctRatio, sigOpen ? 1 : 0, (unsigned long)stCut);
            Serial.printf("#R70AFCS afc=%d popr=%ld Hz pomiary=%lu pominiete=%lu ostatni %.1f/%.1f roznica %.2f dB\n",
                          afcOn ? 1 : 0, (long)afcHz, (unsigned long)stAfc, (unsigned long)stAfcSkip, (double)stAfcCur,
                          (double)stAfcOther, (double)stAfcD);
            Serial.printf("#R70AFCM male=%lu bez_ciszy=%lu\n", (unsigned long)stAfcSmall,   // 19.11: strefa martwa < 500 Hz,
                          (unsigned long)stAfcNoQuiet);                                    // brak ciszy w 2 s
            Serial.printf("#R70SD strona=%d auto=%d proby=%lu zmiany=%lu ostatnia %.1f/%.1f fonia=%.2f prog=%.2f\n", (int)side,
                          autoSide ? 1 : 0, (unsigned long)stProbe, (unsigned long)stSideSw, (double)stProbeCur,
                          (double)stProbeOther, (double)audNow, (double)audSilent);
            Serial.printf("#R70T2 arw_zamr=%d stopien=%u naprawy=%lu uzbrojenia=%lu kawalek_sr=%.1f us obrobka_sr=%.1f us (max %lu) "
                          "silny=%d/%lu zamr_silny=%lu (+%ld Hz, %.0f/%.0f dBm, zamr %d, 08A7=%02X)\n",
                          agcFrz ? 1 : 0, (unsigned)agcStep, (unsigned long)stAgcFix, (unsigned long)stRearm, stPieces ? (double)stPieceSum / stPieces : 0.0,
                          stProcN ? (double)stProcSum / stProcN : 0.0, (unsigned long)stProcMax, strongOn ? 1 : 0, (unsigned long)stStrong,
                          (unsigned long)stStrongFrz, (long)strongAdd, (double)strongOnDbm, (double)strongOffDbm, strongFrz ? 1 : 0,
                          (unsigned)agcReg08A7);
            Serial.printf("#R70 akt=%d tryb=%d/%d f=%lu szer=%u rssi=%.1f sq=%d otw=%d vol=%u moc=%d porcje=%lu luki=%lu "
                          "brak=%lu i2s=%lu tx=%lu spozn=%lu mic_brak=%lu zrodlo=%u plik=%lu nagr=%lu/%lu ekran=%d\n",
                          active ? 1 : 0, (int)mode, (int)engMode, (unsigned long)freqHz, (unsigned)W_HZ[wIdx],
                          (double)rssiMean, (int)sqDbm, sqOpen ? 1 : 0, (unsigned)vol, (int)pwrDbm,
                          (unsigned long)nChunks, (unsigned long)nGaps, (unsigned long)nGapSamples, (unsigned long)nI2sDrop,
                          (unsigned long)txUpd, (unsigned long)txLate, (unsigned long)micUnder, (unsigned)txSrc,
                          (unsigned long)upLen, (unsigned long)recLen, (unsigned long)recCap, (int)screen);
        } else if (l.startsWith("#R70SWEEP ")) {
            float bwk = 11.7f;
            long a = 0, b = 20000, st = 250;
            sscanf(l.c_str() + 10, "%f %ld %ld %ld", &bwk, &a, &b, &st);
            if (!active || st <= 0 || b < a || (b - a) / st > 400) {
                Serial.print("#R70SWEEP blad\n");
                return;
            }
            const Mode pm = mode;
            mode = M_IDLE;
            const uint32_t t0 = millis();
            while (engMode != M_IDLE && millis() - t0 < 500) delay(1);
            xSemaphoreTake(bus, portMAX_DELAY);
            radio.standby();
            const int16_t e = radio.setRxBandwidth(bwk);
            for (long off = a; off <= b; off += st) {
                radio.standby(RADIOLIB_SX126X_STANDBY_XOSC);
                radio.setRfFrequency(frfOf((uint32_t)((long)freqHz - off)));
                radio.setRx(RADIOLIB_SX126X_RX_TIMEOUT_INF);
                delay(4);
                SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
                writeReg(0x089B, 0);
                uint32_t s = 0, s2 = 0;
                for (int i = 0; i < 128; i++) {
                    const uint8_t r = rssiRaw();
                    s += r;
                    s2 += (uint32_t)r * r;
                    delayMicroseconds(16);
                }
                SPI.endTransaction();
                const float m = s / 128.0f, var = s2 / 128.0f - m * m;
                Serial.printf("#R70S %ld %.2f %.2f\n", off, -0.5f * m, 0.5f * sqrtf(var > 0 ? var : 0));
            }
            xSemaphoreGive(bus);
            Serial.printf("#R70SWEEP koniec %d\n", (int)e);
            retune = true;
            mode = pm;
        } else if (l.startsWith("#R70REGT ")) {
            long oa = 7500, ob = 6500;
            int per = 320, n = 6400;
            sscanf(l.c_str() + 9, "%ld %ld %d %d", &oa, &ob, &per, &n);
            if (!active || n < 100 || n > 64000 || per < 2) {
                Serial.print("#R70REGT blad\n");
                return;
            }
            if (recBuf && recAlloc < (uint32_t)n) {
                heap_caps_free(recBuf);
                recBuf = nullptr;
                recAlloc = 0;
            }
            if (!recBuf) {
                recBuf = (int16_t*)heap_caps_malloc((size_t)n * 2, MALLOC_CAP_SPIRAM);
                recAlloc = recBuf ? (uint32_t)n : 0;
            }
            if (!recBuf) {
                Serial.print("#R70REGT brak pamieci\n");
                return;
            }
            recOn = false;
            const Mode pm = mode;
            mode = M_IDLE;
            const uint32_t t0 = millis();
            while (engMode != M_IDLE && millis() - t0 < 500) delay(1);
            xSemaphoreTake(bus, portMAX_DELAY);
            radio.standby();
            radio.setRxBandwidth(bwOver > 0 ? bwOver : W_BW[wIdx]);
            radio.standby(RADIOLIB_SX126X_STANDBY_XOSC);
            radio.setRfFrequency(frfOf((uint32_t)((long)freqHz - oa)));
            radio.setRx(RADIOLIB_SX126X_RX_TIMEOUT_INF);
            delay(4);
            SPI.beginTransaction(SPISettings(16000000, MSBFIRST, SPI_MODE0));
            writeReg(0x089B, rssiAvg);
            const uint32_t fa = frfOf((uint32_t)((long)freqHz - oa)), fb = frfOf((uint32_t)((long)freqHz - ob));
            uint8_t* rb = (uint8_t*)recBuf;
            uint32_t nextQ = micros() << 2, wMax = 0;
            bool sw = false;
            for (int i = 0; i < n; i++) {
                while ((int32_t)((micros() << 2) - nextQ) < 0) {}
                nextQ += 125;
                if (i > 0 && i % per == 0) {
                    sw = !sw;
                    const uint32_t f = sw ? fb : fa;
                    const uint8_t c[7] = {0x0D, 0x08, 0x8B, (uint8_t)(f >> 24), (uint8_t)(f >> 16), (uint8_t)(f >> 8), (uint8_t)f};
                    const uint32_t a = micros();
                    spiCmd(c, nullptr, 7);
                    while (gpio_get_level((gpio_num_t)RADIO_BUSY_PIN)) {}
                    if (micros() - a > wMax) wMax = micros() - a;
                }
                rb[i] = rssiRaw();
            }
            SPI.endTransaction();
            xSemaphoreGive(bus);
            recLen = (uint32_t)n;
            recCap = (uint32_t)n;
            recRaw = true;
            Serial.printf("#R70REGT koniec %d zapis max %lu us\n", n, (unsigned long)wMax);
            retune = true;
            mode = pm;
        } else if (l.startsWith("#R70RD ")) {       // test: rejestry SX1262 w odbiorze (hex adres, liczba <= 512)
            unsigned a = 0, n = 16;
            sscanf(l.c_str() + 7, "%x %u", &a, &n);
            if (!active || n == 0 || n > 512) {
                Serial.print("#R70RD blad\n");
                return;
            }
            static uint8_t rb[512];
            if (!busTake(200)) {
                Serial.print("#R70RD szyna zajeta\n");
                return;
            }
            SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
            readRegs((uint16_t)a, rb, (int)n);
            const uint8_t rs = rssiRaw();
            SPI.endTransaction();
            busGive();
            for (unsigned i = 0; i < n; i += 32) {
                char line[100];
                int h = snprintf(line, sizeof(line), "#R70RD %04X ", a + i);
                for (unsigned k = i; k < n && k < i + 32; k++) h += snprintf(line + h, sizeof(line) - h, "%02X", rb[k]);
                line[h++] = '\n';
                line[h] = 0;
                Serial.print(line);
            }
            Serial.printf("#R70RDEND rssi %.1f\n", -0.5f * rs);
        } else if (l.startsWith("#R70WR ")) {       // test: zapis rejestru teraz (hex adres, hex wartosc)
            unsigned a = 0, v = 0;
            if (!active || sscanf(l.c_str() + 7, "%x %x", &a, &v) != 2) {
                Serial.print("#R70WR blad\n");
                return;
            }
            if (!busTake(200)) {
                Serial.print("#R70WR szyna zajeta\n");
                return;
            }
            uint8_t b = 0;
            SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
            writeReg((uint16_t)a, (uint8_t)v);
            readRegs((uint16_t)a, &b, 1);
            SPI.endTransaction();
            busGive();
            Serial.printf("#R70WR %04X %02X -> %02X\n", a, v, b);
        } else if (l.startsWith("#R70WRX ")) {      // test: rejestr ustawiany po kazdym wejsciu w odbior (0 0 = czysc)
            unsigned a = 0, v = 0;
            sscanf(l.c_str() + 8, "%x %x", &a, &v);
            if (a == 0) xN = 0;
            else if (xN < 8) {
                xA[xN] = (uint16_t)a;
                xV[xN] = (uint8_t)v;
                xN++;
            }
            retune = true;
            Serial.printf("#R70WRX %u\n", (unsigned)xN);
        } else if (l == "#R70SPICHK") {          // test: SPI2 w transakcji TFT_eSPI vs kawalki ekranu wprost
            if (!active || !busTake(300)) {
                Serial.print("#R70SPICHK blad\n");
                return;
            }
            tft.startWrite();
            const uint32_t c1 = GPSPI2.clock.val, i1 = GPSPI2.misc.ck_idle_edge, o1 = GPSPI2.user.ck_out_edge,
                           w1 = GPSPI2.ctrl.wr_bit_order, r1 = GPSPI2.ctrl.rd_bit_order;
            tft.endWrite();
            spiTransaction(SPI.bus(), divT, SPI_MODE3, SPI_MSBFIRST);
            const uint32_t c2 = GPSPI2.clock.val, i2 = GPSPI2.misc.ck_idle_edge, o2 = GPSPI2.user.ck_out_edge,
                           w2 = GPSPI2.ctrl.wr_bit_order, r2 = GPSPI2.ctrl.rd_bit_order;
            spiEndTransaction(SPI.bus());
            spiTransaction(SPI.bus(), divR, SPI_MODE0, SPI_MSBFIRST);
            const uint32_t c3 = GPSPI2.clock.val, i3 = GPSPI2.misc.ck_idle_edge, o3 = GPSPI2.user.ck_out_edge;
            spiEndTransaction(SPI.bus());
            busGive();
            Serial.printf("#R70SPICHK TFT_eSPI zegar=%08lX idle=%lu out=%lu bity=%lu/%lu | wprost zegar=%08lX idle=%lu out=%lu "
                          "bity=%lu/%lu | radio zegar=%08lX idle=%lu out=%lu | %s\n", (unsigned long)c1, (unsigned long)i1,
                          (unsigned long)o1, (unsigned long)w1, (unsigned long)r1, (unsigned long)c2, (unsigned long)i2,
                          (unsigned long)o2, (unsigned long)w2, (unsigned long)r2, (unsigned long)c3, (unsigned long)i3,
                          (unsigned long)o3, (c1 == c2 && i1 == i2 && o1 == o2 && w1 == w2 && r1 == r2) ? "IDENTYCZNE" : "ROZNE");
        } else if (l.startsWith("#R70SIDE ")) {     // strona LO: -1 / 1 (wymuszona, automat wyl.), 0 = automat
            const int s = l.substring(9).toInt();
            if (s == 0) {
                autoSide = true;
            } else {
                autoSide = false;
                side = (int8_t)(s > 0 ? 1 : -1);
            }
            retune = true;
            Serial.printf("#R70SIDE %d auto=%d\n", (int)side, autoSide ? 1 : 0);
        } else if (l.startsWith("#R70C2 ")) {       // test: korekta krzywizny biezacej szerokosci
            W_C2[wIdx] = l.substring(7).toFloat();
            retune = true;
            Serial.printf("#R70C2 %u %.4f\n", (unsigned)wIdx, (double)W_C2[wIdx]);
        } else if (l.startsWith("#R70EXP ")) {      // ekspander wl./wyl.
            expOn = l.substring(8).toInt() != 0;
            Serial.printf("#R70EXP %d\n", expOn ? 1 : 0);
        } else if (l.startsWith("#R70AFC ")) {      // AFC wl./wyl. (wyl. = poprawka 0)
            afcOn = l.substring(8).toInt() != 0;
            if (!afcOn) afcHz = 0;
            retune = true;
            Serial.printf("#R70AFC %d\n", afcOn ? 1 : 0);
        } else if (l.startsWith("#R70AUD ")) {      // prog "bez fonii" automatu strony
            audSilent = l.substring(8).toFloat();
            Serial.printf("#R70AUD %.2f\n", (double)audSilent);
        } else if (l.startsWith("#R70CT ")) {       // CTCSS: 0 = wyl., 1-38
            ctIdx = (uint8_t)constrain(l.substring(7).toInt(), 0, CT_N);
            ctOk = false;
            dirty = true;
            Serial.printf("#R70CT %u\n", (unsigned)ctIdx);
        } else if (l.startsWith("#R70FS ")) {       // test: 1 = nadawanie w trybie syntezy (slaby przeciek)
            txFs = l.substring(7).toInt() != 0;
            Serial.printf("#R70FS %d\n", txFs ? 1 : 0);
        } else if (l.startsWith("#R70SW ")) {       // test: 0 = nadawanie przez przeciek przelacznika (slaby sygnal)
            rfSw = l.substring(7).toInt() != 0;
            Serial.printf("#R70SW %d\n", rfSw ? 1 : 0);
        } else if (l.startsWith("#R70SCAN ")) {     // test: przestrajanie w odbiorze (FRF) + RSSI + rejestry
            long o0 = 0, o1 = 20000, st = 500;
            unsigned a = 0x0880, n = 128;
            sscanf(l.c_str() + 9, "%ld %ld %ld %x %u", &o0, &o1, &st, &a, &n);
            if (!active || st == 0 || n == 0 || n > 256 || (o1 - o0) / st < 0 || (o1 - o0) / st > 400) {
                Serial.print("#R70SCAN blad\n");
                return;
            }
            const Mode pm = mode;
            mode = M_IDLE;
            const uint32_t t0 = millis();
            while (engMode != M_IDLE && millis() - t0 < 500) delay(1);
            xSemaphoreTake(bus, portMAX_DELAY);
            rxRadio();
            delay(3);
            static uint8_t rb[256];
            for (long off = o0; st > 0 ? off <= o1 : off >= o1; off += st) {
                const uint32_t f = frfOf((uint32_t)((long)freqHz - off));
                const uint8_t c[7] = {0x0D, 0x08, 0x8B, (uint8_t)(f >> 24), (uint8_t)(f >> 16), (uint8_t)(f >> 8), (uint8_t)f};
                SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
                spiCmd(c, nullptr, 7);
                SPI.endTransaction();
                delay(3);
                SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
                uint32_t s = 0, s2 = 0;
                for (int i = 0; i < 64; i++) {
                    const uint8_t r = rssiRaw();
                    s += r;
                    s2 += (uint32_t)r * r;
                    delayMicroseconds(16);
                }
                readRegs((uint16_t)a, rb, (int)n);
                SPI.endTransaction();
                const float m = s / 64.0f, var = s2 / 64.0f - m * m;
                Serial.printf("#R70SC %ld %.2f %.2f\n", off, -0.5f * m, 0.5f * sqrtf(var > 0 ? var : 0));
                for (unsigned i = 0; i < n; i += 32) {
                    char line[100];
                    int h = snprintf(line, sizeof(line), "#R70SR %ld %04X ", off, a + i);
                    for (unsigned k = i; k < n && k < i + 32; k++) h += snprintf(line + h, sizeof(line) - h, "%02X", rb[k]);
                    line[h++] = '\n';
                    line[h] = 0;
                    Serial.print(line);
                }
            }
            xSemaphoreGive(bus);
            Serial.print("#R70SCAN koniec\n");
            retune = true;
            mode = pm;
        } else if (l.startsWith("#R70TRK ")) {      // test: szybki zapis rejestru (k bajtow) obok RSSI co per us
            unsigned a = 0x0800, k = 1, per = 32, n = 32000, wper = 0;
            sscanf(l.c_str() + 8, "%x %u %u %u %u", &a, &k, &per, &n, &wper);
            if (!active || k > 4 || per < 4 || n < 100 || n > 200000) {
                Serial.print("#R70TRK blad\n");
                return;
            }
            const uint32_t need = n * (1 + k), cap16 = (need + 1) / 2;
            recOn = false;
            if (recBuf && recAlloc < cap16) {
                heap_caps_free(recBuf);
                recBuf = nullptr;
                recAlloc = 0;
            }
            if (!recBuf) {
                recBuf = (int16_t*)heap_caps_malloc((size_t)cap16 * 2, MALLOC_CAP_SPIRAM);
                recAlloc = recBuf ? cap16 : 0;
            }
            if (!recBuf) {
                Serial.print("#R70TRK brak pamieci\n");
                return;
            }
            const Mode pm = mode;
            mode = M_IDLE;
            const uint32_t t0 = millis();
            while (engMode != M_IDLE && millis() - t0 < 500) delay(1);
            xSemaphoreTake(bus, portMAX_DELAY);
            rxRadio();
            delay(3);
            SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
            uint8_t* rb = (uint8_t*)recBuf;
            uint8_t tmp[4];
            const uint32_t fw = frfOf(loHz());
            const uint8_t cw[7] = {0x0D, 0x08, 0x8B, (uint8_t)(fw >> 24), (uint8_t)(fw >> 16), (uint8_t)(fw >> 8), (uint8_t)fw};
            const uint32_t tStart = micros();
            uint32_t nextQ = micros() << 2, late = 0;
            for (uint32_t i = 0; i < n; i++) {
                int32_t lt;
                while ((lt = (int32_t)((micros() << 2) - nextQ)) < 0) {}
                if (lt > (int32_t)(per * 4)) late++;
                nextQ += per * 4;
                if (wper && (i % wper) == 0) spiCmd(cw, nullptr, 7);
                rb[i * (1 + k)] = rssiRaw();
                if (k) {
                    readRegs((uint16_t)a, tmp, (int)k);
                    memcpy(rb + i * (1 + k) + 1, tmp, k);
                }
            }
            SPI.endTransaction();
            xSemaphoreGive(bus);
            recLen = need;
            recCap = need;
            recRaw = true;
            Serial.printf("#R70TRK koniec %lu spozn %lu czas %lu us\n", (unsigned long)n, (unsigned long)late,
                          (unsigned long)(micros() - tStart));
            retune = true;
            mode = pm;
        } else if (l.startsWith("#R70AGCT ")) {     // test ARW: adres wartosc (hex) n przed(1)/po(0) setRx
            unsigned a = 0, v = 0, n = 4000, pre = 0;
            sscanf(l.c_str() + 9, "%x %x %u %u", &a, &v, &n, &pre);
            if (!active || n < 100 || n > 20000) {
                Serial.print("#R70AGCT blad\n");
                return;
            }
            const Mode pm = mode;
            mode = M_IDLE;
            const uint32_t t0 = millis();
            while (engMode != M_IDLE && millis() - t0 < 500) delay(1);
            xSemaphoreTake(bus, portMAX_DELAY);
            radio.standby();
            radio.setRxBoostedGainMode(rxBoost);
            radio.setRxBandwidth(bwOver > 0 ? bwOver : W_BW[wIdx]);
            radio.standby(RADIOLIB_SX126X_STANDBY_XOSC);
            radio.setRfFrequency(frfOf(loHz()));
            uint8_t orig = 0, rbk = 0;
            SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
            if (a) readRegs((uint16_t)a, &orig, 1);
            if (a && pre) writeReg((uint16_t)a, (uint8_t)v);
            SPI.endTransaction();
            radio.setRx(RADIOLIB_SX126X_RX_TIMEOUT_INF);
            delayMicroseconds(300);
            SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
            writeReg(0x089B, rssiAvg);
            if (a && !pre) writeReg((uint16_t)a, (uint8_t)v);
            if (a) readRegs((uint16_t)a, &rbk, 1);
            const uint32_t tw = micros();
            while (micros() - tw < 5000) {}
            uint32_t trans = 0, frozen = 0, seen = 0, run = 0;
            uint8_t rmin = 255, rmax = 0, pr = 0, pg = 0, g1 = 0;
            for (uint32_t i = 0; i < n; i++) {
                const uint8_t r = rssiRaw();
                readRegs(0x08BF, &g1, 1);
                const uint8_t gi = (g1 >> 3) & 0x0F;
                seen |= 1UL << gi;
                if (i) {
                    if (gi != pg) trans++;
                    if (r == pr) {
                        if (++run >= 8) frozen++;
                    } else {
                        run = 0;
                    }
                }
                pr = r;
                pg = gi;
                if (r < rmin) rmin = r;
                if (r > rmax) rmax = r;
            }
            uint8_t ge[2];
            readRegs(0x08BF, ge, 2);
            if (a) writeReg((uint16_t)a, orig);
            SPI.endTransaction();
            xSemaphoreGive(bus);
            Serial.printf("#R70AGCT %04X %02X %u bylo %02X odczyt %02X przejscia %lu zamrozone %lu stopnie %04lX rssi %.1f %.1f "
                          "koniec %02X %02X\n", a, v, pre, orig, rbk, (unsigned long)trans, (unsigned long)frozen,
                          (unsigned long)seen, -0.5f * rmax, -0.5f * rmin, ge[0], ge[1]);
            retune = true;
            mode = pm;
        } else if (l.startsWith("#R70AGC ")) {      // 1 = automatyka wzmocnienia zamrozona (domyslnie), 0 = pracuje
            agcFrz = l.substring(8).toInt() != 0;
            retune = true;
            Serial.printf("#R70AGC %d\n", agcFrz ? 1 : 0);
        } else if (l.startsWith("#R70BOOST ")) {
            rxBoost = l.substring(10).toInt() != 0;
            retune = true;
            Serial.printf("#R70BOOST %d\n", rxBoost ? 1 : 0);
        } else if (l.startsWith("#R70METER ")) {
            meterOn = l.substring(10).toInt() != 0;
            Serial.printf("#R70METER %d\n", meterOn ? 1 : 0);
        } else if (l.startsWith("#R70AVG ")) {      // rejestr 0x089B (usrednianie RSSI) przy nastepnym strojeniu
            rssiAvg = (uint8_t)constrain(l.substring(8).toInt(), 0, 7);
            retune = true;
            Serial.printf("#R70AVG %u\n", (unsigned)rssiAvg);
        } else if (l.startsWith("#R70STR ")) {      // 21.11: silna nosna (APRS 2m): dodatek Hz, prog wl./wyl. dBm, zamrozenie ARW
            long add = 10000;
            float on = -62.0f, off = -100.0f;
            int frz = 1;
            sscanf(l.c_str() + 8, "%ld %f %f %d", &add, &on, &off, &frz);
            strongAdd    = (int32_t)constrain(add, 0L, 40000L);
            strongOnDbm  = on;
            strongOffDbm = off;
            strongFrz    = frz != 0;
            Serial.printf("#R70STR %ld %.0f %.0f %d\n", (long)strongAdd, (double)strongOnDbm, (double)strongOffDbm, strongFrz ? 1 : 0);
        } else if (l.startsWith("#R70BW ")) {       // test: filtr kHz i odstrojenie Hz biezacej szerokosci
            float bwk = 0;
            long off = 0;
            sscanf(l.c_str() + 7, "%f %ld", &bwk, &off);
            bwOver = bwk > 0 ? bwk : 0;             // 0 = z tabeli szerokosci
            offOver = off > 0 ? off : 0;
            retune = true;
            Serial.printf("#R70BW %.1f %ld\n", (double)bwOver, offOver);
        } else if (l == "#R70ZERO") {              // zerowanie licznikow pomiarowych
            nChunks = nGaps = nGapSamples = nI2sDrop = 0;
            stBusWaitMax = stLateIn = stLateInMax = stBusyN = stBusyMax = 0;
            for (int i = 0; i < 4; i++) stGap[i] = 0;
            uiPushTry = uiPushOk = 0;
            stPieces = stPieceMax = stMissEv = stPieceSum = stProcMax = stProcSum = stProcN = 0;
            Serial.print("#R70ZERO\n");
        } else if (l == "#R70ON") {
            enter();
            Serial.printf("#R70 wlaczone %d\n", active ? 1 : 0);
        } else if (l == "#R70OFF") {
            exit();
            Serial.print("#R70 wylaczone\n");
        } else if (l.startsWith("#R70F ")) {        // hz [szerokosc 0-5: 6,25 12,5 25 9 15 20]
            unsigned long hz = 0;
            int w = -1;
            sscanf(l.c_str() + 6, "%lu %d", &hz, &w);
            if (hz >= F_MIN && hz <= F_MAX) freqHz = (uint32_t)hz;
            if (w >= 0 && w < W_N) wIdx = (uint8_t)w;
            memIdx = -1;
            retune = true;
            dirty = true;
            Serial.printf("#R70F %lu %u\n", (unsigned long)freqHz, (unsigned)W_HZ[wIdx]);
        } else if (l.startsWith("#R70SQ ")) {
            sqDbm = (int16_t)constrain(l.substring(7).toInt(), -130, -40);
            dirty = true;
            Serial.printf("#R70SQ %d\n", (int)sqDbm);
        } else if (l.startsWith("#R70NR ")) {       // redukcja szumu 0/1
            nrOn = l.substring(7).toInt() != 0;
            partialArea(P_SET);
            Serial.printf("#R70NR %d aktywna=%d ramki=%lu max=%lu us zgubione=%lu\n", nrOn ? 1 : 0, nrActive ? 1 : 0,
                          (unsigned long)stNrFrames, (unsigned long)stNrMaxUs, (unsigned long)stNrDrop);
            Serial.printf("#R70NRX xg_max=%.3f v_max=%.4f dd_max=%.4f out_max=%.4f nan=%lu glosne=%lu ogr_min=%.3f\n", (double)stXgMax,
                          (double)stVMax, (double)stDdMax, (double)stOutMax, (unsigned long)stNan, (unsigned long)stLoud, (double)stLimMin);
            stXgMax = stVMax = stOutMax = stDdMax = 0;
            stNan = 0;
            stLoud = 0;
            stLimMin = 1.0f;
        } else if (l.startsWith("#R70V ")) {
            vol = (uint8_t)constrain(l.substring(6).toInt(), 0, 10);
            volG = VOL_K * vol;
            dirty = true;
            Serial.printf("#R70V %u\n", (unsigned)vol);
        } else if (l.startsWith("#R70P ")) {
            pwrDbm = (int8_t)constrain(l.substring(6).toInt(), -9, 22);
            dirty = true;
            Serial.printf("#R70P %d\n", (int)pwrDbm);
        } else if (l.startsWith("#R70SRC ")) {
            txSrc = (uint8_t)constrain(l.substring(8).toInt(), 0, 7);
            Serial.printf("#R70SRC %u\n", (unsigned)txSrc);
        } else if (l == "#R70UP RESET") {
            if (!upBuf) upBuf = (uint8_t*)heap_caps_malloc(UP_MAX, MALLOC_CAP_SPIRAM);
            upLen = 0;
            upErr = 0;
            Serial.printf("#R70UP RESET %d\n", upBuf ? 1 : 0);
        } else if (l.startsWith("#R70UP ")) {       // mu-law 8 kHz w base64 (bez echa w logu - za duzo linii)
            if (!upBuf) return;
            uint8_t tmp[200];
            size_t olen = 0;
            const String a = l.substring(7);
            if (mbedtls_base64_decode(tmp, sizeof(tmp), &olen, (const uint8_t*)a.c_str(), a.length()) == 0) {
                if (upLen + olen > UP_MAX) olen = UP_MAX - upLen;
                memcpy(upBuf + upLen, tmp, olen);
                upLen += olen;
            } else {
                upErr++;
            }
            Serial.printf("#R70UP %lu\n", (unsigned long)upLen);
        } else if (l == "#R70UPN") {
            Serial.printf("#R70UPN %lu %lu\n", (unsigned long)upLen, (unsigned long)upErr);
        } else if (l.startsWith("#R70REC ") || l.startsWith("#R70RAW ") || l.startsWith("#R70RECN ") ||
                   l.startsWith("#R70RECM ") || l.startsWith("#R70RECS ")) {    // fonia / RSSI / po NR i ekspanderze /
                                                    // 19.11: po NR przed ekspanderem / to, co idzie do glosnika (glosnosc + ogranicznik)
            const bool raw = l.startsWith("#R70RAW ");
            recPost = l.startsWith("#R70RECN ") || l.startsWith("#R70RECM ") || l.startsWith("#R70RECS ");
            recPreExp = l.startsWith("#R70RECM ");
            recSpk = l.startsWith("#R70RECS ");
            const uint32_t ms = (uint32_t)constrain(l.substring(recPost ? 9 : 8).toInt(), 100, 30000);
            const uint32_t cap = ms * (raw ? 32UL : 16UL);
            recOn = false;
            if (recBuf && recAlloc < cap) {
                heap_caps_free(recBuf);
                recBuf = nullptr;
                recAlloc = 0;
            }
            if (!recBuf) {
                recBuf = (int16_t*)heap_caps_malloc(cap * 2UL, MALLOC_CAP_SPIRAM);
                recAlloc = recBuf ? cap : 0;
            }
            if (!recBuf) {
                Serial.print("#R70REC brak pamieci\n");
                return;
            }
            recLen = 0;
            recCap = cap;
            recRaw = raw;
            recOn  = true;
            Serial.printf("#R70REC start %lu %d\n", (unsigned long)cap, raw ? 1 : 2);
        } else if (l == "#R70DUMP") {
            recOn = false;
            const uint8_t* p = (const uint8_t*)recBuf;
            const size_t n = p ? (size_t)recLen * (recRaw ? 1 : 2) : 0;
            char line[200];
            for (size_t i = 0; i < n; i += 120) {
                const size_t k = n - i < 120 ? n - i : 120;
                size_t olen = 0;
                const int h = snprintf(line, sizeof(line), "#R70D %u ", (unsigned)(i / 120));
                mbedtls_base64_encode((uint8_t*)line + h, sizeof(line) - h - 2, &olen, p + i, k);
                line[h + olen] = '\n';
                line[h + olen + 1] = 0;
                Serial.print(line);
            }
            Serial.printf("#R70DEND %lu %d\n", (unsigned long)recLen, recRaw ? 1 : 2);
        }
    }

}

#endif
