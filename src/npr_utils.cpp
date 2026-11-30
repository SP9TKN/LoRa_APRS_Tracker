/* NPR: T-Deck w sieci NPR (NPR-70 / NPRv2) - SP9TKN 2026. Opis: npr_utils.h
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 *
 * Zgodne z modemami NPR-70 i NPRv2 (te same formaty bajtow ramki, TDMA, sygnalizacji i FEC).
 * Zadanie "npr" (rdzen 1, priorytet 5) ma radio na wylacznosc: znacznik czasu ramki z przerwania DIO1
 * (slowo synchronizacji), nadawanie w slocie TDMA z dokladnoscia ~0,1 ms (czekanie aktywne przed SetTx).
 * Ekran w trybie NPR stoi (wspolna szyna SPI z radiem) - obsluga ze strony WWW /npr.
 */

#include "npr_utils.h"

#ifdef HAS_NPR

#include <RadioLib.h>
#include <logger.h>
#include <Preferences.h>
#include <ESPAsyncWebServer.h>
#include <esp_heap_caps.h>
#include <esp_timer.h>
#include <esp_system.h>
#include <esp_netif.h>
#include <mutex>
#include <atomic>
#include <deque>
#include <vector>
#include <memory>
#include <algorithm>
#include "lwip/netif.h"
#include "lwip/tcpip.h"
#include "lwip/pbuf.h"
#include "lwip/ip4_addr.h"
#include "lwip/sockets.h"
#include "ping/ping_sock.h"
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
void displayNop();                  // display.cpp: NOP ST7789 - pierwszy zapis po radiu na wspolnej szynie SPI bywa gubiony
void displayDispOn();               // display.cpp: DISPON - przeklamany bajt potrafi zgasic ekran

namespace NPR_Utils {

    namespace {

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

        // ------------------------------------------------------------------ profile NPR (tylko 2GFSK)

        struct NProf {
            uint8_t     idx;
            const char* name;
            uint32_t    bps;
            float       devKhz, bwKhz;
            uint32_t    frameUs, slotUs, redUs;     // NPR-70 (npr_tdma.c MODULACJE): ramka, slot, slot zredukowany
            uint8_t     preLong, preShort;          // preambula (bajty): pierwsza ramka paczki / kolejne
            uint16_t    byteUs;
        };
        const NProf NPROFS[] = {
            {12, "12 NPR-70 mod 11 - 2GFSK 100 kb/s", 100000, 50.0f, 234.3f, 537000, 30250, 11700, 25, 16, 80},
            {13, "13 NPR-70 mod 12 - 2GFSK 180 kb/s", 180000, 90.0f, 373.6f, 312000, 17300, 7150, 32, 16, 45},
            // 24.11 (uzytkownik: "najblizszy protokol maksymalnej transmisji dla tdecka w normie, bez modyfikacji w
            // modemie"): SX1262 w FSK ma sufit 300 kb/s -> NPR-70 mod 13 (NPRv2 profil 14 'o'), indeks 1 = dewiacja
            // 150 kHz; filtr odbiorczy SX1262 max 467 kHz (sygnal ~600 kHz - przycina, czulosc nizsza). Mod 14 (500 kb/s)
            // i 4GFSK (mod 20-24) poza mozliwosciami SX1262.
            {14, "14 NPR-70 mod 13 - 2GFSK 300 kb/s", 300000, 150.0f, 467.0f, 197000, 10720, 4540, 42, 16, 27},
            {10, "10 2GFSK 200 kHz 100 kb/s (= mod 11)", 100000, 50.0f, 234.3f, 537000, 30250, 11700, 25, 16, 80},
        };
        const int NNPROF = sizeof(NPROFS) / sizeof(NPROFS[0]);
        const NProf* nprof(uint8_t i) {
            for (int k = 0; k < NNPROF; k++)
                if (NPROFS[k].idx == i) return &NPROFS[k];
            return nullptr;
        }
        const uint32_t SLOT_MARGIN = 300, TR_MARGIN = 1300, TA_MARGIN = 2000;
        const uint32_t TX_GAP_US = 700;     // T-Deck: przerwa miedzy ramkami paczki (przygotowanie ukladu)

        // ------------------------------------------------------------------ stale NPR
        const uint8_t PROTO_NULL = 0x00, PROTO_IPV4 = 0x02, PROTO_SYG = 0x1E, PROTO_ALOK = 0x1F;
        const uint8_t ADR_ODKRYCIE = 0x7E, ADR_ROZG = 0x7F;
        const uint8_t SYG_PROSBA = 0x05, SYG_ZGODA = 0x06, SYG_ODMOWA = 0x07, SYG_ROZL_P = 0x0B, SYG_ROZL_Z = 0x0C,
                      SYG_WHOIS = 0x01, SYG_KONIEC = 0xFF;
        const int     MAX_KL = 6;                   // adresy 1..6 (NPR-70: tablica 7, 0 = master)
        const uint16_t POLE_MAX = 255;              // pakiet SX1262 (bajt dlugosci + 254)
        const uint16_t SEG_TX_MAX = 183;            // ramka <= 255 B: FEC(183+3) = 252 + 2 naglowka
        const int      NPR_OFFSET = 90;
        // MTU 180: segment IP miesci sie w JEDNEJ ramce <= 255 B - takze gdy dzieli master NPRv2 (on tnie na 252 B tresci,
        // czego SX1262 nie odbierze); TCP dostaje MSS 140. Miedzy T-Deckami (master T-Deck ogłasza pole SYG_TDECK_MTU)
        // wieksze MTU - pakiet dzielimy sami na segmenty <= 183 B, a lwIP ma 16 segmentow w locie (TCP_SND_QUEUELEN).
        const uint16_t MTU_NPR = 180;
        uint16_t       nifMtu = MTU_NPR;
        const uint8_t  SYG_TURBO_OKNO = 0x5E;       // modem NPRv2 (SP9TKN): klient prosi o cisze mastera (x100 ms, 0 = koniec)
        const uint8_t  SYG_TURBO_ZDOLNY = 0x5F;     // modem NPRv2 (SP9TKN) w ZGODZIE: obsluguje okno turbo
        const uint8_t  SYG_TDECK_MTU = 0x5D;        // pole wlasne T-Decka w ZGODZIE (NPR-70/NPRv2 przeskakuja nieznane)
        const uint16_t REG_PLD_LEN = 0x06BB, REG_RX_PTR = 0x0803;

        // ------------------------------------------------------------------ nastawy

        struct Cfg {
            uint32_t freq = 434150000UL;
            int32_t  corr = 0;
            uint8_t  prof = 12;
            int8_t   dbm = 10;
            uint8_t  role = 0;                      // 0 klient, 1 master
            char     call[12] = "";
            uint8_t  ip[4] = {192, 168, 73, 1};     // master: adres T-Decka w sieci NPR
            uint8_t  mask[4] = {255, 255, 255, 0};
            uint8_t  pool[4] = {192, 168, 73, 50};  // master: pula dla klientow
            uint8_t  poolN = 16;
            uint8_t  want = 1;                      // klient: ile adresow prosi
            uint8_t  autoP = 1;                     // klient: cisza 10 s -> drugi profil (12 <-> 13)
            int32_t  txCorrUs = 0;                  // klient: poprawka chwili nadania (dopasowanie do mastera)
            uint16_t mtuT = 1000;                   // master: MTU dla klientow-T-Deckow (180..1400)
            uint8_t  discMf = 0x23;                 // master: wieloramka okna wspolnego (0x23 = co 4. ramka jak NPR-70, 0 = co ramke)
            // 24.11 proby zgodnosci z modemem NPRv2 (bez zapisu do NVS): bajty ogona za ramka, min. tresc alokacji,
            // preambula alokacji (0 = z profilu), adres klienta wpisany w alokacje z gory (0 = brak; modem NPRv2 z
            // nastawa "adresnpr 1" zgłasza się adresem 1 i szuka w alokacji wpisu 1, nie 0x7E)
            uint8_t  txTail = 0, allocMin = 66, allocPre = 0, preAddr = 0;
            uint8_t  shaping = 5;                   // filtr Gaussa BT x10 (0 = bez, 3, 5, 7, 10)
            uint8_t  dataPre = 0;                   // preambula kolejnych ramek paczki (0 = krotka z profilu)
            uint16_t dataGapUs = 0;                 // dodatkowa przerwa przed kolejna ramka paczki
            // tryb "solo" (modem NPRv2): po ramce z alokacja zostaje mu w FIFO ostatni bajt i DRUGA ramka paczki ginie -
            // ramka z kolejki idzie wtedy sama, jako pierwsza (synchro) w co drugiej ramce TDMA, zamiast alokacji
            uint8_t  solo = 0;
            uint8_t  fdevK = 0;                     // proba: dewiacja nadawania w kHz (0 = z profilu)
            uint8_t  fnFix = 0;                     // proba: staly numer ramki w bajcie TDMA mastera (0 = wylaczone, 1..32)
            // 24.11: ADRES STALY jak NPRv2 ("adresnpr" klienta, "klientow" mastera). Master NPRv2 przepuszcza sygnalizacje
            // TYLKO od adresow < RADIO_ADDR_TABLE_SIZE (warunek LID < rozmiar tablicy w npr.c) - PROSBA z adresu odkrywania
            // 0x7E (NPR-70) jest przez niego ignorowana bez sladu. Klient z adresem stalym zglasza sie w SWOIM slocie.
            uint8_t  staticAddr = 0;                // 0 = dynamicznie (NPR-70, okno 0x7E), 1..6 = adres staly (NPRv2)
            // 24.11: minimalne zapotrzebowanie zglaszane przez polaczonego klienta w bajcie TDMA (bez NVS, 0 = prawdziwe).
            // Master NPR-70/NPRv2 przy zapotrzebowaniu > 1 trzyma klienta w slocie "szybkim" (nadaje w KAZDEJ ramce);
            // przy 0 po 32 ramkach przenosi go do wieloramki (co 4. ramka).
            uint8_t  kMin = 0;
            // 25.11 (uzytkownik: "ma byc pelna predkosc, zmieniaj ustawienia"): pokretla predkosci
            uint16_t mtuK = 0;                      // klient: MTU gdy master nie podaje (NPRv2), 0 = 180 (NVS "mtuk")
            uint8_t  rxBoost = 1;                   // wzmocnienie odbiornika SX1262: 1 = boosted, 0 = zwykle (NVS "rxg")
            uint8_t  spiMhz = 8;                    // zegar SPI radia w NPR (MHz, SX1262 do 16)
            uint8_t  needAir = 1;                   // potrzeba w bajcie TDMA: 1 = sloty z czasu nadawania, 0 = ramki + 2 x pakiety (NVS "pair")
            uint8_t  turbo = 1;                     // plik T-Deck<->T-Deck laczem turbo poza NPR (NVS "turbo")
            uint8_t  tbDev = 75;                    // turbo: dewiacja kHz (NVS "tbdev")
            uint8_t  tbPre = 4;                     // turbo: preambula B (NVS "tbpre")
            uint8_t  tbMinKB = 64;                  // turbo dopiero od tylu kB (mniejsze pliki przez NPR) (NVS "tbmin")
            uint8_t  tbFs = 1;                      // turbo: po nadaniu zostaje FS (szybszy start ramki) (NVS "tbfs")
            uint8_t  tbWin = 128;                   // turbo: ramek miedzy mapami brakow (NVS "tbwin")
            uint8_t  fUdp = 1;                      // pliki miedzy T-Deckami przez UDP z dosylaniem brakow (NVS "fudp")
            uint8_t  pStreams = 1;                  // plik: ile polaczen TCP naraz (okno lwIP 5744 B/polaczenie) (NVS "pstr")
            uint8_t  czDup = 0;                     // TEST (bez NVS): kazda wiadomosc czatu nadana 2x z tym samym numerem
        } cfg;

        void ipLoad(Preferences& p, const char* k, uint8_t* d) {
            uint32_t v = p.getULong(k, 0);
            if (v) {
                d[0] = v >> 24;
                d[1] = v >> 16;
                d[2] = v >> 8;
                d[3] = v;
            }
        }
        void ipSave(Preferences& p, const char* k, const uint8_t* d) {
            p.putULong(k, ((uint32_t)d[0] << 24) | ((uint32_t)d[1] << 16) | ((uint32_t)d[2] << 8) | d[3]);
        }
        void cfgLoad() {
            Preferences p;
            if (!p.begin("npr", true)) return;
            cfg.freq = p.getULong("freq", cfg.freq);
            cfg.corr = p.getLong("corr", cfg.corr);
            cfg.prof = p.getUChar("prof", cfg.prof);
            cfg.dbm = p.getChar("dbm", cfg.dbm);
            cfg.role = p.getUChar("role", cfg.role);
            String c = p.getString("call", "");
            strncpy(cfg.call, c.c_str(), sizeof(cfg.call) - 1);
            ipLoad(p, "ip", cfg.ip);
            ipLoad(p, "mask", cfg.mask);
            ipLoad(p, "pool", cfg.pool);
            cfg.poolN = p.getUChar("pooln", cfg.poolN);
            cfg.want = p.getUChar("want", cfg.want);
            cfg.autoP = p.getUChar("autop", cfg.autoP);
            cfg.txCorrUs = p.getLong("txc", cfg.txCorrUs);
            cfg.mtuT = p.getUShort("mtut", cfg.mtuT);
            cfg.discMf = p.getUChar("dmf", cfg.discMf);
            cfg.staticAddr = p.getUChar("sadr", cfg.staticAddr);
            cfg.mtuK = p.getUShort("mtuk", cfg.mtuK);
            cfg.rxBoost = p.getUChar("rxg", cfg.rxBoost);
            cfg.pStreams = p.getUChar("pstr", cfg.pStreams);
            cfg.needAir = p.getUChar("pair", cfg.needAir);
            cfg.fUdp = p.getUChar("fudp", cfg.fUdp);
            cfg.turbo = p.getUChar("turbo", cfg.turbo);
            cfg.tbDev = p.getUChar("tbdev", cfg.tbDev);
            cfg.tbPre = p.getUChar("tbpre", cfg.tbPre);
            cfg.tbWin = p.getUChar("tbwin", cfg.tbWin);
            cfg.tbFs = p.getUChar("tbfs", cfg.tbFs);
            cfg.tbMinKB = p.getUChar("tbmin", cfg.tbMinKB);
            p.end();
            if (cfg.staticAddr > MAX_KL) cfg.staticAddr = 0;
            if (cfg.mtuT < MTU_NPR || cfg.mtuT > 1400) cfg.mtuT = 1000;
            if (!nprof(cfg.prof)) cfg.prof = 12;
            cfg.dbm = constrain(cfg.dbm, -9, 15);
            if (cfg.poolN < 1 || cfg.poolN > 64) cfg.poolN = 16;
            if (cfg.want < 1 || cfg.want > 16) cfg.want = 1;
        }
        void cfgSave() {
            Preferences p;
            if (!p.begin("npr", false)) return;
            p.putULong("freq", cfg.freq);
            p.putLong("corr", cfg.corr);
            p.putUChar("prof", cfg.prof);
            p.putChar("dbm", cfg.dbm);
            p.putUChar("role", cfg.role);
            p.putString("call", cfg.call);
            ipSave(p, "ip", cfg.ip);
            ipSave(p, "mask", cfg.mask);
            ipSave(p, "pool", cfg.pool);
            p.putUChar("pooln", cfg.poolN);
            p.putUChar("want", cfg.want);
            p.putUChar("autop", cfg.autoP);
            p.putLong("txc", cfg.txCorrUs);
            p.putUShort("mtut", cfg.mtuT);
            p.putUChar("dmf", cfg.discMf);
            p.putUChar("sadr", cfg.staticAddr);
            p.putUShort("mtuk", cfg.mtuK);
            p.putUChar("rxg", cfg.rxBoost);
            p.putUChar("pstr", cfg.pStreams);
            p.putUChar("pair", cfg.needAir);
            p.putUChar("fudp", cfg.fUdp);
            p.putUChar("turbo", cfg.turbo);
            p.putUChar("tbdev", cfg.tbDev);
            p.putUChar("tbpre", cfg.tbPre);
            p.putUChar("tbwin", cfg.tbWin);
            p.putUChar("tbfs", cfg.tbFs);
            p.putUChar("tbmin", cfg.tbMinKB);
            p.end();
        }
        String myCall() {
            String c = cfg.call[0] ? String(cfg.call) : (currentBeacon ? currentBeacon->callsign : String("NOCALL"));
            c.trim();
            c.toUpperCase();
            if (c.length() > 15) c = c.substring(0, 15);
            return c;
        }
        String ipStr(const uint8_t* a) { return String(a[0]) + "." + a[1] + "." + a[2] + "." + a[3]; }
        bool ipParse(const String& s, uint8_t* out) {
            int a, b, c, d;
            if (sscanf(s.c_str(), "%d.%d.%d.%d", &a, &b, &c, &d) != 4) return false;
            if (a < 0 || a > 255 || b < 0 || b > 255 || c < 0 || c > 255 || d < 0 || d > 255) return false;
            out[0] = a;
            out[1] = b;
            out[2] = c;
            out[3] = d;
            return true;
        }

        // ------------------------------------------------------------------ PN9, parzystosc, FEC NPR-70

        uint8_t PN9[256];
        void pn9Init() {
            uint16_t st = 0x1FF;
            for (int i = 0; i < 256; i++) {
                PN9[i] = (uint8_t)(st & 0xFF);
                for (int k = 0; k < 8; k++) {
                    const uint16_t fb = ((st >> 5) ^ st) & 1;
                    st = (uint16_t)((st >> 1) | (fb << 8));
                }
            }
        }
        uint8_t parBit(uint8_t a) {                 // bit 7 tak, zeby liczba jedynek byla parzysta
            uint8_t v = a & 0x7F;
            v ^= v >> 4;
            v ^= v >> 2;
            v ^= v >> 1;
            return (v & 1) ? 0x80 : 0x00;
        }
        bool parOk(uint8_t b) {
            b ^= b >> 4;
            b ^= b >> 2;
            b ^= b >> 1;
            return (b & 1) == 0;
        }
        uint16_t fecSize(uint16_t n) { return (uint16_t)(4 * ((n + 2) / 3) + 4); }
        uint16_t fecEncode(const uint8_t* in, uint16_t n, uint8_t* out) {
            const int b = (n + 2) / 3, b1 = b + 1;
            uint8_t c[4] = {0, 0, 0, 0};
            for (int i = 0; i < b; i++) {
                const uint8_t d1 = i < n ? in[i] : 0, d2 = (b + i) < n ? in[b + i] : 0, d3 = (2 * b + i) < n ? in[2 * b + i] : 0;
                const uint8_t d4 = d1 ^ d2 ^ d3;
                c[0] ^= d1;
                c[1] ^= d2;
                c[2] ^= d3;
                c[3] ^= d4;
                out[i] = d1;
                out[b1 + i] = d2;
                out[2 * b1 + i] = d3;
                out[3 * b1 + i] = d4;
            }
            for (int k = 0; k < 4; k++) out[k * b1 + b] = c[k];
            return (uint16_t)(4 * b1);
        }
        int fecDecode(const uint8_t* in, int n, uint8_t* out, bool& rep) {
            rep = false;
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
            rep = bad == 1;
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
        uint32_t crcTab[256];
        bool     crcTabOk = false;
        uint32_t crc32(const uint8_t* d, size_t n) {
            // 25.11: tablica zamiast 8 obrotow na bajt (te same wyniki; 500 kB w kilkadziesiat ms zamiast kilkuset)
            if (!crcTabOk) {
                for (uint32_t i = 0; i < 256; i++) {
                    uint32_t c = i;
                    for (int k = 0; k < 8; k++) c = (c & 1) ? (c >> 1) ^ 0xEDB88320UL : (c >> 1);
                    crcTab[i] = c;
                }
                crcTabOk = true;
            }
            uint32_t c = 0xFFFFFFFFUL;
            for (size_t i = 0; i < n; i++) c = crcTab[(c ^ d[i]) & 0xFF] ^ (c >> 8);
            return ~c;
        }

        // ------------------------------------------------------------------ dziennik, pliki, polecenia

        struct LogLine { uint32_t id; uint32_t ms; char kind; String text; };
        std::mutex          logLock;
        std::deque<LogLine> logs;
        uint32_t            logId = 0;
        void addLog(char kind, const String& t) {
            {
                std::lock_guard<std::mutex> g(logLock);
                logs.push_back({++logId, millis(), kind, t});
                while (logs.size() > 150) logs.pop_front();
            }
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "NPR", "%c %s", kind, t.c_str());
            #ifdef DEV_DIAG
                Serial.printf("#NPRLOG %c %s\n", kind, t.c_str());
            #endif
        }

        struct RxFile { uint32_t id; String name; String from; std::shared_ptr<PsVec> data; bool ok; };
        std::mutex          fileLock;
        std::deque<RxFile>  rxFiles;
        uint32_t            fileId = 0;

        struct Cmd { String c, a, b; std::shared_ptr<PsVec> data; };
        std::mutex          cmdLock;
        std::deque<Cmd>     cmds;
        void pushCmd(const Cmd& k) {
            std::lock_guard<std::mutex> g(cmdLock);
            if (cmds.size() < 32) cmds.push_back(k);
        }

        // ------------------------------------------------------------------ stan wspolny (zadanie <-> reszta)

        volatile bool       active = false;
        volatile bool       taskRun = false;
        TaskHandle_t        task = nullptr;
        volatile int64_t    isrUs = 0;
        volatile uint32_t   isrN = 0;

        // pakiety IP do nadania (z lwIP) i odebrane (do lwIP) - kopie w PSRAM
        struct Pkt { uint8_t dst[4]; std::shared_ptr<PsVec> d; };
        std::mutex          qLock;
        std::deque<Pkt>     txIp;                  // z lwIP do radia
        size_t              txIpBytes = 0;
        // 25.11: bylo 25 - przy kilku polaczeniach TCP naraz (16 segmentow w locie kazde, TCP_SND_QUEUELEN) nadmiar ginal
        // i TCP czekal na retransmisje; kopie w PSRAM, 64 x <= 2016 B
        const size_t        TXIP_MAX = 64;

        // klienci (master) / stan polaczenia (klient)
        struct Kl {
            bool     used = false;
            char     call[16] = "";
            uint8_t  ip[4] = {0, 0, 0, 0};
            uint8_t  ipN = 0;
            uint8_t  need = 0;                      // zgloszone zapotrzebowanie (bajt TDMA)
            uint32_t needMs = 0;                    // ostatnie zgloszenie potrzeby > 0 (klient aktywny)
            uint16_t offset10 = 0;                  // przesuniecie slotu (10 us)
            uint8_t  slots = 1;
            int32_t  ta = 0;                        // zmierzony czas (us) wzgledem oczekiwanego
            int32_t  taAcc = 0;                     // TA x10 filtrowane (TDMA_table_TA w NPR-70) - przesuwa slot klienta
            uint32_t lastMs = 0;
            uint32_t rxFrames = 0;
            int      rssi = 0;
        };
        Kl          kl[MAX_KL + 1];                 // [1..6]
        uint16_t    discOffset10 = 0;
        // klient
        enum CState : uint8_t { C_SEARCH, C_ASK, C_CONN };
        volatile CState cst = C_SEARCH;
        uint8_t     myAddr = ADR_ODKRYCIE;
        uint8_t     myIp[4] = {0, 0, 0, 0}, myIpN = 0, mIp[4] = {0, 0, 0, 0}, mMask[4] = {255, 255, 255, 0};
        char        masterCall[16] = "";
        bool        masterTdeck = false;        // klient: master jest T-Deckiem (pole SYG_TDECK_MTU w ZGODZIE) - turbo
        bool        masterOkno = false;         // klient: master (modem NPRv2 SP9TKN) daje okno turbo (pole 0x5F w ZGODZIE)
        bool        tbCzekamOkno = false;       // zadanie radia: poprosilismy o okno i czekamy na cisze modemu
        volatile bool tbTrwa = false;           // 26.11: zadanie radia jest w turbo (czat nie liczy wtedy ponowien)
        uint32_t    tbCzekamMs = 0;
        uint16_t    myOffset10 = 0;
        uint8_t     mySlots = 0, myMfMask = 0, myMfId = 0;
        bool        myAllocFresh = false;
        uint16_t    discOffset10C = 0;
        uint8_t     discMfMask = 3, discMfId = 3;
        bool        discKnown = false;
        uint8_t     frameNb = 0;
        int64_t     lastMasterUs = 0;
        uint32_t    allocAgeFrames = 99;
        int64_t     askNextUs = 0;
        uint32_t    lastProsbaMs = 0, lastZgodaMs = 0;  // odswiezanie polaczenia (signaling_periodic_call NPR-70)
        uint32_t    stZgoda = 0, stAllocChg = 0;        // diagnostyka sesji z masterem NPRv2 (24.11)
        uint8_t     lastSl = 0xFF, lastMf = 0xFF;

        // statystyki
        uint32_t stRx = 0, stRxOk = 0, stRxFec = 0, stRxRep = 0, stRxLong = 0, stTx = 0, stTxLate = 0, stIpIn = 0, stIpOut = 0,
                 stSync = 0, stTop = 0, stRxPtr = 0, stRxTmo = 0, stRxReSync = 0, stRxTxKill = 0;
        int      lastRssi = 0;
        int32_t  lastTxErrUs = 0;
        String   lastErr;

        // 24.11 ekran dynamiczny (uzytkownik: predkosc teoretyczna i praktyczna, pliki "X kB z Y", czestotliwosc i moc
        // duza czcionka, "niech sie dynamicznie zmienia"). Rysuje zadanie radia w oknach ciszy w eterze (wspolna szyna SPI).
        uint64_t stIpInB = 0, stIpOutB = 0;         // bajty IP z radia / do radia
        // 25.11 diagnostyka predkosci: paczki nadawcze (klient: nasze sloty, master: paczka po alokacji) - ile ramek
        // i czemu koniec: "pusto" = kolejka sie skonczyla (TCP nie nadaza), "czas" = koniec slotow (za malo slotow)
        uint32_t stBurst = 0, stBurstFr = 0, stBurstEmpty = 0, stBurstTime = 0;
        // 25.11 diagnostyka strat: opoznienie odczytu ramki po RX_DONE (bufor SX1262 256 B, ramka do 254 B - nastepna
        // ramka paczki nadpisuje poczatek poprzedniej po preambule + synchro, ok. 0,5 ms przy 300 kb/s)
        uint32_t stRdLate = 0, stFecLate = 0, stRdMaxUs = 0;
        uint32_t lastRdLatUs = 0;
        int64_t  lastRxDoneUs = 0;                  // koniec ostatniego odebranego pakietu
        int      mSlotsLast = 1;                    // master: sloty wlasnej paczki w ostatniej ramce
        struct Xfer {
            volatile bool     on = false, ok = false, used = false;
            char              name[28] = "", peer[18] = "";
            volatile uint32_t done = 0, total = 0, t0 = 0, t1 = 0;
        };
        Xfer       xTx, xRx;                        // plik wysylany / odbierany
        std::mutex scrLock;                         // ostatni czat: zadanie glowne -> zadanie radia
        char       lastChat[80] = "";
        void setLastChat(const String& s) {
            std::lock_guard<std::mutex> g(scrLock);
            strncpy(lastChat, s.c_str(), sizeof(lastChat) - 1);
            lastChat[sizeof(lastChat) - 1] = 0;
        }
        void xferStart(Xfer& x, const String& name, const String& peer, uint32_t total) {
            x.on = false;
            strncpy(x.name, name.c_str(), sizeof(x.name) - 1);
            x.name[sizeof(x.name) - 1] = 0;
            strncpy(x.peer, peer.c_str(), sizeof(x.peer) - 1);
            x.peer[sizeof(x.peer) - 1] = 0;
            x.done = 0;
            x.total = total;
            x.t0 = millis();
            x.t1 = 0;
            x.ok = false;
            x.used = true;
            x.on = true;
        }
        void xferEnd(Xfer& x, uint32_t done, bool ok) {
            x.done = done;
            x.ok = ok;
            x.t1 = millis();
            x.on = false;
        }

        // ------------------------------------------------------------------ lwIP: interfejs "np"

        struct netif        nif;
        volatile bool       nifUp = false;
        ip4_addr_t          nifIp, nifMask, nifGw;

        err_t nifOutput(struct netif* n, struct pbuf* p, const ip4_addr_t* dst) {
            (void)n;
            if (!active || !p) return ERR_IF;
            const size_t len = p->tot_len;
            if (len > 2016) return ERR_MEM;
            auto v = std::make_shared<PsVec>(len);
            pbuf_copy_partial(p, v->data(), len, 0);
            Pkt k;
            const uint32_t a = ip4_addr_get_u32(dst);
            memcpy(k.dst, &a, 4);
            k.d = v;
            std::lock_guard<std::mutex> g(qLock);
            if (txIp.size() >= TXIP_MAX) return ERR_MEM;
            txIp.push_back(k);
            txIpBytes += len;
            return ERR_OK;
        }
        err_t nifInit(struct netif* n) {
            n->name[0] = 'n';
            n->name[1] = 'p';
            n->output = nifOutput;
            n->mtu = nifMtu;
            n->flags = NETIF_FLAG_LINK_UP;
            return ERR_OK;
        }
        void nifAddCb(void*) {
            if (nifUp) {
                netif_set_addr(&nif, &nifIp, &nifMask, &nifGw);
                nif.mtu = nifMtu;
                return;
            }
            if (netif_add(&nif, &nifIp, &nifMask, &nifGw, nullptr, nifInit, tcpip_input)) {
                netif_set_link_up(&nif);
                netif_set_up(&nif);
                nifUp = true;
                // 24.11: klient modemu NPRv2 dostaje adres z puli (192.168.73.x), a master ma adres z innej sieci
                // (adres modemu w sieci LAN) - bez trasy domyslnej przez NPR lwIP nie wysle do niego nic. Domyslny interfejs NPR
                // tylko gdy nie ma innego z brama (WiFi z siecia domowa ma pierwszenstwo).
                if (cfg.role == 0 && (!netif_default || !netif_is_up(netif_default) ||
                                      ip4_addr_isany_val(*netif_ip4_gw(netif_default))))
                    netif_set_default(&nif);
            }
        }
        void nifDelCb(void*) {
            if (!nifUp) return;
            netif_set_down(&nif);
            netif_remove(&nif);
            nifUp = false;
        }
        void nifSet(const uint8_t* ip, const uint8_t* mask, const uint8_t* gw) {
            IP4_ADDR(&nifIp, ip[0], ip[1], ip[2], ip[3]);
            IP4_ADDR(&nifMask, mask[0], mask[1], mask[2], mask[3]);
            IP4_ADDR(&nifGw, gw[0], gw[1], gw[2], gw[3]);
            tcpip_callback(nifAddCb, nullptr);
        }
        // 27.11: gniazda czatu i plikow tylko przez NPR (SO_BINDTODEVICE "npN"). Przy WiFi T-Decka ruch do modemu
        // (adres modemu w LAN, poza pula radiowa) szedl przez WiFi - siec domowa albo AP - i ginal; odbior tez tylko z NPR.
        bool npBind(int sock) {
            if (sock < 0 || !nifUp) return false;
            struct ifreq ifr = {};
            snprintf(ifr.ifr_name, sizeof(ifr.ifr_name), "%c%c%u", nif.name[0], nif.name[1], (unsigned)nif.num);
            return lwip_setsockopt(sock, SOL_SOCKET, SO_BINDTODEVICE, &ifr, sizeof(ifr)) == 0;
        }
        void nifMtuCb(void*) {
            if (nifUp) nif.mtu = nifMtu;
        }
        void nifMtuSet(uint16_t m) {
            nifMtu = m;
            tcpip_callback(nifMtuCb, nullptr);
        }
        void nifInput(const uint8_t* d, uint16_t n) {
            if (!nifUp || n < 20) return;
            struct pbuf* p = pbuf_alloc(PBUF_IP, n, PBUF_RAM);
            if (!p) return;
            pbuf_take(p, d, n);
            if (nif.input(p, &nif) != ERR_OK) pbuf_free(p);
            stIpIn++;
            stIpInB += n;
        }

        // ------------------------------------------------------------------ radio (tylko z zadania npr)

        const NProf* P = &NPROFS[0];
        uint8_t curProf = 12;                       // profil, na ktorym radio pracuje (szukanie zmienia go bez zapisu)
        bool radioOk = false;

        // SPI radia 8 MHz w trybie NPR (RadioLib: 2 MHz) - odczyt ramki 255 B 0,3 ms zamiast 1,1 ms miedzy ramkami paczki
        struct HalPeek : ArduinoHal {
            static SPISettings& spi(ArduinoHal* h) { return h->*(&HalPeek::spiSettings); }
        };
        void spiHz(uint32_t hz) {
            Module* m = radio.getMod();
            if (m && m->hal) HalPeek::spi(static_cast<ArduinoHal*>(m->hal)) = SPISettings(hz, MSBFIRST, SPI_MODE0);
        }

        // 25.11: bufor SX1262 jednym transferem SPI. RadioLib (ArduinoHal::spiTransfer) wysyla bajt po bajcie
        // spi->transfer() - ~6 us/B, czyli ~1,5 ms na ramke 255 B; to byla glowna przerwa miedzy ramkami turbo (ramka 7 ms
        // + ~2 ms przerwy = 27 kB/s) i miedzy ramkami paczki NPR. writeBytes/transferBytes ida przez FIFO SPI: ~0,15 ms.
        uint8_t sxZero[256] = {0};
        uint32_t sxHz = 16000000UL;
        void sxBusy() {
            const uint32_t t0 = micros();
            while (digitalRead(RADIO_BUSY_PIN) && micros() - t0 < 3000) {
            }
        }
        void sxWriteBuf(const uint8_t* d, uint8_t n, uint8_t off) {
            sxBusy();
            SPI.beginTransaction(SPISettings(sxHz, MSBFIRST, SPI_MODE0));
            digitalWrite(RADIO_CS_PIN, LOW);
            const uint8_t h[2] = {0x0E, off};                  // WRITE_BUFFER, offset
            SPI.writeBytes(h, 2);
            SPI.writeBytes(d, n);
            digitalWrite(RADIO_CS_PIN, HIGH);
            SPI.endTransaction();
        }
        void sxReadBuf(uint8_t* d, uint8_t n, uint8_t off) {
            sxBusy();
            SPI.beginTransaction(SPISettings(sxHz, MSBFIRST, SPI_MODE0));
            digitalWrite(RADIO_CS_PIN, LOW);
            const uint8_t h[3] = {0x1E, off, 0x00};            // READ_BUFFER, offset, NOP (status)
            SPI.writeBytes(h, 3);
            SPI.transferBytes(sxZero, d, n);
            digitalWrite(RADIO_CS_PIN, HIGH);
            SPI.endTransaction();
        }

        void sxCmd(const uint8_t* c, uint8_t n) {
            sxBusy();
            SPI.beginTransaction(SPISettings(sxHz, MSBFIRST, SPI_MODE0));
            digitalWrite(RADIO_CS_PIN, LOW);
            SPI.writeBytes(c, n);
            digitalWrite(RADIO_CS_PIN, HIGH);
            SPI.endTransaction();
        }
        void sxClearIrq() {
            const uint8_t c[3] = {0x02, 0xFF, 0xFF};           // CLEAR_IRQ_STATUS: wszystkie
            sxCmd(c, 3);
        }
        uint16_t sxGetIrq() {                               // GET_IRQ_STATUS: status, irq[15:8], irq[7:0]
            sxBusy();
            uint8_t o[4] = {0x12, 0, 0, 0}, i[4] = {0, 0, 0, 0};
            SPI.beginTransaction(SPISettings(sxHz, MSBFIRST, SPI_MODE0));
            digitalWrite(RADIO_CS_PIN, LOW);
            SPI.transferBytes(o, i, 4);
            digitalWrite(RADIO_CS_PIN, HIGH);
            SPI.endTransaction();
            return (uint16_t)((i[2] << 8) | i[3]);
        }
        void sxRxBuf(uint8_t& len, uint8_t& off) {         // GET_RX_BUFFER_STATUS: status, dlugosc, poczatek
            sxBusy();
            uint8_t o[4] = {0x13, 0, 0, 0}, i[4] = {0, 0, 0, 0};
            SPI.beginTransaction(SPISettings(sxHz, MSBFIRST, SPI_MODE0));
            digitalWrite(RADIO_CS_PIN, LOW);
            SPI.transferBytes(o, i, 4);
            digitalWrite(RADIO_CS_PIN, HIGH);
            SPI.endTransaction();
            len = i[2];
            off = i[3];
        }
        void sxSetTx() {
            const uint8_t c[4] = {0x83, 0x00, 0x00, 0x00};     // SET_TX bez limitu czasu
            sxCmd(c, 4);
        }

        float freqMHz() { return (float)((double)(cfg.freq + cfg.corr) / 1e6); }
        void pldLen(uint8_t v) { radio.writeRegister(REG_PLD_LEN, &v, 1); }

        void IRAM_ATTR dio1Isr() {
            isrUs = esp_timer_get_time();
            isrN++;
            BaseType_t w = pdFALSE;
            if (task) vTaskNotifyGiveFromISR(task, &w);
            if (w) portYIELD_FROM_ISR();
        }

        // odbior z zadania: przerwanie DIO1 -> slowo synchronizacji (czas) -> dlugosc -> koniec pakietu
        bool     rxIn = false;
        int64_t  rxSyncUs = 0;
        uint8_t  rxStart = 0;
        uint8_t  rxNext = 0;            // adres, od ktorego zapisze sie nastepny pakiet (odbior ciagly: ZA poprzednim)
        uint16_t rxExpect = 0;

        void rxArm() {
            radio.standby();
            radio.setPacketParamsFSK(P->preShort * 8, RADIOLIB_SX126X_GFSK_PREAMBLE_DETECT_16, RADIOLIB_SX126X_GFSK_CRC_OFF, 24,
                                     RADIOLIB_SX126X_GFSK_ADDRESS_FILT_OFF, RADIOLIB_SX126X_GFSK_WHITENING_OFF,
                                     RADIOLIB_SX126X_GFSK_PACKET_FIXED, POLE_MAX);
            radio.setDioIrqParams(RADIOLIB_SX126X_IRQ_RX_DONE | RADIOLIB_SX126X_IRQ_SYNC_WORD_VALID |
                                      RADIOLIB_SX126X_IRQ_PREAMBLE_DETECTED,
                                  RADIOLIB_SX126X_IRQ_RX_DONE | RADIOLIB_SX126X_IRQ_SYNC_WORD_VALID);
            radio.setBufferBaseAddress(0, 0);
            radio.clearIrqStatus();
            pldLen(POLE_MAX);
            rxNext = 0;
            rxIn = false;
            rxExpect = 0;
            radio.setRx(RADIOLIB_SX126X_RX_TIMEOUT_INF);
        }

        bool phyInit() {
            P = nprof(curProf);
            if (!P) P = &NPROFS[0];
            radio.standbyXOSC = false;
            spiHz((uint32_t)constrain(cfg.spiMhz, 2, 16) * 1000000UL);
            int16_t s = radio.beginFSK(freqMHz(), P->bps / 1000.0f, cfg.fdevK ? (float)cfg.fdevK : P->devKhz, P->bwKhz,
                                       cfg.dbm, P->preLong * 8, RADIO_TCXO_VOLTAGE);
            if (s != RADIOLIB_ERR_NONE) {
                lastErr = "beginFSK " + String(s);
                return false;
            }
            radio.setDio2AsRfSwitch(true);
            radio.setRxBoostedGainMode(cfg.rxBoost != 0);
            uint8_t sw[3] = {0xA2, 0x4B, 0x33};       // Si4463 45 D2 CC (NPR-70) - bity kazdego bajtu odwrocone w eterze
            radio.setSyncWord(sw, 3);
            radio.setCRC(0);
            radio.setWhitening(false);
            radio.setDataShaping(cfg.shaping == 0 ? RADIOLIB_SHAPING_NONE : cfg.shaping == 3 ? RADIOLIB_SHAPING_0_3 :
                                 cfg.shaping == 7 ? RADIOLIB_SHAPING_0_7 : cfg.shaping == 10 ? RADIOLIB_SHAPING_1_0 :
                                 RADIOLIB_SHAPING_0_5);
            radio.fixedPacketLengthMode(POLE_MAX);
            radio.standbyXOSC = true;                   // TCXO wlaczony: szybkie przejscia RX <-> TX w slocie
            radio.standby();
            const uint8_t fb = RADIOLIB_SX126X_RX_TX_FALLBACK_MODE_STDBY_XOSC;
            radio.getMod()->SPIwriteStream(RADIOLIB_SX126X_CMD_SET_RX_TX_FALLBACK_MODE, &fb, 1);
            radio.clearDio1Action();
            attachInterrupt(digitalPinToInterrupt(RADIO_DIO1_PIN), dio1Isr, RISING);
            rxArm();
            return true;
        }

        // Ramka w eterze: [L][TDMA][FEC(srodek)]; zwraca dlugosc (bez wybielania)
        uint16_t buildAir(uint8_t* air, uint8_t tdma, const uint8_t* mid, uint16_t midLen) {
            const uint16_t fl = fecEncode(mid, midLen, air + 2);
            air[0] = (uint8_t)(fl + 1 - NPR_OFFSET);
            air[1] = tdma;
            return (uint16_t)(fl + 2);
        }

        struct AirFrame { uint16_t n; uint8_t b[POLE_MAX]; };
        std::deque<std::shared_ptr<AirFrame>> txAir;    // gotowe ramki (bajt TDMA wpisywany przy nadaniu) - tylko zadanie
        uint8_t pktCounter = 0;

        uint32_t airUs(uint16_t n, uint8_t preBytes);
        // czas nadania pakietu IP (segmenty <= SEG_TX_MAX, ramka = 2 + FEC(tresc + 3), preambula kolejnych ramek)
        uint32_t pktAirUs(uint16_t len) {
            const int L = len < 63 ? 63 : len, full = L / SEG_TX_MAX, rem = L % SEG_TX_MAX;
            const uint32_t perByte = P->byteUs, fixed = (uint32_t)(P->preShort + 3 + 2) * perByte + 150 + TX_GAP_US;
            uint32_t us = (uint32_t)full * (fixed + (uint32_t)fecSize(SEG_TX_MAX + 3) * perByte);
            if (rem) us += fixed + (uint32_t)fecSize((uint16_t)((rem < 63 ? 63 : rem) + 3)) * perByte;
            return us;
        }

        uint8_t tdmaByte(bool synchro) {
            uint8_t b;
            if (cfg.role == 1) b = (uint8_t)(0x40 | ((cfg.fnFix ? cfg.fnFix - 1 : frameNb) & 0x1F));
            else {
                // 25.11: zapotrzebowanie w SLOTACH z czasu nadawania kolejki (bylo: ramki + 2 x pakiety IP). Odbiorca
                // pliku ma w kolejce glownie ACK-i TCP (ramka 94 B = ok. 1/3 slotu), a zglaszal po 2 na kazdy -> master
                // NPRv2 dawal mu 5 slotow z 15 (uzywal ~1), a brakowalo ich masterowi na przekazywanie i nadawcy.
                // Master NPRv2: potrzeba > 1 = klient "szybki" przez 32 ramki; 15 slotow na ramke dla wszystkich.
                size_t need;
                if (cfg.needAir) {
                    uint32_t us = 0;
                    for (auto& f : txAir) us += airUs(f->n, P->preShort) + TX_GAP_US;
                    {
                        std::lock_guard<std::mutex> g(qLock);
                        for (auto& k : txIp) us += pktAirUs((uint16_t)k.d->size());
                    }
                    need = (us + P->slotUs - 1) / P->slotUs;
                } else {
                    std::lock_guard<std::mutex> g(qLock);
                    need = txAir.size() + txIp.size() * 2;
                }
                if (cst == C_CONN && need < cfg.kMin) need = cfg.kMin;
                b = (uint8_t)std::min<size_t>(need, 30);
            }
            if (synchro) b |= 0x20;
            return (uint8_t)(b | parBit(b));
        }

        uint32_t airUs(uint16_t n, uint8_t preBytes) { return (uint32_t)(preBytes + 3 + n) * P->byteUs + 150; }

        // Nadanie ramki o zadanej chwili (atUs = 0: zaraz). Wybiela i wraca do odbioru dopiero na zyczenie.
        void rxService();
        bool txAt(const uint8_t* airIn, uint16_t n, int64_t atUs, uint8_t preBytes) {
            if (n > POLE_MAX) return false;
            if (rxIn) {
                // nadawanie przerwaloby odbierany pakiet (profil 14: slot klienta nachodzil na paczke mastera) -
                // najpierw dokonczyc odbior (do 15 ms), potem nadawac (spoznione nadanie lepsze niz zgubiona ramka)
                const int64_t t0 = esp_timer_get_time(), ts = rxSyncUs;
                while (rxIn && esp_timer_get_time() - t0 < 15000) rxService();
                stRxTxKill++;
                static uint32_t ostLog = 0;
                if (millis() - ostLog > 2000) {
                    ostLog = millis();
                    addLog('I', String("nadanie czekalo na koniec odbioru ") + (int32_t)(esp_timer_get_time() - t0) +
                                    " us (synchro " + (int32_t)(t0 - ts) + " us wczesniej, " +
                                    (int32_t)(t0 - lastMasterUs) + " us od poczatku ramki TDMA)");
                }
            }
            static uint8_t air[POLE_MAX];
            for (uint16_t i = 0; i < n; i++) air[i] = airIn[i] ^ PN9[i];
            // proba: ogon za ramka (wybielone zera - ciag PN9 dalej); odbiorca liczy dlugosc z bajtu L, wiec go nie czyta
            for (uint8_t t = 0; t < cfg.txTail && n < POLE_MAX; t++, n++) air[n] = PN9[n];
            radio.standby();
            radio.setPacketParamsFSK(preBytes * 8, RADIOLIB_SX126X_GFSK_PREAMBLE_DETECT_16, RADIOLIB_SX126X_GFSK_CRC_OFF, 24,
                                     RADIOLIB_SX126X_GFSK_ADDRESS_FILT_OFF, RADIOLIB_SX126X_GFSK_WHITENING_OFF,
                                     RADIOLIB_SX126X_GFSK_PACKET_FIXED, (uint8_t)n);
            radio.setDioIrqParams(RADIOLIB_SX126X_IRQ_TX_DONE | RADIOLIB_SX126X_IRQ_TIMEOUT, RADIOLIB_SX126X_IRQ_TX_DONE);
            radio.setBufferBaseAddress(0, 0);
            sxHz = (uint32_t)constrain(cfg.spiMhz < 16 ? 16 : cfg.spiMhz, 2, 16) * 1000000UL;
            sxWriteBuf(air, (uint8_t)n, 0);
            radio.clearIrqStatus();
            if (atUs) {
                int64_t now = esp_timer_get_time();
                if (atUs - now > 3000) vTaskDelay(pdMS_TO_TICKS((uint32_t)((atUs - now - 2000) / 1000)));
                while ((now = esp_timer_get_time()) < atUs - 60) {
                }
                lastTxErrUs = (int32_t)(now - atUs);
                if (now > atUs + 500) stTxLate++;
            }
            radio.setTx(0);
            const int64_t t0 = esp_timer_get_time();
            const uint32_t to = airUs(n, preBytes) + 5000;
            ulTaskNotifyTake(pdTRUE, 0);
            while (!digitalRead(RADIO_DIO1_PIN)) {
                if (esp_timer_get_time() - t0 > to) {
                    lastErr = "TX bez konca";
                    radio.clearIrqStatus();
                    return false;
                }
                taskYIELD();
            }
            radio.clearIrqStatus();
            stTx++;
            return true;
        }

        // ------------------------------------------------------------------ segmentacja (jak NprRamkaNadaj)

        void queueMid(const uint8_t* mid, uint16_t midLen) {
            auto f = std::make_shared<AirFrame>();
            f->n = buildAir(f->b, 0, mid, midLen);
            txAir.push_back(f);
        }

        void segmentIp(const uint8_t* d, uint16_t total, uint8_t addr) {
            int remaining = total < 63 ? 63 : total, sent = 0, seg = 0;
            uint8_t mid[SEG_TX_MAX + 3];
            while (remaining > 0 && seg < 8) {
                const bool last = remaining <= SEG_TX_MAX;
                const int ss = last ? remaining : SEG_TX_MAX;
                const int sz = ss < 63 ? 63 : ss;
                mid[0] = (uint8_t)(addr | parBit(addr));
                mid[1] = PROTO_IPV4;
                mid[2] = (uint8_t)(((pktCounter & 0x0F) << 4) | (last ? 0x08 : 0) | (seg & 7));
                const int fromPkt = sent < total ? total - sent : 0, cp = std::min(fromPkt, sz);
                if (cp > 0) memcpy(mid + 3, d + sent, cp);
                if (cp < sz) memset(mid + 3 + cp, 0, sz - cp);
                queueMid(mid, (uint16_t)(sz + 3));
                sent += sz;
                remaining -= ss;
                seg++;
            }
            pktCounter++;
        }

        void signalFrame(const uint8_t* fields, uint16_t n) {     // SygRamkaPush: [0xFF|adres][0x1E][pola][FF 00] >= 69 B
            uint8_t mid[260];
            mid[0] = cfg.role == 1 ? 0xFF : (uint8_t)(myAddr | parBit(myAddr));
            mid[1] = PROTO_SYG;
            memcpy(mid + 2, fields, n);
            uint16_t p = 2 + n;
            mid[p++] = 0xFF;
            mid[p++] = 0x00;
            while (p < 69) mid[p++] = 0;
            queueMid(mid, p);
        }

        // ramka sygnalizacyjna od razu, poza slotem (np. koniec okna turbo - master wtedy milczy, nie ma kolizji)
        uint32_t airUs(uint16_t n, uint8_t preBytes);
        bool txAt(const uint8_t* airIn, uint16_t n, int64_t atUs, uint8_t preBytes);
        void rxArm();
        uint8_t tdmaByte(bool synchro);
        void sygNatychmiast(const uint8_t* fields, uint16_t n) {
            uint8_t mid[260];
            mid[0] = cfg.role == 1 ? 0xFF : (uint8_t)(myAddr | parBit(myAddr));
            mid[1] = PROTO_SYG;
            memcpy(mid + 2, fields, n);
            uint16_t p = 2 + n;
            mid[p++] = 0xFF;
            mid[p++] = 0x00;
            while (p < 69) mid[p++] = 0;
            static uint8_t air[POLE_MAX];
            const uint16_t an = buildAir(air, tdmaByte(false), mid, p);
            txAt(air, an, 0, P->preLong);
            rxArm();
        }

        void putCall(uint8_t* d, const String& c) {
            memset(d, 0, 16);
            for (int i = 0; i < 15 && i < (int)c.length(); i++) d[i] = (uint8_t)c[i];
        }
        void put32(uint8_t* d, uint32_t v) {
            d[0] = v >> 24;
            d[1] = v >> 16;
            d[2] = v >> 8;
            d[3] = v;
        }
        uint32_t get32(const uint8_t* d) { return ((uint32_t)d[0] << 24) | ((uint32_t)d[1] << 16) | ((uint32_t)d[2] << 8) | d[3]; }

        void sendProsba() {                         // SygProsbaZloz
            uint8_t f[40];
            memset(f, 0, sizeof(f));
            f[0] = SYG_PROSBA;
            f[1] = 21;
            putCall(f + 2, myCall());
            put32(f + 18, cfg.want);
            f[22] = 0;
            signalFrame(f, 23);
        }
        void sendZgoda(int a) {                     // SygZgodaZloz
            uint8_t f[72];
            memset(f, 0, sizeof(f));
            f[0] = SYG_ZGODA;
            f[1] = 59;
            f[2] = (uint8_t)a;
            putCall(f + 3, kl[a].call);
            memcpy(f + 19, kl[a].ip, 4);
            put32(f + 23, kl[a].ipN);
            putCall(f + 27, myCall());
            memcpy(f + 43, cfg.ip, 4);
            memcpy(f + 47, cfg.mask, 4);
            f[51] = 0;
            f[56] = 0;
            f[61] = SYG_TDECK_MTU;                  // pole wlasne: master T-Deck -> klient moze miec wieksze MTU
            f[62] = 2;
            f[63] = (uint8_t)(cfg.mtuT >> 8);
            f[64] = (uint8_t)cfg.mtuT;
            signalFrame(f, 65);
        }
        void sendRozlacz(uint8_t typ, uint8_t a, const String& c) {
            uint8_t f[20];
            memset(f, 0, sizeof(f));
            f[0] = typ;
            f[1] = 17;
            f[2] = a;
            putCall(f + 3, c);
            signalFrame(f, 19);
        }

        // ------------------------------------------------------------------ odbior ramki

        struct Reasm { uint8_t buf[2016]; uint16_t n = 0; uint8_t pkt = 0, next = 0; bool on = false; };
        Reasm* reasm = nullptr;                     // [0..7] w PSRAM

        // master: pakiet od klienta do INNEGO klienta radiowego - od razu z powrotem w eter (lwIP ESP32 nie trasuje:
        // CONFIG_LWIP_IP_FORWARD=n). Zwraca true, gdy pakiet przejety.
        bool fwdToClient(const uint8_t* d, uint16_t n) {
            const uint8_t* dst = d + 16;
            if (!memcmp(dst, cfg.ip, 4)) return false;
            for (int i = 1; i <= MAX_KL; i++) {
                if (!kl[i].used || memcmp(kl[i].ip, dst, 3) || dst[3] < kl[i].ip[3] || dst[3] >= kl[i].ip[3] + kl[i].ipN)
                    continue;
                Pkt k;
                memcpy(k.dst, dst, 4);
                k.d = std::make_shared<PsVec>(d, d + n);
                std::lock_guard<std::mutex> g(qLock);
                if (txIp.size() < TXIP_MAX) {
                    txIp.push_back(k);
                    txIpBytes += n;
                }
                return true;
            }
            return false;
        }

        void handleSignal(const uint8_t* t, uint16_t n, uint8_t fromAddr, int32_t ta) {
            uint16_t p = 0;
            while (p + 2 <= n) {
                const uint8_t typ = t[p], dl = t[p + 1];
                if (typ == SYG_KONIEC) break;
                if (p + 2 + dl > n) break;
                const uint8_t* f = t + p;
                char c1[17], c2[17];
                if (cfg.role == 0) {
                    // 24.11 diagnostyka z modemem NPRv2 jako masterem: co master wysyla w sygnalizacji (typ, dlugosc,
                    // pierwsze 18 bajtow pola) - zeby odroznic ZGODE dla innego znaku, odmowe i ogloszenia sieci
                    static uint32_t ileLog = 0;
                    if (ileLog < 40) {
                        ileLog++;
                        String h;
                        for (int i = 2; i < 2 + dl && i < 20; i++) {
                            char b[4];
                            snprintf(b, sizeof(b), "%02X", f[i]);
                            h += b;
                        }
                        addLog('I', String("syg od mastera: typ ") + typ + " dl " + dl + " adr " + fromAddr + ": " + h);
                    }
                }
                if (typ == SYG_PROSBA && dl >= 21 && cfg.role == 1) {
                    memcpy(c1, f + 2, 16);
                    c1[16] = 0;
                    const uint8_t want = (uint8_t)get32(f + 18);
                    int a = -1;
                    for (int i = 1; i <= MAX_KL; i++)
                        if (kl[i].used && !strcmp(kl[i].call, c1)) a = i;
                    if (a < 0)
                        for (int i = 1; i <= MAX_KL; i++)
                            if (!kl[i].used) {
                                a = i;
                                break;
                            }
                    if (a > 0) {
                        Kl& k = kl[a];
                        const bool nowy = !k.used;
                        if (!k.used) {
                            k = Kl();
                            k.used = true;
                            strncpy(k.call, c1, 15);
                            // kolejny wolny kawalek puli
                            uint8_t base = cfg.pool[3];
                            for (int i = 1; i <= MAX_KL; i++)
                                if (kl[i].used && i != a && kl[i].ip[3] + kl[i].ipN > base) base = kl[i].ip[3] + kl[i].ipN;
                            k.ipN = std::max<uint8_t>(1, std::min<uint8_t>(want, 8));   // modem NPRv2 prosi o 5
                            memcpy(k.ip, cfg.pool, 3);
                            k.ip[3] = base;
                            k.slots = 1;
                        }
                        k.lastMs = millis();
                        if (ta > -200 && ta < 6000) {   // TDMA_init_TA: TA zmierzone na prosbie (okno jak wyzej)
                            k.ta = ta;
                            k.taAcc = 10 * ta;
                        } else if (ta != 100000) k.ta = ta;
                        sendZgoda(a);
                        // okresowa prosba polaczonego klienta (co ~24 s) - bez wpisu; nowy albo ponownie zgloszony - wpis
                        if (nowy || fromAddr == ADR_ODKRYCIE)
                            addLog('I', String("klient ") + c1 + " -> adres " + a + ", IP " + ipStr(k.ip) +
                                            (k.ipN > 1 ? "+" + String(k.ipN - 1) : String("")));
                    }
                } else if (typ == SYG_ZGODA && dl >= 59 && cfg.role == 0) {
                    memcpy(c1, f + 3, 16);
                    c1[16] = 0;
                    if (myCall() == String(c1)) {
                        myAddr = f[2];
                        memcpy(myIp, f + 19, 4);
                        myIpN = (uint8_t)get32(f + 23);
                        memcpy(c2, f + 27, 16);
                        c2[16] = 0;
                        strncpy(masterCall, c2, 15);
                        memcpy(mIp, f + 43, 4);
                        memcpy(mMask, f + 47, 4);
                        stZgoda++;
                        if (cst == C_CONN)
                            addLog('I', String("ZGODA - odswiezenie po ") + String((millis() - lastZgodaMs) / 1000.0f, 1) + " s");
                        lastZgodaMs = millis();
                        if (cst != C_CONN) {
                            lastProsbaMs = millis();
                            allocAgeFrames = 0;     // licznik ramek bez naszego slotu liczy od polaczenia (fw_npr_5: od razu
                                                    // "master nie daje nam slotu", bo przed polaczeniem urosl do 99)
                            mySlots = 0;
                            // master NPR-70/NPRv2: 180, chyba ze nastawa mtuk (25.11: wieksze pakiety = mniej naglowkow i ACK;
                            // NPRv2 sklada do 8 segmentow); master T-Deck podniesie polem SYG_TDECK_MTU (za ZGODA)
                            nifMtu = cfg.mtuK >= MTU_NPR ? cfg.mtuK : MTU_NPR;
                            nifSet(myIp, mMask, mIp);
                            cst = C_CONN;
                            addLog('I', String("polaczony z masterem ") + c2 + ": adres " + myAddr + ", IP " + ipStr(myIp) +
                                            ", master " + ipStr(mIp));
                            masterTdeck = false;            // T-Deck dopisuje pole SYG_TDECK_MTU za ZGODA
                            masterOkno = false;             // modem z oknem turbo dopisuje pole 0x5F za ZGODA
                        }
                    }
                } else if (typ == SYG_TURBO_ZDOLNY && dl >= 1 && cfg.role == 0 && cst == C_CONN) {
                    if (!masterOkno) addLog('I', "master: okno turbo dostepne (pliki do T-Deckow laczem turbo)");
                    masterOkno = true;
                } else if (typ == SYG_TDECK_MTU && dl >= 2 && cfg.role == 0 && cst == C_CONN) {
                    masterTdeck = true;
                    const uint16_t m = (uint16_t)((f[2] << 8) | f[3]);
                    if (m >= MTU_NPR && m <= 1400 && m != nifMtu) {
                        nifMtuSet(m);
                        addLog('I', String("master T-Deck: MTU ") + m);
                    }
                } else if (typ == SYG_ODMOWA && dl >= 33 && cfg.role == 0) {
                    memcpy(c1, f + 2, 16);
                    c1[16] = 0;
                    if (myCall() == String(c1)) addLog('I', String("master odmowil (powod ") + f[18] + ")");
                } else if ((typ == SYG_ROZL_P || typ == SYG_ROZL_Z) && dl >= 17) {
                    memcpy(c1, f + 3, 16);
                    c1[16] = 0;
                    if (cfg.role == 1 && typ == SYG_ROZL_P) {
                        for (int i = 1; i <= MAX_KL; i++)
                            if (kl[i].used && !strcmp(kl[i].call, c1)) {
                                kl[i].used = false;
                                addLog('I', String("klient ") + c1 + " sie pozegnal");
                            }
                        sendRozlacz(SYG_ROZL_Z, f[2], c1);
                    } else if (cfg.role == 0 && myCall() == String(c1)) {
                        cst = C_SEARCH;
                        myAddr = cfg.staticAddr ? cfg.staticAddr : ADR_ODKRYCIE;
                        addLog('I', "master zakonczyl polaczenie");
                    }
                }
                (void)fromAddr;
                p += 2 + dl;
            }
        }

        void handleAlloc(const uint8_t* d, int n) {             // TDMA_slave_alloc_exploitation
            static const uint8_t LUT[8] = {0, 1, 3, 7, 15, 31, 0, 0};
            int i = 2;
            bool mine = false;
            while (i + 4 < n && d[i] != 0xFF) {
                const uint8_t id = d[i];
                const uint16_t off = (uint16_t)(d[i + 1] | (d[i + 2] << 8));
                const uint8_t sl = d[i + 3] & 0x0F, mf = d[i + 4];
                if (id == myAddr && (cst == C_CONN || cfg.staticAddr)) {   // adres staly: slot juz przed polaczeniem
                    if (sl != lastSl || mf != lastMf) {
                        stAllocChg++;
                        lastSl = sl;
                        lastMf = mf;
                    }
                    myOffset10 = off;
                    mySlots = sl;
                    myMfId = mf & 0x0F;
                    myMfMask = LUT[(mf >> 4) & 7];
                    mine = true;
                }
                if (id == ADR_ODKRYCIE) {
                    discOffset10C = off;
                    discMfId = mf & 0x0F;
                    discMfMask = LUT[(mf >> 4) & 7];
                    discKnown = true;
                }
                i += 5;
            }
            if (mine) allocAgeFrames = 0;
        }

        // 27.11 fw_npr_54: TURBO DO MASTERA. Ramka: [L=dl.-91][0x5B][dl][tresc][CRC16 hi lo][zera do 91 B]. Znacznik
        // stoi w miejscu bajtu TDMA i ma zla parzystosc - NPR go nie wezmie; frameIn oddaje takie ramki do kolejki turbo.
        const uint8_t TB_ZNACZNIK = 0x5B;
        const uint8_t TB_DATA_NPR = 246;            // 255 - 5 (L, znacznik, dl, CRC) - 4 (naglowek D)
        bool     tbNprCap = false;
        uint8_t  tbNprQ[4][252];
        uint8_t  tbNprQl[4];
        uint8_t  tbNprWe = 0, tbNprWy = 0;
        uint32_t tbNprZly = 0;
        uint16_t tbCrc16(const uint8_t* d, int n) {
            uint16_t c = 0xFFFF;
            for (int i = 0; i < n; i++) {
                c ^= (uint16_t)d[i] << 8;
                for (int k = 0; k < 8; k++) c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x1021) : (uint16_t)(c << 1);
            }
            return c;
        }

        void frameIn(const uint8_t* air, uint16_t n, int64_t tSync, int rssi) {
            if (n < 4) return;
            if (tbNprCap && n >= 5 && air[1] == TB_ZNACZNIK) {
                const uint8_t dl = air[2];
                if (dl >= 2 && 5 + dl <= n) {
                    const uint16_t c = tbCrc16(air + 2, 1 + dl);
                    if (air[3 + dl] == (uint8_t)(c >> 8) && air[4 + dl] == (uint8_t)c) {
                        if ((uint8_t)(tbNprWe - tbNprWy) < 4) {
                            memcpy(tbNprQ[tbNprWe & 3], air + 3, dl);
                            tbNprQl[tbNprWe & 3] = dl;
                            tbNprWe++;
                        }
                        lastRssi = rssi;
                        return;
                    }
                }
                tbNprZly++;
                return;
            }
            const uint8_t L = air[0], tdma = air[1];
            const uint16_t fl = (uint16_t)std::min<int>((int)L + NPR_OFFSET - 1, n - 2);
            static uint8_t mid[POLE_MAX];
            bool rep = false;
            const int ml = fecDecode(air + 2, fl, mid, rep);
            if (ml <= 3) {
                stRxFec++;
                if (lastRdLatUs > 400) stFecLate++;
                return;
            }
            if (rep) stRxRep++;
            if (!parOk(mid[0])) return;
            stRxOk++;
            lastRssi = rssi;
            const uint8_t addr = mid[0] & 0x7F, proto = mid[1], seg = mid[2];
            const bool down = tdma & 0x40, synchro = tdma & 0x20;
            if (cfg.role == 0) {
                if (!down || !parOk(tdma)) return;
                frameNb = tdma & 0x1F;
                if (synchro && tSync) {
                    // poczatek paczki mastera: chwila jego nadawania = koniec slowa synchronizacji - preambula - slowo
                    lastMasterUs = tSync - (int64_t)(P->preLong + 3) * P->byteUs;
                    stTop++;
                    if (cst == C_SEARCH) cst = C_ASK;
                    if (allocAgeFrames < 99) allocAgeFrames++;
                }
                if (addr != myAddr && addr != ADR_ROZG && !(proto == PROTO_SYG) && !(proto == PROTO_ALOK)) return;
                if (proto == PROTO_ALOK) handleAlloc(mid, ml);
                else if (proto == PROTO_SYG) handleSignal(mid + 2, ml - 2, addr, 0);
                else if (proto == PROTO_IPV4 && addr == myAddr) {
                    Reasm& r = reasm[0];
                    const uint8_t pc = seg >> 4, sn = seg & 7;
                    const bool last = seg & 0x08;
                    const uint16_t sl = ml - 3;
                    if (sn == 0) {
                        r.n = 0;
                        r.pkt = pc;
                        r.on = true;
                    } else if (!r.on || pc != r.pkt || sn != r.next) {
                        r.on = false;
                        return;
                    }
                    if (r.n + sl > sizeof(r.buf)) {
                        r.on = false;
                        return;
                    }
                    memcpy(r.buf + r.n, mid + 3, sl);
                    r.n += sl;
                    r.next = sn + 1;
                    if (last) {
                        r.on = false;
                        // dlugosc z naglowka IPv4 (tresc dopelniona do 63 B)
                        uint16_t ipl = r.n >= 20 ? (uint16_t)((r.buf[2] << 8) | r.buf[3]) : 0;
                        if (ipl >= 20 && ipl <= r.n) nifInput(r.buf, ipl);
                    }
                }
                return;
            }
            // master: ramki od klientow
            if (down) return;
            if (!parOk(tdma)) return;
            if (addr >= 1 && addr <= MAX_KL && kl[addr].used) {
                Kl& k = kl[addr];
                k.lastMs = millis();
                k.rxFrames++;
                k.rssi = rssi;
                k.need = tdma & 0x1F;
                if (k.need) k.needMs = millis();
                if (synchro && tSync) {
                    const int64_t start = tSync - (int64_t)(P->preLong + 3) * P->byteUs;
                    k.ta = (int32_t)(start - lastMasterUs - (int64_t)k.offset10 * 10);
                    // TDMA_TA_measure_single_frame: filtr 0,9 + nowy pomiar; NPR-70 bierze tylko -200..2000 us, ale klient
                    // NPRv2 (surowy stempel sync, bez CONF_long_preamble_duration_for_TA) wychodzi ~2,6 ms - okno do 6 ms,
                    // przesuniecie slotu i tak ograniczone do TA_MARGIN w buildAlloc
                    if (k.ta > -200 && k.ta < 6000) k.taAcc = (9 * k.taAcc) / 10 + k.ta;
                }
            }
            if (proto == PROTO_SYG) {
                int32_t ta = 100000;                // brak pomiaru (jak s_sygOstatnieTa w NPRv2)
                if (addr == ADR_ODKRYCIE && tSync) {
                    const int64_t start = tSync - (int64_t)(P->preLong + 3) * P->byteUs;
                    ta = (int32_t)(start - lastMasterUs - (int64_t)discOffset10 * 10);
                }
                handleSignal(mid + 2, ml - 2, addr, ta);
            } else if (proto == PROTO_IPV4 && addr >= 1 && addr <= MAX_KL && kl[addr].used) {
                Reasm& r = reasm[addr];
                const uint8_t pc = seg >> 4, sn = seg & 7;
                const bool last = seg & 0x08;
                const uint16_t sl = ml - 3;
                if (sn == 0) {
                    r.n = 0;
                    r.pkt = pc;
                    r.on = true;
                } else if (!r.on || pc != r.pkt || sn != r.next) {
                    r.on = false;
                    return;
                }
                if (r.n + sl > sizeof(r.buf)) {
                    r.on = false;
                    return;
                }
                memcpy(r.buf + r.n, mid + 3, sl);
                r.n += sl;
                r.next = sn + 1;
                if (last) {
                    r.on = false;
                    uint16_t ipl = r.n >= 20 ? (uint16_t)((r.buf[2] << 8) | r.buf[3]) : 0;
                    if (ipl >= 20 && ipl <= r.n && !fwdToClient(r.buf, ipl)) nifInput(r.buf, ipl);
                }
            }
        }

        // Bajt dlugosci (pierwszy po slowie synchronizacji) -> dlugosc pakietu w ukladzie (przyciecie rejestrem 0x06BB).
        // PULAPKA (24.11, fw_npr_3: klient nie dostawal ZGODY): w odbiorze ciaglym SX1262 NIE wraca na adres bazowy -
        // kolejny pakiet zapisuje sie ZA poprzednim (nota SX1261/2 rozdz. 7.2: "in continuous mode the pointer is
        // incremented starting from the previous position"). Pierwsza ramka paczki mastera (alokacja) czytala sie dobrze,
        // druga (ZGODA) dostawala dlugosc z pierwszej i ginela w FEC. Stad rxNext = poczatek + dlugosc poprzedniego.
        void rxLen() {
            uint8_t p = 0;
            radio.readRegister(REG_RX_PTR, &p, 1);
            const uint8_t got = (uint8_t)(p - rxStart);
            if (got < 1) return;
            // kontrola wskaznika: od synchronizacji nie moglo przyjsc wiecej bajtow, niz wynika z czasu
            const int64_t el = esp_timer_get_time() - rxSyncUs;
            if (el >= 0 && el < 50000 && got > el / P->byteUs + 6) {
                stRxPtr++;
                rxArm();
                return;
            }
            uint8_t h = 0;
            radio.readBuffer(&h, 1, rxStart);
            const uint16_t N = (uint16_t)((h ^ PN9[0]) + NPR_OFFSET + 1);
            if (N > POLE_MAX) {
                stRxLong++;                     // ramka > 255 B (segment > 183 B) - SX1262 jej nie zmiesci
                rxArm();
                return;
            }
            rxExpect = N;
            pldLen((uint8_t)N);
        }

        void rxService() {
            if (rxIn && !rxExpect) rxLen();
            if (rxIn && esp_timer_get_time() - rxSyncUs > 60000) {              // zgubiony koniec pakietu
                stRxTmo++;
                rxArm();
            }
            if (!digitalRead(RADIO_DIO1_PIN)) return;
            const uint32_t irq = radio.getIrqFlags();
            if (irq & RADIOLIB_SX126X_IRQ_RX_DONE) {
                {
                    // isrUs = ostatnie zbocze DIO1; przy ramkach jedna za druga linia nie opada - wtedy pomiar zawyzony
                    // w gore tylko o czas od zdarzenia synchro (odrzucamy > 20 ms)
                    const uint32_t lat = (uint32_t)(esp_timer_get_time() - isrUs);
                    lastRdLatUs = lat < 20000 ? lat : 0;
                    if (lastRdLatUs > 400) stRdLate++;
                    if (lastRdLatUs > stRdMaxUs) stRdMaxUs = lastRdLatUs;
                }
                pldLen(POLE_MAX);               // nastepny pakiet moze juz isc (odbior ciagly) - najpierw dlugosc maks.
                uint8_t off = 0;
                const size_t nAct = radio.getPacketLength(true, &off);
                rxNext = (uint8_t)(off + nAct);
                size_t n = nAct;
                if (rxExpect && rxExpect <= n) n = rxExpect;
                static uint8_t b[POLE_MAX];
                sxReadBuf(b, (uint8_t)n, off);
                const float rs = radio.getRSSI(true);
                // tylko koniec pakietu - synchronizacja nastepnego (jesli juz przyszla) zostaje do obsluzenia
                radio.clearIrqStatus(RADIOLIB_SX126X_IRQ_RX_DONE | RADIOLIB_SX126X_IRQ_PREAMBLE_DETECTED);
                const int64_t ts = rxIn ? rxSyncUs : 0;
                rxIn = false;
                rxExpect = 0;
                stRx++;
                lastRxDoneUs = esp_timer_get_time();
                for (size_t i = 0; i < n; i++) b[i] ^= PN9[i];
                frameIn(b, (uint16_t)n, ts, (int)rs);
                return;
            }
            if (irq & RADIOLIB_SX126X_IRQ_SYNC_WORD_VALID) {
                // czas z przerwania (koniec slowa synchronizacji) - ale tylko gdy przerwanie bylo NOWE: przy ramkach
                // jedna za druga DIO1 nie opada miedzy zdarzeniami, isrUs zostaje z poczatku paczki i straznik 60 ms
                // ponizej zrywal odbior w srodku dlugiej paczki (profil 14: 7 zgubionych ramek, plik m->kl stanal)
                static uint32_t isrSeen = 0;
                rxSyncUs = (isrN != isrSeen) ? isrUs : esp_timer_get_time();
                isrSeen = isrN;
                if (rxIn) stRxReSync++;         // poprzedni pakiet bez konca (nie powinno sie zdarzac)
                radio.clearIrqStatus(RADIOLIB_SX126X_IRQ_SYNC_WORD_VALID | RADIOLIB_SX126X_IRQ_PREAMBLE_DETECTED);
                rxStart = rxNext;
                rxIn = true;
                rxExpect = 0;
                stSync++;
                // bajt dlugosci przychodzi zaraz (1 bajt = 27..143 us) - czekamy na miejscu i przycinamy od razu
                const int64_t t0 = esp_timer_get_time();
                while (rxIn && !rxExpect && esp_timer_get_time() - t0 < 3 * (int64_t)P->byteUs + 300) {
                    rxLen();
                    if (rxIn && !rxExpect) delayMicroseconds(15);
                }
                return;
            }
            radio.clearIrqStatus();
        }

        // odbior do zadanej chwili (oddaje procesor; budzi przerwanie DIO1). Konczy najwyzej ~1 ms po czasie -
        // nadawanie o czasie robi txAt (aktywne czekanie), wolajacy zostawia zapas.
        void rxUntil(int64_t untilUs) {
            int spin = 0;
            while (taskRun) {
                if (esp_timer_get_time() >= untilUs) return;
                rxService();
                if (digitalRead(RADIO_DIO1_PIN)) {      // kolejne zdarzenie juz czeka (linia nie opadla - bez przerwania)
                    if (++spin < 64) continue;
                    spin = 0;
                    vTaskDelay(1);
                    continue;
                }
                spin = 0;
                const int64_t left = untilUs - esp_timer_get_time();
                if (left <= 0) return;
                if (rxIn && !rxExpect) {                // bajt dlugosci jeszcze nie doszedl
                    delayMicroseconds(40);
                    continue;
                }
                ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(std::max<int64_t>(1, std::min<int64_t>(left / 1000, rxIn ? 2 : 20))));
            }
        }

        // ------------------------------------------------------------------ pakiety IP -> ramki

        void pumpIp() {
            for (int k = 0; k < 32; k++) {
                if (txAir.size() > 40) return;      // PRZED zdjeciem pakietu (wczesniej pakiet ginal)
                Pkt pk;
                {
                    std::lock_guard<std::mutex> g(qLock);
                    if (txIp.empty()) return;
                    pk = txIp.front();
                    txIp.pop_front();
                    txIpBytes -= pk.d->size();
                }
                if (cfg.role == 1) {
                    int a = -1;
                    for (int i = 1; i <= MAX_KL; i++)
                        if (kl[i].used && !memcmp(kl[i].ip, pk.dst, 3) && pk.dst[3] >= kl[i].ip[3] &&
                            pk.dst[3] < kl[i].ip[3] + kl[i].ipN)
                            a = i;
                    if (a < 0) continue;            // nie do klienta radiowego
                    segmentIp(pk.d->data(), (uint16_t)pk.d->size(), (uint8_t)a);
                } else if (cst == C_CONN) {
                    segmentIp(pk.d->data(), (uint16_t)pk.d->size(), myAddr);
                }
                stIpOut++;
                stIpOutB += pk.d->size();
            }
        }

        // ------------------------------------------------------------------ master: ramka TDMA

        // time_max_TX_burst z NPR-70: slot zredukowany (alokacja) + sloty danych mastera (min. 1)
        uint32_t masterBurstUs(int slots) {
            if (slots < 1) slots = 1;
            return P->redUs + SLOT_MARGIN + (uint32_t)slots * P->slotUs + (uint32_t)(slots - 1) * SLOT_MARGIN;
        }


        // Podzial ramki TDMA na: paczke mastera, sloty klientow (wg zapotrzebowania z bajtu TDMA), okno wspolne.
        // Wczesniej: paczka mastera obcieta do 60 ms (uint16_t) i klient max 4 sloty - pliki szly ~0,7 kB/s.
        // ekran dynamiczny: harmonogram (rysowanie nizej, przy zadaniu)
        uint32_t scrLastMs = 0, scrAMs = 0;
        uint8_t  scrNext = 1;                       // 1 = stan i predkosci, 2 = pliki i czat
        uint32_t scrPushUs = 16000;                 // zmierzony czas narysowania + wypchniecia pasma (w gore od razu)
        // 25.11: master w trakcie pliku odswieza co 1,5 s (rezerwacja slotow na ekran zabierala klientowi ~10 % nadawania)
        bool scrDue() { return millis() - scrLastMs >= ((cfg.role == 1 && (xTx.on || xRx.on)) ? 1500u : 450u); }
        int64_t scrNeedUs() { return (int64_t)scrPushUs * 13 / 10 + 3000; }
        int scrResSlots() {             // master z klientami: wolny koniec co drugiej ramki na ekran
            if (!scrDue() || (frameNb & 1)) return 0;
            const uint32_t sl = P->slotUs + SLOT_MARGIN;
            return (int)((scrNeedUs() + 2000 + sl - 1) / sl);
        }

        int planSlots() {
            const uint32_t sl = P->slotUs + SLOT_MARGIN;
            const uint32_t fixed = P->redUs + 2 * SLOT_MARGIN + TR_MARGIN + TA_MARGIN + sl + 4000;
            int avail = (int)((P->frameUs > fixed ? P->frameUs - fixed : 0) / sl);
            for (int i = 1; i <= MAX_KL; i++)
                if (kl[i].used) {
                    avail -= scrResSlots();
                    break;
                }
            if (avail < 2) avail = 2;
            uint32_t us = 0;
            for (auto& f : txAir) us += airUs(f->n, P->preShort) + TX_GAP_US;
            int mWant = (int)((us + P->slotUs - 1) / P->slotUs);
            int mGot = 1;
            avail -= 1;
            int cWant[MAX_KL + 1] = {0};
            for (int i = 1; i <= MAX_KL; i++) {
                if (!kl[i].used) continue;
                kl[i].slots = 1;
                avail--;
                cWant[i] = std::max<int>(0, std::min<int>(kl[i].need, 15) - 1);
            }
            mWant = std::max(0, mWant - 1);
            bool any = true;
            while (avail > 0 && any) {          // po jednym slocie na kolejke - sprawiedliwie przy wielu chetnych
                any = false;
                if (mWant > 0 && avail > 0) { mGot++; mWant--; avail--; any = true; }
                for (int i = 1; i <= MAX_KL && avail > 0; i++)
                    if (kl[i].used && cWant[i] > 0) { kl[i].slots++; cWant[i]--; avail--; any = true; }
            }
            // reszta ramki dla klientow: wolny slot nic nie kosztuje (klient nadaje tylko to, co ma, master i tak
            // slucha), a segmenty TCP wypuszczone przez ACK-i z tej paczki maja gdzie isc bez czekania na przydzial
            // 25.11: najpierw klienci aktywni (potrzeba > 0 w ostatniej sekundzie) - modem NPRv2 jako bezczynny klient
            // dostawal polowe reszty (7 slotow), a nadajacy T-Deck druga polowe (klient->master 3-4 kB/s, master->klient 8-9)
            const uint32_t nowMs = millis();
            for (int pass = 0; pass < 2; pass++) {
                any = true;
                while (avail > 0 && any) {
                    any = false;
                    for (int i = 1; i <= MAX_KL && avail > 0; i++)
                        if (kl[i].used && kl[i].slots < 15 && (pass == 1 || nowMs - kl[i].needMs < 1000)) {
                            kl[i].slots++;
                            avail--;
                            any = true;
                        }
                }
            }
            return mGot;
        }

        void buildAlloc(uint8_t* mid, uint16_t& n, int mslots) {
            uint32_t off = masterBurstUs(mslots) + SLOT_MARGIN + TR_MARGIN + TA_MARGIN;
            mid[0] = 0xFF;
            mid[1] = PROTO_ALOK;
            n = 2;
            if (cfg.preAddr >= 1 && cfg.preAddr <= MAX_KL && !kl[cfg.preAddr].used) {
                // proba: slot z gory dla klienta o stalym adresie (modem NPRv2 "adresnpr") - zeby mogl wyslac PROSBE
                const uint16_t o10 = (uint16_t)(off / 10);
                mid[n++] = cfg.preAddr;
                mid[n++] = (uint8_t)(o10 & 0xFF);
                mid[n++] = (uint8_t)(o10 >> 8);
                mid[n++] = 1;
                mid[n++] = 0;
                off += P->slotUs + SLOT_MARGIN;
            }
            for (int i = 1; i <= MAX_KL; i++) {
                if (!kl[i].used) continue;
                Kl& k = kl[i];
                // slot wczesniej o zmierzone opoznienie klienta (jak TDMA_master_allocation: offset - TA/100)
                int32_t comp = (k.taAcc > -2000 && k.taAcc < 20000) ? k.taAcc / 10 : 0;
                if (comp > (int32_t)TA_MARGIN) comp = TA_MARGIN;
                k.offset10 = (uint16_t)(((int32_t)off - comp) / 10);
                mid[n++] = (uint8_t)i;
                mid[n++] = (uint8_t)(k.offset10 & 0xFF);
                mid[n++] = (uint8_t)(k.offset10 >> 8);
                mid[n++] = (uint8_t)(k.slots & 0x0F);
                mid[n++] = 0;
                off += (uint32_t)k.slots * (P->slotUs + SLOT_MARGIN);
            }
            discOffset10 = (uint16_t)(off / 10);
            mid[n++] = ADR_ODKRYCIE;
            mid[n++] = (uint8_t)(discOffset10 & 0xFF);
            mid[n++] = (uint8_t)(discOffset10 >> 8);
            mid[n++] = 1;
            mid[n++] = cfg.discMf;                  // 0x23: co czwarta ramka (maska 3, numer 3) - jak NPR-70
            mid[n++] = 0xFF;
            while (n < cfg.allocMin) mid[n++] = 0;
        }

        void masterFrame(int64_t top) {
            pumpIp();
            if (cfg.solo && !txAir.empty() && (frameNb & 1)) {
                // ramka z kolejki sama i pierwsza (synchro, dluga preambula) - bez alokacji w tej ramce TDMA
                auto f = txAir.front();
                txAir.pop_front();
                lastMasterUs = top;
                frameNb++;
                f->b[1] = tdmaByte(true);
                txAt(f->b, f->n, top, P->preLong);
                rxArm();
                return;
            }
            const int mslots = planSlots();
            mSlotsLast = mslots;
            uint8_t mid[160];
            uint16_t ml = 0;
            buildAlloc(mid, ml, mslots);
            uint8_t air[POLE_MAX];
            uint16_t n = buildAir(air, tdmaByte(true), mid, ml);
            lastMasterUs = top;
            frameNb++;
            txAt(air, n, top, cfg.allocPre ? cfg.allocPre : P->preLong);
            const int64_t endUs = top + masterBurstUs(mslots);
            stBurst++;
            while (true) {
                if (txAir.empty()) pumpIp();        // dolewka w zaplanowanej paczce (dlugosci paczki nie zmieniamy)
                if (txAir.empty()) {
                    stBurstEmpty++;
                    break;
                }
                auto f = txAir.front();
                const uint8_t pre = cfg.dataPre ? cfg.dataPre : P->preShort;
                if (esp_timer_get_time() + cfg.dataGapUs + (int64_t)airUs(f->n, pre) > endUs) {
                    stBurstTime++;
                    break;
                }
                if (cfg.dataGapUs) delayMicroseconds(cfg.dataGapUs);
                f->b[1] = tdmaByte(false);
                txAt(f->b, f->n, 0, pre);
                txAir.pop_front();
                stBurstFr++;
            }
            rxArm();
            // wygasanie klientow (60 s ciszy)
            for (int i = 1; i <= MAX_KL; i++)
                if (kl[i].used && millis() - kl[i].lastMs > 60000) {
                    kl[i].used = false;
                    addLog('I', String("klient ") + kl[i].call + " - 60 s ciszy, usuniety");
                }
        }

        // ------------------------------------------------------------------ klient: slot

        void clientDrop(const char* why) {
            addLog('I', why);
            cst = lastMasterUs ? C_ASK : C_SEARCH;
            myAddr = cfg.staticAddr ? cfg.staticAddr : ADR_ODKRYCIE;
            mySlots = 0;
            txAir.clear();
            askNextUs = 0;
        }

        void clientSlot() {
            if (!lastMasterUs) return;
            const int64_t now = esp_timer_get_time();
            const int64_t age = now - lastMasterUs;
            // 26.11: czekamy na okno turbo (modem celowo milczy) - to nie utrata mastera
            if (tbCzekamOkno && millis() - tbCzekamMs < 5000) return;     // fw_npr_50: 5 s (odbiorca czeka do 4 s)
            if (age > 3 * (int64_t)P->frameUs) {         // zgubilismy mastera
                if (cst == C_CONN) addLog('I', "brak mastera - szukam");
                cst = C_SEARCH;
                myAddr = cfg.staticAddr ? cfg.staticAddr : ADR_ODKRYCIE;
                lastMasterUs = 0;
                return;
            }
            if (cst != C_CONN) return;
            // signaling_periodic_call (NPR-70/NPRv2): okres 4 s przy ramce >= 0,5 s, inaczej 2 s; polaczony klient
            // ponawia PROSBE co 6 okresow (master NPR-70 wygasza stacje bez prosby po 10 okresach; NPRv2 liczy tez
            // kazda ramke), a bez ZGODY przez 10 okresow zglasza sie od nowa
            const uint32_t okres = P->frameUs >= 500000 ? 4000 : 2000, ms = millis();
            // 24.11: po okresowej PROSBIE bez ZGODY ponawiamy co 6 s (wczesniej dopiero po 24 s, a zerwanie po 42 s -
            // jedna wymiana zgubiona pod obciazeniem = ponowne zgloszenie; 19:36:58 przy pliku przez modem NPRv2)
            const bool czekaNaZgode = (int32_t)(lastProsbaMs - lastZgodaMs) > 0;
            if (ms - lastProsbaMs > 6 * okres || (czekaNaZgode && ms - lastProsbaMs > 6000)) {
                lastProsbaMs = ms;
                sendProsba();                           // w naszym slocie, z naszym adresem
            }
            if (ms - lastZgodaMs > 10 * okres + 2000) clientDrop("master nie potwierdza polaczenia - zglaszam sie od nowa");
            else if (allocAgeFrames > 8) clientDrop("master nie daje nam slotu - zglaszam sie od nowa");
        }

        bool clientMaybeTx() {
            // wolane zaraz po synchro mastera (lastMasterUs swiezy): nadanie w naszym oknie
            if (!lastMasterUs) return false;
            if ((cst == C_CONN || cfg.staticAddr) && allocAgeFrames < 3 && mySlots > 0 &&
                (myMfMask == 0 || (frameNb & myMfMask) == (myMfId & myMfMask))) {
                if (cst != C_CONN) {
                    // adres staly, jeszcze bez ZGODY: w NASZYM slocie PROSBA (co 2-4 s), poza tym ramka pusta
                    txAir.clear();
                    const int64_t now = esp_timer_get_time();
                    if (now >= askNextUs) {
                        askNextUs = now + 1000000LL * (2 + (esp_random() % 3));
                        sendProsba();
                        addLog('I', "prosba w slocie adresu " + String(myAddr) + " (" + myCall() + ")");
                    }
                }
                pumpIp();
                const int64_t start = lastMasterUs + (int64_t)myOffset10 * 10 + cfg.txCorrUs;
                const int64_t endUs = start + (int64_t)mySlots * P->slotUs + (int64_t)(mySlots - 1) * SLOT_MARGIN;
                if (start - esp_timer_get_time() < 4500) {
                    stTxLate++;
                    return false;
                }
                // zapas 4 ms: rxUntil konczy do ~1 ms po czasie, przygotowanie ukladu < 1 ms, reszta - aktywne czekanie
                // w txAt (fw_npr_3: zapas 1,5 ms -> wszystkie nadania klienta ~1,3 ms za pozno)
                rxUntil(start - 4000);
                // ACK-i z paczki mastera (ta sama paczka co alokacja) zdazyly wypuscic z lwIP nowe segmenty TCP - bez
                // tego czekaly ramke TDMA dluzej (RTT 2 ramki zamiast 1)
                pumpIp();
                uint8_t nul[70];
                std::shared_ptr<AirFrame> first;
                if (!txAir.empty()) {
                    first = txAir.front();
                    txAir.pop_front();
                } else {
                    memset(nul, 0, sizeof(nul));
                    nul[0] = (uint8_t)(myAddr | parBit(myAddr));
                    nul[1] = PROTO_NULL;
                    first = std::make_shared<AirFrame>();
                    first->n = buildAir(first->b, 0, nul, 66);
                }
                first->b[1] = tdmaByte(true);
                txAt(first->b, first->n, start, P->preLong);
                stBurst++;
                stBurstFr++;
                while (true) {
                    if (txAir.empty()) pumpIp();
                    if (txAir.empty()) {
                        stBurstEmpty++;
                        break;
                    }
                    auto f = txAir.front();
                    // 25.11: dpre/gap takze u klienta (wczesniej tylko paczka mastera - dpre 8 w testach B2 dzialalo
                    // wylacznie w kierunku master -> klient)
                    const uint8_t pre = cfg.dataPre ? cfg.dataPre : P->preShort;
                    if (esp_timer_get_time() + cfg.dataGapUs + (int64_t)airUs(f->n, pre) > endUs) {
                        stBurstTime++;
                        break;
                    }
                    if (cfg.dataGapUs) delayMicroseconds(cfg.dataGapUs);
                    f->b[1] = tdmaByte(false);
                    txAt(f->b, f->n, 0, pre);
                    txAir.pop_front();
                    stBurstFr++;
                }
                rxArm();
                return true;
            }
            if (cst != C_CONN && !cfg.staticAddr && discKnown && (frameNb & discMfMask) == (discMfId & discMfMask)) {
                const int64_t now = esp_timer_get_time();
                if (now < askNextUs) return false;
                askNextUs = now + 1000000LL * (1 + (esp_random() % 3));   // co 1-3 s (rozrzut przy wielu klientach)
                myAddr = cfg.staticAddr ? cfg.staticAddr : ADR_ODKRYCIE;
                txAir.clear();
                sendProsba();
                const int64_t start = lastMasterUs + (int64_t)discOffset10C * 10 + cfg.txCorrUs;
                if (start - esp_timer_get_time() < 4500) {
                    stTxLate++;
                    txAir.clear();
                    return false;
                }
                rxUntil(start - 4000);
                if (txAir.empty() || cst == C_CONN) {   // ZGODA przyszla w miedzyczasie (z poprzedniej prosby)
                    txAir.clear();
                    return false;
                }
                auto f = txAir.front();
                txAir.pop_front();
                f->b[1] = tdmaByte(true);
                txAt(f->b, f->n, start, P->preLong);
                rxArm();
                if (cst == C_SEARCH || cst == C_ASK) addLog('I', "zgloszenie do mastera (" + myCall() + ")");
                return true;
            }
            return false;
        }

        // ------------------------------------------------------------------ ekran dynamiczny (rysuje zadanie radia)
        // Ekran i SX1262 na jednej szynie SPI: pas ekranu (45-85 linii, ~10-20 ms) idzie TYLKO w oknie ciszy w eterze -
        // klient: po swoim nadaniu, przed nastepna paczka mastera; master: koniec ramki po slocie wspolnym.

        uint64_t scrPrevIn = 0, scrPrevOut = 0;
        uint32_t scrPrevMs = 0;
        float    scrUp = 0, scrDown = 0, scrUpPk = 0, scrDownPk = 0;

        float effMax() { return (float)SEG_TX_MAX / (float)(P->preShort + 3 + 2 + 252); }   // ramka maks.: dane / eter

        void xferDraw(Adafruit_GFX& g, const Xfer& x, bool tx, int y) {
            char b[100];
            TFTCANVAS_Utils::fontSmall();
            if (!x.used) {
                g.setTextColor(0x8410);
                g.setCursor(2, y);
                g.print(tx ? "plik TX (wysylanie): -" : "plik RX (odbior): -");
                return;
            }
            const uint32_t done = x.done, tot = x.total ? x.total : 1, el = (x.on ? millis() : x.t1) - x.t0;
            const float rate = el ? done / 1024.0f / (el / 1000.0f) : 0;
            const uint16_t col = x.on ? 0x07FF : (x.ok ? 0x07E0 : 0xF800);
            snprintf(b, sizeof(b), "plik %s %s %s %s  %.2f kB/s", tx ? "TX" : "RX", x.name, tx ? "->" : "<-", x.peer, rate);
            g.setTextColor(0xFFFF);
            g.setCursor(2, y);
            g.print(String(b).substring(0, 53));
            int w = (int)(312.0f * done / tot);
            if (w > 312) w = 312;
            g.drawRect(2, y + 10, 316, 8, 0x8410);
            g.fillRect(4, y + 12, w, 4, col);
            TFTCANVAS_Utils::fontNormal();
            g.setTextColor(col);
            if (x.on) snprintf(b, sizeof(b), "%.1f z %.1f kB %u%%", done / 1024.0f, tot / 1024.0f, (unsigned)(100ULL * done / tot));
            else snprintf(b, sizeof(b), "%.1f z %.1f kB %s %.0fs", done / 1024.0f, tot / 1024.0f, x.ok ? "OK" : "BLAD", el / 1000.0f);
            g.setCursor(2, y + 31);
            g.print(b);
        }

        void scrBand(int band) {
            Adafruit_GFX& g = TFTCANVAS_Utils::gfx();
            char b[100];
            const NProf* p = (active && radioOk) ? P : nprof(cfg.prof);
            if (band == 0) {                        // czestotliwosc i moc - duzo
                g.fillRect(0, 17, 320, 45, 0x0000);
                TFTCANVAS_Utils::fontHuge();
                g.setTextColor(0xFFE0);
                snprintf(b, sizeof(b), "%.4f", cfg.freq / 1e6);
                g.setCursor(0, 55);
                g.print(b);
                TFTCANVAS_Utils::fontSmall();
                g.setTextColor(0xBDF7);
                g.setCursor(228, 20);
                g.print("MHz");
                TFTCANVAS_Utils::fontBig();
                g.setTextColor(0x07FF);
                snprintf(b, sizeof(b), "%ddBm", (int)cfg.dbm);
                g.setCursor(318 - 14 * (int)strlen(b), 55);
                g.print(b);
                return;
            }
            if (band == 1) {                        // stan, sygnal, predkosc praktyczna i teoretyczna
                const uint32_t nowMs = millis();
                const float dt = scrPrevMs ? (nowMs - scrPrevMs) / 1000.0f : 0;
                if (dt > 0.2f) {
                    const float up = (float)(stIpOutB - scrPrevOut) / 1024.0f / dt, dn = (float)(stIpInB - scrPrevIn) / 1024.0f / dt;
                    scrUp = 0.5f * scrUp + 0.5f * up;
                    scrDown = 0.5f * scrDown + 0.5f * dn;
                    if (scrUp > scrUpPk) scrUpPk = scrUp;
                    if (scrDown > scrDownPk) scrDownPk = scrDown;
                }
                scrPrevMs = nowMs;
                scrPrevIn = stIpInB;
                scrPrevOut = stIpOutB;
                g.fillRect(0, 62, 320, 80, 0x0000);
                TFTCANVAS_Utils::fontSmall();
                g.setTextColor(0xBDF7);
                g.setCursor(2, 64);
                g.print(p ? p->name : "?");
                uint16_t col;
                String st;
                if (cfg.role == 1) {
                    int n = 0;
                    for (int i = 1; i <= MAX_KL; i++)
                        if (kl[i].used) n++;
                    col = 0x07FF;
                    st = String("MASTER ") + ipStr(cfg.ip) + ", klientow " + n;
                } else if (cst == C_CONN) {
                    col = 0x07E0;
                    st = String("POLACZONY ") + masterCall + " " + ipStr(mIp) + ", ja " + ipStr(myIp);
                } else if (cst == C_ASK) {
                    col = 0xFFE0;
                    st = "zglaszam sie do mastera...";
                } else {
                    col = 0xF800;
                    st = "szukam mastera (brak jego sygnalu)";
                }
                g.setTextColor(col);
                g.setCursor(2, 74);
                g.print(st.substring(0, 53));
                snprintf(b, sizeof(b), "RSSI %d dBm  ramki %lu  FEC zle %lu  nad. %lu", lastRssi, (unsigned long)stRxOk,
                         (unsigned long)stRxFec, (unsigned long)stTx);
                g.setTextColor(0xFFFF);
                g.setCursor(2, 84);
                g.print(b);
                TFTCANVAS_Utils::fontBig();         // praktyczna - teraz (srednia ~1 s)
                g.setTextColor(0x07E0);
                snprintf(b, sizeof(b), "TX%5.2f RX%5.2f", scrUp, scrDown);
                g.setCursor(0, 110);
                g.print(b);
                TFTCANVAS_Utils::fontSmall();
                g.setTextColor(0xBDF7);
                g.setCursor(232, 96);
                g.print("kB/s");
                g.setCursor(232, 104);
                g.print("praktycznie");
                snprintf(b, sizeof(b), "szczyt TX %.2f RX %.2f kB/s, razem %.0f/%.0f kB", scrUpPk, scrDownPk, stIpOutB / 1024.0,
                         stIpInB / 1024.0);
                g.setCursor(2, 114);
                g.print(String(b).substring(0, 53));
                const float raw = p ? p->bps / 8000.0f : 0, mx = raw * effMax();
                snprintf(b, sizeof(b), "teoria: %lu kb/s = %.1f kB/s, dane maks %.1f kB/s", p ? (unsigned long)(p->bps / 1000) : 0UL, raw, mx);
                g.setTextColor(0xFD20);
                g.setCursor(2, 124);
                g.print(String(b).substring(0, 53));
                if (cfg.role == 1)
                    snprintf(b, sizeof(b), "paczka mastera %d sl. = maks %.2f kB/s w dol", mSlotsLast,
                             mx * masterBurstUs(mSlotsLast) / P->frameUs);
                else if (cst == C_CONN && mySlots) {
                    float share = (float)mySlots * P->slotUs / P->frameUs;
                    if (myMfMask) share /= (float)(myMfMask + 1);
                    snprintf(b, sizeof(b), "przydzial TX %u sl.%s = maks %.2f kB/s", (unsigned)mySlots, myMfMask ? " co 4. ramka" : "",
                             mx * share);
                } else snprintf(b, sizeof(b), "przydzial: brak (bez polaczenia)");
                g.setCursor(2, 134);
                g.print(String(b).substring(0, 53));
                return;
            }
            g.fillRect(0, 142, 320, 85, 0x0000);  // pliki i czat
            xferDraw(g, xTx, true, 144);
            xferDraw(g, xRx, false, 178);
            char c[80];
            {
                std::lock_guard<std::mutex> l(scrLock);
                memcpy(c, lastChat, sizeof(c));
            }
            TFTCANVAS_Utils::fontSmall();
            g.setTextColor(0xBDF7);
            g.setCursor(2, 214);
            g.print((String("czat: ") + (c[0] ? c : "-")).substring(0, 53));
        }

        // jedno pasmo na wywolanie, gdy jest okno ciszy (deadlineUs: nastepne zdarzenie w eterze, 0 = brak rytmu)
        void scrTick(int64_t deadlineUs) {
            if (!scrDue()) return;
            const int64_t now = esp_timer_get_time();
            if (rxIn || now - lastRxDoneUs < 4000) return;
            if (deadlineUs && deadlineUs - now < scrNeedUs()) return;
            const int band = (millis() - scrAMs > 10000) ? 0 : scrNext;
            static const int Y[3] = {17, 62, 142}, H[3] = {45, 80, 85};
            scrBand(band);
            displayNop();                           // pierwszy zapis po radiu bywa gubiony - przepada NOP
            displayDispOn();                        // przeklamany bajt potrafi zgasic ekran
            TFTCANVAS_Utils::pushRegion(0, Y[band], 320, H[band]);
            const uint32_t dt = (uint32_t)(esp_timer_get_time() - now);
            scrPushUs = dt > scrPushUs ? dt : (scrPushUs * 7 + dt) / 8;
            scrLastMs = millis();
            if (band == 0) scrAMs = scrLastMs;
            else scrNext = band == 1 ? 2 : 1;
        }

        // ------------------------------------------------------------------ zadanie

        // ------------------------------------------------------------------ TURBO (25.11)
        // Uzytkownik: "300 kb/s mialo byc 37,5 kB/s ... urzadzenia stoja blisko - dojsc do tego na stole roboczym".
        // NPR (FEC 3/4 + sumy blokow, sloty TDMA co 197 ms, przelaczanie nadawcow) ma sufit ~11 kB/s - wiec plik miedzy
        // T-Deckami idzie lacze punkt-punkt POZA NPR: ramki do 255 B jedna za druga, bez FEC (CRC sprzetowe SX1262),
        // krotka preambula, dewiacja 75 kHz (sygnal ~450 kHz miesci sie w filtrze 467 kHz), co tbWin ramek odbiorca
        // odsyla mape brakow. Uzgodnienie przez pliki UDP (S/A z flaga turbo), potem oba zadania radia wychodza z TDMA
        // na czas pliku i wracaja (phyInit). Tylko gdy po drugiej stronie jest T-Deck w bezposrednim zasiegu
        // (master T-Deck albo my masterem) - modem NPRv2 tego nie zna.
        struct TurboJob {
            bool     tx = false;
            uint8_t  okno = 0;                  // nadawca w sieci modemu: 1 = poprosilismy o okno turbo
            uint32_t oknoMs = 0;
            uint32_t oknoWysMs = 0;             // chwila, gdy prosba wyszla w naszym slocie (kolejka pusta)
            bool     npr = false;               // 27.11 fw_npr_54: turbo do mastera NPRv2 na fizyce NPR
            bool     przekaz = false;           // 27.11 fw_npr_55: T-Deck -> modem -> T-Deck (modem prowadzi)
            uint16_t nprOkno = 0;               // okno odbiorcze modemu (ramek)
            uint32_t id = 0, size = 0, crc = 0;
            String   name, peer;
            std::shared_ptr<PsVec> d;
        };
        std::mutex    turboLock;
        TurboJob*     turboPend = nullptr;      // zlecenie dla zadania radia (fudpTask -> nprTask)
        uint32_t      turboPendMs = 0;
        volatile int  tbTxRes = 0, tbRxRes = 0; // 1 = ok, -1 = nieudane (nprTask -> fudpTask)
        volatile uint32_t tbRxId = 0;
        const uint8_t TB_DATA = 251;            // tresc ramki D (255 - 4 B naglowka)

        void fileStore(const String& name, const String& peer, std::shared_ptr<PsVec> d, bool ok);

        bool turboMozliwe() { return cfg.turbo && (cfg.role == 1 || (cst == C_CONN && (masterTdeck || masterOkno))); }

        uint8_t tbLastLen = 0;
        bool turboPhy() {
            radio.standbyXOSC = false;
            spiHz(16000000UL);
            int16_t s = radio.beginFSK(freqMHz(), 300.0f, (float)cfg.tbDev, 467.0f, cfg.dbm, (uint16_t)cfg.tbPre * 8, RADIO_TCXO_VOLTAGE);
            if (s != RADIOLIB_ERR_NONE) {
                lastErr = "turbo beginFSK " + String(s);
                return false;
            }
            radio.setDio2AsRfSwitch(true);
            radio.setRxBoostedGainMode(cfg.rxBoost != 0);
            uint8_t sw[3] = {0x2D, 0xD4, 0x93};       // inne niz NPR (A2 4B 33) - ramki turbo nie myla sie z NPR
            radio.setSyncWord(sw, 3);
            radio.setCRC(2);
            radio.setWhitening(true);
            radio.setDataShaping(RADIOLIB_SHAPING_0_5);
            radio.variablePacketLengthMode(255);
            radio.setTxParams((uint8_t)cfg.dbm, RADIOLIB_SX126X_PA_RAMP_20U);   // krotkie narastanie - mniejsze przerwy
            radio.standbyXOSC = true;
            radio.standby();
            const uint8_t fb = cfg.tbFs ? RADIOLIB_SX126X_RX_TX_FALLBACK_MODE_FS : RADIOLIB_SX126X_RX_TX_FALLBACK_MODE_STDBY_XOSC;
            radio.getMod()->SPIwriteStream(RADIOLIB_SX126X_CMD_SET_RX_TX_FALLBACK_MODE, &fb, 1);
            radio.setDioIrqParams(RADIOLIB_SX126X_IRQ_TX_DONE | RADIOLIB_SX126X_IRQ_RX_DONE | RADIOLIB_SX126X_IRQ_CRC_ERR,
                                  RADIOLIB_SX126X_IRQ_TX_DONE | RADIOLIB_SX126X_IRQ_RX_DONE | RADIOLIB_SX126X_IRQ_CRC_ERR);
            radio.setBufferBaseAddress(0, 0);
            tbLastLen = 0;
            return true;
        }
        void tbParams(uint8_t len) {
            if (len == tbLastLen) return;
            radio.setPacketParamsFSK((uint16_t)cfg.tbPre * 8, RADIOLIB_SX126X_GFSK_PREAMBLE_DETECT_16, RADIOLIB_SX126X_GFSK_CRC_2_BYTE_INV,
                                     24, RADIOLIB_SX126X_GFSK_ADDRESS_FILT_OFF, RADIOLIB_SX126X_GFSK_WHITENING_ON,
                                     RADIOLIB_SX126X_GFSK_PACKET_VARIABLE, len);
            tbLastLen = len;
        }
        // pomiar turbo (na ramke): zapis bufora, polecenia, nadawanie, przerwa miedzy ramkami
        uint64_t tbTWr = 0, tbTCmd = 0, tbTAir = 0, tbTGap = 0;
        uint32_t tbNFr = 0;
        int64_t  tbLastDone = 0;
        // 27.11 fw_npr_55: tryb NPR prymitywow turbo (odbiorca przekazu przez modem) - definicje nizej
        bool tbN = false;
        uint8_t tbBezPosr = 0;                  // test (#NPRSET tbbez 1): odbiorca przekazu "nie slyszy" nadawcy
        bool tbSendN(const uint8_t* f, uint8_t len, bool dlugaPre);
        int tbRecvN(uint8_t* b, int64_t untilUs);
        bool tbSend(const uint8_t* f, uint8_t len) {
            if (tbN) return tbSendN(f, len, true);
            const int64_t tA = esp_timer_get_time();
            if (tbLastDone && tA - tbLastDone < 20000) tbTGap += (uint64_t)(tA - tbLastDone);
            tbParams(len);
            sxWriteBuf(f, len, 0);
            const int64_t tB = esp_timer_get_time();
            sxClearIrq();
            sxSetTx();
            const int64_t t0 = esp_timer_get_time(), to = (int64_t)(len + cfg.tbPre + 8) * 27 + 3000;
            while (!digitalRead(RADIO_DIO1_PIN))
                if (esp_timer_get_time() - t0 > to) {
                    radio.standby();
                    radio.clearIrqStatus();
                    tbLastDone = 0;
                    return false;
                }
            const int64_t tD = esp_timer_get_time();
            sxClearIrq();
            tbTWr += (uint64_t)(tB - tA);
            tbTCmd += (uint64_t)(t0 - tB);
            tbTAir += (uint64_t)(tD - t0);
            tbNFr++;
            tbLastDone = esp_timer_get_time();
            stTx++;
            return true;
        }
        void tbRxStart() {
            if (tbN) {
                rxArm();
                return;
            }
            radio.standby();
            tbParams(255);
            radio.clearIrqStatus();
            radio.setRx(RADIOLIB_SX126X_RX_TIMEOUT_INF);
        }
        // odbior jednej ramki do chwili untilUs; zwraca dlugosc (0 = nic albo blad CRC)
        uint32_t tbRxCrc = 0, tbRxLate = 0;
        int tbRecv(uint8_t* b, int64_t untilUs) {
            if (tbN) return tbRecvN(b, untilUs);
            while (esp_timer_get_time() < untilUs) {
                if (!digitalRead(RADIO_DIO1_PIN)) continue;
                // 25.11: odczyt stanu przez RadioLib (szybkie sxGetIrq/sxRxBuf w fw_npr_38 gubily RX_DONE - 0 ramek)
                const int64_t tIrq = isrUs;
                const uint32_t irq = radio.getIrqFlags();
                if (irq & RADIOLIB_SX126X_IRQ_RX_DONE) {
                    uint8_t off = 0;
                    const size_t n = radio.getPacketLength(true, &off);
                    if (!(irq & RADIOLIB_SX126X_IRQ_CRC_ERR) && n > 0 && n <= 255) {
                        if (esp_timer_get_time() - tIrq > 250) tbRxLate++;
                        sxReadBuf(b, (uint8_t)n, off);
                        radio.clearIrqStatus();
                        stRxOk++;
                        return (int)n;
                    }
                    radio.clearIrqStatus();
                    stRxFec++;              // w turbo: zly CRC
                    tbRxCrc++;
                    continue;
                }
                radio.clearIrqStatus();
            }
            return 0;
        }

        int turboTxCore(TurboJob& j);
        int turboTx(TurboJob& j) {
            tbTWr = tbTCmd = tbTAir = tbTGap = 0;
            tbNFr = 0;
            tbLastDone = 0;
            const int r = turboTxCore(j);
            if (tbNFr)
                addLog('I', String("turbo TX: ramek ") + tbNFr + ", na ramke: zapis " + (uint32_t)(tbTWr / tbNFr) + " us, polecenia " +
                                (uint32_t)(tbTCmd / tbNFr) + " us, nadawanie " + (uint32_t)(tbTAir / tbNFr) + " us, przerwa " +
                                (uint32_t)(tbTGap / tbNFr) + " us");
            return r;
        }
        // 26.11: znak wywolawczy w ramkach turbo (H/R na poczatku, E/K na koncu pliku) - identyfikacja stacji
        uint8_t tbZnak(uint8_t* d) {
            const String zn = myCall();
            const uint8_t zl = (uint8_t)std::min<int>(zn.length(), 16);
            memcpy(d, zn.c_str(), zl);
            return zl;
        }
        String tbZnakZ(const uint8_t* d, int n) {
            char c[17];
            const int m = std::max(0, std::min(n, 16));
            for (int i = 0; i < m; i++) c[i] = (d[i] >= 32 && d[i] < 127) ? (char)d[i] : '?';
            c[m] = 0;
            return String(c);
        }
        int turboTxCore(TurboJob& j) {
            const uint8_t id8 = (uint8_t)j.id;
            const uint16_t n = (uint16_t)((j.size + TB_DATA - 1) / TB_DATA);
            std::vector<uint8_t, PsAlloc<uint8_t>> ack(n, 0);
            static uint8_t f[256], r[256];
            // 1) powitanie: odbiorca wchodzi w turbo po nadaniu A przez NPR (do ~0,5 s)
            bool ready = false;
            const int64_t tH = esp_timer_get_time();
            while (!ready && esp_timer_get_time() - tH < 3000000) {
                f[0] = 'H';
                f[1] = id8;
                tbSend(f, (uint8_t)(2 + tbZnak(f + 2)));
                tbRxStart();
                const int64_t until = esp_timer_get_time() + 6000;
                int k;
                while ((k = tbRecv(r, until)) > 0)
                    if (k >= 2 && r[0] == 'R' && r[1] == id8) {
                        ready = true;
                        if (k > 2) addLog('I', "turbo: odbiorca " + tbZnakZ(r + 2, k - 2));
                        break;
                    }
            }
            if (!ready) return -1;
            addLog('I', String("turbo: odbiorca gotowy po ") + (uint32_t)((esp_timer_get_time() - tH) / 1000) + " ms powitania");
            int32_t maxSent = -1;
            uint32_t sentB = 0;
            int ciszaQ = 0;
            const uint16_t W = (uint16_t)constrain(cfg.tbWin, 8, 255);
            static uint16_t win[256];
            uint16_t cum = 0;
            while (true) {
                while (cum < n && ack[cum]) cum++;
                if (cum >= n) break;
                // okno: najpierw braki ponizej maxSent, potem nowe
                uint16_t wn = 0;
                for (int32_t s = cum; s <= maxSent && s < (int32_t)n && wn < W; s++)
                    if (!ack[s]) win[wn++] = (uint16_t)s;
                for (int32_t s = maxSent + 1; s < (int32_t)n && wn < W; s++) win[wn++] = (uint16_t)s;
                for (uint16_t i = 0; i < wn; i++) {
                    const uint16_t s = win[i];
                    const uint32_t off = (uint32_t)s * TB_DATA;
                    const uint8_t len = (uint8_t)std::min<uint32_t>(TB_DATA, j.size - off);
                    f[0] = 'D';
                    f[1] = id8;
                    f[2] = s & 0xFF;
                    f[3] = s >> 8;
                    memcpy(f + 4, j.d->data() + off, len);
                    if (!tbSend(f, (uint8_t)(4 + len))) return -1;
                    if ((int32_t)s > maxSent) {
                        maxSent = s;
                        sentB = std::min<uint32_t>(j.size, off + len);
                        xTx.done = sentB;
                    }
                }
                // pytanie o mape brakow
                bool got = false;
                for (int t = 0; t < 6 && !got; t++) {
                    f[0] = 'Q';
                    f[1] = id8;
                    f[2] = maxSent & 0xFF;
                    f[3] = (maxSent >> 8) & 0xFF;
                    tbSend(f, 4);
                    tbRxStart();
                    const int64_t until = esp_timer_get_time() + 12000;
                    int k;
                    while ((k = tbRecv(r, until)) > 0)
                        if (k >= 36 && r[0] == 'A' && r[1] == id8) {
                            const uint16_t c = r[2] | (r[3] << 8);
                            for (uint32_t s = 0; s < c && s < n; s++) ack[s] = 1;
                            for (int i = 0; i < 256; i++)
                                if ((r[4 + i / 8] >> (i % 8)) & 1) {
                                    const uint32_t s = (uint32_t)c + i;
                                    if (s < n) ack[s] = 1;
                                }
                            got = true;
                            break;
                        }
                }
                if (!got && ++ciszaQ > 3) return -1;
                if (got) ciszaQ = 0;
            }
            // 2) koniec: odbiorca sprawdza CRC calosci (do ~2 s - liczy CRC duzego pliku)
            for (int t = 0; t < 50; t++) {
                f[0] = 'E';
                f[1] = id8;
                tbSend(f, (uint8_t)(2 + tbZnak(f + 2)));
                tbRxStart();
                const int64_t until = esp_timer_get_time() + 40000;
                int k;
                while ((k = tbRecv(r, until)) > 0)
                    if (k >= 3 && r[0] == 'K' && r[1] == id8) return r[2] == 1 ? 1 : -2;
            }
            return -1;
        }

        int turboRxCore(TurboJob& j, uint32_t& dup, uint32_t& okFr);
        int turboRx(TurboJob& j) {
            tbRxCrc = tbRxLate = 0;
            uint32_t dup = 0, okFr = 0;
            const int r = turboRxCore(j, dup, okFr);
            addLog('I', String("turbo RX: ramek D dobrych ") + okFr + ", powtorzonych " + dup + ", zly CRC " + tbRxCrc +
                            ", odczyt pozno (>250 us) " + tbRxLate);
            return r;
        }
        uint32_t tbBezOdrz = 0;
        int turboRxCore(TurboJob& j, uint32_t& dup, uint32_t& okFr) {
            const uint8_t id8 = (uint8_t)j.id;
            const uint8_t td = tbN ? TB_DATA_NPR : TB_DATA;      // fw_npr_55: przekaz przez modem - ramki NPR
            const uint16_t n = (uint16_t)((j.size + td - 1) / td);
            bool bezA = false;                                   // test tbbez: miedzy g (modem -> A) a Q (modem -> my)
            std::vector<uint8_t, PsAlloc<uint8_t>> have(n, 0);
            uint32_t got = 0;
            static uint8_t b[256], f[64];
            int64_t last = esp_timer_get_time();
            const int64_t koniec = last + 15000000LL + (int64_t)j.size * 200;   // >= 5 kB/s
            bool done = false, ok = false;
            tbRxStart();
            while (esp_timer_get_time() < koniec && esp_timer_get_time() - last < 4000000) {
                const int k = tbRecv(b, esp_timer_get_time() + 20000);
                if (k < 2 || b[1] != id8) continue;
                last = esp_timer_get_time();
                if (tbN && tbBezPosr) {
                    if (b[0] == 'g') bezA = true;
                    else if (b[0] == 'Q') bezA = false;
                    else if (b[0] == 'D' && bezA) {
                        tbBezOdrz++;
                        continue;
                    }
                }
                if (b[0] == 'D' && k > 4) {
                    const uint16_t s = b[2] | (b[3] << 8);
                    const uint32_t off = (uint32_t)s * td;
                    const int len = k - 4;
                    okFr++;
                    if (s < n && have[s]) dup++;
                    if (s < n && !have[s] && off + len <= j.size) {
                        memcpy(j.d->data() + off, b + 4, len);
                        have[s] = 1;
                        got++;
                        xRx.done = std::min<uint32_t>(j.size, got * td);
                        if (got >= n && !done) {        // komplet: CRC teraz, zeby E dostalo K bez czekania
                            ok = crc32(j.d->data(), j.size) == j.crc;
                            done = true;
                        }
                    }
                    continue;
                }
                if (b[0] == 'H') {
                    static uint32_t hZnakId = 0;
                    if (k > 2 && hZnakId != j.id) {
                        hZnakId = j.id;
                        addLog('I', "turbo: nadawca " + tbZnakZ(b + 2, k - 2));
                    }
                    f[0] = 'R';
                    f[1] = id8;
                    tbSend(f, (uint8_t)(2 + tbZnak(f + 2)));
                } else if (b[0] == 'Q') {
                    uint16_t c = 0;
                    while (c < n && have[c]) c++;
                    memset(f, 0, 36);
                    f[0] = 'A';
                    f[1] = id8;
                    f[2] = c & 0xFF;
                    f[3] = c >> 8;
                    for (int i = 0; i < 256; i++)
                        if ((uint32_t)c + i < n && have[c + i]) f[4 + i / 8] |= (uint8_t)(1 << (i % 8));
                    tbSend(f, 36);
                } else if (b[0] == 'E') {
                    if (got >= n) {
                        if (!done) {
                            ok = crc32(j.d->data(), j.size) == j.crc;
                            done = true;
                        }
                        f[0] = 'K';
                        f[1] = id8;
                        f[2] = ok ? 1 : 0;
                        const uint8_t kl = (uint8_t)(3 + tbZnak(f + 3));
                        tbSend(f, kl);
                        // jeszcze chwila na powtorzone E (nasze K moglo zginac); przez modem dluzej - jego petla wolniejsza
                        tbRxStart();
                        const int64_t t1 = esp_timer_get_time() + (tbN ? 500000 : 60000);
                        int kk;
                        while ((kk = tbRecv(b, t1)) > 0)
                            if (kk >= 2 && b[0] == 'E' && b[1] == id8) {
                                tbSend(f, kl);
                                tbRxStart();
                            }
                        break;
                    } else {
                        uint16_t c = 0;                 // E przed kompletem - odeslij mape
                        while (c < n && have[c]) c++;
                        memset(f, 0, 36);
                        f[0] = 'A';
                        f[1] = id8;
                        f[2] = c & 0xFF;
                        f[3] = c >> 8;
                        for (int i = 0; i < 256; i++)
                            if ((uint32_t)c + i < n && have[c + i]) f[4 + i / 8] |= (uint8_t)(1 << (i % 8));
                        tbSend(f, 36);
                    }
                }
                tbRxStart();
            }
            return done ? (ok ? 1 : -2) : -1;
        }

        // 27.11 fw_npr_54: ramka turbo na fizyce NPR (txAt wybiela PN9 jak ramki NPR)
        bool tbSendN(const uint8_t* f, uint8_t len, bool dlugaPre) {
            static uint8_t a[POLE_MAX];
            if (len > 250) return false;
            uint16_t n = (uint16_t)(5 + len);
            if (n < 91) n = 91;
            memset(a, 0, n);
            a[0] = (uint8_t)(n - 91);
            a[1] = TB_ZNACZNIK;
            a[2] = len;
            memcpy(a + 3, f, len);
            const uint16_t c = tbCrc16(a + 2, 1 + len);
            a[3 + len] = (uint8_t)(c >> 8);
            a[4 + len] = (uint8_t)c;
            const int64_t tA = esp_timer_get_time();
            if (tbLastDone && tA - tbLastDone < 20000) tbTGap += (uint64_t)(tA - tbLastDone);
            const bool ok = txAt(a, n, 0, dlugaPre ? P->preLong : P->preShort);
            if (ok) {
                tbLastDone = esp_timer_get_time();
                tbTAir += (uint64_t)(tbLastDone - tA);
                tbNFr++;
            }
            return ok;
        }
        // odbior jednej ramki turbo do chwili untilUs (tor odbiorczy NPR, frameIn odklada ramki ze znacznikiem)
        int tbRecvN(uint8_t* b, int64_t untilUs) {
            int spin = 0;
            while (true) {
                if (tbNprWy != tbNprWe) {
                    const uint8_t k = tbNprWy & 3;
                    const int n = tbNprQl[k];
                    memcpy(b, tbNprQ[k], n);
                    tbNprWy++;
                    return n;
                }
                if (esp_timer_get_time() >= untilUs) return 0;
                rxService();
                if (tbNprWy != tbNprWe) continue;
                if (digitalRead(RADIO_DIO1_PIN)) {
                    if (++spin < 64) continue;
                    spin = 0;
                    vTaskDelay(1);
                    continue;
                }
                spin = 0;
                if (rxIn && !rxExpect) {
                    delayMicroseconds(40);
                    continue;
                }
                const int64_t left = untilUs - esp_timer_get_time();
                if (left <= 0) return 0;
                ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(std::max<int64_t>(1, std::min<int64_t>(left / 1000, 2))));
            }
        }
        int turboTxNpr(TurboJob& j) {
            const uint8_t id8 = (uint8_t)j.id;
            const uint16_t n = (uint16_t)((j.size + TB_DATA_NPR - 1) / TB_DATA_NPR);
            std::vector<uint8_t, PsAlloc<uint8_t>> ack(n, 0);
            static uint8_t f[256], r[256];
            // 1) powitanie: modem milczy juz (po naszym A), petla glowna modemu odpowiada do ~30 ms
            bool ready = false;
            const int64_t tH = esp_timer_get_time();
            while (!ready && esp_timer_get_time() - tH < 3000000) {
                f[0] = 'H';
                f[1] = id8;
                tbSendN(f, (uint8_t)(2 + tbZnak(f + 2)), true);
                rxArm();
                const int64_t until = esp_timer_get_time() + 80000;
                int k;
                while ((k = tbRecvN(r, until)) > 0)
                    if (k >= 2 && r[0] == 'R' && r[1] == id8) {
                        ready = true;
                        if (k > 2) addLog('I', "turbo NPR: modem " + tbZnakZ(r + 2, k - 2));
                        break;
                    }
            }
            if (!ready) return -1;
            addLog('I', String("turbo NPR: modem gotowy po ") + (uint32_t)((esp_timer_get_time() - tH) / 1000) + " ms powitania");
            int32_t maxSent = -1;
            int ciszaQ = 0;
            uint16_t W = (uint16_t)constrain(std::min<int>(cfg.tbWin, j.nprOkno ? j.nprOkno : 48), 1, 255);
            static uint16_t win[256];
            uint16_t cum = 0;
            while (true) {
                while (cum < n && ack[cum]) cum++;
                if (cum >= n) break;
                // porcja: najpierw braki ponizej maxSent, potem nowe - najwyzej tyle, ile modem ma wolnych slotow
                uint16_t wn = 0;
                for (int32_t s = cum; s <= maxSent && s < (int32_t)n && wn < W; s++)
                    if (!ack[s]) win[wn++] = (uint16_t)s;
                for (int32_t s = maxSent + 1; s < (int32_t)n && wn < W; s++) win[wn++] = (uint16_t)s;
                for (uint16_t i = 0; i < wn; i++) {
                    const uint16_t s = win[i];
                    const uint32_t off = (uint32_t)s * TB_DATA_NPR;
                    const uint8_t len = (uint8_t)std::min<uint32_t>(TB_DATA_NPR, j.size - off);
                    f[0] = 'D';
                    f[1] = id8;
                    f[2] = s & 0xFF;
                    f[3] = s >> 8;
                    memcpy(f + 4, j.d->data() + off, len);
                    if (!tbSendN(f, (uint8_t)(4 + len), i == 0)) return -1;
                    if ((int32_t)s > maxSent) {
                        maxSent = s;
                        xTx.done = std::min<uint32_t>(j.size, off + len);
                    }
                }
                if (wn == 0) vTaskDelay(pdMS_TO_TICKS(20));     // okno modemu pelne - przegladarka odbiera
                // pytanie o mape brakow
                bool got = false;
                for (int t = 0; t < 6 && !got; t++) {
                    f[0] = 'Q';
                    f[1] = id8;
                    f[2] = maxSent & 0xFF;
                    f[3] = (maxSent >> 8) & 0xFF;
                    tbSendN(f, 4, t > 0 || wn == 0);
                    rxArm();
                    const int64_t until = esp_timer_get_time() + 100000;
                    int k;
                    while ((k = tbRecvN(r, until)) > 0)
                        if (k >= 36 && r[0] == 'A' && r[1] == id8) {
                            const uint16_t c = r[2] | (r[3] << 8);
                            for (uint32_t s = 0; s < c && s < n; s++) ack[s] = 1;
                            for (int i = 0; i < 256; i++)
                                if ((r[4 + i / 8] >> (i % 8)) & 1) {
                                    const uint32_t s = (uint32_t)c + i;
                                    if (s < n) ack[s] = 1;
                                }
                            if (k >= 38) W = (uint16_t)std::min<int>(cfg.tbWin, r[36] | (r[37] << 8));
                            got = true;
                            break;
                        }
                }
                if (!got && ++ciszaQ > 3) return -1;
                if (got) ciszaQ = 0;
            }
            // 2) koniec: modem odpowiada K, gdy przegladarka ma juz caly plik i CRC calosci sie zgadza
            for (int t = 0; t < 80; t++) {
                f[0] = 'E';
                f[1] = id8;
                tbSendN(f, (uint8_t)(2 + tbZnak(f + 2)), true);
                rxArm();
                const int64_t until = esp_timer_get_time() + 100000;
                int k;
                while ((k = tbRecvN(r, until)) > 0)
                    if (k >= 3 && r[0] == 'K' && r[1] == id8) return r[2] == 1 ? 1 : -2;
            }
            return -1;
        }
        // 27.11 fw_npr_55: nadawca przekazu - nadaje to, co zleci modem (g: baza + maska 64 bitow), az do wyniku (k)
        int turboTxPrzekaz(TurboJob& j) {
            const uint8_t id8 = (uint8_t)j.id;
            const uint16_t n = (uint16_t)((j.size + TB_DATA_NPR - 1) / TB_DATA_NPR);
            static uint8_t f[256], r[256];
            bool start = false;
            const int64_t t0 = esp_timer_get_time();
            int64_t ost = t0;                   // ostatnia ramka tej wymiany (od modemu albo od B)
            int64_t wysH = 0;
            int pytan = 0;
            uint32_t maxOff = 0;
            while (true) {
                const int64_t now = esp_timer_get_time();
                if (!start) {
                    if (now - t0 > 6000000) return -1;
                    if (now - wysH > 150000) {      // gotowosc, az modem sie odezwie
                        f[0] = 'h';
                        f[1] = id8;
                        tbSendN(f, (uint8_t)(2 + tbZnak(f + 2)), true);
                        rxArm();
                        wysH = esp_timer_get_time();
                    }
                } else if (now - ost > 1000000) {   // modem dlugo milczy - pytanie o stan
                    if (++pytan > 8) return -1;
                    f[0] = 'e';
                    f[1] = id8;
                    tbSendN(f, 2, true);
                    rxArm();
                    ost = esp_timer_get_time();
                }
                int k = tbRecvN(r, esp_timer_get_time() + 20000);
                if (k < 2 || r[1] != id8) continue;
                ost = esp_timer_get_time();
                pytan = 0;
                if (r[0] == 'w') {
                    if (!start) addLog('I', "turbo przez modem: modem czeka na odbiorce");
                    start = true;
                } else if ((r[0] == 'k' || r[0] == 'K') && k >= 3) {
                    // k od modemu: 1 = doszedl, 0 = zly CRC u odbiorcy, 2 = przekaz przerwany (wtedy plik zwyklym NPR);
                    // K slyszane wprost od odbiorcy (odpowiedz na E modemu) to ten sam wynik
                    return r[2] == 1 ? 1 : (r[2] == 0 ? -2 : -1);
                } else if (r[0] == 'g' && k >= 12) {
                    if (!start) addLog('I', String("turbo przez modem: pierwsze zlecenie po ") +
                                            (uint32_t)((esp_timer_get_time() - t0) / 1000) + " ms");
                    start = true;
                    const uint16_t base = r[2] | (r[3] << 8);
                    bool pierwsza = true;
                    for (int i = 0; i < 64; i++) {
                        if (!((r[4 + i / 8] >> (i % 8)) & 1)) continue;
                        const uint32_t sIdx = (uint32_t)base + i;
                        if (sIdx >= n) break;
                        const uint32_t off = sIdx * TB_DATA_NPR;
                        const uint8_t len = (uint8_t)std::min<uint32_t>(TB_DATA_NPR, j.size - off);
                        f[0] = 'D';
                        f[1] = id8;
                        f[2] = sIdx & 0xFF;
                        f[3] = sIdx >> 8;
                        memcpy(f + 4, j.d->data() + off, len);
                        if (!tbSendN(f, (uint8_t)(4 + len), pierwsza)) return -1;
                        pierwsza = false;
                        if (off + len > maxOff) {
                            maxOff = off + len;
                            xTx.done = maxOff;
                        }
                    }
                    rxArm();
                    ost = esp_timer_get_time();
                }
            }
        }
        int turboTxPrzekazLog(TurboJob& j) {
            tbTWr = tbTCmd = tbTAir = tbTGap = 0;
            tbNFr = 0;
            tbLastDone = 0;
            tbNprZly = 0;
            tbNprWe = tbNprWy = 0;
            tbNprCap = true;
            rxArm();
            const int r = turboTxPrzekaz(j);
            tbNprCap = false;
            if (tbNFr)
                addLog('I', String("turbo przez modem TX: ramek ") + tbNFr + ", na ramke: nadanie " + (uint32_t)(tbTAir / tbNFr) +
                                " us, zlych ramek " + tbNprZly);
            return r;
        }
        int turboRxNprLog(TurboJob& j) {
            tbRxCrc = tbRxLate = 0;
            tbBezOdrz = 0;
            uint32_t dup = 0, okFr = 0;
            tbNprWe = tbNprWy = 0;
            tbNprCap = true;
            tbN = true;
            const int r = turboRxCore(j, dup, okFr);
            tbN = false;
            tbNprCap = false;
            addLog('I', String("turbo przez modem RX: ramek D dobrych ") + okFr + ", powtorzonych " + dup + ", zlych " + tbNprZly +
                            (tbBezPosr ? String(", odrzuconych od nadawcy (test tbbez) ") + tbBezOdrz : String("")));
            return r;
        }
        int turboTxNprLog(TurboJob& j) {
            tbTWr = tbTCmd = tbTAir = tbTGap = 0;
            tbNFr = 0;
            tbLastDone = 0;
            tbNprZly = 0;
            tbNprWe = tbNprWy = 0;
            tbNprCap = true;
            rxArm();
            const int r = turboTxNpr(j);
            tbNprCap = false;
            if (tbNFr)
                addLog('I', String("turbo NPR TX: ramek ") + tbNFr + ", na ramke: nadanie " + (uint32_t)(tbTAir / tbNFr) +
                                " us, przerwa " + (uint32_t)(tbTGap / tbNFr) + " us, zlych ramek od modemu " + tbNprZly);
            return r;
        }

        // wolane z zadania radia; zwraca true, gdy bylo zlecenie (NPR trzeba zsynchronizowac od nowa)
        bool turboRun() {
            TurboJob* j = nullptr;
            {
                std::lock_guard<std::mutex> g(turboLock);
                if (!turboPend) return false;
                // odbiorca: najpierw niech wyjdzie A (i reszta kolejki) przez NPR - do 2 s. 26.11 fw_npr_47: w tym czasie
                // modem moze juz milczec dla nadawcy - to nie utrata mastera (flaga czekania). fw_npr_48: po 2 s wchodzimy
                // w odbior turbo takze z niepusta kolejka (pierwsze A zwykle juz wyszlo i nadawca czeka w turbo)
                if (!turboPend->tx) {
                    if (!tbCzekamOkno) {
                        tbCzekamOkno = true;
                        tbCzekamMs = turboPendMs;
                    }
                    const uint32_t odZgody = millis() - turboPendMs;
                    if (cfg.role == 0 && masterOkno && !masterTdeck) {
                        // 26.11 fw_npr_50: w sieci modemu odbior turbo dopiero, gdy modem ucichnie - znak, ze nadawca
                        // dostal nasze A i ma okno. Bez ciszy w 4 s A zginelo: zostajemy w NPR, nadawca ponowi S
                        // fw_npr_51: cisza = >= 600 ms bez mastera (3 ramki; 250 ms lapalo jedna zgubiona ramke) i tylko gdy
                        // nasze A juz wyszlo (bez niego nadawca nie moze miec okna)
                        bool pusto;
                        {
                            std::lock_guard<std::mutex> g2(qLock);
                            pusto = txIp.empty() && txAir.empty();
                        }
                        const bool cisza = pusto && lastMasterUs && esp_timer_get_time() - lastMasterUs > 600000;
                        if (!cisza) {
                            if (odZgody < (turboPend->przekaz ? 7000u : 4000u)) return false;
                            addLog('I', "turbo: modem nie ucichl (nadawca bez naszego A?) - zostaje w NPR");
                            xferEnd(xRx, 0, false);
                            delete turboPend;
                            turboPend = nullptr;
                            tbCzekamOkno = false;
                            tbRxRes = -1;
                            return false;
                        }
                        addLog('I', String("turbo: modem ucichl po ") + odZgody + " ms od zgody - odbior turbo");
                    } else {
                        bool pusto;
                        {
                            std::lock_guard<std::mutex> g2(qLock);
                            pusto = txIp.empty() && txAir.empty();
                        }
                        if (!pusto && odZgody < 2000) return false;
                        addLog('I', String("turbo: ") + (pusto ? "zgoda wyszla po " : "kolejka niepusta po ") + odZgody +
                                        " ms - odbior turbo");
                    }
                }
                // nadawca w sieci modemu NPRv2: najpierw prosba o okno turbo (cisza mastera) w naszym slocie,
                // potem ~0,5 s na jej nadanie i przetworzenie (modem cichnie od nastepnej ramki TDMA)
                if (turboPend->tx && turboPend->npr) {
                    // 27.11 fw_npr_54: modem cichnie sam, gdy nasze A juz wyjdzie (do ~0,5 s) - bez prosby o okno
                    if (!turboPend->oknoWysMs) {
                        turboPend->oknoWysMs = millis();
                        tbCzekamOkno = true;
                        tbCzekamMs = millis();
                    }
                    const uint32_t odW = millis() - turboPend->oknoWysMs;
                    const bool cisza = !lastMasterUs || esp_timer_get_time() - lastMasterUs > 250000;
                    if (!cisza || odW < 300) {
                        if (odW < 3000) return false;
                        addLog('I', "turbo: modem nie ucichl w 3 s - wysylam przez NPR");
                        tbCzekamOkno = false;
                        delete turboPend;
                        turboPend = nullptr;
                        tbTxRes = -1;
                        return false;
                    }
                } else if (turboPend->tx && cfg.role == 0 && masterOkno && !masterTdeck) {
                    if (turboPend->okno == 0) {
                        const uint16_t d100 = (uint16_t)constrain((int)(turboPend->size / 2000 + 40), 20, 600);
                        const uint8_t fl[4] = {SYG_TURBO_OKNO, 2, (uint8_t)d100, (uint8_t)(d100 >> 8)};
                        // 26.11 fw_npr_49: prosba o okno ma byc JEDYNA ramka w kolejce - modem cichnie zaraz po niej,
                        // a reszta kolejki czekalaby na slot, ktorego juz nie bedzie (my czekamy na pusta kolejke)
                        txAir.clear();
                        {
                            std::lock_guard<std::mutex> g2(qLock);
                            txIp.clear();
                            txIpBytes = 0;
                        }
                        signalFrame(fl, 4);
                        turboPend->okno = 1;
                        turboPend->oknoMs = millis();
                        tbCzekamOkno = true;
                        tbCzekamMs = millis();
                        addLog('I', String("turbo: prosze modem o okno ") + (d100 / 10) + " s");
                        return false;
                    }
                    if (!txAir.empty()) return false;               // prosba jeszcze czeka na nasz slot
                    if (!turboPend->oknoWysMs) turboPend->oknoWysMs = millis();
                    // 26.11 v2: cisze liczymy od NADANIA prosby (fw_npr_43 liczyl od kolejki - prosba czekala na slot,
                    // sprawdzenie wypadalo za wczesnie, "odmowa", a modem dawal okno i milczal 29 s bez konca okna).
                    // Modem cichnie od nastepnej ramki TDMA po odbiorze prosby (<= ~0,2 s).
                    const uint32_t odW = millis() - turboPend->oknoWysMs;
                    const bool cisza = !lastMasterUs || esp_timer_get_time() - lastMasterUs > 250000;
                    if (!cisza || odW < 300) {
                        if (odW < 1500) return false;
                        // dalej nadaje = odmowa (przerwa po poprzednim oknie) albo prosba zginela; na wszelki wypadek
                        // koniec okna (gdyby jednak przyznal) i ponowienie calego uzgodnienia po 5 s
                        addLog('I', "turbo: modem nie ucichl (odmowa okna) - ponowie");
                        const uint8_t fl[4] = {SYG_TURBO_OKNO, 2, 0, 0};
                        sygNatychmiast(fl, 4);
                        tbCzekamOkno = false;
                        delete turboPend;
                        turboPend = nullptr;
                        tbTxRes = -3;
                        return false;
                    }
                }
                j = turboPend;
                turboPend = nullptr;
                tbCzekamOkno = false;
            }
            const uint32_t t0 = millis();
            const bool bylPolaczony = cfg.role == 0 && (cst == C_CONN || j->okno);
            tbTrwa = true;
            radio.standby();
            int res = j->npr ? (j->tx ? (j->przekaz ? turboTxPrzekazLog(*j) : turboTxNprLog(*j)) : turboRxNprLog(*j))
                             : (turboPhy() ? (j->tx ? turboTx(*j) : turboRx(*j)) : -1);
            const float sec = (millis() - t0) / 1000.0f;
            phyInit();                              // z powrotem NPR (rxArm w srodku)
            tbTrwa = false;
            if (j->okno) {                          // koniec okna turbo: modem wznawia TDMA od razu (2x - bez potwierdzenia)
                const uint8_t fl[4] = {SYG_TURBO_OKNO, 2, 0, 0};
                for (int r = 0; r < 2; r++) sygNatychmiast(fl, 4);
            }
            // czas poza NPR nie liczy sie do wygasania: klient nie "zglasza sie od nowa" (10 okresow bez ZGODY),
            // master nie usuwa klientow (60 s ciszy)
            {
                const uint32_t now = millis();
                if (cfg.role == 0) {
                    lastZgodaMs = now;
                    lastProsbaMs = now;
                    allocAgeFrames = 0;
                    if (bylPolaczony && cst != C_CONN) cst = C_CONN;   // ten sam master, rejestracja trwa (modem odswiezal)
                } else
                    for (int i = 1; i <= MAX_KL; i++)
                        if (kl[i].used) kl[i].lastMs = now;
            }
            if (j->tx) {
                tbTxRes = res == 1 ? 1 : (res == -2 ? -2 : -1);
            } else {
                xferEnd(xRx, res == 1 ? j->size : (uint32_t)xRx.done, res == 1);
                if (res == 1 || res == -2) {
                    fileStore(j->name, j->peer, j->d, res == 1);
                    addLog('R', String("plik od ") + j->peer + ": " + j->name + " (" + j->size + "/" + j->size + " B, " + sec +
                                    " s)" + (res == 1 ? " - CRC zgodne" : " - BLAD") + (j->przekaz ? " (TURBO przez modem)" : " (TURBO)"));
                } else
                    addLog('I', String("turbo: odbior ") + j->name + " nieudany po " + sec + " s - wracam do NPR");
                tbRxRes = res == 1 ? 1 : -1;
            }
            delete j;
            return true;
        }

        void nprTask(void*) {
            curProf = cfg.prof;
            if (!phyInit()) {
                addLog('I', "radio NPR nie wstalo: " + lastErr);
                taskRun = false;
                task = nullptr;
                vTaskDelete(nullptr);
                return;
            }
            radioOk = true;
            addLog('I', String("NPR ") + (cfg.role == 1 ? "MASTER" : "KLIENT") + " " + myCall() + ", " +
                            String(cfg.freq / 1e6, 4) + " MHz, profil " + P->name + ", " + cfg.dbm + " dBm");
            if (cfg.role == 1) {
                nifMtu = cfg.mtuT;                  // klienci T-Decki (pole SYG_TDECK_MTU w ZGODZIE)
                nifSet(cfg.ip, cfg.mask, cfg.ip);
                int64_t top = esp_timer_get_time() + 200000;
                while (taskRun) {
                    rxUntil(top - 3000);
                    if (!taskRun) break;
                    masterFrame(top);
                    if (turboPend && turboRun()) {          // plik turbo: poza TDMA, potem rytm od nowa
                        top = esp_timer_get_time() + 30000;
                        continue;
                    }
                    // ekran: koniec ramki po slocie wspolnym (przy klientach zarezerwowany w planSlots co druga ramka)
                    if (scrDue()) {
                        const int64_t ws = top + (int64_t)discOffset10 * 10 + P->slotUs + SLOT_MARGIN + 1500;
                        const int64_t we = top + (int64_t)P->frameUs - 3000;
                        if (we - std::max<int64_t>(ws, esp_timer_get_time()) > scrNeedUs()) {
                            rxUntil(ws);
                            scrTick(we);
                        }
                    }
                    top += P->frameUs;
                    if (esp_timer_get_time() > top) top = esp_timer_get_time() + 5000;   // spoznienie - nowa faza
                }
            } else {
                int64_t lastTopSeen = 0, quietFromUs = esp_timer_get_time();
                while (taskRun) {
                    rxUntil(esp_timer_get_time() + 5000);
                    if (!taskRun) break;
                    if (lastMasterUs && lastMasterUs != lastTopSeen) {
                        lastTopSeen = lastMasterUs;
                        clientMaybeTx();
                    }
                    if (turboPend && turboRun()) {          // plik turbo: poza TDMA; rytm mastera od nowa bez "brak mastera"
                        lastMasterUs = 0;
                        lastTopSeen = 0;
                        continue;
                    }
                    clientSlot();
                    // ekran: okno ciszy do nastepnej paczki mastera (nasze nadanie w tej ramce juz bylo - clientMaybeTx
                    // wraca po nim); bez mastera rytmu nie ma - rysujemy co ~0,5 s
                    if (lastMasterUs) {
                        const int64_t nw = esp_timer_get_time();
                        int64_t nt = lastMasterUs + P->frameUs;
                        while (nt < nw) nt += P->frameUs;
                        scrTick(nt - 3000);
                    } else scrTick(0);
                    // szukanie profilu (uzytkownik: "12 i 13 na probe", potem maksymalny w normie): 10 s bez mastera ->
                    // nastepny profil NPR-70 w zasiegu SX1262: 12 -> 13 -> 14 -> 12
                    const int64_t nowUs = esp_timer_get_time();
                    if (cst != C_SEARCH) quietFromUs = nowUs;
                    else if (cfg.autoP && nowUs - quietFromUs > 10000000LL && curProf >= 12 && curProf <= 14) {
                        const uint8_t was = curProf;
                        curProf = curProf == 14 ? 12 : curProf + 1;
                        radio.standby();
                        if (!phyInit()) {
                            addLog('I', "zmiana profilu nieudana: " + lastErr);
                            curProf = was;
                            phyInit();
                        } else
                            addLog('I', String("10 s bez mastera na profilu ") + was + " - slucham na " + P->name);
                        quietFromUs = esp_timer_get_time();
                    }
                }
                // pozegnanie (proba - bez czekania na slot). NIE przy adresie stalym: master NPRv2 po ROZLACZENIU zeruje
                // s_aktywna adresu i nie przyjmie go z powrotem az do restartu swojego NPR (adres 0x7E u niego zablokowany)
                if (cst == C_CONN && !cfg.staticAddr) {
                    txAir.clear();
                    sendRozlacz(SYG_ROZL_P, myAddr, myCall());
                }
            }
            radio.standby();
            // PULAPKA (24.11, oba T-Decki zawisly): standbyXOSC=true zostawione dla LoRa_Utils::setup() = reset z XOSC
            // przed konfiguracja TCXO -> begin() -707 -> while(true) w lora_utils.cpp
            radio.standbyXOSC = false;
            radio.standby();
            spiHz(2000000UL);
            detachInterrupt(digitalPinToInterrupt(RADIO_DIO1_PIN));
            radioOk = false;
            task = nullptr;
            vTaskDelete(nullptr);
        }

        // ------------------------------------------------------------------ aplikacja: czat UDP 7373, pliki TCP 7374

        const uint16_t PORT_CHAT = 7373, PORT_FILE = 7374;
        int  udpSock = -1, tcpSrv = -1;
        TaskHandle_t fileTask = nullptr;

        void chatOpen() {
            if (udpSock >= 0) return;
            udpSock = lwip_socket(AF_INET, SOCK_DGRAM, 0);
            if (udpSock < 0) return;
            sockaddr_in a = {};
            a.sin_family = AF_INET;
            a.sin_port = PP_HTONS(PORT_CHAT);
            a.sin_addr.s_addr = 0;
            lwip_bind(udpSock, (sockaddr*)&a, sizeof(a));
            int fl = lwip_fcntl(udpSock, F_GETFL, 0);
            lwip_fcntl(udpSock, F_SETFL, fl | O_NONBLOCK);
        }
        // 26.11: czat z potwierdzeniem. Datagram "ZNAK#nr\ttekst" (nr 1..65535); odbiorca odsyla "\x06nr" na adres i port
        // nadawcy i nie pokazuje powtorek (ten sam adres + nr przez 2 min). Nadawca ponawia co 3 s, najwyzej 4 nadania
        // (w czasie turbo nie liczy prob). Stary format "ZNAK\ttekst" (bez numeru, np. z PC) dalej przyjmowany.
        struct CzWys {
            uint32_t ip;                            // odbiorca (sin_addr.s_addr)
            uint16_t nr;
            uint8_t  proby;
            uint32_t pierwszyMs, ostMs;
            String   dane;                          // caly datagram
        };
        std::vector<CzWys> czWys;
        struct CzOdb {
            uint32_t ip;
            uint16_t nr;
            uint32_t ms;
        };
        CzOdb    czOdb[32];
        uint8_t  czOdbPos = 0;
        // 27.11: stacje, od ktorych cos przyszlo (podpowiedzi pola "Do" w panelu - klient zna tylko mastera)
        struct Znana {
            uint8_t  ip[4];
            char     call[16];
            uint32_t ms;
        };
        Znana      znane[8];
        std::mutex znLock;
        void znanaDodaj(const uint8_t* ip, const String& call) {
            if (!memcmp(ip, myIp, 4)) return;
            std::lock_guard<std::mutex> g(znLock);
            int wolny = -1, najst = 0;
            for (int i = 0; i < 8; i++) {
                if (znane[i].ms && !memcmp(znane[i].ip, ip, 4)) {
                    if (call.length()) {
                        strncpy(znane[i].call, call.c_str(), 15);
                        znane[i].call[15] = 0;
                    }
                    znane[i].ms = millis() ? millis() : 1;
                    return;
                }
                if (!znane[i].ms && wolny < 0) wolny = i;
                if (znane[i].ms < znane[najst].ms) najst = i;
            }
            const int k = wolny >= 0 ? wolny : najst;
            memcpy(znane[k].ip, ip, 4);
            strncpy(znane[k].call, call.length() ? call.c_str() : "?", 15);
            znane[k].call[15] = 0;
            znane[k].ms = millis() ? millis() : 1;
        }
        uint16_t czNr = 0;
        const uint32_t CZ_PONOW_MS = 3000;
        const uint8_t  CZ_NADAN = 4;

        bool udpBound = false;
        void chatBind() {                       // 27.11: raz, gdy interfejs NPR juz jest
            if (udpBound || udpSock < 0 || !nifUp) return;
            udpBound = true;
            if (!npBind(udpSock)) addLog('I', "czat: przypiecie do NPR nieudane - przy WiFi ruch do modemu moze isc przez WiFi");
        }
        void chatClose() {
            if (udpSock >= 0) lwip_close(udpSock);
            udpSock = -1;
            udpBound = false;
            czWys.clear();
        }
        bool czNadaj(uint32_t ip, const String& m, uint16_t portN = 0) {
            if (udpSock < 0) return false;
            sockaddr_in a = {};
            a.sin_family = AF_INET;
            a.sin_port = portN ? portN : PP_HTONS(PORT_CHAT);
            a.sin_addr.s_addr = ip;
            return lwip_sendto(udpSock, m.c_str(), m.length(), 0, (sockaddr*)&a, sizeof(a)) == (int)m.length();
        }
        void chatPoll() {
            if (udpSock < 0) return;
            chatBind();
            static char b[1500];
            for (int i = 0; i < 8; i++) {
                sockaddr_in from = {};
                socklen_t fl = sizeof(from);
                const int n = lwip_recvfrom(udpSock, b, sizeof(b) - 1, 0, (sockaddr*)&from, &fl);
                if (n <= 0) break;
                b[n] = 0;
                uint8_t ip[4];
                memcpy(ip, &from.sin_addr.s_addr, 4);
                if (b[0] == 0x06) {                 // potwierdzenie "\x06nr"
                    const uint16_t nr = (uint16_t)atoi(b + 1);
                    for (size_t k = 0; k < czWys.size(); k++)
                        if (czWys[k].ip == from.sin_addr.s_addr && czWys[k].nr == nr) {
                            addLog('I', String("doreczono do ") + ipStr(ip) + " (" +
                                            String((millis() - czWys[k].pierwszyMs) / 1000.0f, 1) + " s" +
                                            (czWys[k].proby > 1 ? String(", nadan ") + czWys[k].proby : String("")) + ")");
                            czWys.erase(czWys.begin() + k);
                            break;
                        }
                    continue;
                }
                String s(b), txt = s;
                const int t = s.indexOf('\t');
                if (t > 0) {
                    String zn = s.substring(0, t);
                    const int h = zn.indexOf('#');
                    if (h > 0) {                    // z numerem: potwierdz zawsze, powtorke tylko potwierdz
                        const uint16_t nr = (uint16_t)zn.substring(h + 1).toInt();
                        zn = zn.substring(0, h);
                        czNadaj(from.sin_addr.s_addr, String((char)0x06) + String(nr), from.sin_port);
                        const uint32_t now = millis();
                        bool byla = false;
                        for (int q = 0; q < 32; q++)
                            if (czOdb[q].ms && czOdb[q].ip == from.sin_addr.s_addr && czOdb[q].nr == nr &&
                                now - czOdb[q].ms < 120000) {
                                byla = true;
                                break;
                            }
                        if (byla) continue;
                        czOdb[czOdbPos] = {from.sin_addr.s_addr, nr, now ? now : 1};
                        czOdbPos = (uint8_t)((czOdbPos + 1) % 32);
                    }
                    txt = s.substring(t + 1);
                    znanaDodaj(ip, zn);
                    addLog('R', zn + " (" + ipStr(ip) + "): " + txt);
                    setLastChat(zn + ": " + txt);
                } else {
                    addLog('R', ipStr(ip) + ": " + txt);
                    setLastChat(ipStr(ip) + ": " + txt);
                }
            }
            // ponowienia niepotwierdzonych
            const uint32_t now = millis();
            for (size_t k = 0; k < czWys.size();) {
                CzWys& w = czWys[k];
                uint8_t ip4[4];
                memcpy(ip4, &w.ip, 4);
                const bool bezPol = cfg.role == 0 && cst != C_CONN;
                if (tbTrwa || bezPol) {             // radio w turbo albo chwilowo bez mastera - czekamy bez liczenia prob
                    if (bezPol && now - w.pierwszyMs > 60000) {
                        const int tt = w.dane.indexOf('\t');
                        addLog('I', String("NIE doreczono do ") + ipStr(ip4) + " (brak polaczenia 60 s): " +
                                        w.dane.substring(tt + 1, tt + 41));
                        czWys.erase(czWys.begin() + k);
                        continue;
                    }
                    if (w.proby) w.ostMs = now;
                    k++;
                    continue;
                }
                if (w.proby && now - w.ostMs < CZ_PONOW_MS) {
                    k++;
                    continue;
                }
                if (w.proby >= CZ_NADAN) {
                    const int tt = w.dane.indexOf('\t');
                    addLog('I', String("NIE doreczono do ") + ipStr(ip4) + " (" + w.proby + " nadan): " +
                                    w.dane.substring(tt + 1, tt + 41));
                    czWys.erase(czWys.begin() + k);
                    continue;
                }
                w.proby++;
                w.ostMs = now;
                czNadaj(w.ip, w.dane);
                if (w.proby > 1) addLog('I', String("ponawiam wiadomosc do ") + ipStr(ip4) + " (nadanie " + w.proby + ")");
                else addLog('I', String("wysylam zalegla wiadomosc do ") + ipStr(ip4));
                k++;
            }
        }
        // Wiadomosc w datagramach miedzy MTU: lwIP T-Decka NIE sklada fragmentow IP (CONFIG_LWIP_IP4_REASSEMBLY=n),
        // wiec dluzszy tekst (MTU 180: > ~130 znakow, polskie litery = 2 bajty) dzielimy sami na granicy znaku UTF-8.
        bool chatSend(const String& to, const String& text) {
            uint8_t ip[4];
            if (!ipParse(to, ip)) return false;
            // 26.11 fw_npr_47: bez polaczenia (np. chwila po turbo) wiadomosc czeka w kolejce do 60 s zamiast przepasc
            const bool pol = !(cfg.role == 0 && cst != C_CONN);
            for (int i = 0; i < 40 && !nifUp; i++) delay(5);
            chatOpen();
            if (udpSock < 0) return false;
            chatBind();
            uint32_t ipU;
            memcpy(&ipU, ip, 4);
            if (!czNr) czNr = (uint16_t)(1 + esp_random() % 60000);   // losowy start - po restarcie inne numery
            const char* s = text.c_str();
            int len = text.length(), pos = 0;
            bool ok = true;
            do {
                if (++czNr == 0) czNr = 1;
                const String head = myCall() + "#" + String(czNr) + "\t";
                const int room = std::max<int>(40, (int)nifMtu - 28 - (int)head.length());
                int take = std::min(room, len - pos);
                if (pos + take < len)
                    while (take > 1 && ((uint8_t)s[pos + take] & 0xC0) == 0x80) take--;   // nie tnij znaku UTF-8
                String m = head + String(s + pos).substring(0, take);
                if (pol) {
                    if (!czNadaj(ipU, m)) ok = false;
                    if (cfg.czDup) czNadaj(ipU, m); // TEST: powtorka z tym samym numerem (odbiorca ma pokazac raz)
                }
                if (czWys.size() >= 16) czWys.erase(czWys.begin());
                czWys.push_back({ipU, czNr, (uint8_t)(pol ? 1 : 0), millis(), millis(), m});
                pos += take;
            } while (pos < len);
            if (!pol) addLog('I', "brak polaczenia z masterem - wiadomosc czeka (do 60 s)");
            return ok;
        }

        // serwer plikow: "nazwa\trozmiar\tcrc32\n" + dane (calosc) albo "nazwa\trozmiar\tcrc32\toffset\tdlugosc\n" + kawalek.
        // 25.11 (uzytkownik: "ma byc pelna predkosc"): plik kilkoma polaczeniami TCP naraz - okno TCP lwIP to 5744 B na
        // polaczenie (stale w bibliotece) i przy ramce TDMA 0,2-0,5 s jedno polaczenie nie zapelnia slotu radiowego.
        // Kazde polaczenie obsluguje osobne zadanie; kawalki tego samego pliku skladane po offsecie, CRC na koniec.
        // Odpowiedz "OK\n" (kawalek przyjety; ostatni = plik kompletny i CRC zgodne) albo "BLAD\n".
        struct RxAsm {
            String key, name, peer;
            uint32_t total = 0, crc = 0, got = 0, t0 = 0;
            std::vector<uint32_t> offs;             // kawalki przyjete/w drodze - powtorzony offset = nowa wysylka
            std::shared_ptr<PsVec> d;
        };
        std::mutex        rxAsmLock;
        std::deque<RxAsm> rxAsm;

        void fileStore(const String& name, const String& peer, std::shared_ptr<PsVec> d, bool ok) {
            std::lock_guard<std::mutex> g(fileLock);
            rxFiles.push_back({++fileId, name, peer, d, ok});
            size_t tot = 0;
            for (auto& f : rxFiles) tot += f.data->size();
            // 27.11 fw_npr_57: najnowszy plik zostaje zawsze (bylo: plik > 3 MB wylatywal od razu sam)
            while (rxFiles.size() > 12 || (rxFiles.size() > 1 && tot > 4UL * 1024 * 1024)) {
                tot -= rxFiles.front().data->size();
                rxFiles.pop_front();
            }
        }

        std::shared_ptr<PsVec> upD;             // fw_npr_57: plik wgrywany z panelu (jeden naraz)
        uint32_t upGot = 0;
        // 27.11 fw_npr_57: BEZ SZTUCZNEGO LIMITU PLIKU - miesci sie tyle, ile najwiekszy wolny blok PSRAM. Zanim go zabraknie,
        // wylatuja najstarsze odebrane pliki z listy panelu. (heap_caps_malloc bez sprawdzenia = zapis pod nullptr = wywrotka.)
        const size_t PS_ZAPAS = 384 * 1024;         // mapy, SSTV, ekran
        size_t psBlok() { return heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT); }
        bool psMiejsce(size_t need) {
            if (psBlok() >= need + PS_ZAPAS) return true;
            std::lock_guard<std::mutex> g(fileLock);
            while (!rxFiles.empty() && psBlok() < need + PS_ZAPAS) {
                addLog('I', String("pamiec: z listy odebranych wylatuje ") + rxFiles.front().name + " (" +
                                (uint32_t)rxFiles.front().data->size() + " B) - miejsce na nowy plik");
                rxFiles.pop_front();
            }
            return psBlok() >= need + PS_ZAPAS;
        }
        uint8_t tbBezZgody = 0;                 // test (#NPRSET tbzgoda 0): nie slyszymy zgody modemu na przekaz

        void fileConnTask(void* arg) {
            const int c = (int)(intptr_t)arg;
            sockaddr_in from = {};
            socklen_t fl = sizeof(from);
            lwip_getpeername(c, (sockaddr*)&from, &fl);
            uint8_t ip[4];
            memcpy(ip, &from.sin_addr.s_addr, 4);
            // 25.11: 30 -> 90 s - przy stratach przez modem polaczenie TCP potrafi stac kilkadziesiat s (RTO z podwajaniem);
            // zamkniecie po 30 s zrywalo caly plik ("zerwane przy 60240 B")
            timeval rto = {90, 0};
            lwip_setsockopt(c, SOL_SOCKET, SO_RCVTIMEO, &rto, sizeof(rto));
            String hdr;
            char ch;
            while (hdr.length() < 220 && lwip_recv(c, &ch, 1, 0) == 1 && ch != '\n') hdr += ch;
            String f[5];
            int nf = 0, p0 = 0;
            while (nf < 5) {
                const int t = hdr.indexOf('\t', p0);
                f[nf++] = t < 0 ? hdr.substring(p0) : hdr.substring(p0, t);
                if (t < 0) break;
                p0 = t + 1;
            }
            bool ok = false;
            if (nf >= 3) {
                const String name = f[0], peer = ipStr(ip);
                const uint32_t size = (uint32_t)f[1].toInt();
                const uint32_t crc = (uint32_t)strtoul(f[2].c_str(), nullptr, 16);
                const uint32_t off = nf >= 5 ? (uint32_t)f[3].toInt() : 0;
                const uint32_t len = nf >= 5 ? (uint32_t)f[4].toInt() : size;
                if (size > 0 && len > 0 && off + len <= size && psMiejsce(size)) {
                    const String key = peer + "|" + name + "|" + String(size) + "|" + String(crc, HEX);
                    std::shared_ptr<PsVec> d;
                    {
                        std::lock_guard<std::mutex> g(rxAsmLock);
                        for (auto it = rxAsm.begin(); it != rxAsm.end(); ++it)
                            if (it->key == key) {
                                bool stale = millis() - it->t0 > 300000UL;
                                for (uint32_t o : it->offs)
                                    if (o == off) stale = true;
                                if (stale) {
                                    rxAsm.erase(it);
                                    break;
                                }
                                it->offs.push_back(off);
                                d = it->d;
                                break;
                            }
                        if (!d) {
                            RxAsm r;
                            r.offs.push_back(off);
                            r.key = key;
                            r.name = name;
                            r.peer = peer;
                            r.total = size;
                            r.crc = crc;
                            r.t0 = millis();
                            r.d = std::make_shared<PsVec>(size);
                            d = r.d;
                            rxAsm.push_back(r);
                            while (rxAsm.size() > 6) rxAsm.pop_front();
                            xferStart(xRx, name, peer, size);
                        }
                    }
                    uint32_t got = 0;
                    while (got < len) {
                        const int r = lwip_recv(c, d->data() + off + got, std::min<uint32_t>(len - got, 1024), 0);
                        if (r <= 0) break;
                        got += r;
                        std::lock_guard<std::mutex> g(rxAsmLock);
                        for (auto& a : rxAsm)
                            if (a.key == key) {
                                a.got += r;
                                xRx.done = a.got;
                            }
                    }
                    bool done = false, crcOk = false;
                    uint32_t t0 = 0;
                    if (got != len) {
                        uint32_t sum = 0;
                        bool was = false;
                        {
                            std::lock_guard<std::mutex> g(rxAsmLock);
                            for (auto it = rxAsm.begin(); it != rxAsm.end(); ++it)
                                if (it->key == key) {
                                    sum = it->got;
                                    t0 = it->t0;
                                    was = true;
                                    rxAsm.erase(it);
                                    break;
                                }
                        }
                        if (was) {
                            xferEnd(xRx, sum, false);
                            addLog('R', String("plik od ") + peer + ": " + name + " (" + sum + "/" + size + " B, " +
                                            ((millis() - t0) / 1000.0f) + " s) - BLAD (zerwane polaczenie)");
                        }
                    }
                    if (got == len) {
                        std::lock_guard<std::mutex> g(rxAsmLock);
                        for (auto it = rxAsm.begin(); it != rxAsm.end(); ++it)
                            if (it->key == key && it->got >= it->total) {
                                done = true;
                                t0 = it->t0;
                                rxAsm.erase(it);
                                break;
                            }
                    }
                    if (done) {
                        crcOk = crc32(d->data(), size) == crc;
                        xferEnd(xRx, size, crcOk);
                        fileStore(name, peer, d, crcOk);
                        addLog('R', String("plik od ") + peer + ": " + name + " (" + size + "/" + size + " B, " +
                                        ((millis() - t0) / 1000.0f) + " s)" + (crcOk ? " - CRC zgodne" : " - BLAD"));
                    }
                    ok = got == len && (!done || crcOk);
                }
            }
            lwip_send(c, ok ? "OK\n" : "BLAD\n", ok ? 3 : 5, 0);
            lwip_close(c);
            vTaskDelete(nullptr);
        }

        void fileServerTask(void*) {
            // 25.11: po szybkim restarcie NPR (testy B2/B3) master czasem nie przyjmowal plikow ("brak polaczenia TCP" po
            // 0,4 s) - bind/listen mogl sie nie udac (port w TIME_WAIT po kawalkach plikow, brak gniazd). Ponawiamy co 1 s
            // i zapisujemy przyczyne w dzienniku.
            int s = -1;
            for (int proba = 0; active && proba < 30; proba++) {
                s = lwip_socket(AF_INET, SOCK_STREAM, 0);
                sockaddr_in a = {};
                a.sin_family = AF_INET;
                a.sin_port = PP_HTONS(PORT_FILE);
                a.sin_addr.s_addr = 0;
                int one = 1;
                if (s >= 0) lwip_setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
                const char* co = s < 0 ? "socket" : lwip_bind(s, (sockaddr*)&a, sizeof(a)) < 0 ? "bind" : lwip_listen(s, 8) < 0 ? "listen" : nullptr;
                if (!co) {
                    if (proba) addLog('I', String("serwer plikow wstal po ") + proba + " probach");
                    break;
                }
                if (proba == 0 || proba == 29) addLog('I', String("serwer plikow: ") + co + " nieudane (errno " + errno + ") - ponawiam");
                if (s >= 0) lwip_close(s);
                s = -1;
                delay(1000);
            }
            if (s < 0) {
                fileTask = nullptr;
                vTaskDelete(nullptr);
                return;
            }
            tcpSrv = s;
            while (active) {
                fd_set rd;
                FD_ZERO(&rd);
                FD_SET(s, &rd);
                timeval tv = {1, 0};
                if (lwip_select(s + 1, &rd, nullptr, nullptr, &tv) <= 0) continue;
                sockaddr_in from = {};
                socklen_t fl = sizeof(from);
                int c = lwip_accept(s, (sockaddr*)&from, &fl);
                if (c < 0) continue;
                if (xTaskCreatePinnedToCore(fileConnTask, "nprfr", 4096, (void*)(intptr_t)c, 3, nullptr, 0) != pdPASS)
                    lwip_close(c);
            }
            lwip_close(s);
            tcpSrv = -1;
            fileTask = nullptr;
            vTaskDelete(nullptr);
        }

        struct SendJob { String to, name; std::shared_ptr<PsVec> d; };

        // jeden kawalek pliku jednym polaczeniem TCP (part = false: stary naglowek, caly plik)
        bool sendPart(const String& to, const String& name, const PsVec& d, uint32_t crc, uint32_t off, uint32_t len, bool part,
                      std::atomic<uint32_t>* sent, String& why) {
            uint8_t ip[4];
            if (!ipParse(to, ip)) {
                why = "zly adres";
                return false;
            }
            int c = lwip_socket(AF_INET, SOCK_STREAM, 0);
            sockaddr_in a = {};
            a.sin_family = AF_INET;
            a.sin_port = PP_HTONS(PORT_FILE);
            memcpy(&a.sin_addr.s_addr, ip, 4);
            timeval to2 = {60, 0};
            lwip_setsockopt(c, SOL_SOCKET, SO_RCVTIMEO, &to2, sizeof(to2));
            lwip_setsockopt(c, SOL_SOCKET, SO_SNDTIMEO, &to2, sizeof(to2));
            bool ok = false;
            if (c >= 0 && lwip_connect(c, (sockaddr*)&a, sizeof(a)) == 0) {
                char hdr[120];
                const int hl = part ? snprintf(hdr, sizeof(hdr), "%s\t%u\t%08lx\t%u\t%u\n", name.c_str(), (unsigned)d.size(),
                                               (unsigned long)crc, (unsigned)off, (unsigned)len)
                                    : snprintf(hdr, sizeof(hdr), "%s\t%u\t%08lx\n", name.c_str(), (unsigned)d.size(), (unsigned long)crc);
                bool wr = lwip_send(c, hdr, hl, 0) == hl;
                uint32_t p = 0;
                while (wr && p < len) {
                    const int w = lwip_send(c, d.data() + off + p, std::min<uint32_t>(len - p, 1024), 0);
                    if (w <= 0) wr = false;
                    else {
                        p += w;
                        if (sent) *sent += (uint32_t)w;
                    }
                }
                char r[8] = {0};
                if (wr) lwip_recv(c, r, 7, 0);
                ok = wr && !strncmp(r, "OK", 2);
                if (!ok) why = wr ? String(r) : String("zerwane przy ") + (off + p) + " B";
            } else why = String("brak polaczenia TCP (errno ") + errno + (c < 0 ? ", brak gniazda)" : ")");
            if (c >= 0) lwip_close(c);
            return ok;
        }

        struct PartJob {
            SendJob* j;
            uint32_t crc, off, len;
            std::atomic<uint32_t>* sent;
            std::atomic<int>* left;
            std::atomic<bool>* okAll;
            String* why;
        };
        void partTask(void* arg) {
            PartJob* p = (PartJob*)arg;
            String why;
            if (!sendPart(p->j->to, p->j->name, *p->j->d, p->crc, p->off, p->len, true, p->sent, why) && p->okAll->exchange(false))
                *p->why = why;
            (*p->left)--;
            delete p;
            vTaskDelete(nullptr);
        }

        void fileSendTask(void* arg) {
            SendJob* j = (SendJob*)arg;
            const uint32_t t0 = millis(), size = (uint32_t)j->d->size(), crc = crc32(j->d->data(), size);
            int k = constrain((int)cfg.pStreams, 1, 8);    // 25.11: do 8 (strata = jedno polaczenie czeka, reszta jedzie)
            if (size < 4096) k = 1;
            std::atomic<uint32_t> sent(0);
            std::atomic<int> left(k);
            std::atomic<bool> okAll(true);
            String why;
            xferStart(xTx, j->name, j->to, size);
            if (k == 1) {
                okAll = sendPart(j->to, j->name, *j->d, crc, 0, size, false, &sent, why);
                left = 0;
            } else {
                const uint32_t chunk = (size + k - 1) / k;
                for (int i = 0; i < k; i++) {
                    const uint32_t off = (uint32_t)i * chunk, len = off < size ? std::min(chunk, size - off) : 0;
                    PartJob* p = new PartJob{j, crc, off, len, &sent, &left, &okAll, &why};
                    if (len == 0 || xTaskCreatePinnedToCore(partTask, "nprtxp", 4096, p, 3, nullptr, 0) != pdPASS) {
                        delete p;
                        if (len) okAll = false;
                        left--;
                    }
                }
            }
            while (left > 0) {
                xTx.done = sent;
                delay(50);
            }
            xferEnd(xTx, sent, okAll);
            addLog('T', String("plik do ") + j->to + ": " + j->name + " (" + size + " B, " + ((millis() - t0) / 1000.0f) + " s) - " +
                            (okAll ? String("doszedl, CRC zgodne") + (k > 1 ? String(" (") + k + " polaczenia)" : String("")) : "NIE: " + why));
            delete j;
            vTaskDelete(nullptr);
        }

        // ------------------------------------------------------------------ pliki UDP (25.11)
        // Uzytkownik: "ma byc pelna predkosc". TCP przy ~1-2 % zgubionych ramek (radio 300 kb/s przez filtr 467 kHz)
        // ciagle zwalnial (okno, RTO, falszywe retransmisje przy kolejce) - przez modem 2,2-4,6 kB/s z rozrzutem.
        // Tu: kawalki = jeden datagram (MTU), wysylane w tempie lacza (kolejka radiowa T-Decka ponizej ~16 ramek),
        // odbiorca odsyla tylko liste brakujacych (N), nadawca je dosyla; CRC32 calosci na koniec (K).
        // Wiadomosci (LE): S id size crc chunk nlen name | A id | D id idx dane | F id | N id cnt idx... | K id ok
        // Gdy druga strona nie odpowie na S - stary TCP (port 7374).
        const uint16_t PORT_FUDP = 7375;
        TaskHandle_t   fuTask = nullptr;
        std::mutex     fuLock;
        std::deque<SendJob*> fuJobs;

        void fileSendTask(void* arg);

        uint32_t txIpFrames() {
            std::lock_guard<std::mutex> g(qLock);
            uint32_t f = 0;
            for (auto& k : txIp) f += (uint32_t)((k.d->size() + SEG_TX_MAX - 1) / SEG_TX_MAX);
            return f;
        }

        // 25.11: cel kolejki radia dla plikow UDP - 2 paczki nadawcze (przez modem 5-7 slotow ~16 ramek; bezposrednio klient
        // 13-14 slotow ~38 ramek - przy stalych 16 paczka konczyla sie "pusto" i klient->master szedl ~7,5 kB/s)
        uint32_t fuQueueTarget() {
            const uint32_t fr = airUs(254, P->preShort) + TX_GAP_US;
            const uint32_t sl = cfg.role == 1 ? 13u : (uint32_t)std::max<int>(1, mySlots);
            const uint32_t burst = sl * (P->slotUs + SLOT_MARGIN) / fr + 1;
            return (uint32_t)constrain((int)(2 * burst), 16, 60);
        }

        void fuPut32(uint8_t* p, uint32_t v) { p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }
        uint32_t fuGet32(const uint8_t* p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }

        void fudpTask(void*) {
            int s = lwip_socket(AF_INET, SOCK_DGRAM, 0);
            if (s >= 0) {
                sockaddr_in a = {};
                a.sin_family = AF_INET;
                a.sin_port = PP_HTONS(PORT_FUDP);
                a.sin_addr.s_addr = 0;
                int one = 1;
                lwip_setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
                if (lwip_bind(s, (sockaddr*)&a, sizeof(a)) < 0) {
                    lwip_close(s);
                    s = -1;
                }
            }
            if (s < 0) {
                addLog('I', "pliki UDP: gniazdo nieudane - tylko TCP");
                fuTask = nullptr;
                vTaskDelete(nullptr);
                return;
            }
            timeval to = {0, 3000};     // 25.11: 10 -> 3 ms - szybsze dokladanie do kolejki radia
            lwip_setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &to, sizeof(to));
            bool fuBound = false;       // 27.11: przypiecie do NPR, gdy interfejs juz jest
            static uint8_t rb[1600], tb[1600];

            // nadawca
            SendJob* sj = nullptr;
            uint8_t  sIp[4] = {0, 0, 0, 0};
            uint32_t sId = 0, sCrc = 0, sT0 = 0, sTl = 0, sSent = 0, sRetx = 0, sLastProg = 0;
            bool     sTurboOk = true;           // po nieudanym turbo ten sam plik juz zwyklym UDP
            int      sTurboOdm = 0;             // odmowy okna turbo dla tego pliku
            uint32_t sWaitUntil = 0;            // po nieudanym turbo: odbiorca wraca do NPR (do 4 s)
            uint16_t sChunk = 0, sN = 0;
            int      sStage = 0, sTries = 0;
            std::vector<uint16_t, PsAlloc<uint16_t>> sTodo;   // PSRAM (do ~23 tys. kawalkow)
            size_t   sPos = 0;
            // odbiorca
            bool     rOn = false;
            uint8_t  rIp[4] = {0, 0, 0, 0};
            uint32_t rId = 0, rSize = 0, rCrc = 0, rT0 = 0, rTl = 0, rNack = 0, rGot = 0;
            uint16_t rChunk = 0, rN = 0;
            String   rName;
            std::shared_ptr<PsVec> rD;
            std::vector<uint8_t, PsAlloc<uint8_t>> rHave;
            uint32_t doneId = 0;
            uint8_t  doneIp[4] = {0, 0, 0, 0};
            bool     doneOk = false;
            uint8_t  tbRxIp[4] = {0, 0, 0, 0};
            bool     tbRxPrzekaz = false;
            bool     sPrzekaz = false;          // fw_npr_55: biezacy plik idzie przez modem (przekaz turbo)
            uint32_t sP0 = 0;                   // fw_npr_56: pierwsza prosba P

            auto sendTo = [&](const uint8_t* ip, const uint8_t* b, int n) -> bool {
                sockaddr_in d = {};
                d.sin_family = AF_INET;
                d.sin_port = PP_HTONS(PORT_FUDP);
                memcpy(&d.sin_addr.s_addr, ip, 4);
                return lwip_sendto(s, b, n, 0, (sockaddr*)&d, sizeof(d)) == n;
            };
            auto sendK = [&](const uint8_t* ip, uint32_t id, bool ok) {
                tb[0] = 'K';
                fuPut32(tb + 1, id);
                tb[5] = ok ? 1 : 0;
                sendTo(ip, tb, 6);
            };
            auto sendNack = [&]() {
                const int maxN = std::max(8, ((int)nifMtu - 28 - 7) / 2);
                int c = 0;
                tb[0] = 'N';
                fuPut32(tb + 1, rId);
                for (uint16_t i = 0; i < rN && c < maxN; i++)
                    if (!rHave[i]) {
                        tb[7 + 2 * c] = i & 0xFF;
                        tb[8 + 2 * c] = i >> 8;
                        c++;
                    }
                tb[5] = c & 0xFF;
                tb[6] = c >> 8;
                sendTo(rIp, tb, 7 + 2 * c);
                rNack = millis();
            };
            auto sendFinishFail = [&](const String& why) {
                xferEnd(xTx, sSent, false);
                addLog('T', String("plik do ") + sj->to + ": " + sj->name + " (" + sj->d->size() + " B, " +
                                ((millis() - sT0) / 1000.0f) + " s) - NIE: " + why + " (UDP)");
                delete sj;
                sj = nullptr;
            };

            while (active) {
                if (!fuBound && nifUp) {
                    fuBound = true;
                    if (!npBind(s)) addLog('I', "pliki UDP: przypiecie do NPR nieudane - przy WiFi ruch do modemu moze isc przez WiFi");
                }
                // --- odbior wszystkiego, co czeka
                for (int k = 0; k < 16; k++) {
                    sockaddr_in from = {};
                    socklen_t fl = sizeof(from);
                    const int n = lwip_recvfrom(s, rb, sizeof(rb), 0, (sockaddr*)&from, &fl);
                    if (n < 5) break;
                    uint8_t ip[4];
                    memcpy(ip, &from.sin_addr.s_addr, 4);
                    const uint8_t t = rb[0];
                    const uint32_t id = fuGet32(rb + 1);
                    const uint32_t now = millis();
                    if (t == 'S' && n >= 16) {
                        znanaDodaj(ip, "");
                        const uint32_t size = fuGet32(rb + 5), crc = fuGet32(rb + 9);
                        const uint16_t ch = rb[13] | (rb[14] << 8);
                        const uint8_t nl = rb[15];
                        const uint8_t sfl = (n > 16 + nl) ? rb[16 + nl] : 0;      // bit 0: nadawca proponuje turbo
                        if (doneId == id && !memcmp(doneIp, ip, 4)) {
                            sendK(ip, id, doneOk);
                        } else if (tbRxId == id && !memcmp(tbRxIp, ip, 4)) {
                            tb[0] = 'A';                    // powtorzone S, turbo juz zlecone
                            fuPut32(tb + 1, id);
                            tb[5] = tbRxPrzekaz ? 5 : 1;
                            sendTo(ip, tb, 6);
                        } else if (rOn && rId == id && !memcmp(rIp, ip, 4)) {
                            tb[0] = 'A';
                            fuPut32(tb + 1, id);
                            tb[5] = 0;
                            sendTo(ip, tb, 6);
                        } else if (size > 0 && 16 + nl <= n && !psMiejsce(size + size / 32 + 65536)) {
                            // 27.11 fw_npr_57: plik nie zmiesci sie w PSRAM - odmowa wprost (K 2), nadawca nie ponawia
                            char nm[64];
                            const uint8_t nn = nl < 63 ? nl : 63;
                            memcpy(nm, rb + 16, nn);
                            nm[nn] = 0;
                            addLog('I', String("odrzucam plik ") + nm + " (" + size + " B) od " + ipStr(ip) + ": za malo pamieci (najwiekszy blok " +
                                            (uint32_t)(psBlok() / 1024) + " kB)");
                            tb[0] = 'K';
                            fuPut32(tb + 1, id);
                            tb[5] = 2;
                            sendTo(ip, tb, 6);
                            doneId = id;
                            memcpy(doneIp, ip, 4);
                            doneOk = false;
                        } else if ((sfl & 5) == 5 && turboMozliwe() && !turboPend && cfg.role == 0 && cst == C_CONN && masterOkno &&
                                   !masterTdeck && size > 0 && size <= 65535UL * TB_DATA_NPR && 16 + nl <= n) {
                            // 27.11 fw_npr_55: przekaz przez modem - odbior turbo na fizyce NPR, prowadzi modem
                            TurboJob* jb = new TurboJob();
                            jb->tx = false;
                            jb->npr = true;
                            jb->przekaz = true;
                            jb->id = id;
                            jb->size = size;
                            jb->crc = crc;
                            char nm[64];
                            const uint8_t nn = nl < 63 ? nl : 63;
                            memcpy(nm, rb + 16, nn);
                            nm[nn] = 0;
                            jb->name = nm;
                            jb->peer = ipStr(ip);
                            jb->d = std::make_shared<PsVec>(size);
                            memcpy(tbRxIp, ip, 4);
                            tbRxId = id;
                            tbRxRes = 0;
                            tbRxPrzekaz = true;
                            xferStart(xRx, jb->name, jb->peer, size);
                            addLog('I', String("odbieram plik ") + jb->name + " (" + size + " B) od " + jb->peer + " (TURBO przez modem)");
                            tb[0] = 'A';
                            fuPut32(tb + 1, id);
                            tb[5] = 5;
                            sendTo(ip, tb, 6);
                            sendTo(ip, tb, 6);
                            std::lock_guard<std::mutex> g(turboLock);
                            turboPend = jb;
                            turboPendMs = millis();
                        } else if ((sfl & 1) && turboMozliwe() && !turboPend && size > 0 && size <= 65535UL * TB_DATA && 16 + nl <= n) {
                            tbRxPrzekaz = false;
                            // TURBO: zadanie radia wyjdzie z NPR po nadaniu tego A
                            TurboJob* jb = new TurboJob();
                            jb->tx = false;
                            jb->id = id;
                            jb->size = size;
                            jb->crc = crc;
                            char nm[64];
                            const uint8_t nn = nl < 63 ? nl : 63;
                            memcpy(nm, rb + 16, nn);
                            nm[nn] = 0;
                            jb->name = nm;
                            jb->peer = ipStr(ip);
                            jb->d = std::make_shared<PsVec>(size);
                            memcpy(tbRxIp, ip, 4);
                            tbRxId = id;
                            tbRxRes = 0;
                            xferStart(xRx, jb->name, jb->peer, size);
                            addLog('I', String("odbieram plik ") + jb->name + " (" + size + " B) od " + jb->peer + " (TURBO)");
                            tb[0] = 'A';
                            fuPut32(tb + 1, id);
                            tb[5] = 1;
                            // 2x: po A wychodzimy z NPR, wiec ponowionego S juz nie uslyszymy - zgubione A kosztowalo ~5 s
                            sendTo(ip, tb, 6);
                            sendTo(ip, tb, 6);
                            std::lock_guard<std::mutex> g(turboLock);
                            turboPend = jb;
                            turboPendMs = millis();
                        } else if (size > 0 && ch >= 32 && ch <= 1500 && (size + ch - 1) / ch <= 65535 && 16 + nl <= n) {
                            if (rOn) addLog('R', String("plik od ") + ipStr(rIp) + ": " + rName + " (" + rGot * rChunk + "/" + rSize +
                                                     " B) - BLAD (przerwany nowym, UDP)");
                            rOn = true;
                            memcpy(rIp, ip, 4);
                            rId = id;
                            rSize = size;
                            rCrc = crc;
                            rChunk = ch;
                            rN = (uint16_t)((size + ch - 1) / ch);
                            char nm[64];
                            const uint8_t nn = nl < 63 ? nl : 63;
                            memcpy(nm, rb + 16, nn);
                            nm[nn] = 0;
                            rName = nm;
                            rD = std::make_shared<PsVec>(size);
                            rHave.assign(rN, 0);
                            rGot = 0;
                            rT0 = rTl = now;
                            rNack = 0;
                            xferStart(xRx, rName, ipStr(ip), size);
                            addLog('I', String("odbieram plik ") + rName + " (" + size + " B) od " + ipStr(ip) + " (UDP)");
                            tb[0] = 'A';
                            fuPut32(tb + 1, id);
                            tb[5] = 0;
                            sendTo(ip, tb, 6);
                        }
                    } else if (t == 'D' && n > 7 && rOn && id == rId && !memcmp(ip, rIp, 4)) {
                        const uint16_t idx = rb[5] | (rb[6] << 8);
                        const uint32_t off = (uint32_t)idx * rChunk;
                        const int len = n - 7;
                        rTl = now;
                        if (idx < rN && !rHave[idx] && off + len <= rSize) {
                            memcpy(rD->data() + off, rb + 7, len);
                            rHave[idx] = 1;
                            rGot++;
                            xRx.done = std::min<uint32_t>(rSize, rGot * rChunk);
                            if (rGot == rN) {
                                const bool ok = crc32(rD->data(), rSize) == rCrc;
                                sendK(ip, id, ok);
                                sendK(ip, id, ok);
                                xferEnd(xRx, rSize, ok);
                                fileStore(rName, ipStr(ip), rD, ok);
                                addLog('R', String("plik od ") + ipStr(ip) + ": " + rName + " (" + rSize + "/" + rSize + " B, " +
                                                ((now - rT0) / 1000.0f) + " s)" + (ok ? " - CRC zgodne" : " - BLAD") + " (UDP)");
                                doneId = id;
                                memcpy(doneIp, ip, 4);
                                doneOk = ok;
                                rOn = false;
                                rD.reset();
                                rHave.clear();
                            }
                        }
                    } else if (t == 'F') {
                        if (doneId == id && !memcmp(doneIp, ip, 4)) sendK(ip, id, doneOk);
                        else if (rOn && id == rId && !memcmp(ip, rIp, 4)) {
                            rTl = now;
                            sendNack();
                        }
                    } else if ((t == 'A' || t == 'K') && sj && sStage == 11 && id == sId && !memcmp(ip, mIp, 4) && !tbBezZgody) {
                        // 27.11 fw_npr_55: odpowiedz modemu na prosbe o przekaz
                        sLastProg = now;
                        if (t == 'A' && n >= 8 && (rb[5] & 5) == 5) {
                            const uint16_t okn = (uint16_t)(rb[6] | (rb[7] << 8));
                            addLog('I', String("turbo: modem przekaze plik do ") + sj->to + " (okno " + okn + " ramek)");
                            sTl = now;
                            TurboJob* jb = new TurboJob();
                            jb->tx = true;
                            jb->npr = true;
                            jb->przekaz = true;
                            jb->nprOkno = okn;
                            jb->okno = 1;                       // po pliku koniec ciszy (2x sygnalizacja)
                            jb->id = sId;
                            jb->size = (uint32_t)sj->d->size();
                            jb->crc = sCrc;
                            jb->name = sj->name;
                            jb->peer = sj->to;
                            jb->d = sj->d;
                            tbTxRes = 0;
                            sStage = 10;
                            sPrzekaz = true;
                            std::lock_guard<std::mutex> g(turboLock);
                            if (turboPend) delete turboPend;
                            turboPend = jb;
                            turboPendMs = millis();
                        } else {
                            addLog('I', String("turbo: modem odmowil przekazu do ") + sj->to + " - wysylam przez NPR (UDP)");
                            tbCzekamOkno = false;
                            sTurboOk = false;
                            sId = esp_random();
                            sStage = 0;
                            sTries = 0;
                            sTl = 0;
                            sWaitUntil = now + 7500;            // odbiorca czeka na cisze do 7 s, potem wraca do NPR
                        }
                    } else if ((t == 'A' || t == 'N' || t == 'K') && sj && id == sId && !memcmp(ip, sIp, 4)) {
                        sLastProg = now;
                        if (t == 'A' && sStage == 0 && n >= 6 && (rb[5] & 5) == 5 && sTurboOk) {
                            // 27.11 fw_npr_55: odbiorca zgodzil sie na przekaz przez modem - prosba P do modemu
                            addLog('I', String("turbo: ") + sj->to + " zgodzil sie na przekaz przez modem - prosze modem");
                            sStage = 11;
                            sTries = 0;
                            sTl = 0;
                            sP0 = now;
                            tbCzekamOkno = true;                // fw_npr_56: modem zaraz zamilknie - to nie utrata mastera
                            tbCzekamMs = millis();
                        } else if (t == 'A' && sStage == 0 && n >= 8 && (rb[5] & 3) == 3 && sTurboOk) {
                            // 27.11 fw_npr_54: modem NPRv2 przyjmie plik turbo na fizyce NPR (ramki prosto na komputer)
                            const uint16_t okn = (uint16_t)(rb[6] | (rb[7] << 8));
                            addLog('I', String("turbo: modem ") + sj->to + " przyjmie plik turbo (fizyka NPR, okno " + okn + " ramek)");
                            TurboJob* jb = new TurboJob();
                            jb->tx = true;
                            jb->npr = true;
                            jb->nprOkno = okn;
                            jb->okno = 1;                       // po pliku koniec ciszy od razu (2x sygnalizacja)
                            jb->id = sId;
                            jb->size = (uint32_t)sj->d->size();
                            jb->crc = sCrc;
                            jb->name = sj->name;
                            jb->peer = sj->to;
                            jb->d = sj->d;
                            tbTxRes = 0;
                            sStage = 10;
                            std::lock_guard<std::mutex> g(turboLock);
                            if (turboPend) delete turboPend;
                            turboPend = jb;
                            turboPendMs = millis();
                        } else if (t == 'A' && sStage == 0 && n >= 6 && (rb[5] & 1) && sTurboOk) {
                            addLog('I', String("turbo: odbiorca ") + sj->to + " zgodzil sie (A)");
                            TurboJob* jb = new TurboJob();
                            jb->tx = true;
                            jb->id = sId;
                            jb->size = (uint32_t)sj->d->size();
                            jb->crc = sCrc;
                            jb->name = sj->name;
                            jb->peer = sj->to;
                            jb->d = sj->d;
                            tbTxRes = 0;
                            sStage = 10;
                            std::lock_guard<std::mutex> g(turboLock);
                            if (turboPend) delete turboPend;
                            turboPend = jb;
                            turboPendMs = millis();
                        } else if (t == 'A' && sStage == 0) {
                            addLog('I', String("pliki UDP: ") + sj->to + " przyjal plik - wysylam dane");
                            sStage = 1;
                            sTodo.resize(sN);
                            for (uint16_t i = 0; i < sN; i++) sTodo[i] = i;
                            sPos = 0;
                        } else if (t == 'N' && n >= 7 && sStage >= 1) {
                            const int c = std::min<int>(rb[5] | (rb[6] << 8), (n - 7) / 2);
                            if (c > 0) {
                                sTodo.clear();
                                for (int i = 0; i < c; i++) sTodo.push_back(rb[7 + 2 * i] | (rb[8 + 2 * i] << 8));
                                sPos = 0;
                                sRetx += c;
                                sStage = 1;
                            }
                        } else if (t == 'K' && n >= 6) {
                            const bool ok = rb[5] == 1;
                            xferEnd(xTx, (uint32_t)sj->d->size(), ok);
                            addLog('T', String("plik do ") + sj->to + ": " + sj->name + " (" + sj->d->size() + " B, " +
                                            ((now - sT0) / 1000.0f) + " s) - " +
                                            (ok ? String("doszedl, CRC zgodne (UDP, powtorzone ") + sRetx + " z " + sN + ")"
                                                : rb[5] == 2 ? String("NIE: odbiorca odrzucil (za duzy albo brak pamieci - patrz jego dziennik)")
                                                             : String("NIE: CRC niezgodne (UDP)")));
                            delete sj;
                            sj = nullptr;
                        }
                    }
                }
                const uint32_t now = millis();
                if (tbRxRes != 0) {
                    if (tbRxRes == 1) {
                        doneId = tbRxId;
                        memcpy(doneIp, tbRxIp, 4);
                        doneOk = true;
                    }
                    tbRxRes = 0;
                    tbRxId = 0;
                }
                // --- odbiorca: cisza -> lista brakow; dluga cisza -> porzucenie
                if (rOn && now - rTl > 2500 && now - rNack > 2500) sendNack();
                if (rOn && now - rTl > 90000) {
                    addLog('R', String("plik od ") + ipStr(rIp) + ": " + rName + " (" + rGot * rChunk + "/" + rSize + " B) - BLAD (UDP, cisza 90 s)");
                    xferEnd(xRx, rGot * rChunk, false);
                    rOn = false;
                    rD.reset();
                    rHave.clear();
                }
                // --- nadawca
                if (!sj) {
                    std::lock_guard<std::mutex> g(fuLock);
                    if (!fuJobs.empty()) {
                        sj = fuJobs.front();
                        fuJobs.pop_front();
                    }
                    if (sj) {
                        if (!ipParse(sj->to, sIp)) {
                            sendFinishFail("zly adres");
                            continue;
                        }
                        const uint32_t size = (uint32_t)sj->d->size();
                        sCrc = crc32(sj->d->data(), size);
                        sChunk = (uint16_t)std::max<int>(64, (int)nifMtu - 20 - 8 - 7);
                        sN = (uint16_t)((size + sChunk - 1) / sChunk);
                        sId = esp_random();
                        sStage = 0;
                        sTries = 0;
                        sSent = sRetx = 0;
                        sT0 = sLastProg = now;
                        sTl = 0;
                        sTurboOk = true;
                        sTurboOdm = 0;
                        sPrzekaz = false;
                        sWaitUntil = now;
                        xferStart(xTx, sj->name, sj->to, size);
                    }
                }
                if (sj && sStage == 10 && tbTxRes != 0) {
                    const int res = tbTxRes;
                    tbTxRes = 0;
                    if (res == 1 || res == -2) {
                        xferEnd(xTx, (uint32_t)sj->d->size(), res == 1);
                        addLog('T', String("plik do ") + sj->to + ": " + sj->name + " (" + sj->d->size() + " B, " +
                                        ((now - sT0) / 1000.0f) + " s) - " +
                                        (res == 1 ? String("doszedl, CRC zgodne (TURBO") : String("NIE: CRC niezgodne (TURBO")) +
                                        (sPrzekaz ? " przez modem)" : ")"));
                        delete sj;
                        sj = nullptr;
                        continue;
                    }
                    // modem odmowil okna: odbiorca czeka w turbo do 4 s - ponowienie calego uzgodnienia po 5 s
                    if (res == -3 && ++sTurboOdm <= 3) {
                        sId = esp_random();
                        sStage = 0;
                        sTries = 0;
                        sTl = 0;
                        sWaitUntil = now + 5000;
                        continue;
                    }
                    // turbo nie wyszlo - ten sam plik zwyklym UDP (nowy numer; odbiorca wraca do NPR po <= 4 s ciszy)
                    addLog('I', String("turbo do ") + sj->to + " nieudane - wysylam przez NPR (UDP)");
                    sTurboOk = false;
                    sId = esp_random();
                    sStage = 0;
                    sTries = 0;
                    sTl = 0;
                    sWaitUntil = now + 4500;
                }
                if (sj && sStage == 11 && sTries > 0 && now - sP0 > 300 && lastMasterUs &&
                    esp_timer_get_time() - lastMasterUs > 350000) {
                    // fw_npr_56: modem zamilkl po naszej prosbie - zgoda byla, tylko jej nie uslyszelismy
                    addLog('I', String("turbo: modem ucichl po prosbie o przekaz - zaczynam przekaz do ") + sj->to);
                    TurboJob* jb = new TurboJob();
                    jb->tx = true;
                    jb->npr = true;
                    jb->przekaz = true;
                    jb->nprOkno = 48;
                    jb->okno = 1;
                    jb->id = sId;
                    jb->size = (uint32_t)sj->d->size();
                    jb->crc = sCrc;
                    jb->name = sj->name;
                    jb->peer = sj->to;
                    jb->d = sj->d;
                    tbTxRes = 0;
                    sStage = 10;
                    sPrzekaz = true;
                    std::lock_guard<std::mutex> g(turboLock);
                    if (turboPend) delete turboPend;
                    turboPend = jb;
                    turboPendMs = millis();
                }
                if (sj && sStage == 11 && now - sTl > 1000) {
                    if (sTries >= 3) {
                        addLog('I', String("turbo: modem nie odpowiada na prosbe o przekaz - wysylam do ") + sj->to + " przez NPR (UDP)");
                        tbCzekamOkno = false;
                        sTurboOk = false;
                        sId = esp_random();
                        sStage = 0;
                        sTries = 0;
                        sTl = 0;
                        sWaitUntil = now + 7500;
                    } else {
                        uint8_t ipB[4];
                        memcpy(ipB, sIp, 4);
                        const uint8_t nl = (uint8_t)std::min<int>(sj->name.length(), 60);
                        tb[0] = 'P';
                        fuPut32(tb + 1, sId);
                        fuPut32(tb + 5, (uint32_t)sj->d->size());
                        fuPut32(tb + 9, sCrc);
                        memcpy(tb + 13, ipB, 4);
                        tb[17] = nl;
                        memcpy(tb + 18, sj->name.c_str(), nl);
                        sendTo(mIp, tb, 18 + nl);
                        sTl = now;
                        sTries++;
                    }
                }
                if (sj && sStage == 0 && (int32_t)(now - sWaitUntil) >= 0 && now - sTl > 1500) {
                    if (sTries >= 8) {   // 25.11: 4 -> 8 prob (12 s) - raz zginely wszystkie 4 przez modem
                        // druga strona bez trybu UDP (stary T-Deck, PC) - wysylka TCP jak dawniej
                        addLog('I', String("pliki UDP: ") + sj->to + " nie odpowiada - wysylam TCP");
                        SendJob* j = sj;
                        sj = nullptr;
                        if (xTaskCreatePinnedToCore(fileSendTask, "nprtx", 6144, j, 3, nullptr, 0) != pdPASS) delete j;
                        continue;
                    }
                    const uint8_t nl = (uint8_t)std::min<int>(sj->name.length(), 60);
                    tb[0] = 'S';
                    fuPut32(tb + 1, sId);
                    fuPut32(tb + 5, (uint32_t)sj->d->size());
                    fuPut32(tb + 9, sCrc);
                    tb[13] = sChunk & 0xFF;
                    tb[14] = sChunk >> 8;
                    tb[15] = nl;
                    memcpy(tb + 16, sj->name.c_str(), nl);
                    {
                        const bool tbProp = sTurboOk && turboMozliwe() && sj->d->size() >= (size_t)cfg.tbMinKB * 1024;   // propozycja turbo
                        // 27.11 fw_npr_54: bit 1 = umiem turbo na fizyce NPR - tylko plik do samego modemu NPRv2
                        const bool doMod = cfg.role == 0 && cst == C_CONN && masterOkno && !masterTdeck && !memcmp(sIp, mIp, 4);
                        // 27.11 fw_npr_55: bit 2 = przekaz turbo przez modem (plik do innego T-Decka w sieci modemu)
                        const bool przez = cfg.role == 0 && cst == C_CONN && masterOkno && !masterTdeck && memcmp(sIp, mIp, 4) != 0;
                        tb[16 + nl] = (uint8_t)((tbProp ? 1 : 0) | (tbProp && doMod ? 2 : 0) | (tbProp && przez ? 4 : 0));
                    }
                    sendTo(sIp, tb, 17 + nl);
                    sTl = now;
                    sTries++;
                }
                if (sj && sStage == 1) {
                    // tempo lacza: dokladamy, gdy w kolejce radia malo ramek (bez tego kolejka rosnie, a braki wracaja pozno)
                    for (int k = 0; k < 8 && sPos < sTodo.size() && txIpFrames() < fuQueueTarget(); k++) {
                        const uint16_t idx = sTodo[sPos];
                        const uint32_t off = (uint32_t)idx * sChunk;
                        const int len = (int)std::min<uint32_t>(sChunk, (uint32_t)sj->d->size() - off);
                        tb[0] = 'D';
                        fuPut32(tb + 1, sId);
                        tb[5] = idx & 0xFF;
                        tb[6] = idx >> 8;
                        memcpy(tb + 7, sj->d->data() + off, len);
                        if (!sendTo(sIp, tb, 7 + len)) break;   // kolejka pelna - za chwile
                        sPos++;
                        sSent = std::min<uint32_t>((uint32_t)sj->d->size(), sSent + len);
                        xTx.done = sSent;
                    }
                    if (sPos >= sTodo.size()) {
                        tb[0] = 'F';
                        fuPut32(tb + 1, sId);
                        sendTo(sIp, tb, 5);
                        sStage = 2;
                        sTl = now;
                        sTries = 0;
                    }
                }
                if (sj && sStage == 2 && now - sTl > 3000) {
                    // F zgubione albo odpowiedz zgubiona - ponawiamy
                    tb[0] = 'F';
                    fuPut32(tb + 1, sId);
                    sendTo(sIp, tb, 5);
                    sTl = now;
                    if (++sTries > 20) sendFinishFail("brak potwierdzenia");
                }
                // 27.11 fw_npr_58: w turbo (etap 10) postep pilnuje samo turbo (cisza = koniec) - stare 120 s zrywalo kazdy
                // plik turbo dluzszy niz 2 min (5 MB przy 23 kB/s) w trakcie poprawnej transmisji; zostaje luzny bezpiecznik
                if (sj && sStage != 10 && now - sLastProg > 120000) sendFinishFail("brak odpowiedzi 120 s");
                if (sj && sStage == 10 && now - sLastProg > 60000UL + (uint32_t)(sj->d->size() / 4)) sendFinishFail("turbo bez wyniku");
                if (!rOn && !sj) delay(5);
            }
            if (sj) {
                xferEnd(xTx, sSent, false);
                delete sj;
            }
            {
                std::lock_guard<std::mutex> g(fuLock);
                for (auto* j : fuJobs) delete j;
                fuJobs.clear();
            }
            lwip_close(s);
            fuTask = nullptr;
            vTaskDelete(nullptr);
        }

        // ------------------------------------------------------------------ polecenia

        void runCmd(const Cmd& k) {
            if (k.c == "wlacz") {
                if (!active) enter();
                return;
            }
            if (k.c == "nastaw") {
                if (!active) cfgLoad();
                if (k.a == "f") {
                    const uint32_t f = (uint32_t)strtoul(k.b.c_str(), nullptr, 10);
                    if (f >= 430000000UL && f <= 440000000UL) cfg.freq = f;
                } else if (k.a == "p") {
                    if (nprof((uint8_t)k.b.toInt())) cfg.prof = (uint8_t)k.b.toInt();
                } else if (k.a == "m") cfg.dbm = (int8_t)constrain(k.b.toInt(), -9, 15);
                else if (k.a == "k") cfg.corr = constrain(k.b.toInt(), -20000, 20000);
                else if (k.a == "r") cfg.role = k.b.toInt() == 1 ? 1 : 0;
                else if (k.a == "c") {
                    String c = k.b;
                    c.trim();
                    c.toUpperCase();
                    strncpy(cfg.call, c.c_str(), sizeof(cfg.call) - 1);
                } else if (k.a == "ip") ipParse(k.b, cfg.ip);
                else if (k.a == "mask") ipParse(k.b, cfg.mask);
                else if (k.a == "pool") ipParse(k.b, cfg.pool);
                else if (k.a == "pooln") cfg.poolN = (uint8_t)constrain(k.b.toInt(), 1, 64);
                else if (k.a == "want") cfg.want = (uint8_t)constrain(k.b.toInt(), 1, 16);
                else if (k.a == "autop") cfg.autoP = k.b.toInt() ? 1 : 0;
                else if (k.a == "txc") cfg.txCorrUs = constrain(k.b.toInt(), -50000, 50000);
                else if (k.a == "mtu") cfg.mtuT = (uint16_t)constrain(k.b.toInt(), MTU_NPR, 1400);
                else if (k.a == "dmf") cfg.discMf = (uint8_t)strtoul(k.b.c_str(), nullptr, 0);
                else if (k.a == "tail") cfg.txTail = (uint8_t)constrain(k.b.toInt(), 0, 8);
                else if (k.a == "amin") cfg.allocMin = (uint8_t)constrain(k.b.toInt(), 63, 150);
                else if (k.a == "apre") cfg.allocPre = (uint8_t)constrain(k.b.toInt(), 0, 64);
                else if (k.a == "preaddr") cfg.preAddr = (uint8_t)constrain(k.b.toInt(), 0, MAX_KL);
                else if (k.a == "bt") cfg.shaping = (uint8_t)k.b.toInt();
                else if (k.a == "dpre") cfg.dataPre = (uint8_t)constrain(k.b.toInt(), 0, 64);
                else if (k.a == "gap") cfg.dataGapUs = (uint16_t)constrain(k.b.toInt(), 0, 20000);
                else if (k.a == "solo") cfg.solo = k.b.toInt() ? 1 : 0;
                else if (k.a == "fdev") cfg.fdevK = (uint8_t)constrain(k.b.toInt(), 0, 200);
                else if (k.a == "fnfix") cfg.fnFix = (uint8_t)constrain(k.b.toInt(), 0, 32);
                else if (k.a == "sadr") cfg.staticAddr = (uint8_t)constrain(k.b.toInt(), 0, MAX_KL);
                else if (k.a == "kmin") cfg.kMin = (uint8_t)constrain(k.b.toInt(), 0, 30);
                else if (k.a == "mtuk") cfg.mtuK = (uint16_t)constrain(k.b.toInt(), 0, 1400);
                else if (k.a == "rxg") cfg.rxBoost = k.b.toInt() ? 1 : 0;
                else if (k.a == "spimhz") cfg.spiMhz = (uint8_t)constrain(k.b.toInt(), 2, 16);
                else if (k.a == "pstr") cfg.pStreams = (uint8_t)constrain(k.b.toInt(), 1, 8);
                else if (k.a == "pair") cfg.needAir = k.b.toInt() ? 1 : 0;
                else if (k.a == "fudp") cfg.fUdp = k.b.toInt() ? 1 : 0;
                else if (k.a == "turbo") cfg.turbo = k.b.toInt() ? 1 : 0;
                else if (k.a == "tbdev") cfg.tbDev = (uint8_t)constrain(k.b.toInt(), 20, 200);
                else if (k.a == "tbpre") cfg.tbPre = (uint8_t)constrain(k.b.toInt(), 2, 32);
                else if (k.a == "tbwin") cfg.tbWin = (uint8_t)constrain(k.b.toInt(), 8, 255);
                else if (k.a == "tbfs") cfg.tbFs = k.b.toInt() ? 1 : 0;
                else if (k.a == "tbmin") cfg.tbMinKB = (uint8_t)constrain(k.b.toInt(), 0, 255);
                else if (k.a == "czdup") cfg.czDup = k.b.toInt() ? 1 : 0;
                else if (k.a == "tbbez") tbBezPosr = k.b.toInt() ? 1 : 0;      // test przekazu, bez NVS
                else if (k.a == "tbzgoda") tbBezZgody = k.b.toInt() ? 0 : 1;   // test: 0 = nie slyszymy zgody modemu
                cfgSave();
                addLog('I', String("nastawa ") + k.a + " = " + k.b + (active ? " (dziala po ponownym wlaczeniu NPR)" : ""));
                return;
            }
            if (!active) return;
            if (k.c == "wylacz") exit();
            else if (k.c == "msg") {
                if (chatSend(k.a, k.b)) {
                    addLog('T', myCall() + " -> " + k.a + ": " + k.b);
                    setLastChat("ja -> " + k.a + ": " + k.b);
                }
                else addLog('I', "nie wyslano (adres? polaczenie?)");
            } else if (k.c == "plik") {
                if (!k.data) return;
                SendJob* j = new SendJob{k.a, k.b, k.data};
                if (cfg.fUdp && fuTask) {
                    std::lock_guard<std::mutex> g(fuLock);
                    fuJobs.push_back(j);
                    addLog('T', String("wysylam plik ") + k.b + " (" + k.data->size() + " B) do " + k.a + " (UDP)");
                } else if (xTaskCreatePinnedToCore(fileSendTask, "nprtx", 6144, j, 3, nullptr, 0) != pdPASS) {
                    delete j;
                    addLog('I', "brak pamieci na wysylke");
                } else addLog('T', String("wysylam plik ") + k.b + " (" + k.data->size() + " B) do " + k.a);
            }
        }

        // ------------------------------------------------------------------ ekran (raz - szyna SPI jest radia)

        // pelny obraz: przy wejsciu (zanim ruszy zadanie radia) i przy wyjsciu; w trakcie - pasma z scrTick
        void drawStatic() {
            TFTCANVAS_Utils::clear();
            char b[80];
            snprintf(b, sizeof(b), "NPR  %s  %s  (czat 7373, pliki 7374)", myCall().c_str(), cfg.role == 1 ? "MASTER" : "KLIENT");
            TFTCANVAS_Utils::bar(0, 16, b, true);
            scrBand(0);
            scrBand(1);
            scrBand(2);
            TFTCANVAS_Utils::bar(228, 12, "Q / ESC - wyjscie z NPR    obsluga: strona WWW /npr", true);
            TFTCANVAS_Utils::push();
        }

        // ------------------------------------------------------------------ strona WWW (styl panelu modemu NPRv2)

        const char NPR_HTML[] PROGMEM = R"HTML(<!doctype html><html lang="pl"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>NPR T-Deck</title>
<style>
body{font:14px system-ui,sans-serif;margin:0;background:#111;color:#ddd}
main{max-width:760px;margin:0 auto;padding:12px}
h1{font-size:18px;margin:8px 0 12px}h1 a{float:right;color:#4a9;font-size:13px;font-weight:400}
input[type=radio].t{display:none}
label.t{display:inline-block;padding:8px 14px;cursor:pointer;border-bottom:2px solid #333;color:#888}
.p{display:none;padding:12px 0}
#t1:checked~nav label[for=t1],#t2:checked~nav label[for=t2],#t3:checked~nav label[for=t3],#t4:checked~nav label[for=t4],#t5:checked~nav label[for=t5]{color:#fff;border-bottom-color:#4a9}
#t1:checked~#p1,#t2:checked~#p2,#t3:checked~#p3,#t4:checked~#p4,#t5:checked~#p5{display:block}
r{display:flex;justify-content:space-between;align-items:center;padding:6px 0;border-bottom:1px solid #222;gap:8px}
input:not(.t),select{background:#1b1b1b;color:#eee;border:1px solid #333;padding:5px;width:220px;font:13px monospace;flex:none}
r>span{display:flex;flex-direction:column}
button{background:#4a9;color:#000;border:0;padding:10px;font-weight:600;cursor:pointer;margin-top:14px;display:block;width:100%;font-size:14px}
button.s{display:inline-block;width:auto;margin:0;padding:6px 12px}
d{color:#777;font-size:12px;display:block;margin-top:2px}
#log{height:46vh;overflow:auto;font:13px Consolas,monospace;white-space:pre-wrap;background:#0b0b0b;border:1px solid #222;padding:6px}
.R{color:#7fe3ff}.T{color:#ffe27a}.I{color:#9aa}
table{width:100%;border-collapse:collapse;font-size:13px}td{padding:4px;border-bottom:1px solid #222}a{color:#4a9}
#st{font:13px Consolas,monospace;white-space:pre-wrap}
</style></head><body><main>
<h1>NPR &middot; <span id="zn">T-Deck</span> <a href="/">&larr; T-Deck</a></h1>
<input type=radio class=t name=t id=t1 checked><input type=radio class=t name=t id=t2><input type=radio class=t name=t id=t3><input type=radio class=t name=t id=t4><input type=radio class=t name=t id=t5>
<nav><label class=t for=t1>Terminal</label><label class=t for=t2>Pliki</label><label class=t for=t3>Radio</label><label class=t for=t4>Sieć</label><label class=t for=t5>NPR</label></nav>
<div class=p id=p1><div id="log"></div>
<r><span>Do<d>adres IP stacji - wpisz albo wybierz</d></span><input id="to" list="tol" autocomplete="off"><datalist id="tol"></datalist></r>
<r><input id="txt" style="flex:1;width:auto" placeholder="wiadomość (Enter = wyślij)" autocomplete="off"><button class=s id="bSend">Wyślij</button></r>
<button id="bOn">Włącz NPR</button><button id="bOff" style="background:#a54">Wyłącz NPR</button></div>
<div class=p id=p2><r><span>Plik<d>do stacji wybranej w Terminalu (UDP, od 64 kB turbo)</d></span><input type=file id="file"></r>
<button id="bFile">Wyślij plik</button><d id="fst"></d><h1 style="margin-top:18px">Odebrane</h1><table id="files"></table></div>
<div class=p id=p3>
<r><span>Częstotliwość<d>Hz (NPRv2 fabrycznie 434150000)</d></span><input id="f"></r>
<r><span>Profil (bw-profil)<d>SX1262: tylko 2GFSK</d></span><select id="p"><option value=12>12 NPR-70 mod 11 2GFSK 100 kb/s<option value=13>13 NPR-70 mod 12 2GFSK 180 kb/s<option value=14>14 NPR-70 mod 13 2GFSK 300 kb/s (max SX1262)<option value=10>10 2GFSK 200 kHz 100 kb/s</select></r>
<r><span>Moc<d>dBm, -9..15</d></span><input id="m"></r>
<r><span>Strojenie<d>poprawka częstotliwości w Hz</d></span><input id="k"></r>
<r><span>Znak<d>puste = znak trackera</d></span><input id="c" maxlength=15></r>
<button data-s="f,p,m,k,c">Zapisz (działa po ponownym włączeniu NPR)</button></div>
<div class=p id=p4>
<r><span>Adres IP mastera<d>adres T-Decka-mastera w sieci NPR</d></span><input id="ip"></r>
<r><span>Maska</span><input id="mask"></r>
<r><span>Pula dla klientów<d>pierwszy adres za radiem</d></span><input id="pool"></r>
<r><span>Rozmiar puli</span><input id="pooln"></r>
<r><span>Klient prosi o adresów</span><input id="want"></r>
<r><span>MTU dla klientów T-Decków<d>master T-Deck: 180..1400 (z modemem NPRv2 zawsze 180)</d></span><input id="mtu"></r>
<button data-s="ip,mask,pool,pooln,want,mtu">Zapisz</button></div>
<div class=p id=p5>
<r><span>Rola<d>master rozdaje sloty TDMA i adresy</d></span><select id="r"><option value=0>klient<option value=1>master</select></r>
<r><span>Poprawka nadawania klienta<d>us - dopasowanie slotu do mastera (NPRv2: dobierz wg TA)</d></span><input id="txc"></r>
<r><span>Szukaj profilu<d>klient: 10 s bez mastera - następny profil 12 → 13 → 14</d></span><select id="autop"><option value=1>tak<option value=0>nie</select></r>
<button data-s="r,txc,autop">Zapisz</button><h1 style="margin-top:18px">Stan</h1><div id="st"></div><h1>Klienci</h1><table id="kl"></table></div>
</main><script>
const $=s=>document.querySelector(s);let od=0,first=true,J={};
function cmd(c,a,b){const f=new URLSearchParams();f.set('c',c);if(a!==undefined)f.set('a',a);if(b!==undefined)f.set('b',b);return fetch('/npr-cmd',{method:'POST',body:f})}
function poll(){fetch('/npr-stan?od='+od).then(r=>r.json()).then(j=>{J=j;$('#zn').textContent=j.znak+' · '+(j.rola?'master':'klient')+(j.akt?'':' (wyłączony)');
if(first){first=false;['f','p','m','k','c','ip','mask','pool','pooln','want','r','txc','mtu','autop'].forEach(k=>{if(j.cfg[k]!==undefined)$('#'+k).value=j.cfg[k]})}
$('#st').textContent=j.stan;const L=$('#log'),bot=L.scrollTop+L.clientHeight>=L.scrollHeight-20;
j.log.forEach(l=>{od=l.i;const d=document.createElement('div');d.className=l.k;d.textContent=l.c+' '+l.t;L.appendChild(d)});if(bot)L.scrollTop=L.scrollHeight;
const T=$('#tol');T.innerHTML='';j.peers.forEach(p=>{const o=document.createElement('option');o.value=p.ip;o.label=p.n;o.textContent=p.n;T.appendChild(o)});if(!$('#to').value&&j.peers.length)$('#to').value=j.peers[0].ip;
const K=$('#kl');K.innerHTML='';j.kl.forEach(k=>{const r=K.insertRow();[k.a,k.n,k.ip,k.sl+' sl.','TA '+k.ta+' us',k.rssi+' dBm',k.wiek+' s'].forEach(v=>r.insertCell().textContent=v)});
const F=$('#files');F.innerHTML='';j.pliki.forEach(p=>{const r=F.insertRow();r.insertCell().textContent=p.n;r.insertCell().textContent=p.s+' B';r.insertCell().textContent=p.z+(p.ok?'':' (zły CRC)');const a=document.createElement('a');a.href='/npr-plik?i='+p.i;a.download=p.n;a.textContent='pobierz';r.insertCell().appendChild(a)});
}).catch(()=>$('#zn').textContent='brak połączenia').finally(()=>setTimeout(poll,1000))}
function send(){const t=$('#txt').value,to=$('#to').value;if(!t||!to)return;cmd('msg',to,t);$('#txt').value=''}
$('#bSend').onclick=send;$('#txt').onkeydown=e=>{if(e.key==='Enter')send()};$('#bOn').onclick=()=>cmd('wlacz');$('#bOff').onclick=()=>cmd('wylacz');
document.querySelectorAll('button[data-s]').forEach(b=>b.onclick=()=>{b.dataset.s.split(',').forEach(k=>cmd('nastaw',k,$('#'+k).value));b.textContent='zapisano';setTimeout(()=>b.textContent='Zapisz',1500)});
$('#bFile').onclick=()=>{const f=$('#file').files[0],to=$('#to').value;if(!f||!to)return;$('#fst').textContent='wgrywam do T-Decka...';fetch('/npr-upload?to='+encodeURIComponent(to)+'&name='+encodeURIComponent(f.name),{method:'POST',body:f,headers:{'Content-Type':'application/octet-stream'}}).then(r=>r.text()).then(t=>$('#fst').textContent=t)};
poll();
</script></body></html>)HTML";

        String jsonEsc(const String& s) {
            String o;
            for (size_t i = 0; i < s.length(); i++) {
                const char c = s[i];
                if (c == '"' || c == '\\') {
                    o += '\\';
                    o += c;
                } else if ((uint8_t)c < 0x20) o += ' ';
                else o += c;
            }
            return o;
        }

        String stateText() {
            char b[640];
            const NProf* p = (active && radioOk) ? P : nprof(cfg.prof);
            snprintf(b, sizeof(b),
                     "aktywny: %s, rola: %s, %s\nslowa synchro %lu, ramki odebrane %lu (dobre %lu, FEC zly %lu, naprawione %lu, "
                     "za dlugie %lu, zly wskaznik %lu, przerwane: czas %lu sync %lu tx %lu), synchro mastera %lu\nnadane %lu (spoznione %lu, blad chwili %ld us), IP do radia %lu, z radia %lu\n"
                     "RSSI ost. %d dBm, numer ramki TDMA %u%s%s",
                     active ? "tak" : "nie", cfg.role == 1 ? "MASTER" : "KLIENT", p ? p->name : "?", (unsigned long)stSync,
                     (unsigned long)stRx, (unsigned long)stRxOk, (unsigned long)stRxFec, (unsigned long)stRxRep,
                     (unsigned long)stRxLong, (unsigned long)stRxPtr, (unsigned long)stRxTmo, (unsigned long)stRxReSync,
                     (unsigned long)stRxTxKill, (unsigned long)stTop, (unsigned long)stTx, (unsigned long)stTxLate, (long)lastTxErrUs, (unsigned long)stIpOut,
                     (unsigned long)stIpIn, lastRssi, (unsigned)frameNb, lastErr.length() ? "\nblad: " : "", lastErr.c_str());
            String s(b);
            s += String("\nPSRAM: wolne ") + (uint32_t)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024) + " kB, najwiekszy blok " +
                 (uint32_t)(psBlok() / 1024) + " kB (plik do ok. " + (uint32_t)((psBlok() > PS_ZAPAS + 65536 ? psBlok() - PS_ZAPAS - 65536 : 0) / 1024) + " kB)";
            snprintf(b, sizeof(b), "\npaczki nadawcze %lu, ramek %lu (%.1f/paczke), koniec: pusto %lu, czas slotow %lu; "
                     "odczyt po RX_DONE >0,4 ms %lu (max %lu us), z tego FEC zly %lu",
                     (unsigned long)stBurst, (unsigned long)stBurstFr, stBurst ? (float)stBurstFr / stBurst : 0.0f,
                     (unsigned long)stBurstEmpty, (unsigned long)stBurstTime, (unsigned long)stRdLate, (unsigned long)stRdMaxUs,
                     (unsigned long)stFecLate);
            s += b;
            if (cfg.role == 0)
                s += String("\nklient: ") + (cst == C_CONN ? "POLACZONY" : cst == C_ASK ? "zglasza sie" : "szuka mastera") +
                     (cst == C_CONN ? String(", adres ") + myAddr + ", IP " + ipStr(myIp) + ", master " + masterCall + " " + ipStr(mIp) +
                                          ", slot " + myOffset10 * 10 + " us x" + mySlots + ", MTU " + nifMtu
                                    : String("")) +
                     ", ZGODY " + stZgoda + (stZgoda ? " (ost. " + String((millis() - lastZgodaMs) / 1000) + " s temu)" : String("")) +
                     ", przydzial sl " + (lastSl == 0xFF ? 0 : lastSl) + " mf 0x" + String(lastMf == 0xFF ? 0 : lastMf, HEX) +
                     " (zmian " + stAllocChg + ")";
            else s += String("\nmaster: IP ") + ipStr(cfg.ip) + ", pula " + ipStr(cfg.pool) + " x" + cfg.poolN;
            return s;
        }

    }   // namespace

    // ====================================================================== interfejs

    bool isActive() { return active; }

    void enter() {
        if (active) return;
        cfgLoad();
        pn9Init();
        if (!reasm) reasm = (Reasm*)heap_caps_calloc(MAX_KL + 1, sizeof(Reasm), MALLOC_CAP_SPIRAM);
        for (int i = 0; i <= MAX_KL; i++) kl[i] = Kl();
        cst = C_SEARCH;
        myAddr = cfg.staticAddr ? cfg.staticAddr : ADR_ODKRYCIE;
        lastMasterUs = 0;
        discKnown = false;
        allocAgeFrames = 99;
        txAir.clear();
        {
            std::lock_guard<std::mutex> g(qLock);
            txIp.clear();
            txIpBytes = 0;
        }
        stRx = stRxOk = stRxFec = stRxRep = stRxLong = stTx = stTxLate = stIpIn = stIpOut = stSync = stTop = stRxPtr = 0;
        stRxTmo = stRxReSync = stRxTxKill = 0;
        stZgoda = stAllocChg = 0;
        lastSl = lastMf = 0xFF;
        stIpInB = stIpOutB = 0;
        stBurst = stBurstFr = stBurstEmpty = stBurstTime = 0;
        stRdLate = stFecLate = stRdMaxUs = 0;
        scrPrevIn = scrPrevOut = 0;
        scrPrevMs = 0;
        scrUp = scrDown = scrUpPk = scrDownPk = 0;
        lastRxDoneUs = 0;
        scrLastMs = scrAMs = millis();
        scrNext = 1;
        lastErr = "";
        esp_netif_init();                   // stos TCP/IP (gdy WiFi nigdy nie wstalo)
        radio.standby();
        menuDisplay = 0;
        drawStatic();                       // ostatni obraz - dalej szyna SPI nalezy do radia
        active = true;
        taskRun = true;
        if (xTaskCreatePinnedToCore(nprTask, "npr", 8192, nullptr, 5, &task, 1) != pdPASS) {
            active = false;
            taskRun = false;
            addLog('I', "brak pamieci na zadanie NPR");
            LoRa_Utils::setup();
            return;
        }
        chatOpen();
        // 25.11: szybkie #NPROFF -> #NPRON: stary serwer plikow konczy sie dopiero po select (do 1 s) - bez czekania
        // nowy nie wstawal (fileTask jeszcze ustawiony) i pliki do tego T-Decka konczyly sie "brak polaczenia TCP"
        for (int i = 0; i < 200 && fileTask; i++) delay(10);
        if (!fileTask) xTaskCreatePinnedToCore(fileServerTask, "nprfs", 6144, nullptr, 1, &fileTask, 0);
        for (int i = 0; i < 200 && fuTask; i++) delay(10);
        if (!fuTask) xTaskCreatePinnedToCore(fudpTask, "nprfu", 6144, nullptr, 5, &fuTask, 0);
    }

    void exit() {
        if (!active) return;
        taskRun = false;
        for (int i = 0; i < 300 && task; i++) delay(10);   // zadanie konczy prace i oddaje radio
        active = false;
        for (int i = 0; i < 200 && fileTask; i++) delay(10);   // serwer plikow wychodzi z select (do 1 s)
        for (int i = 0; i < 200 && fuTask; i++) delay(10);     // pliki UDP (petla co 10 ms)
        chatClose();
        tcpip_callback(nifDelCb, nullptr);
        delay(20);
        radio.standbyXOSC = false;          // tez gdy zadanie nie zdazylo (inaczej begin() -707 i zawis)
        spiHz(2000000UL);
        LoRa_Utils::setup();
        operationDone = true;
        transmitFlag = true;
        displayWake();
        TFTCANVAS_Utils::invalidate();
        addLog('I', "NPR wylaczony");
    }

    void loop() {
        if (!active) return;
        webPoll();
        chatPoll();
    }

    void processKey(char key) {
        if (key == 'q' || key == 'Q' || key == 27 || key == 8) exit();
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
        server.on("/npr", HTTP_GET, [](AsyncWebServerRequest* r) { r->send(200, "text/html", NPR_HTML); });
        server.on("/npr-cmd", HTTP_POST, [](AsyncWebServerRequest* r) {
            Cmd k;
            k.c = r->hasParam("c", true) ? r->getParam("c", true)->value() : String("");
            k.a = r->hasParam("a", true) ? r->getParam("a", true)->value() : String("");
            k.b = r->hasParam("b", true) ? r->getParam("b", true)->value() : String("");
            if (!k.c.length()) {
                r->send(400, "text/plain", "brak");
                return;
            }
            pushCmd(k);
            r->send(200, "text/plain", "ok");
        });
        server.on("/npr-stan", HTTP_GET, [](AsyncWebServerRequest* r) {
            const uint32_t od = r->hasParam("od") ? (uint32_t)r->getParam("od")->value().toInt() : 0;
            String j;
            j.reserve(3000);
            j += "{\"akt\":";
            j += active ? "true" : "false";
            j += ",\"rola\":" + String(cfg.role) + ",\"znak\":\"" + jsonEsc(myCall()) + "\",\"stan\":\"" + jsonEsc(stateText()) + "\"";
            j += ",\"cfg\":{\"f\":" + String(cfg.freq) + ",\"p\":" + String(cfg.prof) + ",\"m\":" + String(cfg.dbm) + ",\"k\":" +
                 String(cfg.corr) + ",\"c\":\"" + jsonEsc(String(cfg.call)) + "\",\"ip\":\"" + ipStr(cfg.ip) + "\",\"mask\":\"" +
                 ipStr(cfg.mask) + "\",\"pool\":\"" + ipStr(cfg.pool) + "\",\"pooln\":" + String(cfg.poolN) + ",\"want\":" +
                 String(cfg.want) + ",\"r\":" + String(cfg.role) + ",\"txc\":" + String(cfg.txCorrUs) + ",\"mtu\":" +
                 String(cfg.mtuT) + ",\"autop\":" + String(cfg.autoP) + "}";
            j += ",\"peers\":[";
            bool first = true;
            if (cfg.role == 1) {
                for (int i = 1; i <= MAX_KL; i++)
                    if (kl[i].used) {
                        if (!first) j += ",";
                        first = false;
                        j += "{\"ip\":\"" + ipStr(kl[i].ip) + "\",\"n\":\"" + jsonEsc(kl[i].call) + "\"}";
                    }
            } else if (cst == C_CONN) {
                j += "{\"ip\":\"" + ipStr(mIp) + "\",\"n\":\"" + jsonEsc(String(masterCall)) + " (master)\"}";
                first = false;
            }
            {
                std::lock_guard<std::mutex> g(znLock);
                for (int i = 0; i < 8; i++) {
                    if (!znane[i].ms || (cfg.role == 0 && !memcmp(znane[i].ip, mIp, 4))) continue;
                    bool jest = false;
                    if (cfg.role == 1)
                        for (int k = 1; k <= MAX_KL; k++)
                            if (kl[k].used && !memcmp(kl[k].ip, znane[i].ip, 4)) jest = true;
                    if (jest) continue;
                    if (!first) j += ",";
                    first = false;
                    j += "{\"ip\":\"" + ipStr(znane[i].ip) + "\",\"n\":\"" + jsonEsc(String(znane[i].call)) + "\"}";
                }
            }
            j += "],\"kl\":[";
            first = true;
            for (int i = 1; i <= MAX_KL; i++)
                if (kl[i].used) {
                    if (!first) j += ",";
                    first = false;
                    j += "{\"a\":" + String(i) + ",\"n\":\"" + jsonEsc(kl[i].call) + "\",\"ip\":\"" + ipStr(kl[i].ip) + "\",\"sl\":" +
                         String(kl[i].slots) + ",\"ta\":" + String(kl[i].ta) + ",\"rssi\":" + String(kl[i].rssi) + ",\"wiek\":" +
                         String((millis() - kl[i].lastMs) / 1000) + "}";
                }
            j += "],\"log\":[";
            {
                std::lock_guard<std::mutex> g(logLock);
                first = true;
                int cnt = 0;
                // 26.11: najwyzej 20 wpisow na odpowiedz (~2 KB; 6 KB odpowiedzi przy pracy NPR urywaly sie), pierwsze
                // otwarcie strony (od=0) dostaje 20 NAJNOWSZYCH - starsze i tak by przewinela; dalej dociaga po kolei
                size_t pomin = (od == 0 && logs.size() > 20) ? logs.size() - 20 : 0;
                for (auto& l : logs) {
                    if (pomin) {
                        pomin--;
                        continue;
                    }
                    if (l.id <= od) continue;
                    if (++cnt > 20) break;
                    char tb[16];
                    const uint32_t s = l.ms / 1000;
                    snprintf(tb, sizeof(tb), "%02lu:%02lu:%02lu", (unsigned long)(s / 3600 % 24), (unsigned long)(s / 60 % 60),
                             (unsigned long)(s % 60));
                    if (!first) j += ",";
                    first = false;
                    j += "{\"i\":" + String(l.id) + ",\"k\":\"" + String(l.kind) + "\",\"c\":\"" + tb + "\",\"t\":\"" + jsonEsc(l.text) + "\"}";
                }
            }
            j += "],\"pliki\":[";
            {
                std::lock_guard<std::mutex> g(fileLock);
                first = true;
                for (auto& f : rxFiles) {
                    if (!first) j += ",";
                    first = false;
                    j += "{\"i\":" + String(f.id) + ",\"n\":\"" + jsonEsc(f.name) + "\",\"s\":" + String((unsigned)f.data->size()) +
                         ",\"z\":\"" + jsonEsc(f.from) + "\",\"ok\":" + (f.ok ? "true" : "false") + "}";
                }
            }
            j += "]}";
            r->send(200, "application/json", j);
        });
        server.on("/npr-plik", HTTP_GET, [](AsyncWebServerRequest* r) {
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
            AsyncWebServerResponse* resp = r->beginResponse(String("application/octet-stream"), d->size(),
                [d](uint8_t* buf, size_t maxLen, size_t index) -> size_t {
                    if (index >= d->size()) return 0;
                    const size_t n = std::min(maxLen, d->size() - index);
                    memcpy(buf, d->data() + index, n);
                    return n;
                });
            resp->addHeader("Content-Disposition", "attachment; filename=\"" + name + "\"");
            r->send(resp);
        });
        // 27.11 fw_npr_57: bez limitu 1 MB - plik leci prosto do bufora wysylki (bez drugiej kopii), tyle, ile PSRAM.
        // fw_npr_59: strona wysyla ZAWSZE application/octet-stream - przy x-www-form-urlencoded (albo text/plain zaczynajacym
        // sie od "klucz=") ESPAsyncWebServer sklada cialo jako formularz w RAM wewnetrznym (kazdy bajt 0 = nowy parametr)
        // i przy kilkudziesieciu kB staje caly stos sieciowy (t361-t368: WiFi martwe do restartu WWW)
        server.on("/npr-upload", HTTP_POST, [](AsyncWebServerRequest* r) {
                if (!upD || upGot != upD->size() || upD->empty()) {
                    const bool brak = !upD;
                    upD.reset();
                    r->send(200, "text/plain", brak ? String("blad: za malo pamieci w T-Decku (najwiekszy blok ") +
                                                          (uint32_t)(psBlok() / 1024) + " kB)"
                                                    : String("blad: niepelne dane"));
                    return;
                }
                Cmd k;
                k.c = "plik";
                k.a = r->hasParam("to") ? r->getParam("to")->value() : String("");
                k.b = r->hasParam("name") ? r->getParam("name")->value() : String("plik.bin");
                k.data = upD;
                upD.reset();
                pushCmd(k);
                r->send(200, "text/plain", "plik w T-Decku (" + String((unsigned)k.data->size()) + " B) - wysylam do " + k.a);
            }, nullptr,
            [](AsyncWebServerRequest* r, uint8_t* data, size_t len, size_t index, size_t total) {
                if (index == 0) {
                    upD.reset();
                    upGot = 0;
                    if (total && psMiejsce(total)) upD = std::make_shared<PsVec>(total);
                }
                if (!upD || index + len > upD->size()) return;
                memcpy(upD->data() + index, data, len);
                upGot += len;
            });
    }

    void serialCommand(const String& l) {
        auto say = [](const String& s) {
            const char* p = s.c_str();
            size_t n = s.length(), off = 0;
            const uint32_t t0 = millis();
            while (off < n && millis() - t0 < 2000) {
                const size_t k = Serial.write((const uint8_t*)p + off, n - off > 128 ? 128 : n - off);
                off += k;
                if (!k) delay(2);
            }
        };
        if (l == "#NPR") {
            String s = stateText();
            s.replace("\n", " | ");
            say("#NPR " + s + "\n");
            for (int i = 1; i <= MAX_KL; i++)
                if (kl[i].used)
                    say(String("#NPRKL ") + i + " " + kl[i].call + " " + ipStr(kl[i].ip) + " sl=" + kl[i].slots + " off=" +
                        kl[i].offset10 * 10 + " ta=" + kl[i].ta + " rssi=" + kl[i].rssi + " ramek=" + kl[i].rxFrames + "\n");
            std::lock_guard<std::mutex> g(fileLock);
            for (auto& f : rxFiles)
                say(String("#NPRPLIK ") + f.id + " " + f.name + " " + f.data->size() + " ok=" + (f.ok ? 1 : 0) + " crc=" +
                    String(crc32(f.data->data(), f.data->size()), HEX) + "\n");
            return;
        }
        if (l == "#NPRON") pushCmd({"wlacz", "", "", nullptr});
        else if (l == "#NPROFF") pushCmd({"wylacz", "", "", nullptr});
        else if (l.startsWith("#NPRSET ")) {
            const String a = l.substring(8);
            const int sp = a.indexOf(' ');
            pushCmd({"nastaw", sp > 0 ? a.substring(0, sp) : a, sp > 0 ? a.substring(sp + 1) : String(""), nullptr});
        } else if (l.startsWith("#NPRMSG ")) {      // #NPRMSG ip tekst
            const String a = l.substring(8);
            const int sp = a.indexOf(' ');
            if (sp > 0) pushCmd({"msg", a.substring(0, sp), a.substring(sp + 1), nullptr});
        } else if (l.startsWith("#NPRFILE ")) {     // #NPRFILE ip n
            const String a = l.substring(9);
            const int sp = a.indexOf(' ');
            const int n = sp > 0 ? a.substring(sp + 1).toInt() : 0;
            if (sp > 0 && n > 0 && !psMiejsce((size_t)n)) {
                say(String("#NPRFILE blad: za malo pamieci (najwiekszy blok ") + (uint32_t)(psBlok() / 1024) + " kB)\n");
            } else if (sp > 0 && n > 0) {
                auto d = std::make_shared<PsVec>(n);
                uint32_t s = 0x12345678UL;
                for (int i = 0; i < n; i++) {
                    s ^= s << 13;
                    s ^= s >> 17;
                    s ^= s << 5;
                    (*d)[i] = (uint8_t)s;
                }
                say(String("#NPRFILE ") + n + " crc=" + String(crc32(d->data(), n), HEX) + "\n");
                pushCmd({"plik", a.substring(0, sp), "test_" + String(n) + ".bin", d});
            }
        } else if (l.startsWith("#NPRHTTP ")) {     // #NPRHTTP ip [sciezka] - pobranie strony przez NPR (test IP)
            static String hIp, hPath;
            const String a = l.substring(9);
            const int sp = a.indexOf(' ');
            hIp = sp > 0 ? a.substring(0, sp) : a;
            hPath = sp > 0 ? a.substring(sp + 1) : String("/");
            xTaskCreatePinnedToCore([](void*) {
                uint8_t ip[4];
                String wyn;
                const uint32_t t0 = millis();
                if (!ipParse(hIp, ip)) wyn = "zly adres";
                else {
                    int s = lwip_socket(AF_INET, SOCK_STREAM, 0);
                    timeval to = {20, 0};
                    lwip_setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &to, sizeof(to));
                    lwip_setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, &to, sizeof(to));
                    sockaddr_in sa = {};
                    sa.sin_family = AF_INET;
                    sa.sin_port = PP_HTONS(80);
                    memcpy(&sa.sin_addr.s_addr, ip, 4);
                    if (s < 0 || lwip_connect(s, (sockaddr*)&sa, sizeof(sa)) != 0) wyn = "brak polaczenia TCP";
                    else {
                        String req = "GET " + hPath + " HTTP/1.0\r\nHost: " + hIp + "\r\n\r\n";
                        lwip_send(s, req.c_str(), req.length(), 0);
                        static char b[1024];
                        String head;
                        size_t tot = 0;
                        int r;
                        while ((r = lwip_recv(s, b, sizeof(b), 0)) > 0) {
                            if (head.length() < 400) head += String(b).substring(0, std::min<int>(r, 400 - head.length()));
                            tot += r;
                        }
                        const int nl = head.indexOf('\r');
                        const int ti = head.indexOf("<title>");
                        wyn = String(tot) + " B, " + (nl > 0 ? head.substring(0, nl) : head.substring(0, 40));
                        if (ti >= 0) wyn += ", tytul: " + head.substring(ti + 7, head.indexOf("</title>", ti));
                    }
                    if (s >= 0) lwip_close(s);
                }
                addLog('I', "HTTP przez NPR " + hIp + hPath + ": " + wyn + " (" + String((millis() - t0) / 1000.0f, 1) + " s)");
                vTaskDelete(nullptr);
            }, "nprhttp", 6144, nullptr, 2, nullptr, 0);
        } else if (l.startsWith("#NPRPING ")) {     // #NPRPING ip [ile] [bajtow] - ICMP echo (NPRv2 odpowiada na swoj adres TYLKO pingiem)
            const String a = l.substring(9);
            int sp1 = a.indexOf(' ');
            const String sIp = sp1 > 0 ? a.substring(0, sp1) : a;
            int ile = 4, dl = 32;
            if (sp1 > 0) {
                const String r = a.substring(sp1 + 1);
                const int sp2 = r.indexOf(' ');
                ile = constrain((sp2 > 0 ? r.substring(0, sp2) : r).toInt(), 1, 1000);
                if (sp2 > 0) dl = constrain(r.substring(sp2 + 1).toInt(), 0, 1400);
            }
            uint8_t ip[4];
            if (!ipParse(sIp, ip)) {
                addLog('I', "ping: zly adres " + sIp);
                return;
            }
            static esp_ping_handle_t ph = nullptr;
            if (ph) {
                addLog('I', "ping: poprzedni jeszcze trwa");
                return;
            }
            static uint32_t okN, zlN;
            okN = zlN = 0;
            esp_ping_config_t pc = ESP_PING_DEFAULT_CONFIG();
            IP_ADDR4(&pc.target_addr, ip[0], ip[1], ip[2], ip[3]);
            pc.count = (uint32_t)ile;
            pc.interval_ms = 1000;
            pc.timeout_ms = 4000;               // ramka TDMA 0,54 s + kolejka mastera
            pc.data_size = (uint32_t)dl;
            pc.task_stack_size = 4096;
            esp_ping_callbacks_t cb = {};
            cb.on_ping_success = [](esp_ping_handle_t h, void*) {
                uint16_t seq = 0;
                uint32_t ms = 0, sz = 0;
                esp_ping_get_profile(h, ESP_PING_PROF_SEQNO, &seq, sizeof(seq));
                esp_ping_get_profile(h, ESP_PING_PROF_TIMEGAP, &ms, sizeof(ms));
                esp_ping_get_profile(h, ESP_PING_PROF_SIZE, &sz, sizeof(sz));
                okN++;
                addLog('I', String("ping: odpowiedz nr ") + seq + ", " + sz + " B, " + ms + " ms");
            };
            cb.on_ping_timeout = [](esp_ping_handle_t h, void*) {
                uint16_t seq = 0;
                esp_ping_get_profile(h, ESP_PING_PROF_SEQNO, &seq, sizeof(seq));
                zlN++;
                addLog('I', String("ping: brak odpowiedzi nr ") + seq);
            };
            cb.on_ping_end = [](esp_ping_handle_t h, void*) {
                addLog('I', String("ping koniec: odpowiedzi ") + okN + " z " + (okN + zlN));
                esp_ping_delete_session(h);
                ph = nullptr;
            };
            if (esp_ping_new_session(&pc, &cb, &ph) != ESP_OK) {
                ph = nullptr;
                addLog('I', "ping: nie udalo sie uruchomic");
                return;
            }
            addLog('I', "ping " + sIp + " x" + ile + ", " + dl + " B");
            esp_ping_start(ph);
        }
    }

}

#endif
