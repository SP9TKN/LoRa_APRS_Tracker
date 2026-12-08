/* Wiadomosci glosowe Codec2 przez LoRa APRS (T-Deck Plus) - SP9TKN 2026
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 *
 * Mikrofon: ES7210 (I2C konfiguracja, I2S1 TDM 16 kHz) -> 8 kHz -> Codec2 700C/1300.
 * Glosnik: MAX98357A (I2S0, 8 kHz). Sterowniki I2S instalowane tylko na czas nagrania/odtwarzania.
 * Kodek liczy osobne zadanie na rdzeniu 0 (procesor na ten czas 240 MHz, potem z powrotem 80 MHz).
 */

#include "fs_check.h"                     // 23.11: zapis pliku z kontrola rozmiaru (SPIFFS ucina koncowke)
#include "tocall.h"                 // 08.12: TOCALL APZTKN (T-Deck)
#include <esp_heap_caps.h>
#include "info_screen.h"           // 14.11: strona INFO (klawisz I)
#include <Preferences.h>     // poza #ifdef: wyszukiwarka bibliotek PlatformIO nie widzi makr z board_pinout.h
#include "board_pinout.h"

#ifdef HAS_VOICE

#include <SPIFFS.h>
#include <Wire.h>
#include <TimeLib.h>
#include <logger.h>
#include <vector>
#include <driver/i2s.h>
#include <codec2.h>
#include "es7210.h"
#include "voice_proto.h"
#include "voice_utils.h"
#include "tft_canvas_utils.h"
#include "configuration.h"
#include "lora_utils.h"
#include "display.h"
#include "keyboard_utils.h"
#include "notification_utils.h"
#include <RadioLib.h>
#ifdef HAS_POCSAG
    #include "pocsag_utils.h"
#endif

extern Configuration    Config;
extern Beacon           *currentBeacon;
extern logging::Logger  logger;
extern int              menuDisplay;
extern uint32_t         menuTime;
extern bool             displayState;
extern uint32_t         displayTime;
extern uint32_t         refreshDisplayTime;
extern SX1262           radio;
extern bool             operationDone;
extern bool             transmitFlag;
extern LoraType         *currentLoRaType;

using namespace VoiceProto;

namespace VOICE_Utils {

    // ------------------------------------------------------------------ stale

    const uint8_t   SETTINGS_VERSION = 1;
    const uint8_t   LIST_MAX        = 12;           // wiadomosci zapisanych w pamieci (SPIFFS)
    const uint16_t  PART_MAX        = 180;          // bajtow Codec2 w jednej czesci (pakiet 255 B)
    const uint16_t  JOB_BYTES       = MAX_PARTS * PART_MAX;         // cale nagranie (bity Codec2)
    const uint16_t  FRAMES_MAX      = JOB_BYTES * 8 / 28;           // najwiecej ramek (700C ma najmniej bitow)
    const uint32_t  ASM_TIMEOUT_MS  = 20000;        // brak kolejnej czesci: wiadomosc zamknieta z lukami
    const uint32_t  POPUP_MS        = 6000;
    const uint32_t  FILE_MAGIC_V1   = 0x314D4356UL; // "VCM1": stare pliki (bez trasy odbioru)
    const uint32_t  FILE_MAGIC      = 0x324D4356UL; // "VCM2": + jak odebrane (bezposrednio / digi + znak), 11.11
    const uint8_t   MAXSEC_TAB[3]   = {10, 20, 30};
    const es7210_gain_value_t MIC_GAIN_TAB[5] = {GAIN_24DB, GAIN_30DB, GAIN_33DB, GAIN_36DB, GAIN_37_5DB};
    const uint16_t  C_BAR = 0xC8A2, C_STATUS = 0x39E7, C_SEL = 0x0249, C_LINE = 0x7BEF, C_LEVEL = 0x07E0, C_REC = 0xF800;
    enum { F_SENT = 1, F_NEW = 2 };
    enum { VIA_DIRECT = 1, VIA_DIGI = 2, VIA_MORE = 4 };    // VIA_MORE: powtarzal wiecej niz jeden digi
    enum Screen { SCR_LIST, SCR_TARGET, SCR_RECORD, SCR_SEND, SCR_SETTINGS, SCR_FREQ };
    enum Job : uint8_t { JOB_NONE, JOB_RECORD, JOB_PLAY, JOB_BEEP, JOB_TONE, JOB_AB };
    enum SetItem : uint8_t { SI_CODEC, SI_ROUTE, SI_FMODE, SI_FEDIT, SI_LSPEED, SI_MAXSEC, SI_VOLUME, SI_MICGAIN,
                             SI_MICMODE, SI_EQ, SI_PF700, SI_MIX700, SI_RXALL, SI_TEST, SI_TONE, SI_CLEAR, SI_COUNT };
    const uint8_t   SETTINGS_ITEMS  = SI_COUNT;
    const uint8_t   SETTINGS_ROWS   = 8;        // tyle pozycji naraz na ekranie (reszta przewijana)

    struct Settings {
        uint8_t     version;
        uint8_t     codec;          // MODE_700C .. MODE_3200
        uint8_t     route;          // 0 przez digi (WIDE1-1,RFONLY), 1 bezposrednio (RFONLY)
        uint8_t     maxSecIdx;      // 10 / 20 / 30 s
        uint8_t     volume;         // 1..10
        uint8_t     mic;            // 0..4 -> MIC_GAIN_TAB
        uint8_t     rxAll;          // 0 = do mnie i do wszystkich, 1 = wszystkie (tez do innych)
        uint16_t    nextSeq;        // numer pliku
        uint16_t    nextId;         // numer wiadomosci w eterze
    };

    struct FileHdr {
        uint32_t    magic;
        uint32_t    utc;
        char        from[10];
        char        to[10];
        uint8_t     mode;
        uint8_t     tot;
        uint8_t     fpp;
        uint8_t     flags;
        int16_t     rssi;
        uint16_t    id;
        uint32_t    mask;
        uint8_t     len[MAX_PARTS];
        // od VCM2: jak odebrane (u nadawcy: echo z digi) i znak digi z gwiazdka w sciezce
        uint8_t     via;
        char        digi[10];
    };

    struct VMsg {
        uint16_t    seq;
        FileHdr     h;
        uint16_t    frames;
    };

    struct Asm {
        bool        used;
        char        from[10];
        uint16_t    id;
        FileHdr     h;
        uint32_t    lastMs;
        uint8_t     data[MAX_PARTS][PART_MAX];
    };

    // ------------------------------------------------------------------ stan

    Settings            cfg;
    Preferences         prefs;
    std::vector<VMsg>   msgs;               // najnowsza pierwsza
    // 22.11: bufory glosu w PSRAM (przy pierwszym uzyciu) - ~25 KB RAM wewnetrznego dla WiFi / strony WWW
    void* psAlloc(size_t n) {
        void* p = heap_caps_calloc(1, n, MALLOC_CAP_SPIRAM);
        return p ? p : calloc(1, n);
    }
    Asm (&asmbRef())[2] {
        static Asm (*p)[2] = (Asm(*)[2])psAlloc(sizeof(Asm) * 2);
        return *p;
    }
    #define asmb (asmbRef())

    Screen              screen          = SCR_LIST;
    bool textEntry() { return screen == SCR_TARGET || screen == SCR_FREQ; }      // 29.11: Kulka "tylko pisanie"
    bool                active          = false;    // ekran glosu
    bool                uiDirty         = true;
    uint32_t            lastDrawMs      = 0;
    int                 sel             = 0;
    int                 setSel          = 0;
    String              statusMsg;
    String              statusShown;            // komunikat na dole: po 3 s wraca legenda klawiszy (11.11)
    bool                infoOn = false;         // 14.11: strona INFO (WIDMO: ?, inne: I)
    uint32_t            statusMs        = 0;
    String              targetBuf;
    String              recTarget;
    bool                recRouteDigi    = true;
    bool                pttRecording    = false;
    uint32_t            popupUntil      = 0;
    String              popupText;
    String              popupVia;
    int                 deleteAsk       = -1;
    uint32_t            clearAskMs      = 0;
    bool                localTest       = false;
    bool                recActive       = false;    // nagranie trwa (zadanie RECORD albo czeka na obrobke)

    // kulka z przerwania
    volatile uint8_t    joyQ[8];
    volatile uint8_t    joyHead         = 0;
    volatile uint8_t    joyTail         = 0;
    volatile uint8_t    joyLastKey      = 0;
    volatile uint32_t   joyLastMs       = 0;

    // zadanie audio
    volatile uint8_t    jobType         = JOB_NONE;
    volatile bool       jobRunning      = false;
    volatile bool       jobStop         = false;
    volatile bool       jobFailed       = false;
    volatile uint16_t   jobFrames       = 0;
    volatile uint8_t    jobLevel        = 0;
    uint8_t             jobMode         = MODE_700C;
    uint16_t            jobMaxFrames    = 0;
    uint16_t            jobTotalFrames  = 0;
    uint8_t* jobBufRef() {
        static uint8_t* p = (uint8_t*)psAlloc(JOB_BYTES + 8);
        return p;
    }
    #define jobBuf (jobBufRef())
    uint8_t             jobSilent[FRAMES_MAX / 8 + 1];
    bool                cpuHigh         = false;
    bool                es7210Ready     = false;
    char                micInfo[64]     = "";      // wynik ostatniego nagrania (kanal mikrofonu) na ekran testu
    int                 playingSeq      = -1;
    // osobne klucze Preferences (blob "cfg" bez zmian, stare ustawienia zostaja)
    uint8_t             micMode         = 1;        // 1 = oba mikrofony (TDM, wejscia 1 i 3 ES7210), 0 = tylko MIC1 (SDOUT1)
    uint8_t             eq700           = 0;
    // postfiltr dekodera 700C (po stronie odbiornika, pakiety bez zmian): 0 = wyl., 1 = 1,2, 2 = 1,5 (biblioteka), 3 = 2,0
    uint8_t             pf700           = 2;
    const float         PF_GAIN[4]      = {0.0f, 1.2f, 1.5f, 2.0f};
    const char*         PF_NAMES[4]     = {"wylaczony", "1,2 (lagodny)", "1,5 (std)", "2,0 (mocny)"};
    // brzmienie 700C (11.11, dekoder - po stronie odbiornika, pakiety bez zmian): 0 = zwykle, 1 = miekkie
    // (pobudzenie mieszane: harmoniczne powyzej 2 kHz z czesciowo losowa faza - mniej brzeczenia)
    uint8_t             mix700          = 0;
    const float         MIX_CUT_HZ      = 2000.0f;
    const float         MIX_DEPTH       = 0.6f;        // korektor 700C przy nadawaniu (11.11 test: bez korektora lepiej)
    // czestotliwosc glosu: 0 = jak LoRa APRS (biezacy profil trackera), 1 = wlasna (tylko gdy ekran VOICE otwarty)
    uint8_t             freqMode        = 0;
    uint32_t            voiceHz         = 0;
    bool                ownActive       = false;    // radio przestrojone na wlasna czestotliwosc
    uint32_t            tunedHz         = 0;
    // LoRa na wlasnej czestotliwosci: 0 = jak tracker (PL: SF9 125 kHz), 1..3 = SF7 125/250/500 kHz (szybciej,
    // mniejszy zasieg; pozwala na 2400/3200 bez wielokrotnie dluzszego nadawania). Oba T-Decki musza miec to samo.
    uint8_t             lspd            = 0;
    uint8_t             tunedSpd        = 0xFF;
    const char*         LSPD_NAMES[4]   = {"jak tracker", "SF7 125 kHz", "SF7 250 kHz", "SF7 500 kHz"};
    const float         LSPD_BW[4]      = {0.0f, 125.0f, 250.0f, 500.0f};
    String              freqBuf;
    String              freqErr;
    // test porownawczy: jedno nagranie (po obrobce, przed kodekiem) w mu-law (1 bajt/probke), kilka wersji odsluchu
    uint8_t*            testMu          = nullptr;
    uint32_t            testCap         = 0;
    volatile uint32_t   testLen         = 0;
    volatile uint8_t    abStage         = 0;
    bool                testRaw         = false;    // test TDM: w buforze surowe slowa 4 szczelin zamiast dzwieku
    const uint8_t       AB_N            = 6;        // test porownawczy: bez kodeka + 5 wersji
    const uint8_t       AB_MODES[AB_N]  = {0xFF, MODE_700C, MODE_700C, MODE_1300, MODE_2400, MODE_3200};
    const float         AB_PF[AB_N]     = {0.0f, 1.5f, 1.5f, 0.0f, 0.0f, 0.0f};     // postfiltr 700C (0 = wyl.)
    const uint8_t       AB_RP[AB_N]     = {0, 1, 1, 0, 0, 0};                       // odporny ton kodera 700C
    const uint8_t       AB_MIX[AB_N]    = {0, 0, 1, 0, 0, 0};                       // brzmienie miekkie
    const char*         AB_NAMES[AB_N]  = {"bez kodeka (sam mikrofon)", "700C", "700C miekkie", "1300", "2400", "3200"};
    const uint8_t       AB_DUMP         = 9;        // abStage w czasie zrzutu przez USB

    // nadawanie
    struct {
        bool                active;
        std::vector<String> parts;
        uint8_t             cur;
        bool                waiting;
        bool                echo;
        uint32_t            deadline;
        uint32_t            nextAt;
        uint16_t            id;
        bool                digi;
        uint8_t             mode;
        uint8_t             fpp;
        uint16_t            frames;
        String              to;
    } tx;
    uint16_t            ownIds[8];
    uint8_t             ownIdPos        = 0;

    // ------------------------------------------------------------------ pomocnicze

    String myCall() {
        return currentBeacon ? currentBeacon->callsign : String("NOCALL");
    }

    uint32_t nowUtc() {
        return (timeStatus() == timeNotSet) ? 0 : (uint32_t)now();
    }

    String two(int v) {
        return v < 10 ? "0" + String(v) : String(v);
    }

    String hhmm(uint32_t utc) {
        if (!utc) return "--:--";
        return two(hour((time_t)utc)) + ":" + two(minute((time_t)utc));
    }

    String secs(uint16_t frames, uint8_t mode) {
        return String(frames * frameMs(mode) / 1000.0f, 1) + " s";
    }

    const char* modeName(uint8_t m) {
        static const char* names[MODES] = {"700C", "1300", "1600", "2400", "3200"};
        return m < MODES ? names[m] : names[0];
    }

    int codec2ModeOf(uint8_t m) {
        switch (m) {
            case MODE_1300: return CODEC2_MODE_1300;
            case MODE_1600: return CODEC2_MODE_1600;
            case MODE_2400: return CODEC2_MODE_2400;
            case MODE_3200: return CODEC2_MODE_3200;
            default:        return CODEC2_MODE_700C;
        }
    }

    String aprsHeader(bool digi) {
        return myCall() + ">" APRS_TOCALL "," + (digi ? "WIDE1-1,RFONLY" : "RFONLY") + ":";
    }

    uint16_t framesInMsg(const FileHdr& h) {
        int bpf = bitsPerFrame(h.mode);
        uint32_t f = 0;
        for (uint8_t k = 0; k < h.tot; k++) {
            if (h.mask & (1UL << k)) f += (uint32_t)h.len[k] * 8 / bpf;
            else if (k + 1 < h.tot) f += h.fpp;
        }
        return (uint16_t)(f > FRAMES_MAX ? FRAMES_MAX : f);
    }

    uint8_t partsHave(const FileHdr& h) {
        uint8_t n = 0;
        for (uint8_t k = 0; k < h.tot; k++) if (h.mask & (1UL << k)) n++;
        return n;
    }

    void wake() {
        if (!displayState) {
            displayToggle(true);
            displayState = true;
        }
        displayTime = millis();
        menuTime    = millis();
    }

    // ------------------------------------------------------------------ ustawienia

    void defaults() {
        cfg = Settings();
        cfg.version     = SETTINGS_VERSION;
        cfg.codec       = MODE_700C;
        cfg.route       = 0;
        cfg.maxSecIdx   = 0;
        cfg.volume      = 6;
        cfg.mic         = 3;
        cfg.rxAll       = 0;
        cfg.nextSeq     = 1;
        cfg.nextId      = (uint16_t)(esp_random() % 8000);
    }

    void saveSettings() {
        prefs.begin("voice", false);
        prefs.putBytes("cfg", &cfg, sizeof(cfg));
        prefs.putUChar("eq7c", eq700);        // 19.11 nowe klucze: korektor i brzmienie miekkie domyslnie WLACZONE
        prefs.putUChar("lspd", lspd);
        prefs.putUChar("micm2", micMode);
        prefs.putUChar("pf7", pf700);         // nowy klucz: stare "eq7" (domyslnie wlaczony) pomijane
        prefs.putUChar("mix7b", mix700);
        prefs.putUChar("fmode", freqMode);
        prefs.putUInt("fhz", voiceHz);
        prefs.end();
    }

    void loadSettings() {
        defaults();
        prefs.begin("voice", false);
        Settings tmp;
        if (prefs.isKey("cfg") && prefs.getBytesLength("cfg") == sizeof(tmp) && prefs.getBytes("cfg", &tmp, sizeof(tmp)) == sizeof(tmp) &&
            tmp.version == SETTINGS_VERSION && tmp.codec < MODES && tmp.route <= 1 && tmp.maxSecIdx <= 2 &&
            tmp.volume >= 1 && tmp.volume <= 10 && tmp.mic <= 4) {
            cfg = tmp;
        }
        // 19.11 (PESQ na nagraniach z T-Decka, sr. 3 nagran): korektor 700C nadawcy +0,08, brzmienie miekkie
        // (uzytkownik 11.11: "chyba brzmi dobrze") - nowe klucze, zeby stare zapisane "wyl." nie zostaly
        eq700 = prefs.getUChar("eq7c", 1) ? 1 : 0;
        micMode = prefs.getUChar("micm2", 1) ? 1 : 0;
        pf700 = prefs.getUChar("pf7", 2);
        if (pf700 > 3) pf700 = 2;
        mix700 = prefs.getUChar("mix7b", 1) ? 1 : 0;
        lspd = prefs.getUChar("lspd", 0);
        if (lspd > 3) lspd = 0;
        freqMode = prefs.getUChar("fmode", 0) ? 1 : 0;
        voiceHz = prefs.getUInt("fhz", 0);
        if (voiceHz < 150000000UL || voiceHz > 960000000UL) voiceHz = (uint32_t)currentLoRaType->frequency;
        prefs.end();
    }

    void freeTest() {
        if (testMu) free(testMu);
        testMu  = nullptr;
        testCap = 0;
        testLen = 0;
    }

    // G.711 mu-law: test porownawczy miesci 5 s w 40 KB (bez PSRAM pamieci jest malo)
    uint8_t linToMu(int16_t pcm) {
        int sign = (pcm >> 8) & 0x80;
        int s = pcm;
        if (sign) s = -s;
        if (s > 32635) s = 32635;
        s += 0x84;
        int exponent = 7;
        for (int mask = 0x4000; (s & mask) == 0 && exponent > 0; exponent--, mask >>= 1) {}
        int mantissa = (s >> (exponent + 3)) & 0x0F;
        return (uint8_t)~(sign | (exponent << 4) | mantissa);
    }

    int16_t muToLin(uint8_t u) {
        u = (uint8_t)~u;
        int t = (((u & 0x0F) << 3) + 0x84) << ((u & 0x70) >> 4);
        return (int16_t)((u & 0x80) ? (0x84 - t) : (t - 0x84));
    }

    // ------------------------------------------------------------------ czestotliwosc glosu

    uint32_t aprsHz() {
        return (uint32_t)currentLoRaType->frequency;
    }

    String freqStr(uint32_t hz) {
        char buf[16];
        snprintf(buf, sizeof(buf), "%u.%05u", (unsigned)(hz / 1000000UL), (unsigned)((hz % 1000000UL) / 10UL));
        String s(buf);
        int dot = s.indexOf('.');
        while (dot >= 0 && (int)s.length() - dot - 1 > 4 && s.endsWith("0")) s.remove(s.length() - 1);
        return s;
    }

    bool parseFreq(const String& in, uint32_t& hz) {
        String s = in;
        s.trim();
        s.replace(",", ".");
        if (s.length() == 0) return false;
        int dot = s.indexOf('.');
        String whole = dot >= 0 ? s.substring(0, dot) : s;
        String frac  = dot >= 0 ? s.substring(dot + 1) : String("");
        if (whole.length() == 0 || whole.length() > 3) return false;
        for (unsigned i = 0; i < whole.length(); i++) if (!isDigit(whole[i])) return false;
        for (unsigned i = 0; i < frac.length(); i++) if (!isDigit(frac[i])) return false;
        while (frac.length() < 6) frac += "0";
        frac = frac.substring(0, 6);
        hz = (uint32_t)whole.toInt() * 1000000UL + (uint32_t)frac.toInt();
        return hz >= 150000000UL && hz <= 960000000UL;
    }

    void radioTune(uint32_t hz, bool own) {     // czestotliwosc i SF/pasmo; CR i moc jak w profilu trackera
        radio.standby();
        radio.setFrequency((float)hz / 1000000.0f);
        if (own && lspd) {
            radio.setSpreadingFactor(7);
            radio.setBandwidth(LSPD_BW[lspd]);
        } else {
            radio.setSpreadingFactor(currentLoRaType->spreadingFactor);
            radio.setBandwidth((float)currentLoRaType->signalBandwidth / 1000.0f);
        }
        operationDone = true;                   // receivePacket() wznowi odbior na nowych ustawieniach
        transmitFlag  = true;
    }

    // wlasna czestotliwosc tylko przy otwartym ekranie VOICE; poza nim radio zawsze na LoRa APRS
    void applyRadio() {
        bool want = freqMode == 1 && active;
        if (want && (!ownActive || tunedHz != voiceHz || tunedSpd != lspd)) {
            radioTune(voiceHz, true);
            ownActive = true;
            tunedHz   = voiceHz;
            tunedSpd  = lspd;
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "VOICE", "radio na wlasnej czestotliwosci %s MHz, LoRa %s",
                       freqStr(voiceHz).c_str(), LSPD_NAMES[lspd]);
        } else if (!want && ownActive) {
            radioTune(aprsHz(), false);
            ownActive = false;
            tunedHz   = 0;
            tunedSpd  = 0xFF;
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "VOICE", "radio z powrotem na LoRa APRS %s MHz", freqStr(aprsHz()).c_str());
        }
    }

    // ------------------------------------------------------------------ pliki wiadomosci

    String fileName(uint16_t seq) {
        return "/vm_" + String(seq) + ".bin";
    }

    const size_t HDR_V1_SIZE = offsetof(FileHdr, via);    // naglowek VCM1 (60 B)

    bool readHdr(File& f, FileHdr& h) {          // VCM1 albo VCM2; po odczycie plik stoi na danych
        memset(&h, 0, sizeof(h));
        if (f.read((uint8_t*)&h, HDR_V1_SIZE) != HDR_V1_SIZE) return false;
        if (h.magic == FILE_MAGIC_V1) return true;
        if (h.magic != FILE_MAGIC) return false;
        const size_t rest = sizeof(FileHdr) - HDR_V1_SIZE;
        return f.read((uint8_t*)&h + HDR_V1_SIZE, rest) == rest;
    }

    void rewriteHdr(const VMsg& m) {            // dopisanie trasy do zapisanego pliku (VCM2: naglowek w miejscu)
        if (m.h.magic != FILE_MAGIC) return;
        File f = SPIFFS.open(fileName(m.seq), "r+");
        if (!f) return;
        f.seek(0);
        f.write((const uint8_t*)&m.h, sizeof(m.h));
        f.close();
    }

    void loadList() {
        msgs.clear();
        File root = SPIFFS.open("/");
        if (!root) return;
        File f = root.openNextFile();
        while (f) {
            String n = f.name();
            if (!n.startsWith("/")) n = "/" + n;
            if (n.startsWith("/vm_") && n.endsWith(".bin")) {
                VMsg m;
                m.seq = (uint16_t)n.substring(4, n.length() - 4).toInt();
                if (readHdr(f, m.h) && m.h.tot <= MAX_PARTS) {
                    m.frames = framesInMsg(m.h);
                    msgs.push_back(m);
                }
            }
            f.close();
            f = root.openNextFile();
        }
        root.close();
        for (size_t i = 0; i < msgs.size(); i++)        // najnowsza pierwsza
            for (size_t j = i + 1; j < msgs.size(); j++)
                if (msgs[j].seq > msgs[i].seq) std::swap(msgs[i], msgs[j]);
        while (msgs.size() > LIST_MAX) {
            SPIFFS.remove(fileName(msgs.back().seq));
            msgs.pop_back();
        }
    }

    // zapis: naglowek + czesci (tylko obecne)
    void saveMessage(FileHdr& h, const uint8_t data[][PART_MAX]) {
        uint16_t seq = cfg.nextSeq++;
        saveSettings();
        MemOut f;                                   // 23.11: zapis z kontrola rozmiaru
        h.magic = FILE_MAGIC;
        f.write((const uint8_t*)&h, sizeof(h));
        for (uint8_t k = 0; k < h.tot; k++) if (h.mask & (1UL << k)) f.write(data[k], h.len[k]);
        if (!f.saveNew(SPIFFS, fileName(seq))) {
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_ERROR, "VOICE", "zapis wiadomosci nieudany");
            return;
        }
        VMsg m;
        m.seq    = seq;
        m.h      = h;
        m.frames = framesInMsg(h);
        msgs.insert(msgs.begin(), m);
        while (msgs.size() > LIST_MAX) {
            SPIFFS.remove(fileName(msgs.back().seq));
            msgs.pop_back();
        }
        if (screen == SCR_LIST) sel = 0;
        uiDirty = true;
    }

    // plik -> jobBuf (ramki jedna za druga) + jobSilent (zgubione czesci = cisza)
    bool loadForPlay(const VMsg& m) {
        File f = SPIFFS.open(fileName(m.seq), "r");
        if (!f) return false;
        FileHdr h;
        if (!readHdr(f, h)) {
            f.close();
            return false;
        }
        int bpf = bitsPerFrame(h.mode);
        memset(jobBuf, 0, JOB_BYTES + 8);
        memset(jobSilent, 0, sizeof(jobSilent));
        uint16_t fr = 0;
        uint8_t part[PART_MAX];
        for (uint8_t k = 0; k < h.tot && fr < FRAMES_MAX; k++) {
            uint16_t nf;
            if (h.mask & (1UL << k)) {
                if (h.len[k] > PART_MAX || f.read(part, h.len[k]) != h.len[k]) break;
                nf = (uint16_t)((uint32_t)h.len[k] * 8 / bpf);
                if (fr + nf > FRAMES_MAX) nf = FRAMES_MAX - fr;
                putBits(jobBuf, (uint32_t)fr * bpf, part, (uint32_t)nf * bpf);
            } else {
                nf = (k + 1 < h.tot) ? h.fpp : 0;
                if (fr + nf > FRAMES_MAX) nf = FRAMES_MAX - fr;
                for (uint16_t i = 0; i < nf; i++) jobSilent[(fr + i) >> 3] |= (uint8_t)(1 << ((fr + i) & 7));
            }
            fr += nf;
        }
        f.close();
        jobMode        = h.mode;
        jobTotalFrames = fr;
        return fr > 0;
    }

    // ------------------------------------------------------------------ audio: sprzet

    // Pelna inicjalizacja ES7210 przed KAZDYM nagraniem. Sterownik (LilyGO/Espressif) w es7210_stop()
    // wylacza tez zasilanie par mikrofonow (rejestry 0x4B/0x4C), a es7210_start() ich nie przywraca:
    // po pierwszym nagraniu kolejne byly cisza (zgloszenie 11.11). es7210_adc_init() ustawia je od nowa.
    bool micCodecStart() {
        audio_hal_codec_config_t c = {};
        c.adc_input             = AUDIO_HAL_ADC_INPUT_ALL;
        c.codec_mode            = AUDIO_HAL_CODEC_MODE_ENCODE;
        c.i2s_iface.mode        = AUDIO_HAL_MODE_SLAVE;
        c.i2s_iface.fmt         = AUDIO_HAL_I2S_NORMAL;
        c.i2s_iface.samples     = AUDIO_HAL_16K_SAMPLES;
        c.i2s_iface.bits        = AUDIO_HAL_BIT_LENGTH_16BITS;
        esp_err_t ee = es7210_adc_init(&Wire, &c);
        if (ee != ESP_OK) {
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_ERROR, "VOICE", "mikrofon: ES7210 (I2C 0x40) nie odpowiada, blad %d", (int)ee);
            return false;
        }
        es7210_adc_config_i2s(c.codec_mode, &c.i2s_iface);
        // 0: SDOUT1 = MIC1 (L) / MIC2 (P). 1: test TDM DSP-A, MIC1..MIC4 (TDM I2S 11.11: 2 proby bez czystych danych)
        es7210_set_out_mode(micMode ? 1 : 0);
        es7210Ready = true;
        es7210_adc_set_gain((es7210_input_mics_t)(ES7210_INPUT_MIC1 | ES7210_INPUT_MIC2 | ES7210_INPUT_MIC3 | ES7210_INPUT_MIC4),
                            MIC_GAIN_TAB[cfg.mic]);
        es7210_adc_ctrl_state(AUDIO_HAL_CODEC_MODE_ENCODE, AUDIO_HAL_CTRL_START);
        return true;
    }

    void micCodecStop() {
        if (es7210Ready) es7210_adc_ctrl_state(AUDIO_HAL_CODEC_MODE_ENCODE, AUDIO_HAL_CTRL_STOP);
    }

    // ES7210 w TDM (DSP-B, 11.11 rozszyfrowane z surowych ramek): 4 kanaly po 18 bitow jeden za drugim od impulsu ramki
    // (72 bity). Mikrofony T-Decka: wejscie 1 i wejscie 3 (to drugie w zwyklym trybie idzie na SDOUT2, ktorego ESP32
    // nie ma - dlatego "MIC2" zawsze milczal). Ramka ESP32 musi miec >= 72 bity: 8 szczelin po 16 bit = 128 bit
    // (przy 64 bitach ramka ES7210 sie nie miescila i rozjezdzala - 11.11). Dekodujemy pierwsze 72 bity.
    const int MIC_MAX = 4;
    const int TDM_SLOTS = 8;

    int micChannels() {
        return micMode ? 4 : 2;
    }

    bool micI2sStart() {                        // 2 kanaly x 16 bit (jak przyklad LilyGO) albo test: TDM DSP-A 4 x 16 bit
        i2s_config_t c = {};
        c.mode                  = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX);
        c.sample_rate           = 16000;
        c.bits_per_sample       = I2S_BITS_PER_SAMPLE_16BIT;
        c.channel_format        = micMode ? I2S_CHANNEL_FMT_MULTIPLE : I2S_CHANNEL_FMT_ALL_LEFT;
        c.communication_format  = micMode ? I2S_COMM_FORMAT_STAND_PCM_SHORT : I2S_COMM_FORMAT_STAND_I2S;
        c.intr_alloc_flags      = ESP_INTR_FLAG_LEVEL1;
        c.dma_buf_count         = micMode ? 12 : 10;      // 2 kanaly: 10 x 256 ramek = 160 ms
        c.dma_buf_len           = micMode ? 64 : 256;     // TDM 8 szczelin: 12 x 64 ramek x 16 B = 12 KB (48 ms)
        c.use_apll              = false;
        c.tx_desc_auto_clear    = true;
        c.mclk_multiple         = I2S_MCLK_MULTIPLE_256;
        c.bits_per_chan         = I2S_BITS_PER_CHAN_16BIT;
        c.chan_mask             = (i2s_channel_t)(I2S_TDM_ACTIVE_CH0 | I2S_TDM_ACTIVE_CH1);
        if (micMode) {
            c.chan_mask         = (i2s_channel_t)(I2S_TDM_ACTIVE_CH0 | I2S_TDM_ACTIVE_CH1 | I2S_TDM_ACTIVE_CH2 | I2S_TDM_ACTIVE_CH3 |
                                                  I2S_TDM_ACTIVE_CH4 | I2S_TDM_ACTIVE_CH5 | I2S_TDM_ACTIVE_CH6 | I2S_TDM_ACTIVE_CH7);
            c.total_chan        = TDM_SLOTS;
        }
        esp_err_t ie = i2s_driver_install(MIC_I2S_PORT, &c, 0, nullptr);
        if (ie != ESP_OK) {                     // 14.11: przyczyna bledu nagrania w logu
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_ERROR, "VOICE", "mikrofon: i2s_driver_install blad %d (%s), RAM %u, blok %u",
                       (int)ie, esp_err_to_name(ie), (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMaxAllocHeap());
            return false;
        }
        i2s_pin_config_t p = {};
        p.mck_io_num    = BOARD_ES7210_MCLK;
        p.bck_io_num    = BOARD_ES7210_SCK;
        p.ws_io_num     = BOARD_ES7210_LRCK;
        p.data_in_num   = BOARD_ES7210_DIN;
        p.data_out_num  = I2S_PIN_NO_CHANGE;
        if (i2s_set_pin(MIC_I2S_PORT, &p) != ESP_OK) {
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_ERROR, "VOICE", "mikrofon: i2s_set_pin blad");
            i2s_driver_uninstall(MIC_I2S_PORT);
            return false;
        }
        i2s_zero_dma_buffer(MIC_I2S_PORT);
        return true;
    }

    // FIR dolnoprzepustowy przed 16 -> 8 kHz (31 wspolczynnikow, okno Hamminga, 3,4 kHz). Wczesniej
    // srednia z par probek: tony 4-8 kHz "odbijaly sie" w pasmo mowy, a Codec2 jest na to bardzo wrazliwy.
    const int   FIR_N = 31;
    float       firC[FIR_N];
    bool        firReady = false;

    void firInit() {
        if (firReady) return;
        const float fc = 3400.0f / 16000.0f;
        float sum = 0;
        for (int n = 0; n < FIR_N; n++) {
            int m = n - (FIR_N - 1) / 2;
            float h = (m == 0) ? 2.0f * fc : sinf(2.0f * (float)PI * fc * m) / ((float)PI * m);
            h *= 0.54f - 0.46f * cosf(2.0f * (float)PI * n / (FIR_N - 1));
            firC[n] = h;
            sum += h;
        }
        for (int n = 0; n < FIR_N; n++) firC[n] /= sum;
        firReady = true;
    }

    // Glosnik na 16 kHz: kazda probka 8 kHz -> 2 probki przez ten sam FIR 3,4 kHz (interpolacja). Na 8 kHz bez
    // filtra rekonstrukcji odbicia 4-8 kHz brzmialy szorstko i metalicznie.
    float   spkHist[FIR_N];
    int     spkPos = 0;

    float spkFir(float x) {
        spkHist[spkPos] = x;
        spkPos = (spkPos + 1) % FIR_N;
        float acc = 0;
        for (int n = 0; n < FIR_N; n++) acc += firC[n] * spkHist[(spkPos + n) % FIR_N];
        return acc;
    }

    // 19.11 ogranicznik z wyprzedzeniem 2 ms zamiast kolana (24000, 1:4 i obciecie 32000): przy glosnosci 10 kolano
    // znieksztalcalo szczyty mowy z dekodera nieliniowo do -19 dB (11 %), ogranicznik -36 dB (1,5 %) przy tej samej
    // glosnosci w pasmie glosnika (model w Pythonie, nagrania z T-Decka). Wzmocnienie zmienia sie plynnie (w dol
    // ~0,5 ms przed szczytem, w gore ~40 ms), wiec ksztalt fali zostaje.
    const int   LIM_L = 32;                 // 2 ms przy 16 kHz
    const float LIM_T = 28000.0f;
    float       limDl[LIM_L + 1];
    int         limP    = 0;
    float       limG    = 1.0f;
    float       limGMin = 1.0f;             // do logu: najwieksza redukcja
    uint32_t    limCnt  = 0;                // probki z redukcja > 1 dB

    void limReset() {
        memset(limDl, 0, sizeof(limDl));
        limP    = 0;
        limG    = 1.0f;
        limGMin = 1.0f;
        limCnt  = 0;
    }

    inline float limRun(float y) {
        limDl[limP] = y;
        float amax = 0.0f;
        for (int k = 0; k <= LIM_L; k++) {
            const float a = fabsf(limDl[k]);
            if (a > amax) amax = a;
        }
        const float need = (amax > LIM_T) ? LIM_T / amax : 1.0f;
        limG += (need - limG) * (need < limG ? 0.25f : 0.0015f);
        if (limG < limGMin) limGMin = limG;
        if (limG < 0.891f) limCnt++;
        if (++limP > LIM_L) limP = 0;
        float o = limDl[limP] * limG;      // najstarsza probka w linii (opoznienie LIM_L)
        if (o > 32000.0f) o = 32000.0f;
        else if (o < -32000.0f) o = -32000.0f;
        return o;
    }

    bool spkStart() {
        firInit();
        memset(spkHist, 0, sizeof(spkHist));
        spkPos = 0;
        limReset();
        i2s_config_t c = {};
        c.mode                  = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX);
        c.sample_rate           = 16000;
        c.bits_per_sample       = I2S_BITS_PER_SAMPLE_16BIT;
        c.channel_format        = I2S_CHANNEL_FMT_RIGHT_LEFT;
        c.communication_format  = I2S_COMM_FORMAT_STAND_I2S;
        c.intr_alloc_flags      = 0;
        c.dma_buf_count         = 6;
        c.dma_buf_len           = 256;
        c.use_apll              = false;
        c.tx_desc_auto_clear    = true;
        NOTIFICATION_Utils::speakerWaitFree(600);      // sygnal trackera dogrywa sie przed glosem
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
        return true;
    }

    // wejscie 8 kHz, wyjscie 16 kHz stereo; gainEnd >= 0: wzmocnienie plynnie od gain do gainEnd w ramce
    // (w dol w 4 ms, w gore przez cala ramke - bez trzaskow przy zmianie)
    void spkWriteMono(const int16_t* pcm, int n, float gain, float gainEnd = -1.0f) {
        static int16_t* const st = (int16_t*)psAlloc(sizeof(int16_t) * 4 * 320);     // 22.11: PSRAM
        if (n > 320) n = 320;
        if (gainEnd < 0.0f) gainEnd = gain;
        for (int i = 0; i < n; i++) {
            float t = (gainEnd < gain) ? fminf(1.0f, (float)(i + 1) / 32.0f) : (float)(i + 1) / n;
            float in = pcm[i] * (gain + (gainEnd - gain) * t) * 2.0f;   // co druga probka zero: x2 = ten sam poziom
            for (int k = 0; k < 2; k++) {
                const int16_t o = (int16_t)limRun(spkFir(k == 0 ? in : 0.0f));
                st[4 * i + 2 * k] = o;
                st[4 * i + 2 * k + 1] = o;
            }
        }
        size_t w = 0;
        i2s_write(SPK_I2S_PORT, st, (size_t)n * 8, &w, portMAX_DELAY);
    }

    // Odsluch (11.11 "dzwiek odtwarzany jest cichy"): mowa z dekodera ma RMS ~1000-1500 przy szczytach ~7000,
    // a sygnal pikania jest pelnoskalowy - mowa wychodzila ~20 dB ciszej. Wyrownanie: poziom mowy do celu
    // zaleznego od glosnosci (6 = RMS 7800, ok. -12 dBFS), szczyty do miekkiego ogranicznika w spkWriteMono,
    // cisza i szum tla (20 dB ponizej mowy) bez podbijania.
    struct PlayAgc {
        float g, target, lvl, peakCap, gate;
        float hb0, hb1, hb2, ha1, ha2, hz1, hz2;    // 19.11: gornoprzepustowy 200 Hz przed glosnikiem
        bool prevQuiet;
        void begin(uint8_t vol) {
            gate = 1.0f;
            prevQuiet = false;
            target = 1300.0f * vol;
            // 19.11: szczyty do 2x progu ogranicznika z wyprzedzeniem (najwyzej ~6 dB redukcji, bez znieksztalcen);
            // wczesniej 37000 * glosnosc / 6 w kolano 24000 = przesterowanie przy glosnosci > 6
            peakCap = 2.0f * LIM_T;
            g = target / 1500.0f;
            if (g > 12.0f) g = 12.0f;
            lvl = 0.0f;
            // Butterworth 2. rzedu 200 Hz przy 8 kHz: glosniczek T-Decka basu i tak nie odda, a ton podstawowy
            // glosu (~100-130 Hz) zabieral zapas wysterowania (szczyty) - po wycieciu ta sama glosnosc w pasmie
            // glosnika przy mniejszych szczytach
            const float w = 2.0f * (float)PI * 200.0f / 8000.0f, c = cosf(w), al = sinf(w) / (2.0f * 0.7071f), a0 = 1.0f + al;
            hb0 = (1.0f + c) / 2.0f / a0;
            hb1 = -(1.0f + c) / a0;
            hb2 = hb0;
            ha1 = -2.0f * c / a0;
            ha2 = (1.0f - al) / a0;
            hz1 = hz2 = 0.0f;
        }
        // quiet: ramka 700C na najnizszym poziomie energii (indeks 0 = przerwa). Kodek gra tam szum ~26 dB pod
        // mowa (mikrofon ma 37 dB odstepu); druga taka ramka z rzedu -20 dB (zrzuty 11.11: mowa nigdy na 0).
        void write(const int16_t* x0, int n, bool quiet = false) {
            static int16_t xh[320];
            if (n > 320) n = 320;
            for (int i = 0; i < n; i++) {           // gornoprzepustowy (DF2T)
                const float v = x0[i];
                const float o = hb0 * v + hz1;
                hz1 = hb1 * v - ha1 * o + hz2;
                hz2 = hb2 * v - ha2 * o;
                xh[i] = (int16_t)fmaxf(-32767.0f, fminf(32767.0f, o));
            }
            const int16_t* x = xh;
            float s = 0.0f;
            int pk = 0;
            for (int i = 0; i < n; i++) {
                s += (float)x[i] * x[i];
                int a = abs(x[i]);
                if (a > pk) pk = a;
            }
            float r = sqrtf(s / n);
            lvl = (r > lvl) ? r : lvl * 0.99f;
            float gPrev = g;
            if (!quiet && r > 120.0f && r > lvl * 0.1f) {
                float want = target / r;
                if (pk > 0 && want > peakCap / pk) want = peakCap / pk;
                if (want > 12.0f) want = 12.0f;
                if (want < 0.5f) want = 0.5f;
                g = (want < g) ? want : g + (want - g) * 0.15f;     // w dol od razu, w gore ~0,25 s
            }
            float gt = (quiet && prevQuiet) ? 0.1f : 1.0f;
            prevQuiet = quiet;
            const int16_t* src = x;
            static int16_t tmp[320];
            if (gt != 1.0f || gate != 1.0f) {
                if (n > 320) n = 320;
                for (int i = 0; i < n; i++) {
                    float t = fminf(1.0f, (float)(i + 1) / 32.0f);     // 4 ms
                    tmp[i] = (int16_t)(x[i] * (gate + (gt - gate) * t));
                }
                src = tmp;
            }
            gate = gt;
            spkWriteMono(src, n, gPrev, g);
        }
    };

    void spkFinish() {
        int16_t z[320] = {0};
        spkWriteMono(z, 320, 1.0f);
        spkWriteMono(z, 320, 1.0f);
        vTaskDelay(pdMS_TO_TICKS(120));
        i2s_driver_uninstall(SPK_I2S_PORT);
    }

    // ------------------------------------------------------------------ audio: zadania


    struct MicChain {                           // jeden kanal: FIR + decymacja + gornoprzepustowy 150 Hz
        float   hist[FIR_N];
        int     pos;
        float   b0, b1, b2, a1, a2, x1, x2, y1, y2;
        float   rmsMin;                         // najcichsza ramka (tlo)
        float   rmsMax;                         // najglosniejsza ramka (mowa)
        double  rmsSum;
        uint16_t n;
        void init() {
            memset(hist, 0, sizeof(hist));
            pos = 0;
            const float w = 2.0f * (float)PI * 150.0f / 8000.0f, c = cosf(w), sn = sinf(w), al = sn / (2.0f * 0.7071f);
            const float a0 = 1.0f + al;
            b0 = (1.0f + c) / 2.0f / a0;
            b1 = -(1.0f + c) / a0;
            b2 = (1.0f + c) / 2.0f / a0;
            a1 = -2.0f * c / a0;
            a2 = (1.0f - al) / a0;
            x1 = x2 = y1 = y2 = 0;
            rmsMin = -1;
            rmsMax = 0;
            rmsSum = 0;
            n = 0;
        }
        void push(float x) {
            hist[pos] = x;
            pos = (pos + 1) % FIR_N;
        }
        float out() {                           // po dwoch push(): jedna probka 8 kHz
            float acc = 0;
            for (int n = 0; n < FIR_N; n++) acc += firC[n] * hist[(pos + n) % FIR_N];
            float y = b0 * acc + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
            x2 = x1;
            x1 = acc;
            y2 = y1;
            y1 = y;
            return y;
        }
        void stat(float rms) {
            if (rmsMin < 0 || rms < rmsMin) rmsMin = rms;
            if (rms > rmsMax) rmsMax = rms;
            rmsSum += rms;
            n++;
        }
    };

    // Ramka TDM 128 b: A = bity 0..63, B = 64..127 (MSB pierwszy). Zwraca bity [pos, pos+len), len <= 32.
    uint32_t tdmBits(uint64_t A, uint64_t B, int pos, int len) {
        if (pos + len <= 64) return (uint32_t)((A >> (64 - pos - len)) & ((1ULL << len) - 1));
        if (pos >= 64) return (uint32_t)((B >> (128 - pos - len)) & ((1ULL << len) - 1));
        const int la = 64 - pos, lb = len - la;
        return (uint32_t)(((A & ((1ULL << la) - 1)) << lb) | (B >> (64 - lb)));
    }

    // ES7210 (TDM) nadaje 4 kanaly po W bitow (W z rejestru 0x11: 16/18/20/24/32; 11.11 SP9TKN-6 = 18, SP9TKN-8 = 24
    // przy tym samym zapisie) i powtarza je od bitu 4W. Przy W <= 24 kopia miesci sie w ramce i zdradza W.
    const uint8_t TDM_WIDTHS[4] = {16, 18, 20, 24};

    bool tdmCopyOk(uint64_t A, uint64_t B, int w) {
        const int L = 4 * w, n = 128 - L;                // tyle bitow kopii miesci sie w ramce
        for (int p = 0; p < n; p += 32) {
            const int len = (n - p) < 32 ? (n - p) : 32;
            if (tdmBits(A, B, p, len) != tdmBits(A, B, L + p, len)) return false;
        }
        return true;
    }

    int tdmIdx(int w) {
        for (int k = 0; k < 4; k++) if (TDM_WIDTHS[k] == w) return k;
        return -1;                                      // 32 bit: bez kopii
    }

    void recordJob() {
        struct CODEC2* c2 = codec2_create(codec2ModeOf(jobMode));
        if (!c2) {
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_ERROR, "VOICE", "codec2_create: brak pamieci (RAM %u, blok %u)",
                       (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMaxAllocHeap());
            jobFailed = true;
            return;
        }
        if (jobMode == MODE_700C && eq700) codec2_700c_eq(c2, true);    // korektor 700C (w bibliotece domyslnie wylaczony)
        // odporny ton/dzwiecznosc (11.11): koder 700C bral ton tylko z ostatnich 10 ms ramki 40 ms; na glosie
        // ~115 Hz bledy oktawowe (burczenie 50-75 Hz) i skoki tonu. Pakiety te same - stary dekoder gra to samo.
        if (jobMode == MODE_700C) codec2_700c_robust_pitch(c2, true);
        const int bpf = codec2_bits_per_frame(c2);
        const int spf = codec2_samples_per_frame(c2);           // 320 (40 ms) albo 160 (20 ms)
        if (!micI2sStart()) {
            codec2_destroy(c2);
            jobFailed = true;
            return;
        }
        // ES7210 konfigurowany dopiero przy pracujacych zegarach I2S (MCLK/BCLK/LRCK): wczesniej (konfiguracja
        // przed startem I2S) ramka TDM lapala sie losowo - przy kazdym nagraniu inne szczeliny byly zepsute (11.11).
        vTaskDelay(pdMS_TO_TICKS(20));
        if (!micCodecStart()) {
            i2s_driver_uninstall(MIC_I2S_PORT);
            codec2_destroy(c2);
            jobFailed = true;
            return;
        }
        firInit();
        if (localTest) {                        // test porownawczy: ile sie zmiesci; zadanie i kodek juz zajete,
            size_t freeB = ESP.getFreeHeap();   // a porownanie zajmie potem tyle samo (to zadanie zwolni swoje)
            size_t blk   = ESP.getMaxAllocHeap();
            long room = (long)freeB - 20L * 1024;
            if (room > (long)blk - 512) room = (long)blk - 512;
            if (room > 5L * 8000) room = 5L * 8000;
            room = (room / 4000) * 4000;        // pelne pol sekundy
            if (room >= 8000) {
                testMu = (uint8_t*)malloc((size_t)room);
                if (testMu) {
                    testCap = (uint32_t)room;
                    uint16_t capFrames = (uint16_t)(testCap / spf);
                    if (capFrames < jobMaxFrames) jobMaxFrames = capFrames;    // test konczy sie sam, gdy bufor pelny
                }
            }
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "VOICE", "test: bufor %.1f s (wolne %u B, najwiekszy blok %u B)",
                       testCap / 8000.0f, (unsigned)freeB, (unsigned)blk);
        }
        const int nch = micChannels();
        const int nslots = micMode ? TDM_SLOTS : 2;
        static int16_t* const raw = (int16_t*)psAlloc(sizeof(int16_t) * TDM_SLOTS * 320);   // pol ramki 40 ms (PSRAM)
        static int16_t (*const tdm)[320] = (int16_t(*)[320])psAlloc(sizeof(int16_t) * 4 * 320);   // TDM 1..4 (PSRAM)
        static float ym[320];
        int16_t pcm[320];
        uint8_t bits[8];
        size_t got = 0;
        // kontrola: 8 odczytow po 320 ramek stereo = 160 ms
        uint32_t t0 = millis();
        for (int r = 0; r < 8 && !jobStop; r++) i2s_read(MIC_I2S_PORT, raw, 640 * 2, &got, portMAX_DELAY);
        uint32_t preMs = millis() - t0;
        // TDM: ES7210 nadaje 4 kanaly po 18 bitow (ramka 72 b, SP9TKN-6) albo po 24 bity (96 b, SP9TKN-8) - 11.11.
        // W ramce 128 b po swoich danych powtarza je od poczatku: kopia od bitu 72 albo 96 zdradza dlugosc slowa.
        int tdmW = 18;                          // poczatkowo; dlugosc slowa rozstrzyga kazda ramka w nagraniu
        char wordInfo[96] = "";
        // Schemat T-Decka: cztery miejsca na mikrofony MSM381 (MIC1..MIC4 ES7210). Bez TDM do ESP32 dochodzil tylko
        // SDOUT1 = MIC1/MIC2. Teraz wszystkie 4; do nagrania suma kanalow, na ktorych jest mowa.
        static MicChain chain[MIC_MAX];
        for (int c = 0; c < MIC_MAX; c++) chain[c].init();
        uint32_t dspMax = 0, encMax = 0;
        double dspSum = 0, encSum = 0;
        uint32_t recStartMs = millis();
        // Pojedyncze przeklamane probki (zrzut 11.11: szpilki do pelnej skali w rytmie odswiezania ekranu): odskok
        // od obu zgodnych sasiadow -> srednia sasiadow, z opoznieniem 1 probki, osobno na kazdym kanale.
        int dP2[MIC_MAX] = {0}, dP1[MIC_MAX] = {0}, rawPeak[MIC_MAX] = {0};
        uint32_t fixCnt[MIC_MAX] = {0};
        uint32_t tdmBad = 0;                    // ramki TDM niezgodne z kopia (odrzucone)
        uint32_t onlyW[4] = {0, 0, 0, 0};       // ramki rozstrzygajace dlugosc slowa 16/18/20/24 bit
        uint32_t noneW = 0, noCopyRun = 0;      // ramki bez zadnej pasujacej kopii (32 bit albo uszkodzone)
        int16_t tdmLast[4] = {0, 0, 0, 0};
        float lt[MIC_MAX] = {0};                 // dlugi poziom mowy na kanale: ktore wejscia maja mikrofon
        uint8_t useMask = 0;
        float agc = 16.0f;                      // mikrofon T-Decka jest cichy: mowa ~-38 dBFS przy 36 dB (zrzut 11.11)
        // Start ES7210 (pelna inicjalizacja przed kazdym nagraniem): przez ~0,2 s ton ~2,7 kHz i trzaski na poziomie
        // mowy (zrzuty testu 11.11) - kodek rozmazywal je na sasiednie ramki. Poczatek wyciszony, bez nauki AGC.
        const uint32_t warmFrames = (240 + frameMs(jobMode) - 1) / frameMs(jobMode);
        // Tlo (najcichsze ramki przed AGC): szybko w dol, w gore ~2 dB/s. AGC uczy sie tylko na ramkach >= 12 dB
        // nad tlem - wczesniej prog 6 przy tle mikrofonu 5-23 (TKN-8) podbijal szum w przerwach do x64 (11.11).
        float noiseFloor = 0.0f;
        double outSum = 0;
        int outPeak = 0;
        while (!jobStop && jobFrames < jobMaxFrames) {
            uint32_t dspPre = 0;
            // aktywne mikrofony (wg poprzednich ramek): kanaly z dlugim poziomem mowy >= 1/4 najglosniejszego
            float ltMax = 0;
            for (int c = 0; c < nch; c++) if (lt[c] > ltMax && !(jobFrames > 5 && chain[c].rmsMin > 500.0f)) ltMax = lt[c];
            uint8_t use = 0;
            for (int c = 0; c < nch; c++) {                      // kanaly z mowa (>= 1/4 najglosniejszego)
                bool junk = jobFrames > 5 && chain[c].rmsMin > 500.0f;
                if (!junk && (ltMax <= 0.0f || lt[c] >= 0.25f * ltMax)) use |= (uint8_t)(1 << c);
            }
            useMask |= use;
            memset(ym, 0, sizeof(ym));
            float rc[MIC_MAX] = {0};
            double sc[MIC_MAX] = {0};
            const int chunks = (2 * spf) / 320;                 // 2 polowki dla ramek 40 ms, 1 dla 20 ms
            const bool capSlots = testRaw && testMu && nch == 4 && jobFrames >= 12 && testLen + 2 * (uint32_t)spf <= testCap;
            uint32_t tp = 0;
            for (int k = 0; k < chunks; k++) {
              i2s_read(MIC_I2S_PORT, raw, (size_t)nslots * 320 * 2, &got, portMAX_DELAY);
              tp = micros();
              if (micMode) {                                  // TDM: 4 kanaly, slowo 16/18/20/24/32 bit (rozpoznawane)
                  for (int j = 0; j < 320; j++) {
                      const uint16_t* wd = (const uint16_t*)&raw[TDM_SLOTS * j];
                      const uint64_t A = ((uint64_t)wd[0] << 48) | ((uint64_t)wd[1] << 32) | ((uint64_t)wd[2] << 16) | wd[3];
                      const uint64_t B = ((uint64_t)wd[4] << 48) | ((uint64_t)wd[5] << 32) | ((uint64_t)wd[6] << 16) | wd[7];
                      uint8_t m = 0;
                      for (int k2 = 0; k2 < 4; k2++) if (tdmCopyOk(A, B, TDM_WIDTHS[k2])) m |= (uint8_t)(1 << k2);
                      if (m && !(m & (m - 1))) {              // pasuje dokladnie jedna dlugosc: to ona
                          const int k2 = __builtin_ctz(m);
                          tdmW = TDM_WIDTHS[k2];
                          onlyW[k2]++;
                          noCopyRun = 0;
                      } else if (m == 0) {                    // zadna kopia: dluzej przy mowie = slowo 32 bit
                          noneW++;
                          if (++noCopyRun > 400) tdmW = 32;
                      } else {
                          noCopyRun = 0;                      // kilka pasuje (cisza, same 0/1): bez zmian
                      }
                      const int ki = tdmIdx(tdmW);
                      const bool ok = (ki < 0) ? true : ((m >> ki) & 1);
                      if (!ok) {
                          tdmBad++;
                          for (int c = 0; c < 4; c++) tdm[c][j] = j ? tdm[c][j - 1] : tdmLast[c];
                          continue;
                      }
                      for (int c = 0; c < 4; c++) {
                          int32_t f = (int32_t)tdmBits(A, B, c * tdmW, tdmW);
                          if (tdmW < 32 && (f & (1 << (tdmW - 1)))) f -= (1 << tdmW);    // znak
                          tdm[c][j] = (int16_t)(f >> (tdmW - 16));                     // -> 16 bit
                      }
                  }
                  for (int c = 0; c < 4; c++) tdmLast[c] = tdm[c][319];
              }
              if (jobFrames == 10 && k == 0) {                // raz: surowe probki dwoch ramek 16 kHz do logu
                  snprintf(wordInfo, sizeof(wordInfo), "%04X %04X %04X %04X %04X %04X %04X %04X",
                           (unsigned)(uint16_t)raw[0], (unsigned)(uint16_t)raw[1], (unsigned)(uint16_t)raw[2], (unsigned)(uint16_t)raw[3],
                           (unsigned)(uint16_t)raw[4], (unsigned)(uint16_t)raw[5], (unsigned)(uint16_t)raw[6], (unsigned)(uint16_t)raw[7]);
              }
              for (int c = 0; c < nch; c++) {
                for (int j = 0; j < 320; j++) {
                    const int i = k * 320 + j;
                    int xs = micMode ? tdm[c][j] : raw[nslots * j + c];
                    int ax = abs(xs);
                    if (ax > rawPeak[c]) rawPeak[c] = ax;
                    int avg = (dP2[c] + xs) / 2;
                    if (abs(dP1[c] - avg) > 16000 && abs(dP2[c] - xs) < 8000) {    // mowa tak nie skacze, bit znaku tak
                        fixCnt[c]++;
                        dP1[c] = avg;
                    }
                    chain[c].push((float)dP1[c]);
                    dP2[c] = dP1[c];
                    dP1[c] = xs;
                    if (i & 1) {                                // co druga probka 16 kHz: probka 8 kHz
                        float v = chain[c].out();
                        if (use & (1 << c)) ym[i >> 1] += v;
                        if (capSlots && (c == 0 || c == 3)) {   // test TDM: szczeliny 1 i 4 (dwa mikrofony) osobno, x16
                            float q = v * 16.0f;
                            if (q > 32000.0f) q = 32000.0f;
                            if (q < -32000.0f) q = -32000.0f;
                            testMu[testLen + 2 * (uint32_t)(i >> 1) + (c == 0 ? 0 : 1)] = linToMu((int16_t)q);
                        }
                        sc[c] += (double)v * v;
                    }
                }
              }
              if (k + 1 < chunks) dspPre += micros() - tp;      // czas obrobki pierwszej polowki (bez czekania na dane)
            }
            if (capSlots) testLen = testLen + 2 * (uint32_t)spf;
            for (int c = 0; c < nch; c++) {
                rc[c] = sqrtf((float)(sc[c] / spf));
                if (jobFrames >= warmFrames) chain[c].stat(rc[c]);  // poczatek: rozbieg filtrow i start ES7210
            }
            float rmax = 0;                                     // dlugi poziom tylko z ramek z mowa
            for (int c = 0; c < nch; c++) if (rc[c] > rmax) rmax = rc[c];
            if (rmax > 6.0f && jobFrames >= warmFrames) for (int c = 0; c < nch; c++) lt[c] = lt[c] * 0.95f + rc[c] * 0.05f;
            double sm = 0;
            for (int i = 0; i < spf; i++) sm += (double)ym[i] * ym[i];
            const float* y = ym;
            float rms = sqrtf((float)(sm / spf));
            if (jobFrames >= warmFrames) {
                if (noiseFloor <= 0.0f || rms < noiseFloor) noiseFloor = rms;
                else noiseFloor *= 1.01f;
            }
            // Wzmocnienie: srednio ~1500, ale szczyt ramki nigdy ponad 24000 (wczesniej 2500 i ogranicznik od 22000:
            // glosniejsze sylaby byly sciskane = trzaski). Zmiana plynnie w obrebie ramki, nie skokiem co 40 ms.
            float yPeak = 0;
            for (int i = 0; i < spf; i++) {
                float a = fabsf(y[i]);
                if (a > yPeak) yPeak = a;
            }
            const float agcPrev = agc;
            // Szum wlasny ~1-2, mowa ~20-90 (zrzut 11.11): prog 6 i wzmocnienie do x64 (36 dB). Wczesniej prog 40
            // i maks x8 - wiekszosc mowy w ogole nie ruszala wzmocnienia i nagranie bylo bardzo ciche.
            if (rms > 6.0f && rms > 4.0f * noiseFloor && jobFrames >= warmFrames) {   // w ciszy i szumie bez zmian
                float want = 1500.0f / rms;
                if (yPeak > 1.0f && want > 24000.0f / yPeak) want = 24000.0f / yPeak;
                if (want > 64.0f) want = 64.0f;
                if (want < 0.3f) want = 0.3f;
                agc = (want < agc) ? want : agc * 0.9f + want * 0.1f;     // w dol od razu, w gore w ~0,4 s
            }
            int peak = 0;
            for (int i = 0; i < spf; i++) {
                float t = (agc < agcPrev) ? fminf(1.0f, (float)(i + 1) / 32.0f) : (float)(i + 1) / spf;   // w dol 4 ms, w gore cala ramka
                float v = y[i] * (agcPrev + (agc - agcPrev) * t);
                float a = fabsf(v);
                if (a > 26000.0f) a = 26000.0f + (a - 26000.0f) * 0.2f;    // awaryjnie, normalnie nieaktywne
                if (a > 31000.0f) a = 31000.0f;
                v = (v < 0) ? -a : a;
                pcm[i] = (int16_t)v;
                if ((int)a > peak) peak = (int)a;
                outSum += (double)v * v;
            }
            if (jobFrames < warmFrames) {                       // start przetwornika: cisza
                memset(pcm, 0, sizeof(pcm));
                peak = 0;
            }
            if (peak > outPeak) outPeak = peak;
            if (!testRaw && testMu && testLen + spf <= testCap) {   // test porownawczy: zachowaj to, co idzie do kodeka
                for (int i = 0; i < spf; i++) testMu[testLen + i] = linToMu(pcm[i]);
                testLen = testLen + spf;
            }
            uint32_t te = micros();
            codec2_encode(c2, bits, pcm);
            uint32_t tEnd = micros();
            uint32_t dDsp = dspPre + (te - tp), dEnc = tEnd - te;
            dspSum += dDsp;
            encSum += dEnc;
            if (dDsp > dspMax) dspMax = dDsp;
            if (dEnc > encMax) encMax = dEnc;
            putBits(jobBuf, (uint32_t)jobFrames * bpf, bits, (uint32_t)bpf);
            jobFrames = jobFrames + 1;
            if ((jobFrames % 25) == 0) vTaskDelay(1);          // raz na sekunde oddaj rdzen (watchdog zadania IDLE)
            int lv = peak * 100 / 30000;
            jobLevel = (uint8_t)(lv > 100 ? 100 : lv);
        }
        i2s_driver_uninstall(MIC_I2S_PORT);
        codec2_destroy(c2);
        if (nch >= 4) snprintf(micInfo, sizeof(micInfo), "TDM mowa MIC1 %.0f MIC2 %.0f MIC3 %.0f MIC4 %.0f",
                               chain[0].rmsMax, chain[1].rmsMax, chain[2].rmsMax, chain[3].rmsMax);
        else snprintf(micInfo, sizeof(micInfo), "mowa MIC1 %.0f MIC2 %.0f", chain[0].rmsMax, chain[1].rmsMax);
        uint32_t recMs = millis() - recStartMs;
        uint32_t audioMs = (uint32_t)jobFrames * frameMs(jobMode);
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "VOICE", "%d kanaly (8 odczytow %u ms, ma byc %d, probki %s): %s; dlugi poziom %.0f/%.0f/%.0f/%.0f; tlo %.0f/%.0f/%.0f/%.0f; uzyte %s%s%s%s",
                   nch, (unsigned)preMs, micMode ? 40 : 160, wordInfo, micInfo, lt[0], lt[1], lt[2], lt[3],
                   chain[0].rmsMin, chain[1].rmsMin, chain[2].rmsMin, chain[3].rmsMin,
                   (useMask & 1) ? "MIC1 " : "", (useMask & 2) ? "MIC2 " : "", (useMask & 4) ? "MIC3 " : "", (useMask & 8) ? "MIC4" : "");
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "VOICE", "surowe szczyty %d/%d/%d/%d, naprawione %u/%u/%u/%u; TDM slowo %d bit (ramki 16/18/20/24 bit: %u/%u/%u/%u, bez kopii %u), odrzucone %u z %u",
                   rawPeak[0], rawPeak[1], rawPeak[2], rawPeak[3],
                   (unsigned)fixCnt[0], (unsigned)fixCnt[1], (unsigned)fixCnt[2], (unsigned)fixCnt[3],
                   tdmW, (unsigned)onlyW[0], (unsigned)onlyW[1], (unsigned)onlyW[2], (unsigned)onlyW[3], (unsigned)noneW,
                   (unsigned)tdmBad, (unsigned)jobFrames * 2 * spf);
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "VOICE", "CPU %u MHz, ramka %u ms: filtr sr %.1f maks %.1f ms, kodek sr %.1f maks %.1f ms; dzwiek %u ms w %u ms (zgubione ~%d ms)",
                   (unsigned)getCpuFrequencyMhz(), (unsigned)frameMs(jobMode),
                   jobFrames ? dspSum / jobFrames / 1000.0 : 0.0, dspMax / 1000.0,
                   jobFrames ? encSum / jobFrames / 1000.0 : 0.0, encMax / 1000.0,
                   (unsigned)audioMs, (unsigned)recMs, (int)recMs - (int)audioMs);
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "VOICE", "do kodeka: RMS %.0f, szczyt %d, wzmocnienie na koniec %.1f, tlo przed AGC %.1f",
                   jobFrames ? sqrt(outSum / ((double)jobFrames * spf)) : 0.0, outPeak, agc, noiseFloor);
    }

    // 19.11 WYGLADZANIE TONU 700C PO STRONIE ODBIORNIKA: cala wiadomosc jest w pamieci, wiec dekoder widzi sasiednie
    // ramki. Wiadomosci z eteru (tez od starszego firmware) mialy 6-12 skokow o oktawe na 9 s (np. 137-387-124 Hz) =
    // pisk/skrzek. Pojedyncza ramka dzwieczna >= pol oktawy (10 krokow) od zgodnych sasiadow (<= 4 kroki miedzy soba)
    // dostaje ich ton; na poczatku/koncu odcinka dzwiecznego wzgledem dwoch nastepnych/poprzednich; w oknie 5 ramek
    // mediana, gdy ramka nie ma blizniaczki. Indeks Wo 700C: 6 bitow (22..27), skala log 50-400 Hz (21 krokow =
    // oktawa), 0 = bezdzwieczna. 6 wiadomosci z T-Deckow (te same bity, PC): skoki 12 -> 1, 7 -> 2, 12 -> 2, 6 -> 3;
    // na T-Decku (#V PLAY) wygladzone te same ramki co w symulacji.
    // Straznik (po probach na 6 wiadomosciach z T-Deckow): poprawka tylko gdy PRZYBLIZA ton do mediany toru (pewne
    // ramki: dzwieczne, energia >= 3, +-12 ramek = pol sekundy) - inaczej dwie zgodne bledne ramki (340 i 299 Hz)
    // "poprawialy" dobra 81 Hz na 319. Wariant z sama mediana toru psul intonacje (wznoszenie 90 -> 133 Hz).
    uint8_t woIn[FRAMES_MAX], woOut[FRAMES_MAX], woE[FRAMES_MAX];

    uint8_t getWo700(const uint8_t* b) {
        return (uint8_t)(((b[2] & 0x03) << 4) | (b[3] >> 4));
    }

    void setWo700(uint8_t* b, uint8_t w) {
        b[2] = (uint8_t)((b[2] & 0xFC) | ((w >> 4) & 0x03));
        b[3] = (uint8_t)((b[3] & 0x0F) | ((w & 0x0F) << 4));
    }

    uint16_t smoothPitch700(uint16_t n) {
        uint8_t bits[8];
        if (n > FRAMES_MAX) n = FRAMES_MAX;
        for (uint16_t f = 0; f < n; f++) {
            if (jobSilent[f >> 3] & (1 << (f & 7))) woIn[f] = woE[f] = 0;
            else {
                getBits(jobBuf, (uint32_t)f * 28, bits, 28);
                woIn[f] = getWo700(bits);
                woE[f]  = (uint8_t)((bits[2] >> 2) & 15);
            }
            woOut[f] = woIn[f];
        }
        uint16_t fixed = 0;
        for (int i = 0; i < n; i++) {
            const int w = woIn[i];
            if (!w) continue;
            const int a = i > 0 ? woIn[i - 1] : 0, b = i + 1 < n ? woIn[i + 1] : 0;
            int o = w;
            if (a && b) {
                if (abs(a - b) <= 4 && abs(2 * w - (a + b)) >= 20) o = (a + b + 1) / 2;
                else {
                    int win[5], c = 0, near = 0;
                    for (int j = i - 2; j <= i + 2; j++) {
                        if (j < 0 || j >= n || !woIn[j]) continue;
                        win[c++] = woIn[j];
                        if (abs((int)woIn[j] - w) <= 4) near++;
                    }
                    if (c >= 4) {
                        for (int p = 1; p < c; p++)
                            for (int q = p; q > 0 && win[q - 1] > win[q]; q--) { const int t = win[q]; win[q] = win[q - 1]; win[q - 1] = t; }
                        const int med = (c & 1) ? win[c / 2] : (win[c / 2 - 1] + win[c / 2]) / 2;
                        if (abs(w - med) >= 10 && near <= 1) o = med;
                    }
                }
            } else if (b && !a) {
                const int c = i + 2 < n ? woIn[i + 2] : 0;
                if (c && abs(b - c) <= 4 && abs(w - b) >= 10) o = b;
            } else if (a && !b) {
                const int z = i >= 2 ? woIn[i - 2] : 0;
                if (z && abs(a - z) <= 4 && abs(w - a) >= 10) o = a;
            }
            if (o < 1) o = 1;
            if (o > 63) o = 63;
            if (o != w) {                       // straznik: tylko w strone toru (mediana pewnych ramek +-12)
                int tr[24], c = 0;
                for (int j = i - 12; j <= i + 12; j++) {
                    if (j < 0 || j >= n || j == i || !woIn[j] || woE[j] < 3) continue;
                    tr[c++] = woIn[j];
                }
                if (c >= 5) {
                    for (int p = 1; p < c; p++)
                        for (int q = p; q > 0 && tr[q - 1] > tr[q]; q--) { const int t = tr[q]; tr[q] = tr[q - 1]; tr[q - 1] = t; }
                    const float M = (c & 1) ? (float)tr[c / 2] : 0.5f * (tr[c / 2 - 1] + tr[c / 2]);
                    if (fabsf(o - M) >= fabsf(w - M)) o = w;
                }
            }
            if (o != w) {
                woOut[i] = (uint8_t)o;
                fixed++;
            }
        }
        return fixed;
    }

    void playJob() {
        struct CODEC2* c2 = codec2_create(codec2ModeOf(jobMode));
        if (!c2) {
            jobFailed = true;
            return;
        }
        const int bpf = codec2_bits_per_frame(c2);
        const int spf = codec2_samples_per_frame(c2);
        // pobudzenie mieszane: zmienna wspolna w bibliotece (synteza fazy wszystkich trybow) - tylko dla 700C
        codec2_700c_mixed(MIX_CUT_HZ, (jobMode == MODE_700C && mix700) ? MIX_DEPTH : 0.0f);
        if (jobMode == MODE_700C) {                // postfiltr dekodera wg ustawienia odbiornika
            codec2_700c_post_filter(c2, pf700 != 0);
            codec2_700c_post_filter_gain(pf700 ? PF_GAIN[pf700] : 1.5f);
        }
        if (!spkStart()) {
            codec2_destroy(c2);
            jobFailed = true;
            return;
        }
        int16_t pcm[320];
        uint8_t bits[8];
        const uint16_t woFixed = (jobMode == MODE_700C) ? smoothPitch700(jobTotalFrames) : 0;
        PlayAgc agc;
        agc.begin(cfg.volume);
        float gMin = 99.0f, gMax = 0.0f;
        double decSum = 0;
        int decPeak = 0;
        for (uint16_t f = 0; f < jobTotalFrames && !jobStop; f++) {
            bool quiet = false;
            if (jobSilent[f >> 3] & (1 << (f & 7))) {
                memset(pcm, 0, sizeof(pcm));
            } else {
                getBits(jobBuf, (uint32_t)f * bpf, bits, (uint32_t)bpf);
                if (jobMode == MODE_700C && woOut[f] != woIn[f]) setWo700(bits, woOut[f]);
                codec2_decode(c2, pcm, bits);
                quiet = jobMode == MODE_700C && ((bits[2] >> 2) & 15) == 0;    // energia 700C: bity 18..21
            }
            for (int i = 0; i < spf; i++) {
                decSum += (double)pcm[i] * pcm[i];
                int a = abs(pcm[i]);
                if (a > decPeak) decPeak = a;
            }
            agc.write(pcm, spf, quiet);
            if (agc.g < gMin) gMin = agc.g;
            if (agc.g > gMax) gMax = agc.g;
            jobFrames = f + 1;
        }
        const float limMinDb = 20.0f * log10f(limGMin > 1e-6f ? limGMin : 1e-6f);
        const uint32_t limPct10 = jobFrames ? limCnt * 1000UL / ((uint32_t)jobFrames * spf * 2) : 0;
        spkFinish();
        codec2_destroy(c2);
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "VOICE", "odtworzono %u ramek %s, po dekoderze RMS %.0f, szczyt %d; glosnosc %u: cel RMS %.0f, wzmocnienie x%.1f..x%.1f; ton wygladzony w %u ramkach; ogranicznik max %.1f dB, >1 dB %u.%u%% czasu; brzm. %s, postf. %s",
                   (unsigned)jobFrames, modeName(jobMode), jobFrames ? sqrt(decSum / ((double)jobFrames * spf)) : 0.0, decPeak,
                   (unsigned)cfg.volume, agc.target, gMin > gMax ? 0.0f : gMin, gMax, (unsigned)woFixed, limMinDb,
                   (unsigned)(limPct10 / 10), (unsigned)(limPct10 % 10), mix700 ? "miekkie" : "zwykle", PF_NAMES[pf700]);
    }

    void beepJob() {                            // dwa krotkie tony: nowa wiadomosc glosowa
        if (!spkStart()) {
            jobFailed = true;
            return;
        }
        int16_t pcm[320];
        const float freq[2] = {880.0f, 1320.0f};
        float ph = 0;
        for (int t = 0; t < 2; t++) {
            for (int blk = 0; blk < 3; blk++) {     // 3 x 40 ms
                for (int i = 0; i < 320; i++) {
                    ph += 2.0f * (float)PI * freq[t] / 8000.0f;
                    pcm[i] = (int16_t)(sinf(ph) * 9000.0f);
                }
                spkWriteMono(pcm, 320, cfg.volume / 6.0f);
            }
            memset(pcm, 0, sizeof(pcm));
            spkWriteMono(pcm, 320, 1.0f);
        }
        spkFinish();
    }

    void toneJob() {                            // test glosnika: 1 s, 1 kHz (jak przyklad LilyGO SimpleTone)
        if (!spkStart()) {
            jobFailed = true;
            return;
        }
        int16_t pcm[320];
        float ph = 0;
        for (int blk = 0; blk < 25 && !jobStop; blk++) {
            for (int i = 0; i < 320; i++) {
                ph += 2.0f * (float)PI * 1000.0f / 8000.0f;
                pcm[i] = (int16_t)(sinf(ph) * 12000.0f);
            }
            spkWriteMono(pcm, 320, cfg.volume / 6.0f);
            jobFrames = blk + 1;
        }
        spkFinish();
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "VOICE", "test glosnika: ton 1 kHz zagrany");
    }

    void silenceMs(int ms) {
        int16_t z[320] = {0};
        for (int t = 0; t < ms; t += 40) spkWriteMono(z, 320, 1.0f);
    }

    void beepN(int n) {                         // n krotkich tonow = numer wersji w porownaniu
        int16_t pcm[320];
        float ph = 0;
        for (int b = 0; b < n; b++) {
            for (int blk = 0; blk < 3; blk++) {
                for (int i = 0; i < 320; i++) {
                    ph += 2.0f * (float)PI * 1000.0f / 8000.0f;
                    pcm[i] = (int16_t)(sinf(ph) * 9000.0f);
                }
                spkWriteMono(pcm, 320, cfg.volume / 6.0f);
            }
            silenceMs(160);
        }
    }

    void setup700(struct CODEC2* c2, uint8_t v) {     // wersja testu porownawczego v (0..AB_N-1)
        codec2_700c_mixed(MIX_CUT_HZ, (AB_MODES[v] == MODE_700C && AB_MIX[v]) ? MIX_DEPTH : 0.0f);
        if (AB_MODES[v] != MODE_700C) return;
        codec2_700c_robust_pitch(c2, AB_RP[v] != 0);
        if (eq700) codec2_700c_eq(c2, true);
        codec2_700c_post_filter(c2, AB_PF[v] > 0.0f);
        codec2_700c_post_filter_gain(AB_PF[v] > 0.0f ? AB_PF[v] : 1.5f);
    }

    void abJob() {                              // 1 surowy mikrofon, 2 700C z korektorem, 3 700C bez, 4 1300
        if (!spkStart()) {
            jobFailed = true;
            freeTest();
            return;
        }
        PlayAgc agc;
        const uint32_t n = testLen;
        for (uint8_t v = 0; v < AB_N && !jobStop; v++) {
            abStage = v + 1;
            uiDirty = true;                     // ekran tylko przy zmianie wersji (w czasie sygnalow), nie w trakcie mowy
            beepN(v + 1);
            silenceMs(320);
            double sum = 0, encT = 0, decT = 0;
            int peak = 0;
            agc.begin(cfg.volume);              // kazda wersja tak samo glosno (latwiej porownac)
            uint32_t cnt = 0, encMx = 0, decMx = 0, nfr = 0;
            if (v == 0) {
                int16_t blk[320];
                for (uint32_t off = 0; off + 320 <= n && !jobStop; off += 320) {
                    for (int i = 0; i < 320; i++) {
                        blk[i] = muToLin(testMu[off + i]);
                        sum += (double)blk[i] * blk[i];
                        if (abs(blk[i]) > peak) peak = abs(blk[i]);
                    }
                    cnt += 320;
                    agc.write(blk, 320);
                    jobFrames = (uint16_t)(off / 320);
                    vTaskDelay(1);
                }
            } else {
                struct CODEC2* c2 = codec2_create(codec2ModeOf(AB_MODES[v]));
                if (!c2) continue;
                setup700(c2, v);
                const int spf = codec2_samples_per_frame(c2);
                int16_t in[320], out[320];
                uint8_t bits[8];
                for (uint32_t off = 0; off + spf <= n && !jobStop; off += spf) {
                    for (int i = 0; i < spf; i++) in[i] = muToLin(testMu[off + i]);
                    uint32_t t0 = micros();
                    codec2_encode(c2, bits, in);
                    uint32_t t1 = micros();
                    codec2_decode(c2, out, bits);
                    uint32_t t2 = micros();
                    encT += t1 - t0;
                    decT += t2 - t1;
                    if (t1 - t0 > encMx) encMx = t1 - t0;
                    if (t2 - t1 > decMx) decMx = t2 - t1;
                    nfr++;
                    for (int i = 0; i < spf; i++) {
                        sum += (double)out[i] * out[i];
                        if (abs(out[i]) > peak) peak = abs(out[i]);
                    }
                    cnt += spf;
                    agc.write(out, spf, AB_MODES[v] == MODE_700C && ((bits[2] >> 2) & 15) == 0);
                    jobFrames = (uint16_t)(off / 320);
                    vTaskDelay(1);                      // oddaj rdzen: gdy kodek wolniejszy niz czas rzeczywisty, watchdog nie restartuje
                }
                codec2_destroy(c2);
            }
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "VOICE", "porownanie %u/6 %s: RMS %.0f, szczyt %d; kodowanie sr %.1f maks %.1f ms, dekodowanie sr %.1f maks %.1f ms",
                       (unsigned)(v + 1), AB_NAMES[v], cnt ? sqrt(sum / cnt) : 0.0, peak,
                       nfr ? encT / nfr / 1000.0 : 0.0, encMx / 1000.0, nfr ? decT / nfr / 1000.0 : 0.0, decMx / 1000.0);
            silenceMs(480);
        }
        spkFinish();
        abStage = 0;
    }

    size_t b64(const uint8_t* in, size_t n, char* out) {
        static const char T[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
        size_t o = 0;
        for (size_t i = 0; i < n; i += 3) {
            uint32_t v = (uint32_t)in[i] << 16;
            if (i + 1 < n) v |= (uint32_t)in[i + 1] << 8;
            if (i + 2 < n) v |= in[i + 2];
            out[o++] = T[(v >> 18) & 63];
            out[o++] = T[(v >> 12) & 63];
            out[o++] = (i + 1 < n) ? T[(v >> 6) & 63] : '=';
            out[o++] = (i + 2 < n) ? T[v & 63] : '=';
        }
        out[o] = 0;
        return o;
    }

    void dumpFrame(uint8_t ver, uint32_t idx, const uint8_t* mu, int n) {
        static char line[480];
        int p = snprintf(line, sizeof(line), "VD%u %u ", (unsigned)ver, (unsigned)idx);
        p += (int)b64(mu, (size_t)n, line + p);
        line[p++] = '\n';
        Serial.write((const uint8_t*)line, (size_t)p);
    }

    // Test porownawczy przez USB (gdy podlaczony komputer): te same 4 wersje, mu-law 8 kHz w base64, do WAV na PC.
    // Liczone od nowa po odsluchu (nie ma pamieci, zeby trzymac dekodowane wersje), wysylane bez pospiechu.
    void dumpRaw() {                            // test TDM: surowe slowa 4 szczelin (16 bit, LE) przez USB, linie "VR"
        abStage = AB_DUMP;
        uiDirty = true;
        Serial.setTxTimeoutMs(200);
        Serial.printf("VRAW START %u\n", (unsigned)testLen);
        for (uint32_t off = 0; off + 320 <= testLen; off += 320) {
            static char line[480];
            int p = snprintf(line, sizeof(line), "VR %u ", (unsigned)(off / 320));
            p += (int)b64(testMu + off, 320, line + p);
            line[p++] = '\n';
            Serial.write((const uint8_t*)line, (size_t)p);
            vTaskDelay(1);
        }
        Serial.println("VRAW END");
        Serial.setTxTimeoutMs(0);
        abStage = 0;
    }

    void dumpTest() {
        static int16_t in[320], out[320];
        static uint8_t mu[320];
        uint8_t bits[8];
        const uint32_t n = testLen;
        abStage = AB_DUMP;
        uiDirty = true;
        Serial.setTxTimeoutMs(200);             // na czas zrzutu czekaj na USB zamiast gubic dane
        Serial.printf("VDUMP START %u\n", (unsigned)n);
        for (uint32_t off = 0; off + 320 <= n && !jobStop; off += 320) {
            dumpFrame(1, off / 320, testMu + off, 320);
            vTaskDelay(1);
        }
        for (uint8_t v = 1; v < AB_N && !jobStop; v++) {
            struct CODEC2* c2 = codec2_create(codec2ModeOf(AB_MODES[v]));
            if (!c2) continue;
            setup700(c2, v);
            const int spf = codec2_samples_per_frame(c2);
            for (uint32_t off = 0; off + spf <= n && !jobStop; off += spf) {
                for (int i = 0; i < spf; i++) in[i] = muToLin(testMu[off + i]);
                codec2_encode(c2, bits, in);
                codec2_decode(c2, out, bits);
                for (int i = 0; i < spf; i++) mu[i] = linToMu(out[i]);
                dumpFrame(v + 1, off / spf, mu, spf);
                vTaskDelay(1);
            }
            codec2_destroy(c2);
        }
        Serial.println("VDUMP END");
        Serial.setTxTimeoutMs(0);
        abStage = 0;
    }

    void audioTask(void*) {
        switch (jobType) {
            case JOB_AB:
                if (testRaw) {                  // test TDM: bez odsluchu (surowe dane to nie dzwiek), tylko zrzut
                    if (testMu && Serial) dumpRaw();
                } else {
                    abJob();
                    if (!jobStop && !jobFailed && testMu && Serial) dumpTest();
                }
                freeTest();
                break;
            case JOB_TONE:      toneJob(); break;
            case JOB_RECORD:    recordJob(); break;
            case JOB_PLAY:      playJob(); break;
            case JOB_BEEP:      beepJob(); break;
            default:            break;
        }
        if (jobType == JOB_RECORD || jobType == JOB_AB || jobType == JOB_PLAY) {
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "VOICE", "stos zadania audio: zapas %u B z 24576",
                       (unsigned)uxTaskGetStackHighWaterMark(nullptr));
        }
        jobRunning = false;
        vTaskDelete(nullptr);
    }

    bool startJob(uint8_t type) {
        if (jobRunning) return false;
        jobType     = type;
        jobStop     = false;
        jobFailed   = false;
        jobFrames   = 0;
        jobLevel    = 0;
        if (!cpuHigh) {
            setCpuFrequencyMhz(240);            // Codec2 w czasie rzeczywistym; tracker zwykle na 80 MHz
            cpuHigh = true;
        }
        jobRunning  = true;
        for (int tries = 0; tries < 15; tries++) {     // stos zakonczonego zadania zwalnia dopiero zadanie bezczynnosci
            if (xTaskCreatePinnedToCore(audioTask, "glos", 24576, nullptr, 3, nullptr, 0) == pdPASS) return true;
            delay(20);
        }
        jobRunning = false;
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_WARN, "VOICE", "brak pamieci na zadanie audio (wolne %u B, blok %u B)",
                   (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMaxAllocHeap());
        return false;
    }

    // ------------------------------------------------------------------ nagrywanie i nadawanie

    // Digipeater CA2RXU (LoRa_APRS_iGate, digi_utils.cpp) zamienia "WIDE1-1" (7 znakow) na "ZNAK*" (do 10): pakiet
    // rosnie o 3 B. DL9SAU (TTGO-T-Beam-LoRa-APRS) zostawia "WIDE1" i dopisuje "ZNAK*": do +11 B, a jego limit
    // wiadomosci to 251 B (255 - 4) - wieksza ramke odrzuca. Przez digi 15 B zapasu (11.11).
    const size_t DIGI_MARGIN = 15;

    uint8_t currentFpp(bool digi, const String& to) {
        return framesPerPart(cfg.codec, aprsHeader(digi).length() + (digi ? DIGI_MARGIN : 0), to.length());
    }

    void draw();

    void startRecording(const String& to, bool test) {
        if (jobRunning || tx.active) return;
#ifdef HAS_POCSAG
        if (POCSAG_Utils::isActive()) return;
#endif
        recTarget    = to;
        recRouteDigi = cfg.route == 0 && freqMode == 0;      // na wlasnej czestotliwosci nie ma digi
        localTest    = test;
        uint8_t fpp = currentFpp(recRouteDigi, recTarget);
        if (fpp == 0) {
            statusMsg = "Za dlugi znak/sciezka";
            uiDirty = true;
            return;
        }
        uint32_t maxF = (uint32_t)MAXSEC_TAB[cfg.maxSecIdx] * 1000 / frameMs(cfg.codec);
        uint32_t bitsF = (uint32_t)JOB_BYTES * 8 / bitsPerFrame(cfg.codec);
        if (maxF > bitsF) maxF = bitsF;
        uint32_t partsF = (uint32_t)fpp * MAX_PARTS;
        if (maxF > partsF) maxF = partsF;
        if (maxF > FRAMES_MAX) maxF = FRAMES_MAX;
        jobMaxFrames = (uint16_t)maxF;
        jobMode      = cfg.codec;
        memset(jobBuf, 0, JOB_BYTES + 8);
        freeTest();                             // bufor testu zajmuje dopiero zadanie nagrywania (po stosie i kodeku)
        testRaw = false;                        // zrzuty surowych ramek TDM zrobione 11.11 (format rozszyfrowany)
        screen    = SCR_RECORD;                 // ekran nagrywania raz, przed startem (w trakcie nagrywania ekran stoi)
        jobFrames = 0;
        jobLevel  = 0;
        draw();
        if (!startJob(JOB_RECORD)) {
            micCodecStop();
            screen    = test ? SCR_SETTINGS : SCR_LIST;
            statusMsg = "Nie ruszylo nagrywanie";
            uiDirty   = true;
            return;
        }
        recActive = true;
        uiDirty   = false;
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "VOICE", "nagrywanie %s, maks %u ramek", modeName(jobMode), (unsigned)jobMaxFrames);
    }

    uint32_t fnv1a(uint32_t h, const uint8_t* d, size_t n);
    void sendJobBuf(uint16_t frames, bool save);

    // koniec nagrania (klawisz, puszczenie kulki albo limit czasu): zawsze ta sama droga
    void stopRecording(bool send) {
        if (!recActive) return;
        recActive = false;
        jobStop = true;
        uint32_t t0 = millis();
        while (jobRunning && millis() - t0 < 1500) delay(5);
        micCodecStop();
        uint16_t frames = jobFrames;
        if (jobFailed || !send || frames < 5) {
            freeTest();
            screen    = localTest ? SCR_SETTINGS : SCR_LIST;
            statusMsg = jobFailed ? "Blad mikrofonu (I2S)" : (send ? "Za krotkie nagranie" : "Anulowano");
            uiDirty   = true;
            return;
        }
        if (localTest && testMu && testLen >= 320) {    // test: jedno nagranie w 4 wersjach (bez nadawania)
            screen    = SCR_SETTINGS;
            abStage   = 0;
            if (startJob(JOB_AB)) {
                statusMsg = testRaw ? "Test TDM: szczeliny 1 i 4 przez USB" : "Porownanie: 1 bez kodeka, 2 700C, 3 700C miekkie, 4 1300, 5 2400, 6 3200";
            } else {
                freeTest();
                statusMsg = "Za malo pamieci na porownanie";
            }
            uiDirty = true;
            return;
        }
        freeTest();
        if (localTest) {                        // test: od razu odsluchaj, bez nadawania
            jobTotalFrames = frames;
            memset(jobSilent, 0, sizeof(jobSilent));
            screen    = SCR_SETTINGS;
            statusMsg = "Test: odtwarzam " + secs(frames, jobMode);
            playingSeq = -2;
            startJob(JOB_PLAY);
            uiDirty = true;
            return;
        }
        sendJobBuf(frames, true);
    }

    // Czesci jako pakiety APRS z bitow w jobBuf (jobMode, recTarget, recRouteDigi). save = nowa pozycja na
    // liscie (nagranie); ponowienie (11.11, P na liscie) nadaje te same bity z nowym id, bez nowej pozycji.
    void sendJobBuf(uint16_t frames, bool save) {
        int bpf = bitsPerFrame(jobMode);
        uint8_t fpp = currentFpp(recRouteDigi, recTarget);
        if (fpp == 0 || frames == 0) {
            statusMsg = "Za dlugi znak/sciezka";
            uiDirty = true;
            return;
        }
        uint16_t totN = (uint16_t)((frames + fpp - 1) / fpp);
        if (totN > MAX_PARTS) {                 // ponowienie na trase z mniejszymi czesciami (digi): nie zmiesci sie
            statusMsg = "Za dluga na te trase (" + String(totN) + " czesci, maks " + String(MAX_PARTS) + ")";
            uiDirty = true;
            return;
        }
        uint8_t tot = (uint8_t)totN;
        tx.parts.clear();
        tx.id     = cfg.nextId;
        cfg.nextId = (uint16_t)((cfg.nextId + 1) % 8281);
        saveSettings();
        ownIds[ownIdPos] = tx.id;
        ownIdPos = (ownIdPos + 1) % 8;
        String hdr = aprsHeader(recRouteDigi);
        static uint8_t (*const partData)[PART_MAX] = (uint8_t(*)[PART_MAX])psAlloc((size_t)MAX_PARTS * PART_MAX);   // PSRAM
        FileHdr fh = {};
        for (uint8_t k = 0; k < tot; k++) {
            uint16_t f0 = (uint16_t)k * fpp;
            uint16_t nf = (uint16_t)((frames - f0) < fpp ? (frames - f0) : fpp);
            uint32_t nbits = (uint32_t)nf * bpf;
            uint16_t nbytes = (uint16_t)((nbits + 7) / 8);
            getBits(jobBuf, (uint32_t)f0 * bpf, partData[k], nbits);
            Header h = {};
            h.mode = jobMode;
            h.id   = tx.id;
            h.idx  = k;
            h.tot  = tot;
            h.fpp  = fpp;
            strncpy(h.target, recTarget.c_str(), TARGET_MAX);
            char info[260];
            size_t il = buildInfo(h, partData[k], nbytes, info, sizeof(info));
            if (!il) {
                statusMsg = "Blad budowy pakietu";
                screen = SCR_LIST;
                uiDirty = true;
                return;
            }
            tx.parts.push_back(hdr + String(info));
            fh.len[k] = (uint8_t)nbytes;
            fh.mask |= 1UL << k;
        }
        {
            uint32_t hs = 2166136261UL, bytes = 0;
            for (uint8_t k = 0; k < tot; k++) {
                hs = fnv1a(hs, partData[k], fh.len[k]);
                bytes += fh.len[k];
            }
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "VOICE", "nadaje glos id %u: %u czesci, %s, %u ramek, %u B, skrot %08X",
                       (unsigned)tx.id, (unsigned)tot, modeName(jobMode), (unsigned)frames, (unsigned)bytes, (unsigned)hs);
        }
        tx.active   = true;
        tx.cur      = 0;
        tx.waiting  = false;
        tx.echo     = false;
        tx.nextAt   = 0;
        tx.digi     = recRouteDigi;
        tx.mode     = jobMode;
        tx.fpp      = fpp;
        tx.frames   = frames;
        tx.to       = recTarget;
        screen      = SCR_SEND;
        uiDirty     = true;
        if (!save) {
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "VOICE", "ponawiam %u czesci (%s, %s)", (unsigned)tot, modeName(jobMode),
                       recRouteDigi ? "przez digi" : "bezposrednio");
            return;
        }
        // wlasna wiadomosc tez na liscie (do odsluchania)
        fh.utc   = nowUtc();
        strncpy(fh.from, myCall().c_str(), 9);
        strncpy(fh.to, recTarget.c_str(), 9);
        fh.mode  = jobMode;
        fh.tot   = tot;
        fh.fpp   = fpp;
        fh.flags = F_SENT;
        fh.id    = tx.id;
        saveMessage(fh, partData);
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "VOICE", "nadaje %u czesci (%s, %s)", (unsigned)tot, modeName(jobMode),
                   recRouteDigi ? "przez digi" : "bezposrednio");
    }

    void draw();

    void txStep() {
        if (!tx.active) return;
        uint32_t nowMs = millis();
        if (tx.waiting) {
            if (!tx.echo && (int32_t)(nowMs - tx.deadline) < 0) return;
            tx.waiting = false;
            tx.cur++;
            tx.nextAt = nowMs + 150;
            uiDirty = true;
        }
        if (tx.cur >= tx.parts.size()) {
            tx.active = false;
            tx.parts.clear();
            screen    = SCR_LIST;
            statusMsg = "Wyslano glos " + secs(tx.frames, tx.mode);
            uiDirty   = true;
            return;
        }
        if ((int32_t)(nowMs - tx.nextAt) < 0) return;
        if (active) {
            uiDirty = true;
            draw();                             // postep na ekranie przed nadawaniem (nadawanie blokuje)
        }
        uint32_t t0 = millis();
        LoRa_Utils::sendNewPacket(tx.parts[tx.cur]);
        uint32_t dt = millis() - t0;
        if (tx.digi) {
            tx.waiting  = true;
            tx.echo     = false;
            tx.deadline = millis() + 2 * dt + 1500;     // digi odbiera cala czesc i nadaje ja w calosci
        } else {
            tx.cur++;
            tx.nextAt = millis() + 250;
        }
        uiDirty = true;
    }

    // ------------------------------------------------------------------ odbior

    bool isOwnId(uint16_t id) {
        for (uint8_t i = 0; i < 8; i++) if (ownIds[i] == id) return true;
        return false;
    }

    uint32_t fnv1a(uint32_t h, const uint8_t* d, size_t n) {    // skrot danych: porownanie nadane/odebrane w logu
        for (size_t i = 0; i < n; i++) {
            h ^= d[i];
            h *= 16777619UL;
        }
        return h;
    }

    // Ostatnio zlozone wiadomosci: spozniona kopia czesci (np. powtorzenie z digi po zlozeniu calosci)
    // nie zaklada nowej, niepelnej wiadomosci - tylko uzupelnia informacje o trasie (11.11).
    struct DoneMsg {
        char        from[10];
        uint16_t    id;
        uint16_t    seq;
        uint32_t    ms;
    };
    DoneMsg     doneMsgs[6];
    uint8_t     donePos = 0;
    const uint32_t DONE_MS = 120000;

    // sciezka APRS: ostatni znak z gwiazdka (bez WIDEn/TRACEn) = digi, ktory nadal te kopie
    String digiFromPath(const String& path) {
        String best;
        int st = 0;
        while (st < (int)path.length()) {
            int e = path.indexOf(',', st);
            if (e < 0) e = path.length();
            String t = path.substring(st, e);
            if (t.endsWith("*")) {
                String c = t.substring(0, t.length() - 1);
                if (c.length() && !c.startsWith("WIDE") && !c.startsWith("TRACE")) best = c;
            }
            st = e + 1;
        }
        return best;
    }

    // dopisanie trasy tej kopii do naglowka (bezposrednio albo digi; pierwszy znak digi, kolejne = VIA_MORE)
    bool addVia(FileHdr& h, const String& path) {
        uint8_t before = h.via;
        char digiBefore[10];
        memcpy(digiBefore, h.digi, sizeof(digiBefore));
        if (path.indexOf('*') < 0) {
            h.via |= VIA_DIRECT;
        } else {
            h.via |= VIA_DIGI;
            String d = digiFromPath(path);
            if (d.length()) {
                if (!h.digi[0]) {
                    strncpy(h.digi, d.c_str(), 9);
                    h.digi[9] = 0;
                } else if (d != String(h.digi)) {
                    h.via |= VIA_MORE;
                }
            }
        }
        return h.via != before || memcmp(digiBefore, h.digi, sizeof(digiBefore)) != 0;
    }

    String viaLabel(const FileHdr& h) {         // "bezp." / "digi SP9ABC-10" / "bezp+digi SP9ABC-10"
        String d = h.digi[0] ? String(h.digi) : String("?");
        if (h.via & VIA_MORE) d += "+";
        if (h.flags & F_SENT) return (h.via & VIA_DIGI) ? "powt. " + d : String("");
        if ((h.via & VIA_DIRECT) && (h.via & VIA_DIGI)) return "bezp+digi " + d;
        if (h.via & VIA_DIGI) return "digi " + d;
        if (h.via & VIA_DIRECT) return "bezp.";
        return "";
    }

    // trasa kopii juz zapisanej wiadomosci (lista + plik)
    void updateStoredVia(uint16_t seq, const String& path) {
        for (auto& m : msgs) {
            if (m.seq != seq) continue;
            if (addVia(m.h, path)) {
                rewriteHdr(m);
                uiDirty = true;
            }
            return;
        }
    }

    void finalizeAsm(Asm& a) {
        if (!a.used) return;
        a.used = false;
        a.h.flags = F_NEW;
        saveMessage(a.h, a.data);
        if (!msgs.empty() && msgs[0].h.id == a.h.id && String(msgs[0].h.from) == String(a.h.from)) {
            DoneMsg& d = doneMsgs[donePos];
            donePos = (donePos + 1) % 6;
            memcpy(d.from, a.from, sizeof(d.from));
            d.id  = a.id;
            d.seq = msgs[0].seq;
            d.ms  = millis();
        }
        uint8_t have = partsHave(a.h);
        uint32_t hs = 2166136261UL, bytes = 0;
        for (uint8_t k = 0; k < a.h.tot; k++) {
            if (!(a.h.mask & (1UL << k))) continue;
            hs = fnv1a(hs, a.data[k], a.h.len[k]);
            bytes += a.h.len[k];
        }
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "VOICE", "glos od %s: %u/%u czesci, id %u, %s, %u B, skrot %08X",
                   a.h.from, (unsigned)have, (unsigned)a.h.tot, (unsigned)a.h.id, modeName(a.h.mode), (unsigned)bytes, (unsigned)hs);
        popupText  = String(a.h.from) + "  " + secs(framesInMsg(a.h), a.h.mode) + "  (" + String(have) + "/" + String(a.h.tot) + ")";
        popupVia   = viaLabel(a.h);
        popupUntil = millis() + POPUP_MS;
        wake();
        uiDirty = true;
        if (!jobRunning) startJob(JOB_BEEP);
    }

    void onPacket(const String& p, int rssi) {
        int gt = p.indexOf('>');
        int colon = p.indexOf(':');
        if (gt <= 0 || colon <= gt) return;
        if (p.indexOf(":{VC", gt) != colon) return;
        String from = p.substring(0, gt);
        String path = p.substring(gt + 1, colon);
        Header h = {};
        uint8_t data[PART_MAX + 16];
        size_t dl = 0;
        if (!parseInfo(p.c_str() + colon + 1, p.length() - colon - 1, h, data, sizeof(data), dl)) return;
        if (dl > PART_MAX) return;
        bool mine = from == myCall();
        if (mine && path.indexOf('*') >= 0) {               // echo z digi: przy wlasnej wiadomosci "powt. ZNAK"
            for (auto& m : msgs) {
                if ((m.h.flags & F_SENT) && m.h.id == h.id) {
                    if (addVia(m.h, path)) {
                        rewriteHdr(m);
                        uiDirty = true;
                    }
                    break;
                }
            }
        }
        if (mine && tx.active && h.id == tx.id) {           // echo z digi wlasnej czesci
            if (path.indexOf('*') >= 0 && h.idx == tx.cur && tx.waiting) tx.echo = true;
            return;
        }
        if (mine && isOwnId(h.id)) return;
        for (auto& d : doneMsgs) {                          // kopia czesci juz zlozonej wiadomosci
            if (d.ms && millis() - d.ms < DONE_MS && d.id == h.id && from == String(d.from)) {
                updateStoredVia(d.seq, path);
                return;
            }
        }
        if (h.target[0] && !cfg.rxAll && myCall() != String(h.target)) return;
        Asm* a = nullptr;
        for (auto& x : asmb) if (x.used && x.id == h.id && from == x.from) a = &x;
        if (!a) {
            for (auto& x : asmb) if (!x.used) a = &x;
            if (!a) {                                       // obie zajete: zamknij starsza
                a = (asmb[0].lastMs < asmb[1].lastMs) ? &asmb[0] : &asmb[1];
                finalizeAsm(*a);
            }
            memset(&a->h, 0, sizeof(a->h));
            a->used = true;
            a->id   = h.id;
            strncpy(a->from, from.c_str(), 9);
            a->from[9] = 0;
            strncpy(a->h.from, from.c_str(), 9);
            strncpy(a->h.to, h.target, 9);
            a->h.utc  = nowUtc();
            a->h.mode = h.mode;
            a->h.tot  = h.tot;
            a->h.fpp  = h.fpp;
            a->h.id   = h.id;
            a->h.rssi = (int16_t)rssi;
        }
        a->lastMs = millis();
        addVia(a->h, path);                                 // kazda kopia (takze powtorzona czesc)
        if (h.idx < a->h.tot && !(a->h.mask & (1UL << h.idx))) {
            memcpy(a->data[h.idx], data, dl);
            a->h.len[h.idx] = (uint8_t)dl;
            a->h.mask |= 1UL << h.idx;
            if (rssi > a->h.rssi) a->h.rssi = (int16_t)rssi;
            uiDirty = true;
        }
        if (partsHave(a->h) == a->h.tot) finalizeAsm(*a);
    }

    // ------------------------------------------------------------------ ekran

    Adafruit_GFX& g() { return TFTCANVAS_Utils::gfx(); }

    void smallAt(int x, int y, const String& t, bool inv = false) {
        TFTCANVAS_Utils::fontSmall();
        TFTCANVAS_Utils::textAt(x, y, t, inv);
    }

    void normalAt(int x, int y, const String& t, bool inv = false) {
        TFTCANVAS_Utils::fontNormal();
        TFTCANVAS_Utils::textAt(x, y, t, inv);
    }

    void drawTop(const String& left) {
        g().fillRect(0, 0, 320, 22, C_BAR);
        normalAt(3, 16, left, true);
        normalAt(320 - 5 * 11 - 3, 16, hhmm(nowUtc()), true);
    }

    void drawBottom(const String& t) {
        g().fillRect(0, 228, 320, 12, C_STATUS);
        smallAt(2, 230, t.substring(0, 53), true);
    }

    String freqShort(uint32_t hz) {             // 434.855 / 435.000 (3 miejsca, gdy czestotliwosc w pelnych kHz)
        if (hz % 1000) return freqStr(hz);
        char buf[16];
        snprintf(buf, sizeof(buf), "%u.%03u", (unsigned)(hz / 1000000UL), (unsigned)((hz / 1000UL) % 1000UL));
        return String(buf);
    }

    String routeFreqLabel() {                   // czerwony pasek (11.11): "digi 434.855" albo "bezp. 435.000"
        if (freqMode) return "bezp." + freqShort(voiceHz);
        return (cfg.route == 0 ? "digi " : "bezp.") + freqShort(aprsHz());
    }

    String routeName(bool digi) {
        return digi ? "przez digi" : "bezposr.";
    }

    String toName(const char* to) {
        return to[0] ? String(to) : String("wszyscy");
    }

    void drawList() {
        drawTop("GLOS " + String(modeName(cfg.codec)) + " " + routeFreqLabel());
        smallAt(2, 25, "Odbior: " + String(cfg.rxAll ? "wszystkie" : "do mnie + do wszystkich") + "  maks " +
                       String(MAXSEC_TAB[cfg.maxSecIdx]) + " s  glosn. " + String(cfg.volume));
        g().drawFastHLine(0, 35, 320, C_LINE);
        if (msgs.empty()) {
            const char* help[] = {
                "Brak wiadomosci glosowych.",
                "",
                "SPACJA  nagrywaj do wszystkich,",
                "        SPACJA drugi raz = wyslij",
                "     (tez R / przytrzymana kulka, ENTER wyslij)",
                "N    nagrywaj do znaku (np. SP0XYZ-7)",
                "ENTER / kulka w prawo  odtworz zaznaczona",
                "T    trasa: przez digi / bezposrednio",
                "U    ustawienia (kodek, czas, glosnosc, test)",
                "K    kasuj zaznaczona (2x),  Q/X  wyjscie",
                "P    ponow wysylanie zaznaczonej (swojej)",
                "",
                "Trasa przez digi: WIDE1-1,RFONLY (bez APRS-IS).",
                "Profil LoRa jak w trackerze (PL 434,855 SF9)."
            };
            int y = 44;
            for (const char* h : help) {
                smallAt(4, y, h);
                y += 11;
            }
        } else {
            if (sel >= (int)msgs.size()) sel = (int)msgs.size() - 1;
            if (sel < 0) sel = 0;
            int rows = 6;                       // 7. wiersz zajmuje druga linia podpowiedzi (P/K)
            int top = sel >= rows ? sel - rows + 1 : 0;
            int y = 38;
            for (int i = top; i < (int)msgs.size() && i < top + rows; i++) {
                const VMsg& m = msgs[i];
                bool s = i == sel;
                if (s) g().fillRect(0, y, 320, 26, C_SEL);
                String line1 = (m.h.flags & F_SENT) ? ("> " + toName(m.h.to)) : (String(m.h.from) + " > " + toName(m.h.to));
                normalAt(4, y + 13, line1.substring(0, 28), s);
                String line2 = hhmm(m.h.utc) + " " + String(m.frames * frameMs(m.h.mode) / 1000.0f, 1) + "s " +
                               String(partsHave(m.h)) + "/" + String(m.h.tot) + " " + modeName(m.h.mode);
                if (m.h.flags & F_SENT) line2 += " nadana";
                else line2 += " " + String(m.h.rssi) + "dBm";
                if (m.h.flags & F_NEW) line2 += " NOWA";
                String via = viaLabel(m.h);             // bezposrednio / przez digi (ktory)
                if (via.length()) line2 += " " + via;
                if (playingSeq == (int)m.seq && jobRunning && jobType == JOB_PLAY)
                    line2 = "ODTWARZAM " + secs(jobFrames, jobMode) + " / " + secs(jobTotalFrames, jobMode);
                smallAt(4, y + 17, line2.substring(0, 52), s);
                y += 27;
            }
        }
        if (!msgs.empty()) {
            g().fillRect(0, 216, 320, 12, C_STATUS);
            smallAt(2, 218, "P ponow wysylanie (swoja)  K kasuj (2x K)", true);
        }
        String bottom = statusMsg.length() ? statusMsg : String("SPACJA nagraj/wyslij  N znak  ENTER graj  U ust  I");
        drawBottom(bottom);
    }

    void drawTarget() {
        drawTop("GLOS: DO KOGO");
        normalAt(4, 60, "Znak: " + targetBuf + "_");
        smallAt(4, 80, "pusto = do wszystkich, np. SP0XYZ-7");
        if (freqMode) smallAt(4, 92, "Wlasna czestotliwosc " + freqStr(voiceHz) + " MHz: bezposrednio");
        else smallAt(4, 92, "Trasa: " + routeName(cfg.route == 0) + " (T na liscie zmienia)");
        drawBottom("ENTER nagrywaj  kulka w lewo / 2x klik anuluj");
    }

    void drawFreq() {
        drawTop("GLOS: WLASNA CZESTOTLIWOSC");
        normalAt(4, 60, "MHz: " + freqBuf + "_");
        int y = 82;
        const String help[] = {
            "np. 433.500 albo 434.0625",
            "cyfry: Alt+litera albo W..C, O = 0, M = kropka",
            "LoRa APRS teraz: " + freqStr(aprsHz()) + " MHz",
            "SF, pasmo i moc jak w trackerze",
            "wlasna dziala tylko przy otwartym ekranie GLOS:",
            "bez digi, beaconow i wiadomosci APRS",
            "antena T-Deck Plus: wersja 433 MHz"
        };
        for (const String& h : help) {
            smallAt(4, y, h);
            y += 12;
        }
        if (freqErr.length()) normalAt(4, 182, freqErr);
        drawBottom("ENTER zapisz i wlacz  ESC / kulka w lewo anuluj");
    }

    // Odliczanie (11.11): ile sekund nagrania zostalo; ekran stoi w czasie nagrywania (pelne przesylanie
    // 153 KB po SPI psulo probki mikrofonu), wiec co sekunde tylko ten prostokat (~10 KB).
    const int   CD_X = 206, CD_Y = 26, CD_W = 110, CD_H = 46;
    int         shownLeft = -1;

    int recSecondsLeft() {
        uint32_t fr = jobFrames;
        if (fr >= jobMaxFrames) return 0;
        uint32_t ms = (uint32_t)(jobMaxFrames - fr) * frameMs(jobMode);
        return (int)((ms + 999) / 1000);
    }

    void drawCountdown(bool push) {
        int left = recSecondsLeft();
        shownLeft = left;
        g().fillRect(CD_X, CD_Y, CD_W, CD_H, 0x0000);
        String s = String(left);
        TFTCANVAS_Utils::fontHuge();
        int16_t bx, by;
        uint16_t bw, bh;
        g().getTextBounds(s, 0, 0, &bx, &by, &bw, &bh);
        g().setTextColor(left <= 3 ? C_REC : (uint16_t)0xFFFF);
        g().setCursor(CD_X + CD_W - 20 - (int)bw - bx, CD_Y + 38);
        g().print(s);
        TFTCANVAS_Utils::fontNormal();
        g().setTextColor(0xFFFF);
        g().setCursor(CD_X + CD_W - 15, CD_Y + 38);
        g().print("s");
        if (push) TFTCANVAS_Utils::pushRegion(CD_X, CD_Y, CD_W, CD_H);
    }

    void drawRecord() {
        drawTop(localTest ? "TEST MIKROFONU" : "NAGRYWANIE");
        TFTCANVAS_Utils::fontBig();
        g().fillCircle(20, 52, 8, C_REC);
        TFTCANVAS_Utils::textAt(36, 60, "MOW TERAZ");
        normalAt(4, 88, localTest ? String("test: do ok. 3 s, potem sam odtworzy") : "maks " + secs(jobMaxFrames, jobMode));
        smallAt(4, 104, "ekran stoi w czasie nagrywania (inaczej trzaski)");
        normalAt(4, 130, "Do: " + (recTarget.length() ? recTarget : String("wszyscy")));
        normalAt(4, 150, freqMode ? "Czest.: " + freqStr(voiceHz) + " MHz" : "Trasa: " + routeName(recRouteDigi));
        normalAt(4, 170, "Kodek: " + String(modeName(jobMode)));
        smallAt(4, 186, "Mow blisko T-Decka (mikrofon jest malo czuly).");
        drawCountdown(false);
        drawBottom(pttRecording ? String("pusc kulke = wyslij") : String("SPACJA/ENTER wyslij  Q anuluj  T trasa"));
    }

    void drawSend() {
        drawTop("NADAJE GLOS");
        TFTCANVAS_Utils::fontBig();
        uint8_t n = (uint8_t)tx.parts.size();
        TFTCANVAS_Utils::textAt(10, 70, "czesc " + String(tx.cur + 1 > n ? n : tx.cur + 1) + " / " + String(n));
        g().drawRect(10, 86, 300, 12, C_LINE);
        if (n) g().fillRect(12, 88, (int)(296L * tx.cur / n), 8, C_LEVEL);
        normalAt(10, 122, "Do: " + (tx.to.length() ? tx.to : String("wszyscy")) + "  " + secs(tx.frames, tx.mode));
        normalAt(10, 142, tx.digi ? "Trasa: przez digi (WIDE1-1)" : "Trasa: bezposrednio");
        if (tx.waiting) normalAt(10, 166, tx.echo ? "digi powtorzyl" : "czekam na digi...");
        drawBottom("Q / kulka w lewo / 2x klik = przerwij");
    }

    String settingValue(int i) {
        switch (i) {
            case SI_CODEC:   return modeName(cfg.codec);
            case SI_ROUTE:   return freqMode ? "bezposr. (wlasna cz.)" : (cfg.route == 0 ? "przez digi" : "bezposrednio");
            case SI_FMODE:   return freqMode ? "wlasna " + freqStr(voiceHz) : "jak LoRa " + freqStr(aprsHz());
            case SI_LSPEED:  return LSPD_NAMES[lspd];
            case SI_MAXSEC:  return String(MAXSEC_TAB[cfg.maxSecIdx]) + " s";
            case SI_VOLUME:  return String(cfg.volume);
            case SI_MICGAIN: return String(cfg.mic + 1) + "/5";
            case SI_MICMODE: return micMode ? "oba (TDM)" : "tylko MIC1";
            case SI_EQ:      return eq700 ? "wlaczony" : "wylaczony";
            case SI_PF700:   return PF_NAMES[pf700];
            case SI_MIX700:  return mix700 ? "miekkie" : "zwykle";
            case SI_RXALL:   return cfg.rxAll ? "wszystkie" : "moje+wszyscy";
            default:         return "";
        }
    }

    const char* settingLabel(int i) {
        switch (i) {
            case SI_CODEC:   return "Kodek";
            case SI_ROUTE:   return "Trasa";
            case SI_FMODE:   return "Czestotl.";
            case SI_FEDIT:   return "Wpisz wlasna czestotl.";
            case SI_LSPEED:  return "LoRa wl.";
            case SI_MAXSEC:  return "Maks.";
            case SI_VOLUME:  return "Glosnosc";
            case SI_MICGAIN: return "Mikrofon";
            case SI_MICMODE: return "Mikrofony";
            case SI_EQ:      return "Kor. 700C";
            case SI_PF700:   return "Postf.700C";
            case SI_MIX700:  return "Brzm.700C";
            case SI_RXALL:   return "Odbior";
            case SI_TEST:    return "Test: nagraj i porownaj";
            case SI_TONE:    return "Test glosnika (ton)";
            case SI_CLEAR:   return "Kasuj wszystkie";
            default:         return "";
        }
    }

    void drawSettings() {
        drawTop("GLOS: USTAWIENIA");
        int top = setSel >= SETTINGS_ROWS ? setSel - SETTINGS_ROWS + 1 : 0;
        for (int i = top; i < SETTINGS_ITEMS && i < top + SETTINGS_ROWS; i++) {
            int base = 40 + (i - top) * 20;
            String line = settingLabel(i);
            String v = settingValue(i);
            if (v.length()) {
                while (line.length() < 10) line += " ";
                line += v;
            }
            if (i == setSel) g().fillRect(0, base - 14, 312, 20, C_SEL);
            normalAt(4, base, line.substring(0, 28), i == setSel);
        }
        {                                       // pasek przewijania: widac, ze lista ciagnie sie nizej
            const int y0 = 26, h = SETTINGS_ROWS * 20;
            g().drawRect(315, y0, 5, h, C_LINE);
            g().fillRect(315, y0 + h * top / SETTINGS_ITEMS, 5, h * SETTINGS_ROWS / SETTINGS_ITEMS, C_LINE);
        }
        if (recActive && localTest) {
            smallAt(4, 202, "nagrywam " + secs(jobFrames, jobMode) + " - ENTER = stop i odtworz");
        } else if (jobRunning && jobType == JOB_PLAY && playingSeq == -2) {
            smallAt(4, 202, "odtwarzam " + secs(jobFrames, jobMode) + " / " + secs(jobTotalFrames, jobMode));
        } else if (jobRunning && jobType == JOB_AB && abStage == AB_DUMP) {
            smallAt(4, 202, "wysylam nagrania przez USB do komputera...");
        } else if (jobRunning && jobType == JOB_AB && abStage >= 1 && abStage <= AB_N) {
            smallAt(4, 202, "wersja " + String(abStage) + "/" + String(AB_N) + ": " + AB_NAMES[abStage - 1]);
        }
        if (micInfo[0] && !(recActive && localTest)) smallAt(4, 214, String(micInfo).substring(0, 52));
        drawBottom(statusMsg.length() ? statusMsg : String("ENTER zmien  kulka wybor  Q/kulka w lewo wroc"));
    }

    void drawPopup() {
        TFTCANVAS_Utils::clear();
        drawTop("WIADOMOSC GLOSOWA");
        TFTCANVAS_Utils::fontBig();
        TFTCANVAS_Utils::textAt(10, 90, "od " + popupText.substring(0, popupText.indexOf(' ')));
        normalAt(10, 120, popupText.substring(popupText.indexOf(' ') + 2));
        if (popupVia.length()) normalAt(10, 140, popupVia == "bezp." ? String("odebrana bezposrednio") : popupVia);
        normalAt(10, 160, "ENTER = odsluchaj");
        smallAt(10, 180, "albo menu 8.GLOS; inny klawisz zamyka");
        drawBottom("glos Codec2 przez LoRa APRS");
    }

    void draw() {
        if (infoOn) {                           // 14.11: INFO na ekranie
            uiDirty = false;
            return;
        }
        lastDrawMs = millis();
        uiDirty = false;
        if (statusMsg != statusShown) {         // nowy komunikat: od teraz 3 s
            statusShown = statusMsg;
            statusMs    = lastDrawMs;
        }
        if (!active) {
            if (popupUntil && (int32_t)(popupUntil - millis()) > 0) {
                drawPopup();
                TFTCANVAS_Utils::push();
            }
            return;
        }
        TFTCANVAS_Utils::clear();
        switch (screen) {
            case SCR_TARGET:    drawTarget(); break;
            case SCR_RECORD:    drawRecord(); break;
            case SCR_SEND:      drawSend(); break;
            case SCR_SETTINGS:  drawSettings(); break;
            case SCR_FREQ:      drawFreq(); break;
            default:            drawList(); break;
        }
        TFTCANVAS_Utils::push();
    }

    // ------------------------------------------------------------------ akcje

    void playSelected() {
        if (msgs.empty() || jobRunning) return;
        if (sel >= (int)msgs.size()) return;
        VMsg& m = msgs[sel];
        if (!loadForPlay(m)) {
            statusMsg = "Nie moge odczytac wiadomosci";
            return;
        }
        playingSeq = m.seq;
        if (m.h.flags & F_NEW) {
            m.h.flags &= ~F_NEW;                // tylko na liscie (plik zostaje z flaga - bez przepisywania)
        }
        startJob(JOB_PLAY);
    }

    void resendSelected() {                     // P: ponow wysylanie swojej wiadomosci (biezaca trasa)
        if (msgs.empty() || sel >= (int)msgs.size()) return;
        if (tx.active || recActive || jobRunning) {
            statusMsg = "Poczekaj: trwa nadawanie/nagrywanie";
            return;
        }
        VMsg& m = msgs[sel];
        if (!(m.h.flags & F_SENT)) {
            statusMsg = "Ponowic mozna tylko swoja (nadana)";
            return;
        }
        if (!loadForPlay(m)) {
            statusMsg = "Nie moge odczytac wiadomosci";
            return;
        }
        char to[11];
        memcpy(to, m.h.to, 10);
        to[10]       = 0;
        recTarget    = String(to);
        recRouteDigi = cfg.route == 0 && freqMode == 0;
        localTest    = false;
        deleteAsk    = -1;
        sendJobBuf(jobTotalFrames, false);
    }

    void deleteSelected() {
        if (msgs.empty()) return;
        if (deleteAsk != sel) {
            deleteAsk = sel;
            statusMsg = "K jeszcze raz = kasuj";
            return;
        }
        SPIFFS.remove(fileName(msgs[sel].seq));
        msgs.erase(msgs.begin() + sel);
        deleteAsk = -1;
        statusMsg = "Skasowana";
    }

    void exitScreen() {
        if (recActive) stopRecording(false);
        if (ownActive && tx.active) {           // reszta czesci poszlaby juz na LoRa APRS: przerwij
            tx.active = false;
            tx.parts.clear();
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_WARN, "VOICE", "wyjscie z wlasnej czestotliwosci: nadawanie przerwane");
        }
        active      = false;
        applyRadio();
        screen      = SCR_LIST;
        menuDisplay = 0;
        refreshDisplayTime = 0;                 // ekran trackera od razu
        statusMsg   = "";
    }

    void activateSetting(int i) {
        switch (i) {
            case SI_CODEC:   cfg.codec = (cfg.codec + 1) % MODES; break;
            case SI_ROUTE:   cfg.route = cfg.route ? 0 : 1; break;
            case SI_FMODE:
                if (tx.active || recActive) {
                    statusMsg = "Najpierw dokoncz nadawanie";
                    return;
                }
                freqMode = freqMode ? 0 : 1;
                saveSettings();
                applyRadio();
                statusMsg = freqMode ? "Glos na " + freqStr(voiceHz) + " MHz (bez digi i beaconow)" : "Glos jak LoRa APRS";
                return;
            case SI_FEDIT:
                freqBuf = freqStr(voiceHz);
                freqErr = "";
                screen  = SCR_FREQ;
                return;
            case SI_LSPEED:
                if (tx.active || recActive) {
                    statusMsg = "Najpierw dokoncz nadawanie";
                    return;
                }
                lspd = (lspd + 1) % 4;
                saveSettings();
                applyRadio();
                statusMsg = lspd ? String("Tylko na wlasnej cz.; oba T-Decki tak samo") : String("LoRa jak tracker");
                return;
            case SI_MAXSEC:  cfg.maxSecIdx = (cfg.maxSecIdx + 1) % 3; break;
            case SI_VOLUME:  cfg.volume = cfg.volume >= 10 ? 1 : cfg.volume + 1; break;
            case SI_MICGAIN: cfg.mic = (cfg.mic + 1) % 5; break;
            case SI_MICMODE:
                if (jobRunning || recActive) return;
                micMode = micMode ? 0 : 1;
                statusMsg = micMode ? "Oba mikrofony (TDM)" : "Tylko MIC1 (zwykly I2S)";
                break;
            case SI_EQ:      eq700 = eq700 ? 0 : 1; break;
            case SI_PF700:   pf700 = (pf700 + 1) % 4; break;
            case SI_MIX700:
                mix700 = mix700 ? 0 : 1;
                statusMsg = mix700 ? "Miekkie: mniej brzeczenia (tylko odsluch)" : "Zwykle brzmienie Codec2";
                break;
            case SI_RXALL:   cfg.rxAll = cfg.rxAll ? 0 : 1; break;
            case SI_TEST:
                if (recActive) {
                    stopRecording(true);        // test: zatrzymaj i odtworz
                } else {
                    startRecording("", true);   // ekran nagrywania; po nagraniu wraca do ustawien
                }
                return;
            case SI_TONE:
                if (!jobRunning && !recActive) {
                    playingSeq = -3;
                    startJob(JOB_TONE);
                    statusMsg = "Test glosnika: ton 1 kHz";
                }
                return;
            case SI_CLEAR:
                if (clearAskMs && millis() - clearAskMs < 5000) {
                    for (auto& m : msgs) SPIFFS.remove(fileName(m.seq));
                    msgs.clear();
                    clearAskMs = 0;
                    statusMsg = "Skasowane wszystkie";
                } else {
                    clearAskMs = millis();
                    statusMsg = "ENTER jeszcze raz = kasuj wszystkie";
                }
                return;
            default: return;
        }
        saveSettings();
    }

    // ------------------------------------------------------------------ klawisze


    void keyList(uint8_t k) {
        if (jobRunning && jobType == JOB_PLAY) {            // dowolny klawisz zatrzymuje odtwarzanie
            jobStop = true;
            return;
        }
        switch (k) {
            case 181: if (sel > 0) sel--; deleteAsk = -1; break;
            case 182: if (sel + 1 < (int)msgs.size()) sel++; deleteAsk = -1; break;
            case 13: case 183: playSelected(); break;
            case ' ':                                   // 18.11 (uzytkownik): spacja = nagrywaj, drugi raz = wyslij
            case 'r': case 'R': startRecording("", false); break;
            case 'n': case 'N': targetBuf = ""; screen = SCR_TARGET; break;
            case 't': case 'T':                         // "digi 434.855" <-> "bezp. 435.000" (D = dalej, WASD)
                if (tx.active || recActive) break;
                if (freqMode || cfg.route != 0) {       // bezposrednio -> digi na LoRa APRS
                    freqMode  = 0;
                    cfg.route = 0;
                } else {                                // digi -> bezposrednio na wlasnej czestotliwosci
                    freqMode  = 1;
                }
                saveSettings();
                applyRadio();
                statusMsg = "Trasa: " + routeFreqLabel();
                break;
            case 'u': case 'U': setSel = 0; screen = SCR_SETTINGS; break;
            case 'k': case 'K': deleteSelected(); break;
            case 'p': case 'P': resendSelected(); break;
            case 'x': case 'X': case 27: case 180: case 8: exitScreen(); break;
            default: break;
        }
    }

    void keyTarget(uint8_t k) {
        char c = (char)k;
        if (k == 13 || k == 183) {
            targetBuf.trim();
            targetBuf.toUpperCase();
            startRecording(targetBuf, false);
            if (screen == SCR_TARGET) screen = SCR_LIST;
        } else if (k == 27 || k == 180) {
            screen = SCR_LIST;
        } else if (k == 8) {
            if (targetBuf.length()) targetBuf.remove(targetBuf.length() - 1);
        } else if (((c >= '0' && c <= '9') || (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '-') &&
                   targetBuf.length() < TARGET_MAX) {
            targetBuf += (char)toupper(c);
        }
    }

    void keyRecord(uint8_t k) {
        if (k == 13 || k == 183 || k == ' ') stopRecording(true);  // 18.11: druga spacja = wyslij
        else if (k == 27 || k == 180 || k == 8) stopRecording(false);
        else if ((k == 't' || k == 'T') && freqMode == 0) recRouteDigi = !recRouteDigi;
    }

    char keyDigit(char c) {                     // jak w POCSAG: cyfry z liter W..C (bez Alt), O = 0, M = kropka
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

    void keyFreq(uint8_t k) {
        if (k == 13) {
            uint32_t hz;
            if (!parseFreq(freqBuf, hz)) {
                freqErr = "Zla czestotliwosc (150-960 MHz)";
                return;
            }
            voiceHz  = hz;
            freqMode = 1;
            saveSettings();
            applyRadio();
            screen    = SCR_SETTINGS;
            statusMsg = "Glos na " + freqStr(voiceHz) + " MHz";
        } else if (k == 27 || k == 180) {
            screen = SCR_SETTINGS;
        } else if (k == 8) {
            if (freqBuf.length()) freqBuf.remove(freqBuf.length() - 1);
            freqErr = "";
        } else {
            char c = keyDigit((char)k);
            if (((c >= '0' && c <= '9') || (c == '.' && freqBuf.indexOf('.') < 0)) && freqBuf.length() < 11) {
                freqBuf += c;
                freqErr = "";
            }
        }
    }

    void keySend(uint8_t k) {
        if (k == 27 || k == 180 || k == 8) {
            tx.active = false;
            tx.parts.clear();
            screen    = SCR_LIST;
            statusMsg = "Nadawanie przerwane";
        }
    }

    void keySettings(uint8_t k) {
        if (jobRunning && (jobType == JOB_PLAY || jobType == JOB_AB)) {
            jobStop = true;
            return;
        }
        switch (k) {
            case 181: setSel = (setSel + SETTINGS_ITEMS - 1) % SETTINGS_ITEMS; statusMsg = ""; break;
            case 182: setSel = (setSel + 1) % SETTINGS_ITEMS; statusMsg = ""; break;
            case 13: case 183: activateSetting(setSel); break;
            case 27: case 180: case 8:
                if (recActive) stopRecording(false);
                screen = SCR_LIST;
                statusMsg = "";
                break;
            default: break;
        }
    }

    // ------------------------------------------------------------------ API

    bool screenActive() {
        return active || (popupUntil && (int32_t)(popupUntil - millis()) > 0);
    }

    void enter() {
#ifdef HAS_POCSAG
        if (POCSAG_Utils::isActive()) return;
#endif
        infoOn = false;
        active      = true;
        screen      = SCR_LIST;
        popupUntil  = 0;
        statusMsg   = "";
        menuDisplay = 0;
        uiDirty     = true;
        applyRadio();
        wake();
    }

    bool ownFreq() {
        return ownActive;
    }

    bool exclusive() {                          // ekran GLOS otwarty: tracker stoi (bez beaconow, APRS, BT), zostaje czas z GPS
        return active || ownActive;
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
        wake();
        uiDirty = true;
        if (!active) {                          // powiadomienie: ENTER = odsluchaj, reszta zamyka
            bool play = (k == 13 || k == 183);
            popupUntil = 0;
            refreshDisplayTime = 0;
            if (play) {
                enter();
                sel = 0;
                playSelected();
            }
            return;
        }
        if (infoOn) {                           // 14.11: INFO - dowolny klawisz zamyka
            infoOn  = false;
            uiDirty = true;
            return;
        }
        if (screen != SCR_TARGET && screen != SCR_FREQ && (k == 'i' || k == 'I')) {
            infoOn = true;
            INFO_Screen::show(INFO_Screen::INFO_GLOS);
            return;
        }
        if (screen != SCR_TARGET && screen != SCR_FREQ) k = wasdKey(k);   // przy wpisywaniu znaku/MHz litery zostaja
        if (screen != SCR_TARGET && screen != SCR_FREQ && (k == 'q' || k == 'Q')) k = 27;   // 14.11: Q = wstecz
        if (screen != SCR_TARGET && k != 'k' && k != 'K' && k != 13) statusMsg = "";
        switch (screen) {
            case SCR_TARGET:    keyTarget(k); break;
            case SCR_RECORD:    keyRecord(k); break;
            case SCR_SEND:      keySend(k); break;
            case SCR_SETTINGS:  keySettings(k); break;
            case SCR_FREQ:      keyFreq(k); break;
            default:            keyList(k); break;
        }
    }

    void joystick(char key) {                   // z przerwania kulki: tylko do kolejki
        uint8_t k = (uint8_t)key;
        uint32_t t = millis();
        uint32_t gap = (k == 181 || k == 182) ? 130 : 250;    // jak blokada w joystick_utils
        if (k == joyLastKey && t - joyLastMs < gap) return;
        if (k != joyLastKey && t - joyLastMs < 60) return;
        joyLastKey = k;
        joyLastMs  = t;
        uint8_t next = (joyHead + 1) & 7;
        if (next == joyTail) return;
        joyQ[joyHead] = k;
        joyHead = next;
    }

    void buttonClick() {
        if (!active) {
            processKey((char)27);
            return;
        }
        if (screen == SCR_RECORD || screen == SCR_TARGET) return;
        processKey((char)182);
    }

    void buttonDouble() {
        processKey((char)27);
    }

    void buttonLongStart() {
        if (!active || screen != SCR_LIST || jobRunning || tx.active) return;
        pttRecording = true;
        startRecording("", false);
        if (screen != SCR_RECORD) pttRecording = false;
    }

    void buttonLongStop() {
        if (!pttRecording) return;
        pttRecording = false;
        stopRecording(true);
    }

    void setup() {
        loadSettings();
        loadList();
        memset(asmb, 0, sizeof(asmb));
        memset(ownIds, 0xFF, sizeof(ownIds));
        tx.active = false;
    }

    // Polecenia przez USB (11.11, testy nadawania/odbioru bez klawiatury): wiersz "#V POLECENIE"
    //   ENTER / EXIT, OWN <Hz> (wlasna czestotliwosc), CODEC <700C|1300|1600|2400|3200>, SEND <s> (nagraj i wyslij),
    //   PLAY (odtworz najnowsza), STATUS
    uint32_t    autoStopAt = 0;

    void serialCommand(String l) {             // wiersz "#V ..." z DIAG_Utils (14.11: jeden czytnik portu USB)
        {
            l.trim();
            if (!l.startsWith("#V ")) return;
            String cmd = l.substring(3);
            cmd.trim();
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "VOICE", "polecenie USB: %s", cmd.c_str());
            if (cmd == "ENTER") {
                if (!active) enter();
            } else if (cmd == "EXIT") {
                if (active) exitScreen();
            } else if (cmd.startsWith("OWN ")) {
                uint32_t hz = strtoul(cmd.substring(4).c_str(), nullptr, 10);
                if (hz >= 150000000UL && hz <= 960000000UL && !tx.active && !recActive) {
                    voiceHz  = hz;
                    freqMode = 1;
                    saveSettings();
                    applyRadio();
                }
            } else if (cmd.startsWith("CODEC ")) {
                String c = cmd.substring(6);
                c.trim();
                for (uint8_t m = 0; m < MODES; m++) if (c == modeName(m)) cfg.codec = m;
                saveSettings();
            } else if (cmd.startsWith("SEND ")) {
                int sec = cmd.substring(5).toInt();
                if (sec < 1) sec = 1;
                if (sec > 30) sec = 30;
                if (!active) enter();
                screen = SCR_LIST;
                startRecording("", false);
                if (recActive) autoStopAt = millis() + (uint32_t)sec * 1000UL;
            } else if (cmd == "PLAY") {
                if (!msgs.empty() && !jobRunning) {
                    sel = 0;
                    playSelected();
                }
            } else if (cmd == "STATUS") {
                logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "VOICE", "stan: ekran %s, czest %s MHz (%s), kodek %s, wiadomosci %u, nadawanie %s",
                           active ? "GLOS" : "tracker", freqStr(ownActive ? voiceHz : aprsHz()).c_str(),
                           ownActive ? "wlasna" : "LoRa APRS", modeName(cfg.codec), (unsigned)msgs.size(), tx.active ? "tak" : "nie");
                logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "VOICE", "ustawienia: czest. %s (%lu Hz), LoRa wl. %u, trasa %s, glosnosc %u, mikrofon %u, kor. %u, brzm. %u, postf. %u, maks %u s",
                           freqMode ? "wlasna" : "jak LoRa", (unsigned long)voiceHz, (unsigned)lspd, cfg.route ? "bezp." : "digi",
                           (unsigned)cfg.volume, (unsigned)cfg.mic, (unsigned)eq700, (unsigned)mix700, (unsigned)pf700, (unsigned)MAXSEC_TAB[cfg.maxSecIdx]);
            }
            #ifdef DEV_DIAG
            else if (cmd == "TEST") {                   // 19.11 testy: "Test: nagraj i porownaj" z ustawien (bez klawiszy)
                if (!jobRunning && !recActive && !tx.active) {
                    if (!active) enter();
                    screen = SCR_SETTINGS;
                    setSel = SI_TEST;
                    activateSetting(SI_TEST);
                }
            } else if (cmd == "APRSF") {                  // 19.11 testy: z powrotem "czestotliwosc jak LoRa APRS"
                if (!tx.active && !recActive) {
                    freqMode = 0;
                    saveSettings();
                    applyRadio();
                }
            } else if (cmd.startsWith("VOL ")) {        // 19.11 testy: glosnosc odsluchu 1..10
                int v = cmd.substring(4).toInt();
                if (v >= 1 && v <= 10) {
                    cfg.volume = (uint8_t)v;
                    saveSettings();
                }
            } else if (cmd == "DUMP") {                 // 19.11 testy: najnowsza wiadomosc (plik) przez USB, "#VM n base64"
                if (!msgs.empty()) {
                    File f = SPIFFS.open(fileName(msgs[0].seq), "r");
                    if (f) {
                        static uint8_t blk[120];
                        static char line[200];
                        uint32_t idx = 0, total = 0;
                        while (f.available()) {
                            const int n = f.read(blk, sizeof(blk));
                            if (n <= 0) break;
                            const size_t L = b64(blk, (size_t)n, line);
                            line[L] = 0;
                            Serial.printf("#VM %lu %s\n", (unsigned long)idx++, line);
                            total += (uint32_t)n;
                            if ((idx & 7) == 0) delay(5);
                        }
                        f.close();
                        Serial.printf("#VMEND %lu %lu\n", (unsigned long)total, (unsigned long)idx);
                    }
                }
            }
            #endif
        }
    }

    void loop() {
        #ifdef DEV_DIAG
            if (recActive && autoStopAt && (int32_t)(millis() - autoStopAt) >= 0) {   // "#V SEND n": koniec nagrania
                autoStopAt = 0;
                stopRecording(true);
            }
        #endif
        if (jobRunning && jobType != JOB_BEEP) vTaskDelay(2);     // audio na rdzeniu 0: petla trackera (rdzen 1) nie mieli bez przerwy
        uint32_t nowMs = millis();
        if (statusMsg.length() && statusMsg == statusShown && nowMs - statusMs > 3000) {
            statusMsg  = "";                    // po 3 s legenda; potwierdzenia kasowania tez wygasaja
            deleteAsk  = -1;
            clearAskMs = 0;
            uiDirty    = true;
        }
        while (joyTail != joyHead) {
            uint8_t k = joyQ[joyTail];
            joyTail = (joyTail + 1) & 7;
            if (screenActive()) processKey((char)k);
        }
        for (auto& a : asmb) if (a.used && nowMs - a.lastMs > ASM_TIMEOUT_MS) finalizeAsm(a);
        txStep();
        if (!jobRunning && cpuHigh && !recActive) {
            setCpuFrequencyMhz(80);             // jak w trackerze (POWER_Utils::lowerCpuFrequency)
            cpuHigh = false;
            if (jobFailed) statusMsg = "Blad audio (I2S/kodek)";
            uiDirty = true;
        }
        // Bez okresowego odswiezania ekranu w trakcie nagrywania i odtwarzania: kazde przeslanie obrazu (153 KB po SPI,
        // ~67 ms) psulo probki I2S z mikrofonu - zrzut 11.11: trzaski dokladnie co 0,2 s, w rytmie wskaznika poziomu.
        if (recActive) {
            if (!jobRunning || jobFrames >= jobMaxFrames) stopRecording(true);     // limit czasu albo blad: dalej jak po ENTER
        }
        if (popupUntil && (int32_t)(popupUntil - nowMs) <= 0) {
            popupUntil = 0;
            if (!active) refreshDisplayTime = 0;
        }
        bool recording = recActive && jobRunning && jobType == JOB_RECORD;
        if (recording && screen == SCR_RECORD && screenActive() && recSecondsLeft() != shownLeft)
            drawCountdown(true);                // raz na sekunde tylko prostokat odliczania
        if (uiDirty && screenActive() && nowMs - lastDrawMs > 60 && !recording) draw();
    }

}

#endif
