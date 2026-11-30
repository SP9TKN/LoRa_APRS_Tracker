/* APRS 2m: odbior APRS (AX.25 AFSK 1200) - opis w include/aprs2_utils.h. SP9TKN 2026.
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 */

#include "aprs2_utils.h"

#ifdef HAS_APRS2

#include <APRSPacketLib.h>
#include <Preferences.h>
#include <SPIFFS.h>
#include <TinyGPS++.h>
#include <TimeLib.h>
#include <logger.h>
#include <esp_heap_caps.h>
#include <mbedtls/base64.h>
#include "ax25_dec.h"
#include "configuration.h"
#include "aprs_sym.h"                   // 21.11: graficzne symbole APRS
#include "save_core.h"                  // 22.11: rdzen zapisu w tle
#include "fs_check.h"                   // 23.11: zapis pliku z kontrola rozmiaru (SPIFFS ucina koncowke)
#include "tft_canvas_utils.h"
#include "radio70_utils.h"
#include "map_utils.h"
#include "info_screen.h"
#include "notification_utils.h"
#include "utils.h"
#include "aprs_comment.h"                   // 21.11: pogoda / komentarz czytelnie (jak LoRa APRS)
#ifdef HAS_SAT
    #include "sat_utils.h"
#endif

extern TinyGPSPlus      gps;
extern logging::Logger  logger;
extern int              menuDisplay;
extern uint32_t         refreshDisplayTime;
extern Configuration    Config;
extern uint8_t          myBeaconsIndex;

namespace APRS2_Utils {

    // ------------------------------------------------------------------ dane (PSRAM)

    struct Sta {
        char     call[10];
        int32_t  lat, lon;                          // [1e-7 st.]
        bool     hasPos;
        char     sym[3];                            // tabela + kod symbolu APRS
        char     comment[48];
        char     via[24];                           // ostatnia sciezka (digi z bitem H) albo pusto = bezposrednio
        uint32_t seen, utc;
        uint16_t pkts;
        int16_t  rssi;
        uint8_t  src;
        bool     direct;
        int16_t  course, speed;                     // [st.], [km/h]
        int32_t  alt;                               // [m]
    };
    struct Pkt {
        uint32_t seen, utc;
        int16_t  rssi;
        uint8_t  src;
        char     tag[13];
        char     text[170];
    };
    struct Msg {
        char     from[10], to[10];
        char     text[70];
        uint32_t seen, utc;
        bool     toMe, read;
        uint8_t  src;
        uint8_t  rep;                               // 21.11: powtorzenia tej samej wiadomosci (bajt wyrownania - plik zgodny)
    };
    const int STA_MAX = 300, PKT_MAX = 120, MSG_MAX = 60;
    Sta*     sta = nullptr;
    Pkt*     pkt = nullptr;
    Msg*     msg = nullptr;
    int      staN = 0, pktN = 0, pktHead = 0, msgN = 0;
    bool     dataLoaded = false, dataDirty = false;
    uint32_t saveMs = 0;
    const char* FILE_A = "/aprs2.bin";
    const char* FILE_AT = "/aprs2.tmp";
    uint32_t nFrames = 0;

    uint32_t opNow() { return MAP_Utils::opNow(); }
    uint32_t utcNow() { return MAP_Utils::clockOk() ? (uint32_t)::now() : 0; }

    bool alloc() {
        if (!sta) sta = (Sta*)heap_caps_calloc(STA_MAX, sizeof(Sta), MALLOC_CAP_SPIRAM);
        if (!pkt) pkt = (Pkt*)heap_caps_calloc(PKT_MAX, sizeof(Pkt), MALLOC_CAP_SPIRAM);
        if (!msg) msg = (Msg*)heap_caps_calloc(MSG_MAX, sizeof(Msg), MALLOC_CAP_SPIRAM);
        return sta && pkt && msg;
    }

    bool strOk(const char* s, int cap) {
        for (int i = 0; i < cap; i++) {
            if (!s[i]) return true;
            if ((uint8_t)s[i] < 32 || (uint8_t)s[i] > 126) return false;
        }
        return false;
    }

    bool staOk(const Sta& s) {                      // walidacja rekordu z pliku (jak w MESH)
        if (!strOk(s.call, sizeof(s.call)) || !s.call[0] || !strOk(s.comment, sizeof(s.comment)) || !strOk(s.via, sizeof(s.via)))
            return false;
        if ((uint8_t)s.hasPos > 1 || (uint8_t)s.direct > 1 || s.src > 3) return false;
        if (s.hasPos && (s.lat > 900000000 || s.lat < -900000000 || s.lon > 1800000000 || s.lon < -1800000000)) return false;
        return s.rssi <= 20 && s.rssi >= -200;
    }

    bool msgOk(const Msg& m) {
        return strOk(m.from, sizeof(m.from)) && strOk(m.to, sizeof(m.to)) && strOk(m.text, sizeof(m.text)) && m.src <= 3 &&
               (uint8_t)m.toMe <= 1 && (uint8_t)m.read <= 1;
    }

    struct FHdr { char magic[4]; uint16_t ver, ssz, msz, staN, msgN, pad; };

    void load() {
        const char* p = SPIFFS.exists(FILE_A) ? FILE_A : (SPIFFS.exists(FILE_AT) ? FILE_AT : nullptr);
        if (!p) return;
        File f = SPIFFS.open(p, FILE_READ);
        if (!f) return;
        FHdr h;
        staN = msgN = 0;
        if (f.read((uint8_t*)&h, sizeof(h)) == sizeof(h) && !memcmp(h.magic, "AP2S", 4) && h.ver == 1 && h.ssz == sizeof(Sta) &&
            h.msz == sizeof(Msg) && h.staN <= STA_MAX && h.msgN <= MSG_MAX) {
            for (int i = 0; i < h.staN; i++) {
                if (f.read((uint8_t*)&sta[staN], sizeof(Sta)) != sizeof(Sta)) break;
                if (staOk(sta[staN])) staN++;
            }
            for (int i = 0; i < h.msgN; i++) {
                if (f.read((uint8_t*)&msg[msgN], sizeof(Msg)) != sizeof(Msg)) break;
                if (msgOk(msg[msgN])) msgN++;
            }
        }
        f.close();
    }

    uint8_t*      svBuf = nullptr;
    size_t        svLen = 0;
    volatile bool svBusy = false;

    void svWrite() {                                // 23.11: zapis z kontrola rozmiaru (fs_check.h), paczki z przerwa
        if (!fsWriteChecked(SPIFFS, FILE_AT, svBuf, svLen, 3, nullptr, 4)) {
            SPIFFS.remove(FILE_AT);
            dataDirty = true;
            return;
        }
        SPIFFS.remove(FILE_A);
        SPIFFS.rename(FILE_AT, FILE_A);
    }

    void svTask(void*) {
        svWrite();
        svBusy = false;
        vTaskDelete(nullptr);
    }

    void save() {                                   // obraz w PSRAM, zapis w tle (jak MESH)
        if (!sta || svBusy) return;
        if (!svBuf) svBuf = (uint8_t*)heap_caps_malloc(sizeof(FHdr) + sizeof(Sta) * STA_MAX + sizeof(Msg) * MSG_MAX, MALLOC_CAP_SPIRAM);
        if (!svBuf) return;
        FHdr h = {{'A', 'P', '2', 'S'}, 1, (uint16_t)sizeof(Sta), (uint16_t)sizeof(Msg), (uint16_t)staN, (uint16_t)msgN, 0};
        size_t o = 0;
        memcpy(svBuf, &h, sizeof(h));
        o += sizeof(h);
        memcpy(svBuf + o, sta, sizeof(Sta) * staN);
        o += sizeof(Sta) * staN;
        memcpy(svBuf + o, msg, sizeof(Msg) * msgN);
        o += sizeof(Msg) * msgN;
        svLen = o;
        dataDirty = false;
        saveMs = millis();
        svBusy = true;
        if (xTaskCreatePinnedToCore(svTask, "a2save", 4096, nullptr, 1, nullptr, g_saveCore) != pdPASS) {
            svWrite();
            svBusy = false;
        }
    }

    bool ensureData() {
        if (dataLoaded) return sta != nullptr;
        if (!alloc()) return false;
        load();
        dataLoaded = true;
        return true;
    }

    // ------------------------------------------------------------------ odbior: ramka -> listy

    String myCall() { return Config.beacons[myBeaconsIndex].callsign; }

    bool myPos(double& la, double& lo) {            // GPS albo QTH zapisane w Satelitach
        if (gps.location.isValid() && gps.location.age() < 120000) {
            la = gps.location.lat();
            lo = gps.location.lng();
            return true;
        }
        static bool rd = false;
        static double qa = 0, qo = 0;
        if (!rd) {
            rd = true;
            Preferences p;
            if (p.begin("sat", true)) {
                qa = p.getDouble("qla", 0);
                qo = p.getDouble("qlo", 0);
                p.end();
            }
        }
        if (qa == 0 && qo == 0) return false;
        la = qa;
        lo = qo;
        return true;
    }

    Sta* staFind(const char* call) {
        for (int i = 0; i < staN; i++) if (!strcmp(sta[i].call, call)) return &sta[i];
        return nullptr;
    }

    Sta* staGet(const char* call) {
        Sta* s = staFind(call);
        if (s) return s;
        int slot = staN;
        if (staN >= STA_MAX) {                      // pelna lista: najdawniej slyszana wypada
            slot = 0;
            for (int i = 1; i < staN; i++) if (sta[i].seen < sta[slot].seen) slot = i;
        } else {
            staN++;
        }
        s = &sta[slot];
        memset(s, 0, sizeof(Sta));
        snprintf(s->call, sizeof(s->call), "%s", call);
        s->course = -1;
        s->alt = INT32_MIN;
        return s;
    }

    void copyClean(char* dst, int cap, const String& s) {     // drukowalne ASCII
        int o = 0;
        for (unsigned i = 0; i < s.length() && o < cap - 1; i++) {
            const uint8_t c = (uint8_t)s[i];
            dst[o++] = (c >= 32 && c < 127) ? (char)c : '?';
        }
        dst[o] = 0;
        while (o && dst[o - 1] == ' ') dst[--o] = 0;
    }

    // stan biezacy i dekoder
    AX25::Decoder dec;
    AX25::Decoder bg;
    uint8_t  curSrc = SRC_RADIO;                    // zrodlo ramek z dekodera glownego
    uint8_t  bgSrc = SRC_SSTV;
    char     bgTag[13] = "";
    uint32_t bgN = 0;
    String   bgLastS;
    int16_t  rxRssi = -127;
    int      unread = 0;
    String   note;
    uint32_t noteMs = 0;
    bool     uiDirty = true;
    bool     active = false;

    void say(const String& s) {
        note = s;
        noteMs = millis();
        uiDirty = true;
    }

    void msgBeep();                                 // ponizej (glosnosc modulu)

    void onFrameSrc(const AX25::Frame& f, uint8_t src, const char* tag) {
        if (!ensureData()) return;
        nFrames++;
        Pkt& p = pkt[pktHead];                      // pakiet (pierscien, tylko RAM)
        pktHead = (pktHead + 1) % PKT_MAX;
        if (pktN < PKT_MAX) pktN++;
        memset(&p, 0, sizeof(p));
        p.seen = opNow();
        p.utc = utcNow();
        p.rssi = rxRssi;
        p.src = src;
        snprintf(p.tag, sizeof(p.tag), "%s", tag ? tag : "");
        {                                           // celowo obciete do 169 znakow (dluzsze pakiety: koniec w szczegolach nie jest potrzebny)
            const size_t l = strnlen(f.disp, sizeof(p.text) - 1);
            memcpy(p.text, f.disp, l);
            p.text[l] = 0;
        }
        // 21.11 (uzytkownik: wiadomosci): ramka przez bramke ("}SRC>DST,...:info" - z internetu / innej sieci) - nadawca,
        // pozycja i wiadomosc z wnetrza ramki; bramka (zewnetrzny nadawca) jako "przez"
        String tn = String(f.tnc2);
        char sender[10];
        snprintf(sender, sizeof(sender), "%s", f.src);
        bool third = false;
        if (f.infoLen > 4 && f.tnc2[f.infoOff] == '}') {
            const String inner = tn.substring(f.infoOff + 1);
            const int gt = inner.indexOf('>'), co = inner.indexOf(':');
            if (gt > 0 && gt < 10 && co > gt) {
                bool okc = true;
                for (int i = 0; i < gt; i++) {
                    const char ch = inner[i];
                    if (!((ch >= 'A' && ch <= 'Z') || (ch >= '0' && ch <= '9') || ch == '-')) okc = false;
                }
                if (okc) {
                    snprintf(sender, sizeof(sender), "%s", inner.substring(0, gt).c_str());
                    tn = inner;
                    third = true;
                }
            }
        }
        // stacja nadawcy
        Sta* s = staGet(sender);
        s->seen = p.seen;
        s->utc = p.utc;
        s->rssi = rxRssi;
        s->src = src;
        if (s->pkts < 65535) s->pkts++;
        snprintf(s->via, sizeof(s->via), "%s", third ? f.src : f.via);   // 21.11: ostatni prawdziwy digi / bramka
        s->direct = s->via[0] == 0;
        dataDirty = true;
        // APRS: ta sama biblioteka co LoRa APRS (pozycja, Mic-E, wiadomosci, status)
        APRSPacket a = APRSPacketLib::processReceivedPacket(tn, rxRssi, 0, 0);
        if ((a.type == 0 || a.type == 4) && fabsf(a.latitude) <= 90.0f && fabsf(a.longitude) <= 180.0f &&
            (a.latitude != 0.0f || a.longitude != 0.0f)) {
            s->lat = (int32_t)lroundf(a.latitude * 1e7f);
            s->lon = (int32_t)lroundf(a.longitude * 1e7f);
            s->hasPos = true;
            s->sym[0] = a.overlay.length() ? a.overlay[0] : '/';
            s->sym[1] = a.symbol.length() ? a.symbol[0] : '>';
            s->sym[2] = 0;
            // 21.11 (uzytkownik: "jak jakas stacja wysyla dane pogodowe to badz laskaw je zdekodowac"): jak LoRa APRS
            copyClean(s->comment, sizeof(s->comment), APRS_COMMENT::readable(a.payload, a.symbol, a.type, a.course, a.speed));
            s->course = (int16_t)a.course;
            s->speed = (int16_t)a.speed;
            s->alt = a.altitude ? a.altitude : INT32_MIN;
            MAP_Utils::meshRefresh();
        } else if (a.type == 2) {
            copyClean(s->comment, sizeof(s->comment), a.payload);
        } else if (a.type == 6) {                   // 21.11: pogoda bez pozycji ("_MMDDHHMMc220s004g005t077...")
            String wxd;
            APRS_COMMENT::Weather wx;
            if (APRS_COMMENT::positionlessWeather(a.payload, wxd) && APRS_COMMENT::parseWeather(wxd, "_", 0, 0, wx)) {
                copyClean(s->comment, sizeof(s->comment), APRS_COMMENT::weatherShort(wx));
                s->sym[0] = '/';
                s->sym[1] = '_';
                s->sym[2] = 0;
            }
        } else if (a.type == 1) {                   // wiadomosc
            String to = a.addressee;
            to.trim();
            String text = a.payload;
            const int br = text.indexOf('{');       // numer wiadomosci {12 - bez niego
            if (br >= 0) text = text.substring(0, br);
            // 21.11 (uzytkownik: "jak wyswietla wiadomosci?"): ack/rej tylko w pakietach; powtorki = jeden wpis z licznikiem
            String tl = text;
            tl.trim();
            bool add = !(br < 0 && tl.length() <= 8 && (tl.startsWith("ack") || tl.startsWith("rej")));
            if (add && to.equalsIgnoreCase(sender) && (tl.startsWith("PARM.") || tl.startsWith("UNIT.") || tl.startsWith("EQNS.") ||
                                                      tl.startsWith("BITS.")))
                add = false;                        // 21.11: definicje telemetrii (stacja do siebie) - tylko w pakietach
            char tc[sizeof(Msg::text)], toc[sizeof(Msg::to)];
            copyClean(tc, sizeof(tc), text);
            copyClean(toc, sizeof(toc), to);
            for (int i = msgN - 1; add && i >= 0 && i >= msgN - 20; i--) {
                Msg& o = msg[i];
                if (strcmp(o.from, sender) || strcmp(o.to, toc) || strcmp(o.text, tc)) continue;
                if (p.seen - o.seen > 1800) break;
                o.seen = p.seen;                    // ta sama wiadomosc w ciagu 30 min: tylko czas i licznik
                o.utc = p.utc;
                if (o.rep < 255) o.rep++;
                dataDirty = true;
                add = false;
            }
            if (add) {
            if (msgN == MSG_MAX) {
                memmove(msg, msg + 1, sizeof(Msg) * (MSG_MAX - 1));
                msgN--;
            }
            Msg& m = msg[msgN++];
            memset(&m, 0, sizeof(m));
            snprintf(m.from, sizeof(m.from), "%s", sender);
            copyClean(m.to, sizeof(m.to), to);
            copyClean(m.text, sizeof(m.text), text);
            m.seen = p.seen;
            m.utc = p.utc;
            m.src = src;
            m.toMe = to.equalsIgnoreCase(myCall());
            m.read = !m.toMe;
            if (m.toMe) {
                unread++;
                msgBeep();
                say("APRS 2m: wiadomosc od " + String(sender));
            }
            }                                       // add
        }
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "APRS2", "%s", f.disp);
        #ifdef DEV_DIAG
            Serial.printf("#A2RX %s\n", f.disp);
        #endif
        uiDirty = true;
    }

    bool     satMode = false;                       // 21.11: Satelity > P - czestotliwosc satelity z Dopplerem (SAT_Utils)
    char     satName[13] = "";

    void onFrame(const AX25::Frame& f, void*) { onFrameSrc(f, curSrc, satMode ? satName : nullptr); }

    void onBgFrame(const AX25::Frame& f, void*) {
        onFrameSrc(f, bgSrc, bgTag);
        bgN++;
        bgLastS = f.disp;
    }

    // ------------------------------------------------------------------ dekoder w tle (SSTV / satelity)

    bool bgReady = false;

    void bgBegin(uint8_t src, const char* tag) {
        ensureData();
        bgReady = true;
        bgSrc = src;
        snprintf(bgTag, sizeof(bgTag), "%s", tag ? tag : "");
        bg.init(16000.0f, onBgFrame, nullptr);
        bgN = 0;
        bgLastS = "";
    }

    uint64_t decUs = 0, decSmp = 0, bgUs = 0, bgSmp = 0;      // koszt dekoderow (us / probki 16 kHz) - #A2 (22.11: 64 bity -
                                                               // 32 bity przekrecaly sie po ~3,5 h: cpu_dek 6 % zamiast ~34 %)

    void bgFeed(const int16_t* x, int n) {
        const uint32_t t0 = micros();
        bg.feed(x, n);
        bgUs += micros() - t0;
        bgSmp += n;
    }

    void bgEnd() {
        if (dataDirty && !active) save();
    }

    uint32_t bgFrames() { return bgN; }
    String bgLast() { return bgLastS; }
    int unreadToMe() { return unread; }

    // ------------------------------------------------------------------ odbiornik (Radio70)

    struct Preset { uint32_t hz; uint8_t w; const char* name; };
    const Preset PRE[] = {
        {144800000UL, 3, "APRS 2 m (SX1262 - eksperyment)"},       // 21.11 wieczor: filtr 29,3 kHz / 17,5 kHz (szer. 3)
                                                                    // - test na zywo vs AprsBOX: kopie digipeatera referencyjnego 78 % (39/25: 49 %)
        {145825000UL, 2, "ISS APRS 2 m (eksperyment)"},
        {437825000UL, 2, "ISS APRS 70 cm"},
        {432500000UL, 1, "70 cm 432,500"},
        {434300000UL, 1, "test 70 cm 434,300"},
    };
    const int PRE_N = sizeof(PRE) / sizeof(PRE[0]);
    int      preIdx = 0;
    uint8_t  srcSel = SRC_RADIO;                    // radio / mikrofon
    uint8_t  vol = 3;                               // 21.11: glosnosc wlasna (2 m niezalezne od 70 cm); 0 = cisza (dekoder slyszy i tak)
    int16_t  sqDbm = -96;                           // 21.11 (uzytkownik: "brakuje mi sql w aprs2m"): blokada glosnika (K/L)
    bool     radioOn = false;
    String   radioErr;
    uint32_t cusHz = 0;                             // 21.11: wlasna czestotliwosc (C) = pozycja PRE_N na liscie F
    uint32_t satHz = 0, satTuned = 0, satNowHz = 0;
    uint8_t  satW = 2;
    uint32_t satTickMs = 0;
    String   satLine;

    bool     isCus() { return preIdx >= PRE_N; }
    uint32_t curHz() { return satMode ? (satNowHz ? satNowHz : satHz) : (isCus() ? cusHz : PRE[preIdx].hz); }
    uint8_t  curW()  { return satMode ? satW : (isCus() ? 2 : PRE[preIdx].w); }

    String mhzTxt(uint32_t hz) {
        char b[16];
        snprintf(b, sizeof(b), "%u,%03u", (unsigned)(hz / 1000000UL), (unsigned)((hz % 1000000UL) / 1000UL));
        return String(b);
    }

    String curName() {
        if (satMode) return String(satName) + " " + mhzTxt(satHz) + " MHz (Doppler)";
        if (isCus()) return "wlasna " + mhzTxt(cusHz) + " MHz" + (cusHz < 300000000UL ? " (2 m - eksperyment)" : "");
        return String(PRE[preIdx].name);
    }

    void msgBeep() {                                // 21.11: przy glosnosci 0 bez sygnalu (uzytkownik: "wylacz dzwieki")
        if (!vol) return;
        if (RADIO70_Utils::extActive()) RADIO70_Utils::extBeep(1000, 150);     // glosnik nalezy do silnika radia
        else if (!RADIO70_Utils::isActive()) NOTIFICATION_Utils::messageBeep();
    }

    void loadCfg() {
        Preferences p;
        if (!p.begin("aprs2", true)) return;
        uint8_t p2v = p.getUChar("vol", 3);
        int16_t p2sq = p.getShort("sq", -96);
        if (p2v > 10) p2v = 3;
        if (p2sq < -130 || p2sq > -40) p2sq = -96;
        preIdx = p.getUChar("pre", 0);
        cusHz = p.getUInt("cus", 0);
        if (cusHz && !((cusHz >= 144000000UL && cusHz <= 148000000UL) || (cusHz >= 430000000UL && cusHz <= 447000000UL))) cusHz = 0;
        if (preIdx > PRE_N || (preIdx == PRE_N && !cusHz)) preIdx = 0;
        srcSel = p.getUChar("src", SRC_RADIO) == SRC_MIC ? SRC_MIC : SRC_RADIO;
        p.end();
        vol = p2v;                                  // 21.11: glosnosc wlasna APRS 2m (skala jak Radio70)
        sqDbm = p2sq;
    }

    void saveCfg() {
        Preferences p;
        if (!p.begin("aprs2", false)) return;
        p.putUChar("pre", (uint8_t)preIdx);
        p.putUInt("cus", cusHz);
        p.putUChar("src", srcSel);
        p.putUChar("vol", vol);
        p.putShort("sq", sqDbm);
        p.end();
    }

    void radioStart() {
        if (radioOn) {
            RADIO70_Utils::extEnd();
            radioOn = false;
        }
        radioErr = "";
        const bool mic = !satMode && srcSel == SRC_MIC;     // satelita: zawsze odbiornik T-Decka
        if (!RADIO70_Utils::extBegin(satMode ? satHz : curHz(), curW(), -9, vol, mic ? 1 : 0)) {
            radioErr = "radio nie wystartowalo";
            return;
        }
        RADIO70_Utils::extSetSql(sqDbm);            // 21.11: blokada tylko dla glosnika (K/L)
        RADIO70_Utils::extTapNoSql(true);           // dekoder dostaje zawsze (bez blokady)
        radioOn = true;
        curSrc = satMode ? SRC_SAT : srcSel;
        satTuned = satHz;
        dec.init(16000.0f, onFrame, nullptr);
    }

    void radioStop() {
        if (!radioOn) return;
        RADIO70_Utils::extEnd();
        radioOn = false;
    }

    // 21.11: przy odbiorze z radia silnik Radio70 (drugi rdzen) trzyma wspolna szyne SPI (radio + ekran): obraz idzie
    // przez zadanie radia kawalkami miedzy probkami (bez luk w fonii, pelny ekran ~0,15 s), polecenia ST7789 z szyna.
    // Bezposredni push() z petli glownej rownolegle z zadaniem = zawieszenie (test 21.11 09:14).
    bool engScreen() { return radioOn && RADIO70_Utils::extActive() && RADIO70_Utils::extSource() == 0; }

    void scrRect(int x, int y, int w, int h) {
        if (engScreen()) RADIO70_Utils::extRect(x, x + w, y, y + h);
        else if (x <= 0 && y <= 0 && w >= 320 && h >= 240) TFTCANVAS_Utils::push();
        else TFTCANVAS_Utils::pushRegion(x, y, w, h);
    }

    void scrPush() { scrRect(0, 0, 320, 240); }

    void scrInvalidate() {
        if (!engScreen()) {
            TFTCANVAS_Utils::invalidate();
        } else if (RADIO70_Utils::extBusTake(200)) {
            TFTCANVAS_Utils::invalidate();
            RADIO70_Utils::extBusGive();
        }
    }

    // ------------------------------------------------------------------ ekran

    enum View : uint8_t { V_STA, V_PKT, V_MSG };
    enum Scr : uint8_t { S_LIST, S_DETAIL, S_MAP, S_INFO, S_ASK, S_FREQ };
    String   fIn;                                   // 21.11: C = wlasna czestotliwosc (wpisywana w MHz)
    View     view = V_STA;
    Scr      scr = S_LIST, mapBack = S_LIST;
    bool textEntry() { return scr == S_FREQ; }                                     // 29.11: Kulka "tylko pisanie"
    int      sel = 0, top = 0, detTop = 0;
    char     selCall[10] = "";                      // 21.11: znak stacji pod kursorem (lista sortowana przy kazdej ramce)
    uint8_t  sortMode = 0;                          // O: 0 ostatnio, 1 odleglosc, 2 znak
    bool     startReq = false;
    uint32_t drawMs = 0;
    int16_t  order[STA_MAX];
    const uint16_t C_DIM = 0x8410, C_SEL = 0x0410, C_DIR = 0x07E0, C_DIGI = 0xFFE0, C_SATC = 0x07FF;

    Adafruit_GFX& g() { return TFTCANVAS_Utils::gfx(); }

    void txt(int x, int y, const String& s, uint16_t col) {
        TFTCANVAS_Utils::fontSmall();
        g().setTextColor(col);
        g().setCursor(x, y);
        g().print(s);
    }

    String ago(uint32_t seen) {
        const uint32_t t = opNow(), s = t > seen ? t - seen : 0;
        if (s < 60) return String(s) + "s";
        if (s < 3600) return String(s / 60) + "m";
        if (s < 86400) return String(s / 3600) + "h";
        return String(s / 86400) + "d";
    }

    const char* const DIR8[8] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"};

    bool distTo(const Sta& s, double& km, int& az) {
        double la, lo;
        if (!s.hasPos || !myPos(la, lo)) return false;
        const double sla = s.lat * 1e-7, slo = s.lon * 1e-7;
        const double dy = (sla - la) * 111.132, dx = (slo - lo) * 111.320 * cos(la * DEG_TO_RAD);
        km = sqrt(dx * dx + dy * dy);
        int a = (int)lround(atan2(dx, dy) * RAD_TO_DEG);
        if (a < 0) a += 360;
        az = a;
        return true;
    }

    String distStr(const Sta& s) {
        double km;
        int az;
        if (!distTo(s, km, az)) return String(s.hasPos ? "poz" : "");
        return (km < 10 ? String(km, 1) : String((int)lround(km))) + " km " + DIR8[((az + 22) / 45) % 8];
    }

    uint16_t staCol(const Sta& s) {
        if (s.src == SRC_SAT || s.src == SRC_SSTV || s.src == SRC_R70) return C_SATC;
        return s.direct ? C_DIR : C_DIGI;
    }

    int sortSta() {
        for (int i = 0; i < staN; i++) order[i] = (int16_t)i;
        static float key[STA_MAX];
        for (int i = 0; i < staN; i++) {
            double km;
            int az;
            if (sortMode == 1) key[i] = distTo(sta[i], km, az) ? (float)km : 1e9f;
            else if (sortMode == 2) key[i] = 0;
            else key[i] = -(float)sta[i].seen;
        }
        for (int a = 1; a < staN; a++) {
            const int16_t v = order[a];
            int b = a - 1;
            while (b >= 0 && (sortMode == 2 ? strcmp(sta[order[b]].call, sta[v].call) > 0 : key[order[b]] > key[v])) {
                order[b + 1] = order[b];
                b--;
            }
            order[b + 1] = v;
        }
        return staN;
    }

    // 21.11: lista stacji sortuje sie od nowa przy kazdej ramce (ostatnio slyszane na gorze) - kursor stal na numerze
    // wiersza, a stacje przesuwaly sie pod nim (ENTER otwieral inna stacje). Kursor trzyma sie znaku stacji.
    void selSync(int n) {                           // po sortSta(): kursor na zapamietanej stacji
        if (view != V_STA || !selCall[0]) return;
        for (int i = 0; i < n; i++)
            if (!strcmp(sta[order[i]].call, selCall)) {
                sel = i;
                return;
            }
    }

    void selKeep() {                                // po ruchu kursora: zapamietaj stacje (kolejnosc z ostatniego obrazu)
        if (view == V_STA && sel >= 0 && sel < staN) snprintf(selCall, sizeof(selCall), "%s", sta[order[sel]].call);
        else selCall[0] = 0;
    }

    int msgAt(int i) { return msgN - 1 - i; }       // od najnowszej
    int pktAt(int i) { return (pktHead - 1 - i + PKT_MAX * 2) % PKT_MAX; }

    void header() {
        g().fillRect(0, 0, 320, 18, 0x0410);
        TFTCANVAS_Utils::fontNormal();
        g().setTextColor(0xFFFF);
        g().setCursor(4, 14);
        g().print(view == V_STA ? "APRS 2m: " + String(staN) : (view == V_PKT ? "PAKIETY: " + String(pktN) : "WIADOMOSCI: " + String(msgN)));
        const bool sig = radioOn && RADIO70_Utils::extSignal();
        g().fillCircle(310, 9, 4, sig ? 0x07E0 : 0x2104);
        if (unread) txt(256, 6, "T:" + String(unread), 0xFFE0);
        if (sortMode && view == V_STA) txt(176, 6, sortMode == 1 ? "odleglosc" : "znak", 0x07FF);
        String l = satMode ? (satLine.length() ? satLine : curName())
                           : (srcSel == SRC_MIC ? String("mikrofon (radio zewnetrzne)") : curName());
        if (radioOn) l += "  " + String((int)lround(RADIO70_Utils::extRssi())) + " dBm";
        if (radioErr.length()) l = radioErr;
        txt(2, 22, l.substring(0, 53), radioErr.length() ? 0xFD20 : C_DIM);
    }

    void bottom(const String& a, const String& b) {
        g().fillRect(0, 216, 320, 24, 0x39E7);
        const bool n = note.length() && millis() - noteMs < 4000;
        txt(2, 218, (n ? note : a).substring(0, 53), n ? 0xFFE0 : 0xFFFF);
        txt(2, 229, b.substring(0, 53), 0xFFFF);
    }

    void scrollBar(int count, int rows, int y0, int h) {    // 21.11 (uzytkownik): pasek z prawej jak na innych listach
        if (count <= rows) return;
        g().fillRect(315, y0, 4, h, 0x2104);
        int th = h * rows / count;
        if (th < 8) th = 8;
        const int ty = y0 + (h - th) * top / (count - rows);
        g().fillRect(315, ty, 4, th, 0xFFFF);
    }

    void fixSel(int count, int rows) {
        if (sel >= count) sel = count ? count - 1 : 0;
        if (sel < 0) sel = 0;
        if (sel < top) top = sel;
        if (sel >= top + rows) top = sel - rows + 1;
        if (top < 0) top = 0;
    }

    String hhmmss(uint32_t utc, uint32_t seen) {
        if (!utc) return ago(seen);
        const time_t lt = Utils::toLocal((time_t)utc);
        char b[12];
        snprintf(b, sizeof(b), "%02d:%02d:%02d", hour(lt), minute(lt), second(lt));
        return String(b);
    }

    const char* srcName(uint8_t s) {
        switch (s) {
            case SRC_MIC: return "mikr.";
            case SRC_SAT: return "satel.";
            case SRC_SSTV: return "SSTV";
            case SRC_R70: return "Radio70";
            default: return "radio";
        }
    }

    void drawList() {
        TFTCANVAS_Utils::clear();
        header();
        if (view == V_STA) {
            const int n = sortSta(), ROWS = 14, RH = 13, Y0 = 34;     // 21.11: wiersz 13 px - ikona symbolu 12x12
            selSync(n);
            fixSel(n, ROWS);
            selKeep();
            if (!n) {
                txt(10, 70, "Czekam na ramki APRS (AX.25 1200).", C_DIM);
                txt(10, 84, satMode ? "Satelita: Doppler sam, Q = powrot do Satelitow." : "F czest. (C wlasna), R zrodlo: radio / mikrofon.", C_DIM);
            }
            for (int r = 0; r < ROWS && top + r < n; r++) {
                const Sta& s = sta[order[top + r]];
                const int y = Y0 + r * RH;
                if (top + r == sel) g().fillRect(0, y - 2, 318, RH, C_SEL);
                APRS_SYM::draw(3, y - 2, s.sym[0], s.sym[1], 12);     // 21.11 (uzytkownik): graficzny symbol APRS
                txt(19, y, s.call, staCol(s));
                String inf = distStr(s);
                if (s.sym[1] == '_') {              // 21.11: stacja pogodowa - temperatura na liscie
                    const String c = s.comment;
                    const int sp = c.indexOf(' ');
                    const String t = sp > 0 ? c.substring(0, sp) : c;
                    if (t.endsWith("C") && t.length() <= 7) inf = t + (inf.length() ? "  " : "") + inf;
                }
                if (s.direct) inf += String(inf.length() ? "  " : "") + "bezp.";
                inf += "  " + ago(s.seen);
                if (!s.direct && s.via[0]) {        // 21.11 (uzytkownik): za znakiem - przez jakie digi przyszla ramka
                    const int vx = 19 + 6 * (int)strlen(s.call) + 6, room = (311 - 6 * (int)inf.length() - 6 - vx) / 6;
                    if (room > 3) txt(vx, y, (String("> ") + s.via).substring(0, room), 0xC618);
                }
                txt(311 - 6 * inf.length(), y, inf, 0xC618);
            }
            scrollBar(n, ROWS, Y0 - 2, ROWS * RH);
            bottom("W/S ENT szczeg. M mapa O sort F/C czest. R zrodlo",
                   "V/L/P/T H/J glosnik " + String(vol) + " A/D SQL " + (sqDbm <= -130 ? String("otw") : String(sqDbm)) +
                       " K czysc Q");
        } else if (view == V_PKT) {
            const int ROWS = 8, RH = 22, Y0 = 34;
            fixSel(pktN, ROWS);
            if (!pktN) txt(10, 70, "Brak pakietow.", C_DIM);
            for (int r = 0; r < ROWS && top + r < pktN; r++) {
                const Pkt& p = pkt[pktAt(top + r)];
                const int y = Y0 + r * RH;
                if (top + r == sel) g().fillRect(0, y - 2, 318, RH, C_SEL);
                txt(4, y, hhmmss(p.utc, p.seen) + "  " + srcName(p.src) + (p.tag[0] ? String(" ") + p.tag : String("")) + "  " +
                              String(p.rssi) + " dBm", C_DIM);
                txt(4, y + 10, String(p.text).substring(0, 51), 0xFFFF);
            }
            scrollBar(pktN, ROWS, Y0 - 2, ROWS * RH);
            bottom("W/S przewin  ENTER caly pakiet  V/L/P/T widok", "F czest.  R zrodlo  K czysc  I info  Q wyjscie");
        } else {
            const int ROWS = 8, RH = 22, Y0 = 34;
            fixSel(msgN, ROWS);
            if (!msgN) txt(10, 70, "Brak wiadomosci.", C_DIM);
            for (int r = 0; r < ROWS && top + r < msgN; r++) {
                const Msg& m = msg[msgAt(top + r)];
                const int y = Y0 + r * RH;
                const bool hl = top + r == sel;
                if (hl) g().fillRect(0, y - 2, 318, RH, C_SEL);
                txt(4, y, String(m.toMe && !m.read ? "* " : "") + m.from + " > " + m.to + "   " + hhmmss(m.utc, m.seen) +
                              (m.rep ? "  x" + String(m.rep + 1) : String("")),
                    m.toMe ? 0xFFE0 : (hl ? 0x0000 : C_DIM));      // 22.11 (uzytkownik): szary na turkusie niewidoczny - czarny
                txt(4, y + 10, String(m.text).substring(0, 51), m.toMe ? 0xFFE0 : 0xFFFF);
            }
            scrollBar(msgN, ROWS, Y0 - 2, ROWS * RH);
            bottom("W/S przewin  ENTER cala wiadomosc  V/L/P/T widok", "* = nowa do " + myCall() + "  K czysc  I info  Q");
        }
    }

    void wrapLines(const String& s, int& y, int yMax, uint16_t col) {
        String line = s;
        while (line.length() && y < yMax) {
            int cut = line.length();
            if (cut > 52) {
                cut = 52;
                const int sp = line.lastIndexOf(' ', 52);
                if (sp > 20) cut = sp;
            }
            txt(6, y, line.substring(0, cut), col);
            y += 11;
            line = line.substring(cut);
            while (line.length() && line[0] == ' ') line.remove(0, 1);
        }
    }

    void drawDetail() {
        TFTCANVAS_Utils::clear();
        int y = 26;
        if (view == V_STA) {
            if (!staN) return;
            sortSta();
            selSync(staN);
            const Sta& s = sta[order[sel < staN ? sel : 0]];
            g().fillRect(0, 0, 320, 30, 0x0410);        // 21.11 (uzytkownik): naglowek z graficznym symbolem i jego nazwa
            const int hx = APRS_SYM::draw(3, 3, s.sym[0], s.sym[1], 24) ? 31 : 4;
            TFTCANVAS_Utils::fontNormal();
            g().setTextColor(staCol(s));
            g().setCursor(hx, 14);
            g().print(s.call);
            {
                char d[48];
                APRS_SYM::describe(s.sym[0], s.sym[1], d, sizeof(d));
                String sd = "bez symbolu";
                if (s.sym[1]) sd = d[0] ? String(d) + "  (" + s.sym + ")" : String("symbol ") + s.sym;
                txt(hx, 20, sd.substring(0, (316 - hx) / 6), 0xFFFF);
            }
            y = 34;
            wrapLines(String("APRS 2m  ") + srcName(s.src) + "  " + (s.direct ? "bezposrednio" : "przez digi " + String(s.via)), y, 210, C_DIM);
            if (s.hasPos) {
                double km;
                int az;
                String l = "pozycja: " + String(s.lat * 1e-7, 5) + " " + String(s.lon * 1e-7, 5);
                if (distTo(s, km, az)) l += "   " + String(km, 1) + " km, az " + String(az) + " " + DIR8[((az + 22) / 45) % 8];
                wrapLines(l, y, 210, 0x07FF);
                if (s.speed > 0 || s.alt != INT32_MIN)
                    wrapLines((s.speed > 0 ? "predkosc " + String(s.speed) + " km/h, kurs " + String(s.course) + "  " : String("")) +
                                  (s.alt != INT32_MIN ? "wys. " + String(s.alt) + " m" : String("")), y, 210, 0xFFFF);
            } else {
                wrapLines("pozycja: brak (stacja jej nie nadala)", y, 210, C_DIM);
            }
            if (s.comment[0]) wrapLines(String("komentarz: ") + s.comment, y, 210, 0xFFFF);
            wrapLines("ostatnio: " + ago(s.seen) + " temu, pakietow " + String(s.pkts) + ", " + String(s.rssi) + " dBm", y, 210, C_DIM);
            y += 4;
            txt(6, y, "ostatnie pakiety:", C_DIM);
            y += 11;
            for (int i = 0, k = 0; i < pktN && k < 6 && y < 205; i++) {      // pakiety tej stacji z pierscienia
                const Pkt& p = pkt[pktAt(i)];
                const int cl = strlen(s.call);
                if (strncmp(p.text, s.call, cl) || p.text[cl] != '>') continue;
                txt(6, y, String(p.text + cl + 1).substring(0, 52), 0xFFFF);
                y += 11;
                k++;
            }
            bottom("B/N poprzednia / nastepna stacja   M mapa", "Q / ENTER = lista");
        } else if (view == V_PKT) {
            if (!pktN) return;
            const Pkt& p = pkt[pktAt(sel < pktN ? sel : 0)];
            g().fillRect(0, 0, 320, 18, 0x0410);
            TFTCANVAS_Utils::fontNormal();
            g().setTextColor(0xFFFF);
            g().setCursor(4, 14);
            g().print("PAKIET");
            wrapLines(hhmmss(p.utc, p.seen) + "  " + srcName(p.src) + (p.tag[0] ? String(" ") + p.tag : String("")) + "  " +
                          String(p.rssi) + " dBm", y, 210, C_DIM);
            wrapLines(p.text, y, 210, 0xFFFF);
            bottom("B/N poprzedni / nastepny pakiet", "Q / ENTER = lista");
        } else {
            if (!msgN) return;
            Msg& m = msg[msgAt(sel < msgN ? sel : 0)];
            if (m.toMe && !m.read) {
                m.read = true;
                if (unread > 0) unread--;
                dataDirty = true;
            }
            g().fillRect(0, 0, 320, 18, 0x0410);
            TFTCANVAS_Utils::fontNormal();
            g().setTextColor(0xFFFF);
            g().setCursor(4, 14);
            g().print("WIADOMOSC");
            wrapLines(String("od: ") + m.from + "   do: " + m.to, y, 210, m.toMe ? 0xFFE0 : 0x07FF);
            wrapLines(hhmmss(m.utc, m.seen) + "  " + srcName(m.src), y, 210, C_DIM);
            y += 4;
            wrapLines(m.text, y, 210, 0xFFFF);
            bottom("B/N poprzednia / nastepna", "Q / ENTER = lista");
        }
        (void)detTop;
    }

    void drawFreq() {                               // 21.11: wlasna czestotliwosc
        TFTCANVAS_Utils::clear();
        g().fillRect(0, 0, 320, 18, 0x0410);
        TFTCANVAS_Utils::fontNormal();
        g().setTextColor(0xFFFF);
        g().setCursor(4, 14);
        g().print("WLASNA CZESTOTLIWOSC");
        txt(8, 34, "Wpisz MHz: 144-148 (2 m, eksperyment) albo 430-447.", 0xFFFF);
        txt(8, 46, "Np. 144.800  432.500  437.825 (kropka albo przecinek)", C_DIM);
        TFTCANVAS_Utils::fontBig();
        g().setTextColor(0xFFE0);
        g().setCursor(20, 100);
        g().print(fIn + "_");
        TFTCANVAS_Utils::fontSmall();
        if (cusHz) txt(8, 130, "Teraz zapisana: " + mhzTxt(cusHz) + " MHz (F przelacza)", C_DIM);
        txt(8, 150, "Tylko odbior - T-Deck nigdy nie nadaje na 2 m.", C_DIM);
        bottom("ENTER zatwierdz   Backspace kasuj znak", "Q anuluj");
    }

    void drawAsk() {                                // jak na mapie APRS / ISM / MESH
        g().fillRect(0, 0, 320, 22, 0xA000);
        txt(3, 2, "CZYSCIC STACJE, PAKIETY I WIADOMOSCI 2 m?", 0xFFFF);
        txt(3, 12, "ENTER = tak      Backspace = nie", 0xFFE0);
    }

    // 21.11 (uzytkownik: "sekundy sie nie odswiezaja za bardzo na ekranie aprs"): kopia wyslanego obrazu - co 1 s tylko
    // zmienione paski (wiek stacji, RSSI) przez zadanie radia, po kolei, gdy poprzedni pasek poszedl (bez luk w fonii)
    uint16_t* shadow = nullptr;                     // PSRAM 150 KB: to, co juz poszlo na ekran
    bool     pushWait = false;                      // 21.11: pelny obraz czeka na koniec ramki (luka w fonii)
    uint32_t pushWaitMs = 0;
    struct Band { int16_t x0, x1, y0, y1; };
    const int BAND_MAX = 40;
    Band     bands[BAND_MAX];
    int      bandN = 0, bandI = 0;

    void shadowSync() {                             // caly obraz poszedl (zdarzenie: od razu przez szyne)
        bandN = bandI = 0;
        const uint16_t* fb = TFTCANVAS_Utils::frame();
        if (!fb) return;
        if (!shadow) shadow = (uint16_t*)heap_caps_malloc(320 * 240 * 2, MALLOC_CAP_SPIRAM);
        if (shadow) memcpy(shadow, fb, 320 * 240 * 2);
    }

    void diffBands() {                              // zmienione wiersze -> paski (x od-do), kopia od razu uaktualniona
        bandN = bandI = 0;
        const uint16_t* fb = TFTCANVAS_Utils::frame();
        if (!fb) return;
        if (!shadow) {
            shadowSync();
            if (!shadow) return;
            bands[0] = {0, 320, 0, 240};            // pierwszy raz: caly ekran
            bandN = 1;
            return;
        }
        int cur = -1;
        for (int y = 0; y < 240; y++) {
            const uint16_t* a = fb + y * 320;
            uint16_t* b = shadow + y * 320;
            int x0 = -1, x1 = -1;
            for (int x = 0; x < 320; x++)
                if (a[x] != b[x]) {
                    if (x0 < 0) x0 = x;
                    x1 = x;
                }
            if (x0 < 0) {
                cur = -1;
                continue;
            }
            memcpy(b + x0, a + x0, (size_t)(x1 - x0 + 1) * 2);
            if (cur >= 0 && y - bands[cur].y0 < 24) {  // ciag dalszy paska (sasiedni wiersz)
                Band& bd = bands[cur];
                if (x0 < bd.x0) bd.x0 = (int16_t)x0;
                if (x1 + 1 > bd.x1) bd.x1 = (int16_t)(x1 + 1);
                bd.y1 = (int16_t)(y + 1);
            } else if (bandN < BAND_MAX) {
                cur = bandN++;
                bands[cur] = {(int16_t)x0, (int16_t)(x1 + 1), (int16_t)y, (int16_t)(y + 1)};
            } else {                                // za duzo zmian: reszta ekranu jednym prostokatem
                Band& bd = bands[BAND_MAX - 1];
                bd.x0 = 0;
                bd.x1 = 320;
                bd.y1 = 240;
                for (int yy = y; yy < 240; yy++) memcpy(shadow + yy * 320, fb + yy * 320, 640);
                break;
            }
        }
    }

    void draw() {
        drawMs = millis();
        const bool ev = uiDirty;                    // zdarzenie: klawisz, ramka, napis (inaczej odswiezanie co 1 s)
        uiDirty = false;
        if (scr == S_MAP) return;
        if (scr == S_INFO) INFO_Screen::show(INFO_Screen::INFO_APRS2, false);
        else if (scr == S_FREQ) drawFreq();
        else {
            if (scr == S_DETAIL) drawDetail();
            else drawList();
            if (scr == S_ASK) drawAsk();
        }
        if (!engScreen()) {                         // mikrofon / radio stoi: szyna wolna
            TFTCANVAS_Utils::push();
            bandN = bandI = 0;
            return;
        }
        // 21.11 (uzytkownik: "jakby cos sie w tym module 2m zawieszalo"): zadanie radia wysyla ekran ~2,6 s, a zamowienie
        // calego ekranu co 1 s zaczynalo wysylke od gory - dol prawie sie nie odswiezal
        if (ev || pushWait) {                       // zdarzenie: od razu przez szyne (luka ~40 ms w fonii)
            if (dec.receiving() && (!pushWait || millis() - pushWaitMs < 1000)) {  // 21.11: nie w srodku ramki
                if (!pushWait) pushWaitMs = millis();
                pushWait = true;
                uiDirty = true;                     // sprobuj w nastepnym obiegu (obraz w buforze juz gotowy)
                return;
            }
            pushWait = false;
            RADIO70_Utils::extPushAll();
            shadowSync();
            return;
        }
        if (bandI < bandN) return;                  // poprzednie paski jeszcze ida (te wiersze wysle zadanie - aktualne)
        diffBands();                                // co 1 s: tylko zmiany (wiek stacji, RSSI, Doppler)
    }

    void mapPush(int x, int y, int w, int h) {      // 21.11: mapa - od razu przez szyne (klawisze, przesuwanie)
        if (!engScreen()) {
            if (x <= 0 && y <= 0 && w >= 320 && h >= 240) TFTCANVAS_Utils::push();
            else TFTCANVAS_Utils::pushRegion(x, y, w, h);
        } else if (x <= 0 && y <= 0 && w >= 320 && h >= 240) {
            RADIO70_Utils::extPushAll();
        } else {
            RADIO70_Utils::extPushRect(x, x + w, y, y + h);
        }
    }

    // ------------------------------------------------------------------ mapa (warstwa dla MAP_Utils)

    int mapNodes(MESH_Utils::MapNode* out, int maxN) {
        if (!ensureData()) return 0;
        int n = 0;
        const uint32_t t = opNow();
        for (int i = 0; i < staN && n < maxN; i++) {
            const Sta& s = sta[i];
            if (!s.hasPos) continue;
            MESH_Utils::MapNode& m = out[n++];
            m.lat = s.lat * 1e-7;
            m.lon = s.lon * 1e-7;
            m.net = 2;
            uint32_t h = 2166136261UL;              // id = skrot znaku (FNV-1a)
            for (const char* c = s.call; *c; c++) h = (h ^ (uint8_t)*c) * 16777619UL;
            m.id = h;
            snprintf(m.name, sizeof(m.name), "%.12s", s.call);
            m.ageS = t > s.seen ? t - s.seen : 0;
            m.rssi = s.rssi;
        }
        return n;
    }

    int staIndexById(uint32_t id) {
        for (int i = 0; i < staN; i++) {
            uint32_t h = 2166136261UL;
            for (const char* c = sta[i].call; *c; c++) h = (h ^ (uint8_t)*c) * 16777619UL;
            if (h == id) return i;
        }
        return -1;
    }

    // ------------------------------------------------------------------ klawisze

    void openMap(int focusIdx) {
        int focus = -1;
        if (focusIdx >= 0) {                        // indeks w warstwie mapy (kolejnosc jak mapNodes)
            int k = 0;
            for (int i = 0; i < staN; i++) {
                if (!sta[i].hasPos) continue;
                if (i == focusIdx) {
                    focus = k;
                    break;
                }
                k++;
            }
        }
        int anyPos = 0;
        for (int i = 0; i < staN; i++) anyPos += sta[i].hasPos ? 1 : 0;
        if (!anyPos) {
            say("Zadna stacja nie nadala jeszcze pozycji");
            return;
        }
        mapBack = scr;
        scr = S_MAP;
        MAP_Utils::aprs2Begin(focus, mapPush, scrInvalidate);
    }

    void processKey(char key) {
        if (!active || startReq) return;
        const uint8_t k = (uint8_t)key;
        const bool back = k == 'q' || k == 'Q' || k == 27 || k == 8 || k == 180;
        uiDirty = true;
        if (scr == S_INFO) {
            scr = S_LIST;
            return;
        }
        if (scr == S_FREQ) {                        // 21.11: C - wpisywanie MHz
            if (k == 13) {
                String t = fIn;
                t.replace(',', '.');
                const double mhz = t.toDouble();
                const uint32_t hz = (uint32_t)llround(mhz * 1000000.0);
                if ((hz >= 144000000UL && hz <= 148000000UL) || (hz >= 430000000UL && hz <= 447000000UL)) {
                    cusHz = hz;
                    preIdx = PRE_N;
                    srcSel = SRC_RADIO;
                    saveCfg();
                    radioStart();
                    scr = S_LIST;
                    say("Odbior: " + curName());
                } else {
                    say("Poza zakresem: 144-148 albo 430-447 MHz");
                }
            } else if (k == 8) {
                if (fIn.length()) fIn.remove(fIn.length() - 1);
            } else if (k == 'q' || k == 'Q' || k == 27 || k == 180) {
                scr = S_LIST;
            } else if ((k >= '0' && k <= '9') || k == '.' || k == ',') {
                if (fIn.length() < 10) fIn += (char)k;
            }
            return;
        }
        if (scr == S_ASK) {
            if (k == 13) {
                staN = pktN = pktHead = msgN = unread = 0;
                SPIFFS.remove(FILE_A);
                SPIFFS.remove(FILE_AT);
                sel = top = 0;
                selCall[0] = 0;
                MAP_Utils::meshRefresh();
                say("Wyczyszczone");
            }
            scr = S_LIST;
            return;
        }
        if (scr == S_MAP) {
            if (!MAP_Utils::modal() && (k == 'q' || k == 'Q' || k == 27 || k == 8)) {
                MAP_Utils::meshEnd();
                scr = mapBack;
                scrInvalidate();
            } else if (!MAP_Utils::modal() && k == 13) {    // ENTER = szczegoly wybranej stacji (jak MESH)
                uint32_t id = 0;
                uint8_t net = 0;
                const int idx = MAP_Utils::meshSelected(id, net) ? staIndexById(id) : -1;
                if (idx >= 0) {
                    view = V_STA;
                    sortSta();
                    for (int i = 0; i < staN; i++)
                        if (order[i] == idx) {
                            sel = i;
                            break;
                        }
                    top = sel;
                    selKeep();
                    MAP_Utils::meshEnd();
                    mapBack = S_DETAIL;
                    scr = S_DETAIL;
                    scrInvalidate();
                }
            } else {
                MAP_Utils::processKey(key);
            }
            return;
        }
        if (k == 'i' || k == 'I' || k == '?') {
            scr = S_INFO;
            return;
        }
        const int count = view == V_STA ? staN : (view == V_PKT ? pktN : msgN);
        if (scr == S_DETAIL) {
            switch (k) {
                case 'b': case 'B': if (sel > 0) sel--; selKeep(); return;
                case 'n': case 'N': if (sel + 1 < count) sel++; selKeep(); return;
                case 'm': case 'M':
                    if (view == V_STA && staN) {
                        sortSta();
                        selSync(staN);
                        openMap(order[sel < staN ? sel : 0]);
                    }
                    return;
                default:
                    if (back || k == 13) scr = S_LIST;
                    return;
            }
        }
        switch (k) {
            case 181: case 'w': case 'W': if (sel > 0) sel--; selKeep(); break;
            case 182: case 's': case 'S': if (sel + 1 < count) sel++; selKeep(); break;
            case 13: case 183: if (count) scr = S_DETAIL; break;
            case 'l': case 'L': view = V_STA; sel = top = 0; selCall[0] = 0; break;
            case 'p': case 'P': view = V_PKT; sel = top = 0; selCall[0] = 0; break;
            case 't': case 'T': view = V_MSG; sel = top = 0; selCall[0] = 0; break;
            case 'v': case 'V': view = (View)((view + 1) % 3); sel = top = 0; selCall[0] = 0; break;
            case 'o': case 'O':
                if (view == V_STA) {
                    sortMode = (uint8_t)((sortMode + 1) % 3);
                    sel = top = 0;
                    selCall[0] = 0;
                    say(sortMode == 0 ? "Sortowanie: ostatnio" : (sortMode == 1 ? "Sortowanie: odleglosc" : "Sortowanie: znak"));
                }
                break;
            case 'm': case 'M': openMap(-1); break;
            case 'f': case 'F':
                if (satMode) {
                    say("Satelita: czestotliwosc wybierasz w Satelitach (F)");
                    break;
                }
                preIdx = (preIdx + 1) % (PRE_N + (cusHz ? 1 : 0));
                saveCfg();
                if (srcSel == SRC_RADIO) radioStart();
                say("Odbior: " + curName());
                break;
            case 'c': case 'C':
                if (satMode) {
                    say("Satelita: czestotliwosc wybierasz w Satelitach (F)");
                    break;
                }
                fIn = "";
                scr = S_FREQ;
                break;
            case 'r': case 'R':
                if (satMode) {
                    say("Satelita: tylko odbiornik T-Decka");
                    break;
                }
                srcSel = srcSel == SRC_MIC ? SRC_RADIO : SRC_MIC;
                saveCfg();
                radioStart();
                say(srcSel == SRC_MIC ? "Zrodlo: mikrofon (glosnik radia 2 m przy T-Decku)" : "Zrodlo: odbiornik T-Decka");
                break;
            case 'h': case 'H':
            case 'j': case 'J':
                if ((k == 'h' || k == 'H') && vol > 0) vol--;
                if ((k == 'j' || k == 'J') && vol < 10) vol++;
                RADIO70_Utils::extSetVol(vol);
                saveCfg();
                say("Glosnik " + String(vol));
                break;
            case 'k': case 'K': scr = S_ASK; break;
            case 'a': case 'A':                     // 21.11 (uzytkownik: "brakuje mi sql w aprs2m"; "ad zamien ze soba
            case 'd': case 'D':                     // miejscami"): A wyzej / D nizej (L = lista)
                if ((k == 'a' || k == 'A') && sqDbm < -40) sqDbm++;
                if ((k == 'd' || k == 'D') && sqDbm > -130) sqDbm--;
                if (radioOn) RADIO70_Utils::extSetSql(sqDbm);
                saveCfg();
                say(sqDbm <= -130 ? String("SQL otwarta (glosnik zawsze)") : "SQL " + String(sqDbm) + " dBm (tylko glosnik, dekoder slyszy wszystko)");
                break;
            default:
                if (back) exit();
                break;
        }
    }

    void joystick(char key) {
        if (!active || startReq) return;
        if (scr == S_MAP && MAP_Utils::isActive()) MAP_Utils::joystick(key);
        else processKey(key);
    }

    // ------------------------------------------------------------------ petla, wejscie, wyjscie

    bool isActive() { return active; }

    void enterSat(uint32_t hz, uint8_t w, const char* name) {   // 21.11: Satelity > P (Doppler z SAT_Utils::trackHz)
        if (active) return;
        satMode = true;
        satHz = satTuned = hz;
        satNowHz = 0;
        satW = (w == 1 || w == 2) ? w : 2;
        snprintf(satName, sizeof(satName), "%s", name ? name : "SAT");
        satLine = "";
        view = V_PKT;                               // z satelity najciekawsze pakiety (kto przez digi ISS)
        enter();
    }

    void enter() {
        if (active) return;
        active = true;
        startReq = true;
        menuDisplay = 0;
    }

    void exit() {
        if (!active) return;
        if (scr == S_MAP) MAP_Utils::meshEnd();
        radioStop();
        if (dataDirty) save();
        const bool wasSat = satMode;
        if (satMode) {                              // 21.11: tryb satelity nie zostaje na nastepne wejscie (A)
            satMode = false;
            satLine = "";
            satNowHz = 0;
            #ifdef HAS_SAT
                SAT_Utils::trackEnd();
            #endif
        }
        (void)wasSat;
        active = false;
        startReq = false;
        scr = S_LIST;
        menuDisplay = 0;
        refreshDisplayTime = 0;
        TFTCANVAS_Utils::invalidate();
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "APRS2", "koniec: ramek %lu, stacji %d", (unsigned long)nFrames, staN);
        #ifdef HAS_SAT
            if (wasSat) SAT_Utils::resumeDetail();  // powrot do szczegolow satelity (jak SSTV / Radio70)
        #endif
    }

    int16_t rbuf[512];

    // 21.11 (uzytkownik: "nie dekoduje silnej stacji ... dekoder ci szwankuje"): przechwyt nieudanej ramki - ostatnie 4 s
    // fonii dekodera (PSRAM), zamrozone 0,4 s po dlugiej ramce z blednym CRC przy sygnale; #A2DUMP wysyla do analizy
    const int CAP_N = 16000 * 4;
    int16_t* capRing = nullptr;
    int16_t* capSnap = nullptr;
    uint32_t capW = 0;
    int      capSnapN = 0, capLen = 0, capRssi = 0;
    uint32_t capPendMs = 0, capAt = 0;

    void capPut(const int16_t* x, int n) {
        if (!capRing) capRing = (int16_t*)heap_caps_malloc(CAP_N * 2, MALLOC_CAP_SPIRAM);
        if (!capRing) return;
        for (int i = 0; i < n; i++) capRing[(capW + i) % CAP_N] = x[i];
        capW += n;
    }

    void capCheck() {
        if (capSnapN) return;                       // poprzedni czeka na #A2DUMP
        const int bl = dec.takeBadLen();
        if (!capPendMs && bl >= 30 && rxRssi > -112) {
            capPendMs = millis();
            capLen = bl;
            capRssi = rxRssi;
        }
        if (capPendMs && millis() - capPendMs > 400 && capRing) {
            if (!capSnap) capSnap = (int16_t*)heap_caps_malloc(CAP_N * 2, MALLOC_CAP_SPIRAM);
            if (capSnap) {
                for (int i = 0; i < CAP_N; i++) capSnap[i] = capRing[(capW + i) % CAP_N];   // od najstarszej
                capSnapN = CAP_N;
                capAt = opNow();
            }
            capPendMs = 0;
        }
    }


    void loop() {
        if (!active) return;
        if (startReq) {
            startReq = false;
            ensureData();
            loadCfg();
            scr = S_LIST;
            sel = top = 0;
            selCall[0] = 0;
            TFTCANVAS_Utils::invalidate();
            draw();                                 // obraz od razu (szyna jeszcze wolna - radio w LoRa)
            radioStart();
            uiDirty = true;
        }
        if (radioOn) {                              // fonia 16 kHz -> dekoder
            int n;
            int guard = 0;
            while ((n = RADIO70_Utils::extRead(rbuf, 512)) > 0 && guard++ < 16) {
                const uint32_t t0 = micros();
                dec.feed(rbuf, n);
                decUs += micros() - t0;
                decSmp += n;
                capPut(rbuf, n);
            }
            rxRssi = (int16_t)lroundf(RADIO70_Utils::extRssi());
            capCheck();
        }
        const uint32_t now = millis();
        #ifdef HAS_SAT
            if (satMode && radioOn && now - satTickMs >= 500) {     // 21.11: Doppler co 0,5 s (jak SSTV / Radio70)
                satTickMs = now;
                uint32_t hz;
                if (SAT_Utils::trackHz(hz)) {
                    if (labs((long)hz - (long)satTuned) >= 500) {
                        RADIO70_Utils::extTuneDoppler(hz);
                        satTuned = hz;
                    }
                    satNowHz = hz;
                    String t = SAT_Utils::trackText() + "  " + mhzTxt(hz);
                    if (t != satLine) satLine = t;  // naglowek odswieza sie co 1 s sam (bez pelnego obrazu = bez luk)
                }
            }
        #endif
        if (dataDirty && now - saveMs > 600000UL) save();
        if (scr == S_MAP) {
            if (!MAP_Utils::isActive()) {
                scr = mapBack;
                scrInvalidate();
                uiDirty = true;
            } else {
                MAP_Utils::loop();
            }
            return;
        }
        if (note.length() && now - noteMs > 4000) {
            note = "";
            uiDirty = true;
        }
        if (bandI < bandN && engScreen() && RADIO70_Utils::extRowsIdle()) {     // paski zmian po kolei (zadanie radia)
            const Band& b = bands[bandI++];
            RADIO70_Utils::extRect(b.x0, b.x1, b.y0, b.y1);
        }
        if (uiDirty || now - drawMs > 1000) draw();
    }

    // ------------------------------------------------------------------ test przez USB (DEV_DIAG)

    #ifdef DEV_DIAG
    // #A2AFSK TNC2: ramka AX.25 z tekstu, HDLC + NRZI + AFSK 1200 w T-Decku i prosto do dekodera (caly tor bez radia)
    int addrOf(const String& c, bool last, bool h, uint8_t* o) {
        String cs = c;
        int ssid = 0;
        const int d = cs.indexOf('-');
        if (d > 0) {
            ssid = cs.substring(d + 1).toInt();
            cs = cs.substring(0, d);
        }
        for (int i = 0; i < 6; i++) o[i] = (uint8_t)((i < (int)cs.length() ? cs[i] : ' ') << 1);
        o[6] = (uint8_t)(0x60 | ((ssid & 15) << 1) | (last ? 1 : 0) | (h ? 0x80 : 0));
        return 7;
    }

    void afskTest(const String& t, bool bgPath) {     // bgPath: do dekodera w tle (jak z SSTV / Radio70)
        const int gt = t.indexOf('>'), co = t.indexOf(':');
        if (gt < 1 || co < gt) {
            Serial.print("#A2AFSK zly format (SRC>DST,DIGI:info)\n");
            return;
        }
        uint8_t fr[340];
        int n = 0;
        String path = t.substring(gt + 1, co);
        String parts[10];
        int np = 0;
        while (path.length() && np < 10) {
            const int c = path.indexOf(',');
            parts[np++] = c < 0 ? path : path.substring(0, c);
            path = c < 0 ? String("") : path.substring(c + 1);
        }
        n += addrOf(parts[0], false, false, fr + n);                    // cel
        n += addrOf(t.substring(0, gt), np == 1, false, fr + n);        // nadawca
        for (int i = 1; i < np; i++) {
            String p = parts[i];
            const bool h = p.endsWith("*");
            if (h) p.remove(p.length() - 1);
            n += addrOf(p, i == np - 1, h, fr + n);
        }
        fr[n++] = 0x03;
        fr[n++] = 0xF0;
        for (unsigned i = co + 1; i < t.length() && n < 330; i++) fr[n++] = (uint8_t)t[i];
        const uint16_t f = AX25::fcs(fr, n);
        fr[n++] = (uint8_t)(f & 0xFF);
        fr[n++] = (uint8_t)(f >> 8);
        static int16_t au[256];                     // AFSK 16 kHz kawalkami do dekodera glownego
        int an = 0;
        float ph = 0, acc = 0;
        uint8_t tone = 1;
        int ones = 0;
        const uint32_t f0 = nFrames;
        auto out = [&](const int16_t* a, int k) {
            if (bgPath) bgFeed(a, k);
            else dec.feed(a, k);
        };
        auto emitBit = [&](uint8_t b) {
            if (b == 0) tone ^= 1;
            const float fr_ = tone ? 1200.0f : 2200.0f;
            acc += 16000.0f / 1200.0f;
            int ns = (int)acc;
            acc -= ns;
            while (ns--) {
                ph += 6.2831853f * fr_ / 16000.0f;
                if (ph > 6.2831853f) ph -= 6.2831853f;
                au[an++] = (int16_t)(8000.0f * sinf(ph));
                if (an == 256) {
                    out(au, an);
                    an = 0;
                }
            }
        };
        auto flag = [&]() {
            const uint8_t fl = 0x7E;
            for (int k = 0; k < 8; k++) emitBit((fl >> k) & 1);
        };
        for (int i = 0; i < 30; i++) flag();
        for (int i = 0; i < n; i++)
            for (int k = 0; k < 8; k++) {
                const uint8_t b = (fr[i] >> k) & 1;
                emitBit(b);
                if (b) {
                    if (++ones == 5) {
                        emitBit(0);
                        ones = 0;
                    }
                } else {
                    ones = 0;
                }
            }
        for (int i = 0; i < 4; i++) flag();
        for (int i = 0; i < 400; i++) {             // cisza na koniec
            au[an++] = 0;
            if (an == 256) {
                out(au, an);
                an = 0;
            }
        }
        if (an) out(au, an);
        Serial.printf("#A2AFSK bajtow %d, zdekodowane %d%s\n", n, (int)(nFrames - f0), bgPath ? " (tlo)" : "");
    }
    #endif

    void serialCommand(const String& l) {
        if (l == "#A2ON") {
            enter();
        } else if (l == "#A2OFF") {
            exit();
        } else if (l.startsWith("#A2SAVETEST ")) {  // 22.11: test zawisu - zapis k KB w tle (jak a2save) na rdzeniu g_saveCore
            static uint32_t kb;
            kb = (uint32_t)constrain(l.substring(12).toInt(), 2, 400);
            const uint8_t core = g_saveCore;
            const bool ok = xTaskCreatePinnedToCore([](void*) {
                const uint32_t t0 = millis();
                static uint8_t blk[2048];
                memset(blk, 0x5A, sizeof(blk));
                File f = SPIFFS.open("/a2test.bin", FILE_WRITE);
                for (uint32_t i = 0; f && i < kb / 2; i++) f.write(blk, sizeof(blk));
                if (f) f.close();
                SPIFFS.remove("/a2test.bin");
                Serial.printf("#A2SAVETEST koniec %lu ms\n", (unsigned long)(millis() - t0));
                vTaskDelete(nullptr);
            }, "a2test", 4096, nullptr, 1, nullptr, core) == pdPASS;
            Serial.printf("#A2SAVETEST start %lu KB rdzen %u %s\n", (unsigned long)kb, (unsigned)core, ok ? "ok" : "BLAD");
        } else if (l == "#A2DUMP") {               // 21.11: przechwycona nieudana ramka (4 s fonii 16 kHz, base64)
            if (!capSnapN || !capSnap) {
                Serial.print("#A2DUMP brak (czeka na ramke z blednym CRC przy sygnale)\n");
                return;
            }
            Serial.printf("#A2CAP dlugosc=%d rssi=%d wiek=%lu s probek=%d\n", capLen, capRssi,
                          (unsigned long)(opNow() - capAt), capSnapN);
            const uint8_t* p = (const uint8_t*)capSnap;
            const size_t nb = (size_t)capSnapN * 2;
            char line[200];
            for (size_t i = 0; i < nb; i += 120) {
                const size_t k = nb - i < 120 ? nb - i : 120;
                size_t olen = 0;
                const int h = snprintf(line, sizeof(line), "#A2D %u ", (unsigned)(i / 120));
                mbedtls_base64_encode((uint8_t*)line + h, sizeof(line) - h - 2, &olen, p + i, k);
                line[h + olen] = '\n';
                line[h + olen + 1] = 0;
                Serial.print(line);
            }
            Serial.printf("#A2DEND %d\n", capSnapN);
            capSnapN = 0;                           // gotowy na nastepna
        } else if (l == "#A2") {
            ensureData();
            Serial.printf("#A2 akt=%d radio=%d zrodlo=%s czest=%lu stacji=%d pakietow=%d wiad=%d nowe=%d ramek=%lu zlyCRC=%lu poziom=%.0f "
                          "rssi=%d glosnik=%u sat=%d %s tlo=%lu naprawione=%lu cpu_dek=%.1f%% cpu_tla=%.1f%%\n", active ? 1 : 0, radioOn ? 1 : 0,
                          satMode ? "satelita" : (srcSel == SRC_MIC ? "mikrofon" : "radio"), (unsigned long)curHz(), staN, pktN, msgN,
                          unread, (unsigned long)nFrames, (unsigned long)dec.crcBad(), dec.level(), rxRssi, (unsigned)vol,
                          satMode ? 1 : 0, satName, (unsigned long)bgN, (unsigned long)(dec.fixedN() + bg.fixedN() + dec.softN() + bg.softN()),
                          decSmp ? 100.0 * decUs / (decSmp * 62.5) : 0.0,
                          bgSmp ? 100.0 * bgUs / (bgSmp * 62.5) : 0.0);
            for (int i = 0; i < staN && i < 40; i++)
                Serial.printf("#A2STA %s poz=%d %.5f %.5f %s via=%s pkt=%u\n", sta[i].call, sta[i].hasPos ? 1 : 0, sta[i].lat * 1e-7,
                              sta[i].lon * 1e-7, sta[i].direct ? "bezp" : "digi", sta[i].via, sta[i].pkts);
            for (int i = 0; i < msgN; i++)
                Serial.printf("#A2MSG %s>%s%s x%u: %s\n", msg[i].from, msg[i].to, msg[i].toMe ? " (do mnie)" : "",
                              (unsigned)msg[i].rep + 1, msg[i].text);
        }
        #ifdef DEV_DIAG
        else if (l.startsWith("#A2AFSKBG ")) {     // 21.11: tor w tle (SSTV / Radio70 / satelita)
            if (!bgReady) bgBegin(SRC_SSTV, "test");
            afskTest(l.substring(10), true);
        } else if (l.startsWith("#A2AFSK ")) {
            if (!active) dec.init(16000.0f, onFrame, nullptr);
            ensureData();
            afskTest(l.substring(8), false);
        } else if (l.startsWith("#A2PRE ")) {
            preIdx = l.substring(7).toInt() % PRE_N;
            saveCfg();
            if (active && srcSel == SRC_RADIO) radioStart();
            Serial.printf("#A2PRE %d %lu\n", preIdx, (unsigned long)PRE[preIdx].hz);
        }
        #endif
    }

}

#endif
