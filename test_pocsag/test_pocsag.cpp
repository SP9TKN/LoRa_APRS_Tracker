// Testy trybu POCSAG na PC: prawdziwy src/pocsag_utils.cpp + atrapy (model SX1262, e-papier jako tekst).
// Budowa: build.ps1   Uruchomienie: test_pocsag.exe [katalog_na_wyniki]

#include <Arduino.h>
#include <RadioLib.h>
#include <Preferences.h>
#include <SPIFFS.h>
#include <Wire.h>
#include <TimeLib.h>
#include <logger.h>
#include <algorithm>
#include <random>
#include <fstream>
#include <sstream>
#include <cmath>
#include <iostream>

uint64_t simMicros = 0;
time_t simUtc = 0;
std::map<std::string, std::vector<uint8_t>> simNvs;
std::map<std::string, std::string> simFiles;
SPIFFSClass SPIFFS;
TwoWire Wire;
SX1262 radio;
logging::Logger logger;
bool operationDone = false;
bool transmitFlag = false;
int menuDisplay = 0;
uint32_t menuTime = 0;
uint32_t refreshDisplayTime = 0;
bool batteryConnected = true;
int loraSetupCount = 0;
int motorPulses = 0;
int motorState = 0;
bool displayState = true;
bool displayEcoMode = false;
uint32_t displayTime = 0;
int displayOffCount = 0;
int i2sStarts = 0, i2sRunning = 0;
size_t i2sBytes = 0;

#ifdef HAS_TCA8418_KEYBOARD
    #include "../src/tdeckpro_keyboard.cpp"
#endif
#include "../src/pocsag_utils.cpp"

#ifdef HAS_EPAPER
    const int SCR_W = 240, SCR_H = 320;
    const char* VARIANT = "pro";
#else
    const int SCR_W = 320, SCR_H = 240;
    const char* VARIANT = "plus";
#endif

int alertPulses() {                 // wibracja (Pro) albo pikniecia z glosnika I2S (Plus)
#ifdef BOARD_MOTOR_PIN
    return motorPulses;
#elif defined(HAS_I2S)
    return i2sStarts;
#else
    return displayOffCount;
#endif
}

void displayToggle(bool on) { if (!on) displayOffCount++; }
uint32_t testTimeoutMs = 30000;     // Config.display.timeout trackera (tu 30 s)
uint32_t displayTimeoutMs() { return testTimeoutMs; }

void pinMode(int, int) {}
void digitalWrite(int pin, int v) {
#ifdef BOARD_MOTOR_PIN
    if (pin == BOARD_MOTOR_PIN) {
        if (v && !motorState) motorPulses++;
        motorState = v;
    }
#else
    (void)pin; (void)v;
#endif
}
int digitalRead(int pin) {
    if (pin == RADIO_DIO1_PIN) return (radio.irq & (RADIOLIB_SX126X_IRQ_RX_DONE | RADIOLIB_SX126X_IRQ_SYNC_WORD_VALID)) ? 1 : 0;
    return 0;
}

namespace BATTERY_Utils {
    String getBatteryInfoVoltage() { return "3.95"; }
    String getPercentVoltageBattery(float) { return "87"; }
}
namespace LoRa_Utils {
    int validPower(int p) { return p < -9 ? -9 : (p > 22 ? 22 : p); }
    void setup() { loraSetupCount++; }
}
void displayShow(const String&, const String&, const String&, int) {}
void displayShow(const String&, const String&, const String&, const String&, const String&, const String&, int) {}

// ---------------------------------------------------------------- e-papier jako tekst

struct TextItem { int x, y, font; bool inv; std::string text; };
std::vector<TextItem> items;
std::vector<std::string> layoutErrors;
std::string lastScreen;
int curFont = 1;
int pushCount = 0;
void (*busyFn)() = nullptr;
Adafruit_GFX gfxStub;
std::string currentScreenName = "?";

std::string renderScreen() {
    std::vector<TextItem> v = items;
    std::stable_sort(v.begin(), v.end(), [](const TextItem& a, const TextItem& b) { return a.y < b.y || (a.y == b.y && a.x < b.x); });
    std::ostringstream o;
    for (auto& t : v) {
        o << "y" << (t.y < 100 ? (t.y < 10 ? "  " : " ") : "") << t.y << " x" << t.x << (t.font == 0 ? " s " : (t.font == 1 ? " N " : " B ")) << (t.inv ? "#" : " ") << t.text << "\n";
    }
    return o.str();
}

#ifdef HAS_EPAPER
namespace EPAPER_Utils {
#else
namespace TFTCANVAS_Utils {
#endif
    Adafruit_GFX& gfx() { return gfxStub; }
    int width() { return SCR_W; }
    int height() { return SCR_H; }
    void clear() { items.clear(); }
    void push(bool) { pushCount++; lastScreen = renderScreen(); }
    void setBusyService(void (*f)()) { busyFn = f; }
    void invalidate() {}
    void fontSmall() { curFont = 0; }
    void fontNormal() { curFont = 1; }
    void fontBig() { curFont = 2; }
    void textAt(int x, int y, const String& t, bool inv) {
        int cw = curFont == 0 ? 6 : (curFont == 1 ? 11 : 14);
        int right = x + (int)t.length() * cw;
        int bottom = curFont == 0 ? y + 8 : y + 4;
        if (right > SCR_W || bottom > SCR_H || x < 0) {
            layoutErrors.push_back(currentScreenName + ": poza ekranem (" + std::to_string(right) + "," + std::to_string(bottom) + ") '" + t.s + "'");
        }
        items.push_back({x, y, curFont, inv, t.s});
    }
    void bar(int, int, const String&, bool) {}
}

// ---------------------------------------------------------------- symulacja eteru

int failures = 0;
int checks = 0;
#define CHECK(cond, msg) do { checks++; if (!(cond)) { failures++; std::cout << "BLAD: " << msg << "  [" #cond "]  linia " << __LINE__ << "\n"; } } while (0)
#include <iostream>

std::mt19937 rng(12345);
double fracUs = 0;
uint64_t lastLoopUs = 0;

void tickLoop() {
    if (simMicros - lastLoopUs >= 2000) {
        lastLoopUs = simMicros;
        POCSAG_Utils::loop();
    }
}

void airBits(const std::vector<int>& bits, int baud) {
    double usPerBit = 1e6 / baud;
    for (int b : bits) {
        fracUs += usPerBit;
        uint64_t whole = (uint64_t)fracUs;
        fracUs -= whole;
        simMicros += whole;
        radio.airBit(b);
        tickLoop();
    }
}

void airNoise(int nbits, int baud) {
    std::vector<int> v(nbits);
    for (auto& b : v) b = rng() & 1;
    airBits(v, baud);
}

void runMs(uint32_t ms) {
    uint64_t end = simMicros + (uint64_t)ms * 1000;
    while (simMicros < end) {
        simMicros += 1000;
        tickLoop();
    }
}

std::vector<int> txBits() {
    std::vector<int> v;
    for (int i = 0; i < radio.lastTxPreamble; i++) v.push_back(i & 1);     // preambula 0101...
    for (int i = radio.lastTxSyncLen * 8 - 1; i >= 0; i--) v.push_back((int)((radio.lastTxSync64 >> i) & 1));
    for (uint8_t byte : radio.lastTx)
        for (int i = 7; i >= 0; i--) v.push_back((byte >> i) & 1);
    return v;
}

int curBaud() { return POCSAG_Utils::BAUDS[POCSAG_Utils::cfg.baudIdx]; }

void receiveLastTx(int noiseBefore = 200, int noiseAfter = 800) {
    if (noiseAfter < 2100) noiseAfter = 2100;   // uklad zbiera 255 B od zaczepu: po nadaniu leci dalej szum
    airNoise(noiseBefore, curBaud());
    airBits(txBits(), curBaud());
    airNoise(noiseAfter, curBaud());
    runMs(4 * POCSAG_Utils::batchMs());
}

std::string randomText(bool numeric, int len) {
    static const char* alpha = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789 .,:;!?-+/()*#@";
    static const char* num = "0123456789*U-()";
    std::string s;
    for (int i = 0; i < len; i++) {
        const char* set = numeric ? num : alpha;
        char c = set[rng() % strlen(set)];
        if (i == 0 || i == len - 1) {
            while (c == ' ') c = set[rng() % strlen(set)];     // bez spacji na brzegach (dekoder je przycina)
        }
        s += c;
    }
    return s;
}

void resetState() {
    using namespace POCSAG_Utils;
    history.clear();
    histDirty = false;
    statusMsg = "";
    screen = SCR_LIST;
    sel = scrollTop = 0;
    msgOpen = false;
    inTx = false;
    qHead = qTail = 0;
}

// ---------------------------------------------------------------- testy

void testLoopback() {
    using namespace POCSAG_Utils;
    std::cout << "== petla nadanie -> odbior (3 predkosci x 8 ramek x tekst/cyfry x dlugosci)\n";
    cfg.polarity = 1;
    cfg.ownRic = 0;
    cfg.filterMine = false;
    int cases = 0;
    for (int b = 0; b < 3; b++) {
        cfg.baudIdx = b;
        radioInit();
        for (int frame = 0; frame < 8; frame++) {
            uint32_t ric = 1234560 + frame;
            for (int num = 0; num < 2; num++) {
                int cap = capacity(ric, num);
                std::vector<int> lens = {0, 1, 7, cap / 2, cap - 1, cap};
                for (int len : lens) {
                    resetState();
                    std::string t = randomText(num, len);
                    String err;
                    bool ok = transmit(ric, num ? 0 : 3, num, String(t.c_str()), err);
                    CHECK(ok, "nadanie b=" << b << " ramka=" << frame << " num=" << num << " len=" << len << " " << err.s);
                    if (!ok) continue;
                    CHECK(radio.lastTxPreamble + 32 == 576 && radio.lastTxSyncLen == 8, "preambula 544 + 32 w slowie");
                    receiveLastTx();
                    cases++;
                    CHECK(history.size() == 1, "liczba wiadomosci " << history.size() << " b=" << b << " ramka=" << frame << " num=" << num << " len=" << len);
                    if (history.size() >= 1) {
                        const Msg& m = history.back();
                        CHECK(m.ric == ric, "RIC " << m.ric << " != " << ric);
                        CHECK(m.func == (num ? 0 : 3), "funkcja");
                        CHECK(m.text.s == t, "tresc b=" << b << " ramka=" << frame << " num=" << num << " len=" << len << "\n   nadane: '" << t << "'\n   odebr.: '" << m.text.s << "'");
                        CHECK(!(m.flags & F_BAD), "flaga bledow");
                        if (len > 0) CHECK(((m.flags & F_NUM) != 0) == (num != 0), "rozpoznanie tekst/cyfry '" << t << "' flags=" << (int)m.flags);
                    }
                }
                std::string tooLong = randomText(num, cap + 1);
                String err;
                CHECK(!transmit(ric, num ? 0 : 3, num, String(tooLong.c_str()), err), "za dluga przeszla b=" << b << " ramka=" << frame << " num=" << num);
            }
        }
    }
    std::cout << "   przypadkow: " << cases << ", nadpisanych paczek w radiu: " << radio.overwritten << "\n";
    CHECK(radio.overwritten == 0, "paczki nadpisane w buforze radia");
}

void flipPayloadBit(std::vector<int>& bits, int payloadStart, int batchIdx, int cwIdx, int bit) {
    // paczka 0 zaczyna sie od razu po sync; kolejne maja przed soba 32 bity FSC
    int off = payloadStart + (batchIdx == 0 ? 0 : 512 + (batchIdx - 1) * 544 + 32) + cwIdx * 32 + bit;
    bits[off] ^= 1;
}

void testBitErrors() {
    using namespace POCSAG_Utils;
    std::cout << "== bledy bitowe\n";
    cfg.polarity = 1;
    cfg.baudIdx = 1;
    radioInit();
    uint32_t ric = 1234561;
    std::string t = "BLEDY BITOWE: TEST KOREKCJI BCH 2 BITY W SLOWIE 0123456789";
    String err;
    resetState();
    transmit(ric, 3, false, String(t.c_str()), err);
    std::vector<int> bits = txBits();
    int payloadStart = 576 + 32;
    int nBatches = (int)(radio.lastTx.size() + 4) / 68;
    for (int b = 0; b < nBatches; b++)
        for (int c = 0; c < 16; c++) {
            int b1 = rng() % 32, b2 = (b1 + 1 + rng() % 31) % 32;
            flipPayloadBit(bits, payloadStart, b, c, b1);
            flipPayloadBit(bits, payloadStart, b, c, b2);
        }
    airNoise(100, 1200);
    airBits(bits, 1200);
    airNoise(2200, 1200);
    runMs(3000);
    CHECK(history.size() == 1 && history[0].text.s == t, "2 bledy w kazdym slowie: '" << (history.empty() ? "" : history[0].text.s) << "'");
    if (!history.empty()) CHECK(!(history[0].flags & F_BAD), "2 bledy powinny byc poprawione");

    resetState();
    bits = txBits();
    flipPayloadBit(bits, payloadStart, 0, 5, 3);       // slowo tresci nr 4 (adres w ramce 0 -> slowo 2)
    flipPayloadBit(bits, payloadStart, 0, 5, 9);
    flipPayloadBit(bits, payloadStart, 0, 5, 20);
    airNoise(100, 1200);
    airBits(bits, 1200);
    airNoise(2200, 1200);
    runMs(3000);
    CHECK(history.size() == 1, "3 bledy: wiadomosc jest");
    if (!history.empty()) {
        CHECK(history[0].flags & F_BAD, "3 bledy: flaga");
        CHECK(history[0].text.s.find('?') != std::string::npos, "3 bledy: znaki '?' w '" << history[0].text.s << "'");
        std::cout << "   3 bledy w slowie -> '" << history[0].text.s << "'\n";
    }
}

void testAutoPolarity() {
    using namespace POCSAG_Utils;
    std::cout << "== polaryzacja AUTO\n";
    cfg.polarity = 0;
    cfg.learnedInv = -1;
    cfg.baudIdx = 1;
    curInv = false;                 // zaczyna od zlego wariantu
    radioInit();
    resetState();
    uint32_t ric = 1234567;
    std::string t = randomText(false, capacity(ric, false));
    String err;
    transmit(ric, 3, false, String(t.c_str()), err);    // AUTO bez wykrycia nadaje jak NORM
    CHECK(radio.lastTxSync == (~FSC & 0xFFFFFFFFUL), "AUTO nadaje z odwroceniem (NORM)");
    for (int i = 0; i < 4 && cfg.learnedInv < 0; i++) receiveLastTx(1500, 300);
    CHECK(cfg.learnedInv == 1, "wykryta polaryzacja " << (int)cfg.learnedInv);
    resetState();
    receiveLastTx();
    CHECK(history.size() == 1 && history[0].text.s == t, "po wykryciu pelny odbior");
    saveSettings();
    Settings before = cfg;
    loadSettings();
    CHECK(cfg.learnedInv == before.learnedInv, "wykryta polaryzacja zapisana w NVS");
}

void testMultiMessage() {
    using namespace POCSAG_Utils;
    std::cout << "== dwie wiadomosci w jednym nadaniu + sam ton\n";
    cfg.polarity = 1;
    cfg.baudIdx = 0;
    radioInit();
    resetState();
    // paczka recznie: adres A (ramka 0) + 2 slowa tresci, IDLE, adres B (ramka 3, slowo 6) bez tresci, adres C (ramka 5) z cyframi
    auto alphaWords = [](const char* txt, std::vector<uint32_t>& out) {
        uint32_t acc = 0; int nb = 0; size_t len = strlen(txt);
        for (size_t i = 0; i <= len; i++) {
            uint8_t sym = i == len ? 4 : txt[i];
            for (int b = 0; b < 7; b++) { acc = (acc << 1) | ((sym >> b) & 1); if (++nb == 20) { out.push_back(bchEnc((1UL << 20) | acc)); acc = 0; nb = 0; } }
        }
        if (nb) { for (; nb < 20; nb++) acc <<= 1; out.push_back(bchEnc((1UL << 20) | acc)); }
    };
    std::vector<uint32_t> cw(32, IDLE_CW);
    uint32_t ricA = 800000, ricB = 800003, ricC = 800005;
    cw[0] = bchEnc(((ricA >> 3) << 2) | 3);
    std::vector<uint32_t> a; alphaWords("HELLO", a);
    for (size_t i = 0; i < a.size(); i++) cw[1 + i] = a[i];
    cw[6] = bchEnc(((ricB >> 3) << 2) | 1);
    cw[10] = bchEnc(((ricC >> 3) << 2) | 0);
    // cyfry "112" + spacje
    uint32_t acc = 0; const uint8_t digs[5] = {1, 1, 2, 0xC, 0xC};
    for (int d = 0; d < 5; d++) for (int b = 0; b < 4; b++) acc = (acc << 1) | ((digs[d] >> b) & 1);
    cw[11] = bchEnc((1UL << 20) | acc);
    std::vector<int> bits;
    for (int i = 0; i < 576; i++) bits.push_back(i & 1);
    for (int b = 0; b < 2; b++) {
        for (int i = 31; i >= 0; i--) bits.push_back(((~FSC) >> i) & 1);
        for (int k = 0; k < 16; k++) for (int i = 31; i >= 0; i--) bits.push_back(((~cw[b * 16 + k]) >> i) & 1);
    }
    airNoise(100, 512);
    airBits(bits, 512);
    airNoise(2200, 512);
    runMs(5000);
    CHECK(history.size() == 3, "3 wiadomosci, jest " << history.size());
    if (history.size() == 3) {
        CHECK(history[2].ric == ricA && history[2].text.s == "HELLO", "A: " << history[2].ric << " '" << history[2].text.s << "'");
        CHECK(history[1].ric == ricB && history[1].text.s == "" && history[1].func == 1, "B (sam ton): " << history[1].ric << " '" << history[1].text.s << "'");
        CHECK(history[0].ric == ricC && history[0].text.s == "112" && (history[0].flags & F_NUM), "C (cyfry): " << history[0].ric << " '" << history[0].text.s << "'");
    }
}

void testNoise() {
    using namespace POCSAG_Utils;
    std::cout << "== 10 min szumu przy AUTO (falszywe wiadomosci?)\n";
    cfg.polarity = 0;
    cfg.learnedInv = -1;
    cfg.baudIdx = 2;
    radioInit();
    resetState();
    radio.packets = 0;
    airNoise(2400 * 600, 2400);
    CHECK(history.empty(), "z szumu wiadomosci: " << history.size());
    std::cout << "   paczek z szumu (falszywy FSC): " << radio.packets << "\n";
}

void testParsing() {
    using namespace POCSAG_Utils;
    std::cout << "== podpis nadawcy, czestotliwosc, czas PL\n";
    struct { const char* t; bool ok; uint32_t ric; } s[] = {
        {"(148054) IDZ DO BIURA", true, 148054}, {"(148054)", true, 148054}, {"(pilne) spotkanie", false, 0},
        {"12:30 spotkanie", false, 0}, {"(12345678) za dlugi", false, 0}, {"101: TAKADAM", true, 101},
        {"101:bez spacji", true, 101}, {"101:", true, 101}, {"15:00 zebranie", false, 0}, {"Uwaga: 101 osob", false, 0},
        {"12345678: za dlugi", false, 0}, {"(5) (123) dalej", true, 5},
    };
    for (auto& c : s) {
        uint32_t r = 0;
        bool ok = senderFromText(String(c.t), r);
        CHECK(ok == c.ok && (!ok || r == c.ric), "podpis '" << c.t << "' -> " << ok << " " << r);
    }
    struct { const char* in; bool ok; uint32_t hz; } f[] = {
        {"439.9875", true, 439987500}, {"446,15625", true, 446156250}, {"P13", true, 446156250}, {"p1", true, 446006250},
        {"P16", true, 446193750}, {"P17", false, 0}, {"433", true, 433000000}, {"868.5", true, 868500000},
        {"149.9", false, 0}, {"961", false, 0}, {"4x6", false, 0}, {"", false, 0}, {"144.800", false, 0},
    };
    for (auto& c : f) {
        uint32_t hz = 0;
        bool ok = parseFreq(String(c.in), hz);
        CHECK(ok == c.ok && (!ok || hz == c.hz), "czestotliwosc '" << c.in << "' -> " << ok << " " << hz);
    }
    CHECK(freqString(439987500).s == "439.9875", freqString(439987500).s);
    CHECK(freqString(446156250).s == "446.15625", freqString(446156250).s);
    CHECK(freqString(433000000).s == "433.0000", freqString(433000000).s);
    cfg.localTime = true;
    tmElements_t tm = {0, 59, 0, 0, 29, 3, 2026 - 1970};
    time_t t = makeTime(tm);
    CHECK(toLocal(t) - t == 3600, "29.03.2026 00:59 UTC = CET");
    CHECK(toLocal(t + 60) - t - 60 == 7200, "29.03.2026 01:00 UTC = CEST");
    tm = {0, 59, 0, 0, 25, 10, 2026 - 1970};
    t = makeTime(tm);
    CHECK(toLocal(t) - t == 7200, "25.10.2026 00:59 UTC = CEST");
    CHECK(toLocal(t + 60) - t - 60 == 3600, "25.10.2026 01:00 UTC = CET");
    tm = {0, 0, 12, 0, 5, 11, 2026 - 1970};
    CHECK(hhmm((uint32_t)makeTime(tm)).s == "13:00", "05.11.2026 12:00 UTC -> " << hhmm((uint32_t)makeTime(tm)).s);
}

void testReplyAndSignature() {
    using namespace POCSAG_Utils;
    std::cout << "== podpis przy nadawaniu i ODPOWIEDZ\n";
    cfg.polarity = 1;
    cfg.baudIdx = 1;
    cfg.ownRic = 100;
    cfg.groupRic = 2000000;
    cfg.signature = 1;
    radioInit();
    CHECK(withSignature("ALA", false).s == "(100) ALA", withSignature("ALA", false).s);
    CHECK(withSignature("555", true).s == "(100) 555", "cyfry z podpisem (RIC)");
    cfg.signature = 2;
    CHECK(withSignature("ALA", false).s == "100: ALA", withSignature("ALA", false).s);
    CHECK(withSignature("555", true).s == "555", "cyfry bez podpisu RIC:");
    CHECK(capacity(100, false) == capacity(4, false), "pojemnosc zalezy od ramki");
    cfg.signature = 1;

    auto addRx = [](uint32_t ric, uint8_t flags, const char* text) {
        Msg m; m.time = 0; m.ric = ric; m.func = 3; m.flags = flags; m.rssi = -80; m.baud = 1200; m.text = text; m.alt = "";
        history.insert(history.begin(), m);
    };
    resetState();
    addRx(100, F_MINE, "(101) CZESC");
    sel = 0; reply();
    CHECK(screen == SCR_COMPOSE && composeRicStr.s == "101" && composeStep == 1 && !composeGroup, "odp. na podpis (101)");
    resetState();
    addRx(100, F_MINE, "101: CZESC");
    sel = 0; reply();
    CHECK(composeRicStr.s == "101" && composeStep == 1, "odp. na podpis 101:");
    resetState();
    addRx(2000000, F_GROUP, "DO WSZYSTKICH");
    sel = 0; reply();
    CHECK(composeGroup && composeStep == 1, "odp. na grupowa = grupa");
    resetState();
    addRx(100, F_MINE, "BEZ PODPISU");
    sel = 0; reply();
    CHECK(composeStep == 0 && composeRicStr.s == "", "odp. na moja bez podpisu = wpisz RIC");
    resetState();
    addRx(148054, 0, "IDZ DO BIURA");
    sel = 0; reply();
    CHECK(composeRicStr.s == "148054" && composeStep == 1, "odp. na podsluch = ten pager");
    cfg.ownRic = 0;
}

void testKeyboard() {
#ifdef HAS_TCA8418_KEYBOARD
    std::cout << "== klawiatura T-Deck Pro (warstwy)\n";
    using namespace TDECKPRO_Keyboard;
    simMicros += 10000000;
    CHECK(keyPressed(9) == 'q', "q");
    keyPressed(KEY_ALT);
    CHECK((uint8_t)keyPressed(7) == 181, "Alt+E = gora");
    keyPressed(KEY_ALT);
    CHECK((uint8_t)keyPressed(27) == 182, "Alt+X = dol");
    keyPressed(KEY_ALT);
    CHECK((uint8_t)keyPressed(9) == 27, "Alt+Q = ESC");
    keyPressed(KEY_SYM);
    CHECK(keyPressed(8) == '1', "Sym+W = 1");
    keyPressed(KEY_SYM);
    CHECK(keyPressed(9) == '#', "Sym+Q = #");
    CHECK(keyPressed(33) == '0', "mikrofon = 0");
    keyPressed(KEY_LSHIFT);
    CHECK(keyPressed(19) == 'A', "Shift+A");
    CHECK(keyPressed(19) == 'a', "Shift tylko na jeden klawisz");
    keyPressed(KEY_LSHIFT);
    simMicros += 100000;
    keyPressed(KEY_RSHIFT);
    CHECK(capsLock, "Shift 2x = CAPS");
    CHECK(keyPressed(19) == 'A' && keyPressed(18) == 'S', "CAPS: wielkie");
    keyPressed(KEY_LSHIFT);
    CHECK(keyPressed(19) == 'a', "Shift przy CAPS = male");
    simMicros += 1000000;
    keyPressed(KEY_LSHIFT);
    simMicros += 100000;
    keyPressed(KEY_LSHIFT);
    CHECK(!capsLock, "CAPS wylaczony");
    keyPressed(KEY_SYM);
    simMicros += 4000000;
    CHECK(keyPressed(8) == 'w', "Sym wygasa po 3 s");
    CHECK(toDigit('w') == '1' && toDigit('c') == '9' && toDigit('m') == '.' && toDigit('g') == 'g', "litery -> cyfry");
#endif
    std::cout << "== litery -> cyfry w polach RIC / MHz\n";
    using POCSAG_Utils::keyDigit;
    CHECK(keyDigit('w') == '1' && keyDigit('c') == '9' && keyDigit('o') == '0' && keyDigit('m') == '.' && keyDigit('g') == 'g', "POCSAG: litery -> cyfry (o = 0)");
}

void typeKeys(const char* s) {
    for (const char* p = s; *p; p++) {
        POCSAG_Utils::processKey(*p);
        runMs(70);
    }
}

void dumpScreen(std::ofstream& out, const std::string& name) {
    currentScreenName = name;
    POCSAG_Utils::uiDirty = true;
    POCSAG_Utils::lastKeyMs = 0;
    items.clear();
    POCSAG_Utils::draw();
    out << "======== " << name << " ========\n" << lastScreen << "\n";
}

void testUi(const std::string& outDir) {
    using namespace POCSAG_Utils;
    std::string screensFile = outDir + "/ekrany_" + VARIANT + ".txt";
    std::cout << "== ekrany " << SCR_W << "x" << SCR_H << " (pelna sciezka z klawiatury) -> " << screensFile << "\n";
    std::ofstream out(screensFile);
    tmElements_t tm = {0, 34, 11, 0, 5, 11, 2026 - 1970};
    simUtc = makeTime(tm);
    cfg.polarity = 1;
    cfg.baudIdx = 1;
    cfg.freqHz = 446156250;
    cfg.ownRic = 1234560;
    cfg.groupRic = 2000000;
    cfg.signature = 1;
    radioInit();
    resetState();
    dumpScreen(out, "lista pusta");

    // nowa wiadomosc z klawiatury: N, RIC litery->cyfry (w e r s d f z = 1234567 ... tu 148054), ENTER, tresc, ENTER
    processKey('n');
    runMs(100);
    for (int i = 0; i < 8; i++) processKey((char)8);
    typeKeys("wsxa");                   // a nie jest cyfra: pominieta
    processKey('m');                    // m = kropka: w RIC pominieta
    typeKeys("zds");
    dumpScreen(out, "nowa: RIC");
    CHECK(composeRicStr.s == "148754", "RIC z liter: " << composeRicStr.s);
    composeRicStr = "148054";
    processKey(13);
    typeKeys("IDZ DO BIURA ");
    processKey('#');
    typeKeys("12");
    dumpScreen(out, "nowa: tresc");
    processKey(13);
    runMs(200);
    CHECK(radio.txCount > 0 && history.size() == 1 && (history[0].flags & F_SENT), "nadana z klawiatury");
    if (!history.empty()) CHECK(history[0].text.s == "(1234560) IDZ DO BIURA #12", "tresc z podpisem: '" << history[0].text.s << "'");
    receiveLastTx();                    // wlasne nadanie wraca jak z eteru
    CHECK(history.size() == 2 && history[0].ric == 148054 && history[0].text.s == "(1234560) IDZ DO BIURA #12", "odebrana wlasna");

    // kilka obcych + do mnie + grupowa
    const char* texts[] = {"CZEKAJ NA PARKINGU", "BRAMA-012 0121, 0123, 0124", "Dluga wiadomosc ktora na liscie zajmie wiecej niz trzy linie tekstu i powinna dostac wielokropek na koncu"};
    uint32_t rics[] = {146935, 154255, 1234560};
    for (int i = 0; i < 3; i++) {
        String err;
        CHECK(transmit(rics[i], 2, false, String(texts[i]), err), "nadanie " << i << " " << err.s);
        receiveLastTx();
    }
    String err;
    CHECK(transmit(2000000, 3, false, String("(101) SPOTKANIE 15:00"), err), "grupowa");
    receiveLastTx();
    CHECK(transmit(555555, 0, true, String("0123-456(78)"), err), "cyfrowa");
    receiveLastTx();
    CHECK(history.size() == 7, "7 wiadomosci na liscie, jest " << history.size());
    CHECK(alertPulses() >= 2, "alarm dla mojej i grupowej (impulsow " << alertPulses() << ")");
#if !defined(BOARD_MOTOR_PIN) && defined(HAS_I2S)
    runMs(3000);
    CHECK(!spkInst && !spkOn, "po alarmie sterownik I2S odinstalowany (glosnik nie pracuje poza sygnalem)");
#endif
    dumpScreen(out, "lista z wiadomosciami");
    processKey((char)182);
    processKey((char)182);
    dumpScreen(out, "lista przewinieta");
    processKey(13);
    dumpScreen(out, "szczegoly");
    processKey('t');
    dumpScreen(out, "szczegoly drugi odczyt");
    processKey(27);
    processKey('o');
    dumpScreen(out, "odpowiedz");
    processKey(27);
    processKey('c');
    for (int i = 0; i < 10; i++) processKey((char)8);
    typeKeys("P13");
    dumpScreen(out, "czestotliwosc");
    processKey(13);
    CHECK(cfg.freqHz == 446156250, "P13");
    processKey('u');
    for (int i = 0; i < SETTINGS_ITEMS; i++) {
        setSel = i;
        dumpScreen(out, "ustawienia " + std::to_string(i));
    }
    setSel = 8;
    processKey(13);
    CHECK(cfg.txPower == 22, "moc 20 -> 22, jest " << (int)cfg.txPower);
    processKey(13);
    CHECK(cfg.txPower == 0, "moc 22 -> 0");
    setSel = 11;
    processKey(13);
    for (int i = 0; i < 10; i++) processKey((char)8);
    typeKeys("-1200");
    dumpScreen(out, "korekta");
    processKey(13);
    CHECK(cfg.freqCorrHz == -1200, "korekta -1200");
    CHECK(fabsf(radio.freq - 446.15505f) < 0.0005f, "korekta w radiu " << radio.freq);
    processKey(27);
    int before = loraSetupCount;
    processKey('x');                            // 11.11: X wychodzi od razu (bez ekranu pytania)
    dumpScreen(out, "wyjscie");
    CHECK(!isActive() && loraSetupCount == before + 1 && transmitFlag, "wyjscie do LoRa");
    CHECK(!cfg.active, "zapisane: nieaktywny");

    // historia przezywa restart
    std::vector<Msg> keep = history;
    loadHistory();
    bool same = keep.size() == history.size();
    for (size_t i = 0; same && i < keep.size(); i++) same = keep[i].text.s == history[i].text.s && keep[i].ric == history[i].ric && keep[i].flags == history[i].flags;
    CHECK(same, "historia po odczycie z pliku");
    simUtc = 0;
}

// ---------------------------------------------------------------- T-Deck Plus: bez GPS, kulka, strony, wygaszanie

void testPlusExtras(const std::string& outDir) {
    using namespace POCSAG_Utils;
    std::cout << "== Plus: nadanie bez GPS, kulka, przewijanie, wygaszanie ekranu\n";
    std::ofstream out(outDir + "/ekrany_" + VARIANT + "_dodatkowe.txt");
    simUtc = 0;                                         // brak czasu z GPS
    enter();
    resetState();
    cfg.polarity = 1;
    cfg.baudIdx = 1;
    cfg.ownRic = 1234560;
    cfg.signature = 1;
    cfg.filterMine = false;
    radioInit();

    // nadanie bez GPS: z klawiatury, RIC literami (o = 0)
    int tx0 = radio.txCount;
    processKey('n');
    runMs(100);
    for (int i = 0; i < 8; i++) processKey((char)8);
    typeKeys("wsxoxd");
    CHECK(composeRicStr.s == "148085", "RIC z liter z o=0: " << composeRicStr.s);
    processKey(13);
    typeKeys("BEZ GPS");
    dumpScreen(out, "nowa bez GPS");
    processKey(13);
    runMs(200);
    CHECK(radio.txCount == tx0 + 1, "nadanie bez GPS (nadan " << radio.txCount - tx0 << ")");
    CHECK(!history.empty() && history[0].time == 0 && (history[0].flags & F_SENT), "wpis nadanej bez czasu");
    if (!history.empty()) CHECK(msgHeader(history[0]).s.rfind("--:--", 0) == 0, "naglowek --:-- : " << msgHeader(history[0]).s);
    receiveLastTx();
    CHECK(history.size() >= 2 && history[0].ric == 148085 && history[0].text.s == "(1234560) BEZ GPS", "odbior wlasnego nadania bez GPS");
    dumpScreen(out, "lista bez GPS");

    // kulka: przerwanie wrzuca do kolejki, loop() obsluguje
    screen = SCR_LIST;
    sel = 0;
    simMicros += 1000000;
    joystick((char)182);
    simMicros += 30000;
    joystick((char)182);                                // ta sama seria toczenia (< 120 ms): pominiete
    runMs(10);
    CHECK(sel == 1, "kulka w dol o jedna (sel " << sel << ")");
    simMicros += 200000;
    joystick((char)181);
    runMs(10);
    CHECK(sel == 0, "kulka w gore");
    simMicros += 400000;
    joystick((char)183);
    runMs(10);
    CHECK(screen == SCR_DETAIL, "kulka w prawo = otworz");
    simMicros += 400000;
    joystick((char)180);
    runMs(10);
    CHECK(screen == SCR_LIST, "kulka w lewo = wstecz");
    buttonSingle();
    CHECK(screen == SCR_LIST && sel == 1, "klik kulki = w dol (sel " << sel << ")");
    processKey(13);
    CHECK(screen == SCR_DETAIL, "ENTER z klawiatury = otworz");
    buttonDouble();
    CHECK(screen == SCR_LIST, "2x klik = wstecz");

    // 06.11 (uzytkownik: "nie umiem przewijac kolejnych wiadomosci"): nowa wiadomosc co 11 s cofala liste na gore.
    // Teraz nie przestawia ogladanej; spacja = do najnowszej; nieprzeczytane z gwiazdka i licznikiem.
    {
        auto nowa = [](uint32_t ric, const char* t) {
            Msg x;
            x.time = 0; x.ric = ric; x.func = 3; x.flags = F_NEW; x.rssi = -95; x.baud = 512; x.text = String(t); x.alt = "";
            return x;
        };
        while (history.size() < 8) history.push_back(nowa(500 + (uint32_t)history.size(), "STARA"));
        for (auto& h : history) h.flags &= ~F_NEW;
        screen = SCR_LIST; sel = 0; scrollTop = 0;
        for (int i = 0; i < 4; i++) processKey((char)182);
        dumpScreen(out, "lista przewinieta");
        int sel0 = sel, top0 = scrollTop;
        uint32_t ogladany = history[sel].ric;
        addHistory(nowa(990001, "NOWA 1"));
        CHECK(history[sel].ric == ogladany && sel == sel0 + 1, "przewinieta lista: zaznaczenie na tej samej (sel " << sel << ")");
        CHECK(scrollTop == top0 + 1, "przewinieta lista: ten sam wycinek (scrollTop " << scrollTop << ")");
        dumpScreen(out, "lista przewinieta + nowa");
        CHECK(lastScreen.find("Wyzej nowe: 1") != std::string::npos, "podpowiedz o nowej nad widokiem");
        CHECK(lastScreen.find("nowe 1") != std::string::npos, "licznik nowych w naglowku");
        CHECK(history[sel].ric == ogladany, "po rysowaniu nadal ta sama (ensureVisible)");
        processKey(' ');
        CHECK(sel == 0 && scrollTop == 0 && history[0].ric == 990001, "spacja = najnowsza");
        CHECK(newCount() == 0, "najnowsza przeczytana po spacji (" << newCount() << ")");
        addHistory(nowa(990002, "NOWA 2"));
        CHECK(sel == 0 && history[0].ric == 990002, "lista na gorze: pokazuje najnowsza");
        dumpScreen(out, "lista na gorze + nowa");
        CHECK(lastScreen.find("*--:--") != std::string::npos, "gwiazdka przy nieprzeczytanej");
        processKey(13);
        CHECK(screen == SCR_DETAIL && newCount() == 0, "otwarta = przeczytana");
        addHistory(nowa(990003, "NOWA 3"));
        CHECK(screen == SCR_DETAIL && history[sel].ric == 990002, "szczegoly: dalej ta sama wiadomosc");
        processKey((char)181);
        CHECK(history[sel].ric == 990003 && newCount() == 0, "kulka w gore w szczegolach = nowsza, przeczytana");
        processKey((char)180);
        for (int i = 0; i < 3; i++) history.erase(history.begin());
        sel = 0; scrollTop = 0;

        // uzytkownik 06.11: "na tdecku powinny zmiescic sie 3 najnowsze odebrane/wyslane wiadomosci"
        const char* dlugi = "ABCDEFGHIJKLMNOPQRSTUVWXYZ 0123456789 ABCDEFGHIJKLMNOPQRSTUVWXYZ";
        Msg w1 = nowa(880001, dlugi), w2 = nowa(880002, dlugi), w3 = nowa(880003, dlugi);
        w2.flags = F_SENT;
        addHistory(w1); addHistory(w2); addHistory(w3);
        screen = SCR_LIST; sel = 0; scrollTop = 0;
        dumpScreen(out, "lista 3 najnowsze dlugie");
        CHECK(lastScreen.find("880003") != std::string::npos && lastScreen.find(">880002") != std::string::npos &&
              lastScreen.find("880001") != std::string::npos, "3 najnowsze (odebrane i nadana) na jednym ekranie");
        CHECK(lastScreen.find("...") == std::string::npos, "na liscie pelne wiadomosci (bez ...)");
        size_t ile = 0;
        for (size_t q = lastScreen.find("0123456789"); q != std::string::npos; q = lastScreen.find("0123456789", q + 1)) ile++;
        CHECK(ile == 3, "3 pelne tresci na ekranie (" << ile << ")");
        for (int i = 0; i < 3; i++) history.erase(history.begin());
        sel = 0; scrollTop = 0;

        // uzytkownik 07.11: "daj nadawce w t decku na naglowek", "relacja np 100 do 102"
        Msg r1 = nowa(102, "(100) TEST RELACJI");
        Msg r2 = nowa(100, "101: ODPOWIEDZ");
        r2.flags = F_SENT;
        Msg r3 = nowa(102, "BEZ PODPISU 12:30");
        addHistory(r1); addHistory(r2); addHistory(r3);
        screen = SCR_LIST; sel = 0; scrollTop = 0;
        dumpScreen(out, "lista relacja nadawca");
        CHECK(lastScreen.find("100>102 F3") != std::string::npos, "naglowek: 100>102");
        CHECK(lastScreen.find("101>100 F3 NADANA") != std::string::npos, "naglowek nadanej: 101>100");
        CHECK(lastScreen.find("(100)") == std::string::npos && lastScreen.find("TEST RELACJI") != std::string::npos, "tresc bez podpisu (100)");
        CHECK(lastScreen.find("101:") == std::string::npos && lastScreen.find("ODPOWIEDZ") != std::string::npos, "tresc bez podpisu 101:");
        CHECK(lastScreen.find("BEZ PODPISU 12:30") != std::string::npos, "bez podpisu: tresc cala");
        sel = 2;
        processKey(13);
        dumpScreen(out, "szczegoly relacja");
        CHECK(lastScreen.find("100 > 102") != std::string::npos && lastScreen.find("(100)") == std::string::npos, "szczegoly: 100 > 102");
        CHECK(history[2].text.s == "(100) TEST RELACJI", "zapisana tresc z podpisem (do odpowiedzi)");
        processKey((char)180);
        for (int i = 0; i < 3; i++) history.erase(history.begin());
        sel = 0; scrollTop = 0;
    }

    // dluga tresc: strony pod ENTER
    Msg m;
    m.time = 0; m.ric = 777; m.func = 3; m.flags = 0; m.rssi = -70; m.baud = 1200; m.alt = "";
    std::string longText;
    for (int i = 0; i < 50; i++) longText += "SLOWO" + std::to_string(i) + " ";
    m.text = String(longText);
    history.insert(history.begin(), m);
    sel = 0;
    processKey(13);
    dumpScreen(out, "szczegoly dlugie str 1");
    CHECK(detailLines > detailPerPage, "dluga tresc na kilka stron (" << detailLines << " linii, " << detailPerPage << " na stronie)");
    CHECK(lastScreen.find("str 1/") != std::string::npos, "numer strony 1");
    processKey(13);
    dumpScreen(out, "szczegoly dlugie str 2");
    CHECK(detailTop == detailPerPage && lastScreen.find("str 2/") != std::string::npos, "ENTER = strona 2");
    for (int i = 0; i < 10 && detailTop != 0; i++) processKey(13);
    CHECK(detailTop == 0, "po ostatniej stronie od poczatku");
    processKey((char)180);

    // ustawienia: 16 pozycji na 240 px - przewijane, kazda widoczna po wybraniu
    processKey('u');
    for (int i = 0; i < SETTINGS_ITEMS; i++) {
        setSel = i;
        dumpScreen(out, "ustawienia " + std::to_string(i));
        CHECK(lastScreen.find(settingLabel(i)) != std::string::npos, "ustawienie " << i << " widoczne");
    }
    processKey((char)180);

    // wygaszanie TFT (tryb ECO trackera): 30 s bez klawisza, zapala klawisz i nowa wiadomosc
    displayEcoMode = true;
    displayState = true;
    int off0 = displayOffCount;
    processKey((char)182);
    runMs(29000);
    CHECK(displayState, "ekran swieci przed 30 s");
    runMs(2000);
    CHECK(!displayState && displayOffCount == off0 + 1, "ekran wygaszony po 30 s");
    processKey((char)181);
    CHECK(displayState, "klawisz zapala ekran");
    runMs(31000);
    CHECK(!displayState, "znow wygaszony");
    String err;
    CHECK(transmit(1234560, 3, false, String("BUDZIK"), err), "nadanie do mnie " << err.s);
    receiveLastTx();
    CHECK(displayState, "nowa wiadomosc zapala ekran");
    // czas z ustawien trackera (uzytkownik 07.11): np. 10 s
    testTimeoutMs = 10000;
    processKey((char)182);
    runMs(9000);
    CHECK(displayState, "ekran swieci przed 10 s (czas trackera)");
    runMs(2000);
    CHECK(!displayState, "ekran wygaszony po 10 s (czas trackera)");
    processKey((char)181);
    testTimeoutMs = 30000;
    displayEcoMode = false;
}

// Nadanie jak z kodera na PC: dowolnie dluga tresc (wiele paczek), preambula 576 1010..., bity POCSAG.
std::vector<int> pcTxBits(uint32_t ric, uint8_t func, const std::string& text) {
    using namespace POCSAG_Utils;
    std::vector<uint32_t> cw;
    while (cw.size() < (ric & 7) * 2) cw.push_back(IDLE_CW);
    cw.push_back(bchEnc(((ric >> 3) << 2) | (func & 3)));
    std::vector<int> bits;
    for (unsigned char c : text + std::string(1, '\x04'))
        for (int j = 0; j < 7; j++) bits.push_back((c >> j) & 1);
    while (bits.size() % 20) bits.push_back(0);
    for (size_t i = 0; i < bits.size(); i += 20) {
        uint32_t d = 0;
        for (int j = 0; j < 20; j++) d = (d << 1) | (uint32_t)bits[i + j];
        cw.push_back(bchEnc((1UL << 20) | d));
    }
    cw.push_back(IDLE_CW);
    while (cw.size() % 16) cw.push_back(IDLE_CW);
    std::vector<int> v;
    for (int i = 0; i < 576; i++) v.push_back(i % 2 == 0 ? 1 : 0);
    for (size_t p = 0; p < cw.size(); p += 16) {
        for (int i = 31; i >= 0; i--) v.push_back((int)((FSC >> i) & 1));
        for (size_t k = p; k < p + 16; k++)
            for (int i = 31; i >= 0; i--) v.push_back((int)((cw[k] >> i) & 1));
    }
    return v;
}

// 06.11 (uzytkownik: "popraw tdeck dlugie wiadomosci"): przechwycenie po preambule bralo ~3,7 paczki,
// dalsze paczki ginely. Teraz kolejne paczki po FSC.
void testLongMessages() {
    using namespace POCSAG_Utils;
    std::cout << "== dlugie wiadomosci z PC (wiele paczek)\n";
    cfg.ownRic = 0;
    cfg.filterMine = false;
    int cases = 0;
    for (int pol = 1; pol <= 2; pol++) {                // 1 = NORM (uklad odwraca), 2 = bez odwracania
        cfg.polarity = (uint8_t)pol;
        for (int b = 0; b < 3; b++) {
            cfg.baudIdx = b;
            radioInit();
            for (int len : {40, 60, 61, 62, 100, 160, 240}) {
                resetState();
                uint32_t ric = 1234567 - (uint32_t)(len % 8);
                std::string t = randomText(false, len);
                std::vector<int> v = pcTxBits(ric, 3, t);
                if (pol == 1) for (auto& x : v) x ^= 1;  // NORM: w ukladzie bit 1 = wyzsza, w POCSAG nizsza
                airNoise(300, curBaud());
                airBits(v, curBaud());
                airNoise(2100, curBaud());
                runMs(4 * batchMs());
                cases++;
                bool ok = history.size() == 1 && history[0].ric == ric && history[0].text.s == t && !(history[0].flags & F_BAD);
                CHECK(ok, "dluga pol=" << pol << " b=" << b << " len=" << len << " paczek " << (v.size() - 576) / 544 << ": "
                          << (history.empty() ? std::string("brak") : history[0].text.s));
                CHECK(!contMode, "po nadaniu z powrotem zaczep na preambule (b=" << b << " len=" << len << ")");
            }
            // zaraz po dlugiej krotka: tryb kolejnych paczek nie zjada nastepnego nadania
            resetState();
            std::vector<int> v1 = pcTxBits(1234567, 3, randomText(false, 200));
            std::vector<int> v2 = pcTxBits(1234560, 3, "KROTKA PO DLUGIEJ");
            if (pol == 1) { for (auto& x : v1) x ^= 1; for (auto& x : v2) x ^= 1; }
            airNoise(300, curBaud());
            airBits(v1, curBaud());
            airNoise(400, curBaud());
            airBits(v2, curBaud());
            airNoise(2100, curBaud());
            runMs(4 * batchMs());
            CHECK(history.size() == 2 && history[0].text.s == "KROTKA PO DLUGIEJ", "krotka zaraz po dlugiej (pol=" << pol << " b=" << b << ", " << history.size() << ")");
        }
    }
    std::cout << "   przypadkow: " << cases << "\n";
    cfg.polarity = 1;
}

int main(int argc, char** argv) {
    std::string outDir = argc > 1 ? argv[1] : ".";
    simMicros = 5000000;
    POCSAG_Utils::setup();
    POCSAG_Utils::enter();
    testParsing();
    testKeyboard();
    testLoopback();
    testBitErrors();
    testMultiMessage();
    testLongMessages();
    testAutoPolarity();
    testReplyAndSignature();
    testNoise();
    POCSAG_Utils::cfg.ownRic = 0;
    testUi(outDir);
#ifndef HAS_EPAPER
    testPlusExtras(outDir);
#endif
    for (auto& e : layoutErrors) { std::cout << "UKLAD: " << e << "\n"; failures++; }

    // nadanie do sprawdzenia niezaleznym dekoderem (descrambler-cli pocsag): bity z eteru do pliku
    {
        using namespace POCSAG_Utils;
        std::ofstream f(outDir + "/nadania_" + VARIANT + ".txt");
        cfg.polarity = 1;
        cfg.signature = 1;
        cfg.ownRic = 100;
        enter();
#ifdef HAS_EPAPER
        const char* t[] = {"TEST T-DECK PRO 512", "TEST T-DECK PRO 1200", "TEST T-DECK PRO 2400"};
#else
        const char* t[] = {"TEST T-DECK PLUS 512", "TEST T-DECK PLUS 1200", "TEST T-DECK PLUS 2400"};
#endif
        for (int b = 0; b < 3; b++) {
            cfg.baudIdx = b;
            radioInit();
            String err;
            transmit(1234560 + b, 3, false, withSignature(t[b], false), err);
            f << BAUDS[b] << " ";
            for (int bit : txBits()) f << bit;
            f << "\n";
        }
        String err;
        cfg.baudIdx = 1;
        radioInit();
        transmit(555555, 0, true, String("0123-456"), err);
        f << 1200 << " ";
        for (int bit : txBits()) f << bit;
        f << "\n";
    }
    std::cout << "\nSPRAWDZEN: " << checks << ", BLEDOW: " << failures << "\n";
    return failures ? 1 : 0;
}
