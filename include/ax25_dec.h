/* AX25_DEC: dekoder APRS / AX.25 z dzwieku (AFSK 1200 Bell 202) - SP9TKN 2026
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 *
 * 21.11 (uzytkownik: "rozpocznij prace nad aprs" - APRS 2 m i z satelitow, tez w tle za SSTV / radiem): czysty C++
 * (bez Arduino) - ten sam kod testowany na PC (nagrania z RSP1B / T-Decka) i na T-Decku.
 * Tor: filtr pasmowy -> korelatory 1200 / 2200 Hz (okno 1 bitu) w 3 wariantach pochylenia (twist: tor z / bez
 * de-emfazy) -> petla zegara bitow (PLL) -> NRZI -> HDLC (flagi, usuwanie wstawionych zer) -> FCS (CRC-16 X.25)
 * -> adresy AX.25 -> TNC2 "SRC>DST,DIGI*:info". Powtorzenia tej samej ramki z kilku wariantow odrzucane.
 */

#ifndef AX25_DEC_H_
#define AX25_DEC_H_

#include <stdint.h>
#include <stddef.h>

namespace AX25 {

    const int MAX_FRAME = 340;                      // adresy (do 10 x 7) + ctrl + pid + info (256) + FCS
    const int TNC2_MAX = 420;

    struct Frame {
        uint8_t  raw[MAX_FRAME];                    // ramka bez FCS
        int      len = 0;
        char     tnc2[TNC2_MAX];                    // "SRC>DST,DIGI*:info" - info bajt w bajt (Mic-E ma znaki < 0x20)
        char     disp[TNC2_MAX];                    // to samo, znaki niedrukowalne jako '.' (ekran, log)
        char     src[10], dst[10];
        char     via[10];                           // 21.11: ostatni prawdziwy digi z bitem H (nie WIDEn/RELAY/TRACE); pusto = bezp.
        int      infoOff = 0;                       // poczatek info w tnc2 / disp
        int      infoLen = 0;
        uint8_t  ctrl = 0, pid = 0;
        uint8_t  nDigi = 0;
        uint8_t  variant = 0;                       // ktory wariant demodulatora (statystyka)
    };

    typedef void (*FrameCb)(const Frame& f, void* user);

    uint16_t fcs(const uint8_t* p, int n);          // CRC-16 X.25 (odbita, 0xFFFF, wynik zanegowany)
    bool parse(const uint8_t* b, int n, Frame& f);  // bajty ramki (bez FCS) -> TNC2; false = to nie AX.25

    class Hdlc {                                    // bity po NRZI -> ramki z poprawnym FCS
    public:
        void reset();
        bool pushBit(uint8_t b);                    // true = ramka gotowa (frame() / frameLen(), bez FCS)
        const uint8_t* frame() const { return buf; }
        int  frameLen() const { return flen; }
        uint32_t crcBad = 0;
        uint32_t fixed = 0;                         // 21.11: ramki naprawione (1 bit / 2 sasiednie bity)
        int      badLen = 0;                        // 21.11: dlugosc ostatniej ramki z blednym CRC (przechwyt do analizy)
        bool     busy() const { return inFrame && n >= 8; }     // w srodku ramki (>= 8 bajtow)
        bool     flagSeen = false;                  // 21.11: ten bit zamknal flage (koniec / poczatek ramki)
        bool     lastBad = false;                   // 21.11: ...a ramka przed nia miala zly CRC (miekka naprawa)
        bool     noFix = false;                     // 21.11: bez naprawy syndromem (proby miekkiej naprawy)
        bool     lastFixed = false;                 // 21.11: ostatnia ramka z naprawy syndromem (sprawdzenie tresci)
        int      lastBadN = 0;                      // 21.11: dlugosc (bajty) ostatniej ramki ze zlym CRC
        void     startAfterFlag();                  // 21.11: stan jak tuz po fladze
    private:
        bool fixBits(int len);
        uint8_t  buf[MAX_FRAME + 4];
        int      n = 0, flen = 0, nb = 0, ones = 0;
        uint8_t  acc = 0, sh = 0;
        bool     inFrame = false;
    };

    struct Slide {                                  // 21.11: korelator przesuwny 1200 / 2200 Hz - O(1) na probke zamiast O(okno)
        static const int LMAX = 40;
        float    rc[2][LMAX], rs[2][LMAX];          // iloczyny probek okna (odejmowane dokladnie te same przy wyjsciu)
        float    I[2] = {0, 0}, Q[2] = {0, 0};
        float    pc[2] = {1, 1}, ps[2] = {0, 0};    // wskaz e^(-j w n)
        float    wc[2] = {1, 1}, ws[2] = {0, 0};    // obrot na probke
        int      L = 13, p = 0, cnt = 0;
        void init(float fs, int len);
        void push(float y, float& e1, float& e2);   // energie okna 1200 / 2200 Hz
    };

    class Demod {                                   // AFSK 1200 -> bity (po NRZI)
    public:
        void init(float fs, float spaceGain);
        bool sample(float x, uint8_t& bit);         // true = probka bitu (bit po NRZI w bit) = front + decide
        void front(float x, float& em, float& es);  // 21.11: filtr + korelatory -> energie 1200 / 2200 Hz (wspolne dla
                                                    // wariantow - roznia sie tylko waga 2200 Hz; 5x mniej obliczen)
        bool decide(float em, float es, uint8_t& bit);  // wariant: znak em - g^2 es (bez pierwiastkow), zegar bitow, NRZI
        float level() const { return lvl; }         // sredni poziom wejscia (diagnostyka)
    private:
        Slide    sl;                                // 21.11: korelatory przesuwne
        int      L = 13;
        float    gSpace = 1.0f, g2 = 1.0f;
        // filtr pasmowy: 2 sekcje bikwadratowe (gornoprzepustowa + dolnoprzepustowa)
        float    hb0, hb1, hb2, ha1, ha2, hx1 = 0, hx2 = 0, hy1 = 0, hy2 = 0;
        float    lb0, lb1, lb2, la1, la2, lx1 = 0, lx2 = 0, ly1 = 0, ly2 = 0;
        int32_t  pll = 0;
        int32_t  step = 0;
        float    lastD = 0;
        uint8_t  lastTone = 0;
        bool     locked = false;
        int      goodBits = 0;
        float    lvl = 0;
    };

    class Pll {                                     // 21.11: zegar bitow + NRZI jednego wariantu (maly - bez tablic)
    public:
        void init(float fs);
        bool decide(float d, uint8_t& bit);         // d > 0: 1200 Hz (mark), znormalizowane (ok. -1..1); true = probka bitu
        uint8_t tone() const { return lastTone; }   // 21.11: ton ostatniej probki bitu (miekka naprawa)
        float   conf() const { return lastConf; }   // 21.11: pewnosc decyzji (|srednia d|)
        static float inertLocked, inertSearch, hyst;    // 21.11: strojenie (pomiary)
        static int   avgW;
        static bool  center;                        // 21.11: okno sredniej wysrodkowane (decyzja avgW/2 probek pozniej)
    private:
        int32_t  pll = 0, step = 0;
        float    lastD = 0;
        float    hist[8] = {0};                     // ostatnie d (srednia przy probce)
        int      hp = 0;
        int8_t   st = 0;                            // stan Schmitta: 1 mark, -1 space
        float    lastConf = 0;
        int      pend = -1;                         // 21.11: probki do decyzji (okno wysrodkowane)
        uint8_t  lastTone = 0;
        bool     locked = false;
        int      goodBits = 0;
    };

    class Disc {                                    // 21.11: dyskryminator czestotliwosci (amplituda bez znaczenia)
    public:
        void init(float fs);
        float run(float x);                         // sin(dfi - fi1700): > 0 ton wyzszy (2200), < 0 nizszy (1200)
    private:
        static const int HN = 31;                   // filtr Hilberta (nieparzyste odczepy)
        float    h[HN];
        float    xb[HN];
        int      xp = 0;
        float    b0[4], b1[4], b2[4], a1[4], a2[4], z1[4], z2[4];   // pasmo 900-2600 Hz (2x gornoprz. + 2x dolnoprz.)
        float    pi_ = 0, pq_ = 0;                  // poprzednia probka analityczna
        float    cth = 1, sth = 0;                  // obrot o -faze 1700 Hz na probke
    };

    class AgcFront {                                // 21.11: styl Direwolf - amplitudy tonow, filtr, AGC kazdego tonu osobno
    public:
        void init(float fs);
        void run(float x, float& mNum, float& mRng, float& sNum, float& sRng);  // licznik i zakres AGC tonow (bez dzielenia)
        float level() const { return lvl; }         // sredni poziom po filtrze (diagnostyka)
    private:
        float    lvl = 0;
        Slide    sl;                                // 21.11: korelatory przesuwne
        int      L = 16;
        float    b0[4], b1[4], b2[4], a1[4], a2[4], z1[4], z2[4];   // pasmo 900-2500 Hz
        float    lb0 = 0, lb1 = 0, lb2 = 0, la1 = 0, la2 = 0;         // filtr amplitud 1000 Hz
        float    mz1 = 0, mz2 = 0, sz1 = 0, sz2 = 0;
        float    mPk = 0, mVl = 0, sPk = 0, sVl = 0;
        float    att = 0.70f, dcy = 0.00025f;
    };

    class Decoder {                                 // warianty: pochylenie + dyskryminator + AGC (Direwolf) + HDLC
    public:
        static const int NA = 5;                    // 21.11: tylko tor AGC tonow (Direwolf), progi - mnoznik tonu 2200:
        static const int NT = NA;                   // 1,0 / 1,41 / 0,71 / 2,0 / 0,5 (pomiar: = 12 dawnych wariantow)
        void init(float fs, FrameCb cb, void* user);
        void feed(const int16_t* x, int n);         // probki audio (skala dowolna - filtr i korelatory bez progow)
        void feedf(const float* x, int n);
        uint32_t frames = 0, dupes = 0;
        uint32_t varMask = 0xFFFFFFFFu;             // 21.11: warianty do pomiarow (bit v = wariant v wlaczony)
        int      softK = 12;                        // 21.11: ile najslabszych tonow probowac w miekkiej naprawie
        uint32_t crcBad() const;
        uint32_t fixedN() const;                    // 21.11: ramki z naprawionym bitem (zdekodowane mimo bledu)
        uint32_t softN() const { return softFixed; }    // 21.11: ramki z miekkiej naprawy (1-3 najslabsze tony)
        int  takeBadLen();                          // 21.11: najdluzsza ramka z blednym CRC od ostatniego wywolania
        bool receiving() const;                     // 21.11: ktorys wariant w srodku ramki
        float level() const { return agcf.level(); }
    private:
        void sampleOne(float x);
        Pll      pl[NT];
        Hdlc     hd[NT];
        AgcFront agcf;
        static const int SOFT_MAX = 2400;           // 21.11: tony ramki do miekkiej naprawy (ok. 280 bajtow)
        uint8_t* stone[NT] = {nullptr};             // ton probki kazdego bitu biezacej ramki ([0] = ton flagi)
        uint8_t* sconf[NT] = {nullptr};             // pewnosc decyzji 0..255
        int      sn[NT] = {0};
        uint32_t softFixed = 0;
        Hdlc     tmpH;                              // proby miekkiej naprawy
        bool     softRepair(int v);
        bool     deliver(const uint8_t* fb, int fl, int v, bool repaired = false);
        FrameCb  cb = nullptr;
        void*    user = nullptr;
        uint16_t lastFcs[8] = {0};
        uint32_t lastAt[8] = {0};
        uint32_t nSamp = 0;
        float    fs = 16000;
        Frame    fr;
    };

}

#endif
