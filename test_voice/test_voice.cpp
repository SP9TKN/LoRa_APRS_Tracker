// Test PC: format pakietu glosowego (base91, ciecie na czesci, skladanie) + prawdziwy Codec2 700C/1300.
// Uzycie: test_voice.exe <katalog na WAV>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <string>
#include <vector>
#include <random>
#include <chrono>
#include <algorithm>
#include "../include/voice_proto.h"
#ifdef WITH_CODEC2
extern "C" {
#include "codec2.h"
}
#endif

using namespace VoiceProto;

static int checks = 0, failures = 0;
#define CHECK(c, msg) do { checks++; if (!(c)) { failures++; printf("BLAD: %s  (linia %d)\n", msg, __LINE__); } } while (0)

static std::mt19937 rng(7);

static void writeWav(const std::string& path, const std::vector<short>& s, int rate) {
    FILE* f = fopen(path.c_str(), "wb");
    if (!f) return;
    uint32_t dataLen = (uint32_t)s.size() * 2, riff = 36 + dataLen, fmtLen = 16, byteRate = rate * 2;
    uint16_t fmt = 1, ch = 1, align = 2, bits = 16;
    fwrite("RIFF", 1, 4, f); fwrite(&riff, 4, 1, f); fwrite("WAVEfmt ", 1, 8, f); fwrite(&fmtLen, 4, 1, f);
    fwrite(&fmt, 2, 1, f); fwrite(&ch, 2, 1, f); fwrite(&rate, 4, 1, f); fwrite(&byteRate, 4, 1, f);
    fwrite(&align, 2, 1, f); fwrite(&bits, 2, 1, f); fwrite("data", 1, 4, f); fwrite(&dataLen, 4, 1, f);
    fwrite(s.data(), 2, s.size(), f);
    fclose(f);
}

// sygnal mowopodobny: ton krtaniowy 100-160 Hz przez 3 formanty zmieniajace sie jak samogloski, z przerwami
static std::vector<short> speechLike(int seconds) {
    const int rate = 8000;
    std::vector<short> out(seconds * rate);
    double phase = 0;
    const double vowels[5][3] = {{730, 1090, 2440}, {270, 2290, 3010}, {300, 870, 2240}, {530, 1840, 2480}, {570, 840, 2410}};
    for (int n = 0; n < (int)out.size(); n++) {
        double t = (double)n / rate;
        double f0 = 120 + 30 * sin(2 * M_PI * 0.7 * t);
        phase += 2 * M_PI * f0 / rate;
        int v = ((int)(t * 2.5)) % 5;
        double env = (fmod(t, 1.6) < 1.2) ? 1.0 : 0.0;        // pauzy jak w mowie
        double x = 0;
        for (int h = 1; h * f0 < 3800; h++) {
            double fh = h * f0, a = 0;
            for (int k = 0; k < 3; k++) a += 1.0 / (1.0 + pow((fh - vowels[v][k]) / (80.0 + 40 * k), 2));
            x += a * sin(h * phase) / sqrt((double)h);
        }
        out[n] = (short)std::max(-32000.0, std::min(32000.0, 3500.0 * env * x));
    }
    return out;
}

static void testBase91() {
    printf("== base91 tam i z powrotem (0..200 B, 2000 przypadkow)\n");
    for (int c = 0; c < 2000; c++) {
        size_t n = rng() % 201;
        std::vector<uint8_t> in(n), back(n + 8);
        for (auto& b : in) b = (uint8_t)rng();
        char enc[600];
        size_t e = base91Encode(in.data(), n, enc, sizeof(enc));
        CHECK(e <= base91MaxLen(n), "dlugosc base91 ponad ograniczenie");
        bool clean = true;
        for (size_t i = 0; i < e; i++) if (enc[i] < 33 || enc[i] > 123) clean = false;
        CHECK(clean, "znak spoza 33..123");
        size_t d = base91Decode(enc, e, back.data(), back.size());
        CHECK(d == n && memcmp(in.data(), back.data(), n) == 0, "base91 nie wraca");
    }
}

static std::string aprsHeader(const char* call, bool digi) {
    return std::string(call) + ">APLRT1," + (digi ? "WIDE1-1,RFONLY" : "RFONLY") + ":";
}

// cala wiadomosc: ramki -> czesci -> pakiety -> rozbior -> zlozenie, z gubieniem i duplikatami
static void testMessage(uint8_t mode, int frames, const char* call, const char* target, bool digi, int dropPart) {
    int bpf = bitsPerFrame(mode);
    std::string hdr = aprsHeader(call, digi);
    uint8_t fpp = framesPerPart(mode, hdr.size(), strlen(target));
    CHECK(fpp > 0, "fpp 0");
    int tot = (frames + fpp - 1) / fpp;
    std::vector<uint8_t> all((frames * bpf + 7) / 8 + 1);
    for (auto& b : all) b = (uint8_t)rng();
    std::vector<std::string> packets;
    for (int k = 0; k < tot; k++) {
        int f0 = k * fpp, nf = std::min((int)fpp, frames - f0);
        uint32_t nbits = (uint32_t)nf * bpf;
        std::vector<uint8_t> part((nbits + 7) / 8 + 1);
        getBits(all.data(), (uint32_t)f0 * bpf, part.data(), nbits);
        Header h = {};
        h.mode = mode; h.id = 4321; h.idx = (uint8_t)k; h.tot = (uint8_t)tot; h.fpp = fpp;
        strncpy(h.target, target, TARGET_MAX);
        char info[300];
        size_t il = buildInfo(h, part.data(), (nbits + 7) / 8, info, sizeof(info));
        CHECK(il > 0, "buildInfo 0");
        std::string pkt = hdr + std::string(info, il);
        CHECK(3 + pkt.size() <= LORA_MAX, "pakiet dluzszy niz 255 B");
        packets.push_back(pkt);
    }
    // odbior: kolejnosc pomieszana, duplikat kazdego (digi), jedna czesc zgubiona
    std::vector<std::string> air;
    for (int k = 0; k < tot; k++) {
        if (k == dropPart) continue;
        air.push_back(packets[k]);
        air.push_back(packets[k]);
    }
    std::shuffle(air.begin(), air.end(), rng);
    std::vector<std::vector<uint8_t>> got(tot);
    std::vector<bool> have(tot, false);
    for (auto& p : air) {
        size_t colon = p.find(':');
        Header h = {};
        uint8_t data[256];
        size_t dl = 0;
        bool ok = parseInfo(p.c_str() + colon + 1, p.size() - colon - 1, h, data, sizeof(data), dl);
        CHECK(ok, "parseInfo");
        if (!ok) continue;
        bool hdrOk = h.mode == mode && h.id == 4321 && h.tot == tot && h.fpp == fpp && strcmp(h.target, target) == 0;
        CHECK(hdrOk, "naglowek");
        if (!hdrOk) {
            printf("   tryb %u/%u id %u tot %u/%d fpp %u/%u cel '%s'/'%s'  pakiet: %s\n", h.mode, mode, h.id, h.tot, tot,
                   h.fpp, fpp, h.target, target, p.c_str());
            continue;
        }
        if (!have[h.idx]) {
            have[h.idx] = true;
            got[h.idx].assign(data, data + dl);
        }
    }
    // zlozenie: zgubiona czesc = cisza (pomijamy), reszta bit w bit
    bool same = true;
    for (int k = 0; k < tot; k++) {
        if (k == dropPart) {
            CHECK(!have[k], "zgubiona czesc jest");
            continue;
        }
        int f0 = k * fpp, nf = std::min((int)fpp, frames - f0);
        int nfGot = (int)(got[k].size() * 8 / bpf);
        if (nfGot != nf) {
            same = false;
            continue;
        }
        std::vector<uint8_t> exp((nf * bpf + 7) / 8 + 1), rec((nf * bpf + 7) / 8 + 1);
        getBits(all.data(), (uint32_t)f0 * bpf, exp.data(), (uint32_t)nf * bpf);
        getBits(got[k].data(), 0, rec.data(), (uint32_t)nf * bpf);
        if (memcmp(exp.data(), rec.data(), (nf * bpf + 7) / 8) != 0) same = false;
    }
    CHECK(same, "zlozona wiadomosc rozna od nadanej");
}

static void testParts() {
    printf("== pakiety: miesci sie w 255 B, cala wiadomosc z duplikatami i zgubiona czescia\n");
    const char* calls[] = {"SP9TKN-6", "SP9TKN-15", "N0CALL"};
    const char* targets[] = {"", "SP9TKN-7", "SP9ABC-15"};
    for (uint8_t mode = 0; mode < MODES; mode++) {
        for (int c = 0; c < 3; c++)
            for (int t = 0; t < 3; t++)
                for (int digi = 0; digi < 2; digi++) {
                    std::string hdr = aprsHeader(calls[c], digi);
                    uint8_t fpp = framesPerPart(mode, hdr.size(), strlen(targets[t]));
                    if (c == 0 && digi) printf("   tryb %c, do '%s': %u ramek/czesc = %.2f s glosu na pakiet\n",
                                               modeChar(mode), targets[t], fpp, fpp * frameMs(mode) / 1000.0);
                    for (int frames : {1, 25, 250, 500}) {
                        int maxFrames = fpp * MAX_PARTS;        // firmware nie nagra wiecej niz 20 czesci
                        testMessage(mode, std::min(frames, maxFrames), calls[c], targets[t], digi, frames > 200 ? 2 : -1);
                    }
                }
    }
    // tlumaczenie: 10 s nagrania
    for (uint8_t mode = 0; mode < MODES; mode++) {
        uint8_t fpp = framesPerPart(mode, aprsHeader("SP9TKN-6", true).size(), 0);
        int f10 = 10000 / frameMs(mode);
        printf("   tryb %c: 10 s = %d czesci, najdluzej %.1f s (20 czesci)\n", modeChar(mode), (f10 + fpp - 1) / fpp,
               fpp * MAX_PARTS * frameMs(mode) / 1000.0);
    }
}

#ifdef WITH_CODEC2
static void testCodec2(const std::string& outDir) {
    printf("== Codec2 na PC: koder + dekoder\n");
    std::vector<short> in = speechLike(6);
    writeWav(outDir + "/glos_wejscie.wav", in, 8000);
    const int modes[2] = {CODEC2_MODE_700C, CODEC2_MODE_1300};
    const char* names[2] = {"700C", "1300"};
    for (int m = 0; m < 2; m++) {
        struct CODEC2* c2 = codec2_create(modes[m]);
        CHECK(c2 != nullptr, "codec2_create");
        if (!c2) continue;
        int spf = codec2_samples_per_frame(c2), bitsf = codec2_bits_per_frame(c2), bpf = codec2_bytes_per_frame(c2);
        CHECK(spf == 320, "320 probek na ramke");
        CHECK(bitsf == bitsPerFrame(m), "bity na ramke zgodne z voice_proto");
        std::vector<short> out;
        std::vector<unsigned char> bits(bpf);
        std::vector<short> frame(spf);
        auto t0 = std::chrono::steady_clock::now();
        int nfr = 0;
        double eIn = 0, eOut = 0;
        for (size_t p = 0; p + spf <= in.size(); p += spf, nfr++) {
            codec2_encode(c2, bits.data(), (short*)&in[p]);
            codec2_decode(c2, frame.data(), bits.data());
            out.insert(out.end(), frame.begin(), frame.end());
            for (int i = 0; i < spf; i++) { eIn += (double)in[p + i] * in[p + i]; eOut += (double)frame[i] * frame[i]; }
        }
        double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count() / nfr;
        printf("   %s: %d bitow/ramke (%d B), %d ramek, PC %.0f us/ramke (koder+dekoder), energia wyj/wej %.2f\n",
               names[m], bitsf, bpf, nfr, us, eOut / std::max(1.0, eIn));
        CHECK(eOut > 0.05 * eIn && eOut < 20 * eIn, "dekoder daje sensowny poziom");
        writeWav(outDir + "/glos_" + names[m] + ".wav", out, 8000);
        codec2_destroy(c2);
    }
}
#endif

int main(int argc, char** argv) {
    std::string outDir = argc > 1 ? argv[1] : ".";
    testBase91();
    testParts();
#ifdef WITH_CODEC2
    testCodec2(outDir);
#else
    (void)outDir;
    (void)speechLike;
    (void)writeWav;
#endif
    printf("\nSPRAWDZEN: %d, BLEDOW: %d\n", checks, failures);
    return failures ? 1 : 0;
}
