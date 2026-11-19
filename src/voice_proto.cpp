/* Wiadomosci glosowe Codec2 w pakietach LoRa APRS - format pakietu
 * SP9TKN 2026, This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 */

#include "voice_proto.h"
#include <string.h>

namespace VoiceProto {

    static const int        BITS_TAB[MODES]  = {28, 52, 64, 48, 64};
    static const uint16_t   MS_TAB[MODES]    = {40, 40, 40, 20, 20};
    static const char       CHAR_TAB[MODES]  = {'7', '3', '6', '2', '4'};

    int bitsPerFrame(uint8_t mode) {
        return mode < MODES ? BITS_TAB[mode] : BITS_TAB[0];
    }

    uint16_t frameMs(uint8_t mode) {
        return mode < MODES ? MS_TAB[mode] : MS_TAB[0];
    }

    char modeChar(uint8_t mode) {
        return mode < MODES ? CHAR_TAB[mode] : CHAR_TAB[0];
    }

    bool modeFromChar(char c, uint8_t& mode) {
        for (uint8_t m = 0; m < MODES; m++) {
            if (CHAR_TAB[m] == c) {
                mode = m;
                return true;
            }
        }
        return false;
    }

    static inline char b91c(unsigned v) {       // 0..90 -> '!'..'{'
        return (char)(33 + v);
    }

    static inline int b91v(char c) {
        int v = (int)(unsigned char)c - 33;
        return (v >= 0 && v < 91) ? v : -1;
    }

    // basE91 (J. Henke), alfabet APRS 33..123
    size_t base91Encode(const uint8_t* in, size_t n, char* out, size_t outMax) {
        uint32_t b = 0;
        unsigned nb = 0;
        size_t o = 0;
        for (size_t i = 0; i < n; i++) {
            b |= (uint32_t)in[i] << nb;
            nb += 8;
            if (nb > 13) {
                unsigned v = b & 8191;
                if (v > 88) {
                    b >>= 13;
                    nb -= 13;
                } else {
                    v = b & 16383;
                    b >>= 14;
                    nb -= 14;
                }
                if (o + 2 > outMax) return 0;
                out[o++] = b91c(v % 91);
                out[o++] = b91c(v / 91);
            }
        }
        if (nb) {
            if (o + 1 > outMax) return 0;
            out[o++] = b91c(b % 91);
            if (nb > 7 || b > 90) {
                if (o + 1 > outMax) return 0;
                out[o++] = b91c(b / 91);
            }
        }
        return o;
    }

    size_t base91Decode(const char* in, size_t n, uint8_t* out, size_t outMax) {
        int v = -1;
        uint32_t b = 0;
        unsigned nb = 0;
        size_t o = 0;
        for (size_t i = 0; i < n; i++) {
            int d = b91v(in[i]);
            if (d < 0) continue;
            if (v < 0) {
                v = d;
            } else {
                v += d * 91;
                b |= (uint32_t)v << nb;
                nb += (v & 8191) > 88 ? 13 : 14;
                do {
                    if (o >= outMax) return o;
                    out[o++] = (uint8_t)(b & 255);
                    b >>= 8;
                    nb -= 8;
                } while (nb > 7);
                v = -1;
            }
        }
        if (v != -1 && o < outMax) out[o++] = (uint8_t)((b | (uint32_t)v << nb) & 255);
        return o;
    }

    size_t base91MaxLen(size_t nBytes) {        // kazda para znakow niesie >= 13 bitow
        size_t bits = nBytes * 8;
        return 2 * ((bits + 12) / 13) + 1;
    }

    void putBits(uint8_t* dst, uint32_t dstBit, const uint8_t* src, uint32_t nbits) {
        for (uint32_t i = 0; i < nbits; i++, dstBit++) {
            uint8_t bit = (src[i >> 3] >> (7 - (i & 7))) & 1;
            uint8_t mask = (uint8_t)(0x80 >> (dstBit & 7));
            if (bit) dst[dstBit >> 3] |= mask; else dst[dstBit >> 3] &= (uint8_t)~mask;
        }
    }

    void getBits(const uint8_t* src, uint32_t srcBit, uint8_t* dst, uint32_t nbits) {
        memset(dst, 0, (nbits + 7) / 8);
        for (uint32_t i = 0; i < nbits; i++, srcBit++) {
            if ((src[srcBit >> 3] >> (7 - (srcBit & 7))) & 1) dst[i >> 3] |= (uint8_t)(0x80 >> (i & 7));
        }
    }

    size_t infoHeaderLen(size_t targetLen) {
        return 3 + 6 + targetLen + 1;
    }

    size_t buildInfo(const Header& h, const uint8_t* data, size_t dataLen, char* out, size_t outMax) {
        size_t tl = strlen(h.target);
        size_t hl = infoHeaderLen(tl);
        if (hl >= outMax || h.id > 8280 || h.idx > 90 || h.tot > 90 || h.fpp > 90 || tl > TARGET_MAX) return 0;
        size_t o = 0;
        out[o++] = '{';
        out[o++] = 'V';
        out[o++] = 'C';
        out[o++] = modeChar(h.mode);
        out[o++] = b91c(h.id % 91);
        out[o++] = b91c(h.id / 91);
        out[o++] = b91c(h.idx);
        out[o++] = b91c(h.tot);
        out[o++] = b91c(h.fpp);
        memcpy(out + o, h.target, tl);
        o += tl;
        out[o++] = '|';
        size_t e = base91Encode(data, dataLen, out + o, outMax - o - 1);
        if (dataLen && !e) return 0;
        o += e;
        out[o] = 0;
        return o;
    }

    bool parseInfo(const char* info, size_t len, Header& h, uint8_t* data, size_t dataMax, size_t& dataLen) {
        if (len < 10 || info[0] != '{' || info[1] != 'V' || info[2] != 'C') return false;
        if (!modeFromChar(info[3], h.mode)) return false;
        int a = b91v(info[4]), b = b91v(info[5]), c = b91v(info[6]), d = b91v(info[7]), e = b91v(info[8]);
        if (a < 0 || b < 0 || c < 0 || d < 0 || e < 0) return false;
        h.id  = (uint16_t)(a + 91 * b);
        h.idx = (uint8_t)c;
        h.tot = (uint8_t)d;
        h.fpp = (uint8_t)e;
        if (h.tot == 0 || h.tot > MAX_PARTS || h.idx >= h.tot || h.fpp == 0) return false;
        size_t p = 9;
        size_t t = 0;
        while (p < len && info[p] != '|') {
            if (t >= TARGET_MAX) return false;
            h.target[t++] = info[p++];
        }
        if (p >= len) return false;
        h.target[t] = 0;
        p++;
        dataLen = base91Decode(info + p, len - p, data, dataMax);
        return true;
    }

    uint8_t framesPerPart(uint8_t mode, size_t aprsHeaderLen, size_t targetLen) {
        size_t used = 3 + aprsHeaderLen + infoHeaderLen(targetLen);
        if (used + 4 >= LORA_MAX) return 0;
        size_t room = LORA_MAX - used;
        int bpf = bitsPerFrame(mode);
        uint8_t best = 0;
        for (unsigned f = 1; f <= 90; f++) {
            size_t bytes = (f * (unsigned)bpf + 7) / 8;
            if (base91MaxLen(bytes) <= room) best = (uint8_t)f; else break;
        }
        return best;
    }

}
