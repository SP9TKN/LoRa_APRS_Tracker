// Atrapa RadioLib: SX1262 jako model ukladu pakietowego (FSK, staly pakiet, ciagly RX) do testow na PC.
#pragma once
#include <Arduino.h>
#include <vector>

#define RADIOLIB_ERR_NONE                           (0)
#define RADIOLIB_SHAPING_NONE                       (0x00)
#define RADIOLIB_SX126X_IRQ_RX_DONE                 0b0000000000000010
#define RADIOLIB_SX126X_IRQ_SYNC_WORD_VALID         0b0000000000001000
#define RADIOLIB_SX126X_IRQ_PREAMBLE_DETECTED       0b0000000000000100
#define RADIOLIB_SX126X_IRQ_ALL                     0b0100001111111111
#define RADIOLIB_SX126X_IRQ_NONE                    0x0000
#define RADIOLIB_SX126X_GFSK_PREAMBLE_DETECT_OFF    0x00
#define RADIOLIB_SX126X_GFSK_PREAMBLE_DETECT_16     0x05
#define RADIOLIB_SX126X_GFSK_ADDRESS_FILT_OFF       0x00
#define RADIOLIB_SX126X_GFSK_PACKET_FIXED           0x00
#define RADIOLIB_SX126X_GFSK_CRC_OFF                0x01
#define RADIOLIB_SX126X_GFSK_WHITENING_OFF          0x00
#define RADIOLIB_SX126X_RX_TIMEOUT_INF              0xFFFFFF

class SX1262 {
  public:
    // konfiguracja
    float       freq = 0, br = 0, fdev = 0, rxBw = 0, tcxo = 0;
    int8_t      power = 0;
    uint16_t    preambleBits = 0;
    uint64_t    syncWord = 0;
    uint8_t     syncLen = 0;
    uint8_t     payloadLen = 0;
    uint8_t     preambleDet = 0xFF;
    uint8_t     crcType = 0;
    bool        rxOn = false;
    int         beginCount = 0;
    // odbior
    uint16_t    irq = 0;
    uint8_t     buffer[256] = {0};
    uint64_t    sr = 0;
    bool        capturing = false;
    int         capBits = 0;
    uint8_t     cap[256] = {0};
    int         overwritten = 0;        // paczka nadpisana, zanim program ja odczytal
    int         packets = 0;
    // nadawanie
    std::vector<uint8_t> lastTx;
    uint16_t    lastTxPreamble = 0;
    uint32_t    lastTxSync = 0;         // mlodsze 32 bity slowa (FSC)
    uint64_t    lastTxSync64 = 0;
    uint8_t     lastTxSyncLen = 0;
    int         txCount = 0;

    int16_t beginFSK(float f, float b, float fd, float bw, int8_t p, uint16_t pre, float t, bool = false) {
        freq = f; br = b; fdev = fd; rxBw = bw; power = p; preambleBits = pre; tcxo = t;
        beginCount++;
        rxOn = false;
        irq = 0;
        capturing = false;
        return 0;
    }
    int16_t setDio2AsRfSwitch(bool = true) { return 0; }
    int16_t setRxBoostedGainMode(bool) { return 0; }
    int16_t setCurrentLimit(float) { return 0; }
    int16_t setDataShaping(uint8_t) { return 0; }
    int16_t setCRC(uint8_t) { return 0; }
    int16_t setWhitening(bool) { return 0; }
    int16_t fixedPacketLengthMode(uint8_t len) { payloadLen = len; return 0; }
    int16_t standby() { rxOn = false; capturing = false; return 0; }
    int16_t setBitRate(float b) { br = b; return 0; }
    int16_t setSyncWord(uint8_t* w, size_t len) {
        syncWord = 0;
        for (size_t i = 0; i < len; i++) syncWord = (syncWord << 8) | w[i];
        syncLen = (uint8_t)len;
        return 0;
    }
    int16_t setDioIrqParams(uint16_t, uint16_t) { return 0; }
    int16_t setBufferBaseAddress(uint8_t = 0, uint8_t = 0) { return 0; }
    int16_t setPacketParamsFSK(uint16_t pre, uint8_t det, uint8_t crc, uint8_t syncBits, uint8_t, uint8_t, uint8_t, uint8_t len) {
        preambleBits = pre; preambleDet = det; crcType = crc; syncLen = syncBits / 8; payloadLen = len;
        return 0;
    }
    int16_t clearIrqStatus(uint16_t m = RADIOLIB_SX126X_IRQ_ALL) { irq &= ~m; return 0; }
    int16_t setRx(uint32_t) { rxOn = true; sr = 0; capturing = false; return 0; }
    uint32_t getIrqFlags() { return irq; }
    size_t getPacketLength(bool, uint8_t* offset) { if (offset) *offset = 0; return payloadLen; }
    int16_t readBuffer(uint8_t* d, uint8_t n, uint8_t off = 0) { memcpy(d, buffer + off, n); return 0; }
    float getRSSI(bool) { return -87.5f; }
    int16_t setPreambleLength(size_t p) { preambleBits = (uint16_t)p; return 0; }
    int16_t setOutputPower(int8_t p) { power = p; return 0; }
    int16_t transmit(const uint8_t* d, size_t len) {
        lastTx.assign(d, d + len);
        lastTxPreamble = preambleBits;
        lastTxSync = (uint32_t)syncWord;
        lastTxSync64 = syncWord;
        lastTxSyncLen = syncLen;
        txCount++;
        rxOn = false;
        return 0;
    }

    // jeden bit z eteru (wolane przez symulacje w tempie predkosci transmisji)
    void airBit(int bit) {
        if (!rxOn) return;
        if (capturing) {
            int i = capBits++;
            if (bit) cap[i >> 3] |= 0x80 >> (i & 7);
            if (capBits == payloadLen * 8) {
                if (irq & RADIOLIB_SX126X_IRQ_RX_DONE) overwritten++;
                memcpy(buffer, cap, payloadLen);
                irq |= RADIOLIB_SX126X_IRQ_RX_DONE;
                capturing = false;
                sr = 0;
                packets++;
            }
            return;
        }
        sr = (sr << 1) | (uint64_t)(bit & 1);
        uint64_t mask = syncLen >= 8 ? ~0ULL : ((1ULL << (8 * syncLen)) - 1);
        if (syncLen >= 1 && (sr & mask) == syncWord) {
            irq |= RADIOLIB_SX126X_IRQ_SYNC_WORD_VALID;
            capturing = true;
            capBits = 0;
            memset(cap, 0, sizeof(cap));
        }
    }
};
