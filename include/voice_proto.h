/* Wiadomosci glosowe Codec2 w pakietach LoRa APRS - format pakietu (bez sprzetu, testowalne na PC)
 * SP9TKN 2026, This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 *
 * Pakiet to zwykly tekst APRS (digi LoRa APRS przekazuja go po sciezce, bez zagladania w tresc):
 *   SP9TKN-6>APZTKN,WIDE1-1,RFONLY:{VC<tryb><id:2><czesc><z ilu><ramek/czesc><adresat>|<dane base91>
 *   {VC        - APRS "user-defined": V = wiadomosc glosowa, C = Codec2
 *   tryb       - '7' = Codec2 700C, '3' = 1300, '6' = 1600, '2' = 2400, '4' = 3200
 *   id         - numer wiadomosci, 2 znaki base91 (0..8280)
 *   czesc/z ilu/ramek na czesc - po 1 znaku base91 (0..90)
 *   adresat    - znak odbiorcy albo nic (= do wszystkich), konczy go '|'
 *   dane       - ramki Codec2 jedna za druga (bity, bez wyrownania), zakodowane base91
 * Base91: znaki 33..123 (jak w APRS), '|' (124) nie wystepuje, wiec jest bezpiecznym separatorem.
 */

#ifndef VOICE_PROTO_H_
#define VOICE_PROTO_H_

#include <stdint.h>
#include <stddef.h>

namespace VoiceProto {

    const uint8_t   MODE_700C       = 0;
    const uint8_t   MODE_1300       = 1;
    const uint8_t   MODE_1600       = 2;
    const uint8_t   MODE_2400       = 3;
    const uint8_t   MODE_3200       = 4;
    const uint8_t   MODES           = 5;
    const uint8_t   MAX_PARTS       = 20;
    const uint8_t   TARGET_MAX      = 9;
    const size_t    LORA_MAX        = 255;      // pakiet LoRa razem z 3 bajtami "<\xff\x01"

    struct Header {
        uint8_t     mode;
        uint16_t    id;
        uint8_t     idx;
        uint8_t     tot;
        uint8_t     fpp;                        // ramek w pelnej czesci
        char        target[TARGET_MAX + 1];     // "" = do wszystkich
    };

    int     bitsPerFrame(uint8_t mode);         // 700C: 28, 1300: 52, 1600: 64, 2400: 48, 3200: 64
    uint16_t frameMs(uint8_t mode);             // 700C/1300/1600: 40 ms, 2400/3200: 20 ms
    char    modeChar(uint8_t mode);
    bool    modeFromChar(char c, uint8_t& mode);

    size_t  base91Encode(const uint8_t* in, size_t n, char* out, size_t outMax);
    size_t  base91Decode(const char* in, size_t n, uint8_t* out, size_t outMax);
    size_t  base91MaxLen(size_t nBytes);        // gorne ograniczenie dlugosci po zakodowaniu

    // bity (MSB pierwszy): skopiuj nbits z src od bitu 0 do dst od bitu dstBit / odwrotnie
    void    putBits(uint8_t* dst, uint32_t dstBit, const uint8_t* src, uint32_t nbits);
    void    getBits(const uint8_t* src, uint32_t srcBit, uint8_t* dst, uint32_t nbits);

    // czesc informacyjna pakietu (po "ZNAK>CEL,SCIEZKA:"), zwraca dlugosc albo 0
    size_t  buildInfo(const Header& h, const uint8_t* data, size_t dataLen, char* out, size_t outMax);
    bool    parseInfo(const char* info, size_t len, Header& h, uint8_t* data, size_t dataMax, size_t& dataLen);

    // ile ramek zmiesci sie w jednej czesci przy danej dlugosci naglowka APRS ("ZNAK>CEL,SCIEZKA:")
    uint8_t framesPerPart(uint8_t mode, size_t aprsHeaderLen, size_t targetLen);
    size_t  infoHeaderLen(size_t targetLen);    // "{VC" + 6 znakow + adresat + '|'

}

#endif
