/* Copyright (C) 2026 Ricardo Guzman - CA2RXU
 *
 * This file is part of LoRa APRS Tracker.
 *
 * LoRa APRS Tracker is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * LoRa APRS Tracker is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with LoRa APRS Tracker. If not, see <https://www.gnu.org/licenses/>.
 */

#ifndef LORA_UTILS_H_
#define LORA_UTILS_H_

#include <Arduino.h>


struct ReceivedLoRaPacket {
    String  text;
    int     rssi;
    float   snr;
    int     freqError;
};

namespace LoRa_Utils {

    void setFlag();
    int  validPower(int requested);
    void setPower(int requested);
    void applyPower(int requested);     // 29.11: moc z menu Konfiguracja - od razu, radio wraca do odbioru

    // 29.11 (uzytkownik): poziomy w menu Konfiguracja -> Moc LoRa
    constexpr int MOC_POZIOMOW = 5;
    constexpr int MOC_POZIOMY[MOC_POZIOMOW] = {10, 14, 17, 20, 22};
    inline int mocIndeks(int dBm) {     // najblizszy poziom (moc z konfiguracji moze byc dowolna)
        int best = 0;
        for (int i = 1; i < MOC_POZIOMOW; i++) {
            const int a = MOC_POZIOMY[i] - dBm, b = MOC_POZIOMY[best] - dBm;
            if ((a < 0 ? -a : a) < (b < 0 ? -b : b)) best = i;
        }
        return best;
    }
    void changeFreq();
    void setup();
    void sendNewPacket(const String& newPacket);
    void wakeRadio();
    ReceivedLoRaPacket receiveFromSleep();
    ReceivedLoRaPacket receivePacket();
    void sleepRadio();
    void diagStats();                   // 20.11 DEV_DIAG #LORAST: ramki dobre / z bledem CRC / inne, RSSI i SNR
    void diagNoise(uint32_t ms);        // 20.11 DEV_DIAG #LORANF ms: szum na kanale (GetRssiInst w odbiorze LoRa)

}

#endif