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

#ifndef MSG_UTILS_H_
#define MSG_UTILS_H_

#include <Arduino.h>
#include "lora_utils.h"


struct Packet15SegBuffer {
    uint32_t    receivedTime;
    String      station;
    String      payload;
};

namespace MSG_Utils {

    bool    ownShown();                 // 14.11: Konfiguracja -> Moje ramki (wlasne ramki z echa przez digi)
    void    setOwnShown(bool on);

    bool    warnNoAPRSMessages();
    bool    warnNoWLNKMails();
    const String getLastHeardTracker();
    int     getNumAPRSMessages();
    int     getUnreadAPRS();                    // 20.11: nieprzeczytane (baner ekranu glownego, "Czytaj (n, nowe k)")
    int     firstUnreadAPRS();                  // 20.11: czytnik zaczyna od pierwszej nieprzeczytanej (0 = wszystkie przeczytane)
    void    markReadAPRS(int count);            // 20.11: pierwsze count wiadomosci przeczytane (czytnik)
    void    markAllReadAPRS();                  // 20.11: Wiadomosci -> Oznacz przeczytane
    void    setReadAPRS(int count);             // 20.11: licznik przeczytanych wprost (#MSGREAD - test i przywrocenie)
    int     getNumWLNKMails();
    void    loadNumMessages();
    void    loadMessagesFromMemory(uint8_t typeOfMessage);
    void    ledNotification();
    void    deleteFile(uint8_t typeOfFile);
    void    saveNewMessage(uint8_t typeMessage, const String& station, const String& newMessage);
    void    sendMessage(const String& station, const String& textMessage);
    void    addToOutputBuffer(uint8_t typeOfMessage, const String& station, const String& textMessage);
    void    processOutputBuffer();
    void    clean15SegBuffer();
    bool    check15SegBuffer(const String& station, const String& textMessage);
    void    checkReceivedMessage(ReceivedLoRaPacket packetReceived);

}

#endif