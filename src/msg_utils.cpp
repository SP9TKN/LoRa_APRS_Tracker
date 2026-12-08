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

#include "fs_check.h"                     // 23.11: zapis pliku z kontrola rozmiaru (SPIFFS ucina koncowke)
#include "tocall.h"                 // 08.12: TOCALL APZTKN (T-Deck)
#include <Preferences.h>
#include "aprs_comment.h"
#include <APRSPacketLib.h>
#include <TinyGPS++.h>
#include <SPIFFS.h>
#include "notification_utils.h"
#include "bluetooth_utils.h"
#include "winlink_utils.h"
#include "configuration.h"
#include "board_pinout.h"
#include "lora_utils.h"
#include "ble_utils.h"
#include "msg_utils.h"
#include "gps_utils.h"
#include "display.h"
#ifdef HAS_VOICE
    #include "voice_utils.h"
#endif
#ifdef HAS_MAP
    #include "map_utils.h"
#endif
#include "logger.h"

extern uint32_t popupUntilMs;


extern Beacon               *currentBeacon;
extern logging::Logger      logger;
extern Configuration        Config;

extern int                  menuDisplay;
extern uint32_t             menuTime;

extern bool                 messageLed;
extern uint32_t             messageLedTime;

extern bool                 digipeaterActive;

extern int                  ackRequestNumber;

extern uint32_t             lastTxTime;

extern uint8_t              winlinkStatus;
extern uint32_t             lastChallengeTime;

extern bool                 wxRequestStatus;
extern uint32_t             wxRequestTime;

extern APRSPacket           lastReceivedPacket;

extern bool                 SleepModeActive;

String  lastMessageSaved        = "";
int     numAPRSMessages         = 0;
int     numAPRSRead             = 0;            // 20.11: ile pierwszych wiadomosci z pliku przeczytanych (NVS "wiad"/"czyt")
int     numWLNKMessages         = 0;
bool    noAPRSMsgWarning        = false;
bool    noWLNKMsgWarning        = false;
String  lastHeardTracker        = "BRAK";

std::vector<String>             loadedAPRSMessages;
std::vector<String>             loadedWLNKMails;
std::vector<String>             outputMessagesBuffer;
std::vector<String>             outputAckRequestBuffer;
std::vector<Packet15SegBuffer>  packet15SegBuffer;

int         ackRequestNumber    = random(1,999);
bool        ackRequestState     = false;
String      ackCallsignRequest  = "";
String      ackNumberRequest    = "";
uint32_t    lastMsgRxTime       = millis();
uint32_t    lastRetryTime       = millis();

bool        messageLed          = false;
uint32_t    messageLedTime      = millis();


namespace MSG_Utils {

    // 14.11 (uzytkownik): Konfiguracja -> Moje ramki. WL: wlasna ramka uslyszana z powrotem (echo przez digi) jak odebrany
    // pakiet - dekoder pakietow (sciezka z digi) i OSTATNI Rx. WYL = pomijana jak w CA2RXU. NVS "ramki"/"pokaz".
    bool ownLoaded = false, ownOn = false;

    bool ownShown() {
        if (!ownLoaded) {
            Preferences p;
            p.begin("ramki", true);
            ownOn = p.getBool("pokaz", false);
            p.end();
            ownLoaded = true;
        }
        return ownOn;
    }

    void setOwnShown(bool on) {
        ownOn     = on;
        ownLoaded = true;
        Preferences p;
        p.begin("ramki", false);
        p.putBool("pokaz", on);
        p.end();
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "Main", "moje ramki %s", on ? "pokazywane" : "pomijane");
    }

    bool warnNoAPRSMessages() {
        return noAPRSMsgWarning;
    }

    bool warnNoWLNKMails() {
        return noWLNKMsgWarning;
    }

    const String getLastHeardTracker() {
        return lastHeardTracker;
    }

    int getNumAPRSMessages() {
        return numAPRSMessages;
    }

    // 20.11 (uzytkownik: "wiadomosci lora - brakuje mi oznacz jako przeczytane"): plik wiadomosci tylko sie dopisuje,
    // wiec wystarczy licznik przeczytanych od poczatku pliku. Baner "NOWE WIAD." na ekranie glownym tylko dla
    // nieprzeczytanych; czytnik zaczyna od pierwszej nieprzeczytanej, wyswietlona = przeczytana.
    void saveReadAPRS() {
        Preferences p;
        p.begin("wiad", false);
        p.putInt("czyt", numAPRSRead);
        p.end();
    }

    int getUnreadAPRS() {
        const int u = numAPRSMessages - numAPRSRead;
        return u > 0 ? u : 0;
    }

    int firstUnreadAPRS() {
        return getUnreadAPRS() > 0 ? numAPRSRead : 0;
    }

    void markReadAPRS(int count) {
        if (count > numAPRSMessages) count = numAPRSMessages;
        if (count <= numAPRSRead) return;
        numAPRSRead = count;
        saveReadAPRS();
    }

    void markAllReadAPRS() {
        markReadAPRS(numAPRSMessages);
    }

    void setReadAPRS(int count) {
        numAPRSRead = count < 0 ? 0 : (count > numAPRSMessages ? numAPRSMessages : count);
        saveReadAPRS();
    }

    int getNumWLNKMails() {
        return numWLNKMessages;
    }

    void loadNumMessages() {
        if(!SPIFFS.begin(true)) {
            Serial.println("An Error has occurred while mounting SPIFFS");
            return;
        }

        // 20.11: brak pliku = 0 wiadomosci (wczesniej zostawala stara liczba - np. baner po "Usun" do restartu -
        // a bez pliku APRS nie byly liczone maile Winlink)
        numAPRSMessages = 0;
        if (SPIFFS.exists("/aprsMessages.txt")) {
            File fileToReadAPRS = SPIFFS.open("/aprsMessages.txt");
            if (fileToReadAPRS) {
                while (fileToReadAPRS.available()) {
                    fileToReadAPRS.readStringUntil('\n');
                    numAPRSMessages++;
                }
                fileToReadAPRS.close();
            }
        }
        {
            Preferences p;
            p.begin("wiad", false);
            numAPRSRead = p.getInt("czyt", 0);
            p.end();
            if (numAPRSRead > numAPRSMessages) numAPRSRead = numAPRSMessages;
            if (numAPRSRead < 0) numAPRSRead = 0;
        }
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_DEBUG, "Main", "Number of APRS Messages : %d (nieprzeczytanych %d)",
                   numAPRSMessages, numAPRSMessages - numAPRSRead);

        numWLNKMessages = 0;
        if (SPIFFS.exists("/winlinkMails.txt")) {
            File fileToReadWLNK = SPIFFS.open("/winlinkMails.txt");
            if (fileToReadWLNK) {
                while (fileToReadWLNK.available()) {
                    fileToReadWLNK.readStringUntil('\n');
                    numWLNKMessages++;
                }
                fileToReadWLNK.close();
            }
        }
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_DEBUG, "Main", "Number of Winlink Mails : %d", numWLNKMessages);
    }

    void loadMessagesFromMemory(uint8_t typeOfMessage) {
        File fileToRead;
        if (typeOfMessage == 0) {  // APRS
            noAPRSMsgWarning = false;
            if (numAPRSMessages == 0) {
                noAPRSMsgWarning = true;
            } else {
                loadedAPRSMessages.clear();
                fileToRead = SPIFFS.open("/aprsMessages.txt");
            }
            if (noAPRSMsgWarning) {
                displayShow("   INFO", "", " BRAK WIAD. APRS", 1500);
            } else {
                if(!fileToRead) {
                    Serial.println("Failed to open file for reading");
                    return;
                }
                while (fileToRead.available()) {
                    loadedAPRSMessages.push_back(fileToRead.readStringUntil('\n'));
                }
                fileToRead.close();
            }
        } else if (typeOfMessage == 1) { // WLNK
            noWLNKMsgWarning = false;
            if (numWLNKMessages == 0) {
                noWLNKMsgWarning = true;
            } else {
                loadedWLNKMails.clear();
                fileToRead = SPIFFS.open("/winlinkMails.txt");
            }
            if (noWLNKMsgWarning) {
                displayShow("   INFO", "", " BRAK MAILI WLNK", 1500);
            } else {
                if(!fileToRead) {
                    Serial.println("Failed to open file for reading");
                    return;
                }
                while (fileToRead.available()) {
                    loadedWLNKMails.push_back(fileToRead.readStringUntil('\n'));
                }
                fileToRead.close();
            }
        }
    }

    void ledNotification() {
        #ifdef NO_GPIO_LEDS
            return;                             // 14.11: pin 2 = kulka w prawo na T-Decku Plus
        #endif
        uint32_t currentTime = millis();
        uint32_t ledTimeDelta = currentTime - messageLedTime;
        if (messageLed) {
            if (ledTimeDelta > 5 * 1000) {
                digitalWrite(Config.notification.ledMessagePin, HIGH);
                messageLedTime = currentTime;
            } else if (ledTimeDelta > 1 * 1000) {
                digitalWrite(Config.notification.ledMessagePin, LOW);
            }
        } else if (!messageLed && digitalRead(Config.notification.ledMessagePin) == HIGH) {
            digitalWrite(Config.notification.ledMessagePin, LOW);
        }
    }

    void deleteFile(uint8_t typeOfFile) {
        if(!SPIFFS.begin(true)) {
            Serial.println("An Error has occurred while mounting SPIFFS");
            return;
        }
        if (typeOfFile == 0) {  //APRS
            SPIFFS.remove("/aprsMessages.txt");
            numAPRSRead = 0;                            // 20.11: licznik przeczytanych od nowa
            saveReadAPRS();
        } else if (typeOfFile == 1) {   //WLNK
            SPIFFS.remove("/winlinkMails.txt");
        }
        if (Config.notification.ledMessage) messageLed = false;
    }

    void saveNewMessage(uint8_t typeMessage, const String& station, const String& newMessage) {
        String message = newMessage;
        if (typeMessage == 0 && lastMessageSaved != message) {   //APRS
            MemOut fileToAppendAPRS;                // 23.11: dopisanie z kontrola rozmiaru
            message.trim();
            fileToAppendAPRS.println(station + "," + message);
            if (!fileToAppendAPRS.append(SPIFFS, "/aprsMessages.txt")) {
                Serial.println("File append failed");
                return;
            }
            lastMessageSaved = message;
            numAPRSMessages++;
            if (Config.notification.ledMessage) {
                messageLed = true;
            }
        } else if (typeMessage == 1 && lastMessageSaved != message) {    //WLNK
            MemOut fileToAppendWLNK;                // 23.11: dopisanie z kontrola rozmiaru
            message.trim();
            fileToAppendWLNK.println(message);
            if (!fileToAppendWLNK.append(SPIFFS, "/winlinkMails.txt")) {
                Serial.println("File append failed");
                return;
            }
            lastMessageSaved = message;
            numWLNKMessages++;
            if (Config.notification.ledMessage) {
                messageLed = true;
            }
        }
    }

    void sendMessage(const String& station, const String& textMessage) {
        String newPacket = APRSPacketLib::generateMessagePacket(currentBeacon->callsign, APRS_TOCALL, Config.path, station, textMessage);
        if (textMessage.indexOf("ack") == 0 && station != "WLNK-1") {  // don't show Winlink ACK
            displayShow("<<ACK Tx>>", "", "", 500);
        } else if (station.indexOf("CA2RXU-15") == 0 && textMessage.indexOf("wrl") == 0) {
            displayShow("<POGODA>","", "--- Wysylam zapytanie",  1000);
            wxRequestTime = millis();
            wxRequestStatus = true;
        } else {
            displayShow((station == "WLNK-1") ? "WINLINK Tx" : " WIAD Tx >", "", newPacket, 100);
        }
        LoRa_Utils::sendNewPacket(newPacket);
    }

    String getAckRequestNumber() {
        ackRequestNumber++;
        if (ackRequestNumber > 999) {
            ackRequestNumber = 1;
        }
        return String(ackRequestNumber);
    }

    void addToOutputBuffer(uint8_t typeOfMessage, const String& station, const String& textMessage) {
        bool alreadyInBuffer;
        if (typeOfMessage == 1) {
            alreadyInBuffer = false;
            if (!outputMessagesBuffer.empty()) {
                for (int i = 0; i < outputMessagesBuffer.size(); i++) {
                    if (outputMessagesBuffer[i].indexOf(station + "," + textMessage) == 0) {
                        alreadyInBuffer = true;
                        break;
                    }
                }
            }
            if (!outputAckRequestBuffer.empty()) {
                for (int j = 0; j < outputAckRequestBuffer.size(); j++) {
                    if (outputAckRequestBuffer[j].indexOf(station + "," + textMessage) > 1) {
                        alreadyInBuffer = true;
                        break;
                    }
                }
            }
            if (!alreadyInBuffer) {
                outputMessagesBuffer.push_back(station + "," + textMessage + "{" + getAckRequestNumber());
            }
        } else if (typeOfMessage == 0) {
            alreadyInBuffer = false;
            if (!outputMessagesBuffer.empty()) {
                for (int k = 0; k < outputMessagesBuffer.size(); k++) {
                    if (outputMessagesBuffer[k].indexOf(station + "," + textMessage) == 0) {
                        alreadyInBuffer = true;
                        break;
                    }
                }
            }
            if (!alreadyInBuffer) {
                outputMessagesBuffer.push_back(station + "," + textMessage);
            }
        }
    }

    // digi (14.11): powtorzenie po 0,5 s z kolejki zamiast delay(500) w odbiorze
    std::vector<String> digiQueue;
    uint32_t            digiDueMs = 0;

    void queueDigi(const String& packet) {
        if (digiQueue.size() >= 4) return;
        digiQueue.push_back(packet);
        if (digiQueue.size() == 1) digiDueMs = millis() + 500;
    }

    void processDigiQueue() {
        if (digiQueue.empty() || (int32_t)(millis() - digiDueMs) < 0) return;
        LoRa_Utils::sendNewPacket(digiQueue[0]);
        digiQueue.erase(digiQueue.begin());
        digiDueMs = millis() + 500;
    }

    void processOutputBuffer() {
        processDigiQueue();
        if (!outputMessagesBuffer.empty() && (millis() - lastMsgRxTime) >= 6000 && (millis() - lastTxTime) > 3000) {
            String addressee = outputMessagesBuffer[0].substring(0, outputMessagesBuffer[0].indexOf(","));
            String message = outputMessagesBuffer[0].substring(outputMessagesBuffer[0].indexOf(",") + 1);
            if (message.indexOf("{") > 0) {     // message with ack Request
                outputAckRequestBuffer.push_back("6," + addressee + "," + message);  // 6 is for ack packets retries
                outputMessagesBuffer.erase(outputMessagesBuffer.begin());
            } else {                            // message without ack Request
                sendMessage(addressee, message);
                outputMessagesBuffer.erase(outputMessagesBuffer.begin());
                lastTxTime = millis();
            }
        }
        if (outputAckRequestBuffer.empty()) {
            ackRequestState = false;
        } else if (!outputAckRequestBuffer.empty() && (millis() - lastMsgRxTime) >= 4500 && (millis() - lastTxTime) > 3000) {
            bool sendRetry = false;
            String triesLeft = outputAckRequestBuffer[0].substring(0 , outputAckRequestBuffer[0].indexOf(","));
            switch (triesLeft.toInt()) {
                case 6:
                    sendRetry = true;
                    ackRequestState = true;
                    break;
                case 5:
                    if (millis() - lastRetryTime > 30 * 1000) sendRetry = true;
                    break;
                case 4:
                    if (millis() - lastRetryTime > 60 * 1000) sendRetry = true;
                    break;
                case 3:
                    if (millis() - lastRetryTime > 120 * 1000) sendRetry = true;
                    break;
                case 2:
                    if (millis() - lastRetryTime > 120 * 1000) sendRetry = true;
                    break;
                case 1:
                    if (millis() - lastRetryTime > 120 * 1000) sendRetry = true;
                    break;
                case 0:
                    if (millis() - lastRetryTime > 30 * 1000) {
                        ackRequestState = false;
                        outputAckRequestBuffer.erase(outputAckRequestBuffer.begin());
                        if (winlinkStatus > 0 && winlinkStatus < 5) {   // if not complete Winlink Challenge Process it will reset Login process
                            winlinkStatus = 0;
                        }
                    }
                    break;
            }
            if (sendRetry) {
                String rest = outputAckRequestBuffer[0].substring(outputAckRequestBuffer[0].indexOf(",") + 1);
                ackCallsignRequest = rest.substring(0, rest.indexOf(","));
                String payload = rest.substring(rest.indexOf(",") + 1);
                ackNumberRequest = payload.substring(payload.indexOf("{") + 1);
                sendMessage(ackCallsignRequest, payload);
                lastTxTime = millis();
                lastRetryTime = millis();
                outputAckRequestBuffer[0] = String(triesLeft.toInt() - 1) + "," + ackCallsignRequest + "," + payload;
            }
        }
    }

    void cleanOutputAckRequestBuffer(const String& station) {
        if (!outputAckRequestBuffer.empty()) {
            for (int i = outputAckRequestBuffer.size() - 1; i >= 0; i--) {
                if (outputAckRequestBuffer[i].indexOf(station) == 0) outputAckRequestBuffer.erase(outputAckRequestBuffer.begin() + i);
            }
        }
    }

    void clean15SegBuffer() {
        if (!packet15SegBuffer.empty() && (millis() - packet15SegBuffer[0].receivedTime) >  15 * 1000) packet15SegBuffer.erase(packet15SegBuffer.begin());
    }

    bool check15SegBuffer(const String& station, const String& textMessage) {
        if (!packet15SegBuffer.empty()) {
            for (int i = 0; i < packet15SegBuffer.size(); i++) {
                if (packet15SegBuffer[i].station == station && packet15SegBuffer[i].payload == textMessage) return false;
            }
        }
        Packet15SegBuffer   packet;
        packet.receivedTime = millis();
        packet.station      = station;
        packet.payload      = textMessage;
        packet15SegBuffer.push_back(packet);
        return true;
    }

    void checkReceivedMessage(ReceivedLoRaPacket packet) {
        if(packet.text.isEmpty()) {
            return;
        }
        if (packet.text.substring(0,3) == "\x3c\xff\x01") {              // its an APRS packet
            //Serial.println(packet.text); // only for debug
            #ifdef HAS_VOICE
                if (packet.text.indexOf(":{VC") > 0) VOICE_Utils::onPacket(packet.text.substring(3), packet.rssi);
            #endif
            APRSPacket prevPacket = lastReceivedPacket;     // 14.11: wlasna ramka przy "Moje ramki WYL" nie zamazuje dekodera
            lastReceivedPacket = APRSPacketLib::processReceivedPacket(packet.text.substring(3),packet.rssi, packet.snr, packet.freqError);
            // 14.11: uszkodzona ramka - pozycja spoza swiata (albo NaN) nie trafia do stacji/mapy, nadawca ze smieciami pominiety
            if ((lastReceivedPacket.type == 0 || lastReceivedPacket.type == 4) &&
                !(fabsf(lastReceivedPacket.latitude) <= 90.0f && fabsf(lastReceivedPacket.longitude) <= 180.0f)) {
                lastReceivedPacket.type = 6;
            }
            if (lastReceivedPacket.sender.length() == 0 || lastReceivedPacket.sender.length() > 9) return;
            for (unsigned int i = 0; i < lastReceivedPacket.sender.length(); i++) {
                char c = lastReceivedPacket.sender[i];
                if (c <= 0x20 || c > 0x7E) return;
            }
            if (lastReceivedPacket.sender != currentBeacon->callsign) {

                lastReceivedPacket.payload = APRSPacketLib::checkForStartingBytes(lastReceivedPacket.payload);

                const String& infoField = APRSPacketLib::checkForStartingBytes(packet.text.substring(packet.text.indexOf(":") + 1));   // full info field (after path): payload is only the comment on gps/Mic-E since APRSPacketLib 1.0.7
                if (check15SegBuffer(lastReceivedPacket.sender, infoField)) {

                    if (digipeaterActive && lastReceivedPacket.addressee != currentBeacon->callsign) {
                        String digipeatedPacket = APRSPacketLib::checkForStartingBytes(APRSPacketLib::generateDigipeatedPacket(packet.text, currentBeacon->callsign, "WIDE1-1"));    // tracker digi = WIDE1-1 fill-in only (not the beacon path)
                        if (digipeatedPacket == "X") {
                            logger.log(logging::LoggerLevel::LOGGER_LEVEL_WARN, "Main", "%s", "Packet won't be Repeated (Missing WIDEn-N)");
                        } else {
                            queueDigi(digipeatedPacket);
                        }
                    }
                    lastHeardTracker = lastReceivedPacket.sender;

                    if (lastReceivedPacket.type == 1 && lastReceivedPacket.addressee == currentBeacon->callsign) {

                        if (ackRequestState && lastReceivedPacket.payload.indexOf("ack") == 0) {
                            if (ackCallsignRequest == lastReceivedPacket.sender && ackNumberRequest == lastReceivedPacket.payload.substring(lastReceivedPacket.payload.indexOf("ack") + 3)) {
                                outputAckRequestBuffer.erase(outputAckRequestBuffer.begin());
                                ackRequestState = false;
                            }
                        }
                        if (lastReceivedPacket.payload.indexOf("{") >= 0) {
                            String ackMessage = APRSPacketLib::generateAckMessage(lastReceivedPacket.payload);
                            if (ackMessage != "") MSG_Utils::addToOutputBuffer(0, lastReceivedPacket.sender, ackMessage);     // "" if '{' carries no ID
                            lastMsgRxTime = millis();
                            lastReceivedPacket.payload = lastReceivedPacket.payload.substring(0, lastReceivedPacket.payload.indexOf("{"));
                        }

                        if (Config.notification.buzzerActive && Config.notification.messageRxBeep) NOTIFICATION_Utils::messageBeep();

                        if (lastReceivedPacket.payload.indexOf("ping") == 0 || lastReceivedPacket.payload.indexOf("Ping") == 0 || lastReceivedPacket.payload.indexOf("PING") == 0) {
                            lastMsgRxTime = millis();
                            MSG_Utils::addToOutputBuffer(0, lastReceivedPacket.sender, "pong, 73!");
                        }

                        if (lastReceivedPacket.sender == "CA2RXU-15" && lastReceivedPacket.payload.indexOf("WX") == 0) {    // WX = WeatherReport
                            Serial.println("Weather Report Received");
                            const String& wxCleaning     = lastReceivedPacket.payload.substring(lastReceivedPacket.payload.indexOf("WX ") + 3);
                            const String& place          = wxCleaning.substring(0,wxCleaning.indexOf(","));
                            const String& placeCleaning  = wxCleaning.substring(wxCleaning.indexOf(",")+1);
                            const String& summary        = placeCleaning.substring(0,placeCleaning.indexOf(","));
                            const String& sumCleaning    = placeCleaning.substring(placeCleaning.indexOf(",")+2);
                            const String& temperature    = sumCleaning.substring(0,sumCleaning.indexOf("P"));
                            const String& tempCleaning   = sumCleaning.substring(sumCleaning.indexOf("P")+1);
                            const String& pressure       = tempCleaning.substring(0,tempCleaning.indexOf("H"));
                            const String& presCleaning   = tempCleaning.substring(tempCleaning.indexOf("H")+1);
                            const String& humidity       = presCleaning.substring(0,presCleaning.indexOf("W"));
                            const String& humCleaning    = presCleaning.substring(presCleaning.indexOf("W")+1);
                            const String& windSpeed      = humCleaning.substring(0,humCleaning.indexOf(","));
                            const String& windCleaning   = humCleaning.substring(humCleaning.indexOf(",")+1);
                            const String& windDegrees    = windCleaning.substring(windCleaning.indexOf(",")+1,windCleaning.indexOf("\n"));

                            String fifthLineWR = temperature;
                            fifthLineWR += "C  ";
                            fifthLineWR += pressure;
                            fifthLineWR += "hPa  ";
                            fifthLineWR += humidity;
                            fifthLineWR += "%";

                            String sixthLineWR = "(wind ";
                            sixthLineWR += windSpeed;
                            sixthLineWR += "m/s ";
                            sixthLineWR += windDegrees;
                            sixthLineWR += "deg)";

                            displayShow("<POGODA>", "Od --> " + lastReceivedPacket.sender, place, summary, fifthLineWR, sixthLineWR);
                            menuDisplay = 300;
                            menuTime = millis();
                        } else if (lastReceivedPacket.sender == "WLNK-1") {
                            if (winlinkStatus == 0 && !Config.simplifiedTrackerMode) {
                                lastMsgRxTime = millis();
                                if (lastReceivedPacket.payload.indexOf("ack") != 0) {
                                    saveNewMessage(0, lastReceivedPacket.sender, lastReceivedPacket.payload);
                                }
                            } else if (winlinkStatus == 1 && ackNumberRequest == lastReceivedPacket.payload.substring(lastReceivedPacket.payload.indexOf("ack") + 3)) {
                                logger.log(logging::LoggerLevel::LOGGER_LEVEL_DEBUG, "Winlink","---> Waiting Challenge");
                                lastMsgRxTime = millis();
                                winlinkStatus = 2;
                                menuDisplay = 500;
                            } else if ((winlinkStatus >= 1 || winlinkStatus <= 3) &&lastReceivedPacket.payload.indexOf("Login [") == 0) {
                                WINLINK_Utils::processWinlinkChallenge(lastReceivedPacket.payload.substring(lastReceivedPacket.payload.indexOf("[")+1,lastReceivedPacket.payload.indexOf("]")));
                                logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "Winlink","---> Challenge Received/Processed/Sent");
                                lastMsgRxTime = millis();
                                winlinkStatus = 3;
                                menuDisplay = 501;
                            } else if (winlinkStatus == 3 && ackNumberRequest == lastReceivedPacket.payload.substring(lastReceivedPacket.payload.indexOf("ack") + 3)) {
                                logger.log(logging::LoggerLevel::LOGGER_LEVEL_DEBUG, "Winlink","---> Challenge Ack Received");
                                lastMsgRxTime = millis();
                                winlinkStatus = 4;
                                menuDisplay = 502;
                            } else if (lastReceivedPacket.payload.indexOf("Login valid for") > 0) {
                                logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "Winlink","---> Login Succesfull");
                                lastMsgRxTime = millis();
                                winlinkStatus = 5;
                                displayShow(" WINLINK>", "", " ZALOGOWANO !!!", 2000);
                                cleanOutputAckRequestBuffer("WLNK-1");
                                menuDisplay = 5000;
                            } else if (winlinkStatus == 5 && lastReceivedPacket.payload.indexOf("Log off successful") == 0 ) {
                                logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "Winlink","---> Log Out");
                                lastMsgRxTime = millis();
                                displayShow(" WINLINK>", "", "    WYLOGOWANO !!!", 2000);
                                cleanOutputAckRequestBuffer("WLNK-1");
                                lastChallengeTime = 0;
                                winlinkStatus = 0;
                            } else if ((winlinkStatus == 5) && (lastReceivedPacket.payload.indexOf("Log off successful") == -1) && (lastReceivedPacket.payload.indexOf("Login valid") == -1) && (lastReceivedPacket.payload.indexOf("Login [") == -1) && (lastReceivedPacket.payload.indexOf("ack") == -1)) {
                                lastMsgRxTime = millis();
                                displayShow("<WLNK Rx >", "", lastReceivedPacket.payload, 3000);
                                saveNewMessage(1, lastReceivedPacket.sender, lastReceivedPacket.payload);
                            }
                        } else {
                            if (!Config.simplifiedTrackerMode) {
                                lastMsgRxTime = millis();

                                #ifdef HAS_TFT          // 14.11: okienko 3 s bez zatrzymywania odbioru
                                    displayShow("< WIAD Rx >", "Od --> " + lastReceivedPacket.sender, lastReceivedPacket.payload , 0);
                                #else
                                    displayShow("< WIAD Rx >", "Od --> " + lastReceivedPacket.sender, lastReceivedPacket.payload , "", "", "", 0);
                                #endif
                                popupUntilMs = millis() + 3000;

                                if (lastReceivedPacket.payload.indexOf("ack") != 0) {
                                    saveNewMessage(0, lastReceivedPacket.sender, lastReceivedPacket.payload);
                                }
                            }
                        }
                    } else {
                        if ((lastReceivedPacket.type == 0 || lastReceivedPacket.type == 4) && !Config.simplifiedTrackerMode) {
                            GPS_Utils::calculateDistanceCourse(lastReceivedPacket.sender, lastReceivedPacket.latitude, lastReceivedPacket.longitude);
                        }
                        #ifdef HAS_MAP
                            if (lastReceivedPacket.type == 0 || lastReceivedPacket.type == 4) MAP_Utils::addStation(lastReceivedPacket, packet.text.substring(3));
                            String wxData;      // 14.11: pogoda bez pozycji - czytelny opis stacji, jesli jest na mapie
                            if (lastReceivedPacket.type == 6 && APRS_COMMENT::positionlessWeather(lastReceivedPacket.payload, wxData)) {
                                MAP_Utils::stationText(lastReceivedPacket.sender, APRS_COMMENT::readable(wxData, "_", 6, 0, 0));
                            }
                        #endif
                        if (Config.notification.buzzerActive && Config.notification.stationBeep && !digipeaterActive) {
                            NOTIFICATION_Utils::stationHeardBeep();
                        }
                    }
                }
            } else {                                    // 14.11: moja wlasna ramka uslyszana z powrotem (echo przez digi)
                #ifdef HAS_MAP
                    MAP_Utils::ownEcho(lastReceivedPacket);         // kropka na sladzie: zielona = powtorzona przez digi
                #endif
                if (ownShown()) {
                    lastReceivedPacket.payload = APRSPacketLib::checkForStartingBytes(lastReceivedPacket.payload);
                    lastHeardTracker = lastReceivedPacket.sender;   // Moje ramki WL: OSTATNI Rx i dekoder pakietow
                    logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "Main", "moja ramka uslyszana (sciezka %s)", lastReceivedPacket.path.c_str());
                } else {
                    lastReceivedPacket = prevPacket;    // WYL (jak CA2RXU): dekoder zostaje przy ostatnim obcym pakiecie
                }
            }
        }
    }

}