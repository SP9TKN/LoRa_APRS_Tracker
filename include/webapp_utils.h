/* Strona WWW T-Decka w tle (SP9TKN 2026) - This file is part of LoRa APRS Tracker (GPL-3.0-or-later). */

#ifndef WEBAPP_UTILS_H_
#define WEBAPP_UTILS_H_

#include <Arduino.h>
#include "board_pinout.h"
#include <ESPAsyncWebServer.h>

#ifdef HAS_WEBAPP

namespace WEBAPP_Utils {

    bool start();                   // WiFi AP + serwer (bez restartu, tracker i moduly pracuja dalej)
    void stop();
    bool toggle();                  // menu KONFIG (3x kulka): wlacz / wylacz; zwraca stan po zmianie
    void menuToggle();              // 23.11: menu - start w tle (bez lagu), wylaczenie od razu
    bool starting();                // start w tle trwa ("lacze")
    int8_t lastResult(uint32_t* ms);    // ostatnia zmiana z menu: 1 wlaczone, -1 blad, 2 wylaczone (+ kiedy)
    int  homeState();               // siec domowa: 0 nic, 1 szukam, 2 lacze, 3 polaczony, -1 brak, -2 blad, -3 utracona
    bool active();
    int  clients();                 // otwarte podglady (WebSocket)
    String ssid();
    String lanIP();                 // adres w sieci domowej (AP+STA z zapisanej sieci), "" = brak
    void staAdopt();                // Satelity polaczyly sie z siecia domowa (TLE) - strona zostaje w niej
    String homeSsid();              // nazwa sieci domowej ("" = brak)
    void sstvNew(const String& n, const String& f);     // odebrany obraz SSTV: n = nazwa dla /sstv-file?k=rx, f = do zapisu
    void loop();                    // petla glowna: wejscia ze strony, obraz, pasek skrotow, stan
    void requestStart();            // start po setup() (dawny tryb "Konfig. WiFi AP" z zapisanej konfiguracji)
    String diag();                  // #WWW
    void routes(AsyncWebServer& server);    // 22.11: zakladka WiFi (lista sieci, skan, polacz)

}

#endif
#endif
