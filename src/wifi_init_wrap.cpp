// 30.11 (uzytkownik: "w trybie radio 70 panel www nie dzialal"): ograniczenie buforow WiFi (odbior i nadawanie).
// Arduino (WiFiGeneric.cpp, wifiLowLevelInit) ustawia na sztywno 32 dynamiczne bufory RX i okno AMPDU 16 - seria ramek
// z sieci (zaladowanie strony, kafle mapy, potwierdzenia TCP) brala z RAM DMA nawet ~25 KB naraz. Przy silniku radia
// (Radio70 / SSTV / APRS 2m) zostaje ~20 KB DMA: sterownik WiFi nie dostawal pamieci i stos sieci zostawal martwy
// (a jego wylaczenie = Guru Meditation w ieee80211_output_do). Z limitem sterownik odrzuca nadmiarowa ramke (TCP powtorzy).
// Wywolanie esp_wifi_init przechwycone flaga linkera -Wl,--wrap=esp_wifi_init (variants/ttgo_t_deck_plus/platformio.ini).
#if defined(TTGO_T_DECK_PLUS)               // flaga --wrap tylko w wariancie T-Decka

#include <esp_wifi.h>

namespace {
    const int WRAP_DYN_RX = 12;     // bylo 32 (stale bufory RX: 4 z Arduino zostaja)
    const int WRAP_BA_WIN = 6;      // bylo 16
    const int WRAP_DYN_TX = 12;     // bylo 32 (TX dynamiczne: kazda wysylana ramka = bufor z RAM DMA do potwierdzenia)
}

volatile int g_wifiDynRx = -1, g_wifiBaWin = -1;    // 30.11: co naprawde poszlo do sterownika (#WWW)

extern "C" esp_err_t __real_esp_wifi_init(const wifi_init_config_t* config);

extern "C" esp_err_t __wrap_esp_wifi_init(const wifi_init_config_t* config) {
    if (!config) return __real_esp_wifi_init(config);
    wifi_init_config_t c = *config;
    if (c.dynamic_rx_buf_num > WRAP_DYN_RX) c.dynamic_rx_buf_num = WRAP_DYN_RX;
    if (c.ampdu_rx_enable && c.rx_ba_win > WRAP_BA_WIN) c.rx_ba_win = WRAP_BA_WIN;
    if (c.tx_buf_type == 1 && c.dynamic_tx_buf_num > WRAP_DYN_TX) c.dynamic_tx_buf_num = WRAP_DYN_TX;
    g_wifiDynRx = c.dynamic_rx_buf_num;
    g_wifiBaWin = c.ampdu_rx_enable ? c.rx_ba_win : 0;
    return __real_esp_wifi_init(&c);
}

#endif
