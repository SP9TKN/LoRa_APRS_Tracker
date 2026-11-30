/* DIAG: polecenia testowe przez USB (tylko wersja z -D DEV_DIAG) - SP9TKN 2026
 *
 *   #K <klawisze>   naciskanie: pojedyncze znaki albo UP DOWN LEFT RIGHT ENTER BKSP ESC SPACE (przez spacje)
 *   #T <tekst>      wpisanie tekstu (kazdy znak jak klawisz)
 *   #S              zrzut ekranu: "#SHOT w h\n" + w*h*2 B (RGB565, starszy bajt pierwszy) + "\n#END\n"
 *   #F <plik>|<txt> dopisanie wiersza do pliku SPIFFS (np. /winlinkMails.txt) i przeliczenie wiadomosci
 *   #R <typ> <Hz> <n>  nadanie n ramek testowych radiosondy (RS41 / M20 / M10 / DFM) co 1 s, moc -9 dBm
 *   #I              stan: menu, pamiec
 *   #V ...          polecenia GLOSU (voice_utils)
 *   #P <pakiet>     pakiet APRS jak odebrany przez LoRa (RSSI -80): dekoder, stacje, mapa, okienko, digi
 *   #D 0|1          1 = "na sucho": pakiety do nadania tylko w logu, radio nie nadaje (SOS, status, digi)
 *   #N <zdanie>     zdanie NMEA do GPS (pozycja bez anteny)
 *   #U x y          stukniecie w mape (uklad ekranu)
 *   #G x1 y1 x2 y2  przeciagniecie palcem po mapie (uklad ekranu)
 *   #W              ekran startowy jeszcze raz i od razu zrzut jak #S
 *   #H lat lon dBm  pomiar lisa bez radia (kratka heatmapy na mapie lisa)
 *   #Q lat lon alt  pozycja sondy bez radia (jak zdekodowana ramka; mapa sondy)
 *   #B              restart (test zapisu polowania)
 *   #MDM ...        test modemu na stole (modem_test.h): #MDMRX tryb s na odbiorniku, #MDMTX tryb ile bajtow na nadajniku
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 */

#ifndef DIAG_UTILS_H_
#define DIAG_UTILS_H_

namespace DIAG_Utils {

    void loop();

}

#endif
