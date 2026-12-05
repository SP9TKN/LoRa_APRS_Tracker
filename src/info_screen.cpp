/* Strony INFO (14.11, uzytkownik) - opis w include/info_screen.h. Tekst bez polskich znakow (czcionka ich nie ma),
 * do 52 znakow w wierszu (czcionka 6x8), do 20 wierszy.
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 */

#include "board_pinout.h"
#include "info_screen.h"
#include "webapp_utils.h"            // 22.11: strona WWW w tle (naglowek sam sprawdza HAS_WEBAPP)

#if defined(HAS_TFT) && (defined(HAS_POCSAG) || defined(HAS_VOICE))

#include "tft_canvas_utils.h"

namespace INFO_Screen {

    const char* const T_MAIN[] = {             // 21.11: klawisze w 3 kolumnach + nowe funkcje (strona 1 z 2)
        "KLAWISZE na ekranie glownym:",
        " M mapa APRS     W widmo         P POCSAG",
        " V glos Codec2   T dekoder ISM   G GPS info",
        " R Radio70 FM    S SSTV obrazy   E MESH",
        " Z SATELITY      J gra Wyscigi   L latarka",
        " K podsw. klaw.  B blokada klaw. I ta strona",
        " A APRS 2m       U Radio 2m RX   N stacje LoRa",
        " D/ENTER = menu",
        "NOWE:",
        " E MESH: Meshtastic + MeshCore (tylko odbior),",
        "  AUTO rozpoznaje preset; T wiadomosci z reakcjami,",
        "  G tylko MT/MC, M mapa, ENTER wezel: info, pakiety.",
        " Z SATELITY: lista przelotow 'za 1h23', ENTER:",
        "  A/D satelita, W/S przelot, ENTER wykres elewacji;",
        "  Z SSTV, R radio, oba z Dopplerem; F czestotliwosc;",
        "  M mapa swiata, U ulubione, T TLE przez WiFi.",
        " U RADIO 2M: odbior FM 144-148 MHz (bez nadawania),",
        "  W/S kanal, F MHz, APRS w tle; nastawy osobno.",
        " A APRS 2m, N stacje LoRa: listy z symbolami APRS.",
        "D / kulka w prawo = strona 2 (menu, dotyk, konfig.)",
    };

    const char* const T_MAIN2[] = {            // 21.11: strona 2 z 2
        "MENU 6.Dodatki: Mapa, Pocsag, Glos, Widmo, ISM,",
        " Radio70, SSTV, Mesh, Satelity, Informacje GPS,",
        " Analizator WiFi/BT, e-mail z pozycja, Digi, SOS,",
        " Beacon, Latarka, Wyscigi, APRS 2m, Radio 2m.",
        "I w kazdym module = jego klawisze i kolory.",
        "Ekran startowy: wszystkie moduly w 3 kolumnach.",
        "PISANIE: Shift + $ = znak \"=\" (komendy APRS)",
        "DOTYK: przyciski Wyslij / Menu / Wyjdz; w menu",
        " przeciagniecie = kulka, dwuklik = zatwierdz.",
        "Konfiguracja > Dotyk: wl./wyl. i kalibracja.",
        "Konfiguracja > Echo ramek WL: moje ramki",
        " powtorzone przez digi widac w dekoderze.",
        "Konfiguracja > Czas: UTC albo PL (zima/lato).",
        "Stacje > Dekoder pakietow: ostatni pakiet,",
        " komentarz czytelnie (pogoda, PHG, radio).",
        "WiFi: haslo zapisane w Satelitach (T / N) i w",
        " Analizatorze WiFi jest wspolne (8 sieci).",
        "3 x klik kulki = panel WWW (konfiguracja).",
    };

    const char* const T_MAP[] = {
        "STACJE: zielona = slyszana bezposrednio,",
        " zolta = przez digi, szara = cisza ponad 30 min.",
        " Stacja znika po 1 h od ostatniej ramki. Linia za",
        " stacja w ruchu = jej trasa z ostatnich 15 min.",
        "MOJE DANE: limonkowa linia = moj slad GPS,",
        " kropki = moje ramki: zielona = powtorzona przez",
        " digi (echo), biala = bez echa. Zostaja, az je",
        " wyczyszcze klawiszem K.",
        "DOTYK: stuknij stacje / kropke = opis u gory,",
        " przeciagnij = przesun, 2 palce = zoom.",
        "KLAWISZE: Z oddal  X przybliz  WASD/kulka przesun",
        " C srodek na mnie   B/N poprzednia/nastepna stacja",
        " (opis u gory)  ENTER = wszystko o wybranej stacji",
        " H/J kontrast mapy (co 5%)  T tryb dzienny/nocny",
        " K czysc moje dane (pyta)  Q wyjscie",
        " R TRASY (przejazdy, KML, nagrywanie, odtwarzanie)",
        "  w TRASACH: O odtworz trase, V nawigacja po niej",
        "LIS (WIDMO > miernik > M): kratki = najmocniejszy",
        " sygnal, skala co 10 dB; K kasuje. Srodek = Ty.",
        "SONDA (WIDMO > sonda > M): balon i jej lot.",
    };

    const char* const T_WIDMO[] = {
        "WIDMO: W/S znacznik  P max  Z/X zoom",
        " Y-/U+ podl. J-/K+ wysok.  V wodospad  H szczyty",
        " B pasmo  F czestotliwosc  N zakres  O od-do",
        " M miernik  C skaner  R sonda  T dekoder ISM",
        "MIERNIK (lis): kulka gora/dol = strojenie,",
        " A/D SQL wyzej/nizej  J/K tlumik  T dzwiek",
        " G krok  L/Y lis  ENTER szczyt  M mapa lisa",
        " (kratki zbiera tez bez mapy; na mapie K kasuj).",
        "SKANER: kulka kanal  SPACJA pauza  A/D SQL",
        " Z pomin  ENTER miernik  R Radio70  G sonda",
        "SONDA: RS41 / M20 / M10 / DFM  T typ  G auto",
        " N szukaj typu od nowa",
        " M mapa sondy   > miernik   C skaner",
        "DOTYK: przeciagniecie = jak kulka,",
        " dwuklik = dalej (kulka w prawo).",
        "Q wstecz   I ta strona",
    };

    const char* const T_POCSAG[] = {
        "LISTA: kulka gora/dol wybor, ENTER / kulka",
        " w prawo otworz, SPACJA do najnowszej.",
        "N nowa wiadomosc   O lub # odpowiedz",
        "C czestotliwosc (MHz, P13 = PMR)",
        "B predkosc 512 / 1200 / 2400 bit/s",
        "U ustawienia (RIC, moc, filtr...)",
        "Q / kulka w lewo wstecz, Q / X z listy = wyjscie",
        "PISANIE: Alt + litera = cyfry i znaki,",
        " Shift + $ = znak \"=\".",
        "Nadawanie dziala tez bez GPS.",
        "DOTYK: przeciagniecie = jak kulka,",
        " dwuklik = otworz (kulka w prawo).",
        "I ta strona",
    };

    const char* const T_GLOS[] = {             // 18.11: spacja nagrywa, druga spacja wysyla
        "SPACJA: nagrywaj do wszystkich,",
        " SPACJA drugi raz = wyslij.",
        " (tez R / przytrzymana kulka; ENTER = wyslij)",
        "N nagraj do znaku (np. SP0XYZ-7): wpisz znak,",
        " ENTER = nagrywaj, SPACJA = wyslij",
        "W czasie nagrywania: licznik = ile sekund",
        " zostalo, Q / kulka w lewo = anuluj, T trasa",
        "ENTER / kulka w prawo: odtworz zaznaczona",
        "T trasa: przez digi / bezposrednio",
        "U ustawienia (kodek, czas, glosnosc, mikrofon)",
        "K kasuj zaznaczona (2x)   P ponow wysylanie",
        "Q / X wyjscie",
        "DOTYK: przeciagniecie = jak kulka,",
        " dwuklik = dalej (kulka w prawo).",
        "I ta strona",
    };

    const char* const T_GPS[] = {
        "NIEBO: okregi = 0 / 30 / 60 st. nad horyzontem,",
        " N u gory. Satelita = litera systemu + numer:",
        " G GPS  R GLONASS  E Galileo  C BeiDou",
        " J QZSS  S SBAS (EGNOS)",
        "Pelne kolko = uzyty do pozycji,",
        " puste = tylko widoczny.",
        "Kolor = sygnal: zielony mocny, zolty sredni,",
        " pomaranczowy slaby, szary bez sygnalu.",
        "SAT uzyte/widoczne, fix 2D/3D,",
        " HDOP: im mniej, tym dokladniej.",
        "Wysokosc n.p.m., pozycja w st/min/sek",
        " i dziesietnie, QTH = lokator,",
        " predkosc i kurs (gdy jest fix).",
        "Odbiornik slucha GPS, Galileo, BeiDou, GLONASS",
        " i EGNOS; baza satelitow zapisywana (5 min po",
        " fixie, co 30 min, przy wylaczeniu z menu) =",
        " szybszy fix po wlaczeniu (\"baza:\" na dole).",
        "Q / kulka w lewo wstecz   I ta strona",
    };

    const char* const T_WIFI[] = {
        "LISTA: sieci 2,4 GHz od najsilniejszej (skan co",
        " ok. 2 s). Szare = nie slychac od kilku sekund.",
        " KAN kanal, dBm sila, ZABEZP. otw./WPA2/WPA3,",
        " STD 802.11 b/g/n (40 = kanal 40 MHz).",
        "ENTER / kulka w prawo = MIERNIK wybranej sieci:",
        " dBm, wykres 30 s, dzwiek T (BIP/TON/wyl.),",
        " W/S inna siec - szukanie routera, zasieg.",
        "K = KANALY: wykres jak w telefonie i najmniej",
        " zajety kanal (z 1/6/11 i ze wszystkich).",
        "O = RUCH: ramki/s na kanalach 1-13 (nasluch bez",
        " czytania tresci) i alarm przy ataku",
        " rozlaczajacym (duzo ramek deauth).",
        "P = TEST polaczenia: haslo z klawiatury (zapis",
        " po udanym polaczeniu), czas, IP, ping bramy,",
        " DNS, internet, predkosc, potem zasieg na zywo.",
        "Tylko 2,4 GHz (T-Deck nie ma 5 GHz). Tracker",
        " APRS pracuje dalej. Q / kulka w lewo = wstecz.",
    };

    const char* const T_BT[] = {
        "LISTA: urzadzenia Bluetooth LE od najsilniejszego:",
        " nazwa albo typ, producent, dBm, ile temu,",
        " P = przyjmuje polaczenia, L = lokalizator.",
        "ENTER = SZCZEGOLY + MIERNIK: adres, producent,",
        " uslugi, moc, dBm z wykresem i dzwiekiem T",
        " (BIP/TON/wyl.) - szukanie zgubionej rzeczy.",
        "L = LOKALIZATORY (AirTag i inne Find My, SmartTag,",
        " Tile, Chipolo, Google): ALARM, gdy jeden jedzie",
        " z Toba ponad 10 min i 500 m (potrzebny GPS).",
        " Dziala tylko przy otwartym Analizatorze BT.",
        "P = POLACZ: uslugi, producent, model, firmware,",
        " bateria (gdy urzadzenie pozwala bez parowania).",
        "Tylko Bluetooth LE: klasycznego BT (starsze",
        " sluchawki, samochod) T-Deck nie widzi.",
        "Adres \"losowy zmienny\" = urzadzenie zmienia go",
        " co kilka-kilkanascie minut (prywatnosc).",
        "Tracker APRS pracuje dalej. Q = wstecz.",
    };

    const char* const T_ISM[] = {
        "Czujniki, stacje pogody, piloty OOK - dekodery",
        " rtl_433 (223). SX1262 bez OOK: impulsy z sily",
        " sygnalu co ~8 us. FSK (Bresser, Ecowitt) pod F.",
        "LISTA od ostatnio slyszanego: model id kanal,",
        " wartosci, ile razy, MHz, dBm, kiedy. Pasek z pr.",
        " i n/ilosc u gory = gdzie jestem, co jest nizej.",
        "W/S wybor  ENTER szczegoly  P POGODA (kafelki,",
        " wykres; W/S inny czujnik, naglowek = skad dane)",
        "N czestotliwosc 433,92 / 433,42 / 868,3 / 315",
        "F modulacja: OOK / FSK Bresser / FSK Ecowitt",
        "B pasmo, E/R prog, C SKAN - tylko przy OOK",
        "zakl. = impulsy bez ladu, nie do dekoderow.",
        "Kod-PWM/PPM = rowny kod bez dekodera (pilot, brama)",
        "\"? ...\" = nieznany: impulsy, czas, impuls/przerwa",
        "PAMIEC: lista i wykresy zostaja po wylaczeniu",
        " (ism.bin, 500 urzadzen); zapis: wyjscie, co 5 min",
        " (10 s bez klaw.), wylaczenie, restart. Znika po",
        " 24 h od odbioru (zegar GPS, bez GPS czas pracy).",
        "K kasuje WSZYSTKO (pyta, ENTER tak): lista, wykresy",
        "C SKAN 433,05-434,79: 5 okien x 467 kHz, suwak",
    };

    const char* const T_SSTV[] = {             // 18.11
        "ODBIOR: Z = odbiornik FM 70 cm albo mikrofon. Tryb",
        " z VIS (obraz od 1. linii) albo po dlugosci linii.",
        " Odebrane zapisuja sie same (karta /sstv/odebrane",
        " albo pamiec T-Decka: 6 ostatnich), sygnal dzwiek.",
        "NADAWANIE: SPACJA wyslij, SPACJA/Q przerwij; pasek",
        " i odliczanie. T tryb: Martin M1 115 s, Scottie S1",
        " 110 s, Robot 36 37 s, PD90 91 s. O/P moc dBm.",
        "N co nadac: plansza / moj obraz / odebrany z",
        " nakladka (de ZNAK 595 - odpowiedz na obraz).",
        "M moje obrazy: JPG/BMP z karty (folder /sstv) albo",
        " panel WWW (192.168.4.1/sstv); A/D wybor, ENTER.",
        "G galeria odebranych: A/D, ENTER = odpowiedz tym",
        " obrazem z nakladka, K kasuj (2x K).",
        "W/S kanal 12,5 kHz  F MHz  X 12,5/25 kHz  A/D SQL",
        " F, potem M = pamieci Radio70 (PMR 1-16, M1-M20)",
        "H/J glosnik  V caly ekran  C wyczysc  Q wyjscie",
        "Pasek u gory: stan, linie, tryb, sila sygnalu",
        " (zolta kreska = prog SQL) / poziom mikrofonu.",
        "Dekoder: PicoSSTV (J. P. Dawson, MIT) z trail-mate.",
        "W tle dekoder APRS: ramki na pasku i w APRS 2m (A).",
    };

    const char* const T_MESH[] = {             // 20.11
        "Odbior Meshtastic i MeshCore (tylko RX, 868 MHz).",
        "F tryb: AUTO sam rozpoznaje presety (wszystkie MT",
        " regionu + MC SF8/SF6/SF7/szeroki), slucha ciagle",
        " najruchliwszego, reszte sprawdza krotko (A).",
        " Reczne: Meshtastic (N) / MeshCore (B) / oba.",
        "V/L/T/P/A widok: WEZLY / WIADOMOSCI / PAKIETY /",
        " PRESETY; W/S wybor, ENTER szczegoly, M mapa.",
        "WEZLY: O sortuj (ostatnio/nazwa/odleglosc/siec),",
        " G siec (obie/MT/MC); znaczek MT ziel., MC fiolet.",
        "SZCZEGOLY: 1 info 2 historia 3 pakiety 4 wiadom.,",
        " B/N poprzedni/nastepny wezel, M mapa na wezle.",
        "WIADOMOSCI: C kanal; T:n u gory = nowe.",
        "Nazwy: Meshtastic nadaje je co ~3 h - wczesniej",
        " numer !abcd1234 (potem sam sie zmienia).",
        "Kanaly MT domyslne i z wlasna nazwa (klucz AQ==);",
        " MC Public + #nazwa (H dodaj, X w PRESETY usuwa).",
        "Mapa M: tylko wezly MESH (kolko MT, kwadrat MC).",
        "Pamiec 500 wezlow + historia, zostaje po wylacz.",
        "K czysc (pyta). Q wyjscie - tracker APRS wraca.",
    };

    const char* const T_SAT[] = {              // 21.11
        "Przeloty satelitow amatorskich (TLE + SGP4).",
        "T = TLE z CelesTrak przez WiFi (+ zegar z NTP).",
        " Bez zapisanego hasla: lista sieci, wpisz haslo -",
        " zapisze sie (wspolne z Analizatorem). N = sieci.",
        "LISTA: TERAZ zielony, za <15 min zolty, 'za 1h23'",
        " = nastepny przelot; Z/R/P z prawej = czym odebrac.",
        " L = wszystkie z bazy, U = ulubiony (*).",
        "SZCZEGOLY (ENTER): az/el/odleglosc, nastepny przelot",
        " za ..., niebo z torem, 5 przelotow. A/D = satelita.",
        "F = czestotliwosc (satelita z kilkoma nadajnikami).",
        "Z = SSTV: dekoder obrazow (Robot 36/72, Martin...)",
        " z Dopplerem co 0,5 s, obrazy zapisuja sie same.",
        "R = RADIO (FM z Dopplerem, bez nadawania), P = APRS:",
        " ramki do APRS 2m (A); 2 m = eksperyment SX1262.",
        "W/S + ENTER = przelot: wykres, AOS/LOS, A/D dalej.",
        "M = MAPA swiata na satelicie: zielony = jego zasieg,",
        " czerwony = przelot, Z/X zoom, ENTER ja/satelita.",
        "QTH: GPS albo ostatnia. TLE >3 dni pobiera sie",
        " samo (zapisana siec); >7 dni na pomaranczowo.",
        "Czestotliwosci: baza SatNOGS (21.11). Q = wstecz.",
    };

    const char* const T_TRASY[] = {            // 29.11
        "LISTA: pomaranczowa kropka = trasa zapisana (KML z",
        " panelu WWW, nagranie N, zapis Z), limonka = przejazd",
        " z mojego sladu GPS (nowy po postoju > 15 min).",
        "KLAWISZE: W/S wybor  ENTER szczegoly  M mapa trasy",
        " O odtworz  V nawigacja po trasie  K usun (pyta)",
        " N nagrywaj / stop i zapisz  Z zapisz przejazd",
        "SZCZEGOLY: czas, dystans, predkosc sr./max, wysokosc,",
        " dane z pliku; wykres: predkosc (kolory) i wysokosc",
        " (biala linia). B/N poprzednia/nastepna  Q lista",
        "NAGRYWANIE: N zaczyna (czerwone REC), drugie N konczy:",
        " nazwa z klawiatury, ENTER zapisuje w T-Decku.",
        "KOLOR TRASY = predkosc: fiolet wolno ... czerwony",
        " szybko (skala na dole mapy). S = start, M = meta,",
        " romb = punkt z nazwa z pliku KML.",
        "ODTWARZANIE: ENTER pauza  Y wolniej  U szybciej",
        " A/D (kulka lewo/prawo) 1 min wstecz/dalej  P obrot",
        " Z/X (kulka gora/dol) zoom; postoje > 1 min skraca.",
        "PANEL WWW: Pliki -> Trasy i KML: podglad na mapie",
        " T-Decka, wszystkie dane, obraz PNG, KML z/do T-Decka.",
    };

    const char* const T_NAV[] = {              // 29.11
        "NAWIGACJA 2D po zapisanej trasie (TRASY -> V) albo",
        " odtwarzanie trasy (TRASY -> O). U gory: predkosc,",
        " godzina, kurs, wysokosc; na dole dystans i czas.",
        "P = POLNOC U GORY albo ADAPTACYJNA: mapa obraca sie",
        " za kierunkiem jazdy (od 5 km/h, plynnie), na",
        " postoju zostaje ostatni kierunek. Kompas w rogu:",
        " czerwony grot = polnoc. Napisy zostaja poziomo.",
        "Z/X albo kulka gora/dol = zoom.  Q = wyjscie.",
        "PO TRASIE (TRASY -> V): kolorowa trasa, na dole ile",
        " zostalo do konca i jak daleko jestem od trasy.",
        "ODTWARZANIE: znacznik jedzie po trasie w rytmie",
        " zapisanego czasu: ENTER pauza, Y/U wolniej/szybciej",
        " (x1..x200), A/D 1 min wstecz/dalej. Godzina, data i",
        " predkosc u gory = z punktu trasy. Przejechana czesc",
        " w kolorach predkosci, reszta przygaszona.",
        "Moj slad GPS (limonka) w nawigacji po trasie.",
    };

    const char* const T_APRS2[] = {            // 21.11
        "APRS 2m: odbior AX.25 (AFSK 1200) - osobno od LoRa.",
        "Zrodla: odbiornik T-Decka (F czest., C wlasna) albo",
        " mikrofon (R): glosnik radia 2 m przy T-Decku.",
        "144,800 na SX1262 to eksperyment (uklad od 150 MHz,",
        " antena 433) - slabe stacje moga nie dochodzic.",
        "Tylko odbior - T-Deck nigdy nie nadaje na 2 m.",
        "L stacje: znak > digi (przez ktore przyszla), odl.,",
        " kierunek, wiek (zielony = bezposr., zolty = digi,",
        " turkus = z satelity / w tle za SSTV). O sortuj.",
        "P pakiety (surowe TNC2), T wiadomosci (* = nowa do",
        " znaku T-Decka, sygnal + napis), ENTER = calosc.",
        "M mapa stacji 2 m (romby), ENTER = szczegoly",
        " wybranej (B/N wybor), Z/X zoom.",
        "Szczegoly stacji: pozycja, odleglosc, komentarz,",
        " sciezka digi, ostatnie pakiety; B/N kolejna.",
        "V widok, H/J glosnik, A/D SQL (A wyzej), K czysc, Q.",
        "Dane zostaja po wylaczeniu (300 stacji, 60 wiad.).",
        "Dekoder: 5 wariantow pochylenia, CRC, bez powtorzen.",
        "Symbole: aprs.fi (github.com/hessu/aprs-symbols).",
    };

    struct Def { const char* title; const char* const* lines; uint8_t n; };

    const Def PAGES[] = {
        {"EKRAN GLOWNY - INFO 1/2", T_MAIN, sizeof(T_MAIN) / sizeof(T_MAIN[0])},
        {"MAPA - INFO", T_MAP, sizeof(T_MAP) / sizeof(T_MAP[0])},
        {"WIDMO - INFO", T_WIDMO, sizeof(T_WIDMO) / sizeof(T_WIDMO[0])},
        {"POCSAG - INFO", T_POCSAG, sizeof(T_POCSAG) / sizeof(T_POCSAG[0])},
        {"GLOS - INFO", T_GLOS, sizeof(T_GLOS) / sizeof(T_GLOS[0])},
        {"INFORMACJE GPS - INFO", T_GPS, sizeof(T_GPS) / sizeof(T_GPS[0])},
        {"ANALIZATOR WiFi - INFO", T_WIFI, sizeof(T_WIFI) / sizeof(T_WIFI[0])},
        {"ANALIZATOR BT - INFO", T_BT, sizeof(T_BT) / sizeof(T_BT[0])},
        {"DEKODER ISM - INFO", T_ISM, sizeof(T_ISM) / sizeof(T_ISM[0])},
        {"SSTV - INFO", T_SSTV, sizeof(T_SSTV) / sizeof(T_SSTV[0])},
        {"MESH - INFO", T_MESH, sizeof(T_MESH) / sizeof(T_MESH[0])},
        {"SATELITY - INFO", T_SAT, sizeof(T_SAT) / sizeof(T_SAT[0])},
        {"EKRAN GLOWNY - INFO 2/2", T_MAIN2, sizeof(T_MAIN2) / sizeof(T_MAIN2[0])},   // INFO_MAIN2 (na koncu enum)
        {"APRS 2m - INFO", T_APRS2, sizeof(T_APRS2) / sizeof(T_APRS2[0])},            // INFO_APRS2
        {"TRASY - INFO", T_TRASY, sizeof(T_TRASY) / sizeof(T_TRASY[0])},              // INFO_TRASY (29.11)
        {"NAWIGACJA - INFO", T_NAV, sizeof(T_NAV) / sizeof(T_NAV[0])},                 // INFO_NAV (29.11)
    };

    bool page(Page p, const char*& title, const char* const*& lines, uint8_t& n) {
        if ((size_t)p >= sizeof(PAGES) / sizeof(PAGES[0])) return false;
        title = PAGES[p].title;
        lines = PAGES[p].lines;
        n     = PAGES[p].n;
        return true;
    }

    void show(Page p, bool push) {
        const Def& d = PAGES[p];
        Adafruit_GFX& g = TFTCANVAS_Utils::gfx();
        TFTCANVAS_Utils::clear();
        g.fillRect(0, 0, 320, 18, 0x0410);
        TFTCANVAS_Utils::fontNormal();
        g.setTextColor(0xFFFF);
        g.setCursor(4, 14);
        g.print(d.title);
        TFTCANVAS_Utils::fontSmall();
        int y = 24;
        #ifdef HAS_WEBAPP
            if (p == INFO_MAIN) {               // 22.11 (uzytkownik): adres IP pod klawiszem I
                const String lan = WEBAPP_Utils::lanIP();
                g.setTextColor(WEBAPP_Utils::active() ? 0x07E0 : 0xFFE0);
                g.setCursor(4, y);
                g.print(WEBAPP_Utils::active() ? "WiFi/WWW wl.: " + WEBAPP_Utils::ssid() + " -> 192.168.4.1"
                                               : String("WiFi/WWW wyl. - Konfiguracja > WiFi / WWW albo 3x kulka"));
                y += 10;
                if (lan.length()) {
                    g.setCursor(4, y);
                    g.print("siec domowa " + WEBAPP_Utils::homeSsid() + " -> http://" + lan);
                    y += 10;
                }
            }
        #endif
        for (uint8_t i = 0; i < d.n && y < 218; i++, y += 10) {
            const char* s = d.lines[i];
            g.setTextColor(s[0] == ' ' ? 0xBDF7 : 0xFFFF);      // wiersz z wcieciem = ciag dalszy (jasnoszary)
            g.setCursor(4, y);
            g.print(s);
        }
        g.fillRect(0, 226, 320, 14, 0x2104);
        g.setTextColor(0xBDF7);
        g.setCursor(3, 229);
        g.print(p == INFO_MAIN ? "D / kulka w prawo / stukniecie = str. 2  Q zamyka"
                               : "dowolny klawisz / kulka / stukniecie zamyka");
        if (push) TFTCANVAS_Utils::push();
    }

}

#else

namespace INFO_Screen {
    void show(Page p, bool push) { (void)p; (void)push; }
}

#endif
