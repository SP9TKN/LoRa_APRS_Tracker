/* Strony INFO (14.11, uzytkownik) - opis w include/info_screen.h. Tekst bez polskich znakow (czcionka ich nie ma),
 * do 52 znakow w wierszu (czcionka 6x8), do 20 wierszy.
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 */

#include "board_pinout.h"
#include "info_screen.h"

#if defined(HAS_TFT) && (defined(HAS_POCSAG) || defined(HAS_VOICE))

#include "tft_canvas_utils.h"

namespace INFO_Screen {

    const char* const T_MAIN[] = {             // 18.11: przepisane (Radio70 w Dodatkach), do 20 wierszy
        "KLAWISZE (tylko na ekranie glownym):",
        " ENTER / D / kulka w prawo  menu",
        " M mapa  W widmo  P POCSAG  V glos  T ISM  G GPS",
        " R Radio70 (radio FM 70 cm)   S SSTV (obrazy)",
        " K podswietlenie klawiatury   L latarka",
        " B blokada klawiatury (klodka, B zdejmuje)",
        " I ta strona (INFO pod I na kazdym ekranie)",
        "MENU 6.Dodatki: Mapa, Pocsag, Glos, Widmo, ISM,",
        " Radio70, SSTV, Informacje GPS, Analizator WiFi/BT,",
        " e-mail z pozycja, Digi, SOS, Beacon, Latarka.",
        "PISANIE: Shift + $ = znak \"=\" (komendy APRS)",
        "DOTYK: przyciski Wyslij / Menu / Wyjdz; w menu",
        " przeciagniecie = kulka, dwuklik = zatwierdz.",
        "Konfiguracja > Dotyk: wl./wyl. i kalibracja.",
        "Konfiguracja > Echo ramek WL: moje ramki",
        " powtorzone przez digi widac w dekoderze.",
        "Konfiguracja > Czas: UTC albo PL (zima/lato).",
        "Stacje > Dekoder pakietow: ostatni pakiet,",
        " komentarz czytelnie (pogoda, PHG, radio).",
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
        " C srodek na mnie   N/B nastepna/poprzednia stacja",
        " ENTER opis stacji  P wszystko o stacji (sciezka)",
        " H/J kontrast mapy slabiej/mocniej (co 5%), T tryb",
        " dzienny/nocny  K czysc moje dane (pyta)  Q wyjscie",
        "LIS: kratki zbiera miernik (WIDMO > miernik), M =",
        " mapa. Kolor = najmocniejszy sygnal w kratce, skala",
        " stala co 10 dB; zostaja, az K (pyta) je skasuje.",
        "SONDA (WIDMO > sonda > M): balon i jej lot.",
    };

    const char* const T_WIDMO[] = {
        "WIDMO: W/S znacznik  P max  Z/X zoom",
        " Y-/U+ podl. J-/K+ wysok.  V wodospad  H szczyty",
        " B pasmo  F czestotliwosc  N zakres  O od-do",
        " M miernik  C skaner  R sonda  T dekoder ISM",
        "MIERNIK (lis): kulka gora/dol = strojenie,",
        " E/R SQL nizej/wyzej  J/K tlumik  T dzwiek",
        " G krok  L/Y lis  ENTER szczyt  M mapa lisa",
        " (kratki zbiera tez bez mapy; na mapie K kasuj).",
        "SKANER: kulka kanal  SPACJA pauza  K/L SQL",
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
        " z panelu WWW (192.168.4.1/sstv); ENTER = wybierz.",
        "G galeria odebranych: W/S, ENTER = odpowiedz tym",
        " obrazem z nakladka, K kasuj (2x K).",
        "W/S kanal 12,5 kHz  F MHz  X 12,5/25 kHz  K/L SQL",
        " F, potem M = pamieci Radio70 (PMR 1-16, M1-M20)",
        "H/J glosnik  V caly ekran  C wyczysc  Q wyjscie",
        "Pasek u gory: stan, linie, tryb, sila sygnalu",
        " (zolta kreska = prog SQL) / poziom mikrofonu.",
        "Dekoder: PicoSSTV (J. P. Dawson, MIT) z trail-mate.",
    };

    struct Def { const char* title; const char* const* lines; uint8_t n; };

    const Def PAGES[] = {
        {"EKRAN GLOWNY - INFO", T_MAIN, sizeof(T_MAIN) / sizeof(T_MAIN[0])},
        {"MAPA - INFO", T_MAP, sizeof(T_MAP) / sizeof(T_MAP[0])},
        {"WIDMO - INFO", T_WIDMO, sizeof(T_WIDMO) / sizeof(T_WIDMO[0])},
        {"POCSAG - INFO", T_POCSAG, sizeof(T_POCSAG) / sizeof(T_POCSAG[0])},
        {"GLOS - INFO", T_GLOS, sizeof(T_GLOS) / sizeof(T_GLOS[0])},
        {"INFORMACJE GPS - INFO", T_GPS, sizeof(T_GPS) / sizeof(T_GPS[0])},
        {"ANALIZATOR WiFi - INFO", T_WIFI, sizeof(T_WIFI) / sizeof(T_WIFI[0])},
        {"ANALIZATOR BT - INFO", T_BT, sizeof(T_BT) / sizeof(T_BT[0])},
        {"DEKODER ISM - INFO", T_ISM, sizeof(T_ISM) / sizeof(T_ISM[0])},
        {"SSTV - INFO", T_SSTV, sizeof(T_SSTV) / sizeof(T_SSTV[0])},
    };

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
        for (uint8_t i = 0; i < d.n && y < 218; i++, y += 10) {
            const char* s = d.lines[i];
            g.setTextColor(s[0] == ' ' ? 0xBDF7 : 0xFFFF);      // wiersz z wcieciem = ciag dalszy (jasnoszary)
            g.setCursor(4, y);
            g.print(s);
        }
        g.fillRect(0, 226, 320, 14, 0x2104);
        g.setTextColor(0xBDF7);
        g.setCursor(3, 229);
        g.print("dowolny klawisz / kulka / stukniecie zamyka");
        if (push) TFTCANVAS_Utils::push();
    }

}

#else

namespace INFO_Screen {
    void show(Page p, bool push) { (void)p; (void)push; }
}

#endif
