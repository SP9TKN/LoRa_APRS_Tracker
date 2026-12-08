# Instrukcja obsługi — T-Deck Plus LoRa APRS + POCSAG + GŁOS + WIDMO + MAPA + ISM + TRASY

> Instrukcja wersji v4 z 16.11.2026, uzupełniona 30.11.2026 o rozdziały 15–21 (TRASY i KML, nawigacja, MESH, SATELITY,
> APRS 2 m, aplikacja WWW i NPR, moc LoRa i kulka). Tryby Radio70 i SSTV opisują ich strony INFO — klawisz **I**.
>
> **Wydanie z GitHuba (Releases):** plik `TDeck_Plus_SP9TKN_2026-11-30_flash_at_0x0.bin` wgrywa się tak samo jak plik
> z rozdziału 1 — od adresu 0x0. Kolejne aktualizacje: sam program `..._app_at_0x10000.bin` od adresu 0x10000.

## Wstęp

```text
LoRa APRS Tracker CA2RXU + POCSAG + GŁOS + WIDMO + SONDA + MAPA + DEKODER ISM
LILYGO T-Deck Plus (433 MHz) – wersja v4 z 16.11.2026 (tracker CA2RXU 4.0.1, main z 07.10.2026)

Zwykły tracker LoRa APRS CA2RXU działa jak dotąd. W 6.Dodatki są dodatkowe tryby (w nawiasie
skrót z ekranu głównego):
  Mapa (M)              mapa Polski bez internetu (OpenStreetMap) ze stacjami APRS, Twoim
                        śladem i Twoimi ramkami
  Pocsag (P)            pager POCSAG 512/1200/2400 bit/s – odbiór i nadawanie
  Glos (V)              wiadomości głosowe Codec2 wysyłane pakietami LoRa
  Widmo (W)             analizator widma, miernik i MAPA LISA (szukanie nadajnika), skaner
                        PMR/dPMR/70 cm/radiosond, dekoder radiosond SONDA
  Dekoder ISM (T)       czujniki temperatury, stacje pogody i piloty 433 MHz
  Informacje GPS (G)    satelity na niebie, pozycja, wysokość, prędkość
  Analizator WiFi / BT  sieci WiFi 2,4 GHz i urządzenia Bluetooth LE (też lokalizatory)
  Radio70 (R)           FM 70 cm / PMR na układzie SX1262 (odbiór i nadawanie)
  SSTV (S)              obrazy SSTV – odbiór i nadawanie
  Wyscigi (J)           gra: auta z góry na ulicach z mapy, wyścig przez radio   -> rozdz. 14
Na KAŻDYM ekranie klawisz I otwiera stronę INFO z objaśnieniami (kolory, klawisze, dotyk).

MAPA i analizatory nie zajmują radia LoRa – tracker dalej odbiera i nadaje APRS.
Radio LoRa w T-Decku jest jedno: w POCSAG, GŁOS, WIDMO i DEKODERZE ISM tracker LoRa APRS stoi
(bez beaconów i wiadomości APRS). Po włączeniu T-Deck zawsze startuje jako zwykły tracker.

NOWE 20.11:
  - WYŚCIGI: auta z góry na ulicach z mapy, trening z komputerem albo 2–4 T-Decki przez radio
    (GFSK 434,300 MHz, 10 mW), zderzenia, dźwięk silnika                         -> rozdz. 14
  - DEKODER ISM: N = częstotliwość, F = modulacja na tej częstotliwości (OOK / FSK Bresser /
    FSK Ecowitt), bez trybu mieszanego                                           -> rozdz. 9
  - WIDMO: Y / J = wykres niżej / mniejszy, U / K = wyżej / większy; skaner: R = Radio70 na
    wybranym kanale, SQL na K / L                                                -> rozdz. 8
  - „SQL” zamiast „blokada” na wszystkich ekranach; SSTV: F, potem M = pamięci Radio70
  - GŁOS nagrywa i odtwarza także po użyciu dekodera ISM (było: brak pamięci)
  - MAPA: pojedynczy krok kulki od drgań (stół, samochód) nie przesuwa mapy

NOWE W v4 (wobec v3 z 14.11):
  - JEDEN plik do wgrania, zawsze od adresu 0x0                                 -> rozdz. 1
  - DEKODER ISM: czujniki i stacje pogody 433 MHz, piloty; POGODA z wykresami   -> rozdz. 9
  - ANALIZATOR WiFi i ANALIZATOR BT (też lokalizatory AirTag i podobne)         -> rozdz. 10
  - menu główne jak w CA2RXU (1–6); Mapa, Pocsag, Glos, Widmo i nowe tryby są w 6.Dodatki;
    nowe skróty na ekranie głównym: T = Dekoder ISM, G = Informacje GPS          -> rozdz. 3
  - B = blokada klawiatury (kłódka, B zdejmuje)                                  -> rozdz. 4
  - 2.Konfiguracja -> Czas: UTC albo PL (zima/lato) – jeden zegar na wszystkich ekranach
  - MAPA: Twój ślad zielony i grubszy, stacje wyraźniejsze od mapy, u góry prędkość, kurs ze
    strzałką, godzina (PL/UTC) i data                                            -> rozdz. 5
  - panel WWW: przycisk „Ślad GPS (KML)” – przejechana trasa do Google Earth;
    tryb WWW kończy dowolny klawisz albo klik kulki                              -> rozdz. 2
  - ekran główny: prawdziwa liczba satelitów (wcześniej najwyżej 12), z GPS na stałe lokator,
    w ruchu kurs ze strzałką                                                     -> rozdz. 12
  - MAPA LISA: kratki zbiera miernik w tle, stała skala kolorów co 10 dB         -> rozdz. 8
  - 2.Konfiguracja -> „Moje ramki” nazywa się teraz „Echo ramek”
```

## 1. WGRYWANIE – JEDEN PLIK

```text
W paczce jest JEDEN plik programu. Wgrywasz tylko jego, zawsze od adresu 0x0:
    TDeck_Plus_v4_2026-11-16_wgraj_od_0x0.bin
Ma w sobie wszystko: bootloader, tablicę partycji, program i mapę. Tak samo przy pierwszym
wgraniu (po Meshtastic, programie fabrycznym) i przy aktualizacji z poprzednich wersji.

UWAGA: wgranie czyści pamięć T-Decka – konfigurację trackera (znak, profile, LoRa), ślad,
stacje, wiadomości i ustawienia trybów (POCSAG, WIDMO, dotyk, czas PL/UTC).
PRZED wgraniem zapisz konfigurację trackera: panel WWW (rozdz. 2) -> Administracja ->
Kopia zapasowa -> Pobierz (plik .json). Po wgraniu przywrócisz ją jednym przyciskiem.

PRZEZ PRZEGLĄDARKĘ (bez instalowania programów):
 1) Chrome albo Edge na komputerze:  https://espressif.github.io/esptool-js/
 2) Podłącz T-Deck kablem USB-C (kabel z danymi, nie tylko do ładowania).
 3) Baudrate 921600, „Connect”, wybierz port T-Decka (np. „USB JTAG/serial debug unit”).
    Jeśli portu nie ma albo łączenie się nie udaje: wyłącz T-Deck, przytrzymaj wciśniętą kulkę,
    włącz T-Deck i puść kulkę (tryb BOOT) – potem „Connect” jeszcze raz.
 4) JEDEN wiersz: Flash Address 0x0 i plik TDeck_Plus_v4_2026-11-16_wgraj_od_0x0.bin.
    Żadnych innych plików ani adresów.
 5) „Program” – zapis trwa 2–3 minuty (koniec: „Leaving...”).
 6) WYŁĄCZ T-Deck wyłącznikiem i WŁĄCZ ponownie. Klawiatura ma własny procesor i po wgrywaniu
    przez USB nie odpowiada aż do pełnego wyłączenia zasilania.
 7) Pamięć jest czysta, więc T-Deck startuje w trybie konfiguracji WWW (rozdz. 2): połącz się
    z jego WiFi, otwórz panel i Administracja -> Kopia zapasowa -> Przywróć (albo wpisz znak
    i ustawienia od nowa).
 Gdy wgrywanie przerwie się błędem („Write timeout”, brak odpowiedzi): wyłącz i włącz T-Deck
 i zacznij od nowa – niedokończone wgranie niczego nie psuje na stałe.
 Flasher CA2RXU (richonguzman.github.io/...web-flasher) wgrywa tylko oficjalne wydania – tej
 wersji nim nie wgrasz.

Z WIERSZA POLECEŃ (esptool), COMx = port T-Decka, całe polecenie w jednym wierszu:
  python -m esptool --chip esp32s3 --port COMx --baud 921600 write_flash 0x0 TDeck_Plus_v4_2026-11-16_wgraj_od_0x0.bin

Po czym poznać tę wersję: na ekranie startowym ostatni wiersz „CA2RXU/SP9TKN 16.11.26”.
```

## 2. PIERWSZE URUCHOMIENIE I PANEL WWW

```text
Bez konfiguracji tracker ma znak NOCALL-7 i sam startuje w trybie konfiguracji WWW (na ekranie
„KONFIG. WWW”). Połącz telefon albo komputer z WiFi „LoRaTracker-AP”, hasło 1234567890,
i otwórz w przeglądarce http://192.168.4.1 – znak, profile, częstotliwość LoRa (dla Polski
434.855), smartbeacon, wyświetlacz itd.

PANEL WWW (po polsku): z lewej działy (na telefonie same ikony):
  Beacony       Profile (znaki): znak, symbol, komentarz, Smart Beacon, status – osobno dla
                każdego profilu (w trackerze przełączasz je: Konfiguracja -> Zmień znak);
                ścieżka (PATH) i odstępy beaconów
  Stacja        e-mail (do Dodatki -> Wyślij e-mail(GPS)), stacje w pobliżu, wysokość, Winlink
  LoRa          częstotliwość (w Hz, np. 434855000), SF, CR4, BW, moc; wykrywanie zajętości (CAD)
  Łączność      Bluetooth (T-Deck ma tylko BLE), hasło WiFi AP
  Sprzęt        wyświetlacz, bateria, powiadomienia (dźwięki), sterowanie PTT
  Telemetria    czujnik BME280/BMP280/BME680/SHTC3
  Administracja kopia zapasowa (Pobierz / Przywróć), Restart, „Wyślij beacon teraz”,
                „Odebrane pakiety”
  O programie   wersja i data kompilacji
  U góry obok „Zapisz” jest przycisk „Ślad GPS (KML)” – plik z przejechaną trasą (rozdz. 5).
  Zmiany zapisuje przycisk „Zapisz” u góry – tracker zapisuje ustawienia, restartuje się
  i wraca do zwykłej pracy. Przy błędnym polu panel przechodzi do jego działu i podaje jego
  nazwę, np. „Znak (profil 2): Wypełnij to pole.”
  W trybie WWW działają też GPS i LoRa: „Wyślij beacon teraz” (beacon od razu, gdy jest pozycja
  GPS i znak inny niż NOCALL) i „Odebrane pakiety” (30 ostatnich, odświeżane co 5 s).
  Kopia konfiguracji: Pobierz = plik .json, Przywróć = wczytanie z pliku (po potwierdzeniu
  zapisuje się w trackerze). Gdy przyciski
  nic nie robią (np. okienko logowania WiFi w telefonie): „Pokaż bieżącą” wstawia konfigurację
  do pola tekstowego (skopiuj ją), „Przywróć z tekstu” wczytuje wklejoną.

PONOWNE WEJŚCIE DO KONFIGURACJI WWW (gdy znak jest już ustawiony): kliknij kulkę 3 razy szybko
-> menu „KONFIG”: kulka w dół na „Konfig. WiFi AP” i kulka w prawo (albo ENTER) – T-Deck
uruchomi się w trybie WWW. Uwaga: pierwsza pozycja tego menu, „Wylacz tracker”, wyłącza
T-Deck. Gdy przez 2 minuty nikt nie jest połączony z WiFi trackera, tryb WWW sam się kończy
(restart do zwykłej pracy).
WYJŚCIE Z TRYBU WWW bez zmian (np. wszedłeś przez pomyłkę): dowolny klawisz albo klik kulki
(po 3 s od startu trybu – podpowiedź na ekranie) – T-Deck wraca do zwykłej pracy. Wyłączenie
i włączenie też, ale przy podłączonym USB wyłącznik nie odcina zasilania – wtedy klawisz.

Dotyk działa od razu; jeśli trafia obok, skalibruj go: Konfiguracja -> Dotyk -> Kalibracja.
```

## 3. STEROWANIE – OGÓLNIE

```text
Kulka:      góra / dół / w lewo / w prawo; w menu trackera w prawo = dalej, w lewo = wstecz,
            klik = w dół (menu trackera), długo = ENTER, 2x klik = wstecz
Klawiatura: W S A D = kulka (góra, dół, w lewo, w prawo), ENTER = dalej / zatwierdź,
            Q albo Backspace = wstecz (Q działa jako „wstecz” na każdym ekranie).
            Przy wpisywaniu tekstu (wiadomości, znak, status, częstotliwość) W S A D i Q są
            zwykłymi literami.
            Cyfry i znaki: Alt + klawisz (nadruk na klawiszach). Znaku „=” nie ma na klawiszach:
            Shift + $ wpisuje „=” (potrzebne w komendach APRS), $ działa dalej sam.
            W polach częstotliwości i RIC można od razu literami: W E R S D F Z X C = 1..9,
            O = 0, M = kropka.
INFO:       klawisz I na każdym ekranie (ekran główny, MAPA, mapa lisa i sondy, WIDMO, POCSAG,
            GŁOS, DEKODER ISM, Informacje GPS, analizatory WiFi / BT) = strona z objaśnieniami
            kolorów, klawiszy i dotyku.
            Dowolny klawisz, ruch kulki albo stuknięcie zamyka INFO.
MENU:       na ekranie 5 pozycji (bez podpowiedzi na dole); w menu głównym cyfry 1..6 wybierają
            pozycję. Menu wraca samo na ekran główny po 30 s bez klawisza.

DOTYK (ekran główny, menu, POCSAG, GŁOS, WIDMO, DEKODER ISM):
  przeciągnięcie palcem w górę / w dół / w lewo / w prawo = jeden ruch kulki w tę stronę
      (w menu: góra/dół = pozycja, w lewo = wstecz, w prawo = dalej; na ekranie głównym
      w prawo = menu)
  dwuklik (dwa szybkie stuknięcia) = zatwierdź (jak kulka w prawo / ENTER)
  pojedyncze stuknięcie w menu nic nie robi (żeby nie zmieniać niczego przypadkiem)
  przyciski na dole ekranu głównego i menu: Wyślij (beacon), Menu, Wyjdź (z menu)
  stuknięcie budzi wygaszony ekran (tryb ECO), zamyka okienko odebranej wiadomości i gasi latarkę
Konfiguracja -> Dotyk -> Dotyk bez mapy (WL/WYL, domyślnie WL): wyłącza dotyk na ekranie
  głównym, w menu i w modułach. MAPA (też mapa lisa i sondy) ma dotyk zawsze, latarkę
  stuknięcie gasi zawsze.
Konfiguracja -> Dotyk -> Kalibracja: stuknij środki dwóch celowników (Q przerywa); wynik
  zostaje w pamięci.
Ekran dotykowy rozpoznaje kilka palców – dwa palce działają na mapach (zoom, rozdz. 5).

SKRÓTY NA EKRANIE GŁÓWNYM TRACKERA (tylko tam):
  M = MAPA     P = POCSAG     V = GŁOS     W = WIDMO     T = DEKODER ISM
  R = Radio70     S = SSTV     J = WYŚCIGI (rozdz. 14)
  G = Informacje GPS     I = INFO     B = blokada klawiatury (rozdz. 4)
  K = podświetlenie klawiatury     L = latarka (rozdz. 4)
  D, ENTER albo kulka w prawo = menu
WIADOMOŚCI (1.Wiadomości -> Napisz): po wpisaniu znaku adresata dalej przechodzi ENTER albo
  kulka w prawo; potem treść i ENTER = wyślij.

Na dolnym pasku każdego ekranu jest legenda klawiszy. Komunikat po naciśnięciu klawisza
znika po 3 s i wraca legenda.
```

## 4. PODŚWIETLENIE KLAWIATURY, LATARKA I BLOKADA

```text
Menu: 2.Konfiguracja -> Ekran:
  Tryb ECO      wygaszanie ekranu głównego (zapamiętywany)
  Jasność       jasność ekranu
  Podsw.klaw.   Wył / Mała / Średnia / Max – jasność podświetlenia klawiszy
  Czas podsw.   1 s / 3 s / 5 s / 10 s / Zawsze – jak długo świeci po ostatnim klawiszu
                (Zawsze = cały czas, gdy włączony ekran)
Podświetlenie gaśnie i wraca razem z ekranem.

Klawisz K (na ekranie głównym): pierwsze K włącza na stałe tryb „świeci 3 s po każdym
klawiszu”, drugie K wyłącza podświetlenie na stałe. Ustawienie zostaje po wyłączeniu.
Wymaga oprogramowania klawiatury LilyGO z grudnia 2024 albo nowszego. Na starszych
klawiaturach podświetlenie nie zadziała (reszta programu tak).

LATARKA: 6.Dodatki -> Latarka albo klawisz L na ekranie głównym – cały ekran biały na pełnej
jasności. Dowolny klawisz, ruch kulki albo stuknięcie gasi latarkę (i nic więcej nie robi).
T-Deck nie ma diody latarki; diody z panelu WWW (Sprzęt -> Powiadomienia: dioda nadawania,
dioda wiadomości, latarka na pinie) są na T-Decku wyłączone, bo ich domyślne piny zajmują
radio, kulka i mikrofon. Dźwięki trackera idą przez głośnik T-Decka (piny brzęczyka z panelu
nie mają znaczenia); włączasz je w 2.Konfiguracja -> Dźwięk albo w panelu WWW.

BLOKADA KLAWIATURY: klawisz B na ekranie głównym – żółta kłódka przy symbolu. Blokuje klawisze,
kulkę i dotyk (np. w kieszeni). B (też Shift+B) zdejmuje blokadę na każdym ekranie. Naciśnięty
zablokowany klawisz = kłódka na chwilę czerwona.
```

## 5. MAPA (6.Dodatki -> Mapa albo M)

```text
Mapa wektorowa zapisana w T-Decku (bez internetu): Polska z pasem przygranicznym
(48,5–55,5°N, 13,5–25,5°E) – drogi główne, koleje, rzeki, jeziora, granice, miejscowości.
Dane: (c) OpenStreetMap contributors, licencja ODbL.
Tracker pracuje dalej (odbiera i nadaje APRS), mapa tylko rysuje ekran.
Mapa otwiera się na Twojej pozycji z GPS (bez pozycji: ostatnia znana, potem ostatni punkt
Twojego śladu, a gdy go nie ma – ostatni widok). Skala zostaje taka, jak ostatnio.

PASEK U GÓRY: z lewej liczba stacji i Twoja pozycja; z prawej prędkość (km/h), kurs w stopniach
  ze strzałką (tylko w ruchu, powyżej 3 km/h), godzina z oznaczeniem PL albo UTC
  (2.Konfiguracja -> Czas) i pod nią data. Bez GPS w miejscu liczb są kreski.

DROGI LOKALNE – pojawiają się przy przybliżaniu:
  od 130 m/piksel  drogi powiatowe w całej Polsce (jasnoszare)
  od  16 m/piksel  województwo śląskie: ulice i drogi gminne (szare), drogi polne i leśne
                   (brązowe, kreskowane), chodniki
  od   8 m/piksel  województwo śląskie: ścieżki i drogi rowerowe (kropkowane)

STACJE: pozycje odebrane przez LoRa (do 100 stacji, każda z 12 ostatnimi pozycjami):
  zielona = odebrana bezpośrednio, żółta = przez digipeater, szara = cisza ponad 30 min.
  Stacje i ich znaki mają czarną obwódkę, a drogi i nazwy miejscowości są lekko przygaszone –
  stacje wyraźnie odcinają się od mapy.
  Stacja znika godzinę po swojej ostatniej ramce (jak na aprs.fi).
  Lista przetrwa wyłączenie T-Decka. Wiek stacji liczy się z zegara GPS, a gdy go nie ma –
  z czasu pracy T-Decka (czas wyłączenia się wtedy nie liczy). Lista zapisuje się co 5 min
  i od razu przy wyłączeniu z menu (2.Konfiguracja -> Wyłącz) albo restarcie; po wyłączeniu
  wyłącznikiem może brakować zmian z ostatnich 5 minut.
  Twoja pozycja (z GPS) = krzyżyk w kółku, w ruchu kreska kursu.

MÓJ ŚLAD I MOJE RAMKI – zostają (też po wyłączeniu), aż je wyczyścisz klawiszem K:
  zielona linia z czarną obwódką (przy oddaleniu grubsza) = którędy szedłeś (punkt co 10 m
    z GPS, do 10 000 ostatnich punktów,
    zbierany we wszystkich trybach, także przy szukaniu lisa). Przerwa w GPS dłuższa niż
    1 km (budynek, jazda bez pozycji) nie jest łączona kreską.
  kropki na śladzie = miejsca, w których wyszła Twoja ramka z pozycją (beacon):
    zielona = tracker usłyszał jej powtórzenie przez digipeater (echo) – ktoś Cię odebrał,
    biała   = bez echa.
  Stuknięcie w kropkę: godzina nadania, ile temu i znak digipeatera, który ją powtórzył
  (przy kilku powtórzeniach „(x2)” itd.).
EKSPORT ŚLADU (KML): panel WWW (rozdz. 2) -> przycisk „Ślad GPS (KML)” u góry pobiera plik
  slad_gps.kml z przejechaną trasą (bez kropek nadań). Otwiera się w Google Earth, w Mapach
  Google (Moje mapy -> Importuj) i w innych programach map. Przerwa w GPS dłuższa niż 1 km
  dzieli trasę na odcinki.

KLAWISZE:
  Z / X            Z = oddal, X = przybliż (od 0,5 m do 4 km na piksel; podziałka w lewym
                   dolnym rogu)
  kulka / W S A D  przesuwanie mapy
  C                środek na mojej pozycji i śledzenie (napis „sledze” na dole)
  N / B            następna / poprzednia stacja (od najświeższej) z opisem
  ENTER            opis stacji najbliżej środka / schowaj opis
  K                czyść mój ślad i moje ramki – pytanie na czerwonym pasku:
                   ENTER = tak, Backspace (albo inny klawisz / stuknięcie) = nie.
                   Inne stacje nie są kasowane (znikają same po godzinie).
  I                INFO (objaśnienia)
  Q / Backspace    wyjście (też: przytrzymanie kulki)
DOTYK (mapa ma dotyk zawsze, także przy wyłączonym „Dotyk bez mapy”):
  stuknięcie w stację (kropkę albo jej znak) albo w kropkę Twojej ramki = opis u góry
  stuknięcie w pasek u góry                    = schowaj opis
  przeciąganie jednym palcem                   = przesuwanie mapy
  dwa palce: rozciąganie = przybliż, ściskanie = oddal (jak na mapach w telefonie);
    w trakcie obraz skaluje się na bieżąco, po puszczeniu palców mapa rysuje się od nowa
    w tej skali, a miejsce spod palców zostaje pod palcami

OPIS STACJI (2 wiersze u góry):
  1. znak, odległość, azymut i kierunek (np. „389 m az 162 S”), RSSI, ile temu
  2. „bezp.:” (bezpośrednio) albo „digi ZNAK:” (przez digipeater) i opis stacji – CZYTELNIE:
     - stacja pogodowa, np. „25.0C 50% 990hPa SW 6km/h por.8 opad 3.0mm/h”: temperatura °C,
       wilgotność, ciśnienie, wiatr (kierunek, km/h, porywy), opad (mm na godzinę / dobę);
       pogoda z ramek bez pozycji dopisuje się do stacji, która już jest na mapie
     - kurs i prędkość: „jedzie SE 83km/h”;  wysokość: „wys.250m” (z /A= w stopach)
     - PHG: „25W ant.6m 3dB” (moc, wysokość anteny, zysk);  RNG: „zasieg 80km”
     - radio Mic-E zamiast kodu, np. „(FT5D)”, „(FTM-400)”, „(TM-D710)”, „(TH-D74)”
     - telemetria base91 („|...|”) i rozszerzenie dokładności DAO („!w..!”) są ukryte
  Przy stacji odebranej przez digipeater RSSI dotyczy sygnału digipeatera, nie samej stacji.
  Bez własnej pozycji GPS zamiast odległości jest „(bez GPS)”.
```

## 6. POCSAG (6.Dodatki -> Pocsag albo P)

```text
GPS nie jest potrzebny – daje tylko godzinę przy wiadomościach („--:--” bez GPS).
Wyjście do LoRa APRS: Q albo X (z listy).

LISTA WIADOMOŚCI (najnowsza u góry, do 50, zostają po restarcie)
  nagłówek: godzina, RIC, funkcja, RSSI; MOJ = na mój RIC, GRP = grupowa, ! = błędy,
            >RIC ... NADANA = wysłana z T-Decka, * = nieprzeczytana,
            100>102 = od nadawcy 100 do 102 (z podpisu „(100) ...” albo „100: ...”)
  Nowa wiadomość nie przestawia oglądanej; u góry „nowe N”, na dole „Wyżej nowe: N”.
  kulka góra / dół   wybór (klik kulki = w dół)
  SPACJA             do najnowszej
  ENTER / w prawo    otwórz zaznaczoną
  N                  nowa wiadomość
  O albo #           odpowiedz na zaznaczoną
  C                  częstotliwość (MHz z kropką, np. 439.9875; skrót PMR: P1..P16)
  B                  prędkość 512 / 1200 / 2400 bit/s
  U                  ustawienia
  I                  INFO
  Q / X              wyjście do LoRa APRS (kulka w lewo na liście celowo nic nie robi)
SZCZEGÓŁY: pełna treść (długa: ENTER = następna strona), góra/dół = nowsza/starsza,
  T = drugi odczyt (tekst <-> cyfry), O = odpowiedz, K = usuń, Q / A / kulka w lewo = lista.
Dotyk: przeciąganie = kulka, dwuklik = otwórz (rozdz. 3).

NOWA WIADOMOŚĆ
  1) RIC (G albo # = do wszystkich, K = funkcja 0-3, T = tekst/cyfry), ENTER = dalej
  2) treść, ENTER = nadaj. Licznik „zostało N”: nadanie ma najwyżej 3 paczki POCSAG
     (tekst ok. 90–130 znaków). Odbiór dłuższych wiadomości z innych nadajników działa.
     Znak „=”: Shift + $.
USTAWIENIA (U): częstotliwość, bit/s, mój RIC (podświetlanie MOJ, alarm, podpis), RIC grupowy,
  filtr odbioru, podpis, domyślny typ i funkcja, moc nadawania, polaryzacja (AUTO/NORM/ODWR),
  pasmo odbiornika, korekta częstotliwości w Hz, dźwięk przy wiadomości, czas PL/UTC,
  kasowanie historii, wyjście do APRS.

Nadawanie na kanale cudzego systemu (np. pager zakładowy) zakłóca go – do prób używaj
własnej częstotliwości i własnych RIC.
```

## 7. GŁOS – wiadomości głosowe (6.Dodatki -> Glos albo V)

```text
Nagranie jest kodowane Codec2 i wysyłane kilkoma pakietami LoRa (częściami). Odbiorca składa
części i może odsłuchać. W trybie GŁOS tracker nie wysyła beaconów (GPS tylko do zegara).

CZERWONY PASEK U GÓRY: kodek i trasa, np. „digi 434.855” albo „bezp.435.000”.
  T przełącza:  przez digipeater na częstotliwości LoRa APRS  <->  bezpośrednio na własnej
  częstotliwości (ustawianej w Ustawieniach). Obie stacje muszą mieć tę samą częstotliwość
  i te same ustawienia LoRa.

LISTA (najnowsza u góry, do 12 wiadomości):
  wiersz 1: nadawca > adresat („> adresat” = moja nadana)
  wiersz 2: godzina, długość, części odebrane/wszystkie, kodek, RSSI albo „nadana”, NOWA,
            jak przyszła: „bezp.” = bezpośrednio, „digi ZNAK” = przez digipeater ZNAK,
            „bezp+digi ZNAK” = obie drogi; przy mojej nadanej „powt. ZNAK” = powtórzył digi
  R                 nagraj do wszystkich (ENTER = wyślij, A / kulka w lewo = anuluj)
  przytrzymaj kulkę nagrywanie, puść kulkę = wyślij
  N                 nagraj do znaku (wpisz znak, ENTER)
  ENTER / w prawo   odsłuchaj zaznaczoną (dowolny klawisz zatrzymuje)
  P                 ponów wysyłanie zaznaczonej SWOJEJ wiadomości (to samo nagranie, bieżąca trasa)
  K                 usuń zaznaczoną (K dwa razy)
  T                 trasa / częstotliwość
  U                 ustawienia
  I                 INFO
  Q / X             wyjście
Dotyk: przeciąganie = kulka, dwuklik = dalej (rozdz. 3).
EKRAN NAGRYWANIA: „MOW TERAZ” i odliczanie sekund do końca limitu (ostatnie 3 s na czerwono).
  Mów blisko T-Decka. Pierwsze 0,24 s nagrania jest wyciszone (start przetwornika mikrofonu).

USTAWIENIA (U):
  Kodek       700C / 1300 / 1600 / 2400 / 3200 bit/s – 700C = najmniej pakietów (zalecany),
              wyższe = lepszy dźwięk, ale więcej i dłuższych pakietów
  Trasa       przez digi / bezpośrednio
  Częstotl.   jak LoRa APRS albo własna;  „Wpisz własną częstotl.” – MHz
  LoRa wł.    jak tracker albo SF7 125/250/500 kHz (tylko na własnej częstotliwości:
              szybciej, mniejszy zasięg; obie stacje tak samo)
  Maks.       najdłuższe nagranie 10 / 20 / 30 s
  Głośność    1–10 (głośność mowy jest wyrównywana automatycznie)
  Mikrofon    czułość 1–5;   Mikrofony: oba (zalecane) / tylko MIC1
  Kor. 700C   korektor kodera 700C (domyślnie wyłączony)
  Postf.700C  postfiltr dekodera 700C (wyrazistość głosu)
  Brzm.700C   zwykłe / miękkie (mniej „brzęczenia” w górnym paśmie; tylko przy odsłuchu)
  Odbiór      moje + do wszystkich / wszystkie
  Test: nagraj i porównaj  – krótkie nagranie odegrane kolejno: bez kodeka, 700C, 700C miękkie,
              1300, 2400, 3200 (długość testu zależy od wolnej pamięci, ok. 1–5 s)
  Test głośnika (ton), Kasuj wszystkie (ENTER dwa razy)

TRASA PRZEZ DIGIPEATER: ścieżka WIDE1-1,RFONLY – jeden skok. Pierwszy digipeater, który
usłyszy, powtarza część raz; RFONLY nie pozwala iGate’om wysłać jej do internetu. Nadajnik po
każdej części czeka na echo z digi. Głos zajmuje wspólny kanał APRS kilka razy dłużej niż
zwykły pakiet – przez digi wysyłaj krótko i z umiarem, do dłuższych rozmów używaj własnej
częstotliwości (bezpośrednio).
```

## 8. WIDMO (6.Dodatki -> Widmo albo W)

```text
Wszędzie:  Q, A albo kulka w lewo = wróć (z widma = wyjście do trackera)
           I = INFO (też „?”)
           B = szerokość pasma odbiornika: 4,8 / 5,8 / 7,3 / 9,7 / 11,7 / 19,5 / 23,4 / 29,3 /
               46,9 / 93,8 kHz (tylko takie ma radio SX1262; wąskie = wolniejsze przemiatanie)
           Dotyk: przeciąganie = kulka, dwuklik = dalej (rozdz. 3); na mapie lisa i sondy
           dotyk jak na MAPIE (palce, zoom).
Ustawienia WIDMO (zakres, pasmo, skala, dźwięk, blokady, lisy...) są zapamiętywane przy wyjściu.

WIDMO (ekran główny): wykres poziomu w czasie przemiatania, pod nim wodospad (historia).
  W / S (kulka góra/dół)  znacznik w górę / w dół częstotliwości; przy znaczniku kropkowane
                          kreski = szerokość pasma odbiornika (widać po przybliżeniu)
  P         znacznik na najsilniejszy sygnał
  Z / X     Z = oddal, X = przybliż (szerokość zakresu w nagłówku; oddala aż do 150–960 MHz)
  Y / U     wykres niżej / wyżej (podłoga skali w górę / w dół co 5 dB)
  J / K     wykres mniejszy / większy (wysokość skali w dB większa / mniejsza, 20–120 dB)
  N         zakres: 70 cm (430–440) / 446 (PMR) / Sondy (400–406,5) / własny
  O         własny zakres od–do (150–960 MHz): wpisz OD, ENTER, DO, ENTER
  H         trzymanie szczytów (czerwone kreski) wł./wył.
  V         wodospad wł./wył.
  M, ENTER albo w prawo   miernik na częstotliwości znacznika
  R         SONDA – dekoder radiosond na częstotliwości znacznika
  C         skaner
  F         wpisz częstotliwość (od razu miernik)
  T         DEKODER ISM (rozdz. 9)

MIERNIK / LIS: duży odczyt w dBm, skala S (UKF: S9 = –93 dBm, 6 dB na stopień), pasek,
  historia 15 s. Wskazanie jest wygładzone (w górę ok. 0,1 s, w dół ok. 0,3 s).
  Kolory odczytu, paska i historii (stałe progi):
    niebieski: –110 dBm i słabiej, zielony: –110 do –90, żółty: –90 do –70, czerwony: powyżej –70
  W / S (góra/dół)  strojenie;  G = krok strojenia 1 / 5 / 12,5 / 25 kHz
  E / R     SQL niżej / wyżej: o ile dB ponad szum zaczyna grać dźwięk (szum mierzony
            automatycznie)
  T         dźwięk: BIP (pika tym szybciej, im silniejszy sygnał) / TON (wyższy = silniejszy,
            skokami co 3 dB) / wyłączony
  J / K     ATT – tłumik: mniej / więcej (15 kroków), O = ATT wyłączony.
            SX1262 nie ma tłumika – ATT odstraja się od sygnału o krotność pasma, a filtr
            odbiornika tłumi tym mocniej, im dalej. Ile dB faktycznie tłumi, miernik mierzy
            sam co 1,5 s, gdy sygnał jest (napis „ATT n (+X k) ~Y dB”). Z bliska zwiększaj ATT,
            żeby wskazanie było w środku skali, i obracaj antenę.
  Z         tryb względny: bieżący poziom = 0 dB, potem +/– dB (do namiaru); Z = z powrotem dBm
  Y / L     Y zapisuje bieżącą częstotliwość jako „lisa” (3 pamięci), L przełącza zapisane
  M         MAPA LISA (niżej)
  ENTER     zeruj szczyt i historię
  F         wpisz częstotliwość

MAPA LISA (w mierniku M): mapa jak w rozdz. 5, na niej kolorowe kratki siły sygnału lisa.
  Potrzebna pozycja GPS (bez niej: „brak GPS: pomiary nie sa zapisywane”).
  Co sekundę, gdy lis nadaje (sygnał ponad blokadą miernika), najmocniejszy odczyt z tej
  sekundy trafia do kratki ok. 11 x 11 m w miejscu, gdzie jesteś. Kratka pamięta swój
  najmocniejszy odczyt. Miejsca, gdzie lisa nie było słychać, zostają bez koloru.
  KOLORY – stała skala co 10 dB (9 kolorów): fioletowy poniżej –110 dBm, niebieski,
  jasnoniebieski, błękitny, zielony, żółtozielony, żółty, pomarańczowy, czerwony od –40 dBm.
  Kolor kratki zależy tylko od jej odczytu – nie zmienia się przy nowych pomiarach.
  Biały romb = najmocniejsze miejsce.
  Kratki zbiera miernik także bez otwartej mapy (w mierniku napis „kratki lisa: N”).
  Pasek u góry: częstotliwość, poziom teraz, blokada; najmocniejszy odczyt, odległość i azymut
  do niego, liczba kratek.
  Miernik pracuje dalej (blokada, ATT, dźwięk). Przy włączonym ATT do mapy idzie poziom
  z dodanym zmierzonym tłumieniem (dopiero gdy tłumienie jest zmierzone).
  Klawisze i dotyk jak na MAPIE: kulka, W S A D, Z/X, palce (przesuwanie, zoom dwoma palcami),
  C, I = INFO; Q = powrót do miernika.
  K = skasuj kratki (nowe polowanie) – pytanie na czerwonym pasku: ENTER = tak, inny klawisz
  = nie.
  Polowanie jest zapisywane w T-Decku (co 10 s i przy wyjściu) i wraca po wyłączeniu
  i włączeniu (najwyżej 20 000 kratek). Zmiana częstotliwości nie kasuje kratek – nowe polowanie
  zaczynasz klawiszem K. Przez pierwsze 3 s po wejściu nic nie jest zapisywane (miernik ustala
  szum). Po skasowaniu kratek miernik od razu zbiera dalej.
  Antena T-Decka jest dookólna i odczyt skacze o kilka dB (odbicia, ciało) – mapa robi się
  czytelna, gdy obejdziesz lisa z kilku stron.

SKANER (C): N zmienia listę
  PMR446 (16 kanałów) i dPMR446 (32 kanały): zatrzymuje się na aktywnym kanale i po 2 s ciszy
    skanuje dalej. Góra/dół = wybór kanału (włącza pauzę), SPACJA = pauza / dalej,
    Z = pomiń kanał, K / L = SQL niżej / wyżej (E też niżej), w prawo / ENTER = miernik na kanale,
    R = Radio70 na wybranym / aktywnym kanale (odsłuch).
  70 cm i Sondy: przemiatanie i lista sygnałów ponad SQL (częstotliwość, dBm, ile temu);
    góra/dół = wybór, K / L = SQL, w prawo / ENTER = miernik na wybranym, R = Radio70 (70 cm),
    G = SONDA (dekoder RS41/M20/M10/DFM) na wybranym sygnale.
  Skaner sam nie odtwarza dźwięku – R przełącza do Radio70 na wybraną transmisję.

SONDA – dekoder radiosond: RS41, M20, M10/M10+, DFM-09/17 (nad Polską latają głównie RS41
  i M20). Wejście: w widmie znacznik na sygnale sondy i R (częstotliwość zaokrąglona do 10 kHz),
  albo ze skanera z listy Sondy (G).
  Ekran: typ i numer seryjny, numer ramki, bateria, satelity, czas UTC, pozycja, wysokość,
  wznoszenie / opadanie, prędkość i kurs; z własnym GPS także odległość, azymut i elewacja.
  Ostatnia pozycja sondy jest zapamiętywana (co 60 s i przy wyjściu).
  Typ i polaryzację program szuka sam (co 2,5 s kolejny wariant); po dobrej ramce zostaje,
  po minucie bez danych szuka od nowa.
  góra / dół   kanał ±10 kHz (inna sonda – dane od nowa)
  J / K        dostrojenie co 0,5 kHz;   G = dostrojenie automatyczne (do ±5 kHz);  O = zero
  B            pasmo odbiornika (osobne dla każdego typu)
  T            typ: wszystkie po kolei / RS41 / M20 / M10 / DFM
  N            szukaj typu i polaryzacji od nowa
  F            wpisz częstotliwość
  M            MAPA SONDY (niżej)
  w prawo      miernik (lis) na tej częstotliwości (sonda na ziemi nadaje dalej)
  C            skaner;   Q / A / kulka w lewo = wróć
  MAPA SONDY (M): mapa jak w rozdz. 5 z niebieskim śladem lotu i balonem w ostatniej pozycji;
    po wejściu na ekranie są sonda i Ty (gdy jest GPS). U góry: typ, numer, wysokość,
    wznoszenie, odległość, azymut, elewacja i wiek pozycji. ENTER = śledź sondę, C = śledź
    mnie, Q = powrót do SONDY; palce, Z/X, I jak na MAPIE (K czyści tu Twój ślad i ramki, jak
    na zwykłej mapie). Ślad zbiera się też przy otwartym ekranie SONDA; inna sonda albo
    kanał = ślad od nowa. Bez odbioru mapa pokazuje ostatnią zapisaną pozycję sondy.
  Nie są obsługiwane: RS92 i iMet (inny format / modulacja). Dekoder jest nowy – jeśli sonda
  się nie dekoduje, zapisz typ, częstotliwość i godzinę.
```

## 9. DEKODER ISM (6.Dodatki -> Dekoder ISM albo T)

```text
Odbiór czujników temperatury i wilgotności, stacji pogody i pilotów na 433 MHz (modulacja OOK)
– dekodery z projektu rtl_433. Radio SX1262 nie ma OOK: program co ok. 8 µs odczytuje siłę
sygnału i z niej składa impulsy. Tracker LoRa APRS w tym czasie stoi (jedno radio).

LISTA (od ostatnio słyszanego, do 150 urządzeń): model, id, kanał, wartości (np. „2.9C 19%”),
  ile razy, MHz, dBm, ile temu. U góry szum, próg, liczniki (sygnały, rozpoznane, nieznane,
  zakłócenia), godzina z PL/UTC i data. Przy dłuższej liście pasek przewijania z prawej.
  W / S (kulka góra/dół)  wybór
  ENTER                   szczegóły (wszystkie pola z czujnika)
  P                       POGODA: kafelki temperatury i wilgotności, wiatr / opad / ciśnienie,
                          wykres; W / S = inny czujnik
  N                       częstotliwość: 433,92 / 433,42 / 868,3 / 315 MHz (dla każdej modulacji)
  F                       modulacja na tej częstotliwości: OOK (dekodery rtl_433) /
                          FSK Bresser 7w1 / FSK Ecowitt (Fine Offset)
  B                       pasmo odbiornika (OOK)
  E / R                   próg niżej / wyżej (dB ponad szum, OOK)
  C                       SKAN 433,05–434,79 MHz: 5 okien po 467 kHz, 433,92 przez większość
                          czasu, suwak na dole pokazuje skan; C ponownie = bez skanu (tylko OOK)
  K                       kasuje WSZYSTKO (lista, wykresy) – pytanie: ENTER = tak
  I                       INFO;   Q = wyjście do trackera
  Dotyk: przeciąganie = kulka, dwuklik = ENTER (rozdz. 2).
Na liście: „Kod-PWM/PPM” = równy kod bez dekodera (pilot, brama), „? ...” = nieznany sygnał
  (impulsy, czas), „zakł.” = zakłócenia (impulsy bez ładu – nie idą do dekoderów).
PAMIĘĆ: lista i wykresy zostają po wyłączeniu; urządzenie znika 24 h po ostatnim odbiorze.
Najwięcej czujników nadaje na 433,92 MHz. Dekoder łapie mniej niż odbiornik SDR (rozdz. 13).
```

## 10. ANALIZATOR WiFi I ANALIZATOR BT (6.Dodatki)

```text
Tracker LoRa APRS pracuje dalej (WiFi i Bluetooth to osobne radio). Q / kulka w lewo = wstecz,
I = INFO.

ANALIZATOR WiFi (tylko 2,4 GHz – T-Deck nie ma 5 GHz):
  LISTA sieci od najsilniejszej (skan co ok. 2 s): kanał, dBm, zabezpieczenie (otw./WPA2/WPA3),
    standard 802.11 b/g/n; szare = nie słychać od kilku sekund.
  ENTER / kulka w prawo  MIERNIK wybranej sieci: dBm, wykres 30 s, dźwięk T (BIP / TON / wył.);
                         W / S = inna sieć (szukanie routera, sprawdzanie zasięgu)
  K                      KANAŁY: wykres jak w telefonie i najmniej zajęty kanał
  O                      RUCH: ramki/s na kanałach 1–13 i alarm przy ataku rozłączającym
  P                      TEST połączenia: hasło z klawiatury (zapamiętane po udanym połączeniu),
                         czas łączenia, IP, ping bramy, DNS, internet, prędkość, potem zasięg

ANALIZATOR BT (tylko Bluetooth LE – klasycznego BT, np. starszych słuchawek, T-Deck nie widzi):
  LISTA urządzeń od najsilniejszego: nazwa albo typ, producent, dBm, ile temu;
    P = przyjmuje połączenia, L = lokalizator.
  ENTER                  SZCZEGÓŁY + MIERNIK: adres, producent, usługi, moc, dBm z wykresem
                         i dźwiękiem T – szukanie zgubionej rzeczy
  L                      LOKALIZATORY (AirTag i inne Find My, SmartTag, Tile, Chipolo, Google):
                         ALARM, gdy jeden jedzie z Tobą ponad 10 min i 500 m (potrzebny GPS;
                         działa tylko przy otwartym Analizatorze BT)
  P                      POŁĄCZ: usługi, producent, model, firmware, bateria (gdy urządzenie
                         pozwala bez parowania)
  Adres „losowy zmienny” = urządzenie zmienia go co kilka–kilkanaście minut (prywatność).
Nie łącz się z cudzymi sieciami ani urządzeniami bez zgody właściciela.
```

## 11. INFORMACJE GPS I ODBIORNIK GPS (6.Dodatki -> Informacje GPS albo G)

```text
Ekran na wzór ekranu GPS w Icom IC-7100:
  NIEBO (po lewej): okręgi = 0 / 30 / 60° nad horyzontem, N u góry. Satelita = litera systemu
    i numer: G GPS, R GLONASS, E Galileo, C BeiDou, S SBAS (EGNOS).
    Pełne kółko = satelita użyty do pozycji, puste = tylko widoczny.
    Kolor = sygnał: zielony mocny, żółtozielony, żółty średni, pomarańczowy słaby,
    szary bez sygnału. Bez satelitów: „szukam satelitow”.
  PO PRAWEJ: SAT użyte/widoczne, fix 2D/3D i HDOP (im mniej, tym dokładniej), wysokość n.p.m.,
    pozycja w stopniach, minutach i sekundach oraz dziesiętnie, lokator QTH, prędkość i kurs
    (gdy jest fix; „stoje” przy prędkości poniżej 2 km/h), stan bazy satelitów („baza:”).
  U góry czas PL albo UTC (2.Konfiguracja -> Czas; gdy GPS poda datę). Bez fixu: „brak fixa”
  (albo „brak fixa (ostatnia)”
    i ostatnia pozycja na szaro).
  Q / A / kulka w lewo / przeciągnięcie w lewo / 2x klik kulki = powrót (do Dodatków, a po
  skrócie G na ekran główny); I = INFO.

ODBIORNIK GPS (u-blox w T-Decku Plus) – program przy każdym starcie:
  - włącza odbiór GPS + Galileo + GLONASS + BeiDou + EGNOS naraz (więcej satelitów = szybszy
    i pewniejszy fix, zwłaszcza między budynkami). Gdyby odbiornik tego nie przyjął, zostaje
    GPS + Galileo + BeiDou + EGNOS.
  - zapisuje bazę satelitów (almanach i efemerydy) w T-Decku: 5 min po pierwszym fixie, potem
    co 30 min i przy wyłączeniu z menu (2.Konfiguracja -> Wyłącz) albo restarcie; przy
    włączeniu oddaje ją odbiornikowi razem z ostatnią pozycją – po ponownym włączeniu
    w ciągu kilku godzin fix jest szybszy.
  Stan bazy na dole ekranu Informacje GPS: „baza: brak” (jeszcze nie zapisana),
  „baza: zapisana hh:mm UTC”, „baza: wczytana (N)” (po starcie z zapisanej bazy).
  W domu bez satelitów odbiornik nie ma czego zapisać – baza powstaje dopiero na zewnątrz.
  Moduły GPS bez protokołu UBX (inne niż u-blox) te ustawienia ignorują – działa jak dotąd.
GPS nie jest usypiany przez program (chyba że w panelu WWW, dział Beacony, włączysz w profilu
„Tryb ECO GPS”).
```

## 12. ZMIANY W TRACKERZE CA2RXU

```text
 - Interfejs po polsku; menu główne jak w CA2RXU: 1.Wiadomości, 2.Konfiguracja, 3.Raporty,
     4.Stacje, 5.Winlink/Poczta, 6.Dodatki; na ekranie głównym m.in. „CZEKAM NA GPS”,
     „OSTATNI Rx”, „Bateria”. Polskie litery są pisane bez ogonków (czcionka ich nie ma).
 - Ramki APRS idą na adres (TOCALL) APZTKN zamiast APLRT1 – pula eksperymentalna, żeby statystyki
     urządzeń w sieci APRS nie liczyły przeróbki jako oryginalnego trackera CA2RXU.
 - Ekran główny: liczba satelitów ze wszystkich systemów (wcześniej najwyżej 12; znak za nią
     + / - / X = dokładność HDOP); z GPS w trzecim wierszu na stałe lokator i profil LoRa
     (współrzędne są wyżej); w ruchu kurs w stopniach ze strzałką.
 - Ekran startowy: ostatni wiersz „CA2RXU/SP9TKN dd.mm.rr” (data kompilacji).
 - 2.Konfiguracja (11 pozycji): Zmień znak, Zmień częstotliwość, Ekran, Bluetooth, Status,
     Dźwięk, Restart, Wyłącz, Dotyk, Echo ramek, Czas.
 - 2.Konfiguracja -> Czas: UTC albo PL (czas zimowy / letni liczony sam) – jeden zegar dla
     ekranu głównego, mapy, WIDMA, POCSAG, SONDY, Informacji GPS i dekodera ISM.
 - 2.Konfiguracja -> Echo ramek (WL/WYL, ENTER przełącza): WL = Twoja ramka powtórzona przez
     digipeater pokazuje się w dekoderze pakietów (ze ścieżką – widać, kto Cię powtórzył)
     i jako „OSTATNI Rx” na ekranie głównym; WYL (domyślnie) = pomijana jak w CA2RXU, dekoder
     pokazuje ostatni obcy pakiet. Kolor kropek Twoich ramek na mapie działa zawsze.
 - 2.Konfiguracja -> Dotyk: Dotyk bez mapy (WL/WYL), Kalibracja (rozdz. 3).
 - 2.Konfiguracja -> Dźwięk: dźwięki trackera przez głośnik T-Decka: Dźwięki, Przy nadaniu,
     Wiadomość, Nowa stacja, Słaba bateria, Przy starcie (ENTER = WL/WYL).
 - 2.Konfiguracja -> Status: Napisz (do 62 znaków; ENTER = zapisz i nadaj) i Wyślij teraz.
 - 2.Konfiguracja -> Bluetooth: zmiana WL/WYL zapisuje ustawienie i restartuje T-Deck
     (Bluetooth uruchamia się tylko przy starcie).
 - 2.Konfiguracja -> Ekran: Tryb ECO (zapamiętywany), Jasność, Podsw.klaw., Czas podsw.
 - 4.Stacje -> Dekoder pakietów (ostatni odebrany pakiet): w nagłówku znak, symbol i RSSI/SNR;
     pozycja: GPS, wysokość / prędkość / kurs, odległość i azymut od Ciebie, ścieżka (PATH)
     i czytelny komentarz (2 wiersze, jak opis stacji na mapie); stacja pogodowa: temperatura,
     wilgotność i ciśnienie, wiatr i porywy, opad (1 h i 24 h); wiadomość, status,
     telemetria, obiekt (nazwa i opis) i inne pakiety – z treścią. Bez własnej pozycji GPS:
     „D: brak pozycji GPS”.
 - 4.Stacje -> Stacje w pobliżu: 4 najbliższe stacje z odległością i azymutem od Ciebie;
     azymut aktualizowany przy każdej ramce (wcześniej zostawał z pierwszej); bez pozycji
     GPS lista jest pusta z napisem „(czekam na GPS)” (wcześniej pokazywała tysiące km od
     punktu 0,0); stacja wypada po 30 min ciszy.
 - 5.Winlink/Poczta: czytanie całej wiadomości (zawijanie po słowach, góra/dół co 4 wiersze).
 - 6.Dodatki (13 pozycji): Wyślij e-mail(GPS), Digipeater, S.O.S., Beacon+komentarz, Latarka,
     Informacje GPS, Analizator WiFi, Analizator BT, Dekoder ISM, Mapa, Pocsag, Glos, Widmo.
 - 6.Dodatki -> S.O.S.: co 60 s pozycja z sygnałem alarmowym Mic-E „Emergency” i komentarzem
     „SOS EMERGENCY”; bez pozycji GPS status „EMERGENCY SOS - no GPS fix”; wyłączenie wysyła
     „SOS cancelled”; na ekranie czerwony napis SOS.
     TO PRAWDZIWY SYGNAŁ ALARMOWY – nie włączaj go na próbę na częstotliwości APRS.
 - 6.Dodatki -> Beacon+komentarz: bez pozycji GPS nie nadaje (komunikat na ekranie).
 - 6.Dodatki -> Wyślij e-mail(GPS): wysyła wiadomość APRS do automatu 9M2PJU-4, który wysyła
     e-mail z pozycją. Potrzebny adres e-mail (panel WWW -> Stacja -> E-mail) i iGate w zasięgu;
     bez adresu funkcja nic nie robi.
 - Wiadomości: po wpisaniu znaku adresata dalej przechodzi też kulka w prawo; Shift + $ = „=”.
 - Okienko odebranej wiadomości nie zatrzymuje trackera (znika po 3 s, po klawiszu albo
     stuknięciu).
 - Digipeater powtarza po 0,5 s bez zatrzymywania programu.
 - Pozycje spoza zakresu i nadawcy z niepoprawnym znakiem są pomijane.
 - Diody z konfiguracji (panel WWW -> Sprzęt -> Powiadomienia: TX, wiadomość, latarka na pinie)
     są na T-Decku wyłączone – ich domyślne piny to radio LoRa, kulka i mikrofon (latarka jest
     na ekranie, rozdz. 4).
 - Panel WWW po polsku i czytelny na telefonie (rozdz. 2); w trybie WWW działają GPS i LoRa
     („Wyślij beacon teraz”, „Odebrane pakiety”); puste pole statusu / komentarza nie zamienia
     się już w „undefined”; komunikat o błędnym polu podaje jego nazwę i profil; przycisk
     „Ślad GPS (KML)”; tryb WWW kończy dowolny klawisz albo klik kulki.
```

## 13. OGRANICZENIA I UWAGI

```text
 - Jedno radio LoRa: w POCSAG, GŁOS (ekran otwarty), WIDMO, DEKODERZE ISM, Radio70, SSTV
   i WYŚCIGACH tracker nie odbiera i nie nadaje APRS. MAPA i analizatory WiFi / BT radia LoRa
   nie zajmują.
 - Radio SX1262 nie ma demodulatora OOK – DEKODER ISM składa impulsy z siły sygnału, więc
   łapie mniej niż odbiornik SDR z rtl_433 (najlepiej czujniki na 433,92 MHz). Z czujników FSK
   odbiera Bressera 7w1 i Ecowitt / Fine Offset (F). Antena T-Decka jest pod pasmo
   433 MHz: na 400–406 i 446 MHz trochę słabiej, na 868 MHz bardzo słabo.
 - Program jest na T-Deck Plus (433 MHz, 16 MB flash, 8 MB PSRAM). Inne wersje T-Decka nie były
   sprawdzane.
 - Drogi powiatowe są dla całej Polski; ulice, drogi polne i leśne, chodniki oraz ścieżki
   tylko dla województwa śląskiego. Reszta mapy: drogi główne, koleje, rzeki, granice
   i miejscowości Polski z pasem przygranicznym.
 - Zapisy w pamięci T-Decka (stacje co 5 min, ślad co minutę, baza GPS co 30 min) są małe
   i rozłożone – pamięci flash to nie zużywa w praktyce (lata ciągłej pracy).
 - Zoom dwoma palcami działa na mapach; w menu i modułach dotyk to przeciąganie i dwuklik.
 - Po każdym wgraniu przez USB wyłącz i włącz T-Deck (klawiatura).
 - Licencja: na bazie LoRa APRS Tracker CA2RXU (GPL-3.0), Codec2 (LGPL-2.1), dekoderów
   radiosond projektu radiosonde_auto_rx (GPL-3.0) i dekoderów rtl_433 (rtl_433_ESP, GPL) – zmiany na tych samych zasadach, kod
   źródłowy do udostępnienia na prośbę. Mapa: (c) OpenStreetMap contributors, ODbL.
```

## 14. WYŚCIGI (6.Dodatki -> Wyscigi albo J)

```text
Auta z góry na prawdziwych ulicach z mapy T-Decka. Plansza 2 x 2 km rysuje się z mapy
  (pół sekundy) wokół Twojej pozycji GPS; bez GPS w najbliższym mieście (M w menu gry =
  inne miasto). Gdy w miejscu prawie nie ma dróg, gra daje owalny tor zastępczy.
  Szare = asfalt (najszybciej), brązowe = drogi polne (wolniej), zielone = trawa (wolno),
  niebieskie = woda. 6 punktów kontrolnych na drogach, szachownica = start i meta.

MENU GRY
  T         trening z dwoma rywalami komputera (jadą drogami)
  Z         załóż wyścig przez radio – poczekalnia, SPACJA = start
  D         dołącz do wyścigu: lista wyścigów w zasięgu, ENTER = dołącz
  K / L     liczba okrążeń mniej / więcej (1–9)
  M         inne miasto (trasa)
  V         dźwięk: wyłączony / 1 / 2 / 3
  Q         wyjście (tracker LoRa APRS wraca sam)

STEROWANIE W WYŚCIGU (kulka w wyścigu nic nie robi)
  A / D     skręt w lewo / w prawo – każde naciśnięcie skręca ok. 0,15 s (klawiatura T-Decka
            nie zgłasza puszczenia klawisza), kilka naciśnięć = płynny skręt
  I / K     gaz: więcej / mniej (5 stopni, auto trzyma wybrany; 0 = hamowanie do zatrzymania)
  SPACJA    ręczny: mocne hamowanie i poślizg
  R         auto na ostatni zaliczony punkt kontrolny (gdy utknie)
  Q         wyjście do menu gry
  Pasek u góry: okrążenie, następny punkt, czas, miejsce, stopień gazu. Żółta strzałka przy
  krawędzi ekranu pokazuje następny punkt, gdy jest poza ekranem.

WYŚCIG PRZEZ RADIO (2–4 T-Decki z tym programem)
  Jeden gracz zakłada (Z), pozostali dołączają (D). Plansza i punkty idą przez radio, więc
  u wszystkich jest ta sama trasa. Odliczanie startuje u wszystkich naraz, na mecie każdy
  widzi te same wyniki; SPACJA u zakładającego = następny wyścig na tej samej trasie.
  Łącze: GFSK 50 kbit/s, 434,300 MHz, 10 mW (pasmo ISM, licencja niepotrzebna). Zakładający
  10 razy na sekundę nadaje stan wszystkich aut i wywołuje jednego gracza, ten od razu
  odpowiada swoim – nikt nie nadaje naraz. Czas nadawania pilnowany poniżej 10 %.
  Auta się zderzają i odbijają (każdy T-Deck odbija swoje auto od auta rywala).
  Zasięg: od pokoju do kilkuset metrów. W czasie gry tracker LoRa APRS stoi.
```

## 15. TRASY I PLIKI KML (mapa -> R)

```text
LISTA TRAS
  pomarańczowa kropka = trasa zapisana w T-Decku (nagranie, zapisany przejazd, plik KML z panelu WWW)
  zielona kropka      = przejazd z Twojego śladu GPS (nowy przejazd po postoju albo przerwie w GPS
                        dłuższej niż 15 min; krótsza przerwa w GPS – tunel, utrata pozycji – zostaje
                        w przejeździe jako prosta linia; pozycje bez fixu i skoki szybsze niż 200 km/h
                        są pomijane). Przejazd zapisany jako trasa znika z tej listy.
  W / S (kulka)  wybór          ENTER  szczegóły          M  trasa na mapie
  O  odtwarzanie                V  nawigacja po trasie    Z  zapisz przejazd na stałe (nazwa)
  N  nagrywanie: start (czerwone REC z czasem) / stop i zapis z nazwą
  K  usuń zaznaczoną trasę albo przejazd – z pytaniem (ENTER = tak, Backspace = nie);
     przy przejeździe znikają tylko jego punkty śladu i kropki jego ramek, reszta śladu zostaje
     (usuwanie trwa ułamek sekundy)
  I  INFO          Q  powrót do mapy

SZCZEGÓŁY
  data i godziny, czas całkowity i w ruchu, dystans, prędkość średnia / w ruchu / max, wysokość
  min–max, podjazdy i zjazdy, jakie dane są w pliku; wykres: słupki = prędkość (kolory jak na
  mapie), biała linia = wysokość. B / N = poprzednia / następna trasa, Q = lista.

NAGRYWANIE
  N na liście zaczyna nagrywanie – punkty zbiera Twój ślad GPS (co ok. 10 m ruchu). Drugie N
  kończy: nazwa jest podpowiedziana (data i godzina), możesz ją zmienić, ENTER zapisuje
  (na dole „Zapisuję trasę – chwilę...”, zwykle 1–3 s).
  Backspace na pustej nazwie = nie zapisuj.

PLIKI KML
  Wysyłasz je z panelu WWW (rozdz. 17). T-Deck sam odczytuje: ślady gx:Track z czasem, wysokością
  i wszystkimi tablicami danych (prędkość, kurs, satelity, HDOP, tętno...), linie bez czasu,
  punkty z nazwą i opisem, foldery. Jednostkę prędkości rozpoznaje sam (km/h, m/s, węzły). Trasa
  zajmuje ok. 11 bajtów na punkt; bardzo długa (ponad ok. 180 KB) jest upraszczana. Nazwy na
  ekranie T-Decka są bez polskich liter (czcionka), w panelu WWW pełne.

TRASA NA MAPIE (M)
  Kolor = prędkość (fiolet wolno ... czerwony szybko, skala na dole), S = start, M = meta,
  romb = punkt z nazwą. Z / X zoom, WASD przesuwanie, O odtwarzanie, V nawigacja, Q powrót.
```

## 16. NAWIGACJA 2D I ODTWARZANIE TRASY

```text
ODTWARZANIE (TRASY -> O)
  Znacznik jedzie po trasie w rytmie zapisanego czasu. U góry: prędkość, godzina i data, kurs
  i wysokość z tego punktu trasy. Przejechana część w kolorach prędkości, reszta przygaszona.
  ENTER (albo SPACJA)  pauza / dalej; na końcu = od początku
  Y / U                wolniej / szybciej (x1, x2, x5, x10, x20, x50, x100, x200)
  A / D (kulka ←/→)    minuta wstecz / dalej (przy x50 i szybciej 5 minut)
  Z / X (kulka ↑/↓)    oddal / przybliż
  P                    północ u góry / adaptacyjna północ (zapamiętane)
  Q                    koniec (powrót do szczegółów trasy)
  Postoje dłuższe niż minuta są skracane do 2 s (godzina u góry przeskakuje).

NAWIGACJA PO TRASIE (TRASY -> V po wybranej trasie; na zwykłej mapie V daje tylko podpowiedź –
                   mapa pokazuje na żywo to, co robi LoRa)
  Mapa za Tobą (potrzebny fix GPS). U góry jak przy odtwarzaniu, na dole dystans i czas od
  włączenia oraz największa prędkość; po trasie: ile zostało do końca i jak daleko jesteś od
  trasy („poza trasą” od 100 m). Twój ślad GPS (limonka) widać za strzałką.

PÓŁNOC U GÓRY / ADAPTACYJNA (P)
  Adaptacyjna: mapa płynnie obraca się za kierunkiem jazdy (od 5 km/h), strzałka zawsze do góry,
  znacznik niżej, żeby widzieć więcej drogi przed sobą; na postoju zostaje ostatni kierunek.
  Kompas w prawym górnym rogu: czerwony grot = północ. Napisy miejscowości zostają poziomo.
```

## 17. PANEL WWW: TRASY I KML (Pliki -> Trasy i pliki KML)

```text
  Lista tras z T-Decka: Pokaż (podgląd), KML (pobranie pliku), Zapisz (przejazd -> trasa na stałe),
  usuń. Wyślij KML do T-Decka: plik z komputera albo telefonu (też .kmz) – T-Deck sam go odczytuje
  i zapisuje jako trasę (komunikat po kilku sekundach). Otwórz KML z komputera: tylko podgląd,
  bez wysyłania. Cały ślad GPS (KML): jak dawniej.

GPX (np. Mapy.cz – importują i eksportują tylko GPX)
  Otwórz GPX z komputera: podgląd jak przy KML. Wyślij GPX do T-Decka: strona zamienia GPX na KML
  (T-Deck czyta KML), ponad 25 000 punktów przerzedza. GPX przy każdej trasie na liście, Pobierz GPX
  w podglądzie, Cały ślad GPS (GPX). Przy pliku z komputera: Generuj KML / Generuj GPX (zamiana
  formatów bez T-Decka). GPX z czasem Mapy.cz proponują zapisać jako aktywność.

PODGLĄD
  Mapa z pamięci T-Decka (działa bez internetu, także w sieci T-Decka 192.168.4.1), trasa w kolorach
  prędkości albo wysokości, kafelki ze statystyką, wykres prędkości i wysokości. Najechanie myszką na
  trasę albo wykres pokazuje wszystkie dane punktu (czas, prędkość, kurs, wysokość, pozycja, satelity,
  HDOP, inne pola z pliku). Kółko myszy / dwa palce = zoom, przeciąganie = przesuwanie, Dopasuj,
  Odtwórz (tempo x10–x300). Wszystkie dane punktów: tabela i plik CSV.

ZAPISZ OBRAZ PNG
  1920x1080, 1080x1080 (kwadrat), 1080x1920 (telefon) albo 3840x2160: mapa z kolorową trasą, tytuł,
  data, statystyka, legenda i wykres – gotowe do wysłania. Kolor i tło (mapa ciemna / jasna / bez
  mapy) jak w podglądzie.
  Gdy Chrome zablokuje pobieranie z adresu http: chrome://flags/#unsafely-treat-insecure-origin-as-secure
  i dopisz adres T-Decka.
```

## 18. MESH – Meshtastic i MeshCore (E)

```text
  Tylko odbiór, obie sieci naraz. AUTO szuka presetu sam (najpierw najczęstsze w regionie).
  Lista węzłów w jednym wierszu: znaczek sieci (MT zielony, MC fioletowy), nazwa, telemetria po
  prawej. Strony: węzły / wiadomości / pakiety; ENTER = szczegóły węzła (Info, Historia, Pakiety,
  Wiadomości), M = mapa węzłów (z pozycją), G = obie sieci / tylko MT / tylko MC, O = sortowanie,
  N / B = preset MT / MC, K = czyść (z pytaniem). Wiadomości z kanałów publicznych z reakcjami
  i odpowiedziami; polskie znaki zamieniane na litery bez ogonków. Pamięć 500 węzłów i historia
  zostają po restarcie.
```

## 19. SATELITY (Z)

```text
  Lista satelitów: zielone = teraz nad horyzontem, żółte = przelot w ciągu 15 min, „za 1h23” =
  następny przelot. ENTER = szczegóły: azymut, elewacja, odległość i Doppler na żywo, wykres
  biegunowy, 5 przelotów; ENTER na przelocie = ekran przelotu (AOS / MAX / LOS, wykres elewacji).
  M = mapa świata (zasięg satelity, ślad przelotu, Twoja stacja), U = ulubione, F = częstotliwość,
  T = pobierz TLE przez WiFi (CelesTrak; hasło do sieci zapamiętane), R = odsłuch satelity FM
  w Radio70, Z = odbiór SSTV z satelity – oba z automatyczną poprawką Dopplera.
  Pozycja (QTH) z GPS. TLE starsze niż 7 dni – pomarańczowy komunikat, starsze niż 14 – czerwony.
```

## 20. APRS 2 m (A), ODBIORNIK 2 m (U), LISTA STACJI LoRa (N)

```text
  APRS 2 m to EKSPERYMENT: SX1262 odbiera 144,800 MHz poza swoją specyfikacją i przez tor anteny
  433 MHz, więc słychać tylko silne stacje. Lista stacji z symbolami APRS, pakiety (TNC2),
  wiadomości, mapa (romby); A / D = SQL, F = lista częstotliwości, C = własna, K = czyść.
  Z tej płytki NIE nadawaj na 2 m (filtr 433 MHz przepuszcza harmoniczne).
  U = odbiornik FM na 2 m (jak Radio70, tylko odbiór).
  N na ekranie głównym = lista stacji LoRa APRS z symbolami (ENTER szczegóły, M mapa na stacji,
  O sortowanie, K czyść).
```

## 21. APLIKACJA WWW, NPR, MOC LoRa I KULKA

```text
APLIKACJA WWW (Konfiguracja -> WiFi / WWW albo 3x klik kulki)
  Sieć „TDeck-<znak>” (hasło jak sieć konfiguracji), adres http://192.168.4.1; jeśli w zakładce
  WiFi dodasz sieć domową, T-Deck łączy się też z nią (adres w INFO ekranu głównego). Zakładki:
  Ekran (podgląd na żywo, przyciski z paska skrótów z opisami, klawiatura T-Decka, kulka, dotyk),
  Pliki (SSTV, trasy, KML), WiFi, Konfiguracja (dawny panel), NPR.

NPR – New Packet Radio (panel WWW -> NPR)
  T-Deck pracuje w sieci zgodnej z NPR-70 jako klient albo master: 2GFSK 100 / 180 / 300 kb/s,
  IP przez radio, czat z potwierdzeniem doręczenia, pliki. Turbo między dwoma T-Deckami:
  GFSK 300 kb/s punkt-punkt, ok. 30 kB/s. Turbo i przekazywanie plików przez modem wymagają
  eksperymentalnego firmware'u modemu, którego nie ma w tym repozytorium – ze zwykłym modemem
  T-Deck przesyła zwykłym NPR. Q / ESC na ekranie NPR = wyjście.

KONFIGURACJA -> MOC LoRa
  10 / 14 / 17 / 20 / 22 dBm (10–160 mW), działa od razu, zapamiętana osobno dla profilu LoRa
  (EU / PL / UK / US). Gwiazdka = obecna moc.

KONFIGURACJA -> KULKA: ZAWSZE / TYLKO PISANIE
  Tylko pisanie: toczenie kulki działa tylko przy wpisywaniu tekstu – znak, wiadomość, status,
  częstotliwość, hasło WiFi, nazwa trasy. Na mapach i w menu toczenie nic nie robi, więc wstrząsy
  w samochodzie niczego nie przesuwają. Kliknięcia kulki działają zawsze (pojedynczy, podwójny,
  potrójny = panel WWW / menu WiFi, przytrzymanie).
  Dotyk i przyciski w panelu WWW działają normalnie. Menu obsłużysz klawiszami W/S/A/D i ENTER.
```
