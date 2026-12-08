# T-Deck Plus: LoRa APRS + Trasy i nawigacja 2D + POCSAG + GŁOS + WIDMO + SSTV + MESH + Satelity + NPR

> [!IMPORTANT]
> **🇵🇱 Program jest w języku polskim:** menu, ekrany, strony INFO, panel WWW i instrukcja.

**Rozszerzona wersja trackera LoRa APRS [CA2RXU](https://github.com/richonguzman/LoRa_APRS_Tracker) dla LILYGO T-Deck Plus (433 MHz)** — autor zmian: SP9TKN.

Zwykły tracker LoRa APRS działa jak w oryginale. Doszło menu **6. Dodatki** z kilkunastoma trybami,
polski interfejs, obsługa dotyku i kulki oraz panel WWW po polsku. Oryginalny opis projektu CA2RXU:
[README_CA2RXU.md](README_CA2RXU.md).

> 🇬🇧 English version: [README.md](README.md)

<p align="center"><img src="docs/photos/tdeck_plus_1.jpg" width="360" alt="LILYGO T-Deck Plus z tym programem"></p>

## Nowości w wydaniu v2026-12-08

- **Eksperymentalny TOCALL `APZTKN`:** wszystkie ramki APRS tego firmware'u (pozycja, status, wiadomości, telemetria,
  SOS, głos) idą na adres `APZTKN` zamiast `APLRT1` oryginalnego trackera CA2RXU, więc statystyki urządzeń w sieci
  APRS (np. aprs.fi) nie liczą tej przeróbki jako oryginalnego trackera. `APZ…` to pula eksperymentalna; inne płytki
  budowane z tego kodu zostają przy `APLRT1`.

## Nowości w wydaniu v2026-12-05

![Trasy i GPX w panelu WWW](docs/screenshots/34_web_gpx.jpg)

### GPX (np. Mapy.cz) w panelu WWW
- **Otwórz GPX z komputera** — podgląd pliku GPX (ślady, trasy planowane, punkty) na mapie T-Decka ze
  statystyką, wykresem, tabelą, CSV i obrazem PNG, bez wysyłania.
- **Wyślij GPX do T-Decka** — strona zamienia GPX na KML (T-Deck dalej czyta KML), a T-Deck zapisuje go jako
  trasę; pliki ponad 25 000 punktów są przed wysłaniem przerzedzane.
- **GPX** obok **KML** przy każdej trasie na liście, **Pobierz GPX** w podglądzie trasy i **Cały ślad GPS (GPX)**.
- **Generuj KML / Generuj GPX** przy pliku otwartym z komputera — zamiana KML ↔ GPX w przeglądarce.
- GPX 1.1 z czasem, wysokością, satelitami, HDOP, prędkością i kursem (Garmin TrackPointExtension v2),
  sprawdzony schematem GPX 1.1. Mapy.cz importują i eksportują tylko GPX; GPX z czasem można tam zapisać
  jako aktywność.

### Trasy i przejazdy
- **Przejazdy dzielone po czasie:** przerwa w GPS do 15 minut (tunel, utrata pozycji) nie przecina już
  przejazdu, więc kończy się on tam, gdzie naprawdę dojechałeś; pozycje bez fixu (HDOP 25,4 albo 0 satelitów)
  i skoki szybsze niż 200 km/h są pomijane.
- Przejazd zapisany jako trasa znika z listy przejazdów.
- Zapis przejazdu nie dokleja już końcówki poprzedniej jazdy (licznik czasu pracy powtarzał wartości po
  wyłączeniu wyłącznikiem).
- Usuwanie przejazdu (**K**) trwa ok. pół sekundy zamiast ~30 s; przy zapisie widać „Zapisuję trasę…”.
- **Ekran mapy działa tylko na żywo:** nawigacja (**V**) i odtwarzanie (**O**) startują z zapisanej trasy
  w TRASACH (mapa → **R**); **V** na zwykłej mapie pokazuje tylko podpowiedź.

### Panel WWW w Radio70, SSTV i APRS 2 m
- Poprawione: przy otwartym panelu WWW Radio70, odbiornik 2 m, SSTV i APRS 2 m wyczerpywały pamięć DMA WiFi
  i sieć przestawała odpowiadać do wyłączenia i włączenia WiFi. Bufor odszumiania przeniesiony do PSRAM,
  zadanie dekodera ISM zwalniane przy wyjściu, serwer WWW korzysta z PSRAM przy pracy radia, bufory WiFi
  ograniczone: najmniej wolnej pamięci DMA w Radio70 przy otwartym panelu wzrosło z 0,8 KB do ok. 13 KB.
  Wszystkie 18 ekranów sprawdzone z panelu WWW.

### Kulka
- **Konfiguracja → Kulka: tylko pisanie** blokuje teraz tylko toczenie — kliknięcia działają zawsze
  (pojedynczy, podwójny, potrójny = panel WWW / menu WiFi, przytrzymanie).

## Nowości w wydaniu v2026-11-30

### Trasy (KML) i nawigacja 2D

| | | |
|:---:|:---:|:---:|
| ![Trasy](docs/screenshots/20_routes_list.png)<br>**TRASY — zapisane trasy i przejazdy** | ![Szczegóły trasy](docs/screenshots/21_route_details.png)<br>**Szczegóły — wykres prędkości i wysokości** | ![Mapa trasy](docs/screenshots/22_route_map.png)<br>**Trasa na mapie w kolorach prędkości** |
| ![Odtwarzanie, kierunek u góry](docs/screenshots/23_replay_heading_up.png)<br>**Odtwarzanie — kierunek u góry (mapa się obraca)** | ![Odtwarzanie, północ u góry](docs/screenshots/24_replay_north_up.png)<br>**Odtwarzanie — północ u góry** | ![Nawigacja na żywo](docs/screenshots/25_live_navigation.png)<br>**Widok nawigacji** |
| ![Zapis nagrania](docs/screenshots/26_recording_save.png)<br>**Zapis nagranej trasy** | ![Nawigacja po trasie](docs/screenshots/27_navigation_along_route.png)<br>**Nawigacja po zapisanej trasie** | ![Kulka](docs/screenshots/29_trackball_option.png)<br>**Konfiguracja → Kulka** |

- **TRASY** (mapa → **R**): zapisane trasy (pomarańczowa kropka) i przejazdy brane same z Twojego śladu GPS
  (zielona kropka, nowy przejazd po postoju dłuższym niż 15 minut). **N** = nagrywanie start / stop — nagranie
  dostaje nazwę z klawiatury i zostaje w T-Decku; **Z** zapisuje dowolny przejazd na stałe; **K** usuwa
  zapisaną trasę albo jeden przejazd (z pytaniem; reszta śladu zostaje).
- **KML dekoduje sam T-Deck:** `gx:Track` z czasem, wysokością i wszystkimi tablicami danych (prędkość, kurs,
  satelity, HDOP, tętno…), `LineString`, `MultiTrack`, punkty z nazwą i opisem, foldery, CDATA. Jednostkę
  prędkości z pliku program rozpoznaje sam (km/h, m/s albo węzły — porównanie z prędkością z punktów); gdy
  w pliku prędkości nie ma, jest liczona. Trasy zapisują się zwięźle (ok. 11 bajtów na punkt).
- **Szczegóły:** data i godziny, czas całkowity i w ruchu, dystans, prędkość średnia / w ruchu / max,
  wysokości, podjazdy i zjazdy, pola danych z pliku, wykres prędkości (kolory) z wysokością (biała linia).
- **Odtwarzanie jako nawigacja 2D** (**O**): znacznik jedzie po trasie w rytmie zapisanego czasu; **ENTER**
  pauza, **Y / U** wolniej / szybciej (×1 … ×200), **A / D** minuta wstecz / dalej, postoje dłuższe niż minuta
  przeskakuje. U góry duża prędkość, godzina, data, kurs i wysokość punktu; przejechana część w kolorach,
  reszta przygaszona.
- **P = północ u góry albo adaptacyjna północ:** przy adaptacyjnej mapa płynnie obraca się za kierunkiem jazdy
  (od 5 km/h), na postoju zostaje ostatni kierunek; kompas w rogu pokazuje północ, napisy zostają poziomo.
- **Nawigacja po zapisanej trasie** (TRASY → **V**): ten sam widok z GPS — prędkość, kurs, dystans i czas od
  włączenia, ile zostało do końca i jak daleko jesteś od trasy (od v2026-12-05 już nie pod **V** na zwykłej mapie).

### Panel WWW: trasy i KML

| | |
|:---:|:---:|
| ![Podgląd trasy w panelu](docs/screenshots/31_web_route_viewer.jpg)<br>**Pliki → Trasy i KML — trasa na mapie T-Decka** | ![Obraz z eksportu](docs/screenshots/33_route_image_1080x1920.jpg)<br>**„Zapisz obraz PNG” — format telefonu** |

![Obraz z eksportu 1920x1080](docs/screenshots/32_route_image_1920x1080.jpg)

- Lista tras z T-Decka z przyciskami **Pokaż**, **KML**, **Zapisz** i **Usuń**; **Wyślij KML do T-Decka**
  (T-Deck sam go dekoduje i zapisuje jako trasę); **Otwórz KML z komputera** działa bez wysyłania (też `.kmz`).
- Podgląd rysuje trasę na **mapie z pamięci T-Decka** (bez internetu, także w sieci T-Decka): kolor wg
  prędkości albo wysokości, statystyka, wykres prędkości i wysokości, najechanie na trasę albo wykres
  pokazuje wszystkie dane punktu, odtwarzanie, tabela wszystkich punktów i eksport CSV.
- **Zapisz obraz PNG:** 1920×1080, 1080×1080, 1080×1920 (telefon) albo 3840×2160 — mapa z kolorową trasą,
  tytuł, data, statystyka, legenda i wykres.
- KML pobrany z T-Decka ma czas, wysokość, prędkość, kurs i wszystkie tablice danych — Google Earth pokaże
  suwak czasu.

### Inne nowe moduły od 20.11.2026

| | |
|:---:|:---:|
| ![NPR](docs/screenshots/30_npr.png)<br>**NPR — przesyłanie pliku, 2GFSK 300 kb/s** | ![Konfiguracja](docs/screenshots/28_config_power_trackball.png)<br>**Konfiguracja — moc LoRa i kulka** |

- **MESH** (**E**): odbiornik **Meshtastic i MeshCore** jednocześnie (tylko odbiór) — preset program znajduje
  sam; lista węzłów z telemetrią, wiadomości z kanałów publicznych (z reakcjami i odpowiedziami), pakiety,
  historia węzła i mapa węzłów; 500 węzłów zostaje po restarcie.
- **SATELITY** (**Z**): satelity amatorskie z TLE (pobierane przez WiFi z CelesTrak) — najbliższe przeloty,
  azymut / elewacja / odległość / Doppler na żywo, wykres biegunowy, ekran przelotu z wykresem elewacji, mapa
  świata z zasięgiem i śladem; **R** = odsłuch satelity FM w Radio70, **Z** = odbiór SSTV z satelity, oba
  z automatyczną poprawką Dopplera.
- **APRS 2 m** (**A**, eksperyment): APRS AFSK 1200 na 144,800 MHz odbierany wprost przez SX1262 — poza jego
  specyfikacją i przez tor anteny 433 MHz, więc tylko silne stacje; lista stacji z symbolami APRS, pakiety,
  wiadomości, mapa. **U** = odbiornik FM na 2 m, **N** = lista stacji LoRa APRS z symbolami.
- **Aplikacja WWW** (Konfiguracja → WiFi / WWW albo 3× klik kulki): podgląd ekranu T-Decka na żywo, przyciski
  z paska skrótów ekranu z opisami, klawiatura T-Decka, kulka i dotyk; **Pliki** (obrazy SSTV, trasy, KML),
  **WiFi** (sieci domowe — panel działa też w Twojej sieci domowej), dawny panel konfiguracji.
- **NPR — New Packet Radio** (panel WWW → NPR): T-Deck pracuje w sieci zgodnej z NPR-70 jako klient albo
  master — 2GFSK 100 / 180 / 300 kb/s, IP przez radio, czat z potwierdzeniem doręczenia i przesyłanie plików,
  T-Deck ↔ T-Deck i z modemami NPR-70 / NPRv2. **Turbo** między dwoma T-Deckami: GFSK 300 kb/s punkt-punkt,
  ok. 30 kB/s. Turbo i przekazywanie przez modem wymagają eksperymentalnego firmware'u modemu, którego
  **nie ma** w tym repozytorium — ze zwykłym modemem T-Deck używa zwykłego NPR. Eksperymentalny klient STNC
  dla modemów NPRv2 jest na stronie `/modem`.
- **Konfiguracja → Moc LoRa** (10 / 14 / 17 / 20 / 22 dBm, od razu, osobno dla profilu LoRa) i **Konfiguracja →
  Kulka: zawsze / tylko pisanie** — przy *tylko pisanie* toczenie kulki działa tylko przy wpisywaniu
  tekstu (znak, wiadomość, status, częstotliwość, hasło, nazwa trasy), więc wstrząsy w samochodzie nie
  przesuwają map i menu; kliknięcia działają zawsze (od v2026-12-05). Dotyk i panel WWW działają jak dotąd.
- **Więcej miejsca i niezawodność:** nowy układ pamięci (program 5,75 MB) i zwięźlejszy zapis mapy (TDMAP03,
  ta sama treść, ok. 19 % mniej); każdy zapis do pamięci plików jest sprawdzany; poprawiony zawis w APRS 2 m;
  strażnik pętli głównej z zapisem przyczyny restartu.

## Zrzuty ekranu

Zrzuty zrobione na T-Decku przez USB. Treść wiadomości i znaki innych stacji są zamazane; trasy na zrzutach
to dane testowe.

| | | |
|:---:|:---:|:---:|
| ![Ekran główny](docs/screenshots/01_main_screen.png)<br>**Ekran główny** | ![Mapa](docs/screenshots/02_map.png)<br>**Mapa offline (OpenStreetMap)** | ![Mapa ze śladem](docs/screenshots/10_map_track.png)<br>**Mapa — ślad przejazdu i ramki** |
| ![Mapa ze stacjami](docs/screenshots/12_map_stations.png)<br>**Mapa — stacje APRS i pogoda** | ![Informacje GPS](docs/screenshots/09_gps_info.png)<br>**Informacje GPS** | ![POCSAG](docs/screenshots/03_pocsag.png)<br>**Pager POCSAG** |
| ![Głos](docs/screenshots/04_voice_codec2.png)<br>**GŁOS — wiadomości Codec2 przez LoRa** | ![Widmo](docs/screenshots/05_spectrum.png)<br>**WIDMO — analizator widma** | ![Radio70](docs/screenshots/06_radio70_fm.png)<br>**Radio70 — FM na SX1262** |
| ![SSTV](docs/screenshots/11_sstv_screen.png)<br>**SSTV — odbiór i nadawanie** | ![Obraz SSTV](docs/screenshots/07_sstv_image.png)<br>**SSTV — obraz odebrany na T-Decku** | ![ISM](docs/screenshots/08_ism_weather.png)<br>**Dekoder ISM — czujniki 433 MHz** |

### Lis, skaner PMR i radiosondy

| | | |
|:---:|:---:|:---:|
| ![Skaner PMR](docs/screenshots/13_pmr_scanner.png)<br>**Skaner PMR446** | ![Miernik lisa](docs/screenshots/14_fox_meter.png)<br>**Miernik / lis** | ![Mapa lisa](docs/screenshots/15_fox_map.png)<br>**Mapa lisa — kratki siły sygnału** |
| ![SONDA](docs/screenshots/16_radiosonde.png)<br>**SONDA — dekoder radiosond** | ![Mapa sondy](docs/screenshots/17_radiosonde_map.png)<br>**SONDA — tor lotu na mapie** | |

- **Skaner** (w WIDMIE: **C**, **N** zmienia listę): PMR446 (16 kanałów) i dPMR446 (32 kanały) — zatrzymuje
  się na aktywnym kanale i po 2 s ciszy skanuje dalej; 70 cm i pasmo radiosond — lista sygnałów ponad
  blokadą. Góra/dół = wybór, **Z** = pomiń kanał, **ENTER** = miernik na kanale.
- **Miernik / lis** (WIDMO: **M**): duży odczyt w dBm ze skalą S, historia 15 s, blokada z dźwiękiem BIP / TON
  (szybciej / wyżej = silniej), tłumik ATT (**J / K**) mierzony sam, tryb względny (**Z**) do namiaru,
  3 pamięci lisa (**Y / L**).
- **Mapa lisa** (miernik: **M**): co sekundę, gdy lis nadaje, najmocniejszy odczyt trafia do kratki
  ok. 11 × 11 m w miejscu, gdzie jesteś. Stała skala kolorów co 10 dB (fioletowy poniżej −110 dBm …
  czerwony od −40 dBm), biały romb = najmocniejsze miejsce; u góry najlepszy odczyt z odległością
  i azymutem. Polowanie zapisuje się w T-Decku (do 20 000 kratek), **K** = nowe polowanie.
- **SONDA** (WIDMO: **R** na znaczniku albo **G** z listy skanera): RS41, M20, M10 / M10+, DFM-09/17 — typ
  i polaryzację program szuka sam. Numer seryjny, ramka, bateria, satelity, czas UTC, pozycja, wysokość,
  wznoszenie, prędkość i kurs; z własnym GPS także odległość, azymut i elewacja. **M** = tor lotu na mapie.

### Wyścigi — auta z góry na prawdziwych ulicach, gra przez radio

| | |
|:---:|:---:|
| ![Wyścig](docs/screenshots/18_racing.png)<br>**Wyścig na ulicach z mapy offline** | ![Poczekalnia](docs/screenshots/19_racing_lobby.png)<br>**Poczekalnia — gracze, którzy dołączyli przez radio** |

- Trasa to plansza 2 × 2 km z mapy wokół Twojej pozycji GPS (bez GPS: najbliższe miasto, **M** w menu
  gry wybiera inne), 6 punktów kontrolnych na drogach i linia startu. Po trawie i polnych wolniej.
- **Trening** z dwoma rywalami komputera (jadą drogami) albo **wyścig 2–4 T-Decków przez radio**:
  jeden zakłada, pozostali dołączają (**D**), odliczanie startuje u wszystkich naraz, wyniki widzi każdy.
- Łącze: **GFSK 50 kbit/s na 434,300 MHz, 10 mW** (pasmo ISM, poniżej 10 % czasu nadawania — zmierzone
  ok. 4 % u zakładającego). Zakładający 10 razy na sekundę nadaje stan wszystkich aut i wywołuje
  jednego gracza, ten od razu odpowiada — nikt nie nadaje naraz. LoRa APRS w czasie gry stoi.
- Auta się zderzają i odbijają, dźwięk silnika ze zmianą biegów, pisk opon w poślizgu, huk zderzenia.

## Co dodaje ta wersja

Wszystkie tryby są w **6. Dodatki**; w nawiasie skrót z ekranu głównego. Na każdym ekranie klawisz
**I** otwiera stronę INFO z objaśnieniem klawiszy, kolorów i dotyku.

| Tryb | Co robi |
|---|---|
| **Mapa** (M) | Mapa Polski bez internetu (OpenStreetMap): stacje APRS z historią pozycji, Twój ślad i Twoje ramki, opis stacji, zoom palcami, eksport śladu do KML (Google Earth) |
| **POCSAG** (P) | Pager POCSAG 512 / 1200 / 2400 bit/s — odbiór i nadawanie, lista 50 wiadomości (zostaje po restarcie), mój RIC, RIC grupowy, odpowiedzi |
| **GŁOS** (V) | Wiadomości głosowe Codec2 (700C … 3200) wysyłane pakietami LoRa, także przez digipeater |
| **WIDMO** (W) | Analizator widma z wodospadem, miernik i **mapa lisa** (szukanie nadajnika), skaner PMR / dPMR / 70 cm (**R** = odsłuch wybranego kanału w Radio70), dekoder radiosond **SONDA** (RS41, M20, M10, DFM) |
| **Radio70** (R) | Odbiór i nadawanie FM na układzie LoRa SX1262: kanały, pamięci, SQL, regulacja mocy |
| **SSTV** (S) | Odbiór (z Radio70 lub mikrofonu) i nadawanie obrazów SSTV: Martin M1, Scottie S1, Robot 36, PD90 z nagłówkiem VIS; pamięci częstotliwości wspólne z Radio70 |
| **Dekoder ISM** (T) | Czujniki temperatury, stacje pogody, piloty: **N** = częstotliwość (433,92 / 433,42 / 868,3 / 315 MHz), **F** = modulacja na tej częstotliwości — OOK (dekodery rtl_433), FSK Bresser 7w1, FSK Ecowitt / Fine Offset; wykresy pogody, lista 24 h |
| **Wyścigi** (J) | Auta z góry na prawdziwych ulicach z mapy: trening z rywalami komputera albo 2–4 T-Decki przez radio (opis wyżej) |
| **Trasy** (mapa → R) | Zapisane trasy i przejazdy ze śladu GPS, KML dekodowany w T-Decku, nagrywanie, odtwarzanie jako nawigacja 2D, nawigacja po trasie (opis wyżej) |
| **Nawigacja** (mapa → V) | Nawigacja 2D na żywo z GPS, północ u góry albo adaptacyjna |
| **MESH** (E) | Odbiornik Meshtastic i MeshCore: węzły, wiadomości, pakiety, mapa węzłów |
| **Satelity** (Z) | Przeloty, azymut / elewacja / Doppler na żywo, mapa świata, odbiór FM i SSTV z poprawką Dopplera |
| **APRS 2 m** (A) | Eksperymentalny odbiór APRS 144,800 MHz na SX1262; **U** = odbiornik FM 2 m; **N** = lista stacji LoRa |
| **Informacje GPS** (G) | Satelity na niebie (wszystkie systemy), pozycja, wysokość, prędkość, lokator |
| **Analizator WiFi / BT** | Sieci WiFi 2,4 GHz i urządzenia Bluetooth LE (także lokalizatory) |

**Zmiany w samym trackerze:** polskie menu i komunikaty, prawdziwa liczba satelitów, lokator i kurs
na ekranie głównym, czas UTC / PL (zima / lato), echo własnych ramek przez digipeater, czytelny
dekoder pakietów (pogoda, telemetria, obiekty), stacje w pobliżu z azymutem, dźwięki przez głośnik,
blokada klawiatury, latarka, S.O.S. (Mic-E Emergency), panel WWW po polsku i czytelny na telefonie.

**Zmiany 20.11.2026:** gra Wyścigi; dekoder ISM: N = częstotliwość, F = modulacja (bez trybu
mieszanego); skala WIDMA: **Y / J** = wykres niżej / mniejszy, **U / K** = wyżej / większy; „SQL” zamiast
„blokada” na wszystkich ekranach; w skanerze **R** → Radio70, SQL skanera na **K / L**; SSTV: **F**, potem
**M** = pamięci Radio70; ustawienia Radio70 / SSTV zmieniają się od razu i nie migają; GŁOS znów nagrywa
po użyciu dekodera ISM (pamięć); mapa nie przesuwa się od pojedynczego kroku kulki przy drganiach;
zapis przyczyny restartu (diagnostyka).

Szczegółowa instrukcja obsługi: [docs/INSTRUKCJA.md](docs/INSTRUKCJA.md).

## Sterowanie

**Klawiatura**
- **W S A D** = kulka (góra, dół, w lewo, w prawo); **ENTER** = dalej / zatwierdź; **Q** albo **Backspace**
  = wstecz na każdym ekranie. Przy wpisywaniu tekstu (wiadomości, znak, częstotliwość) W S A D i Q są
  zwykłymi literami.
- **I** na każdym ekranie = strona INFO z objaśnieniem klawiszy, kolorów i dotyku.
- Cyfry i znaki: **Alt** + klawisz (nadruk na klawiszach); **Shift + $** = `=`. W polach częstotliwości
  i RIC można literami: W E R S D F Z X C = 1…9, O = 0, M = kropka.
- Skróty na ekranie głównym: **M** mapa, **P** POCSAG, **V** głos, **W** widmo, **R** Radio70, **S** SSTV,
  **T** dekoder ISM, **G** informacje GPS, **J** wyścigi, **E** MESH, **Z** satelity, **A** APRS 2 m,
  **U** odbiornik 2 m, **N** lista stacji LoRa, **B** blokada klawiatury, **K** podświetlenie klawiatury,
  **L** latarka; **D**, ENTER albo kulka w prawo = menu (cyfry 1–6 wybierają pozycję).

**Kulka** — góra / dół / w lewo / w prawo; w menu trackera w prawo = dalej, w lewo = wstecz;
klik = w dół, długie wciśnięcie = ENTER, 2× klik = wstecz.

**Dotyk** (ekran główny, menu, POCSAG, GŁOS, WIDMO, dekoder ISM)
- przeciągnięcie w górę / w dół / w lewo / w prawo = jeden ruch kulki w tę stronę (na ekranie głównym
  w prawo = menu);
- dwuklik = zatwierdź (jak ENTER); pojedyncze stuknięcie w menu nic nie robi (bez przypadkowych zmian);
- przyciski na ekranie głównym i w menu: **Wyślij** (beacon), **Menu**, **Wyjdź**;
- stuknięcie budzi wygaszony ekran (ECO), zamyka okienko odebranej wiadomości i gasi latarkę;
- *2. Konfiguracja → Dotyk*: dotyk poza mapami wł. / wył., kalibracja (dwa celowniki).

**Mapy** (mapa, mapa lisa, mapa sondy — tu dotyk działa zawsze)
- **Z / X** oddal / przybliż (0,5 m … 4 km na piksel), kulka albo **W S A D** = przesuwanie, **C** = środek
  na mojej pozycji i śledzenie, **N / B** = następna / poprzednia stacja, **ENTER** = opis stacji najbliżej
  środka, **K** = czyść mój ślad i ramki (z pytaniem), **R** = TRASY (stamtąd nawigacja i odtwarzanie), **Q** = wyjście;
- dotyk: stuknięcie w stację albo moją ramkę = opis, przeciąganie jednym palcem = przesuwanie,
  **dwa palce = zoom** (miejsce spod palców zostaje pod palcami).

**Trasy i nawigacja** — lista: **W / S** wybór, **ENTER** szczegóły, **M** mapa, **O** odtwarzanie, **V** nawigacja
po trasie, **N** nagrywanie / stop i zapis, **Z** zapisz przejazd, **K** usuń, **B / N** poprzednia / następna
w szczegółach, **Q** wstecz. Odtwarzanie: **ENTER** pauza, **Y / U** tempo, **A / D** minuta wstecz / dalej,
**Z / X** albo kulka góra / dół = zoom, **P** północ u góry / adaptacyjna.

**Wyścigi** — **A / D** skręt (każde naciśnięcie skręca ok. 0,15 s; klawiatura T-Decka nie zgłasza
puszczenia klawisza), **I** więcej gazu, **K** mniej gazu / hamulec (5 stopni, auto trzyma wybrany),
**SPACJA** ręczny (poślizg), **R** na ostatni punkt kontrolny, **Q** wstecz. Menu gry: **T** trening,
**Z** załóż wyścig, **D** dołącz, **K / L** okrążenia, **M** inne miasto, **V** głośność.

## Wgrywanie

Gotowy plik jest w zakładce **[Releases](../../releases)**: jeden obraz wgrywany **od adresu 0x0**
(bootloader, partycje, program i mapa w jednym pliku). **Aktualizacja z wydań 19.11 / 20.11.2026:** zmienił
się układ pamięci (większy program, nowy zapis mapy), więc raz trzeba wgrać **cały obraz od 0x0**. Kolejne
aktualizacje: sam program **od adresu 0x10000** — ustawienia, ślad, trasy i wiadomości zostają.

> **Uwaga:** wgranie czyści pamięć T-Decka (znak, profile LoRa, ślad, wiadomości). Wcześniej zapisz
> konfigurację: panel WWW → Administracja → Kopia zapasowa → Pobierz.

**Przez przeglądarkę, bez instalowania programów:**

1. Chrome albo Edge: <https://espressif.github.io/esptool-js/>
2. T-Deck podłączony kablem USB-C z danymi; baudrate 921600, **Connect**.
   Gdy portu nie ma: wyłącz T-Deck, przytrzymaj kulkę, włącz i puść (tryb BOOT).
3. Jeden wiersz: Flash Address **0x0** i plik z Releases → **Program** (2–3 minuty).
4. **Wyłącz i włącz** T-Deck wyłącznikiem (klawiatura ma własny procesor).

**Z wiersza poleceń:**

```
python -m esptool --chip esp32s3 --port COMx --baud 921600 write_flash 0x0 <plik>.bin
```

Pierwsze uruchomienie: sieć WiFi `LoRaTracker-AP`, hasło `1234567890`, panel <http://192.168.4.1>
— jak w oryginale CA2RXU. Ponowne wejście do panelu: 3× szybko klik kulki.

## Budowanie ze źródeł

[PlatformIO](https://platformio.org/), środowisko `ttgo_t_deck_plus`:

```
pio run -e ttgo_t_deck_plus
```

Mapa offline jest budowana osobno z danych OpenStreetMap narzędziami w katalogu
[`narzedzia/`](narzedzia/) (`pobierz_osm.py`, `buduj_mape.py`) i wgrywana na własną partycję
(`variants/ttgo_t_deck_plus/partitions_mapa.csv`).

Testy na PC: [`test_pocsag/`](test_pocsag/) (koder / dekoder POCSAG) i [`test_voice/`](test_voice/)
(protokół wiadomości głosowych + Codec2).

## Sprzęt i ograniczenia

- **LILYGO T-Deck Plus 433 MHz** (ESP32-S3, 16 MB flash, 8 MB PSRAM, SX1262, GPS u-blox).
  Wariant `ttgo_t_deck_pro` (e-papier) jest wcześniejszy — ma tylko tryb POCSAG i nie był sprawdzany
  z nowymi trybami.
- Radio LoRa jest jedno: w POCSAG, GŁOS, WIDMO, Radio70, SSTV i dekoderze ISM tracker APRS stoi.
  Mapa i analizatory WiFi / BT radia nie zajmują.
- Odbiór APRS 2 m używa SX1262 poniżej jego zakresu i przez tor anteny 433 MHz — to eksperyment, słychać
  tylko silne stacje. Nie nadawaj na 2 m z tej płytki.
- Przeloty satelitów wymagają danych TLE — pobieranych przez WiFi (sieć domowa albo hotspot telefonu).
- Turbo i przekazywanie plików przez modem NPR wymagają eksperymentalnego firmware'u modemu, którego tu nie ma.
- SX1262 nie ma demodulatora OOK — dekoder ISM składa impulsy z siły sygnału, więc łapie mniej
  niż odbiornik SDR z rtl_433.
- Nadawanie (APRS, POCSAG, GŁOS, Radio70, SSTV) tylko z uprawnieniami krótkofalowca i na
  częstotliwościach, na których wolno Ci nadawać.

## Licencja i podziękowania

Projekt jest forkiem i zostaje na licencji **GPL-3.0** (jak oryginał) — patrz [LICENSE](LICENSE).

- **LoRa APRS Tracker** — Ricardo Guzman CA2RXU, [richonguzman/LoRa_APRS_Tracker](https://github.com/richonguzman/LoRa_APRS_Tracker) (GPL-3.0)
- **Codec2** — David Rowe VK5DGR i współtwórcy, port ESP32 [esp32_codec2](lib/esp32_codec2/) (LGPL-2.1)
- **rtl_433 / rtl_433_ESP** — dekodery czujników ISM ([lib/rtl433](lib/rtl433/), GPL-3.0)
- **radiosonde_auto_rx** — dekodery radiosond (GPL-3.0)
- **PicoSSTV** — Jonathan P Dawson, DSP odbioru SSTV ([lib/sstv](lib/sstv/), MIT)
- **ES7210** — sterownik Espressif ([lib/es7210](lib/es7210/), Espressif MIT)
- Pomysł nadawania fonii przez SX1262 — QOkka-DSP, SP8ESA
- **Sgp4** — Hopperpop, obliczanie przelotów satelitów ([lib/Sgp4](lib/Sgp4/), MIT)
- **Symbole APRS** — zestaw symboli aprs.fi, Heikki Hannikainen OH7LZB ([hessu/aprs-symbols](https://github.com/hessu/aprs-symbols))
- **Mapa świata** w Satelitach — [Natural Earth](https://www.naturalearthdata.com/) 1:110m (domena publiczna)
- **Protokół NPR** — zgodny z NPR-70 New Packet Radio, Guillaume F4HDK
- Mapa: © [OpenStreetMap](https://www.openstreetmap.org/copyright) contributors, ODbL

**Narzędzia:** program powstał z pomocą [Claude Code](https://claude.com/claude-code) (Anthropic) — asystent AI
do pisania kodu, testów na urządzeniu przez USB i dokumentacji.
