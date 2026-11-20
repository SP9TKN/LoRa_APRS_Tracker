# T-Deck Plus: LoRa APRS + POCSAG + GŁOS + WIDMO + SSTV + Radio70 + Wyścigi

> [!IMPORTANT]
> **🇵🇱 Program jest w języku polskim:** menu, ekrany, strony INFO, panel WWW i instrukcja.

**Rozszerzona wersja trackera LoRa APRS [CA2RXU](https://github.com/richonguzman/LoRa_APRS_Tracker) dla LILYGO T-Deck Plus (433 MHz)** — autor zmian: SP9TKN.

Zwykły tracker LoRa APRS działa jak w oryginale. Doszło menu **6. Dodatki** z kilkunastoma trybami,
polski interfejs, obsługa dotyku i kulki oraz panel WWW po polsku. Oryginalny opis projektu CA2RXU:
[README_CA2RXU.md](README_CA2RXU.md).

> 🇬🇧 English version: [README.md](README.md)

<p align="center"><img src="docs/photos/tdeck_plus_1.jpg" width="360" alt="LILYGO T-Deck Plus z tym programem"></p>

## Zrzuty ekranu

Zrzuty zrobione na T-Decku przez USB. Treść wiadomości i znaki innych stacji są zamazane.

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
  **T** dekoder ISM, **G** informacje GPS, **J** wyścigi, **B** blokada klawiatury, **K** podświetlenie
  klawiatury, **L** latarka; **D**, ENTER albo kulka w prawo = menu (cyfry 1–6 wybierają pozycję).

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
  środka, **K** = czyść mój ślad i ramki (z pytaniem), **Q** = wyjście;
- dotyk: stuknięcie w stację albo moją ramkę = opis, przeciąganie jednym palcem = przesuwanie,
  **dwa palce = zoom** (miejsce spod palców zostaje pod palcami).

**Wyścigi** — **A / D** skręt (każde naciśnięcie skręca ok. 0,15 s; klawiatura T-Decka nie zgłasza
puszczenia klawisza), **I** więcej gazu, **K** mniej gazu / hamulec (5 stopni, auto trzyma wybrany),
**SPACJA** ręczny (poślizg), **R** na ostatni punkt kontrolny, **Q** wstecz. Menu gry: **T** trening,
**Z** załóż wyścig, **D** dołącz, **K / L** okrążenia, **M** inne miasto, **V** głośność.

## Wgrywanie

Gotowy plik jest w zakładce **[Releases](../../releases)**: jeden obraz wgrywany **od adresu 0x0**
(bootloader, partycje, program i mapa w jednym pliku). **Aktualizacja z wydania 19.11.2026:** wystarczy
sam program **od adresu 0x10000** — ustawienia, ślad i wiadomości zostają.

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
- Mapa: © [OpenStreetMap](https://www.openstreetmap.org/copyright) contributors, ODbL

**Narzędzia:** program powstał z pomocą [Claude Code](https://claude.com/claude-code) (Anthropic) — asystent AI
do pisania kodu, testów na urządzeniu przez USB i dokumentacji.
