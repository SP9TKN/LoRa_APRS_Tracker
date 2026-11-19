# T-Deck Plus: LoRa APRS + POCSAG + GŁOS + WIDMO + SSTV + Radio70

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

## Co dodaje ta wersja

Wszystkie tryby są w **6. Dodatki**; w nawiasie skrót z ekranu głównego. Na każdym ekranie klawisz
**I** otwiera stronę INFO z objaśnieniem klawiszy, kolorów i dotyku.

| Tryb | Co robi |
|---|---|
| **Mapa** (M) | Mapa Polski bez internetu (OpenStreetMap): stacje APRS z historią pozycji, Twój ślad i Twoje ramki, opis stacji, zoom palcami, eksport śladu do KML (Google Earth) |
| **POCSAG** (P) | Pager POCSAG 512 / 1200 / 2400 bit/s — odbiór i nadawanie, lista 50 wiadomości (zostaje po restarcie), mój RIC, RIC grupowy, odpowiedzi |
| **GŁOS** (V) | Wiadomości głosowe Codec2 (700C … 3200) wysyłane pakietami LoRa, także przez digipeater |
| **WIDMO** (W) | Analizator widma z wodospadem, miernik i **mapa lisa** (szukanie nadajnika), skaner PMR / dPMR / 70 cm, dekoder radiosond **SONDA** (RS41, M20, M10, DFM) |
| **Radio70** | Odbiór i nadawanie FM na układzie LoRa SX1262: kanały, pamięci, blokada szumów, regulacja mocy |
| **SSTV** | Odbiór (z Radio70 lub mikrofonu) i nadawanie obrazów SSTV: Martin M1, Scottie S1, Robot 36, PD90 z nagłówkiem VIS |
| **Dekoder ISM** (T) | Czujniki temperatury i stacje pogody 433 MHz, piloty (dekodery rtl_433), wykresy pogody, lista 24 h |
| **Informacje GPS** (G) | Satelity na niebie (wszystkie systemy), pozycja, wysokość, prędkość, lokator |
| **Analizator WiFi / BT** | Sieci WiFi 2,4 GHz i urządzenia Bluetooth LE (także lokalizatory) |

**Zmiany w samym trackerze:** polskie menu i komunikaty, prawdziwa liczba satelitów, lokator i kurs
na ekranie głównym, czas UTC / PL (zima / lato), echo własnych ramek przez digipeater, czytelny
dekoder pakietów (pogoda, telemetria, obiekty), stacje w pobliżu z azymutem, dźwięki przez głośnik,
blokada klawiatury, latarka, S.O.S. (Mic-E Emergency), panel WWW po polsku i czytelny na telefonie.

Szczegółowa instrukcja obsługi: [docs/INSTRUKCJA.md](docs/INSTRUKCJA.md).

## Wgrywanie

Gotowy plik jest w zakładce **[Releases](../../releases)**: jeden obraz wgrywany **od adresu 0x0**
(bootloader, partycje, program i mapa w jednym pliku).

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
