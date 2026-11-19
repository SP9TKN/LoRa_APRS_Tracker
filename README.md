# T-Deck Plus: LoRa APRS + POCSAG + Voice + Spectrum + SSTV + Radio70

> [!IMPORTANT]
> **🇵🇱 This firmware is in Polish.** All menus, screens, INFO pages, the web panel and the user
> manual are in Polish only.

**Extended version of the [CA2RXU LoRa APRS Tracker](https://github.com/richonguzman/LoRa_APRS_Tracker) for the LILYGO T-Deck Plus (433 MHz)** — changes by SP9TKN.

The LoRa APRS tracker works as in the original. Added: a **6. Dodatki** (Extras) menu with more than
a dozen modes, touch and trackball support, and a mobile-friendly web panel. Original CA2RXU description:
[README_CA2RXU.md](README_CA2RXU.md).

> 🇵🇱 Wersja polska: [README.pl.md](README.pl.md)

<p align="center"><img src="docs/photos/tdeck_plus_1.jpg" width="360" alt="LILYGO T-Deck Plus running this firmware"></p>

## Screenshots

Screenshots taken from the device over USB. Message contents and other stations' callsigns are blurred.

| | | |
|:---:|:---:|:---:|
| ![Main screen](docs/screenshots/01_main_screen.png)<br>**Main screen** | ![Map](docs/screenshots/02_map.png)<br>**Offline map (OpenStreetMap)** | ![Map with track](docs/screenshots/10_map_track.png)<br>**Map — own track and frames** |
| ![Map with stations](docs/screenshots/12_map_stations.png)<br>**Map — APRS stations and weather** | ![GPS info](docs/screenshots/09_gps_info.png)<br>**GPS info** | ![POCSAG](docs/screenshots/03_pocsag.png)<br>**POCSAG pager** |
| ![Voice](docs/screenshots/04_voice_codec2.png)<br>**Voice — Codec2 messages over LoRa** | ![Spectrum](docs/screenshots/05_spectrum.png)<br>**Spectrum analyzer** | ![Radio70](docs/screenshots/06_radio70_fm.png)<br>**Radio70 — FM on the SX1262** |
| ![SSTV](docs/screenshots/11_sstv_screen.png)<br>**SSTV — receive and transmit** | ![SSTV image](docs/screenshots/07_sstv_image.png)<br>**SSTV — image received on the T-Deck** | ![ISM](docs/screenshots/08_ism_weather.png)<br>**ISM decoder — 433 MHz sensors** |

## What this version adds

All modes are in **6. Dodatki**; the shortcut key from the main screen is given in brackets. On every
screen the **I** key opens an INFO page explaining keys, colours and touch.

| Mode | What it does |
|---|---|
| **Map** (M) | Offline map of Poland (OpenStreetMap): APRS stations with position history, own track and frames, station details, pinch zoom, track export to KML (Google Earth) |
| **POCSAG** (P) | POCSAG pager 512 / 1200 / 2400 bps — receive and transmit, list of 50 messages (kept after restart), own RIC, group RIC, replies |
| **Voice** (V) | Codec2 voice messages (700C … 3200) sent as LoRa packets, also via digipeater |
| **Spectrum** (W) | Spectrum analyzer with waterfall, S-meter and **fox-hunting map**, PMR / dPMR / 70 cm scanner, **radiosonde decoder** (RS41, M20, M10, DFM) |
| **Radio70** (R) | FM receive and transmit using the SX1262 LoRa chip: channels, memories, squelch, power setting |
| **SSTV** (S) | Receive (from Radio70 or the microphone) and transmit SSTV images: Martin M1, Scottie S1, Robot 36, PD90 with VIS header |
| **ISM decoder** (T) | 433 MHz temperature sensors, weather stations and remotes (rtl_433 decoders), weather charts, 24 h list |
| **GPS info** (G) | Sky view (all GNSS systems), position, altitude, speed, Maidenhead locator |
| **WiFi / BT analyzer** | 2.4 GHz WiFi networks and Bluetooth LE devices (including trackers) |

**Changes to the tracker itself:** Polish menus and messages, real satellite count, locator and course
on the main screen, UTC / Polish local time (DST handled), echo of own frames via digipeater, readable
packet decoder (weather, telemetry, objects), nearby stations with bearing, sounds through the speaker,
keyboard lock, flashlight, S.O.S. (Mic-E Emergency), web panel in Polish and usable on a phone.

Detailed user manual (Polish): [docs/INSTRUKCJA.md](docs/INSTRUKCJA.md).

## Flashing

A ready image is in **[Releases](../../releases)**: a single file written **at address 0x0**
(bootloader, partition table, firmware and map in one file).

> **Note:** flashing erases the T-Deck memory (callsign, LoRa profiles, track, messages). Save your
> configuration first: web panel → Administracja → Kopia zapasowa → Pobierz (backup download).

**From the browser, nothing to install:**

1. Chrome or Edge: <https://espressif.github.io/esptool-js/>
2. Connect the T-Deck with a USB-C data cable; baudrate 921600, **Connect**.
   If no port shows up: switch the T-Deck off, hold the trackball pressed, switch on and release (BOOT mode).
3. One row: Flash Address **0x0** and the file from Releases → **Program** (2–3 minutes).
4. **Switch the T-Deck off and on** with the power switch (the keyboard has its own MCU).

**From the command line:**

```
python -m esptool --chip esp32s3 --port COMx --baud 921600 write_flash 0x0 <file>.bin
```

First start: WiFi network `LoRaTracker-AP`, password `1234567890`, panel at <http://192.168.4.1>
— same as the original CA2RXU. To enter the panel again: click the trackball 3 times quickly.

## Building from source

[PlatformIO](https://platformio.org/), environment `ttgo_t_deck_plus`:

```
pio run -e ttgo_t_deck_plus
```

The offline map is built separately from OpenStreetMap data with the tools in
[`narzedzia/`](narzedzia/) (`pobierz_osm.py`, `buduj_mape.py`) and written to its own partition
(`variants/ttgo_t_deck_plus/partitions_mapa.csv`).

PC tests: [`test_pocsag/`](test_pocsag/) (POCSAG encoder / decoder) and [`test_voice/`](test_voice/)
(voice message protocol + Codec2).

## Hardware and limitations

- **LILYGO T-Deck Plus 433 MHz** (ESP32-S3, 16 MB flash, 8 MB PSRAM, SX1262, u-blox GPS).
  The `ttgo_t_deck_pro` variant (e-paper) is older — it only has the POCSAG mode and was not tested
  with the new modes.
- There is one LoRa radio: while in POCSAG, Voice, Spectrum, Radio70, SSTV or the ISM decoder the APRS
  tracker is paused. The map and the WiFi / BT analyzers do not use the radio.
- The SX1262 has no OOK demodulator — the ISM decoder rebuilds pulses from signal strength, so it
  catches less than an SDR receiver with rtl_433.
- Transmitting (APRS, POCSAG, Voice, Radio70, SSTV) only with an amateur radio licence and on
  frequencies you are allowed to use.

## License and credits

This project is a fork and stays under **GPL-3.0** (same as the original) — see [LICENSE](LICENSE).

- **LoRa APRS Tracker** — Ricardo Guzman CA2RXU, [richonguzman/LoRa_APRS_Tracker](https://github.com/richonguzman/LoRa_APRS_Tracker) (GPL-3.0)
- **Codec2** — David Rowe VK5DGR and contributors, ESP32 port [esp32_codec2](lib/esp32_codec2/) (LGPL-2.1)
- **rtl_433 / rtl_433_ESP** — ISM sensor decoders ([lib/rtl433](lib/rtl433/), GPL-3.0)
- **radiosonde_auto_rx** — radiosonde decoders (GPL-3.0)
- **PicoSSTV** — Jonathan P Dawson, SSTV receive DSP ([lib/sstv](lib/sstv/), MIT)
- **ES7210** — Espressif driver ([lib/es7210](lib/es7210/), Espressif MIT)
- Idea of voice transmission with the SX1262 — QOkka-DSP, SP8ESA
- Map: © [OpenStreetMap](https://www.openstreetmap.org/copyright) contributors, ODbL

**Tools:** developed with [Claude Code](https://claude.com/claude-code) (Anthropic) — AI assistant used
for coding, on-device testing over USB and documentation.
