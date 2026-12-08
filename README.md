# T-Deck Plus: LoRa APRS + Routes & 2D navigation + POCSAG + Voice + Spectrum + SSTV + MESH + Satellites + NPR

> [!IMPORTANT]
> **🇵🇱 This firmware is in Polish.** All menus, screens, INFO pages, the web panel and the user
> manual are in Polish only.

**Extended version of the [CA2RXU LoRa APRS Tracker](https://github.com/richonguzman/LoRa_APRS_Tracker) for the LILYGO T-Deck Plus (433 MHz)** — changes by SP9TKN.

The LoRa APRS tracker works as in the original. Added: a **6. Dodatki** (Extras) menu with more than
a dozen modes, touch and trackball support, and a mobile-friendly web panel. Original CA2RXU description:
[README_CA2RXU.md](README_CA2RXU.md).

> 🇵🇱 Wersja polska: [README.pl.md](README.pl.md)

<p align="center"><img src="docs/photos/tdeck_plus_1.jpg" width="360" alt="LILYGO T-Deck Plus running this firmware"></p>

## New in v2026-12-08

- **Experimental TOCALL `APZTKN`:** every APRS packet of this firmware (position, status, messages, telemetry, SOS,
  voice) is sent to `APZTKN` instead of `APLRT1` of the original CA2RXU tracker, so APRS device statistics
  (e.g. aprs.fi) do not count this modified firmware as the original tracker. `APZ…` is the experimental range;
  other boards built from this code keep `APLRT1`.

## New in v2026-12-05

![Routes and GPX in the web panel](docs/screenshots/34_web_gpx.jpg)

### GPX (e.g. Mapy.cz) in the web panel
- **Open GPX from the computer** — view a GPX file (tracks, planned routes, waypoints) on the T-Deck's offline
  map with statistics, chart, table, CSV and PNG image, without uploading it.
- **Send GPX to the T-Deck** — the page converts the GPX to KML (the T-Deck itself keeps reading KML) and the
  T-Deck stores it as a route; files with more than 25 000 points are thinned before the upload.
- **GPX** next to **KML** for every route in the list, **Download GPX** in the route viewer and
  **Whole GPS track (GPX)**.
- **Generate KML / Generate GPX** for a file opened from the computer — a KML ↔ GPX converter in the browser.
- GPX 1.1 with time, elevation, satellites, HDOP, speed and course (Garmin TrackPointExtension v2), checked
  against the GPX 1.1 schema. Mapy.cz imports and exports only GPX; a GPX with time can be saved there as an
  activity.

### Routes and trips
- **Trips are split by time:** a GPS outage of up to 15 minutes (tunnel, lost fix) no longer cuts a trip, so the
  trip ends where you really arrived; positions without a fix (HDOP 25.4 or 0 satellites) and jumps faster than
  200 km/h are ignored.
- A trip saved as a route disappears from the list of trips.
- Saving a trip no longer adds the end of the previous drive (the operating-time counter repeated values after
  switching off with the power switch).
- Deleting a trip (**K**) takes about half a second instead of ~30 s; "Saving route…" is shown while saving.
- **The map screen is live only:** navigation (**V**) and replay (**O**) start from a saved route in ROUTES
  (map → **R**); **V** on the plain map only shows a hint.

### Web panel in Radio70, SSTV and APRS 2 m
- Fixed: with the web panel open, Radio70, the 2 m receiver, SSTV and APRS 2 m ran the WiFi out of DMA memory and
  the network stopped responding until WiFi was switched off and on. The noise-reduction buffer moved to PSRAM,
  the ISM decoder task is released on exit, the web server uses PSRAM while the radio engine runs and the WiFi
  buffers are limited: the minimum free DMA memory with the panel open in Radio70 went from 0.8 KB to ~13 KB.
  All 18 screens were tested from the web panel.

### Trackball
- **Configuration → Trackball: typing only** now blocks only rolling — clicks always work (single, double,
  triple for the web panel / WiFi menu, long press).

## New in v2026-11-30

### Routes (KML) and 2D navigation

| | | |
|:---:|:---:|:---:|
| ![Routes](docs/screenshots/20_routes_list.png)<br>**ROUTES — saved routes and trips** | ![Route details](docs/screenshots/21_route_details.png)<br>**Details — speed and altitude profile** | ![Route map](docs/screenshots/22_route_map.png)<br>**Route on the map, coloured by speed** |
| ![Replay heading up](docs/screenshots/23_replay_heading_up.png)<br>**Replay — heading up (map rotates)** | ![Replay north up](docs/screenshots/24_replay_north_up.png)<br>**Replay — north up** | ![Live navigation](docs/screenshots/25_live_navigation.png)<br>**Navigation view** |
| ![Save recording](docs/screenshots/26_recording_save.png)<br>**Saving a recorded route** | ![Navigation along a route](docs/screenshots/27_navigation_along_route.png)<br>**Navigation along a saved route** | ![Trackball option](docs/screenshots/29_trackball_option.png)<br>**Configuration → Trackball** |

- **ROUTES** (map → **R**): saved routes (orange dot) and trips taken automatically from your own GPS track
  (green dot, a new trip starts after a stop longer than 15 minutes). **N** starts / stops recording — the
  recording gets a name typed on the keyboard and is stored in the T-Deck; **Z** saves any trip permanently;
  **K** deletes a saved route or a single trip (with a question; the rest of the track stays).
- **KML is decoded on the T-Deck itself:** `gx:Track` with time, altitude and every data array (speed, course,
  satellites, HDOP, heart rate, …), `LineString`, `MultiTrack`, named points with descriptions, folders, CDATA.
  Speed units in the file are detected automatically (km/h, m/s or knots — compared with the speed calculated
  from the points); without speed in the file it is calculated. Routes are stored compactly (~11 bytes per point).
- **Details:** date and times, total and moving time, distance, average / moving / max speed, altitude range,
  climbs and descents, data fields in the file, speed profile (colours) with altitude (white line).
- **Replay as 2D navigation** (**O**): the marker follows the route at the recorded pace; **ENTER** pause,
  **Y / U** slower / faster (×1 … ×200), **A / D** one minute back / forward, stops longer than a minute are
  skipped. Big speed, time, date, course and altitude of the point at the top; the driven part is coloured,
  the rest dimmed.
- **P = north up or adaptive north:** with adaptive north the map rotates smoothly with the direction of travel
  (from 5 km/h) and keeps the last heading when stopped; a compass in the corner shows north, labels stay level.
- **Navigation along a saved route** (ROUTES → **V**): the same view from GPS — speed, course, distance and
  time since start, the distance to the end and the distance from the route (since v2026-12-05 no longer under
  **V** on the plain map).

### Web panel: routes and KML

| | |
|:---:|:---:|
| ![Web route viewer](docs/screenshots/31_web_route_viewer.jpg)<br>**Files → Routes and KML — route on the T-Deck map** | ![Exported image](docs/screenshots/33_route_image_1080x1920.jpg)<br>**"Save PNG image" — phone format** |

![Exported image 1920x1080](docs/screenshots/32_route_image_1920x1080.jpg)

- List of routes from the T-Deck with **Show**, **KML**, **Save** and **Delete**; **Send KML to the T-Deck**
  (the T-Deck decodes it and stores it as a route); **Open KML from the computer** works without uploading
  (also `.kmz`).
- The viewer draws the route on **the T-Deck's own offline map** (works without internet, also on the
  T-Deck's access point): colour by speed or altitude, statistics, speed and altitude chart, hovering the
  route or the chart shows every value of the point, replay, table of all points and CSV export.
- **Save PNG image:** 1920×1080, 1080×1080, 1080×1920 (phone) or 3840×2160 — map with the coloured route,
  title, date, statistics, legend and chart.
- KML downloaded from the T-Deck contains time, altitude, speed, course and every data array — Google Earth
  shows the time slider.

### Other new modules since 2026-11-20

| | |
|:---:|:---:|
| ![NPR](docs/screenshots/30_npr.png)<br>**NPR — file transfer, 2GFSK 300 kb/s** | ![Configuration](docs/screenshots/28_config_power_trackball.png)<br>**Configuration — LoRa power and trackball** |

- **MESH** (**E**): receiver for **Meshtastic and MeshCore** at the same time (receive only) — the preset is
  found automatically; node list with telemetry, messages from public channels (with reactions and replies),
  packets, node history and a map of nodes; 500 nodes kept after restart.
- **SATELLITES** (**Z**): amateur satellites from TLE (downloaded over WiFi from CelesTrak) — next passes,
  live azimuth / elevation / distance / Doppler, polar plot, pass screen with the elevation chart, world map
  with the footprint and ground track; **R** listens to an FM satellite in Radio70 and **Z** receives SSTV
  from a satellite, both with automatic Doppler correction.
- **APRS 2 m** (**A**, experimental): APRS AFSK 1200 on 144.800 MHz received directly by the SX1262 —
  outside its specification and through the 433 MHz antenna path, so only strong stations; station list
  with APRS symbols, packets, messages, map. **U** = FM receiver for 2 m, **N** = list of LoRa APRS stations
  with symbols.
- **Web app** (Configuration → WiFi / WWW or 3× trackball click): live view of the T-Deck screen, buttons
  generated from the screen's shortcut bar with descriptions, the T-Deck keyboard, trackball and touch;
  **Files** (SSTV images, routes, KML), **WiFi** (home networks — the panel is reachable in your home
  network too), the original configuration panel.
- **NPR — New Packet Radio** (web panel → NPR): the T-Deck works in an NPR-70 compatible network as a client
  or master — 2GFSK 100 / 180 / 300 kb/s, IP over radio, chat with delivery confirmation and file transfer,
  T-Deck ↔ T-Deck and with NPR-70 / NPRv2 modems. **Turbo** between two T-Decks: GFSK 300 kb/s point-to-point,
  ~30 kB/s. Turbo and relaying through a modem need an experimental modem firmware that is **not** part of
  this repository — with a standard modem the T-Deck uses normal NPR. An experimental STNC client for
  NPRv2 modems is on the `/modem` page.
- **Configuration → LoRa power** (10 / 14 / 17 / 20 / 22 dBm, applied at once, kept per LoRa profile) and
  **Configuration → Trackball: always / typing only** — with *typing only* rolling the trackball works only
  when typing text (callsign, message, status, frequency, password, route name), so shocks in a car do not
  move maps and menus; clicks always work (since v2026-12-05). Touch and the web panel are not affected.
- **More space and reliability:** new flash layout (program area 5.75 MB) and a more compact map format
  (TDMAP03, same content, ~19 % smaller); every write to the internal file system is verified; a freeze
  in APRS 2 m fixed; main loop watchdog with the restart reason logged.

## Screenshots

Screenshots taken from the device over USB. Message contents and other stations' callsigns are blurred; routes
in the screenshots are test data.

| | | |
|:---:|:---:|:---:|
| ![Main screen](docs/screenshots/01_main_screen.png)<br>**Main screen** | ![Map](docs/screenshots/02_map.png)<br>**Offline map (OpenStreetMap)** | ![Map with track](docs/screenshots/10_map_track.png)<br>**Map — own track and frames** |
| ![Map with stations](docs/screenshots/12_map_stations.png)<br>**Map — APRS stations and weather** | ![GPS info](docs/screenshots/09_gps_info.png)<br>**GPS info** | ![POCSAG](docs/screenshots/03_pocsag.png)<br>**POCSAG pager** |
| ![Voice](docs/screenshots/04_voice_codec2.png)<br>**Voice — Codec2 messages over LoRa** | ![Spectrum](docs/screenshots/05_spectrum.png)<br>**Spectrum analyzer** | ![Radio70](docs/screenshots/06_radio70_fm.png)<br>**Radio70 — FM on the SX1262** |
| ![SSTV](docs/screenshots/11_sstv_screen.png)<br>**SSTV — receive and transmit** | ![SSTV image](docs/screenshots/07_sstv_image.png)<br>**SSTV — image received on the T-Deck** | ![ISM](docs/screenshots/08_ism_weather.png)<br>**ISM decoder — 433 MHz sensors** |

### Fox hunting, PMR scanner and radiosondes

| | | |
|:---:|:---:|:---:|
| ![PMR scanner](docs/screenshots/13_pmr_scanner.png)<br>**PMR446 scanner** | ![Fox meter](docs/screenshots/14_fox_meter.png)<br>**Signal meter / fox** | ![Fox map](docs/screenshots/15_fox_map.png)<br>**Fox map — signal strength heatmap** |
| ![Radiosonde](docs/screenshots/16_radiosonde.png)<br>**SONDA — radiosonde decoder** | ![Radiosonde map](docs/screenshots/17_radiosonde_map.png)<br>**SONDA — flight track on the map** | |

- **Scanner** (in Spectrum: **C**, **N** changes the list): PMR446 (16 channels) and dPMR446 (32 channels) —
  stops on an active channel and continues after 2 s of silence; 70 cm and radiosonde band sweeps list
  signals above the squelch. Up/down selects, **Z** skips a channel, **ENTER** opens the meter on it.
- **Signal meter / fox** (Spectrum: **M**): large dBm reading with S-meter scale, 15 s history, adjustable
  squelch with BIP / tone sound (faster / higher = stronger), attenuator (**J / K**) measured automatically,
  relative mode (**Z**) for direction finding, 3 fox memories (**Y / L**).
- **Fox map** (meter: **M**): every second, while the fox is transmitting, the strongest reading is stored
  in an ~11 × 11 m cell at your GPS position. Fixed colour scale every 10 dB (violet below −110 dBm …
  red above −40 dBm), white diamond = strongest place; the top bar shows the best reading with its
  distance and bearing. The hunt is saved in the T-Deck (up to 20 000 cells); **K** starts a new hunt.
- **SONDA** (Spectrum: **R** on the marker, or **G** from the scanner list): RS41, M20, M10 / M10+,
  DFM-09/17 — type and polarity found automatically. Serial number, frame, battery, satellites, UTC time,
  position, altitude, climb rate, speed and course; with own GPS also distance, bearing and elevation.
  **M** shows the flight track on the map; the last position is remembered.

### Racing game — top-down cars on real streets, multiplayer over radio

| | |
|:---:|:---:|
| ![Racing](docs/screenshots/18_racing.png)<br>**Race on streets from the offline map** | ![Racing lobby](docs/screenshots/19_racing_lobby.png)<br>**Lobby — players who joined by radio** |

- The track is a 2 × 2 km board drawn from the offline map around your GPS position (without GPS: the
  nearest town, **M** in the game menu picks another town), with 6 checkpoints on the roads and a
  start/finish line. Grass and dirt roads are slower.
- **Training** with two computer opponents that follow the roads, or a **race of 2–4 T-Decks over
  radio**: one player hosts, the others join (**D**), the countdown starts on all of them at once and
  everyone sees the same results.
- Radio link: **GFSK 50 kbit/s on 434.300 MHz, 10 mW** (ISM band, under 10 % transmit time — measured
  ~4 % for the host). The host sends the state of all cars 10 times per second and polls one player,
  who replies at once — nobody transmits at the same time. LoRa APRS pauses during the game.
- Cars collide and bounce, engine sound with gear changes, tyre squeal when sliding, crash sound.

## What this version adds

All modes are in **6. Dodatki**; the shortcut key from the main screen is given in brackets. On every
screen the **I** key opens an INFO page explaining keys, colours and touch.

| Mode | What it does |
|---|---|
| **Map** (M) | Offline map of Poland (OpenStreetMap): APRS stations with position history, own track and frames, station details, pinch zoom, track export to KML (Google Earth) |
| **POCSAG** (P) | POCSAG pager 512 / 1200 / 2400 bps — receive and transmit, list of 50 messages (kept after restart), own RIC, group RIC, replies |
| **Voice** (V) | Codec2 voice messages (700C … 3200) sent as LoRa packets, also via digipeater |
| **Spectrum** (W) | Spectrum analyzer with waterfall, S-meter and **fox-hunting map**, PMR / dPMR / 70 cm scanner (**R** = listen to the selected channel in Radio70), **radiosonde decoder** (RS41, M20, M10, DFM) |
| **Radio70** (R) | FM receive and transmit using the SX1262 LoRa chip: channels, memories, squelch (SQL), power setting |
| **SSTV** (S) | Receive (from Radio70 or the microphone) and transmit SSTV images: Martin M1, Scottie S1, Robot 36, PD90 with VIS header; frequency memories shared with Radio70 |
| **ISM decoder** (T) | Temperature sensors, weather stations and remotes: **N** = frequency (433.92 / 433.42 / 868.3 / 315 MHz), **F** = modulation on that frequency — OOK (rtl_433 decoders), FSK Bresser 7-in-1, FSK Ecowitt / Fine Offset; weather charts, 24 h list |
| **Racing** (J) | Top-down car race on real streets from the map: training with computer opponents or 2–4 T-Decks over radio (see above) |
| **Routes** (map → R) | Saved routes and trips from the GPS track, KML decoded on the T-Deck, recording, replay as 2D navigation, navigation along a route (see above) |
| **Navigation** (map → V) | Live 2D navigation from GPS with north up or adaptive north |
| **MESH** (E) | Meshtastic and MeshCore receiver: nodes, messages, packets, node map |
| **Satellites** (Z) | Passes, live azimuth / elevation / Doppler, world map, FM and SSTV reception with Doppler correction |
| **APRS 2 m** (A) | Experimental APRS 144.800 MHz receiver on the SX1262; **U** = 2 m FM receiver; **N** = LoRa station list |
| **GPS info** (G) | Sky view (all GNSS systems), position, altitude, speed, Maidenhead locator |
| **WiFi / BT analyzer** | 2.4 GHz WiFi networks and Bluetooth LE devices (including trackers) |

**Changes to the tracker itself:** Polish menus and messages, real satellite count, locator and course
on the main screen, UTC / Polish local time (DST handled), echo of own frames via digipeater, readable
packet decoder (weather, telemetry, objects), nearby stations with bearing, sounds through the speaker,
keyboard lock, flashlight, S.O.S. (Mic-E Emergency), web panel in Polish and usable on a phone.

**Changes on 2026-11-20:** racing game; ISM decoder keys reorganised (N frequency, F modulation, no
mixed mode); Spectrum scale keys: **Y / J** = smaller / lower trace, **U / K** = larger / higher;
"SQL" instead of "blokada" on all screens; scanner **R** → Radio70, scanner SQL on **K / L**; SSTV
frequency entry **F** then **M** = Radio70 memories; Radio70 / SSTV settings no longer flicker or wait
for the next transmission; voice messages work again after using the ISM decoder (memory); the map
ignores a single trackball step caused by vibration; reset reason logged for diagnostics.

Detailed user manual (Polish): [docs/INSTRUKCJA.md](docs/INSTRUKCJA.md).

## Controls

**Keyboard**
- **W S A D** work as the trackball (up, down, left, right); **ENTER** = next / confirm;
  **Q** or **Backspace** = back on every screen. When typing text (messages, callsign, frequency)
  W S A D and Q are ordinary letters.
- **I** on every screen opens an INFO page with keys, colours and touch explained.
- Digits and symbols: **Alt** + key (printed on the keys); **Shift + $** types `=`. In frequency and RIC
  fields letters work as digits: W E R S D F Z X C = 1…9, O = 0, M = decimal point.
- Main screen shortcuts: **M** map, **P** POCSAG, **V** voice, **W** spectrum, **R** Radio70, **S** SSTV,
  **T** ISM decoder, **G** GPS info, **J** racing, **E** MESH, **Z** satellites, **A** APRS 2 m,
  **U** 2 m receiver, **N** LoRa station list, **B** keyboard lock, **K** keyboard backlight,
  **L** flashlight; **D**, ENTER or trackball right = menu (digits 1–6 choose a menu item).

**Trackball** — up / down / left / right; in the tracker menu right = next, left = back;
click = down, long press = ENTER, double click = back.

**Touch** (main screen, menu, POCSAG, Voice, Spectrum, ISM decoder)
- swipe up / down / left / right = one trackball move in that direction (on the main screen right = menu);
- double tap = confirm (like ENTER); a single tap in the menu does nothing (no accidental changes);
- on-screen buttons on the main screen and in the menu: **Wyślij** (send beacon), **Menu**, **Wyjdź** (exit);
- a tap wakes the screen in ECO mode, closes the received-message popup and switches the flashlight off;
- *2. Konfiguracja → Dotyk*: touch outside the maps on / off, two-point touch calibration.

**Maps** (map, fox map, radiosonde map — touch always works here)
- **Z / X** zoom out / in (0.5 m … 4 km per pixel), trackball or **W S A D** pan, **C** centre on my
  position and follow, **N / B** next / previous station, **ENTER** details of the station nearest the
  centre, **K** clear my track and frames (with a question), **R** ROUTES (navigation and replay start there), **Q** exit;
- touch: tap a station or one of my frames = details, drag with one finger = pan,
  **pinch with two fingers = zoom** (the place under the fingers stays under the fingers).

**Routes and navigation** — list: **W / S** select, **ENTER** details, **M** map, **O** replay, **V** navigation
along the route, **N** record / stop and save, **Z** save a trip, **K** delete, **B / N** previous / next in the
details, **Q** back. Replay: **ENTER** pause, **Y / U** pace, **A / D** one minute back / forward, **Z / X** or
trackball up / down zoom, **P** north up / adaptive north.

**Racing** — **A / D** steer (each press turns for ~0.15 s; the T-Deck keyboard does not report key
release), **I** more throttle, **K** less throttle / brake (5 steps, the car keeps the chosen one),
**SPACE** handbrake (slide), **R** back to the last checkpoint, **Q** back. Game menu: **T** training,
**Z** host a race, **D** join a race, **K / L** laps, **M** another town, **V** sound volume.

## Flashing

A ready image is in **[Releases](../../releases)**: a single file written **at address 0x0**
(bootloader, partition table, firmware and map in one file). **Updating from the 2026-11-19 / 2026-11-20
releases:** the flash layout changed (bigger program area, new map format), so write the **full image at
0x0** once. Later updates: only the program file **at 0x10000** — settings, track, routes and messages stay.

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
- APRS 2 m reception uses the SX1262 below its specified range through the 433 MHz antenna path — it is an
  experiment and hears only strong stations. Do not transmit on 2 m with this board.
- Satellite passes need TLE data — downloaded over WiFi (home network or phone hotspot).
- Turbo and file relay through an NPR modem need an experimental modem firmware that is not included.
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
- **Sgp4** — Hopperpop, satellite prediction ([lib/Sgp4](lib/Sgp4/), MIT)
- **APRS symbols** — aprs.fi high-resolution symbol set by Heikki Hannikainen OH7LZB ([hessu/aprs-symbols](https://github.com/hessu/aprs-symbols))
- **World map** for satellites — [Natural Earth](https://www.naturalearthdata.com/) 1:110m coastline (public domain)
- **NPR protocol** — compatible with NPR-70 New Packet Radio by Guillaume F4HDK
- Map: © [OpenStreetMap](https://www.openstreetmap.org/copyright) contributors, ODbL

**Tools:** developed with [Claude Code](https://claude.com/claude-code) (Anthropic) — AI assistant used
for coding, on-device testing over USB and documentation.
