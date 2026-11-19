/* E-papier T-Deck Pro (GDEQ031T10 240x320, pion) - SP9TKN 2026
 *
 * This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 *
 * To samo API co display.cpp (displaySetup/displayShow/...), wiec menu trackera dziala bez zmian.
 * E-papier odswieza sie wolno (czesciowo ok. 0,7 s), dlatego ekran jest rysowany tylko wtedy,
 * gdy jego tresc sie zmienila: od razu po klawiszu / zmianie menu / komunikacie, a ekran glowny
 * (zegar, GPS) najwyzej co 30 s. Pelne odswiezenie (czyszczenie duchow) co 20 czesciowych.
 */

#include "board_pinout.h"

#ifdef HAS_EPAPER

#include <SPI.h>
#include <GxEPD2_BW.h>
#include <Fonts/FreeMonoBold9pt7b.h>
#include <Fonts/FreeMonoBold12pt7b.h>
#include <logger.h>
#include <TimeLib.h>
#include "custom_characters.h"
#include "configuration.h"
#include "station_utils.h"
#include "epaper_utils.h"
#include "display.h"

#define SYMBOL_HEIGHT 14
#define SYMBOL_WIDTH  16

extern Configuration    Config;
extern Beacon           *currentBeacon;
extern int              menuDisplay;
extern uint32_t         menuTime;
extern bool             bluetoothConnected;
extern logging::Logger  logger;

GxEPD2_BW<GxEPD2_310_GDEQ031T10, GxEPD2_310_GDEQ031T10::HEIGHT> epd(GxEPD2_310_GDEQ031T10(EPD_CS_PIN, EPD_DC_PIN, EPD_RST_PIN, EPD_BUSY_PIN));

const char* symbolArray[]     = { "[", ">", "j", "b", "<", "s", "u", "R", "v", "(", ";", "-", "k",
                                "C", "a", "Y", "O", "'", "=", "y", "U", "p", "_", ")"};
int   symbolArraySize         = sizeof(symbolArray)/sizeof(symbolArray[0]);
const uint8_t *symbolsAPRS[]  = {runnerSymbol, carSymbol, jeepSymbol, bikeSymbol, motorcycleSymbol, shipSymbol,
                                truck18Symbol, recreationalVehicleSymbol, vanSymbol, carsateliteSymbol, tentSymbol,
                                houseSymbol, truckSymbol, canoeSymbol, ambulanceSymbol, yatchSymbol, baloonSymbol,
                                aircraftSymbol, trainSymbol, yagiSymbol, busSymbol, dogSymbol, wxSymbol, wheelchairSymbol};

int         lastMenuDisplay         = 0;
uint8_t     screenBrightness        = 1;
bool        symbolAvailable         = true;

namespace {

    const uint32_t  EPD_SPI_HZ              = 2000000;      // jak program fabryczny LilyGO (SPI wspolne z LoRa)
    const uint32_t  MAIN_SCREEN_INTERVAL    = 30000;
    const uint32_t  MENU_LIVE_INTERVAL      = 5000;
    const uint8_t   FULL_REFRESH_EVERY      = 20;
    const uint32_t  FULL_REFRESH_MS         = 15UL * 60UL * 1000UL;
    const int       BODY_FIRST_BASELINE     = 52;
    const int       BODY_LINE_SPACING       = 20;
    const int       BODY_CHARS              = 21;

    String      lastContent;
    uint32_t    lastRefresh     = 0;
    uint32_t    lastFullRefresh = 0;
    int         lastShownMenu   = -12345;
    uint8_t     partialCount    = 0;
    bool        firstPush       = true;
    void        (*busyService)() = nullptr;

    void busyCallback(const void*) {
        if (busyService) busyService();
        delay(1);
    }

    void drawSymbolScaled(int x, int y, const uint8_t* bitmap) {   // symbol 16x14 powiekszony 2x, bialy na czarnym pasku
        const int bytesPerRow = (SYMBOL_WIDTH + 7) / 8;
        for (int j = 0; j < SYMBOL_HEIGHT; j++) {
            for (int i = 0; i < SYMBOL_WIDTH; i++) {
                uint8_t b = pgm_read_byte(&bitmap[j * bytesPerRow + i / 8]);
                if (b & (0x80 >> (i & 7))) epd.fillRect(x + 2 * i, y + 2 * j, 2, 2, GxEPD_WHITE);
            }
        }
    }

    int mainScreenSymbol() {    // -1 = brak, inaczej indeks w symbolsAPRS, 1000 = bluetooth
        if (menuDisplay != 0 || !Config.display.showSymbol) return -1;
        int symbol = 100;
        for (int i = 0; i < symbolArraySize; i++) {
            if (currentBeacon->symbol == symbolArray[i]) {
                symbol = i;
                break;
            }
        }
        symbolAvailable = symbol != 100;
        const auto time_now = now();
        if (bluetoothConnected && time_now % 10 >= 5) return 1000;
        return symbolAvailable ? symbol : -1;
    }

    void drawBodyLine(const String& line, int& y) {
        String text = line;
        if (text.length() == 0) {
            y += BODY_LINE_SPACING;
            return;
        }
        while (text.length() > 0 && y <= epd.height() - 4) {
            String chunk = text.substring(0, BODY_CHARS);
            epd.setCursor(2, y);
            epd.print(chunk);
            text = text.substring(BODY_CHARS);
            y += BODY_LINE_SPACING;
        }
    }

    void drawScreen(const String& header, const String* const lines[], int count, int symbol) {
        epd.fillScreen(GxEPD_WHITE);
        epd.fillRect(0, 0, epd.width(), 31, GxEPD_BLACK);
        epd.setFont(&FreeMonoBold12pt7b);
        epd.setTextColor(GxEPD_WHITE);
        epd.setCursor(3, 22);
        epd.print(header);
        if (symbol == 1000) {
            drawSymbolScaled(epd.width() - 2 * SYMBOL_WIDTH - 3, 1, bluetoothSymbol);
        } else if (symbol >= 0) {
            drawSymbolScaled(epd.width() - 2 * SYMBOL_WIDTH - 3, 1, symbolsAPRS[symbol]);
        }
        epd.setFont(&FreeMonoBold9pt7b);
        epd.setTextColor(GxEPD_BLACK);
        int y = BODY_FIRST_BASELINE;
        for (int i = 0; i < count; i++) drawBodyLine(*lines[i], y);
    }

    void showLines(const String& header, const String* const lines[], int count, int wait) {
        int symbol = mainScreenSymbol();
        String content = header;
        for (int i = 0; i < count; i++) {
            content += '\n';
            content += *lines[i];
        }
        content += '\n';
        content += String(symbol);

        uint32_t nowMs = millis();
        bool changed = content != lastContent;
        if (changed) {
            bool immediate = wait > 0 || menuDisplay != lastShownMenu || (nowMs - menuTime) < 3000 || firstPush;
            uint32_t interval = (menuDisplay == 0) ? MAIN_SCREEN_INTERVAL : MENU_LIVE_INTERVAL;
            if (immediate || nowMs - lastRefresh >= interval) {
                drawScreen(header, lines, count, symbol);
                EPAPER_Utils::push();
                lastContent     = content;
                lastShownMenu   = menuDisplay;
            }
        }
        lastMenuDisplay = menuDisplay;
        if (wait > 0) delay(wait);
    }

}

namespace EPAPER_Utils {

    Adafruit_GFX& gfx() { return epd; }
    int  width()        { return epd.width(); }
    int  height()       { return epd.height(); }
    void clear()        { epd.fillScreen(GxEPD_WHITE); }
    void invalidate()   { lastContent = ""; lastShownMenu = -12345; }

    void setBusyService(void (*service)()) { busyService = service; }

    void push(bool forceFull) {
        uint32_t nowMs = millis();
        bool full = forceFull || firstPush || partialCount >= FULL_REFRESH_EVERY || (nowMs - lastFullRefresh) > FULL_REFRESH_MS;
        epd.setFullWindow();
        if (full) {
            epd.display(false);         // po pelnym GxEPD2 sam wylacza zasilanie panelu
            partialCount    = 0;
            lastFullRefresh = millis();
            firstPush       = false;
        } else {
            epd.display(true);
            epd.powerOff();             // bez RST nie wolno hibernate(): panel by sie nie obudzil
            partialCount++;
        }
        lastRefresh = millis();
    }

    void fontSmall()    { epd.setFont(nullptr); epd.setTextSize(1); }
    void fontNormal()   { epd.setFont(&FreeMonoBold9pt7b); epd.setTextSize(1); }
    void fontBig()      { epd.setFont(&FreeMonoBold12pt7b); epd.setTextSize(1); }

    void textAt(int x, int baseline, const String& text, bool inverted) {
        epd.setTextColor(inverted ? GxEPD_WHITE : GxEPD_BLACK);
        epd.setCursor(x, baseline);
        epd.print(text);
        epd.setTextColor(GxEPD_BLACK);
    }

    void bar(int y, int h, const String& text, bool smallFont) {
        epd.fillRect(0, y, epd.width(), h, GxEPD_BLACK);
        if (smallFont) {
            fontSmall();
            textAt(3, y + (h - 8) / 2, text, true);      // czcionka 6x8: kursor = lewy gorny rog
        } else {
            fontNormal();
            textAt(3, y + h - 6, text, true);
        }
    }

}

void displaySetup() {
    STATION_Utils::loadIndex(2);    // jasnosc (bez znaczenia dla e-papieru, dla zgodnosci)
    SPI.begin(RADIO_SCLK_PIN, RADIO_MISO_PIN, RADIO_MOSI_PIN);
    epd.epd2.selectSPI(SPI, SPISettings(EPD_SPI_HZ, MSBFIRST, SPI_MODE0));
    epd.init(0, true, 2, false);
    epd.epd2.setBusyCallback(busyCallback);
    epd.setRotation(Config.display.turn180 ? 2 : 0);
    epd.setTextWrap(false);
    epd.setTextColor(GxEPD_BLACK);
    epd.fillScreen(GxEPD_WHITE);
}

void displayToggle(bool toggle) {
    (void)toggle;   // e-papier trzyma obraz bez zasilania: nic do wylaczania
}

void displayShow(const String& header, const String& line1, const String& line2, int wait) {
    const String* const lines[] = {&line1, &line2};
    showLines(header, lines, 2, wait);
}

void displayShow(const String& header, const String& line1, const String& line2, const String& line3, const String& line4, const String& line5, int wait) {
    const String* const lines[] = {&line1, &line2, &line3, &line4, &line5};
    showLines(header, lines, 5, wait);
}

void startupScreen(uint8_t index, const String& version) {
    String workingFreq = "LoRa Freq [";
    switch (index) {
        case 0: workingFreq += "EU]"; break;
        case 1: workingFreq += "PL]"; break;
        case 2: workingFreq += "UK]"; break;
        case 3: workingFreq += "US]"; break;
    }
    displayShow(" LoRa APRS", "     (TRACKER)", workingFreq, "T-Deck Pro + POCSAG", "", "CA2RXU " + version, 3000);
    logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "Main", "RichonGuzman (CA2RXU) --> LoRa APRS Tracker/Station");
    logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "Main", "Version: %s", version);
}

#endif
