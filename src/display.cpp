/* Copyright (C) 2026 Ricardo Guzman - CA2RXU
 *
 * This file is part of LoRa APRS Tracker.
 *
 * LoRa APRS Tracker is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * LoRa APRS Tracker is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with LoRa APRS Tracker. If not, see <https://www.gnu.org/licenses/>.
 */

#include "board_pinout.h"
#ifndef HAS_EPAPER   // T-Deck Pro: src/display_epaper.cpp

#include <logger.h>
#include <Wire.h>
#include "custom_characters.h"
#include "custom_colors.h"
#include "configuration.h"
#include "station_utils.h"
#include "board_pinout.h"
#include "display.h"
#include "webapp_utils.h"            // 22.11: strona WWW w tle (naglowek sam sprawdza HAS_WEBAPP)
#include "keyboard_utils.h"
#include "TimeLib.h"
#include "utils.h"              // 15.11: czas UTC / PL
#include "build_date.h"         // BUILD_DATE_PL (tools/build_date.py przed kompilacja)


#ifdef HAS_TFT
    #include <TFT_eSPI.h>

    TFT_eSPI    tft     = TFT_eSPI();
    TFT_eSprite sprite  = TFT_eSprite(&tft);
    volatile uint32_t g_framePushN = 0;     // 22.11: licznik wyslan obrazu na TFT (strona WWW porownuje tylko po zmianie)
    inline void framePushed() { g_framePushN = g_framePushN + 1; }
    uint32_t displayFramePushes() { return g_framePushN; }    // 22.11: strona WWW - czy obraz sie zmienil

    #ifdef HELTEC_WIRELESS_TRACKER
        #define bigSizeFont     2
        #define smallSizeFont   1
        #define lineSpacing     12
        #define maxLineLength   26
    #endif
    #if defined(TTGO_T_DECK_GPS) || defined(TTGO_T_DECK_PLUS)
        #define color1  TFT_BLACK
        #define color2  0x0249
        #define green   0x1B08

        #define bigSizeFont     4
        #define normalSizeFont  2
        #define smallSizeFont   1
        #define lineSpacing     20
        #define maxLineLength   22

        extern String topHeader1;
        extern String topHeader1_1;
        extern String topHeader1_2;
        extern String topHeader1_3;
        extern String topHeader2;
    #endif
#else
    #include <Adafruit_GFX.h>

    #define ssd1306 //comment this line with "//" when using SH1106 screen instead of SSD1306

    #if defined(TTGO_T_Beam_S3_SUPREME_V3) || defined(TTGO_T_BEAM_1W)
        #undef ssd1306
    #endif
    #if defined(HELTEC_V3_GPS) || defined(HELTEC_V3_TNC) || defined(HELTEC_V3_2_GPS) || defined(HELTEC_V3_2_TNC)
        #define OLED_DISPLAY_HAS_RST_PIN
    #endif

    #ifndef HELTEC_WSL_V3_TNC
        #ifdef ssd1306
            #include <Adafruit_SSD1306.h>
            Adafruit_SSD1306 display(128, 64, &Wire, OLED_RST);
        #else
            #include <Adafruit_SH110X.h>
            Adafruit_SH1106G display(128, 64, &Wire, OLED_RST);
        #endif
    #endif
#endif

#define SYMBOL_HEIGHT 14
#define SYMBOL_WIDTH  16

extern Configuration    Config;
extern Beacon           *currentBeacon;
extern int              menuDisplay;
extern bool             bluetoothConnected;
extern bool             sosActive;
extern bool             flashlight;
extern uint32_t         refreshDisplayTime;

const char* symbolArray[]     = { "[", ">", "j", "b", "<", "s", "u", "R", "v", "(", ";", "-", "k",
                                "C", "a", "Y", "O", "'", "=", "y", "U", "p", "_", ")"};
int   symbolArraySize         = sizeof(symbolArray)/sizeof(symbolArray[0]);
const uint8_t *symbolsAPRS[]  = {runnerSymbol, carSymbol, jeepSymbol, bikeSymbol, motorcycleSymbol, shipSymbol,
                                truck18Symbol, recreationalVehicleSymbol, vanSymbol, carsateliteSymbol, tentSymbol,
                                houseSymbol, truckSymbol, canoeSymbol, ambulanceSymbol, yatchSymbol, baloonSymbol,
                                aircraftSymbol, trainSymbol, yagiSymbol, busSymbol, dogSymbol, wxSymbol, wheelchairSymbol};
// T-Beams bought with soldered OLED Screen comes with only 4 pins (VCC, GND, SDA, SCL)
// If your board didn't come with 4 pins OLED Screen and comes with 5 and one of them is RST...
// Uncomment Next Line (Remember ONLY if your OLED Screen has a RST pin). This is to avoid memory issues.
//#define OLED_DISPLAY_HAS_RST_PIN

int         lastMenuDisplay         = 0;
uint8_t     screenBrightness        = 1;    //from 1 to 255 to regulate brightness of screens
bool        symbolAvailable         = true;

extern logging::Logger logger;


#if defined(HAS_TFT) && (defined(TTGO_T_DECK_GPS) || defined(TTGO_T_DECK_PLUS))
    void drawButton(int xPos, int yPos, int wide, int height, String buttonText, int color) {
        uint16_t baseColor, lightColor, darkColor;
        switch (color) {
            case 0:     // Grey Theme
                baseColor   = greyColor;
                lightColor  = greyColorLight;
                darkColor   = greyColorDark;
                break;
            case 1:     // Green Theme
                baseColor   = greenColor;
                lightColor  = greenColorLight;
                darkColor   = greenColorDark;
                break;
            case 2:     // Red Theme
                baseColor   = redColor;
                lightColor  = redColorLight;
                darkColor   = redColorDark;
                break;
            default:    // Fallback color
                baseColor   = 0x0000;   // Black
                lightColor  = 0xFFFF;   // White
                darkColor   = 0x0000;   // Black
                break;
        }

        sprite.fillRect(xPos, yPos, wide, height, baseColor);           // Dibuja el fondo del botón
        sprite.fillRect(xPos, yPos + height - 2, wide, 2, darkColor);   // Línea inferior
        sprite.fillRect(xPos, yPos, wide, 2, lightColor);               // Línea superior
        sprite.fillRect(xPos, yPos, 2, height, lightColor);             // Línea izquierda
        sprite.fillRect(xPos + wide - 2, yPos, 2, height, darkColor);   // Línea derecha

        sprite.setTextSize(2);
        sprite.setTextColor(TFT_WHITE, baseColor);

        // Calcula la posición del texto para que esté centrado
        int textWidth = sprite.textWidth(buttonText);           // Ancho del texto
        int textHeight = 16;                                    // Altura aproximada (depende de `setTextSize`)
        int textX = xPos + (wide - textWidth) / 2;              // Centrado horizontal
        int textY = yPos + (height - textHeight) / 2;           // Centrado vertical

        sprite.drawString(buttonText, textX, textY);
    }

    void draw_T_DECK_Top() {
        sprite.fillSprite(TFT_BLACK);
        sprite.fillRect(0, 0, 320, 38, redColor);
        sprite.setTextFont(0);
        sprite.setTextSize(bigSizeFont);
        sprite.setTextColor(TFT_WHITE, redColor);
        sprite.drawString(topHeader1, 3, 5);

        sprite.setTextSize(smallSizeFont);
        sprite.setTextColor(TFT_WHITE, redColor);
        sprite.drawString(topHeader1_1, 258, 5);
        sprite.drawString(String(Utils::tzName()) + ":" + topHeader1_2, Utils::timePL() ? 252 : 246, 15);

        #ifdef HAS_WEBAPP
            if (WEBAPP_Utils::active()) {       // 22.11 (uzytkownik): ikona WiFi - biala = siec domowa, zolta = sam AP T-Decka
                const uint32_t c = WEBAPP_Utils::lanIP().length() ? TFT_WHITE : TFT_YELLOW;
                const int cx = 236, cy = 27;            // 23.11 (uzytkownik): o 1/3 mniejsza
                for (int r = 5; r <= 11; r += 3) sprite.drawArc(cx, cy, r, r - 2, 135, 225, c, redColor, false);
                sprite.fillCircle(cx, cy - 1, 1, c);
            }
        #endif
        sprite.fillRect(0, 38, 320, 2, redColorDark);

        sprite.fillRect(0, 40, 320, 2, greyColorLight);
        sprite.fillRect(0, 42, 320, 20, greyColor);
        sprite.setTextSize(2);
        sprite.setTextColor(TFT_WHITE, greyColor);
        sprite.drawString(topHeader2, 8, 44);
        sprite.fillRect(0, 60, 320, 2, greyColorDark);
        if (sosActive) {                        // 14.11: S.O.S. wlaczone - wyrazny znak na kazdym ekranie trackera
            sprite.fillRect(266, 42, 54, 18, TFT_RED);
            sprite.setTextColor(TFT_WHITE, TFT_RED);
            sprite.drawString("SOS", 275, 44);
        }
    }

    void draw_T_DECK_MenuButtons(int menu) {
        int ladoCuadrado            = 45;
        int curvaCuadrado           = 8;
        int espacioEntreCuadrados   = 18;
        int margenLineaCuadrados    = 10;
        int alturaPrimeraLinea      = 75;
        int alturaSegundaLinea      = 145;
        int16_t colorCuadrados      = 0x2925;
        int16_t colorDestacado      = greyColor;

        for (int i = 0; i < 5; i++) {
            if (i == menu - 1) {
                sprite.fillRoundRect(
                    margenLineaCuadrados + (i * (ladoCuadrado + espacioEntreCuadrados)) - 1,
                    alturaPrimeraLinea - 1,
                    ladoCuadrado + 2,
                    ladoCuadrado + 2,
                    curvaCuadrado,
                    TFT_WHITE
                );
                sprite.fillRoundRect(
                    margenLineaCuadrados + (i * (ladoCuadrado + espacioEntreCuadrados)),
                    alturaPrimeraLinea,
                    ladoCuadrado,
                    ladoCuadrado,
                    curvaCuadrado,
                    TFT_BLACK
                );
                sprite.fillRoundRect(
                    margenLineaCuadrados + (i * (ladoCuadrado + espacioEntreCuadrados)),    // x-coordinate
                    alturaPrimeraLinea,                                                     // y-coordinate
                    ladoCuadrado,                                                           // width
                    ladoCuadrado,                                                           // height
                    curvaCuadrado,                                                          // corner radius
                    colorDestacado                                                          // color
                );
            } else {
                sprite.fillRoundRect(
                    margenLineaCuadrados + (i * (ladoCuadrado + espacioEntreCuadrados)),    // x-coordinate
                    alturaPrimeraLinea,                                                     // y-coordinate
                    ladoCuadrado,                                                           // width
                    ladoCuadrado,                                                           // height
                    curvaCuadrado,                                                          // corner radius
                    colorCuadrados                                                          // color
                );
            }
            sprite.fillRoundRect(
                margenLineaCuadrados + (i * (ladoCuadrado + espacioEntreCuadrados)),    // x-coordinate
                alturaSegundaLinea,                                                     // y-coordinate
                ladoCuadrado,                                                           // width
                ladoCuadrado,                                                           // height
                curvaCuadrado,                                                          // corner radius
                colorCuadrados                                                          // color
            );
        }
    }

#endif

void displaySetup() {
    delay(500);
    STATION_Utils::loadIndex(2);    // Screen Brightness value
    #ifdef HAS_TFT
        tft.init();
        tft.begin();
        if (Config.display.turn180) {
                tft.setRotation(3);
        } else {
            tft.setRotation(1);
        }
        pinMode(TFT_BL, OUTPUT);
        analogWrite(TFT_BL, screenBrightness);
        tft.setTextFont(0);
        tft.fillScreen(TFT_BLACK);
        #if defined(TTGO_T_DECK_GPS) || defined(TTGO_T_DECK_PLUS)
            sprite.createSprite(320,240);
        #else
            sprite.createSprite(160,80);
        #endif
    #else
        #ifdef OLED_DISPLAY_HAS_RST_PIN
            pinMode(OLED_RST, OUTPUT);
            digitalWrite(OLED_RST, LOW);
            delay(20);
            digitalWrite(OLED_RST, HIGH);
        #endif

        Wire.begin(OLED_SDA, OLED_SCL);     // also used by I2C peripherals scanner
        #ifndef HELTEC_WSL_V3_TNC
            #ifdef ssd1306
                if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3c, false, false)) {
                    logger.log(logging::LoggerLevel::LOGGER_LEVEL_ERROR, "SSD1306", "allocation failed!");
                    while (true) {}
                }
            #else
                if (!display.begin(0x3c, false)) {
                    logger.log(logging::LoggerLevel::LOGGER_LEVEL_ERROR, "SH1106", "allocation failed!");
                    while (true) {}
                }
            #endif
            if (Config.display.turn180) display.setRotation(2);
            display.clearDisplay();
            #ifdef ssd1306
                display.setTextColor(WHITE);
            #else
                display.setTextColor(SH110X_WHITE);
            #endif
            display.setTextSize(1);
            display.setCursor(0, 0);
            #ifdef ssd1306
                display.ssd1306_command(SSD1306_SETCONTRAST);
                display.ssd1306_command(screenBrightness);
            #else
                display.setContrast(screenBrightness);
            #endif
            display.display();
        #endif
    #endif
}

void displayToggle(bool toggle) {
    #if defined(TTGO_T_DECK_GPS) || defined(TTGO_T_DECK_PLUS)
        KEYBOARD_Utils::keyboardLightFollow(toggle);    // podswietlenie klawiatury gasnie i wraca z ekranem
    #endif
    if (toggle) {
        #ifdef HAS_TFT
            analogWrite(TFT_BL, screenBrightness);
        #elif !defined(HELTEC_WSL_V3_TNC)
            #ifdef ssd1306
                display.ssd1306_command(SSD1306_DISPLAYON);
            #else
                display.oled_command(SH110X_DISPLAYON);
            #endif
        #endif
    } else {
        #ifdef HAS_TFT
            analogWrite(TFT_BL, 0);
        #elif !defined(HELTEC_WSL_V3_TNC)
            #ifdef ssd1306
                display.ssd1306_command(SSD1306_DISPLAYOFF);
            #else
                display.oled_command(SH110X_DISPLAYOFF);
            #endif
        #endif
    }
}

bool touchCalibActive = false;              // 14.11: kalibracja dotyku - ekrany trackera wstrzymane

void touchCalibScreen(int16_t x, int16_t y, const String& l1, const String& l2) {
    #ifdef HAS_TFT
        sprite.fillSprite(TFT_BLACK);
        sprite.setTextFont(0);
        sprite.setTextSize(1);
        sprite.setTextColor(TFT_WHITE, TFT_BLACK);
        sprite.drawString(l1, 160 - l1.length() * 3, 108);
        sprite.setTextColor(0xBDF7, TFT_BLACK);
        sprite.drawString(l2, 160 - l2.length() * 3, 124);
        if (x >= 0) {
            sprite.drawFastHLine(x - 14, y, 29, TFT_WHITE);
            sprite.drawFastVLine(x, y - 14, 29, TFT_WHITE);
            sprite.drawCircle(x, y, 7, 0xF800);
        }
        framePushed(), sprite.pushSprite(0, 0);
    #endif
}

void flashlightScreen(bool on) {         // 14.11: bialy ekran na pelnej jasnosci; po zgaszeniu ekran trackera od razu
    #if defined(SCREEN_FLASHLIGHT) && defined(HAS_TFT)
        if (on) {
            analogWrite(TFT_BL, 255);
            sprite.fillSprite(TFT_WHITE);
            sprite.setTextFont(0);
            sprite.setTextSize(1);
            sprite.setTextColor(0x8410, TFT_WHITE);
            sprite.drawString("LATARKA - dowolny klawisz wylacza", 61, 226);
            framePushed(), sprite.pushSprite(0, 0);
        } else {
            analogWrite(TFT_BL, screenBrightness);
            refreshDisplayTime = 0;
        }
    #endif
}

void displayShow(const String& header, const String& line1, const String& line2, int wait) {
    #ifdef SCREEN_FLASHLIGHT
        if (flashlight) return;             // latarka swieci: nic jej nie zamazuje
    #endif
    if (touchCalibActive) return;           // kalibracja dotyku na ekranie
    #ifdef HAS_TFT
        #if defined(TTGO_T_DECK_GPS) || defined(TTGO_T_DECK_PLUS)
            draw_T_DECK_Top();

            sprite.setTextSize(normalSizeFont);
            sprite.setTextColor(TFT_WHITE, TFT_BLACK);

            const String* const lines[] = {&header, &line1, &line2};
            int yLineOffset = 70;

            for (int i = 0; i < 3; i++) {
                String text = *lines[i];
                if (text.length() > 0) {
                    while (text.length() > 0) {
                        String chunk = text.substring(0, maxLineLength);
                        sprite.drawString(chunk, 35, yLineOffset);
                        text = text.substring(maxLineLength);
                        yLineOffset += lineSpacing;
                    }
                } else {
                    sprite.drawString(text, 3, yLineOffset);
                    yLineOffset += lineSpacing;
                }
            }
        #endif
        #if defined(HELTEC_WIRELESS_TRACKER)
            sprite.fillSprite(TFT_BLACK);
            sprite.fillRect(0, 0, 160, 19, TFT_YELLOW);
            sprite.setTextFont(0);
            sprite.setTextSize(bigSizeFont);
            sprite.setTextColor(TFT_BLACK, TFT_YELLOW);
            sprite.drawString(header, 3, 3);

            const String* const lines[] = {&line1, &line2};

            sprite.setTextSize(smallSizeFont);
            sprite.setTextColor(TFT_WHITE, TFT_BLACK);

            int yLineOffset = (lineSpacing * 2) - 2;

            for (int i = 0; i < 2; i++) {
                String text = *lines[i];
                if (text.length() > 0) {
                    while (text.length() > 0) {
                        String chunk = text.substring(0, maxLineLength);
                        sprite.drawString(chunk, 3, yLineOffset);
                        text = text.substring(maxLineLength);
                        yLineOffset += lineSpacing;
                    }
                } else {
                    sprite.drawString(text, 3, yLineOffset);
                    yLineOffset += lineSpacing;
                }
            }
        #endif
        framePushed(), sprite.pushSprite(0,0);
    #elif !defined(HELTEC_WSL_V3_TNC)
        const String* const lines[] = {&line1, &line2};

        display.clearDisplay();
        #ifdef ssd1306
            display.setTextColor(WHITE);
        #else
            display.setTextColor(SH110X_WHITE);
        #endif
        display.setTextSize(2);
        display.setCursor(0, 0);
        display.println(header);
        display.setTextSize(1);
        for (int i = 0; i < 2; i++) {
            display.setCursor(0, 16 + (10 * i));
            display.println(*lines[i]);
        }
        #ifdef ssd1306
            display.ssd1306_command(SSD1306_SETCONTRAST);
            display.ssd1306_command(screenBrightness);
        #else
            display.setContrast(screenBrightness);
        #endif
        display.display();
    #endif
    #ifndef HELTEC_WSL_V3_TNC
        delay(wait);
    #endif
}

#if defined(TTGO_T_DECK_GPS) || defined(TTGO_T_DECK_PLUS)
float   mainCourseDeg   = -1.0f;        // 15.11: kurs GPS na ekranie glownym (menu_utils), < 0 = bez strzalki
String  mainCourseRow   = "";           // wiersz z kursem (strzalka za nim, gdy wiersz nie zostal podmieniony)

static void drawLockIcon(int x, int y, uint16_t col) {     // 15.11: klodka 12x14 (blokada klawiatury)
    sprite.drawRoundRect(x + 2, y, 8, 11, 4, col);         // palak
    sprite.drawRoundRect(x + 3, y + 1, 6, 9, 3, col);
    sprite.fillRoundRect(x, y + 6, 12, 8, 2, col);         // korpus
    sprite.fillRect(x + 5, y + 8, 2, 4, TFT_BLACK);        // dziurka od klucza
}

static void drawCourseArrow(int cx, int cy, float deg, uint16_t col) {    // 15.11: strzalka kursu (gora = polnoc)
    const float a = deg * DEG_TO_RAD, s = sinf(a), c = cosf(a);
    const int tx = cx + (int)lroundf(7 * s), ty = cy - (int)lroundf(7 * c);   // grot
    const int bx = cx - (int)lroundf(7 * s), by = cy + (int)lroundf(7 * c);   // ogon
    const int hx = cx + (int)lroundf(1 * s), hy = cy - (int)lroundf(1 * c);   // podstawa grotu
    const int px = (int)lroundf(5 * c), py = (int)lroundf(5 * s);            // w poprzek
    sprite.fillTriangle(tx, ty, hx + px, hy + py, hx - px, hy - py, col);
    sprite.drawLine(bx, by, hx, hy, col);
    sprite.drawLine(bx + (int)lroundf(c), by + (int)lroundf(s), hx + (int)lroundf(c), hy + (int)lroundf(s), col);
}
#endif

#ifndef HELTEC_WSL_V3_TNC
void drawSymbol(int symbolIndex, bool bluetoothActive) {
    const uint8_t *bitMap = symbolsAPRS[symbolIndex];
    #ifdef HAS_TFT
        if (bluetoothActive) bitMap = bluetoothSymbol;
        #if defined(HELTEC_WIRELESS_TRACKER)
            sprite.drawBitmap(128 - SYMBOL_WIDTH, 3, bitMap, SYMBOL_WIDTH, SYMBOL_HEIGHT, TFT_WHITE);
        #endif
        #if defined(TTGO_T_DECK_GPS) || defined(TTGO_T_DECK_PLUS)
            sprite.drawBitmap(280, 70, bitMap, SYMBOL_WIDTH, SYMBOL_HEIGHT, TFT_WHITE);
        #endif
    #else
        display.drawBitmap((display.width() - SYMBOL_WIDTH), 0, bitMap, SYMBOL_WIDTH, SYMBOL_HEIGHT, 1);
    #endif
}
#endif

void displayShow(const String& header, const String& line1, const String& line2, const String& line3, const String& line4, const String& line5, int wait) {
    #ifdef SCREEN_FLASHLIGHT
        if (flashlight) return;             // latarka swieci: nic jej nie zamazuje
    #endif
    if (touchCalibActive) return;           // kalibracja dotyku na ekranie
    #ifdef HAS_TFT
        #if defined(TTGO_T_DECK_GPS) || defined(TTGO_T_DECK_PLUS)
            draw_T_DECK_Top();
            sprite.setTextSize(normalSizeFont);
            sprite.setTextColor(TFT_WHITE, TFT_BLACK);

            const String* const lines[] = {&header, &line1, &line2, &line3, &line4, &line5};
            int yLineOffset = 70;

            for (int i = 0; i < 6; i++) {
                String text = *lines[i];
                // 15.11 (uzytkownik): strzalka kursu za stopniami (wiersz A=... km/h kurs, gdy jade)
                const bool arrow = menuDisplay == 0 && mainCourseDeg >= 0.0f && text.length() > 0 &&
                                   text.length() < maxLineLength && text == mainCourseRow;
                const int rowY = yLineOffset;
                if (text.length() > 0) {
                    while (text.length() > 0) {
                        String chunk = text.substring(0, maxLineLength);
                        sprite.drawString(chunk, 35, yLineOffset);
                        text = text.substring(maxLineLength);
                        yLineOffset += lineSpacing;
                    }
                } else {
                    sprite.drawString(text, 3, yLineOffset);
                    yLineOffset += lineSpacing;
                }
                if (arrow) drawCourseArrow(35 + (*lines[i]).length() * 12 + 10, rowY + 7, mainCourseDeg, TFT_CYAN);
            }

            drawButton(30,  210, 80, 28, "Wyslij", 1);
            drawButton(125, 210, 80, 28, "Menu", 0);
            drawButton(220, 210, 80, 28, "Wyjdz", 2);
        #endif
        #if defined(HELTEC_WIRELESS_TRACKER)
            sprite.fillSprite(TFT_BLACK);
            sprite.fillRect(0, 0, 160, 19, redColor);
            sprite.setTextFont(0);
            sprite.setTextSize(bigSizeFont);
            sprite.setTextColor(TFT_WHITE, redColor);
            sprite.drawString(header, 3, 3);

            const String* const lines[] = {&line1, &line2, &line3, &line4, &line5};

            sprite.setTextSize(smallSizeFont);
            sprite.setTextColor(TFT_WHITE, TFT_BLACK);

            int yLineOffset = (lineSpacing * 2) - 2;

            for (int i = 0; i < 5; i++) {
                String text = *lines[i];
                if (text.length() > 0) {
                    while (text.length() > 0) {
                        String chunk = text.substring(0, maxLineLength);
                        sprite.drawString(chunk, 3, yLineOffset);
                        text = text.substring(maxLineLength);
                        yLineOffset += lineSpacing;
                    }
                } else {
                    sprite.drawString(text, 3, yLineOffset);
                    yLineOffset += lineSpacing;
                }
            }
        #endif
            if (menuDisplay == 0 && Config.display.showSymbol) {
                int symbol = 100;
                for (int i = 0; i < symbolArraySize; i++) {
                    if (currentBeacon->symbol == symbolArray[i]) {
                        symbol = i;
                        break;
                    }
                }

                symbolAvailable = symbol != 100;

                /*  Symbol alternate every 5s
                *   If bluetooth is disconnected or if we are in the first part of the clock, then we show the APRS symbol
                *   Otherwise, we are in the second part of the clock, then we show BT connected */

                const auto time_now = now();
                if (!bluetoothConnected || time_now % 10 < 5) {
                    if (symbolAvailable) drawSymbol(symbol, false);
                } else if (bluetoothConnected) {    // TODO In this case, the text symbol stay displayed due to symbolAvailable false in menu_utils
                    drawSymbol(symbol, true);
                }
            }
        #if defined(TTGO_T_DECK_GPS) || defined(TTGO_T_DECK_PLUS)
            if (menuDisplay == 0 && KEYBOARD_Utils::keyLocked())       // 15.11: klodka przed symbolem (B = blokada)
                drawLockIcon(262, 70, KEYBOARD_Utils::lockHint() ? TFT_RED : TFT_YELLOW);
        #endif
        framePushed(), sprite.pushSprite(0,0);
    #elif !defined(HELTEC_WSL_V3_TNC)
        const String* const lines[] = {&line1, &line2, &line3, &line4, &line5};

        display.clearDisplay();
        #ifdef ssd1306
            display.setTextColor(WHITE);
            display.drawLine(0, 16, 128, 16, WHITE);
            display.drawLine(0, 17, 128, 17, WHITE);
        #else
            display.setTextColor(SH110X_WHITE);
            display.drawLine(0, 16, 128, 16, SH110X_WHITE);
            display.drawLine(0, 17, 128, 17, SH110X_WHITE);
        #endif
        display.setTextSize(2);
        display.setCursor(0, 0);
        display.println(header);
        display.setTextSize(1);
        for (int i = 0; i < 5; i++) {
            display.setCursor(0, 20 + (9 * i));
            display.println(*lines[i]);
        }
        #ifdef ssd1306
            display.ssd1306_command(SSD1306_SETCONTRAST);
            display.ssd1306_command(screenBrightness);
        #else
            display.setContrast(screenBrightness);
        #endif

        if (menuDisplay == 0 && Config.display.showSymbol) {
            int symbol = 100;
            for (int i = 0; i < symbolArraySize; i++) {
                if (currentBeacon->symbol == symbolArray[i]) {
                    symbol = i;
                    break;
                }
            }

            symbolAvailable = symbol != 100;

            /*
            * Symbol alternate every 5s
            * If bluetooth is disconnected or if we are in the first part of the clock, then we show the APRS symbol
            * Otherwise, we are in the second part of the clock, then we show BT connected
            */
            const auto time_now = now();
            if (!bluetoothConnected || time_now % 10 < 5) {
                if (symbolAvailable) drawSymbol(symbol, false);
            } else if (bluetoothConnected) {    // TODO In this case, the text symbol stay displayed due to symbolAvailable false in menu_utils
                drawSymbol(symbol, true);
            }
        }
        display.display();
    #endif
    #ifndef HELTEC_WSL_V3_TNC
        delay(wait);
    #endif
}

uint32_t splashStartMs = 0;

void startupScreenHold(uint32_t minMs) {        // ekran startowy widoczny co najmniej minMs (start trwa w tle)
    uint32_t shown = millis() - splashStartMs;
    if (splashStartMs && shown < minMs) delay(minMs - shown);
}

void startupScreen(uint8_t index, const String& version) {
    String workingFreq = "    LoRa Freq [";
    String reg = "[";
    switch (index) {
        case 0: workingFreq += "EU]"; reg += "EU]"; break;
        case 1: workingFreq += "PL]"; reg += "PL]"; break;
        case 2: workingFreq += "UK]"; reg += "UK]"; break;
        case 3: workingFreq += "US]"; reg += "US]"; break;
    }
    #ifdef HAS_POCSAG
        // 21.11 (uzytkownik: "na ekranie startowym 3 kolumny z funkcjami, dodaj nowe"): 3 rowne kolumny, nowe moduly
        (void)reg;                              // 21.11: 14 modulow w 5 wierszach; autorzy i data kompilacji (14.11) u gory
        displayShow(String("CA2RXU/SP9TKN ") + BUILD_DATE_PL, "POCSAG   GLOS    WIDMO", "ISM      SONDA   MAPA",
                    "RADIO70  RADIO2M SSTV", "SATELITY APRS2M  MESH", "WiFi/BT  GRA", 0);
    #else
        displayShow(" LoRa APRS", "      (TRACKER)", workingFreq, "", "", "  CA2RXU  " + version, 0);
    #endif
    splashStartMs = millis();                   // zamiast 4 s czekania: ekran stoi, a tracker startuje dalej
    logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "Main", "RichonGuzman (CA2RXU) --> LoRa APRS Tracker/Station");
    logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "Main", "Version: %s", version);
}

String fillMessageLine(const String& line, const int& length) {
    String completeLine = line;
    for (int i = 0; completeLine.length() <= length; i++) {
        completeLine = completeLine + " ";
    }
    return completeLine;
}

#ifdef HAS_TFT
    // ekrany POCSAG (tft_canvas.cpp) rysuja we wspolnym buforze sprite (bez drugiego bufora 150 KB)
    uint16_t* displayFrameBuffer(int& w, int& h) {
        w = sprite.width();
        h = sprite.height();
        return (uint16_t*)sprite.getPointer();
    }

    // T-Deck Plus w trybie POCSAG: ruch radia na wspolnej szynie SPI wytracal kontroler TFT ze stanu
    // (obraz przestawal sie zmieniac). Przed kazdym obrazem przywracamy stan ST7789 i wymuszamy okno.
    void displayRecover() {
        tft.writecommand(0x11);         // SLPOUT
        delay(5);
        tft.writecommand(0x13);         // NORON (bez trybu czesciowego)
        tft.writecommand(0x38);         // IDMOFF
        tft.writecommand(0x3A);         // COLMOD: 16 bit
        tft.writedata(0x55);
        #ifdef TFT_INVERSION_ON
            tft.writecommand(0x21);     // INVON
        #endif
        tft.writecommand(0x29);         // DISPON
        tft.setRotation(Config.display.turn180 ? 3 : 1);   // MADCTL i kasowanie zapamietanego okna
    }

    void displayPushFrame() {
        displayRecover();
        framePushed(), sprite.pushSprite(0, 0);
    }

    // GLOS: odliczanie w czasie nagrywania - tylko maly prostokat (pelny ekran po SPI psul probki mikrofonu)
    void displayNop() {                 // 15.11: puste polecenie ST7789 (NOP) - pierwszy zapis po radiu na wspolnej szynie
        tft.writecommand(0x00);         // SPI potrafi zgubic; przepada wtedy NOP, nie wiersz obrazu (duch suwaka ISM)
    }

    // 16.11 (uzytkownik: "po T czasem czarny ekran i nic sie nie dzieje"): ekran i radio na jednej szynie SPI, a zapis
    // po radiu potrafi sie przeklamac - bajt odczytany jako DISPOFF (0x28) albo SLPIN (0x10) gasi obraz, tracker dziala
    // dalej (wyglada jak zwiecha). DISPON przy kazdym obrazie ISM, SLPOUT+DISPON po klawiszu i przy wyjsciu z ISM.
    void displayDispOn() {
        tft.writecommand(0x29);         // DISPON (wlaczony ekran: bez skutku)
    }

    void displayWake() {
        tft.writecommand(0x11);         // SLPOUT (obudzony: bez skutku), nastepne polecenie po >= 5 ms
        delay(5);
        tft.writecommand(0x29);
    }

    void displayPushRegion(int x, int y, int w, int h) {
        framePushed(), sprite.pushSprite(x, y, x, y, w, h);
    }

#endif

// tryb POCSAG: wygaszanie ekranu przy ECO po tym samym czasie co tracker (checkDisplayEcoMode)
uint32_t displayTimeoutMs() {
    return (uint32_t)Config.display.timeout * 1000UL;
}

#endif  // HAS_EPAPER
