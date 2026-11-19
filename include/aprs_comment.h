#ifndef APRS_COMMENT_H_
#define APRS_COMMENT_H_

#include <Arduino.h>

// 14.11 (uzytkownik): komentarze z ramek APRS w czytelnej postaci - pogoda (stacje WX), kurs/predkosc, wysokosc,
// PHG, zasieg, bez telemetrii base91 i kodow radiotelefonow Mic-E. Jednostki: C, %, hPa, km/h, mm, m.
namespace APRS_COMMENT {

    struct Weather {
        bool    ok          = false;    // rozpoznane dane pogody
        int     windDir     = -1;       // stopnie (-1 = brak)
        float   windKmh     = -1;       // wiatr sredni
        float   gustKmh     = -1;       // porywy
        float   tempC       = -999;     // -999 = brak
        int     hum         = -1;       // wilgotnosc %
        float   hPa         = -1;       // cisnienie
        float   rain1hMm    = -1;       // opad: ostatnia godzina / 24 h / od polnocy
        float   rain24hMm   = -1;
        float   rainMidMm   = -1;
        int     lum         = -1;       // naslonecznienie W/m2
        String  rest;                   // tekst po danych pogody (komentarz stacji)
    };

    // course/speedKmh: z dekodera ramki (pozycja skompresowana niesie w nich wiatr stacji WX)
    bool    parseWeather(const String& comment, const String& symbol, int course, int speedKmh, Weather& w);
    String  weatherShort(const Weather& w);         // "25.0C 50% 990hPa SW 7km/h por.8 opad 0.5mm/h"
    String  windText(const Weather& w);             // "SW 7km/h por.8" albo "cisza" ("" = brak danych)
    // motion = false: kurs/predkosc "ccc/sss" i wysokosc "/A=" tylko usuwane (dekoder pokazuje je w osobnym wierszu)
    String  readable(const String& comment, const String& symbol, int type, int course, int speedKmh, bool motion = true);
    // ramka pogody bez pozycji ("_MMDDHHMMc220s004g005t077..."): dane pogody po znaczniku czasu
    bool    positionlessWeather(const String& rawPacket, String& wxData);

}

#endif
