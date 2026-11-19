#pragma once
#include <Arduino.h>
#include <ctime>

typedef enum { timeNotSet, timeNeedsSync, timeSet } timeStatus_t;
typedef struct { uint8_t Second, Minute, Hour, Wday, Day, Month, Year; } tmElements_t;
#define SECS_PER_DAY ((time_t)86400)

extern time_t simUtc;           // 0 = czas nieustawiony

inline long long daysFromCivil(long long y, unsigned m, unsigned d) {
    y -= m <= 2;
    const long long era = (y >= 0 ? y : y - 399) / 400;
    const unsigned yoe = (unsigned)(y - era * 400);
    const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + (long long)doe - 719468;
}
inline void civilFromDays(long long z, int& y, unsigned& m, unsigned& d) {
    z += 719468;
    const long long era = (z >= 0 ? z : z - 146096) / 146097;
    const unsigned doe = (unsigned)(z - era * 146097);
    const unsigned yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    const long long yy = (long long)yoe + era * 400;
    const unsigned doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    const unsigned mp = (5 * doy + 2) / 153;
    d = doy - (153 * mp + 2) / 5 + 1;
    m = mp + (mp < 10 ? 3 : -9);
    y = (int)(yy + (m <= 2));
}
inline time_t makeTime(const tmElements_t& tm) {
    long long days = daysFromCivil(1970 + tm.Year, tm.Month, tm.Day);
    return (time_t)(days * 86400 + tm.Hour * 3600 + tm.Minute * 60 + tm.Second);
}
inline time_t now() { return simUtc; }
inline timeStatus_t timeStatus() { return simUtc ? timeSet : timeNotSet; }
inline int hour(time_t t) { return (int)((t % 86400) / 3600); }
inline int minute(time_t t) { return (int)((t % 3600) / 60); }
inline int second(time_t t) { return (int)(t % 60); }
inline int weekday(time_t t) { return (int)(((t / 86400) + 4) % 7) + 1; }   // 1 = niedziela
inline int year(time_t t) { int y; unsigned m, d; civilFromDays(t / 86400, y, m, d); return y; }
inline int month(time_t t) { int y; unsigned m, d; civilFromDays(t / 86400, y, m, d); return (int)m; }
inline int day(time_t t) { int y; unsigned m, d; civilFromDays(t / 86400, y, m, d); return (int)d; }
