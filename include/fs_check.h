/* Zapis pliku z kontrola (SP9TKN 2026) - This file is part of LoRa APRS Tracker (GPL-3.0-or-later).
 *
 * 23.11: SPIFFS potrafi po cichu uciac koncowke pliku przy zamknieciu - write() zglasza calosc, a plik ma mniej
 * (TLE: zapis 16128 B, plik 12288 B; wczesniej 9720 B = 57 satelitow zamiast 96; 568 KB wolnego). Dlatego kazdy zapis:
 * paczki 2 KB (17.11: jednego zapisu ~150 KB SPIFFS nie przyjmowal), odczyt rozmiaru, do 3 prob. Zapisy calych plikow
 * przez plik tymczasowy (sciezka + "~"): przy nieudanym zapisie zostaje poprzednia zawartosc.
 */

#ifndef FS_CHECK_H_
#define FS_CHECK_H_

#include <Arduino.h>
#include <FS.h>
#include <esp_heap_caps.h>

inline size_t fsSizeOf(fs::FS& fs, const String& path) {
    File c = fs.open(path, FILE_READ);
    const size_t sz = c ? c.size() : 0;
    if (c) c.close();
    return sz;
}

// zapis calego pliku z kontrola rozmiaru (do 'tries' prob); pauseMs = przerwa miedzy paczkami (zapis w tle)
inline bool fsWriteChecked(fs::FS& fs, const String& path, const uint8_t* data, size_t n, int tries = 3, int* used = nullptr,
                           uint16_t pauseMs = 0) {
    for (int t = 1; t <= tries; t++) {
        if (used) *used = t;
        File f = fs.open(path, FILE_WRITE);
        if (!f) return false;
        size_t w = 0;
        while (w < n) {
            const size_t c = n - w < 2048 ? n - w : 2048;
            const size_t r = f.write(data + w, c);
            w += r;
            if (r != c) break;
            if (pauseMs) vTaskDelay(pdMS_TO_TICKS(pauseMs));
        }
        f.close();
        if (w == n && fsSizeOf(fs, path) == n) return true;
        fs.remove(path);
        delay(30);
    }
    return false;
}

// caly plik przez "~": sprawdzony plik tymczasowy, potem podmiana (nieudany zapis = stara zawartosc zostaje)
inline bool fsSaveAtomic(fs::FS& fs, const String& path, const uint8_t* data, size_t n, uint16_t pauseMs = 0) {
    const String tmp = path + "~";
    if (!fsWriteChecked(fs, tmp, data, n, 3, nullptr, pauseMs)) return false;
    fs.remove(path);
    return fs.rename(tmp, path);
}

// dopisanie z kontrola: rozmiar przed + n == rozmiar po; inaczej odbudowa (poprawna czesc + nowe dane) przez "~"
inline bool fsAppendChecked(fs::FS& fs, const String& path, const uint8_t* data, size_t n) {
    const size_t before = fs.exists(path) ? fsSizeOf(fs, path) : 0;
    File f = fs.open(path, FILE_APPEND);
    if (!f) return false;
    size_t w = 0;
    while (w < n) {
        const size_t c = n - w < 2048 ? n - w : 2048;
        const size_t r = f.write(data + w, c);
        w += r;
        if (r != c) break;
    }
    f.close();
    if (w == n && fsSizeOf(fs, path) == before + n) return true;
    uint8_t* buf = (uint8_t*)heap_caps_malloc(before + n + 1, MALLOC_CAP_SPIRAM);
    if (!buf) return false;
    size_t got = 0;
    if (before) {
        File c = fs.open(path, FILE_READ);
        if (c) {
            got = c.read(buf, before);
            c.close();
        }
    }
    bool ok = false;
    if (got == before) {
        memcpy(buf + before, data, n);
        ok = fsSaveAtomic(fs, path, buf, before + n);
    }
    heap_caps_free(buf);
    return ok;
}

// zawartosc pliku zbierana w PSRAM (print / printf / write / serializeJson jak do File), zapis z kontrola na koncu
struct MemOut : public Print {
    uint8_t* b = nullptr;
    size_t   len = 0, cap = 0;
    bool     over = false;
    ~MemOut() { heap_caps_free(b); }
    size_t write(uint8_t c) override { return write(&c, 1); }
    size_t write(const uint8_t* d, size_t n) override {
        if (len + n > cap) {
            size_t nc = cap ? cap * 2 : 1024;
            while (nc < len + n) nc *= 2;
            uint8_t* nb = (uint8_t*)heap_caps_realloc(b, nc, MALLOC_CAP_SPIRAM);
            if (!nb) {
                over = true;
                return 0;
            }
            b = nb;
            cap = nc;
        }
        memcpy(b + len, d, n);
        len += n;
        return n;
    }
    bool saveAtomic(fs::FS& fs, const String& path, uint16_t pauseMs = 0) {
        static const uint8_t z = 0;
        return !over && fsSaveAtomic(fs, path, b ? b : &z, len, pauseMs);
    }
    bool saveNew(fs::FS& fs, const String& path) {      // nowy plik (bez poprzedniej zawartosci do ochrony)
        static const uint8_t z = 0;
        return !over && fsWriteChecked(fs, path, b ? b : &z, len);
    }
    bool append(fs::FS& fs, const String& path) {
        return !over && (len == 0 || fsAppendChecked(fs, path, b, len));
    }
};

#endif
