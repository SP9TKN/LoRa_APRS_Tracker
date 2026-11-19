// Atrapa Arduino do testow POCSAG na PC (g++). Tylko to, czego uzywa pocsag_utils.cpp / tdeckpro_keyboard.cpp.
#pragma once
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <cstdio>
#include <cctype>
#include <string>
#include <cmath>

#ifndef PI
#define PI 3.14159265358979
#endif

#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define INPUT 0

extern uint64_t simMicros;
inline uint32_t millis() { return (uint32_t)(simMicros / 1000ULL); }
inline uint32_t micros() { return (uint32_t)simMicros; }
inline void delay(uint32_t ms) { simMicros += (uint64_t)ms * 1000ULL; }
void pinMode(int pin, int mode);
void digitalWrite(int pin, int value);
int  digitalRead(int pin);
inline bool isDigit(char c) { return c >= '0' && c <= '9'; }
inline uint8_t pgm_read_byte(const uint8_t* p) { return *p; }

class String {
  public:
    std::string s;
    String() {}
    String(const char* c) : s(c ? c : "") {}
    String(const std::string& x) : s(x) {}
    String(char c) : s(1, c) {}
    String(unsigned char v) : s(std::to_string((unsigned)v)) {}
    String(int v) : s(std::to_string(v)) {}
    String(unsigned int v) : s(std::to_string(v)) {}
    String(long v) : s(std::to_string(v)) {}
    String(unsigned long v) : s(std::to_string(v)) {}
    String(long long v) : s(std::to_string(v)) {}
    String(unsigned long long v) : s(std::to_string(v)) {}
    String(double v, unsigned char decimals = 2) {
        char b[48];
        snprintf(b, sizeof(b), "%.*f", (int)decimals, v);
        s = b;
    }
    String(float v, unsigned char decimals = 2) : String((double)v, decimals) {}
    unsigned int length() const { return (unsigned)s.size(); }
    const char* c_str() const { return s.c_str(); }
    char operator[](unsigned int i) const { return i < s.size() ? s[i] : 0; }
    String substring(unsigned int a) const { return a >= s.size() ? String() : String(s.substr(a)); }
    String substring(unsigned int a, unsigned int b) const {
        if (a > b) std::swap(a, b);
        if (a >= s.size()) return String();
        if (b > s.size()) b = (unsigned)s.size();
        return String(s.substr(a, b - a));
    }
    int indexOf(char c, unsigned int from = 0) const {
        size_t p = s.find(c, from);
        return p == std::string::npos ? -1 : (int)p;
    }
    int lastIndexOf(char c, unsigned int from) const {
        if (s.empty()) return -1;
        size_t f = from >= s.size() ? s.size() - 1 : from;
        size_t p = s.rfind(c, f);
        return p == std::string::npos ? -1 : (int)p;
    }
    bool startsWith(const String& x) const { return s.compare(0, x.s.size(), x.s) == 0 && s.size() >= x.s.size(); }
    bool endsWith(const String& x) const { return s.size() >= x.s.size() && s.compare(s.size() - x.s.size(), x.s.size(), x.s) == 0; }
    void remove(unsigned int i) { if (i < s.size()) s.erase(i); }
    void replace(const String& a, const String& b) {
        if (a.s.empty()) return;
        size_t p = 0;
        while ((p = s.find(a.s, p)) != std::string::npos) {
            s.replace(p, a.s.size(), b.s);
            p += b.s.size();
        }
    }
    void trim() {
        size_t a = s.find_first_not_of(" \t\r\n");
        if (a == std::string::npos) { s.clear(); return; }
        size_t b = s.find_last_not_of(" \t\r\n");
        s = s.substr(a, b - a + 1);
    }
    long toInt() const { return strtol(s.c_str(), nullptr, 10); }
    float toFloat() const { return strtof(s.c_str(), nullptr); }
    String& operator+=(const String& x) { s += x.s; return *this; }
    String& operator+=(const char* x) { s += x; return *this; }
    String& operator+=(char c) { s += c; return *this; }
    bool operator==(const String& x) const { return s == x.s; }
    bool operator!=(const String& x) const { return s != x.s; }
    bool operator==(const char* x) const { return s == x; }
};
inline String operator+(const String& a, const String& b) { return String(a.s + b.s); }
inline String operator+(const String& a, const char* b) { return String(a.s + b); }
inline String operator+(const char* a, const String& b) { return String(std::string(a) + b.s); }
inline String operator+(const String& a, char c) { return String(a.s + c); }

// Serial: tylko logi diagnostyczne, w testach wyciszone
struct SerialStub {
    int printf(const char*, ...) { return 0; }
    size_t print(const char*) { return 0; }
};
static SerialStub Serial;

