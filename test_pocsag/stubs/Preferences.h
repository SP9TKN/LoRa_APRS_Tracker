#pragma once
#include <Arduino.h>
#include <map>
#include <vector>

extern std::map<std::string, std::vector<uint8_t>> simNvs;

class Preferences {
  public:
    bool begin(const char*, bool = false) { return true; }
    void end() {}
    size_t getBytes(const char* key, void* buf, size_t len) {
        auto it = simNvs.find(key);
        if (it == simNvs.end()) return 0;
        size_t n = it->second.size() < len ? it->second.size() : len;
        memcpy(buf, it->second.data(), n);
        return n;
    }
    size_t putBytes(const char* key, const void* buf, size_t len) {
        simNvs[key].assign((const uint8_t*)buf, (const uint8_t*)buf + len);
        return len;
    }
};
