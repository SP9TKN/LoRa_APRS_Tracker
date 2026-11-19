#pragma once
#include <Arduino.h>
#include <map>

extern std::map<std::string, std::string> simFiles;

class File {
  public:
    std::string path, data;
    size_t pos = 0;
    bool writing = false, ok = false;
    explicit operator bool() const { return ok; }
    void print(const String& s) { data += s.s; }
    int available() { return pos < data.size() ? (int)(data.size() - pos) : 0; }
    String readStringUntil(char c) {
        size_t e = data.find(c, pos);
        std::string r = data.substr(pos, e == std::string::npos ? std::string::npos : e - pos);
        pos = (e == std::string::npos) ? data.size() : e + 1;
        return String(r);
    }
    void close() { if (writing && ok) simFiles[path] = data; ok = false; }
};

class SPIFFSClass {
  public:
    File open(const char* p, const char* mode) {
        File f;
        f.path = p;
        f.ok = true;
        if (mode[0] == 'w') {
            f.writing = true;
        } else {
            auto it = simFiles.find(p);
            if (it == simFiles.end()) { f.ok = false; return f; }
            f.data = it->second;
        }
        return f;
    }
    bool exists(const char* p) { return simFiles.count(p) > 0; }
};
extern SPIFFSClass SPIFFS;
