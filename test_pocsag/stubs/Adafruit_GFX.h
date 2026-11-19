#pragma once
#include <Arduino.h>

class Adafruit_GFX {
  public:
    void fillRect(int16_t, int16_t, int16_t, int16_t, uint16_t) {}
    void drawFastHLine(int16_t, int16_t, int16_t, uint16_t) {}
    void drawRect(int16_t, int16_t, int16_t, int16_t, uint16_t) {}
};
