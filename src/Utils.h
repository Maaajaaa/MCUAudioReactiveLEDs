#pragma once

#include <algorithm>
#include <cmath>

struct RGBColour {
  uint8_t r;
  uint8_t g;
  uint8_t b;
};

float fclampf(float value, float minVal, float maxVal);

float toDecibels(float magnitude);

float toMagnitude(float decibels);

float lowPassFilter(float alpha, float y, float y_prev);

// By Gemini: Fast integer-only HSV to RGB conversion (0-255 inputs)
RGBColour hsvToRgb(uint8_t h, uint8_t s, uint8_t v);

RGBColour dimRGBColour(RGBColour color, uint8_t dimFactor);