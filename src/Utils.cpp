#include "Utils.h"

  float fclampf(float value, float minVal, float maxVal) {
    return std::max(minVal, std::min(value, maxVal));
  }

  float toDecibels(float magnitude)
  {
    return 10.0f * std::log10(magnitude);
  }

  float toMagnitude(float decibels)
  {
    return std::pow(10.0f, decibels / 10.0f);
  }
