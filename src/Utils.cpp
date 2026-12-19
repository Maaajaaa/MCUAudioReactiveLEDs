#include "Utils.h"

  float fclampf(float value, float minVal, float maxVal) {
    return std::max(minVal, std::min(value, maxVal));
  }