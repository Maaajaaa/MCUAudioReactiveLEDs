#include "Utils.h"

  float fclampf(float value, float minVal, float maxVal) {
    return std::max(minVal, std::min(value, maxVal));
  }

  float toDecibels(float magnitude)
  {
    return 20.0f * std::log10(magnitude + 1e-9);
  }

  float toMagnitude(float decibels)
  {
    return std::pow(10.0f, decibels / 10.0f);
  }

RGBColour hsvToRgb(uint8_t h, uint8_t s, uint8_t v)
{
  if (s == 0) return {v, v, v};

  uint8_t region = h / 43;
  uint8_t remainder = (h - (region * 43)) * 6;

  uint8_t p = (v * (255 - s)) >> 8;
  uint8_t q = (v * (255 - ((s * remainder) >> 8))) >> 8;
  uint8_t t = (v * (255 - ((s * (255 - remainder)) >> 8))) >> 8;

  switch (region) {
      case 0:  return {v, t, p};
      case 1:  return {q, v, p};
      case 2:  return {p, v, t};
      case 3:  return {p, q, v};
      case 4:  return {t, p, v};
      default: return {v, p, q};
  }
}


RGBColour dimRGBColour(RGBColour color, uint8_t dimFactor)
{
  if(dimFactor < 30){
    dimFactor = 0;
  }
  float fdimFactor = static_cast<float>(dimFactor) / 255.0f;
  //if its negative set to 0.0
  fdimFactor = std::fmaxf(0.0f, fdimFactor);
  return RGBColour{
      static_cast<uint8_t>(color.r * fdimFactor),
      static_cast<uint8_t>(color.g * fdimFactor),
      static_cast<uint8_t>(color.b * fdimFactor)
  };
}

float lowPassFilter(float alpha, float y, float y_prev) {
  //based on simple FOC equation https://docs.simplefoc.com/low_pass_filter
  // calculate the filtering
  //float alpha = Tf/(Tf + Ts);
  return alpha * y_prev + (1.0f - alpha) * y;
}
