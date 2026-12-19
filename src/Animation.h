#pragma once
#include <stdint.h>

struct RGBColour {
  uint8_t r;
  uint8_t g;
  uint8_t b;
};

void initializeAnimation();
void initializeAnimationProcessing();
void stripBootAnimation();
void clearAnimation();
void displayAnimation();
float getAnimationSpeed();
bool setAnimationSpeed(float speed);
RGBColour bandsToColour(const float rawEnergies[32]);
