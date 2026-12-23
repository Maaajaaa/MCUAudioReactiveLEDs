#pragma once
#include <stdint.h>
#include "Utils.h"

void initializeAnimation();
void initializeAnimationProcessing();
void stripBootAnimation();
void clearAnimation();
void displayAnimation();
float getAnimationSpeed();
bool setAnimationSpeed(float speed);

unsigned int getAnimationSteps();
void updateStrongestFrame(RGBColour nextPixel, float& strongestFrameScore, RGBColour& strongestFrame);
void updatePixelArray(RGBColour nextPixel, RGBColour pixelArray[], int animationSteps);
RGBColour lowPassFilterRGB(RGBColour rgbColourCurrent, RGBColour rgbColourLast);
RGBColour colorBandMixing(const float rawEnergies[]);
float updateRollingAverage(float newVal);
RGBColour bandsToColour(const float rawEnergies[32]);
