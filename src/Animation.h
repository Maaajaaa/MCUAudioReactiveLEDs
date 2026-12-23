#pragma once
#include <stdint.h>
#include "Utils.h"
#include <array>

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
void runInstrumentEffects(RGBColour pixelArray[]);

constexpr std::array<RGBColour, 32> BAND_COLORS = {{
  //the vivid descriptions stem from gemini...
    // --- SUB-BASS & BASS (Bands 0–7: Deep, heavy reds, purples, and blues) ---
    {110,   0, 255}, // 0: Ultraviolet (Sub-bass rumble)
    { 75,   0, 255}, // 1: Indigo
    {255,   0,   0}, // 2: Pure Red (Kick drum punch)
    {255,  20,  45}, // 3: Laser Coral
    {255,   0,  65}, // 4: Crimson Rose
    {255,  35,   0}, // 5: Scarlet
    {  0,   0, 255}, // 6: Pure Blue (Bassline)
    {  0,  45, 255}, // 7: Royal Blue

    // --- LOW MIDS (Bands 8–15: Warm oranges, magentas, and violets) ---
    {145,   0, 255}, // 8: Violet
    {255,   0, 255}, // 9: Magenta
    {255,   0, 195}, // 10: Electric Flamingo
    {255,   0, 150}, // 11: Hot Pink
    {255,  70,   0}, // 12: Deep Orange
    {255, 110,   0}, // 13: Tangerine
    {255, 110,  80}, // 14: Peach / Soft Coral
    {185, 100, 255}, // 15: Lavender

    // --- UPPER MIDS / VOCALS (Bands 16–23: Greens, golds, and warm yellows) ---
    {255, 150,   0}, // 16: Amber
    {255, 190,   0}, // 17: Gold
    {255, 220,   0}, // 18: Yellow
    {230, 255,   0}, // 19: Warm Lemon
    {150, 255,   0}, // 20: Chartreuse
    { 75, 255,   0}, // 21: Lime
    {  0, 255,   0}, // 22: Pure Green
    {  0, 255,  65}, // 23: Emerald

    // --- PRESENCE & TREBLE (Bands 24–31: Crisp aquas, cyans, and bright pastels) ---
    {  0, 255, 140}, // 24: Mint Green
    {100, 255, 175}, // 25: Seafoam Pastel
    {  0, 255, 200}, // 26: Turquoise
    {  0, 255, 255}, // 27: Cyan
    {  0, 230, 255}, // 28: Electric Teal
    {  0, 190, 255}, // 29: Ice Blue
    {  0, 115, 255}, // 30: Azure
    {100, 185, 255}  // 31: Sky Pastel (Hi-hats / cymbals)
}};
