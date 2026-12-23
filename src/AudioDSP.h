#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "AppConfig.h"

constexpr uint16_t MAX_SPECTRUM_BINS = FFT_SIZE / 2 - 1;
constexpr float SPECTRUM_MIN_DB = 0.0f;
constexpr float SPECTRUM_MAX_DB = 80.0f;

extern float phaseAngles[FFT_SIZE / 2];
extern float energies[LOG_BIN_COUNT];
extern float bandMagnitudes[LOG_BIN_COUNT];
extern bool debug_dsp;
extern bool debug_filterbank_outputs;

bool initializeDSP();
void runDSP(uint8_t bufferIndex);
uint16_t getSpectrumBinCount();
float getSpectrumBinLowHz(uint16_t index);
float getSpectrumBinHighHz(uint16_t index);
float getSpectrumBandGain(uint16_t index);
bool setSpectrumBandGain(uint16_t index, float gain);
float getNoiseFloorDb(uint16_t bandIndex);

int BandFromHz(unsigned int Hz);
