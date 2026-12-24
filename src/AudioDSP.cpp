#include "AudioDSP.h"
#include "Utils.h"

#include <Arduino.h>
#include <algorithm>
#include <cmath>
#include "esp_dsp.h"
#include "AudioInput.h"
#include "BandFloorNoiseTracker.h"

static_assert(LOG_BIN_COUNT == 0 || LOG_BIN_COUNT <= MAX_SPECTRUM_BINS,
              "LOG_BIN_COUNT must be 0 or no greater than the available FFT bins");

static float fftInOut[FFT_SIZE * 2];
static float window[FFT_SIZE];
static float aWeighting[FFT_SIZE / 2];


float phaseAngles[FFT_SIZE / 2];
bool debug_dsp = false;
bool debug_filterbank_outputs = false;
//we need the sum of the window to normalize the output of the FFT into 0..1
float windowSum;

static constexpr uint16_t spectrumBinCount =
    LOG_BIN_COUNT == 0 ? MAX_SPECTRUM_BINS : LOG_BIN_COUNT;
static uint16_t spectrumStartBin[spectrumBinCount];
static uint16_t spectrumEndBin[spectrumBinCount];
static float spectrumBandGains[spectrumBinCount];
//float bandMagnitudes[spectrumBinCount];
static portMUX_TYPE spectrumGainMux = portMUX_INITIALIZER_UNLOCKED;

static constexpr float MIN_SPECTRUM_GAIN = 0.0f;
static constexpr float MAX_SPECTRUM_GAIN = 4.0f;
static constexpr float SPECTRUM_FLOOR_DB = -80.0f;

BandNoiseFloorTracker floorTracker(LOG_BIN_COUNT, 250, toMagnitude(SPECTRUM_FLOOR_DB));


static float aWeightingGain(float frequencyHz) {
    if (frequencyHz <= 0.0f) {
        return 0.0f;
    }

    const float f2 = frequencyHz * frequencyHz;
    const float numerator = 12194.0f * 12194.0f * f2 * f2;
    const float denominator =
        (f2 + 20.6f * 20.6f) *
        sqrtf((f2 + 107.7f * 107.7f) * (f2 + 737.9f * 737.9f)) *
        (f2 + 12194.0f * 12194.0f);

    // response * 10^(0.1f) / peakGain ≈ response / 0.919495f
    constexpr float peakResponse = 0.919495f;
    float normalized = (numerator / denominator) / peakResponse;

    if (normalized < 0.0f) return 0.0f;
    if (normalized > 1.0f) return 1.0f;
    return normalized;
}


uint16_t getSpectrumBinCount() {
  return spectrumBinCount;
}

float getSpectrumBinLowHz(uint16_t index) {
  if (index >= spectrumBinCount) {
    return 0.0f;
  }
  return spectrumStartBin[index] * static_cast<float>(SAMPLE_RATE) / FFT_SIZE;
}

float getSpectrumBinHighHz(uint16_t index) {
  if (index >= spectrumBinCount) {
    return 0.0f;
  }
  return (spectrumEndBin[index] - 1) * static_cast<float>(SAMPLE_RATE) / FFT_SIZE;
}

float getSpectrumBandGain(uint16_t index) {
  if (index >= spectrumBinCount) {
    return 0.0f;
  }

  portENTER_CRITICAL(&spectrumGainMux);
  const float gain = spectrumBandGains[index];
  portEXIT_CRITICAL(&spectrumGainMux);
  return gain;
}

float getNoiseFloorDb(uint16_t bandIndex) {
  return toDecibels(floorTracker.getFloor(bandIndex));
}

int BandFromHz(unsigned int Hz)
{
  for (uint16_t i = 0; i < LOG_BIN_COUNT; ++i) {
    //if the frequency is greater than the start of the band, return that band index
    if (Hz >= getSpectrumBinLowHz(i) && Hz <= getSpectrumBinHighHz(i)) {
      return i; // Return the band index (0-based)
    }
  }
  return -1; // Return an invalid band index if Hz is out of range
}

bool setSpectrumBandGain(uint16_t index, float gain) {
  if (index >= spectrumBinCount || !std::isfinite(gain) ||
      gain < MIN_SPECTRUM_GAIN || gain > MAX_SPECTRUM_GAIN) {
    return false;
  }

  portENTER_CRITICAL(&spectrumGainMux);
  spectrumBandGains[index] = gain;
  portEXIT_CRITICAL(&spectrumGainMux);
  return true;
}

bool initializeDSP() {
  esp_err_t ret = dsps_fft2r_init_fc32(nullptr, FFT_SIZE);
  if (ret != ESP_OK) {
    Serial.printf("Not possible to initialize FFT2R. Error = %i", ret);
    return false;
  }

  ret = dsps_fft4r_init_fc32(nullptr, FFT_SIZE);
  if (ret != ESP_OK) {
    Serial.printf("Not possible to initialize FFT4R. Error = %i", ret);
    return false;
  }
  //calculate the hamming window for the FFT
  dsps_wind_hann_f32(window, FFT_SIZE);

  //calculate the sum of the window for normalization
  windowSum = 0.0f;
  for (uint16_t i = 0; i < FFT_SIZE; ++i) {
    windowSum += window[i];
  }

  //calculate the A-weighting for each FFT bin
  for (uint16_t bin = 1; bin < FFT_SIZE / 2; ++bin) {
    const float frequency = bin * static_cast<float>(SAMPLE_RATE) / FFT_SIZE;
    aWeighting[bin] = aWeightingGain(frequency);
  }

  for (uint16_t band = 0; band < spectrumBinCount; ++band) {
    spectrumBandGains[band] = 1.0f;
  }

  if (LOG_BIN_COUNT == 0) {
    for (uint16_t i = 0; i < spectrumBinCount; ++i) {
      spectrumStartBin[i] = i + 1;
      spectrumEndBin[i] = i + 2;
    }
  } else {
    const float maxBinExclusive = FFT_SIZE / 2.0f;
    const float logMaxBin = logf(maxBinExclusive);
    //ignore bin 1 as it contains DC and Nyquist
    uint16_t previousEdge = 1;
    for (uint16_t i = 0; i < spectrumBinCount; ++i) {
      const uint16_t bandsRemaining = spectrumBinCount - i - 1;
      const float fraction = static_cast<float>(i + 1) / spectrumBinCount;
      uint16_t nextEdge = static_cast<uint16_t>(
          roundf(expf(logMaxBin * fraction)));
      const uint16_t latestAllowedEdge =
          static_cast<uint16_t>(FFT_SIZE / 2) - bandsRemaining;
      if (nextEdge <= previousEdge) {
        nextEdge = previousEdge + 1;
      }
      if (nextEdge > latestAllowedEdge) {
        nextEdge = latestAllowedEdge;
      }

      spectrumStartBin[i] = previousEdge;
      spectrumEndBin[i] = nextEdge;
      previousEdge = nextEdge;
    }
  }

  return true;
}

void runDSP(uint8_t bufferIndex){
  const int16_t *samples = getCaptureBuffer(bufferIndex);
  if (samples == nullptr) {
    releaseCaptureBuffer(bufferIndex);
    return;
  }

  static float previousFrameRms = 0.0f;
  static int notPrintedFor = 0;
  unsigned int start_dsp = dsp_get_cpu_cycle_count();
  float framePower = 0.0f;

  //apply hamming window and copy over "old" data
  for(uint32_t i = 0; i < FFT_SLICE_SIZE; i++){
    
    // Most 24-bit I2S mics (e.g., INMP441) left-align 24 bits inside a 32-bit word
    float normalized = (float)(samples[i] >> 8);// / 8388608.0f;
    framePower += normalized * normalized;
    fftInOut[i] = normalized * window [i];
  }
  // The FFT input is now local, so the captured frame can be reused.
  releaseCaptureBuffer(bufferIndex);

  //calculate RMS of the frame for detecting sudden jumps in volume
  const float frameRms = sqrtf(framePower / FFT_SLICE_SIZE);

  if (previousFrameRms > 0.0f && frameRms > previousFrameRms * 4.0f) {
    previousFrameRms = frameRms / 4.0f;
    Serial.printf("Warning: Sudden jump in RMS detected (%.2f -> %.2f). Clamping to %.2f\n",
                  previousFrameRms, frameRms, previousFrameRms);
    return;
  }
  previousFrameRms = frameRms;

  esp_err_t ret;
  //run FFT
  ret = dsps_fft2r_fc32(fftInOut, FFT_SIZE >> 1);
  if (ret  != ESP_OK) {
    Serial.printf("FAILED to run FFT4R. Error = %i", ret);
    return;
  }
  // Bit reverse
  ret = dsps_bit_rev2r_fc32(fftInOut, FFT_SIZE >> 1);
  if (ret  != ESP_OK) {
    Serial.printf("FAILED to run dsps_bit_rev4r_fc32. Error = %i", ret);
    return;
  }

  //Convert one complex vector with length N/2 to one real spectrum vector with length N/2
  ret = dsps_cplx2real_fc32(fftInOut, FFT_SIZE >> 1);
  if (ret  != ESP_OK) {
    Serial.printf("FAILED to run dsps_cplx2real_fc32. Error = %i", ret);
    return;
  }

  //calculate the phase angles for each FFT bin
  // 1 to ignore DC and the mirrored half of the real-valued spectrum.
  for (uint16_t bin = 1; bin < FFT_SIZE / 2; ++bin) {
    phaseAngles[bin] = atan2f(fftInOut[bin * 2 + 1], fftInOut[bin * 2]);
  }

  for (uint16_t band = 0; band < spectrumBinCount; ++band) {
    float powerSum = 0.0f;
    const uint16_t firstBin = spectrumStartBin[band];
    const uint16_t endBin = spectrumEndBin[band];
    for (uint16_t bin = firstBin; bin < endBin; ++bin) {
      const float real = fftInOut[bin * 2];
      const float imaginary = fftInOut[bin * 2 + 1];
      // Calculate the magnitude of the complex number (real, imaginary).
      // Normalize the magnitude by the sum of the window to account for the windowing effect.
      const float magnitude = sqrtf(real * real + imaginary * imaginary) * (2.0f / windowSum);
      powerSum += (magnitude * aWeighting[bin]) * (magnitude * aWeighting[bin]);
    }
    const float bandMagnitude = sqrtf(powerSum / (endBin - firstBin));
    bandMagnitudes[band] = bandMagnitude;
  }

  //Noise floor tracking and subtraction
  floorTracker.process(bandMagnitudes);

  for (uint16_t band = 0; band < spectrumBinCount; ++band) {
    // Apply gain and clamp to the range [0, SPECTRUM_MAX_DB].
    // adjust the gain to control the visual representation of the spectrum.
    energies[band] = toDecibels(bandMagnitudes[band]) * getSpectrumBandGain(band);
  }

  unsigned int end_dsp = dsp_get_cpu_cycle_count();

  if(debug_dsp){
    Serial.print("FFT-bin phase:");
    for (uint16_t bin = 1; bin < 16; ++bin) {
      const float frequency = bin * static_cast<float>(SAMPLE_RATE) / FFT_SIZE;
      Serial.printf("%.1f Hz (bin %u): %.2f; ", frequency, bin, phaseAngles[bin]);
    }

    Serial.print("\nSpectrum peaks above baseline:");
    for (uint16_t band = 0; band < spectrumBinCount && band < 15; ++band) {
      Serial.printf("%.0f-%.0f Hz: %.2f dB; ",
                    getSpectrumBinLowHz(band), getSpectrumBinHighHz(band),
                    energies[band]);
    }

    Serial.print("\nReal vals:");
    for (uint16_t bin = 1; bin < 16; ++bin) {
      Serial.printf("%.1f Hz: %.2f; ",
                    bin * static_cast<float>(SAMPLE_RATE) / FFT_SIZE,
                    fftInOut[bin * 2]);
    }

    Serial.println();
    Serial.println();
  }


  notPrintedFor++;
  if(notPrintedFor > 20 && debug_dsp){
  Serial.printf("DSP took: %f us / %i ticks\n", (end_dsp - start_dsp) /240.0, (end_dsp - start_dsp) );
  //using FFT4R @ 256 DSP took: 113.325000 us / 27198 ticks
  //using FFT4R @ 4096 DSP took: 2036.950000 us / 488868 ticks

  //using FFT2R @ 256 DSP DSP took: 138.216667 us / 33172 ticks
  //using FFT2R @ 512 DSP took: 293.220833 us / 70373 ticks
  //using FFT2R @ 1024 DSP took: 616.895833 us / 148055 ticks
  //using FFT2R @ 2048 DSP took: 1314.250000 us / 315420 ticks
  //using FFT2R @ 4096 DSP took: 2775.645833 us / 666155 ticks

  notPrintedFor = 0;
  }
}
