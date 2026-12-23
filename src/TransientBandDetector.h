#include <stdint.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include "Utils.h"
#include "AudioDSP.h"

template <size_t NUM_BANDS>
class BandTransientDetector {
public:
    float maxDbPerSec = 600.0f;
    float smoothingAlpha = 0.25f;
    float noiseGateDb = 1.5f;

    BandTransientDetector() {
        reset();
    }

    void reset() {
        memset(prevDb_, 0, sizeof(prevDb_));
        memset(smoothedRate_, 0, sizeof(smoothedRate_));
        memset(output_, 0, sizeof(output_));
        firstFrame_ = true;
        prevScratchPeakBand_ = 0;
        scratchMomentum_ = 0.0f;
    }

    void updateFromDb(const float* currentDb, uint16_t hopSize, float sampleRate) {
        float dt = static_cast<float>(hopSize) / sampleRate;
        if (dt <= 0.0f) return;

        if (firstFrame_) {
            memcpy(prevDb_, currentDb, sizeof(prevDb_));
            firstFrame_ = false;
            return;
        }

        for (size_t i = 0; i < NUM_BANDS; ++i) {
            float deltaDb = currentDb[i] - prevDb_[i];
            prevDb_[i] = currentDb[i];

            if (fabsf(deltaDb) < noiseGateDb) {
                deltaDb = 0.0f;
            }

            float instantRate = deltaDb / dt;
            smoothedRate_[i] = applySmoothing(smoothedRate_[i], instantRate, smoothingAlpha);
            output_[i] = mapRateToInt8(smoothedRate_[i], maxDbPerSec);
        }

        updateScratchTracker();
    }

    void updateFromLinear(const float* linearEnergy, uint16_t hopSize, float sampleRate) {
        float tempDb[NUM_BANDS];
        for (size_t i = 0; i < NUM_BANDS; ++i) {
            tempDb[i] = toDecibels(linearEnergy[i]);
        }
        updateFromDb(tempDb, hopSize, sampleRate);
    }

    const int8_t* getRates() const {
        return output_;
    }

    // --- Frequency-Based Range Helpers ---

    int8_t getFreqRangeAverage(unsigned int minHz, unsigned int maxHz) const {
        size_t startBand = clampBand(BandFromHz(minHz));
        size_t endBand = clampBand(BandFromHz(maxHz));
        if (startBand > endBand) return 0;

        int32_t sum = 0;
        size_t count = (endBand - startBand) + 1;
        for (size_t i = startBand; i <= endBand; ++i) {
            sum += output_[i];
        }
        return static_cast<int8_t>(sum / static_cast<int32_t>(count));
    }

    // peaks are positive for rising transients, negative for falling transients, and zero for no change
    int8_t getFreqRangePeak(unsigned int minHz, unsigned int maxHz) const {
        size_t startBand = clampBand(BandFromHz(minHz));
        size_t endBand = clampBand(BandFromHz(maxHz));
        if (startBand > endBand) return 0;

        int8_t peak = -128;
        for (size_t i = startBand; i <= endBand; ++i) {
            if (output_[i] > peak) {
                peak = output_[i];
            }
        }
        return peak;
    }

    // --- Percussion Detectors (0 to 127) ---

    int8_t getKickIntensity() const {
        int8_t avg = getFreqRangeAverage(45, 110);
        return (avg > 0) ? avg : 0;
    }

    int8_t getSubBassIntensity() const {
        int8_t avg = getFreqRangeAverage(25, 55);
        return (avg > 0) ? avg : 0;
    }

    int8_t getSnareIntensity() const {
        int8_t body = getFreqRangePeak(150, 280);
        int8_t snap = getFreqRangeAverage(2500, 5500);
        if (body <= 0 || snap <= 0) return 0;
        return static_cast<int8_t>(sqrtf(static_cast<float>(body) * static_cast<float>(snap)));
    }

    int8_t getClapIntensity() const {
        int8_t body = getFreqRangeAverage(250, 500);
        int8_t burst = getFreqRangeAverage(1500, 6000);
        if (body <= 0 || burst <= 0) return 0;
        return static_cast<int8_t>((static_cast<int16_t>(body) + burst) / 2);
    }

    int8_t getHiHatIntensity() const {
        int8_t avg = getFreqRangeAverage(6500, 16000);
        int8_t peak = getFreqRangePeak(6500, 16000);
        if (peak <= 0) return 0;
        int16_t blend = (static_cast<int16_t>(avg) + peak) / 2;
        return (blend > 0) ? static_cast<int8_t>(blend) : 0;
    }

    // --- DJ Scratch Detector (0 to 127) ---

    /**
     * Detects rapid pitch sweeps (chirps) between 600 Hz and 4 kHz.
     * High values indicate fast back-and-forth record/jog movement.
     */
    int8_t getScratchIntensity() const {
        int32_t val = static_cast<int32_t>(scratchMomentum_);
        if (val > 127) return 127;
        if (val < 0) return 0;
        return static_cast<int8_t>(val);
    }

    // --- Unclassified Mid/High Color Visualizer ---

    /**
     * Generates an 8-bit RGB color unique to the active frequencies & harmonic
     * sequence in the mid-to-high range (300 Hz - 10 kHz) for vocals, synths, and FX.
     *  
     * @param minTriggerThreshold Minimum transient rise (0-127) required to light up.
     */
    RGBColour getMidHighColor(int8_t minTriggerThreshold = 15) const {
        size_t startBand = clampBand(BandFromHz(300));
        size_t endBand = clampBand(BandFromHz(10000));
        if (startBand >= endBand) return {0, 0, 0};

        // Find the top 3 rising peaks in the mid-high range
        size_t top1Band = startBand, top2Band = startBand, top3Band = startBand;
        int8_t top1Val = 0, top2Val = 0, top3Val = 0;

        int32_t weightedBandSum = 0;
        int32_t totalWeight = 0;

        for (size_t i = startBand; i <= endBand; ++i) {
            int8_t val = output_[i];
            if (val > minTriggerThreshold) {
                weightedBandSum += static_cast<int32_t>(i - startBand) * val;
                totalWeight += val;

                if (val > top1Val) {
                    top3Val = top2Val; top3Band = top2Band;
                    top2Val = top1Val; top2Band = top1Band;
                    top1Val = val;     top1Band = i;
                } else if (val > top2Val) {
                    top3Val = top2Val; top3Band = top2Band;
                    top2Val = val;     top2Band = i;
                } else if (val > top3Val) {
                    top3Val = val;     top3Band = i;
                }
            }
        }

        // Return black if nothing is rising above threshold
        if (top1Val <= minTriggerThreshold || totalWeight == 0) {
            return {0, 0, 0};
        }

        // 1. Base Hue from Spectral Centroid (0 to 180 range)
        size_t span = (endBand - startBand) + 1;
        float centroidNorm = static_cast<float>(weightedBandSum) / (static_cast<float>(totalWeight) * span);
        uint8_t baseHue = static_cast<uint8_t>(centroidNorm * 200.0f);

        // 2. Sequence Offset: Adds uniqueness based on the interval between the 1st and 2nd harmonics
        int8_t interval = static_cast<int8_t>(top2Band) - static_cast<int8_t>(top1Band);
        uint8_t sequenceShift = static_cast<uint8_t>(interval * 11); // Prime multiplier spreads colors cleanly

        uint8_t finalHue = baseHue + sequenceShift; // Intentional uint8 wrap-around

        // 3. Saturation: Slightly lower (more pastel/white) when broadband noise hits, vivid for pure notes
        uint8_t saturation = (top3Val > (top1Val * 0.8f)) ? 190 : 255;

        // 4. Brightness (Value): Scales with the strongest peak (mapped 0-127 -> 0-255)
        uint16_t brightness = static_cast<uint16_t>(top1Val) * 2;
        if (brightness > 255) brightness = 255;

        return hsvToRgb(finalHue, saturation, static_cast<uint8_t>(brightness));
    }

private:
    float prevDb_[NUM_BANDS];
    float smoothedRate_[NUM_BANDS];
    int8_t output_[NUM_BANDS];
    bool firstFrame_;

    size_t prevScratchPeakBand_;
    float scratchMomentum_;

    // Tracks rapid frequency sweeps across bands 600 Hz - 4 kHz
    void updateScratchTracker() {
        size_t startBand = clampBand(BandFromHz(600));
        size_t endBand = clampBand(BandFromHz(4000));
        if (startBand >= endBand) return;

        size_t peakBand = startBand;
        int8_t peakVal = 0;
        int32_t activeBands = 0;

        for (size_t i = startBand; i <= endBand; ++i) {
            if (output_[i] > 20) {
                activeBands++;
                if (output_[i] > peakVal) {
                    peakVal = output_[i];
                    peakBand = i;
                }
            }
        }

        // Scratches are narrow-band sweeps (not broadband noise like a snare/crash)
        bool isNarrowSweep = (peakVal > 30) && (activeBands <= 4);

        if (isNarrowSweep && prevScratchPeakBand_ >= startBand && prevScratchPeakBand_ <= endBand) {
            int bandJump = abs(static_cast<int>(peakBand) - static_cast<int>(prevScratchPeakBand_));
            
            // A jump of 1 to 4 bands per frame indicates rapid pitch modulation
            if (bandJump >= 1 && bandJump <= 4) {
                float impulse = static_cast<float>(peakVal) * (0.6f + 0.25f * bandJump);
                scratchMomentum_ = (scratchMomentum_ * 0.5f) + (impulse * 0.7f);
            } else {
                scratchMomentum_ *= 0.65f; // Decay if pitch stays stationary (e.g. steady vocal note)
            }
        } else {
            scratchMomentum_ *= 0.60f; // Decay when silent or broadband
        }

        if (peakVal > 20) {
            prevScratchPeakBand_ = peakBand;
        }
    }

    static size_t clampBand(unsigned int band) {
        return (band >= NUM_BANDS) ? (NUM_BANDS - 1) : static_cast<size_t>(band);
    }

    static float applySmoothing(float currentSmooth, float newValue, float alpha) {
        return (alpha * currentSmooth) + ((1.0f - alpha) * newValue);
    }

    static int8_t mapRateToInt8(float rateDbPerSec, float maxScale) {
        float normalized = (rateDbPerSec / maxScale) * 127.0f;
        if (normalized > 127.0f) return 127;
        if (normalized < -128.0f) return -128;
        return static_cast<int8_t>(normalized);
    }
};
