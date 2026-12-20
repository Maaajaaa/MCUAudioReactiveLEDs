//Generated with Gemini
#include <vector>
#include <algorithm>
#include <cmath>

class BandNoiseFloorTracker {
public:
    // num_bands: number of log-spaced bands (e.g., 32 or 64)
    // history_len: number of frames to look back (e.g., 250 frames = ~5 sec at 50 FPS)
    // min_clamp: hard floor in linear units to ignore digital silence (e.g., 1e-7f)
    BandNoiseFloorTracker(size_t num_bands, size_t history_len = 250, float min_clamp = 1e-7f)
        : num_bands_(num_bands),
          history_len_(history_len),
          min_clamp_(min_clamp),
          write_idx_(0),
          filled_(false),
          history_(num_bands * history_len, 1.0f),
          smoothed_floor_(num_bands, min_clamp) {}

    // Call once per FFT frame with linear energy/magnitude for each log band.
    // Writes noise-reduced linear energy into out_clean_energy.
    void process(float band_energy[]) {

        for (size_t b = 0; b < num_bands_; ++b) {
            float val = band_energy[b];

            // 1. Store current value in circular buffer (ignore pure digital zero)
            float safe_val = (val > min_clamp_) ? val : min_clamp_;
            history_[b * history_len_ + write_idx_] = safe_val;

            // 2. Find minimum across the valid window for this band
            size_t count = filled_ ? history_len_ : (write_idx_ + 1);
            const float* band_hist = &history_[b * history_len_];
            float raw_min = *std::min_element(band_hist, band_hist + count);

            // 3. Smooth the floor so it doesn't jump when an old quiet frame expires
            // 0.05f = ~20-frame smoothing; adjust to taste
            smoothed_floor_[b] += 0.05f * (raw_min - smoothed_floor_[b]);

            // 4. Subtract noise floor in linear space (spectral subtraction)
            // Clamp to min_clamp_ so your subsequent log10f() is NEVER negative-inf or NaN
            float clean = val - smoothed_floor_[b];
            band_energy[b] = std::fmaxf(clean, min_clamp_);
        }

        // Advance circular write pointer
        write_idx_++;
        if (write_idx_ >= history_len_) {
            write_idx_ = 0;
            filled_ = true;
        }
    }

    // Optional: get the current estimated linear floor for band b
    float getFloor(size_t b) const { return smoothed_floor_[b]; }

private:
    size_t num_bands_;
    size_t history_len_;
    float min_clamp_;
    size_t write_idx_;
    bool filled_;
    std::vector<float> history_;
    std::vector<float> smoothed_floor_;
};
