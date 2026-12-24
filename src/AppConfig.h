#pragma once

#define ENABLE_SERVER_FEATURES
#define FFT_SIZE 1024
#define SAMPLE_RATE 48000
#define FFT_BIN_SPACING (SAMPLE_RATE / FFT_SIZE)
#define FFT_SLICE_SIZE FFT_SIZE

// Set to 0 to expose individual non-DC FFT bins; otherwise use this many
// logarithmically spaced bands. 32 bands is a useful default for visualization.
#define LOG_BIN_COUNT 32
