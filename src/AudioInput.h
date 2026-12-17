#pragma once

#include <stdbool.h>
#include <stdint.h>

bool startRecordingToBufferInNewThread(uint32_t n_samples);
bool waitUntilCaptureBufferFull(uint8_t *bufferIndex);
const int16_t *getCaptureBuffer(uint8_t bufferIndex);
void releaseCaptureBuffer(uint8_t bufferIndex);
