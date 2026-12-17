#include <Arduino.h>
#include "AppConfig.h"
#include "Animation.h"
#include "AudioDSP.h"
#include "AudioInput.h"
#include "Network.h"

void setup() {
  initializeAnimation();
  Serial.begin(115200);
  while (!Serial) {
  }

  Serial.println("ESP32 Dragon");
  stripBootAnimation();

  if (!initializeDSP()) {
    return;
  }

#ifdef ENABLE_SERVER_FEATURES
  initNetworkFeaturesBlocking();
#endif

  Serial.println("Boot animation finished");
  delay(2 * 1000);
  clearAnimation();

  initializeAnimationProcessing();

  if (!startRecordingToBufferInNewThread(FFT_SLICE_SIZE)) {
    Serial.println("Failed to start audio capture");
  }
}

void loop() {
  uint8_t bufferIndex;
  if (!waitUntilCaptureBufferFull(&bufferIndex)) {
    Serial.println("ERR: Failed to record audio...");
    return;
  }

  runDSP(bufferIndex);
  displayAnimation();

#ifdef ENABLE_SERVER_FEATURES
  updateServerData();
#endif
}
