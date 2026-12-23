#include "AudioInput.h"

#include <Arduino.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2s.h"
#include "esp_dsp.h"
#include "AppConfig.h"

static const uint32_t sample_buffer_size = FFT_SLICE_SIZE;
static int16_t sampleBuffer[sample_buffer_size];
static int16_t *captureBuffers[2];

enum BufferState : uint8_t { FREE, FILLING, READY, PROCESSING };
static BufferState bufferState[2] = { FILLING, FREE };
static int fillingBuffer = 0;
static uint32_t fillingLength = 0;
static uint32_t droppedSamples = 0;
static portMUX_TYPE bufferMux = portMUX_INITIALIZER_UNLOCKED;
static bool record_status = true;

static void audio_inference_callback(uint32_t n_bytes);
static void capture_samples(void *arg);
static int i2s_init(uint32_t sampling_rate);
static int i2s_deinit(void);
static void microphone_inference_end(void);

static void audio_inference_callback(uint32_t n_bytes) {
  const uint32_t sampleCount = n_bytes / sizeof(sampleBuffer[0]);

  for (uint32_t i = 0; i < sampleCount; ++i) {
    if (fillingBuffer < 0) {
      int freeBuffer = -1;

      // Check for a released buffer only when capture has no current buffer.
      portENTER_CRITICAL(&bufferMux);
      for (int b = 0; b < 2; ++b) {
        if (bufferState[b] == FREE) {
          freeBuffer = b;
          break;
        }
      }
      if (freeBuffer >= 0) {
        fillingBuffer = freeBuffer;
        fillingLength = 0;
        bufferState[freeBuffer] = FILLING;
      }
      portEXIT_CRITICAL(&bufferMux);
    }

    if (fillingBuffer < 0) {
      ++droppedSamples;
      //print dropped samples every 100 samples, so we don't spam the serial output
      if(droppedSamples % 1000 == 0){
        Serial.printf("Dropped %u samples\n", droppedSamples);
      }
      continue; // Don't overwrite a ready or processing frame.
    }

    captureBuffers[fillingBuffer][fillingLength++] = sampleBuffer[i];

    if (fillingLength == FFT_SLICE_SIZE) {
      portENTER_CRITICAL(&bufferMux);
      bufferState[fillingBuffer] = READY;
      fillingBuffer = -1;
      fillingLength = 0;
      portEXIT_CRITICAL(&bufferMux);
    }
  }
}

static void capture_samples(void *arg) {

  const int32_t i2s_bytes_to_read = (uint32_t)arg;
  size_t bytes_read = i2s_bytes_to_read;

  while (record_status) {

    /* read data at once from i2s */
    i2s_read((i2s_port_t)1, (void *)sampleBuffer, i2s_bytes_to_read, &bytes_read, 100);

    if (bytes_read <= 0) {
      Serial.printf("Error in I2S read : %d", bytes_read);
    } else {
      if (bytes_read < i2s_bytes_to_read) {
        Serial.printf("Partial I2S read");
      }else{
        //only send callback when we have a full buffer, otherwise we may get callbacks with partial data
        audio_inference_callback(i2s_bytes_to_read);
      }
    }
  }
  vTaskDelete(NULL);
}

/**
 * @brief      Init inferencing struct and setup/start PDM
 *
 * @param[in]  n_samples  The n samples
 *
 * @return     { description_of_the_return_value }
 */
bool startRecordingToBufferInNewThread(uint32_t n_samples) {
  captureBuffers[0] = (signed short *)malloc(n_samples * sizeof(signed short));

  if (captureBuffers[0] == NULL) {
    return false;
  }

  captureBuffers[1] = (signed short *)malloc(n_samples * sizeof(signed short));

  if (captureBuffers[1] == NULL) {
    free(captureBuffers[0]);
    return false;
  }

  bufferState[0] = FILLING;
  bufferState[1] = FREE;
  fillingBuffer = 0;
  fillingLength = 0;
  droppedSamples = 0;

  if (i2s_init(SAMPLE_RATE)) {
    Serial.printf("Failed to start I2S!");
  }

  delay(100);

  record_status = true;

  xTaskCreate(capture_samples, "CaptureSamples", 1024 * 32, (void *)sample_buffer_size, 10, NULL);

  return true;
}

/**
 * @brief      Wait on new data
 *
 * @return     True when finished
 */
bool waitUntilCaptureBufferFull(uint8_t *bufferIndex) {
  if (bufferIndex == NULL) {
    return false;
  }

  while (true) {
    bool foundReadyBuffer = false;

    portENTER_CRITICAL(&bufferMux);
    for (uint8_t i = 0; i < 2; ++i) {
      if (bufferState[i] == READY) {
        bufferState[i] = PROCESSING;
        *bufferIndex = i;
        foundReadyBuffer = true;
        break;
      }
    }
    portEXIT_CRITICAL(&bufferMux);

    if (foundReadyBuffer) {
      return true;
    }

    delay(1);
  }
}

/**
 * @brief      Stop PDM and release buffers
 */
const int16_t *getCaptureBuffer(uint8_t bufferIndex) {
  return bufferIndex < 2 ? captureBuffers[bufferIndex] : nullptr;
}

void releaseCaptureBuffer(uint8_t bufferIndex) {
  if (bufferIndex >= 2) {
    return;
  }

  portENTER_CRITICAL(&bufferMux);
  bufferState[bufferIndex] = FREE;
  portEXIT_CRITICAL(&bufferMux);
}

static void microphone_inference_end(void) {
  i2s_deinit();
  free(captureBuffers[0]);
  free(captureBuffers[1]);
  //also deint fft stuff, as that's no good without data
  dsps_fft4r_deinit_fc32();
  dsps_fft2r_deinit_fc32();
}


static int i2s_init(uint32_t sampling_rate) {
  // Start listening for audio: MONO @ 8/16KHz
  i2s_config_t i2s_config = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX | I2S_MODE_TX),
    .sample_rate = sampling_rate,
    .bits_per_sample = (i2s_bits_per_sample_t)16,
    .channel_format = I2S_CHANNEL_FMT_ONLY_LEFT,
    .communication_format = I2S_COMM_FORMAT_I2S,
    .intr_alloc_flags = 0,
    .dma_buf_count = 8,
    .dma_buf_len = 512,
    .use_apll = false,
    .tx_desc_auto_clear = false,
    .fixed_mclk = -1,
  };
  i2s_pin_config_t pin_config = {
    .bck_io_num = 5,     // IIS_SCLK
    .ws_io_num = 27,     // IIS_LCLK
    .data_out_num = -1,  // IIS_DSIN
    .data_in_num = 26,   // IIS_DOUT
  };
  esp_err_t ret = 0;

  ret = i2s_driver_install((i2s_port_t)1, &i2s_config, 0, NULL);
  if (ret != ESP_OK) {
    Serial.printf("Error in i2s_driver_install");
  }

  ret = i2s_set_pin((i2s_port_t)1, &pin_config);
  if (ret != ESP_OK) {
    Serial.printf("Error in i2s_set_pin");
  }

  ret = i2s_zero_dma_buffer((i2s_port_t)1);
  if (ret != ESP_OK) {
    Serial.printf("Error in initializing dma buffer with 0");
  }

  return int(ret);
}

static int i2s_deinit(void) {
  i2s_driver_uninstall((i2s_port_t)1);  //stop & destroy i2s driver
  return 0;
}

