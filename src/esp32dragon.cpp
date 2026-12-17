/* Edge Impulse ingestion SDK
 * Copyright (c) 2022 EdgeImpulse Inc.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License forM the specific language governing permissions and
 * limitations under the License.
 *
 */

/*
 ** NOTE: If you run into TFLite arena allocation issue.
 **
 ** This may be due to may dynamic memory fragmentation.
 ** Try defining "-DEI_CLASSIFIER_ALLOCATION_STATIC" in boards.local.txt (create
 ** if it doesn't exist) and copy this file to
 ** `<ARDUINO_CORE_INSTALL_PATH>/arduino/hardware/<mbed_core>/<core_version>/`.
 **
 ** See
 ** (https://support.arduino.cc/hc/en-us/articles/360012076960-Where-are-the-installed-cores-located-)
 ** to find where Arduino installs cores on your machine.
 **
 ** If the problem persists then there's not enough memory for this model and application.
 */

/* Includes ---------------------------------------------------------------- */
#include "freertos/FreeRTOS.h"
#include <Arduino.h>
#include "freertos/task.h"

#include "driver/i2s.h"
//#warning "This set of I2S APIs has been deprecated, please include 'driver/i2s_std.h', 'driver/i2s_pdm.h' or 'driver/i2s_tdm.h' instead. if
#include "esp_dsp.h"

//for web server
#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include <secrets.h>
#include <LittleFS.h>

// Create AsyncWebServer object on port 80
AsyncWebServer server(80);

// Create a WebSocket object on the "/ws" endpoint
AsyncWebSocket ws("/ws");

// Type for sending
enum ArrayType : uint8_t {
    TYPE_FLOAT32 = 1, // 4-byte float
    TYPE_FLOAT64 = 2, // 8-byte double
    TYPE_INT64   = 3, // 8-byte signed int
    TYPE_UINT64  = 4  // 8-byte unsigned int
};

// Generic helper to send any array type
template <typename T>
void sendTypedArray(ArrayType type, const T* data, size_t count) {
    size_t dataBytes = count * sizeof(T);
    size_t totalBytes = 1 + dataBytes;

    // Allocate buffer (use std::vector or a static buffer if count is bounded)
    uint8_t* buffer = (uint8_t*)malloc(totalBytes);
    if (!buffer) return;

    buffer[0] = type;                               // 1-byte header
    memcpy(buffer + 1, data, dataBytes);            // Copy raw array bytes

    AsyncWebSocket::SendStatus status = ws.binaryAll(buffer, totalBytes);
    free(buffer);
}

#define ENABLE_SERVER_FEATURES

/// TODO: shouldn't this be inited with false?
static bool record_status = true;

bool debug_dsp = false;
bool debug_filterbank_outputs = false;
/******New FFT stuff ------------------------------------------------------------ */

#define FFT_SIZE 1024// was 2048 for testing //needs to be base 4 so we can use radix-4 fft, so next would be 4096
#define SAMPLE_RATE 50000
#define FFT_BIN_SPACING SAMPLE_RATE/FFT_SIZE
#define FFT_SLICE_SIZE FFT_SIZE//1024//800 is 20 fft runs per second;
//#define FFT_SLICE_SIZE 600 //30 fft runs per second;


//needs to be twice as as large because it stores the numbers as complex numbers
float fftInOut[FFT_SIZE*2];
float window[FFT_SIZE];
float phaseAngles[FFT_SIZE];
float energies[FFT_SIZE];

static const uint32_t sample_buffer_size = FFT_SLICE_SIZE;
static signed short sampleBuffer[sample_buffer_size];

//inspired by
//https://forum.edgeimpulse.com/t/error-compiling-arduino-library-for-xiao-esp32s3-sense/8901
//kept becuase its need

//buffer for the microphone input, double buffered to allow for processing while recording
enum BufferState : uint8_t { FREE, FILLING, READY, PROCESSING };

typedef struct {
  signed short *buffers[2];
} captureBuffers_t;

static captureBuffers_t captureBuf;

static BufferState bufferState[2] = { FILLING, FREE };
static int fillingBuffer = 0;
static uint32_t fillingLength = 0;
static uint32_t droppedSamples = 0;
static portMUX_TYPE bufferMux = portMUX_INITIALIZER_UNLOCKED;
static bool record_ready = false;

/* NEOPIXEL STUFF -----------------------------------------------------------------*/
#include <NeoPixelBus.h>


//needs to be divisable by 2 with remainder 1 for symmetric cascading
#define NUMPIXELS 51//247//1e35// 23+ 17+ 13+ 20+ 23+ 17+ 19+ 3
int tentacles[] = { 23, 17, 13, 20, 23, 17, 19, 3};
int numTentacles = 8;
#define PIN_NEO_PIXEL 2  //pin 2 can cause issues with some voltage converter boards (esp won't go into flashing mode) (maybe a small pull down resistor would mitigate this)
NeoPixelBus<NeoRgbwFeature, NeoEsp32I2s0Sk6812Method> strip(NUMPIXELS, PIN_NEO_PIXEL);
//NeoPixelBus<NeoGrbFeature, NeoEsp32I2s0Ws2812xMethod> strip(NUMPIXELS, PIN_NEO_PIXEL);


/* GRAPH PLOTTING (no Arduino IDE and cutecom support, only puttY confimred so far)--------------------------------------*/
bool printGraph = false;
int nonPrintCycles = 0;
int printEvery = 30;
int graphMaxLength = 100.0;
///TODO: ENUM this
#define LINE_CASCADING 2
#define SYMMETRIC_CASCADING 3
#define SINGLE_CEPTRUM 1
int ceptrumToShow = 0;

/* Low-Pass Filter Constants --------------------------------------------------- */


float alphaLowPass = 0.6;
static bool debug_arduino_filtering = false;
static bool debug_server_speed = false;

/* Gaussian Filter ------------------------------------------------------------- */


//obtained from https://github.com/Maaajaaa/Gaussian_filter_1D
#include <GaussianFilter1D.h>

//start filter in cached mode to increase computation speed
GaussianFilter1D gaussianFilter = GaussianFilter1D(true);

#define SIGMA_FINAL_GAUSSIAN 0.2

/* Rolling Average ---------------------------------------------------------------*/

// should be around 2-3 seconds
int ravSamplesize = 60;

//lets stat with all values high so we can use the output directly for gain adjustment
float rollingPeakAvg = 128.0;

//obtained from PDM docs https://docs.arduino.cc/learn/built-in-libraries/pdm/#setgain
const int maxGain = 255;
const int minGain = 0;


//increase gain when the average drops below this
float minimumAverage = 50.0;
float maximumAverage = 150.0;

int gain = 128;
int gainHysteresis = 20;

double inputScalar = 0.6;
float inputScalarHysteresis = 0.4;
float inputScalarMin = 0.5;
float inputScalarMax = 8.0;


int numCycles = 0;

int outputMode = SYMMETRIC_CASCADING;

struct RGBColour {
  uint8_t r;
  uint8_t g;
  uint8_t b;
};

RGBColour pixelArray[NUMPIXELS];

RGBColour pixelArrayOld[NUMPIXELS];

void stripBootAnimation();
// Handle incoming WebSocket events
void onWsEvent(AsyncWebSocket *server, AsyncWebSocketClient *client, AwsEventType type, void *arg, uint8_t *data, size_t len);

void initNetworkFeaturesBlocking();
void updateServerData();

static bool waitUntilCaptureBufferFull(uint8_t *bufferIndex);
static bool startRecordingToBufferInNewThread(uint32_t n_samples);
static int i2s_init(uint32_t sampling_rate);
static int i2s_deinit(void);

void displayAnimation();
void runDSP(uint8_t bufferIndex);
RGBColour lowPassFilterRGB(RGBColour rgbColourCurrent, RGBColour rgbColourLast);

/**
 * @brief      Arduino setup function
 */
void setup() {


  strip.Begin();
  strip.Show();
  // put your setup code here, to run once:
  Serial.begin(115200);
  //don't normally wait for serial
  while (!Serial)
  ;

  Serial.println("ESP32 Dragon");
  //initialize and test neoPixel

  stripBootAnimation();

  #ifdef ENABLE_SERVER_FEATURES
  initNetworkFeaturesBlocking();
  #endif

  Serial.println("Boot animation finished");
  delay(2 * 1000); 
  strip.ClearTo(RgbColor(0,0,0));
  strip.Show();
  //FFT radix-4 init
  esp_err_t ret;
  ESP_ERROR_CHECK(ret = dsps_fft2r_init_fc32(NULL, FFT_SIZE));
  if (ret  != ESP_OK) {
      Serial.printf("Not possible to initialize FFT2R. Error = %i", ret);
      return;
  }
  //we need 4r as a workaround for the 2r + cplx2real
  ESP_ERROR_CHECK(ret = dsps_fft4r_init_fc32(NULL, FFT_SIZE));
  if (ret  != ESP_OK) {
      Serial.printf("Not possible to initialize FFT4R. Error = %i", ret);
      return;
  }

  //calculate hann window
  dsps_wind_hann_f32(window, FFT_SIZE);

  //calculate kernel for gaussian filter
  if(gaussianFilter.begin(SIGMA_FINAL_GAUSSIAN) != 0){
    Serial.println("Gaussian init FAILED!");
  }

  //start microphone recording
  startRecordingToBufferInNewThread(FFT_SLICE_SIZE);
}

/**
 * @brief      Arduino main function. Runs the inferencing loop.
 */
void loop() {
  //fill the buffer first, so we have data to begin with
  //capturing will continue while said data is processed
  uint8_t bufferIndex;
  bool result = waitUntilCaptureBufferFull(&bufferIndex);
  if (!result) {
    Serial.printf("ERR: Failed to record audio...\n");
    return;
  }
  //run signal processing
  runDSP(bufferIndex);

  //show the output
  displayAnimation();

  #ifdef ENABLE_SERVER_FEATURES
  //send data to connected clients
  updateServerData();
  #endif
}

void runDSP(uint8_t bufferIndex){
  static int notPrintedFor = 0;
  unsigned int start_dsp = dsp_get_cpu_cycle_count();
  //apply hamming window and copy over "old" data
  for(u16_t i = 0; i < FFT_SLICE_SIZE; i++){
    //even indices (and 0) get the value
    //multiply by 8 to scale the values up (otherwise the sound is too quiet)
    fftInOut[i*2] = captureBuf.buffers[bufferIndex][i] * window [i] * 8.0f;
    //odd indices are the complex part and thus 0
    fftInOut[i*2+1] = 0;
  }

  // The FFT input is now local, so the captured frame can be reused.
  portENTER_CRITICAL(&bufferMux);
  bufferState[bufferIndex] = FREE;
  portEXIT_CRITICAL(&bufferMux);

  esp_err_t ret;
  //run FFT
  ret = dsps_fft2r_fc32(fftInOut, FFT_SIZE);
  if (ret  != ESP_OK) {
    Serial.printf("FAILED to run FFT4R. Error = %i", ret);
    return;
  }
  // Bit reverse
  ret = dsps_bit_rev2r_fc32(fftInOut, FFT_SIZE);
  if (ret  != ESP_OK) {
    Serial.printf("FAILED to run dsps_bit_rev4r_fc32. Error = %i", ret);
    return;
  }

  ///calculate phase angles and energies (needs  to happen here or before bit reveerse)
  for(u16_t i = 0; i < FFT_SLICE_SIZE; i++){
    phaseAngles[i] = atan2f(fftInOut[i],fftInOut[i * 2]);
    ///TODO: verif log-ging
    energies[i] = /*logf*/(sqrtf(fftInOut[i*2]*fftInOut[i*2] + fftInOut[i*2 + 1] * fftInOut[i*2 + 1]));
  }
  
  //Convert one complex vector with length N/2 to one real spectrum vector with length N/2
  ret = dsps_cplx2real_fc32(fftInOut, FFT_SIZE);
  if (ret  != ESP_OK) {
    Serial.printf("FAILED to run dsps_cplx2real_fc32. Error = %i", ret);
    return;
  }

  unsigned int end_dsp = dsp_get_cpu_cycle_count();

  if(debug_dsp){
    Serial.print("Phase angles:");
    for(int i = 0; i < 15; i++){
      Serial.printf("%.1f Hz: %.2f; ", (i+1)*float(SAMPLE_RATE)/(float)(FFT_SIZE), phaseAngles[i]);
    }

    Serial.print("\nEnergies:");
    for(int i = 0; i < 15; i++){
      Serial.printf("%.1f Hz: %.2f; ", (i+1)*float(SAMPLE_RATE)/(float)(FFT_SIZE), energies[i]);
    }

    Serial.print("\nReal vals:");
    for(int i = 0; i < 15; i++){
      Serial.printf("%.1f Hz: %.2f; ", (i+1)*float(SAMPLE_RATE)/(float)(FFT_SIZE), fftInOut[i]);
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

void displayAnimation() {

  double rMax = -100.0;
  int rMaxIndex = -1;
  double gMax = -100.0;
  int gMaxIndex = -1;
  double bMax = -100.0;
  int bMaxIndex = -1;

  double maxOf4s[numTentacles] = {-100.0};

  //relevant buffer area where the mfcc output is stored
  int relevantBuferCols = FFT_SIZE;

  int firstThird, secondThird;
  firstThird = 12;
  secondThird = 70;


  //print graph, can't be viewed in arduino viewer, but putty or cutecom do support the clear screen command
  //stackoverflow.com/a/15559322
  if (printGraph && nonPrintCycles >= printEvery) {
    Serial.write(27);     //ESC
    Serial.print("[2J");  //clear screen
    Serial.write(27);     //ESC
    Serial.print("[H");   //cursor to home
  }
  if (!printGraph) {
    //Serial.print("output: ");
  }
  //intersting output is at the end of the matrix, see ei_run_dsp.h:833
  if(debug_filterbank_outputs) Serial.print("\n\nData: ");

  for (int i = 0; i < FFT_SIZE; i++) {
    float visualsVal = energies[i];
    if(debug_filterbank_outputs) Serial.printf("%5.2f ", visualsVal);
    if(visualsVal > maxOf4s[i%8]){
      maxOf4s[i%8] = visualsVal;
    }
    //find maxima of the thrids of the spectrum
    if (i < firstThird) {
      if (visualsVal > rMax) {
        rMax = visualsVal;
        rMaxIndex = i;
      }
    } else if (i < secondThird) {
      if (visualsVal > gMax) {
        gMax = visualsVal;
        gMaxIndex = i;
      }
    } else {
      if (visualsVal > bMax) {
        bMax = visualsVal;
        bMaxIndex = i;
      }
    }

    //print graph bar
    if (printGraph && nonPrintCycles >= printEvery) {
      for (int j = 0; j < round(graphMaxLength * visualsVal); j++) {
        Serial.print("▮");
      }
      Serial.println();
    }
    if (i == ceptrumToShow && outputMode == SINGLE_CEPTRUM) {
      for (int j = 0; j < NUMPIXELS; j++) {
        if (j <= round(NUMPIXELS * visualsVal)) {
          strip.SetPixelColor(j,RgbColor(255, 0, 0));
          //pixels.setPixelColor(j, 255, 0, 0);
        } else {
          strip.SetPixelColor(j,RgbColor(0, 0, 0));
          //pixels.setPixelColor(j, 0, 0, 0);
        }
      }
    }
  }
  //if (!printGraph)
    //Serial.print("\n");

  if (printGraph && nonPrintCycles >= printEvery) {
    nonPrintCycles = 0;
  } else {
    nonPrintCycles++;
  }

  //calculate new 8-bit rbg values, assuming mfcc output is normed to 0..1
  uint8_t rNew = static_cast<uint8_t>((powf(rMax,2.3)/100) * inputScalar);
  uint8_t gNew = static_cast<uint8_t>((powf(gMax, 2.3)/100) * inputScalar);
  uint8_t bNew = static_cast<uint8_t>((powf(bMax, 2.3)/100) * inputScalar);

/*  if(rNew + bNew + gNew > 180 * 3){
    rNew/= 10;
    gNew/= 10;
    bNew/= 10;
  }*/

  ///TODO: Figure out what this was intended for and if we need it maybe
  // 17/12/2026: I think this was to make more contrast by ignoring little values
  // if (rMax < 0.4) {
  //   rNew = 0;
  // }
  // if (gMax < 0.5) {
  //   gNew = 0;
  // }
  // if (bMax < 0.3) {
  //   bNew = 0;
  // }

  if (!printGraph && debug_arduino_filtering) {

    Serial.print("\nnew rgb: ");
    Serial.print(rNew);
    Serial.print(" ");
    Serial.print(gNew);
    Serial.print(" ");
    Serial.println(bNew);

    Serial.print("max rgb: ");
    Serial.print(log(rMax));
    Serial.print(" ");
    Serial.print(log(gMax));
    Serial.print(" ");
    Serial.println(log(bMax));

    Serial.print("max rgb index: ");
    Serial.print(rMaxIndex);
    Serial.print(" ");
    Serial.print(gMaxIndex);
    Serial.print(" ");
    Serial.println(bMaxIndex);
  }
  //make copy of pixel array (needed for filtering only)
  std::copy(pixelArray, pixelArray + NUMPIXELS, pixelArrayOld);
  switch (outputMode) {

    case LINE_CASCADING:
      //cascade
      for (int i = NUMPIXELS; i > 0; i--) {
        pixelArray[i] = pixelArray[i - 1];
      }
      //set 0th pixel
      pixelArray[0] = { rNew, gNew, bNew };
      break;

    case SYMMETRIC_CASCADING:
    {
      int centerPixel = NUMPIXELS / 2 + 1;
      //center to left cascading
      for (int i = NUMPIXELS; i > centerPixel; i--) {
        pixelArray[i] = pixelArray[i - 1];
      }
      //right to center cascading
      for (int i = 0; i < centerPixel; i++) {
        pixelArray[i] = pixelArray[i + 1];
      }
      //set center pixel
      pixelArray[centerPixel] = { rNew, gNew, bNew };
      break;
    }
  }
  //apply filter and apply array to pixels
  //caching arrays to use 3 separate 1d gaussian blur fliters
  float reds[NUMPIXELS];
  float greens[NUMPIXELS];
  float blues[NUMPIXELS];
  for (int i = 0; i < NUMPIXELS; i++) {
    //apply low pass filter
    RGBColour filteredCol = lowPassFilterRGB(pixelArray[i], pixelArrayOld[i]);
    reds[i] = filteredCol.r;
    greens[i] = filteredCol.g;
    blues[i] = filteredCol.b;
  }

  //apply gaussian filter for each colour

  //gaussianFilter.filter(reds, NUMPIXELS);
  //gaussianFilter.filter(greens, NUMPIXELS);
  //gaussianFilter.filter(blues, NUMPIXELS);

  for (int i = 0; i < NUMPIXELS; i++) {

    strip.SetPixelColor(i,RgbColor(reds[i], greens[i]*0,  blues[i]));
  }
  
  // Send the updated pixel colors to the hardware.
  strip.Show();


  /*Serial.print("Rolling average: ");
  Serial.print(rollingPeakAvg);
  Serial.print(" gain: ");
  Serial.print(gain);
  Serial.print(" inputScalar: ");
  Serial.println(inputScalar);*/
  if (rollingPeakAvg < minimumAverage) {
    inputScalar += inputScalarHysteresis;
    if (inputScalar > inputScalarMax) {
      inputScalar = inputScalarMax;
    }
    Serial.print("increasing sclae to: ");
    Serial.println(inputScalar);
    //reset avg to take some time for adjustment
    rollingPeakAvg = 128.0;
  }

  if (rollingPeakAvg > maximumAverage) {
    inputScalar -= inputScalarHysteresis;
    if (inputScalar < inputScalarMin) {
      inputScalar = inputScalarMin;
    }
    Serial.print("decreasing scalar to: ");
    Serial.println(inputScalar);
    //reset avg to take some time for adjustment
    rollingPeakAvg = 128.0;
  }
}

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
      continue; // Don't overwrite a ready or processing frame.
    }

    captureBuf.buffers[fillingBuffer][fillingLength++] = sampleBuffer[i];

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
static bool startRecordingToBufferInNewThread(uint32_t n_samples) {
  captureBuf.buffers[0] = (signed short *)malloc(n_samples * sizeof(signed short));

  if (captureBuf.buffers[0] == NULL) {
    return false;
  }

  captureBuf.buffers[1] = (signed short *)malloc(n_samples * sizeof(signed short));

  if (captureBuf.buffers[1] == NULL) {
    free(captureBuf.buffers[0]);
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
static bool waitUntilCaptureBufferFull(uint8_t *bufferIndex) {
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
static void microphone_inference_end(void) {
  i2s_deinit();
  free(captureBuf.buffers[0]);
  free(captureBuf.buffers[1]);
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


//Tf is the filter time constant
//Ts ist the sampling time
float lowPassFilter(float alpha, float y, float y_prev) {
  //based on simple FOC equation https://docs.simplefoc.com/low_pass_filter
  // calculate the filtering
  //float alpha = Tf/(Tf + Ts);
  return alpha * y_prev + (1.0f - alpha) * y;
}

void stripBootAnimation(){
    if (NUMPIXELS % 2 != 1 && outputMode == SYMMETRIC_CASCADING) {
    //turn strip red
    for (int i = NUMPIXELS; i > 0; i--) {
      RgbColor redColor(255, 0, 0);
      strip.SetPixelColor(i, redColor);
    }
    strip.Show();
    //wait for serial
    while (!Serial)
      ;
    //do not run the rest of the code
    while (1) {
      Serial.println("ERROR: NUMPIXELS must be an ueneven number");
      delay(2000);
    }
  }
  
  RgbColor testColor(128, 0, 128);
  strip.SetPixelColor(1, testColor);
  for (int j = 0; j < NUMPIXELS; j++) {
    for (int i = NUMPIXELS; i > 0; i--) {
      strip.SetPixelColor(i, testColor);
    }
    strip.Show();
    delay(10);
  }
  strip.ClearTo(RgbColor(0,0,0));
  RgbColor evenTent(128, 0, 0);
  RgbColor oddTent(0, 128, 0);
  for(int i = 0; i < NUMPIXELS; i ++){
    if(i % 8 == 0){
      strip.SetPixelColor(i, RgbColor(255,0,0));
    }else if(i % 8 == 1){
      strip.SetPixelColor(i, RgbColor(0,255,0));
    }else if(i % 8 == 2){
      strip.SetPixelColor(i, RgbColor(0,0,255));
    }else if(i % 8 == 3){
      strip.SetPixelColor(i, RgbColor(255,255,0));
    }else if(i % 8 == 4){
      strip.SetPixelColor(i, RgbColor(0,255,255));
    }else if(i % 8 == 5){
      strip.SetPixelColor(i, RgbColor(255,0,255));
    }else if(i % 8 == 6){
      strip.SetPixelColor(i, RgbColor(255,0,0));
    }else if(i % 8 == 7){
      strip.SetPixelColor(i, RgbColor(128,0,255));
    }
  }

  strip.Show();
}



RGBColour lowPassFilterRGB(RGBColour rgbColourCurrent, RGBColour rgbColourLast) {
  RGBColour rgbColour;
  rgbColour.r = lowPassFilter(alphaLowPass, rgbColourCurrent.r, rgbColourLast.r);
  rgbColour.g = lowPassFilter(alphaLowPass, rgbColourCurrent.g, rgbColourLast.g);
  rgbColour.b = lowPassFilter(alphaLowPass, rgbColourCurrent.b, rgbColourLast.b);
  return rgbColour;
}

float updateRollingAverage(float newVal) {
  rollingPeakAvg -= rollingPeakAvg / ravSamplesize;
  rollingPeakAvg += newVal / ravSamplesize;
  return rollingPeakAvg;
}

// Handle incoming WebSocket events
void onWsEvent(AsyncWebSocket *server, AsyncWebSocketClient *client, AwsEventType type, void *arg, uint8_t *data, size_t len) {
    if (type == WS_EVT_CONNECT) {
        Serial.printf("Browser connected! Client ID: %u\n", client->id());
    } 
    else if (type == WS_EVT_DISCONNECT) {
        Serial.printf("Browser disconnected! Client ID: %u\n", client->id());
    } 
    else if (type == WS_EVT_DATA) {
        // Handle data sent from the browser to the ESP32 here
        Serial.printf("Received data from browser: %s\n", (char*)data);
    }
}

void initNetworkFeaturesBlocking(){
    // Initialize LittleFS
  if(!LittleFS.begin()){
    Serial.println("An Error has occurred while mounting LittleFS");
        return;
  }

  // Connect to Wi-Fi
  WiFi.setSleep(false); //gemini said keeping power save on can introduce jitter
  WiFi.begin(ssid, password);
  Serial.print("Connecting to WiFi" + String(ssid) + "...");
  while (WiFi.status() != WL_CONNECTED) {
    delay(1000);
  Serial.print(".");
  }
  Serial.println();
  // Print ESP32 Local IP Address
  Serial.println(WiFi.localIP());

  // Attach the event handler to the WebSocket object
  ws.onEvent(onWsEvent);
  // Register the WebSocket handler to the web server
  server.addHandler(&ws);

  // Route for root / web page
  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request){
    request->send(LittleFS, "/index.html");
  });
  server.on("/chart.js@4.5.0", HTTP_GET, [](AsyncWebServerRequest *request){
  AsyncWebServerResponse *response = request->beginResponse(200, "text/html");
  response->addHeader("Content-Encoding", "gzip");
  request->send(LittleFS, "/chart.js@4.5.0", "text/html", false);
  });
  server.on("/temperature", HTTP_GET, [](AsyncWebServerRequest *request){
    request->client()->setNoDelay(true);
    request->send(200, "text/plain", String(energies[0]));
  });

  // Start server
  server.begin();
}

void updateServerData(){
  //send data to ALL connected clients
  unsigned int start_ticks = dsp_get_cpu_cycle_count();
  //Only send if someone is actually connected
  if (ws.count() > 0) {
      //1400 bytes is a good place to start for max packet size, so 1333 byes payload seems fair, that's 166 uint8_t symbols
      //that takes 2.6-3.2 ms in fine conditions, with bad reception and lost packets that can probalby increase a lot however
      char str[166] = "";
      for(int i = 0; i < 166; i++){
        str[i] = i;
      }
      String payload = String(energies[0]);

      sendTypedArray(TYPE_FLOAT32, energies, 64);
      //ws.binaryAll(str, 166); // Sends data over the open TCP pipe
      //ws.textAll(str);
  }
  unsigned int end_ticks = dsp_get_cpu_cycle_count();

  if(debug_server_speed){
    Serial.printf("Server update took: %f us / %i ticks\n", (end_ticks - start_ticks) /240.0, (end_ticks - start_ticks) );
  }
}