#include "Animation.h"

#include <Arduino.h>
#include <algorithm>
#include <cmath>
#include "freertos/FreeRTOS.h"
#include <NeoPixelBus.h>
#include <GaussianFilter1D.h>
#include "AudioDSP.h"

#define NUMPIXELS 51
#define LINE_CASCADING 2
#define SYMMETRIC_CASCADING 3
#define SINGLE_CEPTRUM 1
#define SIGMA_FINAL_GAUSSIAN 0.2
//#define USE_GAUSSIAN_FILTERING

static int tentacles[] = {23, 17, 13, 20, 23, 17, 19, 3};
static constexpr int numTentacles = 8;
static const int PIN_NEO_PIXEL = 2;
static NeoPixelBus<NeoGrbwFeature, NeoEsp32I2s0Sk6812Method> strip(NUMPIXELS, PIN_NEO_PIXEL);

static bool printGraph = false;
static int nonPrintCycles = 0;
static int printEvery = 30;
static int graphMaxLength = 100;
static int ceptrumToShow = 0;
static float alphaLowPass = 0.6f;
static bool debug_arduino_filtering = true;
static GaussianFilter1D gaussianFilter = GaussianFilter1D(true);
static int ravSamplesize = 60;
static float rollingPeakAvg = 128.0f;
static float minimumAverage = 50.0f;
static float maximumAverage = 150.0f;
static double inputScalar = 1.0;//0.6;
static float inputScalarHysteresis = 0.4f;
static float inputScalarMin = 0.5f;
static float inputScalarMax = 8.0f;
//for now manually set base level to 20 dB, but could be calculated from lowest bands
static float baseLevel = 20.0f;
static constexpr float MIN_ANIMATION_SPEED = 0.1f;
static constexpr float MAX_ANIMATION_SPEED = 2.0f;
static float animationSpeed = 1.0f;
static portMUX_TYPE animationSpeedMux = portMUX_INITIALIZER_UNLOCKED;
static int outputMode = SYMMETRIC_CASCADING;

struct RGBColour {
  uint8_t r;
  uint8_t g;
  uint8_t b;
};

static RGBColour pixelArray[NUMPIXELS];
static RGBColour pixelArrayOld[NUMPIXELS];

static float lowPassFilter(float alpha, float y, float y_prev);
static RGBColour lowPassFilterRGB(RGBColour rgbColourCurrent, RGBColour rgbColourLast);

void initializeAnimation() {
  strip.Begin();
  strip.Show();
}

void initializeAnimationProcessing() {
  if (gaussianFilter.begin(SIGMA_FINAL_GAUSSIAN) != 0) {
    Serial.println("Gaussian init FAILED!");
  }
}

void clearAnimation() {
  strip.ClearTo(RgbColor(0, 0, 0));
  strip.Show();
}

float getAnimationSpeed() {
  portENTER_CRITICAL(&animationSpeedMux);
  const float speed = animationSpeed;
  portEXIT_CRITICAL(&animationSpeedMux);
  return speed;
}

bool setAnimationSpeed(float speed) {
  if (!std::isfinite(speed) || speed < MIN_ANIMATION_SPEED ||
      speed > MAX_ANIMATION_SPEED) {
    return false;
  }

  portENTER_CRITICAL(&animationSpeedMux);
  animationSpeed = speed;
  portEXIT_CRITICAL(&animationSpeedMux);
  return true;
}

void displayAnimation() {
  static float speedAccumulator = 0.0f;
  static RGBColour strongestFrame = {0, 0, 0};
  static float strongestFrameScore = -1.0f;

  double rMax = -100.0;
  int rMaxIndex = -1;
  double gMax = -100.0;
  int gMaxIndex = -1;
  double bMax = -100.0;
  int bMaxIndex = -1;

  double maxOf4s[numTentacles] = {-100.0};
  const uint16_t spectrumBinCount = getSpectrumBinCount();
  const uint16_t firstThird = 2;//spectrumBinCount / 3;
  const uint16_t secondThird = 2 * spectrumBinCount / 3;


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
  if(debug_filterbank_outputs) Serial.print("\n\nSpectrum bands: ");

  for (uint16_t i = 0; i < spectrumBinCount; i++) {
    const float magnitudeDb = energies[i];
    const float visualsVal = fmaxf(0.0f, (magnitudeDb -baseLevel) /
                              (SPECTRUM_MAX_DB - SPECTRUM_MIN_DB));
    if (debug_filterbank_outputs) {
      Serial.printf("%.0f-%.0f Hz: %5.2f dB; ",
                    getSpectrumBinLowHz(i), getSpectrumBinHighHz(i), magnitudeDb);
    }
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
        } else {
          strip.SetPixelColor(j,RgbColor(0, 0, 0));
        }
      }
    }
  }

  if (printGraph && nonPrintCycles >= printEvery) {
    nonPrintCycles = 0;
  } else {
    nonPrintCycles++;
  }

  // Apply the brightness scalar after converting normalized dB levels to 8-bit channels.
  uint8_t rNew = static_cast<uint8_t>(fminf(255.0f, rMax * 255.0f * inputScalar));
  uint8_t gNew = static_cast<uint8_t>(fminf(255.0f, gMax * 255.0f * inputScalar));
  uint8_t bNew = static_cast<uint8_t>(fminf(255.0f, bMax * 255.0f * inputScalar));

  // Keep the strongest coherent frame across skipped updates; don't add colors over time.
  const float frameScore = static_cast<float>(rNew) + gNew + bNew;
  if (frameScore > strongestFrameScore) {
    strongestFrame = {rNew, gNew, bNew};
    strongestFrameScore = frameScore;
  }

  speedAccumulator += getAnimationSpeed();
  //add a small epsilon to avoid floating point precision issues when casting to int
  const int animationSteps = static_cast<int>(speedAccumulator + 1e-6f);
  //remove the integer part from the accumulator, leaving only the fractional part for the next update
  //fmaxf is used to avoid negative values due to floating point precision issues
  speedAccumulator = fmaxf(0.0f, speedAccumulator - animationSteps);
  if (animationSteps == 0) {
    return;
  } else {
    rNew = strongestFrame.r;
    gNew = strongestFrame.g;
    bNew = strongestFrame.b;
    strongestFrameScore = -1.0f;
  }

  if (!printGraph && debug_arduino_filtering) {

    Serial.print("\nnew rgb: ");
    Serial.print(rNew);
    Serial.print(" ");
    Serial.print(gNew);
    Serial.print(" ");
    Serial.println(bNew);

    Serial.print("max rgb: ");
    Serial.print(rMax );
    Serial.print(" ");
    Serial.print(gMax);
    Serial.print(" ");
    Serial.println(bMax);

    Serial.print("max rgb index: ");
    Serial.print(rMaxIndex);
    Serial.print(" ");
    Serial.print(gMaxIndex);
    Serial.print(" ");
    Serial.println(bMaxIndex);
  }
  //make copy of pixel array (needed for filtering only)
  std::copy(pixelArray, pixelArray + NUMPIXELS, pixelArrayOld);
  //if animation steps is 0, then no update is needed, otherwise update the pixel array with the new values
  //runs more than once if the animation speed is high, which is fine since fft is run at 60Hz and faster updates are not needed
  for (int step = 0; step < animationSteps; ++step) {
    switch (outputMode) {
      case LINE_CASCADING:
        //cascade
        for (int i = NUMPIXELS - 1; i > 0; i--) {
          pixelArray[i] = pixelArray[i - 1];
        }
        //set 0th pixel
        pixelArray[0] = { rNew, gNew, bNew };
        break;

      case SYMMETRIC_CASCADING:
      {
        int centerPixel = NUMPIXELS / 2 + 1;
        //center to left cascading
        for (int i = NUMPIXELS - 1; i > centerPixel; i--) {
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
  #ifdef USE_GAUSSIAN_FILTERING 
    gaussianFilter.filter(reds, NUMPIXELS);
    gaussianFilter.filter(greens, NUMPIXELS);
    gaussianFilter.filter(blues, NUMPIXELS);
  #endif
  
  for (int i = 0; i < NUMPIXELS; i++) {

    strip.SetPixelColor(i,RgbColor(reds[i], greens[i],  blues[i]));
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
