#include "Animation.h"
#include "Utils.h"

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

static const int PIN_NEO_PIXEL = 2;
static NeoPixelBus<NeoGrbwFeature, NeoEsp32I2s0Sk6812Method> strip(NUMPIXELS, PIN_NEO_PIXEL);

static bool printGraph = false;
static int nonPrintCycles = 0;
static int printEvery = 30;
static int graphMaxLength = 100;
static int ceptrumToShow = 0;
static float alphaLowPass = 0.6f;
static bool debug_arduino_filtering = false;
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
static float baseLevel = 0.0f;
static constexpr float MIN_ANIMATION_SPEED = 0.1f;
static constexpr float MAX_ANIMATION_SPEED = 2.0f;
static float animationSpeed = 1.0f;
static portMUX_TYPE animationSpeedMux = portMUX_INITIALIZER_UNLOCKED;
static int outputMode = SYMMETRIC_CASCADING;

constexpr std::array<RGBColour, 32> BAND_COLORS = {{
  //the vivid descriptions stem from gemini...
    // --- SUB-BASS & BASS (Bands 0–7: Deep, heavy reds, purples, and blues) ---
    {110,   0, 255}, // 0: Ultraviolet (Sub-bass rumble)
    { 75,   0, 255}, // 1: Indigo
    {255,   0,   0}, // 2: Pure Red (Kick drum punch)
    {255,  20,  45}, // 3: Laser Coral
    {255,   0,  65}, // 4: Crimson Rose
    {255,  35,   0}, // 5: Scarlet
    {  0,   0, 255}, // 6: Pure Blue (Bassline)
    {  0,  45, 255}, // 7: Royal Blue

    // --- LOW MIDS (Bands 8–15: Warm oranges, magentas, and violets) ---
    {145,   0, 255}, // 8: Violet
    {255,   0, 255}, // 9: Magenta
    {255,   0, 195}, // 10: Electric Flamingo
    {255,   0, 150}, // 11: Hot Pink
    {255,  70,   0}, // 12: Deep Orange
    {255, 110,   0}, // 13: Tangerine
    {255, 110,  80}, // 14: Peach / Soft Coral
    {185, 100, 255}, // 15: Lavender

    // --- UPPER MIDS / VOCALS (Bands 16–23: Greens, golds, and warm yellows) ---
    {255, 150,   0}, // 16: Amber
    {255, 190,   0}, // 17: Gold
    {255, 220,   0}, // 18: Yellow
    {230, 255,   0}, // 19: Warm Lemon
    {150, 255,   0}, // 20: Chartreuse
    { 75, 255,   0}, // 21: Lime
    {  0, 255,   0}, // 22: Pure Green
    {  0, 255,  65}, // 23: Emerald

    // --- PRESENCE & TREBLE (Bands 24–31: Crisp aquas, cyans, and bright pastels) ---
    {  0, 255, 140}, // 24: Mint Green
    {100, 255, 175}, // 25: Seafoam Pastel
    {  0, 255, 200}, // 26: Turquoise
    {  0, 255, 255}, // 27: Cyan
    {  0, 230, 255}, // 28: Electric Teal
    {  0, 190, 255}, // 29: Ice Blue
    {  0, 115, 255}, // 30: Azure
    {100, 185, 255}  // 31: Sky Pastel (Hi-hats / cymbals)
}};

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

  //nope, lets use the new method
  RGBColour newColour = bandsToColour(energies);
  rNew = newColour.r;
  gNew = newColour.g;
  bNew = newColour.b;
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

RGBColour bandsToColour(const float rawEnergies[32]) {
    static float bandPeaks[32] = {0.0f};
    static float globalPeak = 1e-6f;
    static int currentDominant = 0;

    float normalized[32];
    float maxFrameEnergy = 0.0f;

    for (int i = 0; i < 32; ++i) {
        // 1. Convert energy to perceptual loudness (square root = magnitude, plus slight high-freq tilt)
        float tilt = 1.0f + (i * 0.08f); // Boosts higher bands up to ~3.5x
        float mag = std::sqrt(std::max(0.0f, rawEnergies[i])) * tilt;

        // 2. Per-band sliding peak tracker (prevents bass from dominating highs)
        // Decays ~0.992 per frame (~2 seconds recovery at 60 FPS)
        bandPeaks[i] = std::max(mag, bandPeaks[i] * 0.992f);
        
        // Floor prevents quiet background hiss from triggering colors during silence
        float effectivePeak = std::max(bandPeaks[i], 0.01f); 
        normalized[i] = mag / effectivePeak;

        if (mag > maxFrameEnergy) {
            maxFrameEnergy = mag;
        }
    }

    // 3. Pick dominant band with slight hysteresis (prevents rapid flickering between ties)
    int bestBand = currentDominant;
    float bestScore = normalized[currentDominant] * 1.0f; // 12% stickiness for current color

    for (int i = 0; i < 32; ++i) {
        if (normalized[i] > bestScore) {
            bestScore = normalized[i];
            bestBand = i;
        }
    }
    currentDominant = bestBand;

    // 4. Overall brightness from global volume envelope (with fast decay for punchy beats)
    globalPeak = std::max(maxFrameEnergy, globalPeak * 0.985f);
    float brightness = fclampf(maxFrameEnergy / (globalPeak + 1e-6f), 0.0f, 1.0f);
    
    // Gamma/contrast curve so beats pop instead of looking flat
    brightness = brightness * brightness; 

    // 5. Return the RGB color for the dominant band, scaled by brightness
    return RGBColour{
        static_cast<uint8_t>(BAND_COLORS[bestBand].r * brightness),
        static_cast<uint8_t>(BAND_COLORS[bestBand].g * brightness),
        static_cast<uint8_t>(BAND_COLORS[bestBand].b * brightness)
    };
  }
