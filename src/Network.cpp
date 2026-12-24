#include "Network.h"

#include <Arduino.h>
#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include <LittleFS.h>
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <secrets.h>
#include "esp_dsp.h"
#include "AudioDSP.h"
#include "Animation.h"

static AsyncWebServer server(80);
static AsyncWebSocket ws("/ws");
static bool debug_server_speed = false;
static std::atomic<bool> sendNoise{false};

enum ArrayType : uint8_t {
  TYPE_FLOAT32 = 1,
  TYPE_FLOAT64 = 2,
  TYPE_INT64 = 3,
  TYPE_UINT64 = 4
};

template <typename T>
static void sendTypedArray(ArrayType type, const T *data, size_t count) {
  const size_t dataBytes = count * sizeof(T);
  const size_t totalBytes = 1 + dataBytes;
  uint8_t *buffer = static_cast<uint8_t *>(malloc(totalBytes));
  if (buffer == nullptr) {
    return;
  }

  buffer[0] = type;
  memcpy(buffer + 1, data, dataBytes);
  ws.binaryAll(buffer, totalBytes);
  free(buffer);
}

static void handleSpectrumGainMessage(const uint8_t *data, size_t length) {
  if (data == nullptr || length < 5 || length >= 48 || data[0] != 'G' ||
      data[1] != ':') {
    return;
  }

  char message[48];
  memcpy(message, data, length);
  message[length] = '\0';

  char *indexEnd = nullptr;
  const long index = strtol(message + 2, &indexEnd, 10);
  if (indexEnd == message + 2 || *indexEnd != ':') {
    Serial.println("Rejected invalid spectrum gain message");
    return;
  }

  char *gainEnd = nullptr;
  const float gain = strtof(indexEnd + 1, &gainEnd);
  if (gainEnd == indexEnd + 1 || *gainEnd != '\0' || !std::isfinite(gain) ||
      index < 0 || index >= getSpectrumBinCount() ||
      !setSpectrumBandGain(static_cast<uint16_t>(index), gain)) {
    Serial.println("Rejected invalid spectrum gain message");
  }
}

static void handleAnimationSpeedMessage(const uint8_t *data, size_t length) {
  if (data == nullptr || length < 4 || length >= 32 ||
      data[0] != 'S' || data[1] != ':') {
    return;
  }

  char message[32];
  memcpy(message, data, length);
  message[length] = '\0';

  char *speedEnd = nullptr;
  const float speed = strtof(message + 2, &speedEnd);
  if (speedEnd == message + 2 || *speedEnd != '\0' ||
      !std::isfinite(speed) || !setAnimationSpeed(speed)) {
    Serial.println("Rejected invalid animation speed");
  }
}

static void handleSendNoiseMessage(const uint8_t *data, size_t length) {
  if (data == nullptr || length != 3 || data[0] != 'N' || data[1] != ':' ||
      (data[2] != '0' && data[2] != '1')) {
    Serial.println("Rejected invalid send-noise message");
    return;
  }

  sendNoise.store(data[2] == '1');
}

void onWsEvent(AsyncWebSocket *server, AsyncWebSocketClient *client, AwsEventType type, void *arg, uint8_t *data, size_t len) {
    if (type == WS_EVT_CONNECT) {
        Serial.printf("Browser connected! Client ID: %u\n", client->id());
    }
    else if (type == WS_EVT_DISCONNECT) {
        Serial.printf("Browser disconnected! Client ID: %u\n", client->id());
    }
    else if (type == WS_EVT_DATA) {
        AwsFrameInfo *info = static_cast<AwsFrameInfo *>(arg);
        if (info != nullptr && info->final && info->index == 0 &&
            info->len == len && info->opcode == WS_TEXT) {
          if (len >= 2 && data[0] == 'G' && data[1] == ':') {
            handleSpectrumGainMessage(data, len);
          } else if (len >= 2 && data[0] == 'S' && data[1] == ':') {
            handleAnimationSpeedMessage(data, len);
          } else if (len >= 2 && data[0] == 'N' && data[1] == ':') {
            handleSendNoiseMessage(data, len);
          }
        }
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
  server.on("/uPlot@1.6.31", HTTP_GET, [](AsyncWebServerRequest *request){
    request->send(LittleFS, "/uPlot@1.6.31", "application/javascript");
  });
  server.on("/uPlot@1.6.31.min.css", HTTP_GET, [](AsyncWebServerRequest *request){
    request->send(LittleFS, "/uPlot@1.6.31.min.css", "text/css");
  });
  server.on("/temperature", HTTP_GET, [](AsyncWebServerRequest *request){
    request->client()->setNoDelay(true);
    request->send(200, "text/plain", String(energies[0]));
  });
  server.on("/spectrum-config", HTTP_GET, [](AsyncWebServerRequest *request){
    AsyncResponseStream *response = request->beginResponseStream("application/json");
    response->print("{\"bands\":[");
    for (uint16_t i = 0; i < getSpectrumBinCount(); ++i) {
      if (i > 0) {
        response->print(",");
      }
      const float lowHz = getSpectrumBinLowHz(i);
      const float highHz = getSpectrumBinHighHz(i);
      response->print("{\"label\":\"");
      if (highHz < 1000.0f) {
        response->print(String(lowHz, 0));
        response->print("-");
        response->print(String(highHz, 0));
        response->print(" Hz");
      } else {
        response->print(String(lowHz / 1000.0f, 1));
        response->print("-");
        response->print(String(highHz / 1000.0f, 1));
        response->print(" kHz");
      }
      response->print("\",\"gain\":");
      response->print(String(getSpectrumBandGain(i), 2));
      response->print("}");
    }
    response->print("],\"animationSpeed\":");
    response->print(String(getAnimationSpeed(), 2));
    response->print("}");
    request->send(response);
  });

  // Start server
  server.begin();
}

void updateServerData(){
  //send data to ALL connected clients
  unsigned int start_ticks = dsp_get_cpu_cycle_count();
  //Only send if someone is actually connected
  if (ws.count() > 0) {
      //Append the noise floor when requested.
      const uint16_t spectrumBinCount = getSpectrumBinCount();
      const bool includeNoise = sendNoise.load();
      const uint16_t packetValueCount =
          spectrumBinCount * (includeNoise ? 2 : 1);
      const size_t packetSize = packetValueCount * sizeof(float);
      float *packet = static_cast<float *>(malloc(packetSize));
      if (packet != nullptr) {
        for(int i = 0; i < spectrumBinCount; i++){
          packet[i] = energies[i] + 60.0f;
        }
        //memcpy(packet, energies, spectrumBinCount * sizeof(float));
        if (includeNoise) {
          for (uint16_t i = 0; i < spectrumBinCount; ++i) {
            packet[spectrumBinCount + i] = getNoiseFloorDb(i);
          }
        }
        sendTypedArray(TYPE_FLOAT32, packet, packetValueCount);
        free(packet);
      }
  }
  unsigned int end_ticks = dsp_get_cpu_cycle_count();

  if(debug_server_speed){
    Serial.printf("Server update took: %f us / %i ticks\n", (end_ticks - start_ticks) /240.0, (end_ticks - start_ticks) );
  }
}
