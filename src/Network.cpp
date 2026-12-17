#include "Network.h"

#include <Arduino.h>
#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include <LittleFS.h>
#include <cstdlib>
#include <cstring>
#include <secrets.h>
#include "esp_dsp.h"
#include "AudioDSP.h"

static AsyncWebServer server(80);
static AsyncWebSocket ws("/ws");
static bool debug_server_speed = false;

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
  server.on("/spectrum-config", HTTP_GET, [](AsyncWebServerRequest *request){
    AsyncResponseStream *response = request->beginResponseStream("application/json");
    response->print("{\"labels\":[");
    for (uint16_t i = 0; i < getSpectrumBinCount(); ++i) {
      if (i > 0) {
        response->print(",");
      }
      const float lowHz = getSpectrumBinLowHz(i);
      const float highHz = getSpectrumBinHighHz(i);
      if (highHz < 1000.0f) {
        response->print("\"");
        response->print(String(lowHz, 0));
        response->print("-");
        response->print(String(highHz, 0));
        response->print(" Hz\"");
      } else {
        response->print("\"");
        response->print(String(lowHz / 1000.0f, 1));
        response->print("-");
        response->print(String(highHz / 1000.0f, 1));
        response->print(" kHz\"");
      }
    }
    response->print("]}");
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
      //1400 bytes is a good place to start for max packet size, so 1333 byes payload seems fair, that's 166 uint8_t symbols
      //that takes 2.6-3.2 ms in fine conditions, with bad reception and lost packets that can probalby increase a lot however
      char str[166] = "";
      for(int i = 0; i < 166; i++){
        str[i] = i;
      }
      String payload = String(energies[0]);

      sendTypedArray(TYPE_FLOAT32, energies, getSpectrumBinCount());
      //ws.binaryAll(str, 166); // Sends data over the open TCP pipe
      //ws.textAll(str);
  }
  unsigned int end_ticks = dsp_get_cpu_cycle_count();

  if(debug_server_speed){
    Serial.printf("Server update took: %f us / %i ticks\n", (end_ticks - start_ticks) /240.0, (end_ticks - start_ticks) );
  }
}
