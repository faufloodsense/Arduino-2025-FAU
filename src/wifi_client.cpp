#include <wifi_client.h>
#include <HTTPClient.h>
#include "config.h"

// Connects to Wi-Fi using credentials from config.h
void setup_wifi() {
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("Wi-Fi connected");
}

// Sends a JSON-formatted sensor reading to the API endpoint
void send_reading(String jsonData) {
  if (WiFi.status() == WL_CONNECTED) {
    HTTPClient http;
    http.begin(API_URL);
    http.addHeader("Content-Type", "application/json");

    // Send POST request with sensor data
    int code = http.POST(jsonData);

    Serial.printf("POSTed %s -> Code: %d\n", jsonData.c_str(), code);
    http.end();
  }
}
