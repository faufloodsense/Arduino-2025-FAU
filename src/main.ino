#include "sensor.h"        // HC-SR04 driver
#include "wifi_client.h"   // handles Wi-Fi + HTTP POST
#include "functions.h"     // mean/median/mode filters
#include "config.h"        // Wi-Fi creds, API URL
#include "sensorcfg.h"     // sensor pins + modes

void setup() {
  delay(3000);                 // Wait for serial monitor to open
  Serial.begin(115200);        // Start serial communication
  Serial.println("Starting");
  setup_wifi();                // Connect to Wi-Fi
  setup_sensor();              // Initialize sensor pins
}

void loop() {
  // Take filtered measurement using selected mode
  uint16_t waterLevel = read_sensor_using_modes(MODE_MEDIAN, 150, 7);

  // Build JSON payload for API
  String jsonData = "{\"sensor\":\"ultrasonic\",\"distance\":" + String(waterLevel) + "}";

  // Send sensor reading to API endpoint
  send_reading(jsonData);

  // Wait until next measurement cycle
  delay(SAMPLE_INTERVAL);
}
