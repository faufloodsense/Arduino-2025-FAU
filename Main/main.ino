#include "sensor.h"        // HC-SR04 driver
#include "functions.h"     // mean/median/mode filters
#include "sensorcfg.h"     // sensor pins + modes
#define SAMPLE_INTERVAL 1000 // 1 second between measurements

void setup() {
  delay(3000);                 // Wait for serial monitor to open
  Serial.begin(115200);        // Start serial communication
  Serial.println("Starting");
  setup_sensor();              // Initialize sensor pins
}

void loop() {
  // Take filtered measurement using selected mode
  uint16_t waterLevel = read_sensor_using_modes(MODE_MEDIAN, 150, 7);

  // Build JSON payload for API
  String jsonData = "{\"sensor\":\"ultrasonic\",\"distance\":" + String(waterLevel) + "}";

  // Print to Serial Monitor
  Serial.println(jsonData);

  // Wait until next measurement cycle
  delay(SAMPLE_INTERVAL);
}