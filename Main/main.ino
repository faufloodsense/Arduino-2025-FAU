#include "sensor.h"        // HC-SR04 driver
#include "functions.h"     // mean/median/mode filters
#include "sensorcfg.h"     // sensor pins + modes
#include "LoRaWan_APP.h"   // CubeCell LoRa library
#define SAMPLE_INTERVAL 2000 // 2 seconds between measurements

// Event handler struct for LoRa
static RadioEvents_t RadioEvents;

//void onTxDone(void) {
//  Serial.println("TX done");
//}

//void onTxTimeout(void) {
//  Serial.println("TX timeout");
//}

void send_lora(String payload) {
   Radio.Send((uint8_t *)payload.c_str(), payload.length());
}

void setup() {
  delay(3000);                 // Wait for serial monitor to open
  Serial.begin(115200);        // Start serial communication
  Serial.println("Starting");
  setup_sensor(2, 150, 7);              // Initialize sensor pins

  // Set up radio event handlers
  //RadioEvents.TxDone = onTxDone;
  //RadioEvents.TxTimeout = onTxTimeout;

  // Init radio with events
  Radio.Init(&RadioEvents);
  Radio.SetChannel(915000000);   // adjust frequency for your region
}

void loop() {
  // Take filtered measurement using selected mode
  uint16_t waterLevel = read_sensor_using_modes(2, 150, 7);

  // Build JSON payload for API
  String jsonData = "{\"sensor\":\"ultrasonic\",\"distance\":" + String(waterLevel) + "}";

  // Print to Serial Monitor
  Serial.println(jsonData);

    // Transmit data via LoRa
  send_lora(jsonData);

  // Wait until next measurement cycle
  delay(SAMPLE_INTERVAL);
}