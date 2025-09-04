#ifndef WIFI_CLIENT_H
#define WIFI_CLIENT_H

#include <Arduino.h>

// Initializes Wi-Fi connection using credentials in config.h
void setup_wifi();

// Sends sensor reading as JSON to API endpoint
void send_reading(String jsonData);

#endif