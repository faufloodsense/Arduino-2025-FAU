#ifndef REMOTE_CONFIG_H
#define REMOTE_CONFIG_H

#include <Arduino.h>

// ---------------- Configuration Structure ----------------
struct DeviceConfig {
    uint8_t numberOfReadings;   // samples per measurement
    uint16_t samplingRate;      // delay between samples (ms)
    uint32_t txInterval;        // uplink interval (ms)
};

// Global config instance
extern DeviceConfig deviceConfig;

// Load config from EEPROM (or defaults if empty)
void loadConfig();

// Save config to EEPROM
void saveConfig();

// Handle downlink payload
void handleRemoteConfig(uint8_t *buffer, uint8_t size);

#endif