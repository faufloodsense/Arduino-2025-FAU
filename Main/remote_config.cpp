#include "remote_config.h"
#include <EEPROM.h>

// EEPROM address for config storage
#define CONFIG_ADDR 0

// Default values
DeviceConfig deviceConfig = {
    7,        // numberOfReadings
    250,      // samplingRate (ms)
    60000    // txInterval (10 minutes)
};

void loadConfig() {
    DeviceConfig stored;
    EEPROM.get(CONFIG_ADDR, stored);

    // Basic validation (EEPROM may be empty on first boot)
    if (stored.numberOfReadings == 0 || stored.numberOfReadings > 50) {
        saveConfig();  // write defaults
        return;
    }

    deviceConfig = stored;
}

void saveConfig() {
    EEPROM.put(CONFIG_ADDR, deviceConfig);
    EEPROM.commit();
}

// ---------------- Downlink Command Format ----------------
// Byte 0 = command ID
// Byte 1..N = value
//
// Commands:
// 0x01 = set numberOfReadings
// 0x02 = set samplingRate (ms)
// 0x03 = set txInterval (minutes)
// ---------------------------------------------------------

void handleRemoteConfig(uint8_t *buffer, uint8_t size) {
    if (size < 2) return;

    uint8_t cmd = buffer[0];
    uint8_t val = buffer[1];

    switch (cmd) {
        case 0x01:  // numberOfReadings
            if (val >= 1 && val <= 50) {
                deviceConfig.numberOfReadings = val;
                Serial.print("RemoteConfig: numberOfReadings = ");
                Serial.println(val);
            }
            break;

        case 0x02:  // samplingRate (ms)
            deviceConfig.samplingRate = (uint16_t)val * 10; // scale if needed
            Serial.print("RemoteConfig: samplingRate = ");
            Serial.println(deviceConfig.samplingRate);
            break;

        case 0x03:  // txInterval (minutes)
            deviceConfig.txInterval = (uint32_t)val * 60000;
            Serial.print("RemoteConfig: txInterval = ");
            Serial.println(deviceConfig.txInterval);
            break;

        default:
            Serial.println("RemoteConfig: Unknown command");
            return;
    }

    saveConfig();
}
