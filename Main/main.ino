#define DEBUG_LEVEL 2   // Enable Heltec LoRaWAN debug prints

#include "sensor.h"           // Abstracted sensor interface
#include "sensorcfg.h"        // Sensor pin configuration
#include "advanced_filter.h"  // Filtering, calibration, and diagnostics
#include "LoRaWan_APP.h"      // LoRaWAN stack and transmission API
#include <EEPROM.h>           // Non-volatile storage for logging

// ---------------- Timing intervals (in milliseconds) ----------------
#define BATTERY_PRINT_INTERVAL 3000   // How often to print battery voltage
#define MIN_BATTERY_VOLTAGE 3.3       // Minimum voltage required to log data

// ---------------- EEPROM Logging ----------------
// Structure to store a single log entry in EEPROM
struct LogEntry {
    uint16_t distance_cm;     // Measured distance in centimeters
    bool usbConnected;        // Whether USB was connected during logging
};
const int MAX_LOGS = 50;               // Maximum number of log entries to keep
const int LOG_SIZE = sizeof(LogEntry); // Size of each log entry
int addr = 0;                          // Current EEPROM write address

// ---------------- Serial command buffer ----------------
String serialBuffer = "";              // Buffer for serial command input

// ---------------- LoRaWAN Globals ----------------
// LoRaWAN configuration and credentials
bool overTheAirActivation = true;
LoRaMacRegion_t loraWanRegion = LORAMAC_REGION_US915;
DeviceClass_t   loraWanClass  = CLASS_A;

// OTAA keys
uint8_t devEui[8] = { 0x70, 0xB3, 0xD5, 0x7E, 0xD0, 0x07, 0x2E, 0x14 };
uint8_t appEui[8] = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
uint8_t appKey[16]= { 0xD0, 0x68, 0xEF, 0xD1, 0x4A, 0xA1, 0x13, 0x6D,
                      0x98, 0x50, 0xBA, 0xDB, 0x8D, 0x57, 0x03, 0xDB };

// ABP placeholders (not used if OTAA is enabled)
uint32_t devAddr = 0x00000000;
uint8_t  nwkSKey[16] = { 0 };
uint8_t  appSKey[16] = { 0 };

// LoRaWAN stack behavior
bool     loraWanAdr        = true;   // Adaptive data rate
bool     isTxConfirmed     = false;   // Request ACKs for uplinks
uint8_t  appPort           = 2;      // Application port
uint32_t appTxDutyCycle    = 60000;  // Uplink interval (ms)
uint8_t  confirmedNbTrials = 4;      // Retries for confirmed uplinks
bool     keepNet           = false;  // Whether to keep session after reset

// US915 sub-band mask (selects which channels are active)
uint16_t userChannelsMask[6] = { 0xFF00, 0, 0, 0, 0, 0 };

// ---------------- Mode Control ----------------
// Diagnostic mode bypasses LoRaWAN and just prints sensor data
bool diagnosticMode = true;   // Start in diagnostic mode by default

// Forward declaration
void prepareTxFrame(uint8_t port);

// ---------------- Helpers ----------------
// Read battery voltage in volts
float readBattery() {
    return getBatteryVoltage() / 1000.0;
}

// Store a reading into EEPROM (circular buffer)
void logReading(uint16_t distance_cm) {
    LogEntry entry;
    entry.distance_cm = distance_cm;
    entry.usbConnected = Serial;   // True if USB is connected
    EEPROM.put(addr, entry);
    addr += LOG_SIZE;
    if (addr >= MAX_LOGS * LOG_SIZE) addr = 0;  // Wrap around
    EEPROM.commit();
}

// Dump all stored logs to Serial
void dumpLogs() {
    Serial.println("Dumping stored logs:");
    for (int i = 0; i < MAX_LOGS; i++) {
        LogEntry entry;
        EEPROM.get(i * LOG_SIZE, entry);
        if (entry.distance_cm > 0 && entry.distance_cm < 5000) {
            Serial.print(i);
            Serial.print(": ");
            Serial.print(entry.distance_cm);
            Serial.print(" cm, USB connected: ");
            Serial.println(entry.usbConnected ? "Yes" : "No");
        }
    }
    Serial.println("End of logs.");
}

// ---------------- Serial commands ----------------
// - "dump" prints EEPROM logs
// - "mode" toggles diagnostic vs LoRaWAN mode
void checkSerialCommands() {
    // Non-blocking read; accept commands even without newline by a quick match
    while (Serial.available()) {
        char c = Serial.read();
        if (c == '\n' || c == '\r') {
            serialBuffer.trim();
            if (serialBuffer.length() > 0) {
                if (serialBuffer.equalsIgnoreCase("dump")) {
                    dumpLogs();
                } else if (serialBuffer.equalsIgnoreCase("mode")) {
                    diagnosticMode = !diagnosticMode;
                    Serial.print("\r\nDiagnostic mode is now ");
                    Serial.println(diagnosticMode ? "ON" : "OFF");
                    // Always reset LoRaWAN state machine when toggling
                    deviceState = DEVICE_STATE_INIT;
                }
            }
            serialBuffer = "";
        } else {
            serialBuffer += c;
            // Immediate command trigger if user sends just "mode" without newline
            if (serialBuffer.equalsIgnoreCase("mode")) {
                diagnosticMode = !diagnosticMode;
                Serial.print("\r\nDiagnostic mode is now ");
                Serial.println(diagnosticMode ? "ON" : "OFF");
                deviceState = DEVICE_STATE_INIT;
                serialBuffer = "";
            } else if (serialBuffer.equalsIgnoreCase("dump")) {
                dumpLogs();
                serialBuffer = "";
            }
        }
    }
}

// ---------------- LoRaWAN Payload Builder ----------------
// Collects sensor + battery data and prepares a 4-byte payload
void prepareTxFrame(uint8_t port) {
    uint16_t distance_mm;
    bool gotReading = getFilteredReading(distance_mm);

    uint16_t vbat_mV = (uint16_t)(readBattery() * 1000);

    if (!gotReading) {
        Serial.println("No valid filtered reading this cycle, skipping uplink.");
        appDataSize = 0;
        return;
    }

    // Payload format: [distance high][distance low][vbat high][vbat low]
    appDataSize = 4;
    appData[0] = (distance_mm >> 8) & 0xFF;
    appData[1] = distance_mm & 0xFF;
    appData[2] = (vbat_mV >> 8) & 0xFF;
    appData[3] = vbat_mV & 0xFF;

    Serial.print("Prepared uplink: distance=");
    Serial.print(distance_mm);
    Serial.print(" mm, battery=");
    Serial.print(vbat_mV);
    Serial.println(" mV");

    // Only log if battery is above safe threshold
    if (readBattery() >= MIN_BATTERY_VOLTAGE) {
        logReading(distance_mm / 10);  // Store in cm
    }
}

// ---------------- Setup & Loop ----------------
void setup() {
    boardInitMcu();              // Initialize board hardware
    Serial.begin(115200);
    delay(2000);                 // Allow USB to enumerate
    EEPROM.begin(MAX_LOGS * LOG_SIZE);

    setupAdvancedFilter();       // Start sensor calibration
    Serial.println("Booting...");
    Serial.println("Sensor initialized and ready.");

    // Print current mode at startup
    Serial.print("Starting in ");
    Serial.println(diagnosticMode ? "Diagnostic Mode" : "LoRaWAN Mode");

    deviceState = DEVICE_STATE_INIT;
}

void loop() {
    // Always check for user commands over Serial
    checkSerialCommands();

    unsigned long now = millis();

    // Always run filter (keeps calibration/window alive),
    // but don't print here — advanced_filter.cpp already
    // handles verbose prints when diagnosticMode == true.
    uint16_t dummy;
    getFilteredReading(dummy);

    // Periodically print battery voltage only in diagnostic mode
    static unsigned long lastBatteryPrint = 0;
    if (diagnosticMode && (now - lastBatteryPrint >= BATTERY_PRINT_INTERVAL)) {
        lastBatteryPrint = now;
        float vbat = readBattery();
        Serial.print("Battery: ");
        Serial.print(vbat, 2);
        Serial.println(" V");
    }

    // ---------------- LoRaWAN Mode ----------------
    // Only runs when diagnosticMode is OFF
    if (!diagnosticMode) {
        switch (deviceState) {
            case DEVICE_STATE_INIT: {
                LoRaWAN.init(loraWanClass, loraWanRegion);
                deviceState = DEVICE_STATE_JOIN;
                break;
            }
            case DEVICE_STATE_JOIN: {
                Serial.println("Joining network (OTAA)...");
                LoRaWAN.join();
                break;
            }
            case DEVICE_STATE_SEND: {
                prepareTxFrame(appPort);
                if (appDataSize > 0) {
                    LoRaWAN.send();
                    Serial.println("Uplink transmitted (waiting for ACK if confirmed).");
                }
                deviceState = DEVICE_STATE_CYCLE;
                break;
            }
            case DEVICE_STATE_CYCLE: {
                LoRaWAN.cycle(appTxDutyCycle);
                deviceState = DEVICE_STATE_SLEEP;
                break;
            }
            case DEVICE_STATE_SLEEP: {
                LoRaWAN.sleep();
                break;
            }
            default:
                deviceState = DEVICE_STATE_INIT;
                break;
        }
    }

    // Always check for user commands over Serial
    checkSerialCommands();
}