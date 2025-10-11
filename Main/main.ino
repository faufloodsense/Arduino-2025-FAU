#define DEBUG_LEVEL 2   // Heltec LoRaWAN debug prints

#include "sensor.h"
#include "sensorcfg.h"
#include "advanced_filter.h"
#include "LoRaWan_APP.h"
#include <EEPROM.h>

// ---------------- Timing ----------------
#define BATTERY_PRINT_INTERVAL 3000
#define MIN_BATTERY_VOLTAGE 3.3

// ---------------- EEPROM Logging ----------------
struct LogEntry {
    uint16_t distance_cm;
    bool usbConnected;
};
const int MAX_LOGS = 50;
const int LOG_SIZE = sizeof(LogEntry);
int addr = 0;

// ---------------- Serial command buffer ----------------
String serialBuffer = "";

// ---------------- LoRaWAN Globals ----------------
bool overTheAirActivation = true;
LoRaMacRegion_t loraWanRegion = LORAMAC_REGION_US915;
DeviceClass_t   loraWanClass  = CLASS_A;

// OTAA Keys
uint8_t devEui[8] = { 0x70, 0xB3, 0xD5, 0x7E, 0xD0, 0x07, 0x2E, 0x14 };
uint8_t appEui[8] = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
uint8_t appKey[16]= { 0xD0, 0x68, 0xEF, 0xD1, 0x4A, 0xA1, 0x13, 0x6D,
                      0x98, 0x50, 0xBA, 0xDB, 0x8D, 0x57, 0x03, 0xDB };

// ABP placeholders (unused on OTAA but required)
uint32_t devAddr = 0x00000000;
uint8_t  nwkSKey[16] = { 0 };
uint8_t  appSKey[16] = { 0 };

// Stack behavior
bool     loraWanAdr        = true;
bool     isTxConfirmed     = false;
uint8_t  appPort           = 2;
uint32_t appTxDutyCycle    = 10000;
uint8_t  confirmedNbTrials = 4;
bool     keepNet           = false;

// US915 sub-band mask
uint16_t userChannelsMask[6] = { 0xFF00, 0, 0, 0, 0, 0 };

// ---------------- Mode control ----------------
bool diagnosticMode = true;   // Start in diagnostic mode

// Forward decl
void prepareTxFrame(uint8_t port);

// ---------------- Helpers ----------------
float readBattery() {
    return getBatteryVoltage() / 1000.0;
}

void logReading(uint16_t distance_cm) {
    LogEntry entry;
    entry.distance_cm = distance_cm;
    entry.usbConnected = Serial; // true if USB connected
    EEPROM.put(addr, entry);
    addr += LOG_SIZE;
    if (addr >= MAX_LOGS * LOG_SIZE) addr = 0;
    EEPROM.commit();
}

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
                    Serial.print("Diagnostic mode is now ");
                    Serial.println(diagnosticMode ? "ON" : "OFF");
                    // Reset LoRaWAN state machine whenever we switch modes
                    deviceState = DEVICE_STATE_INIT;
                }
            }
            serialBuffer = "";
        } else {
            serialBuffer += c;
            // Immediate command trigger if user sends just "mode" without newline
            if (serialBuffer.equalsIgnoreCase("mode")) {
                diagnosticMode = !diagnosticMode;
                Serial.print("Diagnostic mode is now ");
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

// ---------------- Payload builder ----------------
void prepareTxFrame(uint8_t port) {
    uint16_t distance_mm;
    bool gotReading = getFilteredReading(distance_mm);

    uint16_t vbat_mV = (uint16_t)(readBattery() * 1000);

    if (!gotReading) {
        Serial.println("No valid filtered reading this cycle, skipping uplink.");
        appDataSize = 0;
        return;
    }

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

    if (readBattery() >= MIN_BATTERY_VOLTAGE) {
        logReading(distance_mm / 10);
    }
}

// ---------------- Setup ----------------
void setup() {
    boardInitMcu();            // Init hardware first on CubeCell
    Serial.begin(115200);
    delay(2000);
    EEPROM.begin(MAX_LOGS * LOG_SIZE);

    setupAdvancedFilter();
    Serial.println("Booting...");
    Serial.println("Sensor initialized and ready.");

    Serial.print("Starting in ");
    Serial.println(diagnosticMode ? "Diagnostic Mode" : "LoRaWAN Mode");

    deviceState = DEVICE_STATE_INIT;
}

// ---------------- Loop ----------------
void loop() {
    // Process serial ASAP every iteration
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

    // LoRaWAN mode state machine only runs when diagnosticMode is OFF
    if (!diagnosticMode) {
        switch (deviceState) {
            case DEVICE_STATE_INIT: {
                LoRaWAN.init(loraWanClass, loraWanRegion);
                deviceState = DEVICE_STATE_JOIN;
                break;
            }
            case DEVICE_STATE_JOIN: {
                Serial.println("Starting OTAA join in background...");
                Serial.flush();
                Serial.println();
                deviceState = DEVICE_STATE_SLEEP;
                break;
            }
            case DEVICE_STATE_SEND: {
                prepareTxFrame(appPort);
                if (appDataSize > 0) {
                    LoRaWAN.send();
                    Serial.println("Uplink transmitted.");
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
                if (Serial) {
                    delay(5); // keep USB alive
                } else {
                    LoRaWAN.sleep();
                }
                break;
            }
            default:
                deviceState = DEVICE_STATE_INIT;
                break;
        }
    } else {
        // In diagnostic mode, avoid LoRaWAN sleep entirely to keep serial responsive
        delay(2);
    }

    // Process serial again at end to catch quick keystrokes
    checkSerialCommands();
}
