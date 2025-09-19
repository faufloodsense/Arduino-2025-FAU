#include "sensor.h"           // Abstracted sensor interface
#include "sensorcfg.h"        // Sensor pin configuration
#include "advanced_filter.h"  // Filtering, calibration, and diagnostics
#include "LoRaWan_APP.h"      // LoRa transmission API
#include <EEPROM.h>           // Non-volatile storage for logging

// Timing intervals (in milliseconds)
#define SAMPLE_INTERVAL 100           // Sensor polling interval
#define BATTERY_PRINT_INTERVAL 3000   // Battery voltage print interval
#define MIN_BATTERY_VOLTAGE 3.3       // Minimum voltage required to log data

static RadioEvents_t RadioEvents;     // LoRa radio event structure

// Structure for logging sensor readings to EEPROM
struct LogEntry {
    uint16_t distance_cm;     // Measured distance in centimeters
    bool usbConnected;        // Whether USB was connected during logging
};

const int MAX_LOGS = 50;               // Max number of log entries
const int LOG_SIZE = sizeof(LogEntry); // Size of each log entry
int addr = 0;                          // Current EEPROM write address
String serialBuffer = "";             // Buffer for serial command input

// Timing trackers for non-blocking loop execution
unsigned long lastSensorTime = 0;
unsigned long lastBatteryPrint = 0;

// Reads and returns battery voltage in volts
float readBattery() {
    return getBatteryVoltage() / 1000.0;
}

// Stores a sensor reading in EEPROM with USB connection status
void logReading(uint16_t distance_cm) {
    LogEntry entry;
    entry.distance_cm = distance_cm;
    entry.usbConnected = Serial;

    EEPROM.put(addr, entry);
    addr += LOG_SIZE;
    if (addr >= MAX_LOGS * LOG_SIZE) addr = 0;  // Wrap around if full
    EEPROM.commit();
}

// Dumps all stored log entries to serial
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

// Handles incoming serial commands (e.g., "dump")
void checkSerialCommands() {
    while (Serial.available()) {
        char c = Serial.read();
        if (c == '\n' || c == '\r') {
            serialBuffer.trim();
            if (serialBuffer.equalsIgnoreCase("dump")) dumpLogs();
            serialBuffer = "";
        } else {
            serialBuffer += c;
        }
    }
}

// Sends a JSON-formatted payload over LoRa
void send_lora(String payload) {
    Radio.Send((uint8_t *)payload.c_str(), payload.length());
}

// Initializes serial, sensor, EEPROM, and LoRa radio
void setup() {
    delay(3000);  // Optional startup delay for serial monitor readiness
    Serial.begin(115200);
    Serial.println("Starting sensor logger...");

    setup_sensor(2, 150, 7);  // Delegates to advanced filtering setup

    EEPROM.begin(MAX_LOGS * LOG_SIZE);
    Serial.println("EEPROM initialized for 50 logs. Type 'dump' to offload readings.");

    Radio.Init(&RadioEvents);
    Radio.SetChannel(915000000);  // LoRa frequency (adjust for region)
}

// Main loop: handles timed sensor reads, battery prints, LoRa sends, and serial commands
void loop() {
    unsigned long now = millis();

    // Print battery voltage every BATTERY_PRINT_INTERVAL
    if (now - lastBatteryPrint >= BATTERY_PRINT_INTERVAL) {
        lastBatteryPrint = now;
        float vbat = readBattery();
        if (Serial) {
            Serial.print("Battery: ");
            Serial.print(vbat, 2);
            Serial.println(" V");
        }
    }

    // Poll sensor every SAMPLE_INTERVAL, but only transmit if filter accepts the reading
    if (now - lastSensorTime >= SAMPLE_INTERVAL) {
        lastSensorTime = now;

        uint16_t waterLevel = read_sensor_using_modes(2, 150, 7);  // Returns 0 if rejected
        float vbat = readBattery();

        if (waterLevel > 0) {  // Only transmit and log if reading was accepted by filter
            if (vbat >= MIN_BATTERY_VOLTAGE) {
                logReading(waterLevel);  // Log only if battery is sufficient
            }

            String jsonData = "{\"sensor\":\"ultrasonic\",\"distance\":" + String(waterLevel) + "}";
            send_lora(jsonData);  // Transmit reading over LoRa
        }
    }

    checkSerialCommands();  // Handle user input from serial
}