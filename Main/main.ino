#include "sensor.h"        // Sensor driver (MaxBotix / HC-SR04)
#include "functions.h"     // Filtering utilities: mean/median/mode
#include "sensorcfg.h"     // Sensor pin definitions and configuration
#include "LoRaWan_APP.h"   // CubeCell LoRaWAN library
#include <EEPROM.h>

#define SAMPLE_INTERVAL 2000         // Time between measurements (ms)
#define MIN_BATTERY_VOLTAGE 3.3      // Minimum safe voltage to log data (V)

static RadioEvents_t RadioEvents;

// --- Function to send data over LoRa ---
void send_lora(String payload) {
    Radio.Send((uint8_t *)payload.c_str(), payload.length());
}

// --- EEPROM logging setup ---
struct LogEntry {
    uint16_t distance_cm;   // Measured distance in cm
    bool usbConnected;      // True if USB was connected during measurement
};

const int MAX_LOGS = 50;                      // Store up to 50 readings
const int LOG_SIZE = sizeof(LogEntry);        // Actual size of one entry
int addr = 0;                                 // Current EEPROM write address
String serialBuffer = "";                     // Buffer for serial input

// --- Battery helper ---
float readBattery() {
    return getBatteryVoltage() / 1000.0; // Returns voltage in volts
}

// --- EEPROM write ---
void logReading(uint16_t distance_cm) {
    LogEntry entry;
    entry.distance_cm = distance_cm;
    entry.usbConnected = Serial;  

    EEPROM.put(addr, entry);
    addr += LOG_SIZE;

    // Wrap circular buffer
    if (addr >= MAX_LOGS * LOG_SIZE) addr = 0;

    EEPROM.commit();

    // Debug output
    Serial.print("Logged ");
    Serial.print(entry.distance_cm);
    Serial.println(" cm");
}

// --- EEPROM read (dump logs) ---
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

// --- Handle serial commands ---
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

// --- Arduino setup ---
void setup() {
    delay(3000);                
    Serial.begin(115200);
    Serial.println("Starting sensor logger...");

    // Initialize the sensor
    setup_sensor(2, 150, 7);

    // Initialize EEPROM with fixed size for 50 logs
    EEPROM.begin(MAX_LOGS * LOG_SIZE);
    Serial.println("EEPROM initialized for 50 logs. Type 'dump' to offload readings.");

    // Initialize LoRa radio
    Radio.Init(&RadioEvents);
    Radio.SetChannel(915000000); // Adjust frequency for region
}

// --- Arduino loop ---
void loop() {
    // Read filtered sensor measurement
    uint16_t waterLevel = read_sensor_using_modes(2, 150, 7);

    // Check battery voltage
    float vbat = readBattery();

    // Only log reading if battery is above safe threshold
    if (vbat >= MIN_BATTERY_VOLTAGE) {
        logReading(waterLevel);
    }

    // If USB is connected, print live data and handle commands
    if (Serial) {
        Serial.print("Measured: ");
        Serial.print(waterLevel);
        Serial.print(" cm, Battery: ");
        Serial.print(vbat, 2);
        Serial.println(" V");

        // Create JSON payload
        String jsonData = "{\"sensor\":\"ultrasonic\",\"distance\":" + String(waterLevel) + "}";
        Serial.println(jsonData);

        // Transmit via LoRa
        send_lora(jsonData);

        // Handle any serial commands (e.g., dump)
        checkSerialCommands();
    }

    // Wait for next measurement cycle
    delay(SAMPLE_INTERVAL);
}