#include "sensor.h"        // Sensor driver (MaxBotix / HC-SR04)
#include "functions.h"     // Filtering utilities: mean/median/mode
#include "sensorcfg.h"     // Sensor pin definitions and configuration
#include "LoRaWan_APP.h"   // CubeCell LoRaWAN library
#include <EEPROM.h>

#define SAMPLE_INTERVAL 2000         // Time between measurements (ms)
#define MIN_BATTERY_VOLTAGE 3.3      // Minimum safe voltage to log data (V)

static RadioEvents_t RadioEvents;

//void onTxDone(void) {
//  Serial.println("TX done");
//}

//void onTxTimeout(void) {
//  Serial.println("TX timeout");
//}

// Function to send data over LoRa
void send_lora(String payload) {
    Radio.Send((uint8_t *)payload.c_str(), payload.length());
}

const int MAX_LOGS = 256;            // Maximum number of readings stored
const int LOG_SIZE = sizeof(uint16_t);
int addr = 0;                         // Current EEPROM write address
String serialBuffer = "";              // Buffer for serial input

// Structure to store a single reading with USB connection state
struct LogEntry {
    uint16_t distance_cm;             // Measured distance in cm
    bool usbConnected;                // True if USB was connected during measurement
};

float readBattery() {
    // Returns battery voltage in volts
    return getBatteryVoltage() / 1000.0;
}

void logReading(uint16_t distance_cm) {
    // Save a reading and USB state into EEPROM
    LogEntry entry;
    entry.distance_cm = distance_cm;
    entry.usbConnected = Serial;       // true if USB is connected
    EEPROM.put(addr, entry);
    addr += sizeof(LogEntry);
    
    // Wrap circular buffer
    if (addr >= MAX_LOGS * sizeof(LogEntry)) addr = 0;

    EEPROM.commit();                    // Commit changes to EEPROM
}

void dumpLogs() {
    // Print all stored readings to Serial
    Serial.println("Dumping stored logs:");
    for (int i = 0; i < MAX_LOGS; i++) {
        LogEntry entry;
        EEPROM.get(i * sizeof(LogEntry), entry);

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

void checkSerialCommands() {
    // Reads input from the Serial monitor and executes commands.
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

void setup() {
    delay(3000);                
    Serial.begin(115200);
    Serial.println("Starting sensor logger...");

    // Initialize the sensor
    setup_sensor(2, 150, 7);

    // Initialize EEPROM for storing readings
    EEPROM.begin(MAX_LOGS * LOG_SIZE);
    Serial.println("Sensor logger ready. Type 'dump' to offload readings.");

  // Set up radio event handlers
  //RadioEvents.TxDone = onTxDone;
  //RadioEvents.TxTimeout = onTxTimeout;
    // Initialize LoRa radio
    Radio.Init(&RadioEvents);
    Radio.SetChannel(915000000); // Adjust frequency for region
}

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
