#include "LoRaWan_APP.h"
#include "Arduino.h"
#include "sensor.h"
#include "sensorcfg.h"
#include "advanced_filter.h"
#include <EEPROM.h>

// ---------------- Config ----------------
#define DEBUG_LEVEL 2
#define BATTERY_PRINT_INTERVAL 3000
#define MIN_BATTERY_VOLTAGE 3.3

// EEPROM log
struct LogEntry {
    uint16_t distance_cm;
    bool usbConnected;
};
const int MAX_LOGS = 50;
const int LOG_SIZE = sizeof(LogEntry);
int addr = 0;

// Serial buffer
String serialBuffer = "";

// ---------------- LoRaWAN Globals ----------------
// Correct OTAA keys from teammate
uint8_t devEui[] = { 0x70, 0xB3, 0xD5, 0x7E, 0xD0, 0x07, 0x34, 0xC6 };
uint8_t appEui[] = { 0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00 };
uint8_t appKey[] = { 0x8E,0x60,0x33,0x3A,0x7A,0xFE,0x4B,0xD7,
                     0x5E,0x65,0xD3,0xDB,0x8C,0xF5,0xEF,0xC2 };

// ABP placeholders (unused with OTAA)
uint8_t nwkSKey[16] = { 0 };
uint8_t appSKey[16] = { 0 };
uint32_t devAddr = 0x00000000;

// Region and channel mask
LoRaMacRegion_t loraWanRegion = LORAMAC_REGION_US915;
// TTN/ChirpStack default = sub-band 1 (channels 8–15)
uint16_t userChannelsMask[6] = { 0x00FF,0,0,0,0,0 };

DeviceClass_t loraWanClass = CLASS_A;
uint32_t appTxDutyCycle = 600000;
bool overTheAirActivation = true;
bool loraWanAdr = true;
bool keepNet = false;
bool isTxConfirmed = true;
uint8_t appPort = 2;
uint8_t confirmedNbTrials = 4;

// Mode control
bool diagnosticMode = true;

// ---------------- Helpers ----------------
float readBattery() { return getBatteryVoltage() / 1000.0; }

void logReading(uint16_t distance_cm) {
    LogEntry entry{distance_cm, Serial};
    EEPROM.put(addr, entry);
    addr += LOG_SIZE;
    if (addr >= MAX_LOGS * LOG_SIZE) addr = 0;
    EEPROM.commit();
}

void dumpLogs() {
    Serial.println("Dumping stored logs:");
    for (int i=0;i<MAX_LOGS;i++) {
        LogEntry entry; EEPROM.get(i*LOG_SIZE, entry);
        if (entry.distance_cm > 0 && entry.distance_cm < 5000) {
            Serial.print(i); Serial.print(": ");
            Serial.print(entry.distance_cm); Serial.print(" cm, USB: ");
            Serial.println(entry.usbConnected ? "Yes":"No");
        }
    }
    Serial.println("End of logs.");
}

void checkSerialCommands() {
    while (Serial.available()) {
        char c = Serial.read();
        if (c=='\n'||c=='\r') {
            serialBuffer.trim();
            if (serialBuffer.equalsIgnoreCase("dump")) dumpLogs();
            else if (serialBuffer.equalsIgnoreCase("mode")) {
                diagnosticMode=!diagnosticMode;
                Serial.print("Diagnostic mode is now ");
                Serial.println(diagnosticMode?"ON":"OFF");
                deviceState = DEVICE_STATE_INIT;
            }
            serialBuffer="";
        } else {
            serialBuffer+=c;
            if (serialBuffer.equalsIgnoreCase("mode")) {
                diagnosticMode=!diagnosticMode;
                Serial.print("Diagnostic mode is now ");
                Serial.println(diagnosticMode?"ON":"OFF");
                deviceState = DEVICE_STATE_INIT;
                serialBuffer="";
            } else if (serialBuffer.equalsIgnoreCase("dump")) {
                dumpLogs();
                serialBuffer="";
            }
        }
    }
}

// ---------------- Payload ----------------
static void prepareTxFrame(uint8_t port) {
    uint16_t distance_mm; bool gotReading=getFilteredReading(distance_mm);
    uint16_t vbat_mV=(uint16_t)(readBattery()*1000);

    if (!gotReading) {
        Serial.println("No valid filtered reading this cycle, skipping uplink.");
        appDataSize=0;
        return;
    }

    appDataSize=4;
    appData[0]=(distance_mm>>8)&0xFF;
    appData[1]=distance_mm&0xFF;
    appData[2]=(vbat_mV>>8)&0xFF;
    appData[3]=vbat_mV&0xFF;

    Serial.print("Prepared uplink: distance=");
    Serial.print(distance_mm); Serial.print(" mm, battery=");
    Serial.print(vbat_mV); Serial.println(" mV");

    if (readBattery()>=MIN_BATTERY_VOLTAGE) logReading(distance_mm/10);
}

// ---------------- Setup ----------------
void setup() {
    boardInitMcu();
    turnOnRGB(0xFFFFFF, 100);                 // enable RGB LED
    LoRaWAN.displayMcuInit();    // show init on LED

    Serial.begin(115200);
    delay(2000);
    EEPROM.begin(MAX_LOGS*LOG_SIZE);
    setupAdvancedFilter();

    Serial.println("Booting...");
    Serial.print("Starting in ");
    Serial.println(diagnosticMode?"Diagnostic Mode":"LoRaWAN Mode");

    deviceState=DEVICE_STATE_INIT;
}

// ---------------- Loop ----------------
void loop() {
    checkSerialCommands();
    uint16_t dummy; getFilteredReading(dummy);

    if (diagnosticMode) {
        static unsigned long lastBat=0;
        if (millis()-lastBat>=BATTERY_PRINT_INTERVAL) {
            lastBat=millis();
            Serial.print("Battery: ");
            Serial.print(readBattery(),2);
            Serial.println(" V");
        }
        delay(2);
        return;
    }

    // LoRaWAN state machine with LED displays
    switch(deviceState) {
        case DEVICE_STATE_INIT:
#if(LORAWAN_DEVEUI_AUTO)
            LoRaWAN.generateDeveuiByChipID();
#endif
            printDevParam();
            LoRaWAN.init(loraWanClass,loraWanRegion);
            deviceState=DEVICE_STATE_JOIN;
            break;

        case DEVICE_STATE_JOIN:
            LoRaWAN.displayJoining();  // LED: joining
            LoRaWAN.join();
            break;

        case DEVICE_STATE_SEND:
            LoRaWAN.displaySending();  // LED: sending
            prepareTxFrame(appPort);
            if (appDataSize>0) {
                LoRaWAN.send();
                Serial.println("Uplink transmitted.");
            }
            deviceState=DEVICE_STATE_CYCLE;
            break;

        case DEVICE_STATE_CYCLE:
            txDutyCycleTime=appTxDutyCycle+randr(0,APP_TX_DUTYCYCLE_RND);
            LoRaWAN.cycle(txDutyCycleTime);
            deviceState=DEVICE_STATE_SLEEP;
            break;

        case DEVICE_STATE_SLEEP:
            LoRaWAN.displayAck();      // LED: ack / received done
            LoRaWAN.sleep();
            break;

        default:
            deviceState=DEVICE_STATE_INIT;
            break;
    }
}