#include "LoRaWan_APP.h"
#include "Arduino.h"
#include "sensor.h"
#include "sensorcfg.h"
#include "simple_sensor.h"
#include "remote_config.h"

// ---------------- Config ----------------
#define DEBUG_LEVEL 2
#define BATTERY_PRINT_INTERVAL 3000

// ---------------- LoRaWAN Globals ----------------
uint8_t devEui[] = {0x70, 0xB3, 0xD5, 0x7E, 0xD0, 0x07, 0x44, 0x16};
uint8_t appEui[] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
uint8_t appKey[] = {0xA8, 0xDE, 0xAD, 0x3F, 0x58, 0x38, 0x07, 0x60, 0xF8, 0xD1, 0x39, 0x26, 0x56, 0xCA, 0x5F, 0xBF};

uint8_t nwkSKey[16] = { 0 };
uint8_t appSKey[16] = { 0 };
uint32_t devAddr = 0x00000000;

LoRaMacRegion_t loraWanRegion = LORAMAC_REGION_US915;

// Sub‑band (channels 8–15)
uint16_t userChannelsMask[6] = { 0x00FF, 0, 0, 0, 0, 0 };

DeviceClass_t loraWanClass = CLASS_A;

// Interval (remote config may override)
uint32_t appTxDutyCycle = 10000;   // 10 seconds for testing

bool overTheAirActivation = true;
bool loraWanAdr = true;
bool keepNet = false;

// Unconfirmed uplinks
bool isTxConfirmed = false;
uint8_t appPort = 2;
uint8_t confirmedNbTrials = 4;

// ---------------- Helpers ----------------
float readBattery() {
    return getBatteryVoltage() / 1000.0;
}

// ---------------- Payload ----------------
static void prepareTxFrame(uint8_t port) {
    uint16_t distance_mm;
    bool gotReading = sensor_read_filtered(distance_mm);

    float vbat = readBattery();
    uint16_t vbat_mV = (uint16_t)(vbat * 1000);

    Serial.print("gotReading = ");
    Serial.println(gotReading);
    Serial.print("distance_mm = ");
    Serial.println(distance_mm);

    if (!gotReading) {
        Serial.println("No valid reading this cycle, skipping uplink.");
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
}

// ---------------- Downlink Handler ----------------
void downLinkDataHandle(McpsIndication_t *mcpsIndication) {
    Serial.println("Received downlink!");
    handleRemoteConfig(mcpsIndication->Buffer,
                       mcpsIndication->BufferSize);

    // Apply updated config immediately
    appTxDutyCycle = deviceConfig.txInterval;
    setup_sensor(2, deviceConfig.samplingRate, deviceConfig.numberOfReadings);
}

// ---------------- Setup ----------------
void setup() {
    boardInitMcu();
    turnOnRGB(0xFFFFFF, 100);
    LoRaWAN.displayMcuInit();

    Serial.begin(115200);
    delay(2000);

    // Load remote config
    loadConfig();
    appTxDutyCycle = deviceConfig.txInterval;

    // Initialize sensor with remote-config values
    setup_sensor(2, deviceConfig.samplingRate, deviceConfig.numberOfReadings);

    Serial.println("Booting...");
    deviceState = DEVICE_STATE_INIT;
}

// ---------------- Loop ----------------
void loop() {
    static uint8_t lastState = 255;

    if (deviceState != lastState) {
        switch (deviceState) {
            case DEVICE_STATE_INIT:  Serial.println("[STATE] INIT"); break;
            case DEVICE_STATE_JOIN:  Serial.println("[STATE] JOINING"); break;
            case DEVICE_STATE_SEND:  Serial.println("[STATE] SEND"); break;
            case DEVICE_STATE_CYCLE: Serial.println("[STATE] CYCLE"); break;
            case DEVICE_STATE_SLEEP: Serial.println("[STATE] SLEEP"); break;
            default:                 Serial.println("[STATE] UNKNOWN"); break;
        }
        lastState = deviceState;
    }

    switch (deviceState) {
        case DEVICE_STATE_INIT:
        #if (LORAWAN_DEVEUI_AUTO)
            LoRaWAN.generateDeveuiByChipID();
        #endif
            printDevParam();
            loraWanAdr = false;
            LoRaWAN.init(loraWanClass, loraWanRegion);

            deviceState = DEVICE_STATE_JOIN;
            break;

        case DEVICE_STATE_JOIN:
            LoRaWAN.displayJoining();
            LoRaWAN.join();
            break;

        case DEVICE_STATE_SEND:
            LoRaWAN.displaySending();
            prepareTxFrame(appPort);
            if (appDataSize > 0) {
                LoRaWAN.send();
                Serial.println("Uplink transmitted.");
            }
            deviceState = DEVICE_STATE_CYCLE;
            break;

        case DEVICE_STATE_CYCLE:
            txDutyCycleTime = appTxDutyCycle;
            LoRaWAN.cycle(txDutyCycleTime);
            deviceState = DEVICE_STATE_SLEEP;
            break;

        case DEVICE_STATE_SLEEP:
            LoRaWAN.displayAck();
            LoRaWAN.sleep();
            break;

        default:
            deviceState = DEVICE_STATE_INIT;
            break;
    }
}