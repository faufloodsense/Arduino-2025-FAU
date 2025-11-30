#include "simple_sensor.h"
#include "remote_config.h"
#include "Arduino.h"

// ---------------- Vext Control ----------------
// Replace with VextON() / VextOFF() if your board provides them.
static inline void sensorPowerOn() {
    pinMode(Vext, OUTPUT);
    digitalWrite(Vext, LOW);   // LOW = ON for CubeCell Vext
}

static inline void sensorPowerOff() {
    pinMode(Vext, OUTPUT);
    digitalWrite(Vext, HIGH);  // HIGH = OFF
}

// ---------------- One-Shot UART Read ----------------
// Extracted cleanly from advanced_filter.cpp
static bool sensor_single_read_mm(uint16_t &mm_out) {
    enum ParseState : uint8_t { WAIT_R=0, DIG1, DIG2, DIG3, DIG4 };
    static ParseState pstate = WAIT_R;
    static char d0, d1, d2, d3;

    unsigned long start = millis();
    while (millis() - start < 50) {  // 50ms timeout
        while (Serial1.available()) {
            char c = (char)Serial1.read();
            switch (pstate) {
                case WAIT_R:
                    if (c == 'R') pstate = DIG1;
                    break;

                case DIG1:
                    if (c >= '0' && c <= '9') { d0 = c; pstate = DIG2; }
                    else pstate = WAIT_R;
                    break;

                case DIG2:
                    if (c >= '0' && c <= '9') { d1 = c; pstate = DIG3; }
                    else pstate = WAIT_R;
                    break;

                case DIG3:
                    if (c >= '0' && c <= '9') { d2 = c; pstate = DIG4; }
                    else pstate = WAIT_R;
                    break;

                case DIG4:
                    if (c >= '0' && c <= '9') {
                        d3 = c;
                        mm_out = (d0 - '0') * 1000 +
                                 (d1 - '0') * 100 +
                                 (d2 - '0') * 10 +
                                 (d3 - '0');
                        pstate = WAIT_R;
                        return true;
                    } else {
                        pstate = WAIT_R;
                    }
                    break;
            }
        }
    }

    return false; // timeout
}

// ---------------- Config Cache ----------------
static uint8_t  g_numberOfReadings = 7;
static uint16_t g_samplingRateMs   = 250;
static uint8_t  g_mode             = 2;

// ---------------- Public API ----------------
void simple_sensor_setup(uint8_t mode, uint16_t samplingRateMs, uint8_t numberOfReadings) {
    g_mode             = mode;
    g_samplingRateMs   = samplingRateMs;
    g_numberOfReadings = numberOfReadings;

    Serial1.begin(9600);
    sensorPowerOff();
}

bool simple_sensor_read_filtered(uint16_t &distance_mm) {
    // Pull latest config from remote_config
    uint8_t  N       = deviceConfig.numberOfReadings;
    uint16_t delayMs = deviceConfig.samplingRate;

    if (N < 1)  N = 1;
    if (N > 50) N = 50;

    uint16_t samples[50];
    uint8_t count = 0;

    // Power ON
    sensorPowerOn();
    delay(50); // sensor warm-up

    // Flush UART
    while (Serial1.available()) Serial1.read();

    // Discard first reading
    {
        uint16_t throwaway;
        sensor_single_read_mm(throwaway);
        delay(delayMs);
    }

    // Collect N samples
    for (uint8_t i = 0; i < N; i++) {
        uint16_t value;
        if (sensor_single_read_mm(value)) {
            samples[count++] = value;
        }
        delay(delayMs);
    }

    // Power OFF
    sensorPowerOff();

    if (count == 0) return false;

    // Sort (insertion sort)
    for (uint8_t i = 1; i < count; i++) {
        uint16_t key = samples[i];
        int8_t j = i - 1;
        while (j >= 0 && samples[j] > key) {
            samples[j + 1] = samples[j];
            j--;
        }
        samples[j + 1] = key;
    }

    // Median or middle-3 average
    if (count >= 3) {
        uint8_t mid = count / 2;
        if (mid > 0 && mid < count - 1) {
            uint32_t sum = samples[mid - 1] + samples[mid] + samples[mid + 1];
            distance_mm = sum / 3;
        } else {
            distance_mm = samples[mid];
        }
    } else {
        distance_mm = samples[count / 2];
    }

    return true;
}
