#ifndef SENSORCFG_H
#define SENSORCFG_H

#pragma once

// Pin assignment for MaxBotix analog output (use an analog-capable pin, e.g., GPIO36)
#define SENSOR_PIN 36   // GPIO36 (VP) is analog-capable on ESP32

// Sensor operation modes (used for filtering readings)
#define MODE_MEAN   1
#define MODE_MEDIAN 2
#define MODE_MODE   3

// These can be configured at runtime
extern unsigned int sensorMode;            // Filtering mode: Mean/Median/Mode
extern unsigned int sensor_sampling_rate;  // ms between readings
extern unsigned int sensor_numberOfReadings; // number of samples per measurement

// Used to detect out-of-range or failed readings
extern bool sensor_error;

#endif
