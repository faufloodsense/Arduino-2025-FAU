#ifndef SENSORCFG_H
#define SENSORCFG_H

#pragma once

// Pin assignments for HC-SR04 ultrasonic sensor
#define TRIGGER_PIN 5   // GPIO5 example
#define ECHO_PIN    18  // GPIO18 example

// Maximum measurable distance for sensor (~400 cm)
#define MAX_DISTANCE_CM 400  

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
