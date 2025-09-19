#ifndef SENSOR_H
#define SENSOR_H

#include "Arduino.h"
#define triggerPin GPIO5  // used for power/trigger control

// Initializes the sensor and starts calibration via advanced filtering
void setup_sensor(unsigned int mode, unsigned int sampling_rate, unsigned int numberOfReadings);

// Returns a filtered sensor reading in centimeters (delegates to advanced_filter)
uint16_t read_sensor_using_modes(unsigned int mode, unsigned int sampling_rate, unsigned int numberOfReadings);

#endif