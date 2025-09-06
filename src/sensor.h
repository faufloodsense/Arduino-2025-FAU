#ifndef SENSOR_H
#define SENSOR_H

#include "Arduino.h"
#define triggerPin GPIO5

// Initializes sensor pins (if needed)
void setup_maxbotix(unsigned int mode, unsigned int sampling_rate , unsigned int numberOfReadings);

// Returns a single raw sensor reading (distance in cm)
uint16_t read_sensor_using_modes(unsigned int sensorMode, unsigned int sensor_sampling_rate, unsigned int sensor_numberOfReadings);

// Returns a filtered sensor reading using selected mode
uint16_t sensor_singleread(void);

#endif
