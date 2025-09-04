#ifndef SENSOR_H
#define SENSOR_H

#include <Arduino.h>

// Initializes sensor pins and library
void setup_sensor();

// Returns a single raw sensor reading
uint16_t read_sensor();

// Returns a filtered sensor reading using selected mode
uint16_t read_sensor_using_modes(unsigned int mode, unsigned int sampling_rate, unsigned int numberOfReadings);

#endif
