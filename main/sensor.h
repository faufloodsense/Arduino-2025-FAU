#ifndef SENSOR_H
#define SENSOR_H

#include <Arduino.h>

void setup_sensor(uint8_t mode, uint16_t sampling_rate, uint8_t numberOfReadings);
bool sensor_read_filtered(uint16_t &distance_mm);

#endif

