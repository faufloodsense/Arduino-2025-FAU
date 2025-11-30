#ifndef SIMPLE_SENSOR_H
#define SIMPLE_SENSOR_H

#include <Arduino.h>

void simple_sensor_setup(uint8_t mode, uint16_t samplingRateMs, uint8_t numberOfReadings);
bool simple_sensor_read_filtered(uint16_t &distance_mm);

#endif