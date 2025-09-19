#ifndef ADVANCED_FILTER_H
#define ADVANCED_FILTER_H

#include <Arduino.h>

void setupAdvancedFilter();
bool getFilteredReading(uint16_t &distance_mm);

#endif