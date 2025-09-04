#ifndef FUNCTIONS_H
#define FUNCTIONS_H

#include <Arduino.h>

// Swaps two elements in an array
void swap(uint16_t *p, uint16_t *q);

// Sorts an array in ascending order
void sort(uint16_t a[], size_t n);

// Returns mean of first N readings in array
uint16_t mean(uint16_t readings_arr[], size_t n, unsigned int sensor_numberOfReadings);

// Returns median of first N readings in array
uint16_t median(uint16_t readings_arr[], size_t n, unsigned int sensor_numberOfReadings);

// Returns mode of first N readings in array
uint16_t mode(uint16_t readings_arr[], size_t n, unsigned int sensor_numberOfReadings);

#endif
