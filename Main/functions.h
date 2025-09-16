#ifndef FUNCTIONS_H
#define FUNCTIONS_H

#include <Arduino.h>

// Prints an unsigned value as a two-digit hexadecimal number (for debugging purposes)
void printHex2(unsigned v);

// Swaps two elements in an array
void swap(uint16_t *p, uint16_t *q);

// Sorts an array in ascending order
void sort(uint16_t a[], size_t n);

// Returns mean (average) of the first 'count' readings in array
uint16_t mean(uint16_t readings_arr[], size_t n, unsigned int sensor_numberOfReadings);

// Returns median of the first 'count' readings in array (array must be sorted)
uint16_t median(uint16_t readings_arr[], size_t n, unsigned int sensor_numberOfReadings);

// Returns mode (most frequent value) of the first 'count' readings in array (array must be sorted)
uint16_t mode(uint16_t readings_arr[], size_t n, unsigned int sensor_numberOfReadings);

#endif