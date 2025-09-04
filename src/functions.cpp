#include "functions.h"

// Swap two array elements (used in sorting)
void swap(uint16_t *p, uint16_t *q) {
    uint16_t t = *p;
    *p = *q;
    *q = t;
}

// Sort array in ascending order
// Prepare readings for median/mode calculation
void sort(uint16_t a[], size_t n) {
    for (size_t i = 0; i < n - 1; i++) {
        for (size_t j = 0; j < n - i - 1; j++) {
            if (a[j] > a[j + 1]) {  // ascending order
                swap(&a[j], &a[j + 1]);
            }
        }
    }
}

// Calculate mean of first N readings
uint16_t mean(uint16_t readings_arr[], size_t n, unsigned int sensor_numberOfReadings) {
    uint32_t readings_sum = 0;  // avoid overflow
    for (unsigned int i = 0; i < sensor_numberOfReadings; i++) {
        readings_sum += readings_arr[i];
    }
    return readings_sum / sensor_numberOfReadings;
}

// Calculate median of first N readings
// Assumes readings_arr is already sorted
uint16_t median(uint16_t readings_arr[], size_t n, unsigned int sensor_numberOfReadings) {
    if (sensor_numberOfReadings % 2 != 0) {
        // Odd count → middle element
        return readings_arr[sensor_numberOfReadings / 2];
    } else {
        // Even count → average of two middle elements
        return (readings_arr[sensor_numberOfReadings / 2 - 1] + 
                readings_arr[sensor_numberOfReadings / 2]) / 2;
    }
}

// Calculate mode of first N readings
// Assumes readings_arr is already sorted
uint16_t mode(uint16_t readings_arr[], size_t n, unsigned int sensor_numberOfReadings) {
    unsigned int counter = 1;
    unsigned int maxCount = 0;
    uint16_t modeValue = readings_arr[0];

    for (unsigned int i = 0; i < sensor_numberOfReadings - 1; i++) {
        if (readings_arr[i] == readings_arr[i + 1]) {
            counter++;
            if (counter > maxCount) {
                maxCount = counter;
                modeValue = readings_arr[i];
            }
        } else {
            counter = 1;  // reset counter
        }
    }
    return modeValue;
}