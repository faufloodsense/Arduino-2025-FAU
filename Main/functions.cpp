#include "functions.h"

// Prints a byte (0–255) in 2-digit hexadecimal format to Serial
// Ensures leading zero is added for values less than 0x10
void printHex2(unsigned v) {
    v &= 0xff; // Mask to ensure only the lower 8 bits are used
    if (v < 16) // If value is less than 0x10, print leading zero
        Serial.print('0');
    Serial.print(v, HEX); // Print value in hexadecimal format
}

// Swap two array elements (used in sorting)
void swap(uint16_t  *p, uint16_t  *q) {
    int t;
    
    t = *p;
    *p = *q;
    *q = t;
}

// Sort array in ascending order
// Prepare readings for median/mode calculation
void sort(uint16_t a[], size_t n) {
    int i, j, temp;
    
    for (i = 0; i < n - 1; i++) {
        for (j = 0; j < n - i - 1; j++) {
            if (a[j] < a[j + 1])
                swap(&a[j], &a[j + 1]);
        }
    }
}

// Calculate mean of first N readings
uint16_t mean(uint16_t readings_arr[], size_t n, unsigned int sensor_numberOfReadings){
    uint16_t readings_sum = 0;
    for (int i=0; i<sensor_numberOfReadings; i++){
        readings_sum = readings_sum + readings_arr[i];
    }
    return readings_sum/sensor_numberOfReadings;
}

// Calculate median of first N readings
// Assumes readings_arr is already sorted
uint16_t median(uint16_t readings_arr[], size_t n, unsigned int sensor_numberOfReadings){
    if (sensor_numberOfReadings%2 != 0){
        return readings_arr[(sensor_numberOfReadings + 1) / 2 - 1];
    }
    else {
        return (readings_arr[sensor_numberOfReadings/2 -1]+ readings_arr[sensor_numberOfReadings/2])/2;
    }
}

// Returns mode (most frequent value) of first N readings in array (array must be sorted)
uint16_t mode(uint16_t readings_arr[], size_t n, unsigned int sensor_numberOfReadings){
    int counter = 1;
    int max = 0;
    uint16_t mode_ = readings_arr[0];
    for (int i = 0; i < sensor_numberOfReadings - 1; i++){
        if ( readings_arr[i] == readings_arr[i+1] ){
            counter++;
            if ( counter > max ){
                max = counter;
                mode_ = readings_arr[i];
            }
        } else
            counter = 1;          // reset counter.
    }
    return mode_;
}