#include "sensor.h"
#include "sensorcfg.h"
#include "functions.h"
#include <NewPing.h>

// Buffer for storing sensor readings
uint16_t readings_arr[30] = {0};
size_t n = sizeof(readings_arr) / sizeof(readings_arr[0]);

// Default sensor configuration
unsigned int sensorMode = MODE_MEDIAN;          // Filtering mode
unsigned int sensor_sampling_rate = 150;        // ms between samples
unsigned int sensor_numberOfReadings = 7;       // samples per measurement

// HC-SR04 ultrasonic sensor object
NewPing sonar(TRIGGER_PIN, ECHO_PIN, MAX_DISTANCE_CM);

// Initializes sensor
void setup_sensor() {
  // Nothing fancy for HC-SR04 with NewPing
}

// Returns a single raw distance reading from the sensor
uint16_t read_sensor() {
  return sonar.ping_cm();
}

// Takes multiple readings, applies selected filtering mode, and returns result
uint16_t read_sensor_using_modes(unsigned int mode, unsigned int sampling_rate, unsigned int numberOfReadings) {
  uint16_t distance = 0;

  // Collect multiple samples into readings_arr
  for (int i = 0; i < numberOfReadings; i++) {
    readings_arr[i] = sonar.ping_cm();
    delay(sampling_rate);
  }

  // Sort readings for median/mode calculation
  sort(readings_arr, numberOfReadings);

  // Apply selected filtering mode
  switch (mode) {
    case MODE_MEAN:
      distance = mean(readings_arr, n, numberOfReadings);
      break;
    case MODE_MEDIAN:
      distance = median(readings_arr, n, numberOfReadings);
      break;
    case MODE_MODE:
      distance = mode(readings_arr, n, numberOfReadings);
      break;
    default:
      distance = sonar.ping_cm();
      break;
  }

  // Reset buffer for next measurement
  for (int i = 0; i < n; i++) {
    readings_arr[i] = 0;
  }

  return distance;
}