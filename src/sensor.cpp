#include "functions.h"
#include "sensor.h"
#include "sensorcfg.h"

// Array to store sensor readings
uint16_t readings_arr[30] = {0};

// Calculate the number of elements in readings_arr
size_t n = *(&readings_arr + 1) - readings_arr;

// Global variables to store sensor configuration
unsigned int sensorMode;
unsigned int sensor_sampling_rate;
unsigned int sensor_numberOfReadings;

// Initializes the sensor with user-defined parameters
void setup_sensor(unsigned int mode=2, unsigned int sampling_rate=250 , unsigned int numberOfReadings=7) {
  Serial.println("Setting up Sensor .... ");
  // Power on external voltage supply
  pinMode(Vext, OUTPUT);
  digitalWrite(Vext, HIGH); 
  // Start serial communication with the sensor
  pinMode(triggerPin, OUTPUT);
  digitalWrite(triggerPin, LOW);
  // Store and display sensor configuration
  Serial1.begin(9600);
  Serial.println("Sensor Settings:");
  sensorMode = mode;
  Serial.print("    Sensor mode: ");
  Serial.println(sensorMode);
  sensor_sampling_rate = sampling_rate;
  Serial.print("    Sensor sampling rate: ");
  Serial.println(sensor_sampling_rate);
  sensor_numberOfReadings = numberOfReadings;
  Serial.print("    Number of readings per measurement: ");
  Serial.println(sensor_numberOfReadings);
}
// Performs a single sensor read and returns the distance in millimeters
uint16_t sensor_singleread(void) {
  int distance = 0;
  char serialbuffer[4]; // Buffer to hold 4-digit distance reading
  int index = 0;
  char rc;
  Serial1.flush(); // Clear serial buffer
  digitalWrite(triggerPin, HIGH); // Trigger the sensor with a short pulse
  delayMicroseconds(20); 
  digitalWrite(triggerPin, LOW);
  delay(150); // Wait for sensor to respond
  boolean newData = false;
  while (newData == false) {
    if (Serial1.available()>0)
    {
      char rc = Serial1.read();
      // Look for start character 'R' indicating a reading
      if (rc == 'R')
      {
        while (index < 4)
        {
          if (Serial1.available())
          {
            serialbuffer[index] = Serial1.read(); // Read 4 digits
            index++;
          }
        }
      }
      // Convert ASCII digits to integer distance
      distance = (serialbuffer[0] - '0') * 1000 + (serialbuffer[1] - '0') * 100 + (serialbuffer[2] - '0') * 10 + (serialbuffer[3] - '0');
      // Validate distance
      if (distance>=0){
        newData = true;
      } 
    }
  }
  // Print the distance if valid
  if (newData) {
    Serial.print("distance: "); Serial.print(distance); Serial.println(" mm"); 
  } 
  return distance;
}

// Reads multiple sensor values and processes them based on the selected mode
uint16_t read_sensor_using_modes(unsigned int sensorMode, unsigned int sensor_sampling_rate = 20, unsigned int sensor_numberOfReadings = 5)
{
  uint16_t distance = 0;
  // Temporarily disable external power to reset sensor
  digitalWrite(Vext, LOW);
  // Dummy read to stabilize sensor
  sensor_singleread();
  // Collect multiple readings
  for (int i = 0; i < sensor_numberOfReadings + 1; i++) {
    if (i>0){
      readings_arr[i] = sensor_singleread();
    }
    delay(sensor_sampling_rate); // Wait between samples
  }
  // Re-enable external power
  digitalWrite(Vext, HIGH);
  // Sort readings for statistical processing
  sort(readings_arr, n);
  // Choose processing method based on mode
  switch (sensorMode) {
    case 1:
      // Mode 1: Use mean 
      distance = mean(readings_arr, n, sensor_numberOfReadings);
      break;
    case 2:
      // Mode 2: Use median value
      distance = median(readings_arr, n, sensor_numberOfReadings);
      break;
    case 3:
      // Mode 3: Use mode
      distance = mode(readings_arr, n, sensor_numberOfReadings);
      break;
    default:
      // Fallback: Single read
      distance = sensor_singleread();
      break;
  }
  // Clear readings array for next use
  for (int i = 0; i < n; i++) {
    readings_arr[i] = 0;
  }
  return distance;
}