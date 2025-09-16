#include "functions.h"   // mean/median/mode filtering functions
#include "sensor.h"      // sensor interface
#include "sensorcfg.h"   // sensor pins and configuration

uint16_t readings_arr[30] = {0};                      // Stores multiple sensor readings
size_t n = *(&readings_arr + 1) - readings_arr;      // Number of readings slots

unsigned int sensorMode;                              // Current filtering mode
unsigned int sensor_sampling_rate;                   // Delay between readings in ms
unsigned int sensor_numberOfReadings;                // Number of readings per measurement

void setup_sensor(unsigned int mode = 2, unsigned int sampling_rate = 250, unsigned int numberOfReadings = 7) {
    Serial.println("Setting up Sensor .... ");

    // Power and trigger pins setup
    pinMode(Vext, OUTPUT);
    digitalWrite(Vext, HIGH);      // Turn power OFF initially
    pinMode(triggerPin, OUTPUT);
    digitalWrite(triggerPin, LOW); // Trigger line OFF initially

    // Start secondary serial for MaxBotix sensor
    Serial1.begin(9600);

    // Store configuration
    sensorMode = mode;
    sensor_sampling_rate = sampling_rate;
    sensor_numberOfReadings = numberOfReadings;

    // Print settings for debugging
    Serial.println("Sensor Settings:");
    Serial.print("    Sensor mode: "); Serial.println(sensorMode);
    Serial.print("    Sensor sampling rate: "); Serial.println(sensor_sampling_rate);
    Serial.print("    Number of readings per measurement: "); Serial.println(sensor_numberOfReadings);
}

// Returns distance in centimeters
uint16_t sensor_singleread(void) {
    int distance = 0;
    char serialbuffer[4];  // Buffer for MaxBotix digits
    int index = 0;
    Serial1.flush();

    // Trigger pulse
    digitalWrite(triggerPin, HIGH);
    delayMicroseconds(20);
    digitalWrite(triggerPin, LOW);
    delay(150);

    boolean newData = false;

    // Read serial output until a valid reading is found
    while (!newData) {
        if (Serial1.available() > 0) {
            char rc = Serial1.read();
            if (rc == 'R') {  // MaxBotix reading start
                while (index < 4) {
                    if (Serial1.available()) {
                        serialbuffer[index] = Serial1.read();
                        index++;
                    }
                }
            }

            // Convert ASCII digits to numeric value (mm)
            distance = (serialbuffer[0] - '0') * 1000 +
                       (serialbuffer[1] - '0') * 100 +
                       (serialbuffer[2] - '0') * 10 +
                       (serialbuffer[3] - '0');

            if (distance >= 0) {
                newData = true;
            }
        }
    }
    return distance / 10;  // Return in centimeters
}

// Returns a processed distance according to sensorMode
uint16_t read_sensor_using_modes(unsigned int sensorMode, unsigned int sensor_sampling_rate = 20, unsigned int sensor_numberOfReadings = 5) {
    uint16_t distance = 0;

    // Power on sensor
    digitalWrite(Vext, LOW);

    // Discard first reading (sensor sends initial 'R' code)
    sensor_singleread();

    // Take multiple readings for filtering
    for (int i = 0; i < sensor_numberOfReadings + 1; i++) {
        if (i > 0) {  // Skip first reading
            readings_arr[i] = sensor_singleread();
        }
        delay(sensor_sampling_rate);
    }

    // Power off sensor
    digitalWrite(Vext, HIGH);

    // Sort readings for median/mode calculation
    sort(readings_arr, n);

    // Apply filtering method
    switch (sensorMode) {
        case 1:
            distance = mean(readings_arr, n, sensor_numberOfReadings);
            break;
        case 2:
            distance = median(readings_arr, n, sensor_numberOfReadings);
            break;
        case 3:
            distance = mode(readings_arr, n, sensor_numberOfReadings);
            break;
        default:
            distance = sensor_singleread();  // No filtering
            break;
    }

    // Clear readings array for next measurement
    for (int i = 0; i < n; i++) {
        readings_arr[i] = 0;
    }

    return distance;
}
