#include "sensor.h"
#include "simple_sensor.h"

// Forward to simple_sensor implementation
void setup_sensor(uint8_t mode, uint16_t sampling_rate, uint8_t numberOfReadings) {
    simple_sensor_setup(mode, sampling_rate, numberOfReadings);
}

bool sensor_read_filtered(uint16_t &distance_mm) {
    return simple_sensor_read_filtered(distance_mm);
}

