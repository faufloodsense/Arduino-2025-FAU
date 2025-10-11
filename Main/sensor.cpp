#include "sensor.h"          
#include "sensorcfg.h"       
#include "advanced_filter.h" 

// Initializes the sensor system.
// Delegates setup to the advanced filter module, which powers the sensor,
// starts Serial1, and begins calibration.
void setup_sensor(unsigned int mode, unsigned int sampling_rate, unsigned int numberOfReadings) {
    Serial.println("Setting up sensor with advanced filtering...");
    setupAdvancedFilter();  // Handles sensor power and calibration logic
}

// Returns a filtered sensor reading in millimeters.
// If the reading is rejected by the filter (e.g. during calibration or threshold exceeded),
// returns 0 to indicate no valid measurement.
uint16_t read_sensor_using_modes(unsigned int mode, unsigned int sampling_rate, unsigned int numberOfReadings) {
    uint16_t distance_mm;
    bool accepted = getFilteredReading(distance_mm);
    return accepted ? distance_mm : 0;
}

