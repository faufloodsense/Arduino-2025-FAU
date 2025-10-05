# Ultrasonic Sensor & LoRa Reporting Module

This project measures water levels using a MaxBotix HRXL-MaxSonar ultrasonic sensor, filters the readings using a real-time calibration and z-score-based thresholding system, and transmits valid measurements via LoRa using a CubeCell Board Plus. Logged data is also stored in EEPROM for later retrieval.

## Features

- **Sensor Support:** MaxBotix HRXL-MaxSonar ultrasonic sensor
- **Real Time Filtering:** Calibration, baseline rejection, and z-score validation
- **- LoRa Transmission:** Sends JSON-formatted readings over LoRa at filtered intervals
- **EEPROM Logging** Stores accepted readings with USB connection status (for troubleshooting)
- **Modular Codebase:** Sensor logic, filtering, and transmission are cleanly separate

## File Overview

- `main.ino` — Main loop; handles timing, battery checks, sensor polling, logging, and LoRa transmission
- `sensor.h/cpp` — Abstracted sensor interface; wraps filtering logic and exposes clean API
- `advanced_filter.h/cpp` — Real-time calibration and filtering logic with diagnostic output
- `sensorcfg.h` — Pin assignments and hardware configuratio

## How It Works

1. **Setup:** Initializes serial ports, EEPROM, sensor power, and LoRa radio
2. **Calibration:** Collects baseline readings for 10 seconds, filters outliers, and computes a stable reference 
3. **Measurement Loop:** 
- Polls sensor every 100 ms
- Accepts readings only every 3000 ms if they pass baseline and z-score checks
- Logs accepted readings to EEPROM and transmits over LoRa
- Prints battery voltage every 3000 ms
- Responds to serial commands (e.g. "dump" to view logs, "mode" to toggle diagnostic mode)

## Customization

- Adjust SAMPLE_INTERVAL and RUN_PERIOD_MS in main.ino and advanced_filter.cpp to control polling and filtering cadence
- Modify LENIENCY_MM or Z_CAL_POS_MAX in advanced_filter.cpp to tune rejection sensitivity
- Update LoRaWAN region and keys in main.ino to match your deployment

## Getting Started

1. Connect the MaxBotix sensor to the CubeCell Board Plus using the specified serial and power pins
2. Upload the code using Arduino IDE or VS Code with CubeCell support
3. Open the Serial Monitor at 115200 baud to view calibration and diagnostic output
4. Type "dump" in the Serial Monitor to view stored readings (when not connected via USB)

## Troubleshooting

- If no readings are transmitted, ensure the sensor is outputting valid serial frames and calibration completes successfully
- If readings are rejected too often, reduce LENIENCY_MM or increase CAL_MIN_KEEP
- If LoRa transmission fails, verify antenna connection and regional frequency settings
- If EEPROM logs appear corrupted, check for power interruptions or excessive write cycles


