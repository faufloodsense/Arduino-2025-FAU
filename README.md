# Ultrasonic Sensor & Wi-Fi Reporting Module

This section of the project handles water level measurement using an MaxBotix HRXL-MaxSonar ultrasonic sensor, processes the readings with configurable filtering (mean, median, mode), and reports results to a remote API via Wi-Fi.

## Features

- **Sensor Support:** MaxBotix HRXL-MaxSonar ultrasonic sensor
- **Configurable Filtering:** Choose mean, median, or mode for noise reduction
- **Modular Codebase:** Sensor logic and filtering are separated for clarity and maintainability

## File Overview

- `main.ino` — Main application loop; initializes hardware, takes measurements, and sends data
- `sensor.h/cpp` — Sensor reading and filtering logic
- `functions.h/cpp` — Helper functions for mean, median, and mode calculations
- `sensorcfg.h` — Pin assignments, sensor modes, and configuration variables

## How It Works

1. **Setup:** Initializes serial communication and sensor pins.
2. **Measurement:** Takes multiple readings, applies selected filtering mode.
4. **Loop:** Waits for the next measurement cycle.

## Customization

- Change the filtering mode (`MODE_MEAN`, `MODE_MEDIAN`, `MODE_MODE`) in `sensorcfg.h` or in main loop.
- Adjust the number of readings and sampling rate for environment.

## Getting Started

1. Connect MaxBotix sensor to the specified pins.
2. Upload the code to board using the Arduino IDE or VS Code with the Arduino extension.
3. Open the Serial Monitor to view debug output.

## Troubleshooting

- If sensor readings are erratic, try increasing the number of samples or adjusting the filtering mode.
