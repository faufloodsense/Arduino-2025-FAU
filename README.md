# Ultrasonic Sensor & Wi-Fi Reporting Module

This section of the project handles water level measurement using an HC-SR04 ultrasonic sensor, processes the readings with configurable filtering (mean, median, mode), and reports results to a remote API via Wi-Fi.

## Features

- **Sensor Support:** HC-SR04 ultrasonic sensor
- **Configurable Filtering:** Choose mean, median, or mode for noise reduction
- **Wi-Fi Connectivity:** Connects to Wi-Fi network using credentials in `config.h`
- **Cloud Reporting:** Sends sensor data as JSON to a specified API endpoint
- **Modular Codebase:** Sensor logic, filtering, and Wi-Fi functions are separated for clarity and maintainability

## File Overview

- `main.ino` — Main application loop; initializes hardware, takes measurements, and sends data
- `sensor.h/cpp` — Sensor reading and filtering logic
- `functions.h/cpp` — Helper functions for mean, median, and mode calculations
- `sensorcfg.h` — Pin assignments, sensor modes, and configuration variables
- `wifi_client.h/cpp` — Wi-Fi connection and HTTP POST logic
- `config.h` — Wi-Fi credentials and API endpoint configuration

## How It Works

1. **Setup:** Initializes serial communication, Wi-Fi, and sensor pins.
2. **Measurement:** Takes multiple readings, applies selected filtering mode.
3. **Reporting:** Formats the result as JSON and sends it to the API endpoint.
4. **Loop:** Waits for the next measurement cycle.

## Configuration

Edit `config.h` to set Wi-Fi credentials and API endpoint:
```cpp
#define WIFI_SSID "YourSSID"
#define WIFI_PASS "YourPass"
#define API_URL "http://your-server.com/readings"
#define SAMPLE_INTERVAL 60000  // ms between measurements
```

## Customization

- Change the filtering mode (`MODE_MEAN`, `MODE_MEDIAN`, `MODE_MODE`) in `sensorcfg.h` or in your main loop.
- Adjust the number of readings and sampling rate for environment.

## Getting Started

1. Connect HC-SR04 sensor to the specified pins.
2. Update `config.h` with Wi-Fi and API details.
3. Upload the code to your board using the Arduino IDE or VS Code with the Arduino extension.
4. Open the Serial Monitor to view debug output.

## Troubleshooting

- If Wi-Fi does not connect, check your credentials and ensure your board supports Wi-Fi.
- If sensor readings are erratic, try increasing the number of samples or adjusting the filtering mode.