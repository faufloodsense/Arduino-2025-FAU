# Ultrasonic Sensor & LoRa Reporting Module

This project measures water levels using a MaxBotix HRXL‑MaxSonar ultrasonic sensor, applies lightweight stability filtering, and transmits validated measurements via LoRa using a CubeCell Board Plus. The current firmware is optimized for low‑power, solar‑powered field deployment

## Features

- **Sensor Support:** MaxBotix HRXL-MaxSonar ultrasonic sensor
- **Simple Real Time Filtering:** Multi‑sample consistency checks and min/max sanity bounds
- **LoRa Transmission:** Sends compact byte‑encoded readings over LoRa at fixed intervals
- **Battery Monitoring** Reports Li‑ion battery voltage each cycle
- **Modular Codebase:** Sensor logic, filtering, LoRa handling, and configuration are cleanly separated

## File Overview

- `main.ino` — Main loop; handles timing, battery checks, sensor polling, filtering, and LoRa transmission
- `sensor.h/cpp` — Sensor interface; reads MaxBotix serial frames and performs basic validation
- `simple_sensor.h/cpp` — Lightweight filtering logic (range checks, stability checks)
- `remot_config.cpp/h` — Optional remote configuration via LoRa downlink
- `sensorcfg.h` — Pin assignments, LoRaWAN keys, timing constants, and hardware configuration

## How It Works

1. **Setup:** Initializes serial ports, sensor power, and LoRa radio
2. **Calibration:** Performs a short warm‑up period for the ultrasonic sensor
3. **Measurement Loop:** 
- Polls the sensor at the configured interval
- Reads multiple samples and applies simple filtering
- Accepts a reading only if it passes stability and sanity checks
- Encodes distance, battery voltage, and an error flag into a compact LoRa payload
- Transmits via LoRaWAN on FPort 2
- Enters deep sleep until the next cycle

## Customization

- Adjust measurement intervals and warm‑up time in sensorcfg.h
- Modify filtering thresholds in simple_sensor.cpp
- Update LoRaWAN region and keys in sensorcfg.h to match your deployment

## Getting Started

1. Connect the MaxBotix sensor to the CubeCell Board Plus using the specified serial and power pins
2. Set LoRaWAN keys in sensorcfg.h
3. Upload the code using Arduino IDE or VS Code with CubeCell support
4. Open the Serial Monitor at 115200 baud to view basic diagnostic output

## Troubleshooting

- If no readings are transmitted:
    Ensure the sensor is outputting valid serial frames
    Verify sensor warm‑up time and wiring
- If readings appear unstable:
    Increase sample count or adjust filtering thresholds
    Check for angled surfaces, obstructions, or environmental noise
- If LoRa transmission fails:
    Verify antenna connection and regional frequency settings
    Confirm device successfully joins the network
- If battery voltage looks incorrect:
    Check ADC scaling constants
    Ensure all grounds (panel, battery, board) are properly tied together


