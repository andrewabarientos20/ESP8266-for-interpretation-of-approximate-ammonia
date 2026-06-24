# ESP8266 Pond Monitor

Firmware for an ESP8266 (ESP-12E / NodeMCU) that reads a [Seachem Ammonia Alert](https://www.seachem.com/ammonia-alert.php) test card with a TCS3200 color sensor, classifies the color into one of four ammonia zones, and reports readings through a built-in web UI and optional PHP backend.

Part of a smart prawn pond monitoring setup (pond ID must match the ESP32 backend).

## What it does

- Samples R/G/B/C channels from the TCS3200 and maps the result to Seachem chart zones: **safe**, **alert**, **alarm**, and **toxic**
- Serves a calibration and live-monitoring web UI over Wi-Fi
- After enough stable zone classifications, latches the reading and POSTs ammonia data to a configured backend URL
- Stores black/white and zone calibration in EEPROM

**Note:** Reported ppm values are approximate labels tied to Seachem color bands, not lab-grade ammonia measurements. See `CALIBRATION.txt` for details.

## Hardware

| TCS3200 pin | NodeMCU label | GPIO |
|-------------|---------------|------|
| OUT         | D5            | 14   |
| S0          | D1            | 5    |
| S1          | D2            | 4    |
| S2          | D6            | 12   |
| S3          | D7            | 13   |

Mount the sensor ~13 mm from the Ammonia Alert card, parallel to the sensor face.

## Setup

1. Install [PlatformIO](https://platformio.org/) and open this project.
2. Create `include/wifi_secrets.h` with your Wi-Fi credentials:
   ```cpp
   #pragma once
   #define WIFI_SSID "your-ssid"
   #define WIFI_PASS "your-password"
   ```
3. Copy `include/backend_config.example.h` to `include/backend_config.h` and set your backend URL and pond name.
4. Build and upload:
   ```bash
   pio run -t upload
   ```
5. Open the serial monitor at **115200** baud for status and the device IP.

## Operating modes

Configured in `platformio.ini` via `POND_MONITOR_SENSOR_TEST_AP`:

| Value | Mode |
|-------|------|
| `1` | **Sensor test** — SoftAP `PondMonitor-Test` at `http://192.168.4.1` (no home router) |
| `0` | **Home Wi-Fi** — connects using `wifi_secrets.h` and `backend_config.h` |

Other useful build flags: `POND_LATCH_SAMPLE_COUNT` (samples before latching/POST), `POND_MONITOR_SKIP_BOOT_AMMONIA_SYNC`.

## Calibration

Calibrate black/white offsets first, then capture zones Z0–Z3 against the Seachem reference ring. Use the web UI or `POST /api/calibrate/zone/0` … `/zone/3`. Full steps are in `CALIBRATION.txt`.

## Project layout

```
src/main.cpp          Application (Wi-Fi, web server, sampling, backend sync)
include/tcs3200.h     TCS3200 driver
include/backend_config.example.h   Backend URL template
platformio.ini        Board and build flags
CALIBRATION.txt       Calibration reference and zone colors
```
