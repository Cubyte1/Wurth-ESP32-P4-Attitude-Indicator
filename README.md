# ESP32-P4 attitude indicator | Würth sensor demonstrator

Engineering reference for the Guition JC4880P443C integrated touchscreen and Würth motion sensors. This is an educational bench demonstrator, **not a certified flight instrument or suitable for navigation or safety-critical control**.

![Illustrative display reconstruction](docs/attitude-preview.png)

*Illustrative reconstruction from the supplied rendering code; not a hardware screenshot.*

## Features
- WSEN-ISDS six-axis IMU, with automatic WSEN-ITDS accelerometer-only fallback (Sensor FeatherWing).
- Roll, pitch, gyro Z turn-rate indication, complementary filter and persistent calibration.
- ST7701 480 × 800 MIPI display, GT911 touch and LVGL 8.4.0.
- Additional timer, pressure, environmental, battery and trim pages; hardware availability varies.

## Quick start
## Sensor FeatherWing Hardware

<p align="center">
  <a href="https://www.we-online.com/en/components/products/SENSOR_FEATHERWING_SENS">
    <img src="https://raw.githubusercontent.com/WurthElektronik/FeatherWings/main/SensorFeatherWing/docs/assets/SensorFeatherWing.png" width="450" alt="Würth Elektronik Sensor FeatherWing">
  </a>
</p>

**Würth Elektronik Sensor FeatherWing – 2501000201291**

The Sensor FeatherWing combines four sensors connected via a shared I²C interface.

| Sensor | Function |
|---|---|
| WSEN-ITDS | 3-axis accelerometer |
| WSEN-PADS | Absolute pressure |
| WSEN-TIDS | Temperature |
| WSEN-HIDS | Humidity and temperature |

This project uses the WSEN-ITDS accelerometer for its accelerometer-only attitude indication mode.

### Additional resources

- [Official product page](https://www.we-online.com/en/components/products/SENSOR_FEATHERWING_SENS)
- [Würth FeatherWing hardware and software examples](https://github.com/WurthElektronik/FeatherWings)

*Image source: Würth Elektronik official GitHub repository.*

1. Install VS Code and PlatformIO IDE (or PlatformIO Core).
2. Open this folder containing `platformio.ini`.
3. Review [hardware connections](docs/hardware.md) before powering the board.
4. Connect the display board via USB and run:

```sh
pio run -e jc4880p443c
pio run -e jc4880p443c -t upload
pio device monitor -b 115200
```

The Arduino platform is pulled from pioarduino GitHub without a pinned revision in the original configuration. Record the working revision for reproducibility. No new firmware build or hardware validation has been performed during packaging.

## Documentation
- [Hardware and sensor modes](docs/hardware.md)
- [Software architecture and calibration](docs/software.md)
- [Validation and known issues](docs/validation.md)
- [Original project notes](docs/original-project-readme.md) (historical; current code takes precedence)
- [Licensing and third-party notices](NOTICE.md)

## Project layout
`src/` application, IMU, estimator, display and touch drivers; `include/` board and LVGL configuration; `lib/` supplied libraries; `docs/` engineering reference. Generated `.pio` output and local IDE settings are excluded.

## Status
Source supplied by the project owner, repackaged for review. The two sensor modes are present in this single firmware tree; no separate earlier firmware was supplied. Not an official Würth reference design. Review publication permissions before making public.
