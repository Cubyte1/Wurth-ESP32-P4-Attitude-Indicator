# JC4880P443C Aircraft Attitude Indicator

PlatformIO project for the **Guition JC4880P443C / JC4880P443 series** ESP32-P4 display board.

## Board assumptions

- ESP32-P4
- 480 x 800 portrait display
- ST7701 MIPI display driver
- GT911 touch controller
- Touch I2C: ESP-IDF `I2C_NUM_1` on GPIO7/GPIO8
- WSEN-ISDS IMU connected to the same I2C bus unless you move it in code

## Important I2C rule

This build intentionally does **not** call `Wire.begin()`. The JC4880P443C touch/display stack uses the ESP-IDF I2C master bus. Arduino `Wire` conflicts with the GT911 bus on this board.

The setup sequence is:

1. Create/reuse ESP-IDF I2C1 on GPIO7/GPIO8
2. Initialise ST7701 LCD
3. Initialise GT911 touch using the original modified touch driver
4. Attach WSEN-ISDS IMU to the same ESP-IDF I2C bus
5. Start LVGL and attitude display

## Serial commands

Open monitor at 115200 baud.

- `z` = quick zero
- `c` = full calibration wizard
- `r` = erase calibration

## Touch zones

- Bottom-left = quick zero
- Bottom-right = full calibration

## Build

```bash
pio run -t clean
pio run -t upload
pio device monitor -b 115200
```

## Notes

Yaw is integrated from gyro only and will drift without a magnetometer or external heading source.


## Turn rate display

Yaw/heading has been replaced with an aircraft-style turn-rate display derived from the calibrated gyro Z axis. The lower scale shows ±3°/s standard-rate turn marks and ±6°/s full scale.

## Turn-rate update

This version widens the turn-rate indicator scale to ±12 deg/s so the pointer is less sensitive. The ±3 deg/s marks remain as standard-rate turn references.

Calibration screen changes:
- ZERO LEVEL + TURN: zeros pitch/roll level and gyro turn-rate bias.
- ZERO TURN RATE: zeros only the gyro Z turn-rate bias while keeping existing pitch/roll calibration.

Serial command added:
- t = zero turn rate only

Font fix:
- Replaced unavailable lv_font_montserrat_18 with lv_font_montserrat_16.
