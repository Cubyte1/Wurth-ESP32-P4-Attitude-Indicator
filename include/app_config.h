#pragma once

// Board-specific build for Guition JC4880P443C / JC4880P443 series.
// 480x800 ST7701 MIPI display, GT911 touch on ESP-IDF I2C1 GPIO7/GPIO8.
// Do not use Arduino Wire on this board I2C bus.

#define IMU_I2C_SDA TP_I2C_SDA
#define IMU_I2C_SCL TP_I2C_SCL
#define IMU_I2C_FREQ 400000

// WSEN-ISDS evaluation board address is 110101xb, normally 0x6A or 0x6B.
#define WSEN_ISDS_ADDR_PRIMARY   0x6A
#define WSEN_ISDS_ADDR_SECONDARY 0x6B

// Optional physical buttons. Leave -1 to use touch zones / serial commands only.
#define BUTTON_ZERO_PIN -1
#define BUTTON_FULL_CAL_PIN -1

#define FRAME_RATE_HZ 10
#define PITCH_PIXELS_PER_DEG 7.0f

// Keep the first build conservative on large 480x800 displays.
#define RENDER_YIELD_EVERY_ROWS 16
#define STARTUP_SPLASH_MS 800

// Set to 1 only while diagnosing I2C. Scanning before GT911 init can disturb
// the touch controller on some boards, so keep it disabled for normal use.
#define ENABLE_I2C_BOOT_SCAN 0
#define COMPLEMENTARY_ALPHA 0.985f

// Serial commands: z = quick zero, c = full calibration wizard, r = reset calibration
#define ENABLE_SERIAL_COMMANDS 1

// Touch is enabled using the original modified GT911 ESP-IDF bus driver.
#define ENABLE_TOUCH_INPUT 1

// Analogue inputs for aircraft pages. Change these GPIOs to match your wiring.
// IMPORTANT for JC4880P443C / New Display:
//   GPIO5 is the LCD reset pin. Do not use it for ADC or the panel can blank/reset.
//   GPIO7/GPIO8 are the ESP-IDF I2C bus for GT911 + FeatherWing sensors.
//   GPIO23 is the LCD backlight.
// The defaults are disabled (-1) so the display remains safe until you choose
// two spare ADC-capable pins on your exact ESP32-S3 module/header.
// Keep external resistor dividers so the ESP32 ADC pin never exceeds 3.3 V.
#ifndef BATTERY_ADC_PIN
#define BATTERY_ADC_PIN -1
#endif
#ifndef TRIM_ADC_PIN
#define TRIM_ADC_PIN -1
#endif
#define BATTERY_FULL_SCALE_VOLTS 18.0f
#define TRIM_FULL_SCALE_VOLTS 12.0f
#define ADC_SAMPLE_PERIOD_MS 250
