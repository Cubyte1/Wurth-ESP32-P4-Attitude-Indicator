#pragma once
#include "driver/i2c_master.h"
#include "pins_config.h"
#include "esp_err.h"

// Shared ESP-IDF I2C bus for the display-board touch/EEPROM pins.
// Important: this project intentionally does not create or use Arduino Wire.
// GT911 and WSEN-ISDS both attach to I2C_NUM_1 on GPIO7/GPIO8.

esp_err_t shared_i2c_init();
i2c_master_bus_handle_t shared_i2c_get();
void shared_i2c_print_scan();
