#include "shared_i2c.h"
#include <Arduino.h>

static i2c_master_bus_handle_t s_i2c_bus = nullptr;

esp_err_t shared_i2c_init() {
  if (s_i2c_bus != nullptr) return ESP_OK;

  // If the original BSP, EEPROM code, or a previous init has already created
  // bus 1, reuse it. Never create an Arduino Wire bus on these pins.
  esp_err_t get_err = i2c_master_get_bus_handle(I2C_NUM_1, &s_i2c_bus);
  if (get_err == ESP_OK && s_i2c_bus != nullptr) {
    Serial.printf("JC4880P443C I2C1: using existing ESP-IDF bus on SDA=%d SCL=%d\n", TP_I2C_SDA, TP_I2C_SCL);
    return ESP_OK;
  }

  i2c_master_bus_config_t bus_cfg = {};
  bus_cfg.i2c_port = I2C_NUM_1;
  bus_cfg.sda_io_num = (gpio_num_t)TP_I2C_SDA;
  bus_cfg.scl_io_num = (gpio_num_t)TP_I2C_SCL;
  bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
  bus_cfg.glitch_ignore_cnt = 7;
  bus_cfg.intr_priority = 0;
  bus_cfg.trans_queue_depth = 0;
  bus_cfg.flags.enable_internal_pullup = 1;

  esp_err_t err = i2c_new_master_bus(&bus_cfg, &s_i2c_bus);
  if (err == ESP_ERR_INVALID_STATE) {
    // Bus was created between the first check and new_master_bus.
    err = i2c_master_get_bus_handle(I2C_NUM_1, &s_i2c_bus);
  }

  if (err == ESP_OK && s_i2c_bus != nullptr) {
    Serial.printf("JC4880P443C I2C1: created ESP-IDF bus on SDA=%d SCL=%d\n", TP_I2C_SDA, TP_I2C_SCL);
  } else {
    Serial.printf("I2C1: ESP-IDF bus init failed: %s\n", esp_err_to_name(err));
  }
  return err;
}

i2c_master_bus_handle_t shared_i2c_get() {
  return s_i2c_bus;
}

void shared_i2c_print_scan() {
  if (s_i2c_bus == nullptr) {
    Serial.println("I2C1 scan: no bus handle");
    return;
  }

  Serial.println("I2C1 scan start");
  bool any = false;
  for (uint8_t addr = 0x08; addr < 0x78; ++addr) {
    i2c_device_config_t dev_cfg = {};
    dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dev_cfg.device_address = addr;
    dev_cfg.scl_speed_hz = 100000;

    i2c_master_dev_handle_t dev = nullptr;
    if (i2c_master_bus_add_device(s_i2c_bus, &dev_cfg, &dev) != ESP_OK) continue;

    esp_err_t probe = i2c_master_probe(s_i2c_bus, addr, 30);
    if (probe == ESP_OK) {
      Serial.printf("I2C1 found 0x%02X\n", addr);
      any = true;
    }
    i2c_master_bus_rm_device(dev);
  }
  if (!any) Serial.println("I2C1 scan: no devices found");
  Serial.println("I2C1 scan done");
}
