#pragma once
#include <Arduino.h>
#include "driver/i2c_master.h"

struct ImuSample {
  float ax_g = 0, ay_g = 0, az_g = 0;
  float gx_dps = 0, gy_dps = 0, gz_dps = 0;
  bool valid = false;
};

class WsenIsdsImu {
public:
  // Uses the same ESP-IDF I2C master bus as the original GT911 touch driver.
  bool begin(i2c_master_bus_handle_t bus, uint8_t addrPrimary, uint8_t addrSecondary);
  bool read(ImuSample &out);
  uint8_t address() const { return _addr; }
  uint8_t whoAmI() const { return _who; }
  bool accelOnlyFallback() const { return _accelOnlyFallback; }

private:
  i2c_master_bus_handle_t _bus = nullptr;
  i2c_master_dev_handle_t _dev = nullptr;
  uint8_t _addr = 0;
  uint8_t _who = 0;
  bool _accelOnlyFallback = false;

  bool attachDevice(uint8_t addr);
  bool beginItdsFallback();
  bool writeReg(uint8_t reg, uint8_t val);
  bool readReg(uint8_t reg, uint8_t &val);
  bool readRegs(uint8_t reg, uint8_t *buf, size_t len);
};
