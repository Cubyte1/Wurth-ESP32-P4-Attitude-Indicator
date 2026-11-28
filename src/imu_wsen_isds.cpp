#include "imu_wsen_isds.h"
#include "esp_err.h"

// WSEN-ISDS is register-compatible with ST's LSM6/ISM330 style 6-axis IMUs.
// The code accepts common WHO_AM_I values used by these parts and configures
// accel ±4 g and gyro ±500 dps at 104 Hz.
static constexpr uint8_t REG_WHO_AM_I = 0x0F;
static constexpr uint8_t REG_CTRL1_XL = 0x10;
static constexpr uint8_t REG_CTRL2_G  = 0x11;
static constexpr uint8_t REG_CTRL3_C  = 0x12;
static constexpr uint8_t REG_OUTX_L_G = 0x22;

// FeatherWing WSEN-ITDS accelerometer fallback. This gives pitch/roll from
// acceleration only if the 6-axis ISDS is not fitted. Turn rate will be zero.
static constexpr uint8_t ITDS_ADDR0 = 0x18;
static constexpr uint8_t ITDS_ADDR1 = 0x19;
static constexpr uint8_t ITDS_WHO_AM_I = 0x0F;
static constexpr uint8_t ITDS_WHO_VALUE = 0x44;
static constexpr uint8_t ITDS_CTRL1 = 0x20;
static constexpr uint8_t ITDS_CTRL6 = 0x25;
static constexpr uint8_t ITDS_OUT_X_L = 0x28;

bool WsenIsdsImu::attachDevice(uint8_t addr) {
  if (_dev != nullptr) {
    i2c_master_bus_rm_device(_dev);
    _dev = nullptr;
  }

  i2c_device_config_t dev_cfg = {};
  dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
  dev_cfg.device_address = addr;
  dev_cfg.scl_speed_hz = 400000;

  esp_err_t err = i2c_master_bus_add_device(_bus, &dev_cfg, &_dev);
  if (err != ESP_OK) {
    Serial.printf("WSEN-ISDS: add I2C device 0x%02X failed: %s\n", addr, esp_err_to_name(err));
    _dev = nullptr;
    return false;
  }
  _addr = addr;
  return true;
}

bool WsenIsdsImu::begin(i2c_master_bus_handle_t bus, uint8_t addrPrimary, uint8_t addrSecondary) {
  _bus = bus;
  if (_bus == nullptr) {
    Serial.println("WSEN-ISDS: I2C bus handle is NULL");
    return false;
  }

  _accelOnlyFallback = false;
  uint8_t candidates[2] = {addrPrimary, addrSecondary};
  for (uint8_t a : candidates) {
    if (!attachDevice(a)) continue;

    uint8_t id = 0;
    if (readReg(REG_WHO_AM_I, id)) {
      _who = id;
      // Be permissive; clone/variant IDs differ. A stuck bus usually reads 0x00/0xFF.
      if (id != 0x00 && id != 0xFF) {
        writeReg(REG_CTRL3_C, 0x44); // BDU=1, IF_INC=1
        delay(5);
        writeReg(REG_CTRL1_XL, 0x4A); // 104 Hz, ±4 g
        writeReg(REG_CTRL2_G,  0x48); // 104 Hz, ±500 dps
        delay(20);
        return true;
      }
    }
  }

  if (_dev != nullptr) {
    i2c_master_bus_rm_device(_dev);
    _dev = nullptr;
  }
  _addr = 0;
  _who = 0;

  // If the external 6-axis IMU is not present, try the Sensor FeatherWing
  // WSEN-ITDS accelerometer. This keeps the original ESP-IDF I2C bus and gives
  // usable static pitch/roll, but no gyro/turn-rate information.
  return beginItdsFallback();
}

bool WsenIsdsImu::beginItdsFallback() {
  uint8_t candidates[2] = {ITDS_ADDR0, ITDS_ADDR1};
  for (uint8_t a : candidates) {
    if (!attachDevice(a)) continue;
    uint8_t id = 0;
    if (readReg(ITDS_WHO_AM_I, id) && id == ITDS_WHO_VALUE) {
      _who = id;
      _accelOnlyFallback = true;
      writeReg(ITDS_CTRL1, 0x70); // ODR high enough for display, high-performance mode
      writeReg(ITDS_CTRL6, 0x00); // +/-2g default scale
      delay(20);
      Serial.printf("WSEN-ITDS: accelerometer fallback active at 0x%02X WHO=0x%02X\n", _addr, _who);
      return true;
    }
  }
  if (_dev != nullptr) {
    i2c_master_bus_rm_device(_dev);
    _dev = nullptr;
  }
  _addr = 0;
  _who = 0;
  _accelOnlyFallback = false;
  return false;
}

bool WsenIsdsImu::read(ImuSample &out) {
  if (_accelOnlyFallback) {
    uint8_t b[6];
    if (!readRegs(ITDS_OUT_X_L, b, sizeof(b))) { out.valid = false; return false; }
    int16_t ax = (int16_t)((b[1] << 8) | b[0]);
    int16_t ay = (int16_t)((b[3] << 8) | b[2]);
    int16_t az = (int16_t)((b[5] << 8) | b[4]);
    out.ax_g = ax * 0.000061f;
    out.ay_g = ay * 0.000061f;
    out.az_g = az * 0.000061f;
    out.gx_dps = 0.0f;
    out.gy_dps = 0.0f;
    out.gz_dps = 0.0f;
    out.valid = true;
    return true;
  }

  uint8_t b[12];
  if (!readRegs(REG_OUTX_L_G, b, sizeof(b))) {
    out.valid = false;
    return false;
  }

  int16_t gx = (int16_t)((b[1] << 8) | b[0]);
  int16_t gy = (int16_t)((b[3] << 8) | b[2]);
  int16_t gz = (int16_t)((b[5] << 8) | b[4]);
  int16_t ax = (int16_t)((b[7] << 8) | b[6]);
  int16_t ay = (int16_t)((b[9] << 8) | b[8]);
  int16_t az = (int16_t)((b[11] << 8) | b[10]);

  out.ax_g = ax * 0.000122f;  // ±4 g
  out.ay_g = ay * 0.000122f;
  out.az_g = az * 0.000122f;
  out.gx_dps = gx * 0.01750f; // ±500 dps
  out.gy_dps = gy * 0.01750f;
  out.gz_dps = gz * 0.01750f;
  out.valid = true;
  return true;
}

bool WsenIsdsImu::writeReg(uint8_t reg, uint8_t val) {
  if (_dev == nullptr) return false;
  uint8_t tx[2] = {reg, val};
  return i2c_master_transmit(_dev, tx, sizeof(tx), 100) == ESP_OK;
}

bool WsenIsdsImu::readReg(uint8_t reg, uint8_t &val) {
  return readRegs(reg, &val, 1);
}

bool WsenIsdsImu::readRegs(uint8_t reg, uint8_t *buf, size_t len) {
  if (_dev == nullptr) return false;
  return i2c_master_transmit_receive(_dev, &reg, 1, buf, len, 100) == ESP_OK;
}
