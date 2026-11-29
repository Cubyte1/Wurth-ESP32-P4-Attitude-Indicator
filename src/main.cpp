#pragma GCC push_options
#pragma GCC optimize("O3")

#include <Arduino.h>
#include <esp_system.h>
#include <Preferences.h>
#include <cstring>
#include <math.h>
#include "lvgl.h"
#include "driver/i2c_master.h"
#include "shared_i2c.h"
#include "pins_config.h"
#include "app_config.h"
#include "lcd/st7701_lcd.h"
#include "touch/gt911_touch.h"
#include "imu_wsen_isds.h"
#include "attitude.h"

bsp_lcd_handles_t lcd_panels;
st7701_lcd lcd(LCD_RST);
#if ENABLE_TOUCH_INPUT
gt911_touch touch(TP_I2C_SDA, TP_I2C_SCL, TP_RST, TP_INT);
#endif

static lv_disp_draw_buf_t draw_buf;
static lv_color_t *lv_buf0 = nullptr;
static lv_color_t *lv_buf1 = nullptr;
static lv_obj_t *canvas = nullptr;
static lv_color_t *canvas_buf = nullptr;
static lv_obj_t *statusLabel = nullptr;

static WsenIsdsImu imu;
static AttitudeEstimator attitude;
static uint32_t lastUpdateUs = 0;
static uint32_t lastDrawMs = 0;
static bool firstFrameDrawn = false;
static String statusText = "Starting";
static bool imuOk = false;

enum ScreenMode {
  SCREEN_BOOT,
  SCREEN_ATTITUDE,
  SCREEN_CALIBRATION,
  SCREEN_TIMERS,
  SCREEN_PRESSURE,
  SCREEN_DIFF_PRESSURE,
  SCREEN_ENV,
  SCREEN_BATTERY,
  SCREEN_TRIM
};
static ScreenMode screenMode = SCREEN_BOOT;
static uint16_t touchStartX = 0, touchStartY = 0;
static uint16_t touchLastX = 0, touchLastY = 0;
static uint32_t touchStartMs = 0;
static bool touchWasDown = false;
static uint32_t lastTouchPrintMs = 0;
static uint32_t calButtonWindowStartMs = 0;
static bool navButtonsArmed = true;
static uint32_t navReleaseStartMs = 0;
static constexpr uint32_t NAV_RELEASE_DEBOUNCE_MS = 180;

static constexpr int SIDE_BTN_X = LCD_H_RES - 104;
static constexpr int SIDE_BTN_W = 90;
static constexpr int SIDE_BTN_H = 48;
static constexpr int SIDE_BTN_TOP_Y = 14;
static constexpr int SIDE_BTN_STEP_Y = 56;

static constexpr int CAL_BTN_X = SIDE_BTN_X;
static constexpr int CAL_BTN_Y = SIDE_BTN_TOP_Y;
static constexpr int CAL_BTN_W = SIDE_BTN_W;
static constexpr int CAL_BTN_H = SIDE_BTN_H;
static constexpr uint32_t CAL_BUTTON_VISIBLE_MS = 10000;

static inline bool calButtonVisibleNow() {
  return (millis() - calButtonWindowStartMs) < CAL_BUTTON_VISIBLE_MS;
}

static inline int shiftedSideButtonY(int index, bool calVisible) {
  // When CAL disappears, shift all navigation buttons up into its space.
  return SIDE_BTN_TOP_Y + (calVisible ? (index + 1) : index) * SIDE_BTN_STEP_Y;
}

static inline bool inRect(uint16_t x, uint16_t y, int rx, int ry, int rw, int rh) {
  return x >= rx && x <= (rx + rw) && y >= ry && y <= (ry + rh);
}
static constexpr int RETURN_BTN_X = 40;
static constexpr int RETURN_BTN_Y = LCD_V_RES - 140;
static constexpr int RETURN_BTN_W = LCD_H_RES - 80;
static constexpr int RETURN_BTN_H = 86;

enum CalMode { CAL_NONE, CAL_FULL_LEVEL, CAL_FULL_UP, CAL_FULL_DOWN, CAL_FULL_RIGHT, CAL_FULL_LEFT };
static CalMode calMode = CAL_NONE;
static Vec3 cLevel, cUp, cDown, cRight, cLeft, cGyro;

static const char *calModeText() {
  switch (calMode) {
    case CAL_FULL_LEVEL: return "STEP 1/5: HOLD LEVEL";
    case CAL_FULL_UP: return "STEP 2/5: PITCH NOSE UP 30-45";
    case CAL_FULL_DOWN: return "STEP 3/5: PITCH NOSE DOWN 30-45";
    case CAL_FULL_RIGHT: return "STEP 4/5: ROLL RIGHT 30-45";
    case CAL_FULL_LEFT: return "STEP 5/5: ROLL LEFT 30-45";
    default: return "";
  }
}

static bool lvgl_port_flush_dpi_panel_ready_callback(esp_lcd_panel_handle_t, esp_lcd_dpi_panel_event_data_t *, void *user_ctx) {
  lv_disp_drv_t *disp_drv = (lv_disp_drv_t *)user_ctx;
  lv_disp_flush_ready(disp_drv);
  return false;
}

void my_disp_flush(lv_disp_drv_t *, const lv_area_t *area, lv_color_t *color_p) {
  lcd.lcd_draw_bitmap(area->x1, area->y1, area->x2 + 1, area->y2 + 1, &color_p->full);
}

void my_touchpad_read(lv_indev_drv_t *, lv_indev_data_t *data) {
  uint16_t x, y;
#if ENABLE_TOUCH_INPUT
  bool touched = touch.getTouch(&x, &y);
  data->state = touched ? LV_INDEV_STATE_PR : LV_INDEV_STATE_REL;
  if (touched) { data->point.x = x; data->point.y = y; }
#else
  data->state = LV_INDEV_STATE_REL;
#endif
}

static uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) { return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3); }
static lv_color_t c565(uint16_t c) { lv_color_t x; x.full = c; return x; }
static constexpr uint16_t SKY = ((70 & 0xF8) << 8) | ((145 & 0xFC) << 3) | (230 >> 3);
static constexpr uint16_t GND = ((145 & 0xF8) << 8) | ((82 & 0xFC) << 3) | (32 >> 3);
static constexpr uint16_t WHITE = 0xFFFF;
static constexpr uint16_t BLACK = 0x0000;
static constexpr uint16_t YELLOW = 0xFFE0;
static constexpr uint16_t RED = 0xF800;
static constexpr uint16_t CYAN = 0x07FF;

static constexpr uint16_t GREEN = 0x07E0;
static constexpr uint16_t DARK = 0x2104;

static constexpr uint16_t ORANGE = 0xFD20;

// Würth Elektronik Sensor FeatherWing / sensor board devices from Common.zip/lib.zip.
// Detection deliberately uses the existing ESP-IDF i2c_master bus only.  No Wire.begin().
static constexpr uint32_t SENSOR_BOOT_SCAN_MS = 15000;
static constexpr uint32_t SENSOR_BOOT_RETRY_MS = 500;
static constexpr uint32_t SENSOR_PROBE_TIMEOUT_MS = 12;

struct BootSensorStatus {
  const char *label;
  const uint8_t *addresses;
  uint8_t addressCount;
  uint8_t whoReg;
  uint8_t expectedWho;
  bool detected;
  uint8_t detectedAddr;
  uint8_t detectedWho;
};

static const uint8_t ITDS_ADDRS[] = {0x18, 0x19};
static const uint8_t TIDS_ADDRS[] = {0x3F, 0x38};
static const uint8_t HIDS_ADDRS[] = {0x5F};
static const uint8_t PADS_ADDRS[] = {0x5C, 0x5D};
static const uint8_t PDUS_ADDRS[] = {0x78};
static const uint8_t ISDS_ADDRS[] = {WSEN_ISDS_ADDR_PRIMARY, WSEN_ISDS_ADDR_SECONDARY};

static BootSensorStatus bootSensors[] = {
  {"WSEN-ISDS attitude IMU", ISDS_ADDRS, 2, 0x0F, 0x6A, false, 0, 0},
  {"WSEN-ITDS accel FeatherWing", ITDS_ADDRS, 2, 0x0F, 0x44, false, 0, 0},
  {"WSEN-PADS pressure", PADS_ADDRS, 2, 0x0F, 0xB3, false, 0, 0},
  {"WSEN-PDUS differential", PDUS_ADDRS, 1, 0xFF, 0x00, false, 0, 0},
  {"WSEN-TIDS temperature", TIDS_ADDRS, 2, 0x01, 0xA0, false, 0, 0},
  {"WSEN-HIDS humidity", HIDS_ADDRS, 1, 0x0F, 0xBC, false, 0, 0},
};
static constexpr size_t BOOT_SENSOR_COUNT = sizeof(bootSensors) / sizeof(bootSensors[0]);

// WSEN-PADS 2511020213301 pressure sensor defaults.
// Sample code normally uses PADS_ADDRESS_I2C_1 = 0x5D; support 0x5C too for SAO low.
static constexpr uint8_t PADS_ADDR_PRIMARY = 0x5C;
static constexpr uint8_t PADS_ADDR_SECONDARY = 0x5D;
static constexpr uint8_t PADS_DEVICE_ID_REG = 0x0F;
static constexpr uint8_t PADS_DEVICE_ID_VALUE = 0xB3;
static constexpr uint8_t PADS_CTRL_1_REG = 0x10;
static constexpr uint8_t PADS_CTRL_2_REG = 0x11;
static constexpr uint8_t PADS_DATA_P_XL_REG = 0x28;
static constexpr uint8_t PADS_DATA_T_L_REG = 0x2B;


class PadsPressureSensor {
public:
  bool begin(i2c_master_bus_handle_t bus) {
    _bus = bus;
    _ok = false;
    _addr = 0;
    _who = 0;
    if (_bus == nullptr) return false;
    if (tryAddress(PADS_ADDR_PRIMARY) || tryAddress(PADS_ADDR_SECONDARY)) {
      configureContinuous1Hz();
      _ok = true;
    }
    return _ok;
  }

  bool ok() const { return _ok; }
  uint8_t address() const { return _addr; }
  uint8_t whoAmI() const { return _who; }

  bool read(float &pressureHpa, float &temperatureC) {
    if (!_ok || _dev == nullptr) return false;
    uint8_t p[3] = {0};
    uint8_t t[2] = {0};
    if (!readRegs(PADS_DATA_P_XL_REG, p, sizeof(p))) return false;
    if (!readRegs(PADS_DATA_T_L_REG, t, sizeof(t))) return false;

    uint32_t rawP = ((uint32_t)p[2] << 16) | ((uint32_t)p[1] << 8) | p[0];
    float pressureKpa = (float)rawP / 40960.0f;
    pressureHpa = pressureKpa * 10.0f;

    int16_t rawT = (int16_t)(((uint16_t)t[1] << 8) | t[0]);
    temperatureC = (float)rawT / 100.0f;
    return true;
  }

private:
  i2c_master_bus_handle_t _bus = nullptr;
  i2c_master_dev_handle_t _dev = nullptr;
  uint8_t _addr = 0;
  uint8_t _who = 0;
  bool _ok = false;

  bool tryAddress(uint8_t addr) {
    if (_dev != nullptr) {
      i2c_master_bus_rm_device(_dev);
      _dev = nullptr;
    }

    if (i2c_master_probe(_bus, addr, 30) != ESP_OK) return false;

    i2c_device_config_t dev_cfg = {};
    dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dev_cfg.device_address = addr;
    dev_cfg.scl_speed_hz = 100000;
    if (i2c_master_bus_add_device(_bus, &dev_cfg, &_dev) != ESP_OK) return false;

    uint8_t id = 0;
    if (!readRegs(PADS_DEVICE_ID_REG, &id, 1) || id != PADS_DEVICE_ID_VALUE) {
      i2c_master_bus_rm_device(_dev);
      _dev = nullptr;
      return false;
    }
    _addr = addr;
    _who = id;
    return true;
  }

  bool readRegs(uint8_t reg, uint8_t *data, size_t len) {
    if (_dev == nullptr) return false;
    return i2c_master_transmit_receive(_dev, &reg, 1, data, len, 60) == ESP_OK;
  }

  bool writeReg(uint8_t reg, uint8_t value) {
    if (_dev == nullptr) return false;
    uint8_t buf[2] = {reg, value};
    return i2c_master_transmit(_dev, buf, sizeof(buf), 60) == ESP_OK;
  }

  void configureContinuous1Hz() {
    // Equivalent to the sample's continuous mode with ODR=1, low-noise, LPF, and auto-increment.
    // CTRL_1: BDU=1, LPF enabled/configured, ODR=1 Hz.
    writeReg(PADS_CTRL_1_REG, 0x1E);
    // CTRL_2: LOW_NOISE=1 and IF_ADD_INC=1.
    writeReg(PADS_CTRL_2_REG, 0x12);
  }
};

// WSEN-PDUS 2513130810101/102, calibrated bidirectional -1 kPa to +1 kPa sensor.
// It is a separate two-port differential sensor; it is not derived from WSEN-PADS.
static constexpr uint8_t PDUS_ADDRESS = 0x78;
static constexpr int32_t PDUS_OUT_MIN = 3277;
static constexpr float PDUS_SENSITIVITY_KPA = 7.63e-5f;
static constexpr float PDUS_MIN_KPA = -1.0f;

class PdusDifferentialSensor {
public:
  bool begin(i2c_master_bus_handle_t bus) {
    _bus = bus;
    _ok = false;
    _addr = 0;
    if (_bus == nullptr) return false;
    _ok = tryAddress(PDUS_ADDRESS);
    return _ok;
  }

  bool read(float &pressurePa) {
    if (!_ok || !_dev) return false;
    // PDUS is a read-only slave-transmitter: no register address is sent.
    // Bytes are pressure MSB/LSB followed by temperature MSB/LSB.
    uint8_t data[4] = {0};
    if (i2c_master_receive(_dev, data, sizeof(data), 60) != ESP_OK) return false;
    const uint16_t raw = ((uint16_t)data[0] << 8) | data[1];
    pressurePa = (((float)raw - PDUS_OUT_MIN) * PDUS_SENSITIVITY_KPA + PDUS_MIN_KPA) * 1000.0f;
    return pressurePa > -1300.0f && pressurePa < 1300.0f;
  }

  uint8_t address() const { return _addr; }

private:
  i2c_master_bus_handle_t _bus = nullptr;
  i2c_master_dev_handle_t _dev = nullptr;
  uint8_t _addr = 0;
  bool _ok = false;

  bool tryAddress(uint8_t addr) {
    if (_dev) {
      i2c_master_bus_rm_device(_dev);
      _dev = nullptr;
    }
    i2c_device_config_t cfg = {};
    cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    cfg.device_address = addr;
    cfg.scl_speed_hz = 100000;
    if (i2c_master_bus_add_device(_bus, &cfg, &_dev) != ESP_OK) return false;
    float testPa = 0.0f;
    _ok = true;
    if (!read(testPa)) {
      _ok = false;
      i2c_master_bus_rm_device(_dev);
      _dev = nullptr;
      return false;
    }
    _addr = addr;
    return true;
  }
};


// FeatherWing environmental sensors: TIDS temperature and HIDS humidity.
static constexpr uint8_t TIDS_ADDR_PRIMARY = 0x3F;
static constexpr uint8_t TIDS_ADDR_SECONDARY = 0x38;
static constexpr uint8_t TIDS_DEVICE_ID_REG = 0x01;
static constexpr uint8_t TIDS_DEVICE_ID_VALUE = 0xA0;
static constexpr uint8_t TIDS_CTRL_REG = 0x04;
static constexpr uint8_t TIDS_STATUS_REG = 0x05;
static constexpr uint8_t TIDS_DATA_T_L_REG = 0x06;
static constexpr uint8_t TIDS_SOFT_RESET_REG = 0x0C;

static constexpr uint8_t HIDS_ADDR = 0x5F;
static constexpr uint8_t HIDS_DEVICE_ID_REG = 0x0F;
static constexpr uint8_t HIDS_DEVICE_ID_VALUE = 0xBC;
static constexpr uint8_t HIDS_CTRL_REG_1 = 0x20;
static constexpr uint8_t HIDS_CTRL_REG_2 = 0x21;
static constexpr uint8_t HIDS_STATUS_REG = 0x27;
static constexpr uint8_t HIDS_H_OUT_L_REG = 0x28;
static constexpr uint8_t HIDS_T_OUT_L_REG = 0x2A;
static constexpr uint8_t HIDS_H0_RH_X2 = 0x30;
static constexpr uint8_t HIDS_H1_RH_X2 = 0x31;
static constexpr uint8_t HIDS_T0_DEGC_X8 = 0x32;
static constexpr uint8_t HIDS_T1_DEGC_X8 = 0x33;
static constexpr uint8_t HIDS_T0_T1_DEGC_H2 = 0x35;
static constexpr uint8_t HIDS_H0_T0_OUT_L = 0x36;
static constexpr uint8_t HIDS_H1_T0_OUT_L = 0x3A;
static constexpr uint8_t HIDS_T0_OUT_L = 0x3C;
static constexpr uint8_t HIDS_T1_OUT_L = 0x3E;

class WsenEnvSensors {
public:
  bool begin(i2c_master_bus_handle_t bus) {
    _bus = bus;
    _tidsOk = attachTids(TIDS_ADDR_PRIMARY) || attachTids(TIDS_ADDR_SECONDARY);
    _hidsOk = attachHids(HIDS_ADDR);
    return _tidsOk || _hidsOk;
  }
  bool tidsOk() const { return _tidsOk; }
  bool hidsOk() const { return _hidsOk; }
  uint8_t tidsAddr() const { return _tidsAddr; }
  uint8_t hidsAddr() const { return _hidsOk ? HIDS_ADDR : 0; }

  bool read(float &temperatureC, float &humidityPct) {
    bool any = false;
    float tTids = NAN, hHids = NAN, tHids = NAN;
    if (_tidsOk && readTidsTemp(tTids)) any = true;
    if (_hidsOk && readHids(hHids, tHids)) any = true;
    if (!isnan(tTids)) temperatureC = tTids;
    else if (!isnan(tHids)) temperatureC = tHids;
    if (!isnan(hHids)) humidityPct = hHids;
    return any;
  }

private:
  struct HidsCal {
    float H0_rh = 0, H1_rh = 100, T0_degC = 0, T1_degC = 50;
    int16_t H0_T0_out = 0, H1_T0_out = 32767, T0_out = 0, T1_out = 32767;
    bool valid = false;
  } _hcal;
  i2c_master_bus_handle_t _bus = nullptr;
  i2c_master_dev_handle_t _tidsDev = nullptr;
  i2c_master_dev_handle_t _hidsDev = nullptr;
  uint8_t _tidsAddr = 0;
  bool _tidsOk = false;
  bool _hidsOk = false;

  bool addDev(uint8_t addr, i2c_master_dev_handle_t &dev) {
    i2c_device_config_t dev_cfg = {};
    dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dev_cfg.device_address = addr;
    dev_cfg.scl_speed_hz = 100000;
    return i2c_master_bus_add_device(_bus, &dev_cfg, &dev) == ESP_OK;
  }
  bool readRegs(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t *data, size_t len) {
    return dev && i2c_master_transmit_receive(dev, &reg, 1, data, len, 80) == ESP_OK;
  }
  bool writeReg(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t val) {
    uint8_t tx[2] = {reg, val};
    return dev && i2c_master_transmit(dev, tx, sizeof(tx), 80) == ESP_OK;
  }
  bool attachTids(uint8_t addr) {
    if (_tidsDev) { i2c_master_bus_rm_device(_tidsDev); _tidsDev = nullptr; }
    if (_bus == nullptr || i2c_master_probe(_bus, addr, 30) != ESP_OK) return false;
    if (!addDev(addr, _tidsDev)) return false;
    uint8_t id = 0;
    if (!readRegs(_tidsDev, TIDS_DEVICE_ID_REG, &id, 1) || id != TIDS_DEVICE_ID_VALUE) {
      i2c_master_bus_rm_device(_tidsDev); _tidsDev = nullptr; return false;
    }
    _tidsAddr = addr;
    // BDU + auto increment, one-shot mode. We trigger a one-shot before each read.
    writeReg(_tidsDev, TIDS_CTRL_REG, 0x48);
    return true;
  }
  bool attachHids(uint8_t addr) {
    if (_hidsDev) { i2c_master_bus_rm_device(_hidsDev); _hidsDev = nullptr; }
    if (_bus == nullptr || i2c_master_probe(_bus, addr, 30) != ESP_OK) return false;
    if (!addDev(addr, _hidsDev)) return false;
    uint8_t id = 0;
    if (!readRegs(_hidsDev, HIDS_DEVICE_ID_REG, &id, 1) || id != HIDS_DEVICE_ID_VALUE) {
      i2c_master_bus_rm_device(_hidsDev); _hidsDev = nullptr; return false;
    }
    // Active, BDU, one-shot mode. Then fetch factory calibration.
    writeReg(_hidsDev, HIDS_CTRL_REG_1, 0x84);
    readHidsCalibration();
    return true;
  }
  bool readTidsTemp(float &tempC) {
    if (!_tidsDev) return false;

    // Do not soft-reset every second; that makes readings unstable.
    // Trigger one-shot while keeping BDU and IF_ADD_INC enabled.
    if (!writeReg(_tidsDev, TIDS_CTRL_REG, 0x49)) return false;

    uint8_t status = 0x01;
    for (int i = 0; i < 20; ++i) {
      delay(5);
      if (!readRegs(_tidsDev, TIDS_STATUS_REG, &status, 1)) return false;
      if ((status & 0x01) == 0) break; // BUSY cleared
    }
    if (status & 0x01) return false;

    // Read LSB and MSB separately to avoid any auto-increment differences.
    uint8_t lo = 0, hi = 0;
    if (!readRegs(_tidsDev, TIDS_DATA_T_L_REG, &lo, 1)) return false;
    if (!readRegs(_tidsDev, (uint8_t)(TIDS_DATA_T_L_REG + 1), &hi, 1)) return false;
    int16_t raw = (int16_t)(((uint16_t)hi << 8) | lo);
    float t = raw / 100.0f;
    if (t <= -40.0f || t >= 125.0f) return false;
    tempC = t;
    return true;
  }
  int16_t readI16(i2c_master_dev_handle_t dev, uint8_t reg) {
    // HIDS/HTS221 is safest read as two explicit single-byte reads on this bus.
    // The earlier 2-byte read could return a duplicated/stale high byte if auto-increment
    // was not honoured, giving 0 %%RH and jumping temperature.
    uint8_t lo = 0, hi = 0;
    if (!readRegs(dev, reg, &lo, 1)) return 0;
    if (!readRegs(dev, (uint8_t)(reg + 1), &hi, 1)) return 0;
    return (int16_t)(((uint16_t)hi << 8) | lo);
  }
  bool readHidsCalibration() {
    if (!_hidsDev) return false;
    uint8_t h0 = 0, h1 = 0, t0 = 0, t1 = 0, tmsb = 0;
    if (!readRegs(_hidsDev, HIDS_H0_RH_X2, &h0, 1)) return false;
    if (!readRegs(_hidsDev, HIDS_H1_RH_X2, &h1, 1)) return false;
    if (!readRegs(_hidsDev, HIDS_T0_DEGC_X8, &t0, 1)) return false;
    if (!readRegs(_hidsDev, HIDS_T1_DEGC_X8, &t1, 1)) return false;
    if (!readRegs(_hidsDev, HIDS_T0_T1_DEGC_H2, &tmsb, 1)) return false;
    _hcal.H0_rh = h0 / 2.0f;
    _hcal.H1_rh = h1 / 2.0f;
    uint16_t t0x8 = (((uint16_t)(tmsb & 0x03)) << 8) | t0;
    uint16_t t1x8 = (((uint16_t)(tmsb & 0x0C)) << 6) | t1;
    _hcal.T0_degC = t0x8 / 8.0f;
    _hcal.T1_degC = t1x8 / 8.0f;
    _hcal.H0_T0_out = readI16(_hidsDev, HIDS_H0_T0_OUT_L);
    _hcal.H1_T0_out = readI16(_hidsDev, HIDS_H1_T0_OUT_L);
    _hcal.T0_out = readI16(_hidsDev, HIDS_T0_OUT_L);
    _hcal.T1_out = readI16(_hidsDev, HIDS_T1_OUT_L);
    _hcal.valid = true;
    return true;
  }
  bool readHids(float &humidityPct, float &tempC) {
    if (!_hidsDev || !_hcal.valid) return false;

    if (!writeReg(_hidsDev, HIDS_CTRL_REG_2, 0x01)) return false; // one shot

    uint8_t status = 0;
    bool ready = false;
    for (int i = 0; i < 20; ++i) {
      delay(10);
      if (!readRegs(_hidsDev, HIDS_STATUS_REG, &status, 1)) return false;
      if ((status & 0x03) == 0x03) { ready = true; break; }
    }
    if (!ready) return false;

    int16_t rawH = readI16(_hidsDev, HIDS_H_OUT_L_REG);
    int16_t rawT = readI16(_hidsDev, HIDS_T_OUT_L_REG);

    bool ok = false;
    if (_hcal.H1_T0_out != _hcal.H0_T0_out) {
      float h = _hcal.H0_rh + (float)(rawH - _hcal.H0_T0_out) * (_hcal.H1_rh - _hcal.H0_rh) / (float)(_hcal.H1_T0_out - _hcal.H0_T0_out);
      if (h >= -5.0f && h <= 105.0f) {
        if (h < 0) h = 0;
        if (h > 100) h = 100;
        humidityPct = h;
        ok = true;
      }
    }
    if (_hcal.T1_out != _hcal.T0_out) {
      float t = _hcal.T0_degC + (float)(rawT - _hcal.T0_out) * (_hcal.T1_degC - _hcal.T0_degC) / (float)(_hcal.T1_out - _hcal.T0_out);
      if (t > -40.0f && t < 125.0f) {
        tempC = t;
        ok = true;
      }
    }
    return ok;
  }
};

static WsenEnvSensors envSensors;
static PadsPressureSensor padsSensor;
static PdusDifferentialSensor pdusSensor;
static TaskHandle_t pressureTaskHandle = nullptr;
static SemaphoreHandle_t pressureMutex = nullptr;

struct AircraftTimerState {
  uint32_t elapsedSeconds = 0;
  bool running = false;
};

static AircraftTimerState engineTimer;
static AircraftTimerState flightTimer;
static SemaphoreHandle_t timerMutex = nullptr;
static TaskHandle_t timerTaskHandle = nullptr;
static Preferences timerPrefs;
static volatile bool timersDirty = false;
static uint32_t lastTimerSaveMs = 0;
static lv_timer_t *timersScreenLvTimer = nullptr;

struct PressureState {
  float currentHpa = 1013.25f;     // Safe fallback until WSEN-PADS is fitted/detected.
  float temperatureC = 20.0f;      // Safe fallback temperature.
  float qfeZeroHpa = 1013.25f;     // Pressure captured as airfield/elevation zero.
  float qnhHpa = 1013.25f;         // Adjustable altimeter setting, e.g. nearby airfield QNH.
  float qnhZeroHpa = 1013.25f;     // Current pressure captured when the QNH setting is accepted/adjusted.
  bool useQnh = false;             // false = QFE, true = QNH.
  bool sensorOk = false;
  uint8_t sensorAddr = 0;
  uint8_t sensorWho = 0;
  uint32_t lastSensorReadMs = 0;
};

static PressureState pressureState;
static Preferences pressurePrefs;
static bool pressureDirty = false;
static uint32_t lastPressureSaveMs = 0;

struct DifferentialPressureState {
  float pressurePa = 0.0f;
  float tarePa = 0.0f;
  bool sensorOk = false;
  uint8_t sensorAddr = 0;
  uint32_t lastReadMs = 0;
};
static DifferentialPressureState differentialState;
static SemaphoreHandle_t differentialMutex = nullptr;
static TaskHandle_t differentialTaskHandle = nullptr;

struct EnvState {
  float temperatureC = 20.0f;
  float humidityPct = 0.0f;
  bool tidsOk = false;
  bool hidsOk = false;
  uint8_t tidsAddr = 0;
  uint8_t hidsAddr = 0;
  uint32_t lastReadMs = 0;
};
static EnvState envState;
static SemaphoreHandle_t envMutex = nullptr;
static TaskHandle_t envTaskHandle = nullptr;

struct AnalogState {
  float batteryVolts = 0.0f;
  float batteryPct = 0.0f;
  float trimVolts = 0.0f;
  float trimPct = 0.0f;
  int batteryRaw = 0;
  int trimRaw = 0;
  uint32_t lastReadMs = 0;
};
static AnalogState analogState;
static SemaphoreHandle_t analogMutex = nullptr;
static TaskHandle_t analogTaskHandle = nullptr;

static const char *screenName(ScreenMode m) {
  switch (m) {
    case SCREEN_BOOT: return "BOOT";
    case SCREEN_ATTITUDE: return "ATTITUDE";
    case SCREEN_CALIBRATION: return "CAL";
    case SCREEN_TIMERS: return "TIMERS";
    case SCREEN_PRESSURE: return "PRESSURE";
    case SCREEN_DIFF_PRESSURE: return "DIFF PRESS";
    case SCREEN_ENV: return "TEMP/HUM";
    case SCREEN_BATTERY: return "BATTERY";
    case SCREEN_TRIM: return "TRIM";
  }
  return "?";
}

static void drawLine(int x1, int y1, int x2, int y2, uint16_t color, int width = 2) {
  lv_point_t pts[2] = {{(lv_coord_t)x1, (lv_coord_t)y1}, {(lv_coord_t)x2, (lv_coord_t)y2}};
  lv_draw_line_dsc_t dsc;
  lv_draw_line_dsc_init(&dsc);
  dsc.color = c565(color);
  dsc.width = width;
  dsc.round_start = 1;
  dsc.round_end = 1;
  lv_canvas_draw_line(canvas, pts, 2, &dsc);
}

static void drawTextWidth(int x, int y, int w, const char *txt, uint16_t color, const lv_font_t *font = &lv_font_montserrat_16) {
  lv_draw_label_dsc_t dsc;
  lv_draw_label_dsc_init(&dsc);
  dsc.color = c565(color);
  dsc.font = font;
  lv_canvas_draw_text(canvas, x, y, w, &dsc, txt);
}

static void drawText(int x, int y, const char *txt, uint16_t color, const lv_font_t *font = &lv_font_montserrat_16) {
  drawTextWidth(x, y, 220, txt, color, font);
}

static void drawCircleArcTicks(int cx, int cy, int r, float rollDeg) {
  int marks[] = {-60,-45,-30,-20,-10,0,10,20,30,45,60};
  for (int i=0; i<(int)(sizeof(marks)/sizeof(marks[0])); ++i) {
    float a = marks[i] * DEG_TO_RAD;
    int len = (abs(marks[i]) == 45 || abs(marks[i]) == 60 || marks[i] == 0) ? 22 : 14;
    int x1 = cx + (int)(sinf(a) * (r-len));
    int y1 = cy - (int)(cosf(a) * (r-len));
    int x2 = cx + (int)(sinf(a) * r);
    int y2 = cy - (int)(cosf(a) * r);
    drawLine(x1,y1,x2,y2,WHITE,3);
  }
  // Fixed white top reference index. This stays at 0 degrees on the case.
  lv_point_t fixedIdx[3] = {
    {(lv_coord_t)cx,      (lv_coord_t)(cy-r+2)},
    {(lv_coord_t)(cx-8),  (lv_coord_t)(cy-r+16)},
    {(lv_coord_t)(cx+8),  (lv_coord_t)(cy-r+16)}
  };
  lv_draw_line_dsc_t fd; lv_draw_line_dsc_init(&fd); fd.color = c565(WHITE); fd.width = 3; fd.round_start = 1; fd.round_end = 1;
  lv_canvas_draw_line(canvas, fixedIdx, 3, &fd);

  // Animated yellow bank pointer. Positive roll moves clockwise/right around the roll scale.
  float a = rollDeg * DEG_TO_RAD;
  float ux = sinf(a);
  float uy = -cosf(a);
  float tx = cosf(a);
  float ty = sinf(a);
  int tipR = r - 28;
  int baseR = r - 8;
  lv_point_t bankPtr[4] = {
    {(lv_coord_t)(cx + ux * tipR),                 (lv_coord_t)(cy + uy * tipR)},
    {(lv_coord_t)(cx + ux * baseR - tx * 11),      (lv_coord_t)(cy + uy * baseR - ty * 11)},
    {(lv_coord_t)(cx + ux * baseR + tx * 11),      (lv_coord_t)(cy + uy * baseR + ty * 11)},
    {(lv_coord_t)(cx + ux * tipR),                 (lv_coord_t)(cy + uy * tipR)}
  };
  lv_draw_line_dsc_t d; lv_draw_line_dsc_init(&d); d.color = c565(YELLOW); d.width = 4; d.round_start = 1; d.round_end = 1;
  lv_canvas_draw_line(canvas, bankPtr, 4, &d);
}

static void horizonToScreen(float xb, float yb, float rollRad, float pitchPx, int cx, int cy, int &sx, int &sy) {
  float cr = cosf(rollRad), sr = sinf(rollRad);
  float xr = xb * cr - yb * sr;
  float yr = xb * sr + yb * cr;
  sx = cx + (int)xr;
  sy = cy + (int)(yr + pitchPx);
}

static void drawPitchLadder(float pitch, float rollDeg, int cx, int cy) {
  float rollRad = rollDeg * DEG_TO_RAD;
  int values[] = {-45,-30,-20,-10,-5,5,10,20,30,45};
  for (int i=0; i<(int)(sizeof(values)/sizeof(values[0])); ++i) {
    int p = values[i];
    float y = (pitch - p) * PITCH_PIXELS_PER_DEG;
    int half = (abs(p) % 10 == 0) ? 60 : 36;
    int x1,y1,x2,y2;
    horizonToScreen(-half, y, rollRad, 0, cx, cy, x1, y1);
    horizonToScreen( half, y, rollRad, 0, cx, cy, x2, y2);
    drawLine(x1,y1,x2,y2,WHITE,2);
    char buf[8]; snprintf(buf, sizeof(buf), "%d", abs(p));
    int tx,ty; horizonToScreen(half+10, y-8, rollRad, 0, cx, cy, tx, ty);
    drawText(tx,ty,buf,WHITE,&lv_font_montserrat_14);
    horizonToScreen(-half-28, y-8, rollRad, 0, cx, cy, tx, ty);
    drawText(tx,ty,buf,WHITE,&lv_font_montserrat_14);
  }
}

static void drawAircraftSymbol(int cx, int cy, bool calibrationValid) {
  uint16_t aircraftColor = calibrationValid ? YELLOW : RED;
  drawLine(cx-115, cy, cx-30, cy, aircraftColor, 6);
  drawLine(cx+30, cy, cx+115, cy, aircraftColor, 6);
  drawLine(cx-30, cy, cx-12, cy+18, aircraftColor, 5);
  drawLine(cx+30, cy, cx+12, cy+18, aircraftColor, 5);
  drawLine(cx, cy-12, cx, cy+18, aircraftColor, 5);
  lv_draw_rect_dsc_t d; lv_draw_rect_dsc_init(&d); d.bg_color = c565(BLACK); d.bg_opa = LV_OPA_70; d.border_color = c565(aircraftColor); d.border_width = 3; d.radius = 10;
  lv_canvas_draw_rect(canvas, cx-13, cy-13, 26, 26, &d);
}


static void fillCanvas(uint16_t color) {
  const int W = LCD_H_RES, H = LCD_V_RES;
  for (int y = 0; y < H; ++y) {
    lv_color_t *row = canvas_buf + y * W;
    for (int x = 0; x < W; ++x) row[x].full = color;
    if ((y % RENDER_YIELD_EVERY_ROWS) == 0) yield();
  }
}

static void drawButton(int x, int y, int w, int h, const char *txt, uint16_t border, uint16_t fill) {
  lv_draw_rect_dsc_t d;
  lv_draw_rect_dsc_init(&d);
  d.bg_color = c565(fill);
  d.bg_opa = LV_OPA_90;
  d.border_color = c565(border);
  d.border_width = 3;
  d.radius = 14;
  lv_canvas_draw_rect(canvas, x, y, w, h, &d);
  drawText(x + 18, y + (h / 2) - 12, txt, WHITE, &lv_font_montserrat_20);
}


static void drawCenteredText(int y, const char *txt, uint16_t color, const lv_font_t *font) {
  lv_draw_label_dsc_t dsc;
  lv_draw_label_dsc_init(&dsc);
  dsc.color = c565(color);
  dsc.font = font;
  dsc.align = LV_TEXT_ALIGN_CENTER;
  lv_canvas_draw_text(canvas, 0, y, LCD_H_RES, &dsc, txt);
}

static void drawBootSensorRow(int y, const BootSensorStatus &s) {
  uint16_t color = s.detected ? GREEN : RED;
  char line[128];
  if (s.detected) {
    if (s.expectedWho == 0) snprintf(line, sizeof(line), "%s  FOUND 0x%02X", s.label, s.detectedAddr);
    else snprintf(line, sizeof(line), "%s  FOUND 0x%02X WHO 0x%02X", s.label, s.detectedAddr, s.detectedWho);
  } else if (s.addressCount == 1) {
    snprintf(line, sizeof(line), "%s  SEARCHING 0x%02X", s.label, s.addresses[0]);
  } else {
    snprintf(line, sizeof(line), "%s  SEARCHING 0x%02X/0x%02X", s.label, s.addresses[0], s.addresses[1]);
  }
  drawCenteredText(y, line, color, &lv_font_montserrat_20);
}

static bool idfReadWho(uint8_t addr, uint8_t reg, uint8_t &who) {
  i2c_master_bus_handle_t bus = shared_i2c_get();
  if (bus == nullptr) return false;
  who = 0;

  // PDUS only acknowledges read transactions, so a conventional write-direction probe fails.
  if (reg != 0xFF && i2c_master_probe(bus, addr, SENSOR_PROBE_TIMEOUT_MS) != ESP_OK) return false;

  i2c_device_config_t dev_cfg = {};
  dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
  dev_cfg.device_address = addr;
  dev_cfg.scl_speed_hz = 100000;

  i2c_master_dev_handle_t dev = nullptr;
  if (i2c_master_bus_add_device(bus, &dev_cfg, &dev) != ESP_OK) return false;
  uint8_t data[4] = {0};
  // 0xFF is the boot-scan sentinel for PDUS, which is read-only and has no register phase.
  esp_err_t err = (reg == 0xFF)
      ? i2c_master_receive(dev, data, sizeof(data), SENSOR_PROBE_TIMEOUT_MS)
      : i2c_master_transmit_receive(dev, &reg, 1, data, 1, SENSOR_PROBE_TIMEOUT_MS);
  who = data[0];
  i2c_master_bus_rm_device(dev);
  return err == ESP_OK;
}

static bool tryDetectBootSensor(BootSensorStatus &s) {
  if (s.detected) return true;
  for (uint8_t i = 0; i < s.addressCount; ++i) {
    uint8_t who = 0;
    if (!idfReadWho(s.addresses[i], s.whoReg, who)) continue;
    if (s.expectedWho == 0 || who == s.expectedWho || (s.expectedWho == 0x6A && who != 0x00 && who != 0xFF)) {
      s.detected = true;
      s.detectedAddr = s.addresses[i];
      s.detectedWho = who;
      if (s.expectedWho == 0) Serial.printf("Boot I2C: %s found at 0x%02X\n", s.label, s.detectedAddr);
      else Serial.printf("Boot I2C: %s found at 0x%02X WHO=0x%02X\n", s.label, s.detectedAddr, s.detectedWho);
      return true;
    }
    Serial.printf("Boot I2C: 0x%02X responded WHO=0x%02X but not %s\n", s.addresses[i], who, s.label);
  }
  return false;
}

static void renderSensorBootScreen(uint32_t elapsedMs) {
  fillCanvas(BLACK);
  drawCenteredText(44, "AIRCRAFT INSTRUMENT", WHITE, &lv_font_montserrat_24);
  drawCenteredText(92, "Searching for I2C devices", RED, &lv_font_montserrat_24);

  char timerLine[80];
  uint32_t remaining = elapsedMs >= SENSOR_BOOT_SCAN_MS ? 0 : (SENSOR_BOOT_SCAN_MS - elapsedMs + 999) / 1000;
  snprintf(timerLine, sizeof(timerLine), "Boot scan: %lu seconds remaining", (unsigned long)remaining);
  drawCenteredText(142, timerLine, YELLOW, &lv_font_montserrat_20);

  int y = 210;
  for (size_t i = 0; i < BOOT_SENSOR_COUNT; ++i) {
    drawBootSensorRow(y, bootSensors[i]);
    y += 54;
  }

  drawCenteredText(540, "Missing sensors are skipped; main program will continue.", WHITE, &lv_font_montserrat_16);
  drawCenteredText(574, "ESP-IDF i2c_master bus only - Arduino Wire is not used.", CYAN, &lv_font_montserrat_16);
  lv_obj_invalidate(canvas);
  lv_label_set_text(statusLabel, "Scanning I2C FeatherWing sensors");
}

static void runSensorBootScan() {
  uint32_t start = millis();
  uint32_t lastProbe = 0;
  uint32_t lastDraw = 0;

  while (millis() - start < SENSOR_BOOT_SCAN_MS) {
    uint32_t elapsed = millis() - start;
    if (lastProbe == 0 || elapsed - lastProbe >= SENSOR_BOOT_RETRY_MS) {
      lastProbe = elapsed;
      for (size_t i = 0; i < BOOT_SENSOR_COUNT; ++i) tryDetectBootSensor(bootSensors[i]);
    }
    if (lastDraw == 0 || elapsed - lastDraw >= 250) {
      lastDraw = elapsed;
      renderSensorBootScreen(elapsed);
    }
    lv_timer_handler();
    delay(10);
  }
  renderSensorBootScreen(SENSOR_BOOT_SCAN_MS);
  lv_timer_handler();
}

static bool bootSensorDetected(const char *prefix) {
  for (size_t i = 0; i < BOOT_SENSOR_COUNT; ++i) {
    if (strncmp(bootSensors[i].label, prefix, strlen(prefix)) == 0) return bootSensors[i].detected;
  }
  return false;
}

static bool copyPressureSnapshot(PressureState &out, uint32_t waitMs = 10) {
  if (pressureMutex && xSemaphoreTake(pressureMutex, pdMS_TO_TICKS(waitMs)) == pdTRUE) {
    out = pressureState;
    xSemaphoreGive(pressureMutex);
    return true;
  }
  out = pressureState;
  return false;
}

static void updatePressureStateFromSensor(float hpa, float tempC) {
  if (pressureMutex && xSemaphoreTake(pressureMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
    pressureState.currentHpa = hpa;
    pressureState.temperatureC = tempC;
    pressureState.sensorOk = true;
    pressureState.sensorAddr = padsSensor.address();
    pressureState.sensorWho = padsSensor.whoAmI();
    pressureState.lastSensorReadMs = millis();
    xSemaphoreGive(pressureMutex);
  }
}

static void markPressureSensorMissing() {
  if (pressureMutex && xSemaphoreTake(pressureMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
    pressureState.sensorOk = false;
    pressureState.sensorAddr = 0;
    pressureState.sensorWho = 0;
    xSemaphoreGive(pressureMutex);
  }
}

static void pressureSensorTask(void *) {
  // Probe at start, then periodically retry if the board boots without the sensor fitted.
  bool started = padsSensor.begin(shared_i2c_get());
  if (!started) markPressureSensorMissing();

  TickType_t lastWake = xTaskGetTickCount();
  uint32_t lastProbeMs = millis();
  for (;;) {
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(1000));

    if (!padsSensor.ok() && millis() - lastProbeMs >= 5000) {
      lastProbeMs = millis();
      if (!padsSensor.begin(shared_i2c_get())) {
        markPressureSensorMissing();
        continue;
      }
    }

    float hpa = 0.0f;
    float tempC = 0.0f;
    if (padsSensor.read(hpa, tempC) && hpa > 300.0f && hpa < 1200.0f) {
      updatePressureStateFromSensor(hpa, tempC);
    } else {
      markPressureSensorMissing();
    }
  }
}

static void startPressureSensorTask() {
  pressureMutex = xSemaphoreCreateMutex();
  if (pressureMutex) {
    xSemaphoreTake(pressureMutex, portMAX_DELAY);
    pressureState.sensorOk = false;
    pressureState.sensorAddr = 0;
    pressureState.sensorWho = 0;
    xSemaphoreGive(pressureMutex);
  }
  xTaskCreatePinnedToCore(pressureSensorTask, "pads_pressure", 4096, nullptr, 1, &pressureTaskHandle, 0);
}

static bool copyDifferentialSnapshot(DifferentialPressureState &out, uint32_t waitMs = 10) {
  if (differentialMutex && xSemaphoreTake(differentialMutex, pdMS_TO_TICKS(waitMs)) == pdTRUE) {
    out = differentialState;
    xSemaphoreGive(differentialMutex);
    return true;
  }
  out = differentialState;
  return false;
}

static void differentialSensorTask(void *) {
  bool started = pdusSensor.begin(shared_i2c_get());
  uint32_t lastProbeMs = millis();
  TickType_t lastWake = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(100));
    if (!started && millis() - lastProbeMs >= 5000) {
      lastProbeMs = millis();
      started = pdusSensor.begin(shared_i2c_get());
    }

    float pressurePa = 0.0f;
    bool ok = started && pdusSensor.read(pressurePa);
    if (differentialMutex && xSemaphoreTake(differentialMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
      differentialState.sensorOk = ok;
      if (ok) {
        differentialState.pressurePa = pressurePa;
        differentialState.sensorAddr = pdusSensor.address();
        differentialState.lastReadMs = millis();
      } else {
        differentialState.sensorAddr = 0;
        started = false;
      }
      xSemaphoreGive(differentialMutex);
    }
  }
}

static void startDifferentialSensorTask() {
  differentialMutex = xSemaphoreCreateMutex();
  xTaskCreatePinnedToCore(differentialSensorTask, "pdus_diff", 4096, nullptr, 1, &differentialTaskHandle, 0);
}

static bool copyEnvSnapshot(EnvState &out, uint32_t waitMs = 10) {
  if (envMutex && xSemaphoreTake(envMutex, pdMS_TO_TICKS(waitMs)) == pdTRUE) {
    out = envState;
    xSemaphoreGive(envMutex);
    return true;
  }
  out = envState;
  return false;
}

static void envSensorTask(void *) {
  envSensors.begin(shared_i2c_get());
  TickType_t lastWake = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(1000));
    if (!envSensors.tidsOk() && !envSensors.hidsOk()) {
      envSensors.begin(shared_i2c_get());
    }
    float t = envState.temperatureC;
    float h = envState.humidityPct;
    bool ok = envSensors.read(t, h);
    if (envMutex && xSemaphoreTake(envMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
      envState.tidsOk = envSensors.tidsOk();
      envState.hidsOk = envSensors.hidsOk();
      envState.tidsAddr = envSensors.tidsAddr();
      envState.hidsAddr = envSensors.hidsAddr();
      if (ok) {
        envState.temperatureC = t;
        envState.humidityPct = h;
        envState.lastReadMs = millis();
      }
      xSemaphoreGive(envMutex);
    }
  }
}

static void startEnvSensorTask() {
  envMutex = xSemaphoreCreateMutex();
  xTaskCreatePinnedToCore(envSensorTask, "env_sensors", 4096, nullptr, 1, &envTaskHandle, 0);
}

static bool copyAnalogSnapshot(AnalogState &out, uint32_t waitMs = 10) {
  if (analogMutex && xSemaphoreTake(analogMutex, pdMS_TO_TICKS(waitMs)) == pdTRUE) {
    out = analogState;
    xSemaphoreGive(analogMutex);
    return true;
  }
  out = analogState;
  return false;
}

static float clampfLocal(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

static float readScaledAdcVoltage(int pin, float fullScaleVolts, int *rawOut) {
  if (pin < 0) { if (rawOut) *rawOut = 0; return 0.0f; }
  uint32_t rawSum = 0;
  const int samples = 16;
  for (int i = 0; i < samples; ++i) {
    rawSum += analogRead(pin);
    delay(1);
  }
  int raw = rawSum / samples;
  if (rawOut) *rawOut = raw;
  // The external divider must map fullScaleVolts to the ADC full scale.
  return ((float)raw / 4095.0f) * fullScaleVolts;
}

static bool isAdcPinEnabled(int pin) {
  return pin >= 0;
}

static void analogTask(void *) {
  analogReadResolution(12);
  if (isAdcPinEnabled(BATTERY_ADC_PIN)) pinMode(BATTERY_ADC_PIN, INPUT);
  if (isAdcPinEnabled(TRIM_ADC_PIN)) pinMode(TRIM_ADC_PIN, INPUT);
  Serial.printf("ADC battery pin: GPIO%d%s\n", BATTERY_ADC_PIN, isAdcPinEnabled(BATTERY_ADC_PIN) ? "" : " (disabled)");
  Serial.printf("ADC trim pin: GPIO%d%s\n", TRIM_ADC_PIN, isAdcPinEnabled(TRIM_ADC_PIN) ? "" : " (disabled)");
  TickType_t lastWake = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(ADC_SAMPLE_PERIOD_MS));
    int bRaw = 0, tRaw = 0;
    float bV = readScaledAdcVoltage(BATTERY_ADC_PIN, BATTERY_FULL_SCALE_VOLTS, &bRaw);
    float tV = readScaledAdcVoltage(TRIM_ADC_PIN, TRIM_FULL_SCALE_VOLTS, &tRaw);
    if (analogMutex && xSemaphoreTake(analogMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
      analogState.batteryRaw = bRaw;
      analogState.trimRaw = tRaw;
      analogState.batteryVolts = bV;
      analogState.trimVolts = tV;
      analogState.batteryPct = clampfLocal(bV / BATTERY_FULL_SCALE_VOLTS * 100.0f, 0.0f, 100.0f);
      analogState.trimPct = clampfLocal(tV / TRIM_FULL_SCALE_VOLTS * 100.0f, 0.0f, 100.0f);
      analogState.lastReadMs = millis();
      xSemaphoreGive(analogMutex);
    }
  }
}

static void startAnalogTask() {
  analogMutex = xSemaphoreCreateMutex();
  xTaskCreatePinnedToCore(analogTask, "analog_inputs", 4096, nullptr, 1, &analogTaskHandle, 0);
}

static void renderBootScreen(bool imuDetected, bool padsDetected = false) {
  PressureState ps;
  copyPressureSnapshot(ps, 0);
  bool padsOk = padsDetected || ps.sensorOk;

  fillCanvas(BLACK);
  drawCenteredText(58, "AIRCRAFT INSTRUMENT", WHITE, &lv_font_montserrat_24);
  drawCenteredText(112, "BOOT CHECK", YELLOW, &lv_font_montserrat_48);

  drawCenteredText(210, "ATTITUDE WSEN-ISDS I2C", WHITE, &lv_font_montserrat_20);
  char addrLine[96];
  snprintf(addrLine, sizeof(addrLine), "0x%02X / 0x%02X", WSEN_ISDS_ADDR_PRIMARY, WSEN_ISDS_ADDR_SECONDARY);
  drawCenteredText(246, addrLine, imuDetected ? GREEN : RED, &lv_font_montserrat_20);
  drawCenteredText(288, imuDetected ? "ISDS DETECTED" : "WAITING FOR ISDS", imuDetected ? GREEN : RED, &lv_font_montserrat_20);

  drawCenteredText(376, "PRESSURE WSEN-PADS I2C", WHITE, &lv_font_montserrat_20);
  snprintf(addrLine, sizeof(addrLine), "0x%02X / 0x%02X", PADS_ADDR_PRIMARY, PADS_ADDR_SECONDARY);
  drawCenteredText(412, addrLine, padsOk ? GREEN : RED, &lv_font_montserrat_20);
  drawCenteredText(454, padsOk ? "PADS DETECTED" : "PADS NOT FITTED / WAITING", padsOk ? GREEN : RED, &lv_font_montserrat_20);

  char info[96];
  if (imuDetected) {
    snprintf(info, sizeof(info), "ISDS ACTIVE 0x%02X WHO 0x%02X", imu.address(), imu.whoAmI());
    drawCenteredText(520, info, CYAN, &lv_font_montserrat_16);
  }
  if (padsOk) {
    snprintf(info, sizeof(info), "PADS ACTIVE 0x%02X WHO 0x%02X", ps.sensorAddr, ps.sensorWho);
  } else {
    snprintf(info, sizeof(info), "PADS FALLBACK %.2f hPa", ps.currentHpa);
  }
  drawCenteredText(548, info, padsOk ? CYAN : WHITE, &lv_font_montserrat_16);

  drawCenteredText(LCD_V_RES - 80, "Touch navigation enabled after boot", WHITE, &lv_font_montserrat_16);
  lv_obj_invalidate(canvas);
  lv_label_set_text(statusLabel, (imuDetected && padsOk) ? "Sensors detected" : "Sensor search / fallback");
}

static void formatHms(uint32_t seconds, char *out, size_t outLen) {
  uint32_t h = seconds / 3600;
  uint32_t m = (seconds % 3600) / 60;
  uint32_t sec = seconds % 60;
  snprintf(out, outLen, "%02lu:%02lu:%02lu", (unsigned long)h, (unsigned long)m, (unsigned long)sec);
}

static void formatAviationTimer(uint32_t seconds, char *out, size_t outLen) {
  // Aviation timer units are tenths of a 6-minute block.
  // 1.0 = 360 s, 0.1 = 36 s, so 1.1 = 396 s = 00:06:36.
  // Use whole completed 36-second ticks so the display does not jump early.
  uint32_t tenthsOfSixMin = seconds / 36;
  snprintf(out, outLen, "%lu.%lu", (unsigned long)(tenthsOfSixMin / 10), (unsigned long)(tenthsOfSixMin % 10));
}

static void saveAircraftTimers(bool force = false) {
  if (!force && (!timersDirty || millis() - lastTimerSaveMs < 5000)) return;
  uint32_t engine = 0, flight = 0;
  if (timerMutex && xSemaphoreTake(timerMutex, pdMS_TO_TICKS(25)) == pdTRUE) {
    engine = engineTimer.elapsedSeconds;
    flight = flightTimer.elapsedSeconds;
    xSemaphoreGive(timerMutex);
  } else {
    return;
  }
  timerPrefs.putUInt("engine_s", engine);
  timerPrefs.putUInt("flight_s", flight);
  timersDirty = false;
  lastTimerSaveMs = millis();
}

static void loadAircraftTimers() {
  timerPrefs.begin("airtimers", false);
  engineTimer.elapsedSeconds = timerPrefs.getUInt("engine_s", 0);
  flightTimer.elapsedSeconds = timerPrefs.getUInt("flight_s", 0);
}

static void aircraftTimerTask(void *) {
  TickType_t lastWake = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(1000));
    if (timerMutex && xSemaphoreTake(timerMutex, portMAX_DELAY) == pdTRUE) {
      if (engineTimer.running) { engineTimer.elapsedSeconds++; timersDirty = true; }
      if (flightTimer.running) { flightTimer.elapsedSeconds++; timersDirty = true; }
      xSemaphoreGive(timerMutex);
    }
  }
}

static void startAircraftTimerTask() {
  timerMutex = xSemaphoreCreateMutex();
  loadAircraftTimers();
  xTaskCreatePinnedToCore(aircraftTimerTask, "aircraft_timers", 4096, nullptr, 1, &timerTaskHandle, 0);
}

static void modifyTimer(AircraftTimerState &t, int action) {
  if (timerMutex && xSemaphoreTake(timerMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
    if (action == 0) t.running = true;
    else if (action == 1) t.running = false;
    else if (action == 2) { t.elapsedSeconds = 0; t.running = false; timersDirty = true; }
    xSemaphoreGive(timerMutex);
  }
  if (action == 1 || action == 2) saveAircraftTimers(true);
}

static void drawTimerPanel(int y, const char *title, const AircraftTimerState &t) {
  lv_draw_rect_dsc_t box;
  lv_draw_rect_dsc_init(&box);
  box.bg_color = c565(DARK);
  box.bg_opa = LV_OPA_90;
  box.border_color = c565(t.running ? GREEN : WHITE);
  box.border_width = 3;
  box.radius = 18;
  lv_canvas_draw_rect(canvas, 24, y, LCD_H_RES - 48, 290, &box);

  char v[20], hms[20];
  formatAviationTimer(t.elapsedSeconds, v, sizeof(v));
  formatHms(t.elapsedSeconds, hms, sizeof(hms));
  drawText(48, y + 24, title, YELLOW, &lv_font_montserrat_24);
  drawText(48, y + 74, v, WHITE, &lv_font_montserrat_48);
  drawText(52, y + 138, hms, CYAN, &lv_font_montserrat_22);
  drawText(270, y + 148, t.running ? "RUNNING" : "STOPPED", t.running ? GREEN : RED, &lv_font_montserrat_16);

  drawButton(42,  y + 198, 118, 58, "START", GREEN, DARK);
  drawButton(181, y + 198, 118, 58, "STOP", RED, DARK);
  drawButton(320, y + 198, 118, 58, "RESET", WHITE, DARK);
}

static void renderTimersScreen() {
  AircraftTimerState e, f;
  if (timerMutex && xSemaphoreTake(timerMutex, pdMS_TO_TICKS(25)) == pdTRUE) {
    e = engineTimer;
    f = flightTimer;
    xSemaphoreGive(timerMutex);
  } else {
    e = engineTimer;
    f = flightTimer;
  }
  fillCanvas(BLACK);
  drawCenteredText(16, "TIMERS", YELLOW, &lv_font_montserrat_24);
  drawTimerPanel(58, "ENGINE TIMER", e);
  drawTimerPanel(392, "FLIGHT TIMER", f);
  drawButton(20, LCD_V_RES - 72, 198, 54, "< Previous", CYAN, DARK);
  drawButton(LCD_H_RES - 218, LCD_V_RES - 72, 198, 54, "Next >", CYAN, DARK);
  lv_obj_invalidate(canvas);
  lv_label_set_text(statusLabel, "Timers screen");
}

static void timersScreenTick(lv_timer_t *) {
  if (screenMode == SCREEN_TIMERS) renderTimersScreen();
}


static void loadPressureSettings() {
  pressurePrefs.begin("airpress", false);
  pressureState.currentHpa = pressurePrefs.getFloat("cur_hpa", 1013.25f);
  pressureState.qfeZeroHpa = pressurePrefs.getFloat("qfe_hpa", pressureState.currentHpa);
  pressureState.qnhHpa = pressurePrefs.getFloat("qnh_hpa", 1025.60f);
  pressureState.qnhZeroHpa = pressurePrefs.getFloat("qnh_zero", pressureState.currentHpa);
  pressureState.useQnh = pressurePrefs.getBool("use_qnh", false);
}

static void savePressureSettings(bool force = false) {
  if (!force && (!pressureDirty || millis() - lastPressureSaveMs < 5000)) return;
  PressureState ps;
  copyPressureSnapshot(ps, 25);
  pressurePrefs.putFloat("cur_hpa", ps.currentHpa);
  pressurePrefs.putFloat("qfe_hpa", ps.qfeZeroHpa);
  pressurePrefs.putFloat("qnh_hpa", ps.qnhHpa);
  pressurePrefs.putFloat("qnh_zero", ps.qnhZeroHpa);
  pressurePrefs.putBool("use_qnh", ps.useQnh);
  pressureDirty = false;
  lastPressureSaveMs = millis();
}

static float pressureAltitudeFt(float pressureHpa, float referenceHpa) {
  // Barometric altitude relative to the selected reference pressure.
  // Reference pressure itself displays as 0 ft.
  if (pressureHpa < 100.0f || referenceHpa < 100.0f) return 0.0f;
  return 145366.45f * (1.0f - powf(pressureHpa / referenceHpa, 0.190284f));
}

static void setDifferentialZeroFromCurrent() {
  if (differentialMutex && xSemaphoreTake(differentialMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
    differentialState.tarePa = differentialState.pressurePa;
    xSemaphoreGive(differentialMutex);
  }
}

static void renderDifferentialPressureScreen() {
  DifferentialPressureState ds;
  copyDifferentialSnapshot(ds, 10);
  const float deltaPa = ds.pressurePa - ds.tarePa;
  const float deltaKpa = deltaPa / 1000.0f;

  fillCanvas(BLACK);
  drawCenteredText(24, "DIFFERENTIAL PRESSURE", YELLOW, &lv_font_montserrat_24);

  char line[96];
  if (ds.sensorOk) {
    snprintf(line, sizeof(line), "WSEN-PDUS +/-1 kPa  I2C 0x%02X", ds.sensorAddr);
  } else {
    snprintf(line, sizeof(line), "WSEN-PDUS NOT DETECTED (0x78)");
  }
  drawCenteredText(72, line, ds.sensorOk ? GREEN : RED, &lv_font_montserrat_16);

  lv_draw_rect_dsc_t box;
  lv_draw_rect_dsc_init(&box);
  box.bg_color = c565(DARK);
  box.bg_opa = LV_OPA_90;
  box.border_color = c565(CYAN);
  box.border_width = 3;
  box.radius = 18;
  lv_canvas_draw_rect(canvas, 24, 126, LCD_H_RES - 48, 400, &box);

  drawCenteredText(158, "PRESSURE DIFFERENCE", WHITE, &lv_font_montserrat_22);
  snprintf(line, sizeof(line), "%+.1f Pa", deltaPa);
  drawCenteredText(226, line, ds.sensorOk ? GREEN : RED, &lv_font_montserrat_48);
  snprintf(line, sizeof(line), "%+.4f kPa", deltaKpa);
  drawCenteredText(304, line, CYAN, &lv_font_montserrat_24);
  snprintf(line, sizeof(line), "Tare       %+.1f Pa", ds.tarePa);
  drawCenteredText(378, line, WHITE, &lv_font_montserrat_20);
  snprintf(line, sizeof(line), "Raw PDUS   %+.1f Pa", ds.pressurePa);
  drawCenteredText(416, line, WHITE, &lv_font_montserrat_20);
  drawButton(60, 464, LCD_H_RES - 120, 62, "ZERO AT CURRENT PRESSURE", CYAN, DARK);

  drawCenteredText(570, "1 kPa range: +/-1000 Pa", YELLOW, &lv_font_montserrat_16);
  drawCenteredText(606, "QFE/QNH absolute pressure remains unchanged", WHITE, &lv_font_montserrat_16);
  drawButton(20, LCD_V_RES - 72, 198, 54, "< Previous", CYAN, DARK);
  drawButton(LCD_H_RES - 218, LCD_V_RES - 72, 198, 54, "Next >", CYAN, DARK);
  lv_obj_invalidate(canvas);
  lv_label_set_text(statusLabel, "Differential pressure screen");
}

static void renderPressureScreen() {
  PressureState ps;
  copyPressureSnapshot(ps, 10);

  fillCanvas(BLACK);
  drawCenteredText(16, "AIR PRESSURE", YELLOW, &lv_font_montserrat_24);

  char line[80];
  if (ps.sensorOk) {
    snprintf(line, sizeof(line), "PADS 0x%02X  %.2f hPa  %.1f C", ps.sensorAddr, ps.currentHpa, ps.temperatureC);
  } else {
    snprintf(line, sizeof(line), "PADS NOT FITTED - DEFAULT %.2f hPa", ps.currentHpa);
  }
  drawCenteredText(52, line, ps.sensorOk ? GREEN : RED, &lv_font_montserrat_16);

  lv_draw_rect_dsc_t box;
  lv_draw_rect_dsc_init(&box);
  box.bg_color = c565(DARK);
  box.bg_opa = LV_OPA_90;
  box.border_color = c565(ps.useQnh ? WHITE : GREEN);
  box.border_width = 3;
  box.radius = 18;
  lv_canvas_draw_rect(canvas, 24, 92, LCD_H_RES - 48, 240, &box);

  drawText(48, 116, "QFE  FIELD ZERO", YELLOW, &lv_font_montserrat_24);
  snprintf(line, sizeof(line), "ZERO REF %.2f hPa", ps.qfeZeroHpa);
  drawText(48, 162, line, WHITE, &lv_font_montserrat_22);
  snprintf(line, sizeof(line), "%+.0f ft", pressureAltitudeFt(ps.currentHpa, ps.qfeZeroHpa));
  drawText(48, 208, line, ps.useQnh ? WHITE : GREEN, &lv_font_montserrat_48);
  drawButton(48, 268, 172, 50, "USE QFE", GREEN, DARK);
  drawButton(248, 268, 184, 50, "SET ZERO", CYAN, DARK);

  lv_draw_rect_dsc_init(&box);
  box.bg_color = c565(DARK);
  box.bg_opa = LV_OPA_90;
  box.border_color = c565(ps.useQnh ? GREEN : WHITE);
  box.border_width = 3;
  box.radius = 18;
  lv_canvas_draw_rect(canvas, 24, 360, LCD_H_RES - 48, 288, &box);

  drawText(48, 384, "QNH  ALTIMETER SET", YELLOW, &lv_font_montserrat_24);
  snprintf(line, sizeof(line), "SETTING %.1f hPa", ps.qnhHpa);
  drawText(48, 430, line, WHITE, &lv_font_montserrat_24);
  snprintf(line, sizeof(line), "ZERO REF %.2f hPa", ps.qnhZeroHpa);
  drawText(48, 456, line, WHITE, &lv_font_montserrat_16);
  snprintf(line, sizeof(line), "%+.0f ft", pressureAltitudeFt(ps.currentHpa, ps.qnhZeroHpa));
  drawText(48, 488, line, ps.useQnh ? GREEN : WHITE, &lv_font_montserrat_48);
  drawButton(48, 550, 92, 50, "-1", WHITE, DARK);
  drawButton(154, 550, 92, 50, "+1", WHITE, DARK);
  drawButton(260, 550, 82, 50, "-.1", WHITE, DARK);
  drawButton(356, 550, 82, 50, "+.1", WHITE, DARK);
  drawButton(48, 608, 390, 50, "USE QNH", GREEN, DARK);

  drawText(32, 676, ps.useQnh ? "ACTIVE: QNH" : "ACTIVE: QFE", ps.useQnh ? GREEN : CYAN, &lv_font_montserrat_20);
  drawButton(280, 666, 158, 48, "DIFF", CYAN, DARK);
  drawButton(20, LCD_V_RES - 72, 198, 54, "< Previous", CYAN, DARK);
  drawButton(LCD_H_RES - 218, LCD_V_RES - 72, 198, 54, "Next >", CYAN, DARK);
  lv_obj_invalidate(canvas);
  lv_label_set_text(statusLabel, "Pressure screen");
}

static void acceptQnhSetting() {
  // User requirement: after setting/adjusting QNH, the current aircraft position
  // must read as 0 ft. Store the live pressure as the QNH zero reference and
  // only use future pressure changes to move the displayed height.
  if (pressureMutex && xSemaphoreTake(pressureMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
    pressureState.qnhZeroHpa = pressureState.currentHpa;
    pressureState.useQnh = true;
    pressureDirty = true;
    xSemaphoreGive(pressureMutex);
  } else {
    pressureState.qnhZeroHpa = pressureState.currentHpa;
    pressureState.useQnh = true;
    pressureDirty = true;
  }
  savePressureSettings(true);
}

static void setQfeZeroFromCurrent() {
  if (pressureMutex && xSemaphoreTake(pressureMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
    pressureState.qfeZeroHpa = pressureState.currentHpa;
    pressureState.useQnh = false;
    pressureDirty = true;
    xSemaphoreGive(pressureMutex);
  } else {
    pressureState.qfeZeroHpa = pressureState.currentHpa;
    pressureState.useQnh = false;
    pressureDirty = true;
  }
  savePressureSettings(true);
}

static void useQfeMode() {
  if (pressureMutex && xSemaphoreTake(pressureMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
    pressureState.useQnh = false;
    pressureDirty = true;
    xSemaphoreGive(pressureMutex);
  } else {
    pressureState.useQnh = false;
    pressureDirty = true;
  }
  savePressureSettings(true);
}

static void adjustQnh(float deltaHpa) {
  if (pressureMutex && xSemaphoreTake(pressureMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
    pressureState.qnhHpa += deltaHpa;
    if (pressureState.qnhHpa < 800.0f) pressureState.qnhHpa = 800.0f;
    if (pressureState.qnhHpa > 1100.0f) pressureState.qnhHpa = 1100.0f;
    xSemaphoreGive(pressureMutex);
  } else {
    pressureState.qnhHpa += deltaHpa;
    if (pressureState.qnhHpa < 800.0f) pressureState.qnhHpa = 800.0f;
    if (pressureState.qnhHpa > 1100.0f) pressureState.qnhHpa = 1100.0f;
  }
  acceptQnhSetting();
}


static void drawVerticalBatteryGauge(int x, int y, int w, int h, float pct) {
  pct = clampfLocal(pct, 0.0f, 100.0f);

  lv_draw_rect_dsc_t body;
  lv_draw_rect_dsc_init(&body);
  body.bg_color = c565(BLACK);
  body.bg_opa = LV_OPA_60;
  body.border_color = c565(WHITE);
  body.border_width = 5;
  body.radius = 16;
  lv_canvas_draw_rect(canvas, x, y, w, h, &body);

  // Battery terminal at the top for a vertical battery.
  lv_draw_rect_dsc_t cap;
  lv_draw_rect_dsc_init(&cap);
  cap.bg_color = c565(WHITE);
  cap.bg_opa = LV_OPA_100;
  cap.radius = 5;
  lv_canvas_draw_rect(canvas, x + w / 3, y - 16, w / 3, 14, &cap);

  const int cells = 6;
  const int gap = 6;
  int innerX = x + 12;
  int innerY = y + 12;
  int innerW = w - 24;
  int innerH = h - 24;
  int cellH = (innerH - (cells - 1) * gap) / cells;
  int litCells = (int)((pct + 16.6f) / 16.666f);
  if (litCells < 0) litCells = 0;
  if (litCells > cells) litCells = cells;
  uint16_t fillColor = pct < 20.0f ? RED : (pct < 45.0f ? YELLOW : GREEN);

  for (int i = 0; i < cells; ++i) {
    // i=0 is bottom cell, so draw from bottom upwards.
    int cy = innerY + innerH - (i + 1) * cellH - i * gap;
    lv_draw_rect_dsc_t cell;
    lv_draw_rect_dsc_init(&cell);
    cell.bg_color = c565(i < litCells ? fillColor : DARK);
    cell.bg_opa = LV_OPA_90;
    cell.border_color = c565(0x4208);
    cell.border_width = 1;
    cell.radius = 7;
    lv_canvas_draw_rect(canvas, innerX, cy, innerW, cellH, &cell);
  }
}

static void drawVerticalTrimIndicator(int x, int y, int w, int h, float pct) {
  pct = clampfLocal(pct, 0.0f, 100.0f);

  lv_draw_rect_dsc_t rail;
  lv_draw_rect_dsc_init(&rail);
  rail.bg_color = c565(DARK);
  rail.bg_opa = LV_OPA_90;
  rail.border_color = c565(WHITE);
  rail.border_width = 4;
  rail.radius = 16;
  lv_canvas_draw_rect(canvas, x, y, w, h, &rail);

  // Centre line and scale ticks. Low voltage at bottom, high voltage at top.
  drawLine(x + w / 2, y + 18, x + w / 2, y + h - 18, CYAN, 3);
  for (int i = 0; i <= 4; ++i) {
    int ty = y + h - 20 - (i * (h - 40) / 4);
    drawLine(x + 22, ty, x + w - 22, ty, i == 2 ? CYAN : WHITE, i == 2 ? 3 : 2);
  }

  int py = y + h - 20 - (int)(pct / 100.0f * (h - 40));
  lv_draw_rect_dsc_t ptr;
  lv_draw_rect_dsc_init(&ptr);
  ptr.bg_color = c565(YELLOW);
  ptr.bg_opa = LV_OPA_100;
  ptr.border_color = c565(WHITE);
  ptr.border_width = 2;
  ptr.radius = 10;
  lv_canvas_draw_rect(canvas, x - 10, py - 14, w + 20, 28, &ptr);
}

static void renderEnvScreen() {
  EnvState es;
  copyEnvSnapshot(es, 0);
  fillCanvas(BLACK);
  drawCenteredText(32, "TEMPERATURE & HUMIDITY", YELLOW, &lv_font_montserrat_24);
  char line[120];
  snprintf(line, sizeof(line), "TIDS %s%s0x%02X   HIDS %s%s0x%02X",
           es.tidsOk ? "OK " : "MISSING ", es.tidsOk ? "" : "", es.tidsAddr,
           es.hidsOk ? "OK " : "MISSING ", es.hidsOk ? "" : "", es.hidsAddr);
  drawCenteredText(70, line, (es.tidsOk || es.hidsOk) ? GREEN : RED, &lv_font_montserrat_16);

  lv_draw_rect_dsc_t box;
  lv_draw_rect_dsc_init(&box);
  box.bg_color = c565(DARK);
  box.bg_opa = LV_OPA_90;
  box.border_color = c565(CYAN);
  box.border_width = 3;
  box.radius = 18;
  lv_canvas_draw_rect(canvas, 26, 120, LCD_H_RES - 52, 210, &box);
  drawText(52, 146, "TEMPERATURE", WHITE, &lv_font_montserrat_24);
  snprintf(line, sizeof(line), "%.1f C", es.temperatureC);
  drawText(68, 204, line, es.tidsOk || es.hidsOk ? GREEN : RED, &lv_font_montserrat_48);
  drawText(56, 286, es.tidsOk ? "Source: WSEN-TIDS" : (es.hidsOk ? "Source: WSEN-HIDS" : "No temperature sensor"), CYAN, &lv_font_montserrat_16);

  lv_draw_rect_dsc_init(&box);
  box.bg_color = c565(DARK);
  box.bg_opa = LV_OPA_90;
  box.border_color = c565(GREEN);
  box.border_width = 3;
  box.radius = 18;
  lv_canvas_draw_rect(canvas, 26, 370, LCD_H_RES - 52, 210, &box);
  drawText(52, 396, "HUMIDITY", WHITE, &lv_font_montserrat_24);
  snprintf(line, sizeof(line), "%.1f %%RH", es.humidityPct);
  drawTextWidth(68, 454, LCD_H_RES - 110, line, es.hidsOk ? GREEN : RED, &lv_font_montserrat_48);
  drawText(56, 536, es.hidsOk ? "Source: WSEN-HIDS" : "No humidity sensor", CYAN, &lv_font_montserrat_16);

  if (es.lastReadMs > 0) {
    snprintf(line, sizeof(line), "Last read %lu ms ago", (unsigned long)(millis() - es.lastReadMs));
    drawCenteredText(632, line, WHITE, &lv_font_montserrat_16);
  }
  drawButton(20, LCD_V_RES - 72, 198, 54, "< Previous", CYAN, DARK);
  drawButton(LCD_H_RES - 218, LCD_V_RES - 72, 198, 54, "Next >", CYAN, DARK);
  lv_obj_invalidate(canvas);
  lv_label_set_text(statusLabel, "Environment screen");
}

static void renderBatteryScreen() {
  AnalogState as;
  copyAnalogSnapshot(as, 0);
  fillCanvas(BLACK);
  drawCenteredText(32, "BATTERY VOLTAGE", YELLOW, &lv_font_montserrat_24);

  char line[96];
  if (isAdcPinEnabled(BATTERY_ADC_PIN)) {
    snprintf(line, sizeof(line), "Battery ADC GPIO%d   range 0-%.0f V", BATTERY_ADC_PIN, BATTERY_FULL_SCALE_VOLTS);
  } else {
    snprintf(line, sizeof(line), "Battery ADC disabled - set BATTERY_ADC_PIN in app_config.h");
  }
  drawCenteredText(70, line, CYAN, &lv_font_montserrat_16);

  uint16_t color = as.batteryPct < 20.0f ? RED : (as.batteryPct < 45.0f ? YELLOW : GREEN);
  lv_draw_rect_dsc_t box;
  lv_draw_rect_dsc_init(&box);
  box.bg_color = c565(DARK);
  box.bg_opa = LV_OPA_90;
  box.border_color = c565(color);
  box.border_width = 3;
  box.radius = 22;
  lv_canvas_draw_rect(canvas, 26, 112, LCD_H_RES - 52, 560, &box);

  drawVerticalBatteryGauge(165, 205, 150, 350, as.batteryPct);
  snprintf(line, sizeof(line), "%.2f V", as.batteryVolts);
  drawCenteredText(585, line, color, &lv_font_montserrat_48);
  snprintf(line, sizeof(line), "%.0f%%", as.batteryPct);
  drawCenteredText(640, line, color, &lv_font_montserrat_24);

  drawButton(20, LCD_V_RES - 72, 198, 54, "< Previous", CYAN, DARK);
  drawButton(LCD_H_RES - 218, LCD_V_RES - 72, 198, 54, "Next >", CYAN, DARK);
  lv_obj_invalidate(canvas);
  lv_label_set_text(statusLabel, "Battery screen");
}

static void renderTrimScreen() {
  AnalogState as;
  copyAnalogSnapshot(as, 0);
  fillCanvas(BLACK);
  drawCenteredText(32, "TRIM POSITION", YELLOW, &lv_font_montserrat_24);

  char line[96];
  if (isAdcPinEnabled(TRIM_ADC_PIN)) {
    snprintf(line, sizeof(line), "Trim ADC GPIO%d   range 0-%.0f V", TRIM_ADC_PIN, TRIM_FULL_SCALE_VOLTS);
  } else {
    snprintf(line, sizeof(line), "Trim ADC disabled - set TRIM_ADC_PIN in app_config.h");
  }
  drawCenteredText(70, line, CYAN, &lv_font_montserrat_16);

  lv_draw_rect_dsc_t box;
  lv_draw_rect_dsc_init(&box);
  box.bg_color = c565(DARK);
  box.bg_opa = LV_OPA_90;
  box.border_color = c565(YELLOW);
  box.border_width = 3;
  box.radius = 22;
  lv_canvas_draw_rect(canvas, 26, 112, LCD_H_RES - 52, 560, &box);

  drawTextWidth(80, 145, 180, "NOSE UP", WHITE, &lv_font_montserrat_20);
  drawTextWidth(68, 610, 210, "NOSE DOWN", WHITE, &lv_font_montserrat_20);
  drawVerticalTrimIndicator(315, 170, 85, 430, as.trimPct);

  snprintf(line, sizeof(line), "%.2f V", as.trimVolts);
  drawTextWidth(64, 305, 220, line, YELLOW, &lv_font_montserrat_48);
  snprintf(line, sizeof(line), "%.0f%%", as.trimPct);
  drawTextWidth(88, 365, 180, line, YELLOW, &lv_font_montserrat_24);

  drawButton(20, LCD_V_RES - 72, 198, 54, "< Previous", CYAN, DARK);
  drawButton(LCD_H_RES - 218, LCD_V_RES - 72, 198, 54, "Next >", CYAN, DARK);
  lv_obj_invalidate(canvas);
  lv_label_set_text(statusLabel, "Trim screen");
}

static void renderCalibrationScreen() {
  const int W = LCD_H_RES, H = LCD_V_RES;
  fillCanvas(BLACK);
  drawText(40, 40, "CALIBRATION", YELLOW, &lv_font_montserrat_22);

  AttitudeState calState = attitude.state();
  uint16_t statusColor = calState.calibrated ? 0x07E0 : RED;
  drawText(40, 72, "CALIBRATION STATUS", WHITE, &lv_font_montserrat_16);
  drawText(244, 72, calState.calibrated ? "VALID" : "NOT CALIBRATED", statusColor, &lv_font_montserrat_16);

  if (calMode != CAL_NONE) {
    lv_draw_rect_dsc_t box;
    lv_draw_rect_dsc_init(&box);
    box.bg_color = c565(0x2104);
    box.bg_opa = LV_OPA_90;
    box.border_color = c565(YELLOW);
    box.border_width = 3;
    box.radius = 14;
    lv_canvas_draw_rect(canvas, 40, 82, W - 80, 58, &box);
    drawText(58, 100, calModeText(), YELLOW, &lv_font_montserrat_20);
  }

  drawButton(40, 160, W - 80, 78, "ZERO LEVEL + TURN", YELLOW, 0x2104);
  drawText(58, 248, "Installed level: zeros pitch, roll and turn rate.", CYAN, &lv_font_montserrat_14);

  drawButton(40, 292, W - 80, 78, "ZERO TURN RATE", YELLOW, 0x2104);
  drawText(58, 380, "Keep unit still: zeros gyro turn bias only.", CYAN, &lv_font_montserrat_14);

  drawButton(40, 424, W - 80, 78, "FULL CALIBRATION", YELLOW, 0x2104);
  drawText(58, 512, "Wizard samples level, pitch up/down, roll left/right.", CYAN, &lv_font_montserrat_14);

  drawButton(40, 556, W - 80, 78, "RESET CALIBRATION", WHITE, 0x2104);

  drawButton(RETURN_BTN_X, RETURN_BTN_Y, RETURN_BTN_W, RETURN_BTN_H, "RETURN TO ATTITUDE", CYAN, 0x2104);

  drawText(40, H - 28, statusText.c_str(), CYAN, &lv_font_montserrat_14);
  lv_obj_invalidate(canvas);
  lv_label_set_text(statusLabel, "Calibration screen");
}


static void drawTurnRateScale(float turnRateDps) {
  const int W = LCD_H_RES;
  const int H = LCD_V_RES;
  const int cx = W / 2;
  const int y = H - 64;
  const int half = 150;
  const float fullScale = 24.0f;      // +/-24 deg/s shown on full scale; less sensitive marker
  const float standardRate = 3.0f;    // aviation standard-rate turn

  drawText(cx - 72, y - 46, "TURN RATE", WHITE, &lv_font_montserrat_16);
  drawLine(cx - half, y, cx + half, y, WHITE, 2);

  for (int i = -24; i <= 24; i += 6) {
    int x = cx + (int)((float)i / fullScale * half);
    int len = (i == 0) ? 24 : 18;
    drawLine(x, y - len / 2, x, y + len / 2, WHITE, 2);
  }

  drawText(cx - half - 18, y + 18, "R", WHITE, &lv_font_montserrat_14);
  drawText(cx - 6,       y + 18, "0", WHITE, &lv_font_montserrat_14);
  drawText(cx + half + 8, y + 18, "L", WHITE, &lv_font_montserrat_14);
  drawText(cx - 50, y + 18, "3", WHITE, &lv_font_montserrat_14);
  drawText(cx + 42, y + 18, "3", WHITE, &lv_font_montserrat_14);

  float clamped = turnRateDps;
  if (clamped > fullScale) clamped = fullScale;
  if (clamped < -fullScale) clamped = -fullScale;
  int px = cx + (int)(clamped / fullScale * half);

  lv_point_t ptr[4] = {
    {(lv_coord_t)px,       (lv_coord_t)(y - 24)},
    {(lv_coord_t)(px - 12),(lv_coord_t)(y - 4)},
    {(lv_coord_t)(px + 12),(lv_coord_t)(y - 4)},
    {(lv_coord_t)px,       (lv_coord_t)(y - 24)}
  };
  lv_draw_line_dsc_t d;
  lv_draw_line_dsc_init(&d);
  d.color = c565(YELLOW);
  d.width = 4;
  d.round_start = 1;
  d.round_end = 1;
  lv_canvas_draw_line(canvas, ptr, 4, &d);
}

static void renderAttitude() {
  AttitudeState s = attitude.state();
  const int W = LCD_H_RES, H = LCD_V_RES;
  const int cx = W / 2;
  const int cy = H / 2;
  float rollRad = s.roll_deg * DEG_TO_RAD;
  float cr = cosf(rollRad), sr = sinf(rollRad);
  float pitchPx = s.pitch_deg * PITCH_PIXELS_PER_DEG;

  // Moving horizon: for each screen pixel, rotate back into horizon coordinates.
  // This is a large 480x800 fill, so yield periodically to avoid watchdog resets.
  for (int y=0; y<H; ++y) {
    lv_color_t *row = canvas_buf + y * W;
    float dy = y - cy;
    for (int x=0; x<W; ++x) {
      float dx = x - cx;
      float yh = -dx * sr + dy * cr - pitchPx;
      row[x].full = (yh < 0) ? SKY : GND;
    }
    if ((y % RENDER_YIELD_EVERY_ROWS) == 0) {
      yield();
    }
  }

  int x1,y1,x2,y2;
  horizonToScreen(-900, 0, rollRad, pitchPx, cx, cy, x1, y1);
  horizonToScreen( 900, 0, rollRad, pitchPx, cx, cy, x2, y2);
  drawLine(x1,y1,x2,y2,WHITE,4);
  drawPitchLadder(s.pitch_deg, s.roll_deg, cx, cy);
  drawCircleArcTicks(cx, cy, min(W,H)/2 - 25, s.roll_deg);
  drawAircraftSymbol(cx, cy, s.calibrated);

  char b[64];
  snprintf(b, sizeof(b), "PITCH %+05.1f", s.pitch_deg); drawText(14, 18, b, WHITE, &lv_font_montserrat_20);
  snprintf(b, sizeof(b), "ROLL  %+05.1f", s.roll_deg);  drawText(14, 44, b, WHITE, &lv_font_montserrat_20);
  snprintf(b, sizeof(b), "TURN  %+05.1f/s", s.turn_rate_dps); drawText(14, 70, b, WHITE, &lv_font_montserrat_20);
  if (imu.accelOnlyFallback()) drawText(14, 96, "ITDS ACCEL ONLY", YELLOW, &lv_font_montserrat_16);
  drawTurnRateScale(s.turn_rate_dps);

#if ENABLE_TOUCH_INPUT
  const bool calVisible = calButtonVisibleNow();
  if (calVisible) {
    drawButton(CAL_BTN_X, CAL_BTN_Y, CAL_BTN_W, CAL_BTN_H, "CAL", YELLOW, 0x2104);
  }

  // Keep the nav buttons tight to the top once CAL is hidden. This leaves a
  // larger uninterrupted attitude/horizon area for normal running.
  drawButton(SIDE_BTN_X, shiftedSideButtonY(0, calVisible), SIDE_BTN_W, SIDE_BTN_H, "TMR", CYAN, 0x2104);
  drawButton(SIDE_BTN_X, shiftedSideButtonY(1, calVisible), SIDE_BTN_W, SIDE_BTN_H, "QFE", GREEN, 0x2104);
  drawButton(SIDE_BTN_X, shiftedSideButtonY(2, calVisible), SIDE_BTN_W, SIDE_BTN_H, "ENV", CYAN, 0x2104);
  drawButton(SIDE_BTN_X, shiftedSideButtonY(3, calVisible), SIDE_BTN_W, SIDE_BTN_H, "BAT", YELLOW, 0x2104);
#endif

  lv_obj_invalidate(canvas);
  lv_label_set_text(statusLabel, "");
}

static Vec3 averageSamples(uint16_t n, bool show = true) {
  Vec3 a{0,0,0}, g{0,0,0};
  uint16_t count = 0;
  for (uint16_t i=0; i<n; ++i) {
    ImuSample s;
    if (imu.read(s)) {
      a = vecAdd(a, {s.ax_g, s.ay_g, s.az_g});
      g = vecAdd(g, {s.gx_dps, s.gy_dps, s.gz_dps});
      count++;
    }
    if (show && (i % 20 == 0)) { lv_timer_handler(); delay(1); }
    delay(5);
  }
  if (count == 0) return {0,0,1};
  cGyro = vecScale(g, 1.0f / count);
  return vecScale(a, 1.0f / count);
}

static void quickZero() {
  statusText = "Hold installed level: zero level + turn";
  renderAttitude(); lv_timer_handler(); delay(300);
  Vec3 avg = averageSamples(250);
  attitude.quickZero(avg, cGyro);
  statusText = "Level and turn-rate zero saved";
}

static void zeroTurnRate() {
  statusText = "Keep unit still: zeroing turn rate";
  if (screenMode == SCREEN_CALIBRATION) renderCalibrationScreen(); else renderAttitude();
  lv_timer_handler(); delay(300);
  averageSamples(250);
  attitude.zeroTurnRate(cGyro);
  statusText = "Turn-rate zero saved";
}

static void fullCalStep(CalMode mode, const char *msg, Vec3 &dest) {
  calMode = mode;
  statusText = msg;
  renderCalibrationScreen();
  lv_timer_handler();
  Serial.println(msg);
  delay(2200); // gives the operator time to position the unit
  dest = averageSamples(300);
}

static void fullCalibration() {
  Serial.println("Full calibration wizard starting");
  fullCalStep(CAL_FULL_LEVEL, "CAL 1/5: hold LEVEL", cLevel);
  fullCalStep(CAL_FULL_UP, "CAL 2/5: pitch NOSE UP 30-45", cUp);
  fullCalStep(CAL_FULL_DOWN, "CAL 3/5: pitch NOSE DOWN 30-45", cDown);
  fullCalStep(CAL_FULL_RIGHT, "CAL 4/5: roll RIGHT 30-45", cRight);
  fullCalStep(CAL_FULL_LEFT, "CAL 5/5: roll LEFT 30-45", cLeft);
  calMode = CAL_NONE;
  attitude.fullCalibration(cLevel, cUp, cDown, cRight, cLeft, cGyro);
  statusText = "Full calibration saved to NVS";
  Serial.println("Full calibration saved");
}


static void renderCurrentScreen() {
  switch (screenMode) {
    case SCREEN_ATTITUDE: renderAttitude(); break;
    case SCREEN_CALIBRATION: renderCalibrationScreen(); break;
    case SCREEN_TIMERS: renderTimersScreen(); break;
    case SCREEN_PRESSURE: renderPressureScreen(); break;
    case SCREEN_DIFF_PRESSURE: renderDifferentialPressureScreen(); break;
    case SCREEN_ENV: renderEnvScreen(); break;
    case SCREEN_BATTERY: renderBatteryScreen(); break;
    case SCREEN_TRIM: renderTrimScreen(); break;
    default: renderBootScreen(imuOk, bootSensorDetected("WSEN-PADS")); break;
  }
}

static void gotoNextScreen() {
  switch (screenMode) {
    case SCREEN_CALIBRATION: screenMode = SCREEN_TIMERS; break;
    case SCREEN_TIMERS: screenMode = SCREEN_PRESSURE; break;
    case SCREEN_PRESSURE: screenMode = SCREEN_DIFF_PRESSURE; break;
    case SCREEN_DIFF_PRESSURE: screenMode = SCREEN_ENV; break;
    case SCREEN_ENV: screenMode = SCREEN_BATTERY; break;
    case SCREEN_BATTERY: screenMode = SCREEN_TRIM; break;
    case SCREEN_TRIM: screenMode = SCREEN_ATTITUDE; break;
    default: screenMode = SCREEN_ATTITUDE; break;
  }
  navButtonsArmed = false;
  renderCurrentScreen();
}

static void gotoPrevScreen() {
  switch (screenMode) {
    case SCREEN_TIMERS: screenMode = SCREEN_CALIBRATION; break;
    case SCREEN_PRESSURE: screenMode = SCREEN_TIMERS; break;
    case SCREEN_DIFF_PRESSURE: screenMode = SCREEN_PRESSURE; break;
    case SCREEN_ENV: screenMode = SCREEN_DIFF_PRESSURE; break;
    case SCREEN_BATTERY: screenMode = SCREEN_ENV; break;
    case SCREEN_TRIM: screenMode = SCREEN_BATTERY; break;
    default: screenMode = SCREEN_ATTITUDE; break;
  }
  navButtonsArmed = false;
  renderCurrentScreen();
}

static void handleInputs() {
#if ENABLE_SERIAL_COMMANDS
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'z' || c == 'Z') quickZero();
    if (c == 'c' || c == 'C') fullCalibration();
    if (c == 't' || c == 'T') zeroTurnRate();
    if (c == 'r' || c == 'R') { attitude.clearCalibration(); statusText = "Calibration erased"; }
    if (c == 'n' || c == 'N') { screenMode = (screenMode == SCREEN_TIMERS) ? SCREEN_ATTITUDE : SCREEN_TIMERS; }
    if (c == 'p' || c == 'P') { screenMode = (screenMode == SCREEN_PRESSURE) ? SCREEN_ATTITUDE : SCREEN_PRESSURE; }
    if (c == 'd' || c == 'D') { screenMode = (screenMode == SCREEN_DIFF_PRESSURE) ? SCREEN_ATTITUDE : SCREEN_DIFF_PRESSURE; }
    if (c == 'e' || c == 'E') { screenMode = (screenMode == SCREEN_ENV) ? SCREEN_ATTITUDE : SCREEN_ENV; }
    if (c == 'a' || c == 'A') { screenMode = (screenMode == SCREEN_BATTERY) ? SCREEN_ATTITUDE : SCREEN_BATTERY; }
    if (c == 'b' || c == 'B') { screenMode = (screenMode == SCREEN_BATTERY) ? SCREEN_ATTITUDE : SCREEN_BATTERY; }
    if (c == 'r' || c == 'R') { screenMode = (screenMode == SCREEN_TRIM) ? SCREEN_ATTITUDE : SCREEN_TRIM; }
  }
#endif
#if ENABLE_TOUCH_INPUT
  uint16_t x, y;
  bool down = touch.getTouch(&x, &y);
  uint32_t now = millis();

  if (!down && !touchWasDown && !navButtonsArmed && (now - navReleaseStartMs) >= NAV_RELEASE_DEBOUNCE_MS) {
    navButtonsArmed = true;
  }

  if (down) {
    touchLastX = x;
    touchLastY = y;
    if (!touchWasDown) {
      touchStartX = x;
      touchStartY = y;
      touchStartMs = now;
      Serial.printf("TOUCH DOWN x=%u y=%u screen=%s\n", x, y, screenName(screenMode));
    } else if (now - lastTouchPrintMs > 250) {
      Serial.printf("TOUCH MOVE x=%u y=%u dx=%d dy=%d\n", x, y, (int)x - (int)touchStartX, (int)y - (int)touchStartY);
      lastTouchPrintMs = now;
    }
    touchWasDown = true;
  } else if (touchWasDown) {
    navReleaseStartMs = now;
    x = touchLastX;
    y = touchLastY;
    int dx = (int)x - (int)touchStartX;
    int dy = (int)y - (int)touchStartY;
    uint32_t held = now - touchStartMs;
    Serial.printf("TOUCH UP x=%u y=%u dx=%d dy=%d held=%lu ms\n", x, y, dx, dy, (unsigned long)held);

    bool tap = (abs(dx) < 30 && abs(dy) < 30 && held < 1200);

    bool calVisible = calButtonVisibleNow();
    bool calButtonTap = calVisible && tap && screenMode == SCREEN_ATTITUDE &&
                        inRect(x, y, CAL_BTN_X, CAL_BTN_Y, CAL_BTN_W, CAL_BTN_H);
    bool timersButtonTap = tap && screenMode == SCREEN_ATTITUDE &&
                           inRect(x, y, SIDE_BTN_X, shiftedSideButtonY(0, calVisible), SIDE_BTN_W, SIDE_BTN_H);
    bool pressureButtonTap = tap && screenMode == SCREEN_ATTITUDE &&
                             inRect(x, y, SIDE_BTN_X, shiftedSideButtonY(1, calVisible), SIDE_BTN_W, SIDE_BTN_H);
    bool envButtonTap = tap && screenMode == SCREEN_ATTITUDE &&
                        inRect(x, y, SIDE_BTN_X, shiftedSideButtonY(2, calVisible), SIDE_BTN_W, SIDE_BTN_H);
    bool analogButtonTap = tap && screenMode == SCREEN_ATTITUDE &&
                           inRect(x, y, SIDE_BTN_X, shiftedSideButtonY(3, calVisible), SIDE_BTN_W, SIDE_BTN_H);

    if (screenMode == SCREEN_ATTITUDE && analogButtonTap) {
      screenMode = SCREEN_BATTERY;
      renderBatteryScreen();
    } else if (screenMode == SCREEN_ATTITUDE && envButtonTap) {
      screenMode = SCREEN_ENV;
      renderEnvScreen();
    } else if (screenMode == SCREEN_ATTITUDE && pressureButtonTap) {
      screenMode = SCREEN_PRESSURE;
      renderPressureScreen();
    } else if (screenMode == SCREEN_ATTITUDE && timersButtonTap) {
      screenMode = SCREEN_TIMERS;
      renderTimersScreen();
    } else if (screenMode == SCREEN_ATTITUDE && calButtonTap) {
      screenMode = SCREEN_CALIBRATION;
      statusText = "Calibration screen";
      Serial.println("CAL BUTTON: calibration screen");
      renderCalibrationScreen();
    } else if (screenMode == SCREEN_CALIBRATION && tap &&
               x >= RETURN_BTN_X && x <= (RETURN_BTN_X + RETURN_BTN_W) &&
               y >= RETURN_BTN_Y && y <= (RETURN_BTN_Y + RETURN_BTN_H)) {
      screenMode = SCREEN_ATTITUDE;
      statusText = "";
      calMode = CAL_NONE;
      calButtonWindowStartMs = millis();
      Serial.println("RETURN BUTTON: attitude screen");
      renderAttitude();
    } else if (screenMode == SCREEN_CALIBRATION && tap) {
      if (y >= 160 && y <= 238) {
        Serial.println("CAL TOUCH: zero level + turn");
        quickZero();
        renderCalibrationScreen();
      } else if (y >= 292 && y <= 370) {
        Serial.println("CAL TOUCH: zero turn rate");
        zeroTurnRate();
        renderCalibrationScreen();
      } else if (y >= 424 && y <= 502) {
        Serial.println("CAL TOUCH: full calibration");
        fullCalibration();
        renderCalibrationScreen();
      } else if (y >= 556 && y <= 634) {
        Serial.println("CAL TOUCH: reset calibration");
        attitude.clearCalibration();
        statusText = "Calibration erased";
        renderCalibrationScreen();
      }
    } else if (screenMode == SCREEN_PRESSURE && tap) {
      if (y >= 268 && y <= 318) {
        if (x >= 48 && x <= 220) { useQfeMode(); }
        else if (x >= 248 && x <= 432) { setQfeZeroFromCurrent(); }
        renderPressureScreen();
      } else if (y >= 550 && y <= 600) {
        if (x >= 48 && x <= 140) adjustQnh(-1.0f);
        else if (x >= 154 && x <= 246) adjustQnh(1.0f);
        else if (x >= 260 && x <= 342) adjustQnh(-0.1f);
        else if (x >= 356 && x <= 438) adjustQnh(0.1f);
        renderPressureScreen();
      } else if (y >= 608 && y <= 658) {
        if (x >= 48 && x <= 438) { acceptQnhSetting(); renderPressureScreen(); }
      } else if (y >= 666 && y <= 714 && x >= 280 && x <= 438) {
        screenMode = SCREEN_DIFF_PRESSURE;
        navButtonsArmed = false;
        renderDifferentialPressureScreen();
      } else if (navButtonsArmed && y >= LCD_V_RES - 72 && y <= LCD_V_RES - 18) {
        if (x <= 218) gotoPrevScreen();
        else if (x >= LCD_H_RES - 218) gotoNextScreen();
      }
    } else if (screenMode == SCREEN_DIFF_PRESSURE && tap) {
      if (y >= 464 && y <= 526 && x >= 60 && x <= (LCD_H_RES - 60)) {
        setDifferentialZeroFromCurrent();
        renderDifferentialPressureScreen();
      } else if (navButtonsArmed && y >= LCD_V_RES - 72 && y <= LCD_V_RES - 18) {
        if (x <= 218) gotoPrevScreen();
        else if (x >= LCD_H_RES - 218) gotoNextScreen();
      }
    } else if (screenMode == SCREEN_TIMERS && tap) {
      if (y >= 256 && y <= 314) {
        if (x >= 42 && x <= 160) modifyTimer(engineTimer, 0);
        else if (x >= 181 && x <= 299) modifyTimer(engineTimer, 1);
        else if (x >= 320 && x <= 438) modifyTimer(engineTimer, 2);
        renderTimersScreen();
      } else if (y >= 590 && y <= 648) {
        if (x >= 42 && x <= 160) modifyTimer(flightTimer, 0);
        else if (x >= 181 && x <= 299) modifyTimer(flightTimer, 1);
        else if (x >= 320 && x <= 438) modifyTimer(flightTimer, 2);
        renderTimersScreen();
      } else if (navButtonsArmed && y >= LCD_V_RES - 72 && y <= LCD_V_RES - 18) {
        if (x <= 218) gotoPrevScreen();
        else if (x >= LCD_H_RES - 218) gotoNextScreen();
      }
    } else if ((screenMode == SCREEN_ENV || screenMode == SCREEN_BATTERY || screenMode == SCREEN_TRIM) && tap) {
      if (navButtonsArmed && y >= LCD_V_RES - 72 && y <= LCD_V_RES - 18) {
        if (x <= 218) gotoPrevScreen();
        else if (x >= LCD_H_RES - 218) gotoNextScreen();
      }
    } else if (navButtonsArmed && tap && y >= LCD_V_RES - 72 && y <= LCD_V_RES - 18) {
      if (x <= 218) gotoPrevScreen();
      else if (x >= LCD_H_RES - 218) gotoNextScreen();
    }
    touchWasDown = false;
  }
#endif
}

static void setupLvgl() {
  lv_init();
  size_t displayBufferPixels = LCD_H_RES * 80;
  lv_buf0 = (lv_color_t *)heap_caps_malloc(displayBufferPixels * sizeof(lv_color_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  lv_buf1 = (lv_color_t *)heap_caps_malloc(displayBufferPixels * sizeof(lv_color_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  canvas_buf = (lv_color_t *)heap_caps_malloc(LV_CANVAS_BUF_SIZE_TRUE_COLOR(LCD_H_RES, LCD_V_RES), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!lv_buf0 || !lv_buf1 || !canvas_buf) {
    Serial.println("PSRAM allocation failed");
    while (true) delay(1000);
  }
  lv_disp_draw_buf_init(&draw_buf, lv_buf0, lv_buf1, displayBufferPixels);
  static lv_disp_drv_t disp_drv;
  lv_disp_drv_init(&disp_drv);
  disp_drv.hor_res = LCD_H_RES;
  disp_drv.ver_res = LCD_V_RES;
  disp_drv.flush_cb = my_disp_flush;
  disp_drv.draw_buf = &draw_buf;
  lv_disp_drv_register(&disp_drv);

#if ENABLE_TOUCH_INPUT
  static lv_indev_drv_t indev_drv;
  lv_indev_drv_init(&indev_drv);
  indev_drv.type = LV_INDEV_TYPE_POINTER;
  indev_drv.read_cb = my_touchpad_read;
  lv_indev_drv_register(&indev_drv);
#endif

  esp_lcd_dpi_panel_event_callbacks_t cbs = {};
  cbs.on_color_trans_done = lvgl_port_flush_dpi_panel_ready_callback;
  esp_lcd_dpi_panel_register_event_callbacks(lcd_panels.panel, &cbs, &disp_drv);

  canvas = lv_canvas_create(lv_scr_act());
  lv_canvas_set_buffer(canvas, canvas_buf, LCD_H_RES, LCD_V_RES, LV_IMG_CF_TRUE_COLOR);
  lv_obj_align(canvas, LV_ALIGN_CENTER, 0, 0);
  statusLabel = lv_label_create(lv_scr_act());
  lv_obj_set_style_text_color(statusLabel, lv_color_white(), 0);
  lv_obj_set_style_bg_color(statusLabel, lv_color_black(), 0);
  lv_obj_set_style_bg_opa(statusLabel, LV_OPA_60, 0);
  lv_obj_align(statusLabel, LV_ALIGN_TOP_MID, 0, 108);
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("JC4880P443C Aircraft Attitude Indicator starting");
  Serial.printf("Reset reason: %d\n", (int)esp_reset_reason());
  Serial.println("Pin note: GPIO5 is LCD reset, GPIO7/GPIO8 are I2C, GPIO23 is backlight - do not use these for ADC.");

  // Use only the ESP-IDF I2C master bus on the touch/EEPROM pins.
  // Do not call Wire.begin() here, because it conflicts with the GT911 touch bus.
  shared_i2c_init();
  Serial.printf("I2C1 handle: %p\n", shared_i2c_get());
#if ENABLE_I2C_BOOT_SCAN
  shared_i2c_print_scan();
#endif

  lcd.begin();
  lcd.get_handle(&lcd_panels);
  setupLvgl();
  loadPressureSettings();

  // 15-second FeatherWing/sensor-board boot scan.  Each missing device is
  // probed with short ESP-IDF timeouts so absence never prevents boot.
  runSensorBootScan();

#if ENABLE_TOUCH_INPUT
  touch.begin();
  touch.set_rotation(0);
  Serial.println("GT911: touch init attempted using original JC4880P443C I2C1 bus");
#endif

  // The IMU attaches to the same ESP-IDF bus as GT911.
  imuOk = imu.begin(shared_i2c_get(), WSEN_ISDS_ADDR_PRIMARY, WSEN_ISDS_ADDR_SECONDARY);
  Serial.printf("WSEN-ISDS: %s addr=0x%02X who=0x%02X\n", imuOk ? "OK" : "FAIL", imu.address(), imu.whoAmI());

  startPressureSensorTask();
  startDifferentialSensorTask();
  startEnvSensorTask();
  startAnalogTask();

  attitude.begin();
  startAircraftTimerTask();
  timersScreenLvTimer = lv_timer_create(timersScreenTick, 1000, nullptr);
  (void)timersScreenLvTimer;
  statusText = "";
  screenMode = SCREEN_ATTITUDE;
  calButtonWindowStartMs = millis();
  lastUpdateUs = micros();
  firstFrameDrawn = false;

  // Force the first normal application screen immediately after the 15 s scan.
  // This avoids leaving LVGL on a cleared transition frame if touch/sensor tasks
  // initialise just after the boot-scan page.
  renderCurrentScreen();
  lv_timer_handler();
}

void loop() {
  handleInputs();
  ImuSample sample;
  if (imuOk && imu.read(sample)) {
    uint32_t now = micros();
    float dt = (now - lastUpdateUs) * 1e-6f;
    lastUpdateUs = now;
    if (dt > 0.001f && dt < 0.2f) attitude.update(sample, dt);
  }

  if (!firstFrameDrawn || millis() - lastDrawMs >= (1000 / FRAME_RATE_HZ)) {
    lastDrawMs = millis();
    if (screenMode == SCREEN_ATTITUDE) {
      renderAttitude();
    } else if (screenMode == SCREEN_CALIBRATION) {
      renderCalibrationScreen();
    } else if (screenMode == SCREEN_TIMERS) {
      renderTimersScreen();
    } else if (screenMode == SCREEN_PRESSURE) {
      renderPressureScreen();
    } else if (screenMode == SCREEN_DIFF_PRESSURE) {
      renderDifferentialPressureScreen();
    } else if (screenMode == SCREEN_ENV) {
      renderEnvScreen();
    } else if (screenMode == SCREEN_BATTERY) {
      renderBatteryScreen();
    } else if (screenMode == SCREEN_TRIM) {
      renderTrimScreen();
    } else {
      renderBootScreen(imuOk);
    }
    firstFrameDrawn = true;
  }
  saveAircraftTimers(false);
  savePressureSettings(false);
  lv_timer_handler();
  delay(2);
}

#pragma GCC pop_options
