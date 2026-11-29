# ESP32-P4 Attitude Indicator | Würth Elektronik sensor demonstrator

![ESP32-P4 attitude indicator – corrected illustration](docs/attitude-preview.png)

*Code-informed illustration of the attitude page (sample: +10° pitch, +20° roll, zero turn rate). This is **not a photograph or an exact pixel-for-pixel screenshot** of a running board. The latest illustration reflects the current firmware's `CAL`, `TMR`, `QFE`, `ENV` and `BAT` navigation, bank-angle marks, aircraft reference symbol and ±24°/s turn-rate scale.*

An engineering demonstration combining a **Guition JC4880P443C ESP32-P4 touchscreen**, Würth Elektronik motion/environmental sensors, LVGL graphics and a 3D-printable Fusion 360 enclosure. A WSEN-ISDS six-axis IMU supplies accelerometer and gyro data when installed; the **Sensor FeatherWing WSEN-ITDS** provides accelerometer-only fallback. Software calibration compensates for the orientation in which the FeatherWing is mounted inside the enclosure.

> **Bench demonstration only:** Not a certified flight instrument, navigational aid, battery monitor or safety-critical controller. Some supplementary pages are software demonstrations only and need additional hardware.

## Read this first: essential FeatherWing hardware modification

**If using the Würth Sensor FeatherWing (2501000201291) on the same I²C bus as the GT911 touchscreen, move the 0 Ω resistor from `R8` to `R9` before using the board.**

![Sensor FeatherWing R8 and R9 placement / address modification](docs/featherwing-r8-r9-guide.png)

*Annotated PCB locator based on the official Würth Elektronik Sensor FeatherWing Eagle V3.0 board and schematic, **not a photograph**. The footprints are near the WSEN-PADS pressure sensor and QWIIC connector. Check component designators and the revision printed on your own board before soldering.*

| Connection | Standard FeatherWing | Required for shared GT911 bus |
|---|---|---|
| `R8` | **0 Ω fitted**; WSEN-PADS `SA0` tied high | **Remove** the 0 Ω resistor |
| `R9` | Not populated; alternative `SA0` low link | **Fit the same 0 Ω resistor** at R9 |
| WSEN-PADS I²C address | `0x5D` | `0x5C` |
| GT911 touchscreen address | `0x5D` | Remains `0x5D` |
| Result | Address collision: touchscreen may not respond | Different I²C addresses for touchscreen and pressure sensor |

**Why this matters:** The resistor does **not** change the touchscreen address. It changes the **WSEN-PADS pressure sensor's** address via its `SA0` pin, eliminating the `0x5D` collision with the GT911. This relationship has been checked against the [official Würth Sensor FeatherWing Eagle schematic / board files](https://github.com/WurthElektronik/FeatherWings/tree/main/SensorFeatherWing/hardware) and the [GT911 address definition in this project](src/touch/esp_lcd_touch_gt911.h).

**Safe rework procedure:** Power off and disconnect USB/external power; use ESD-safe tools; identify both pads using the board silkscreen; lift the fitted **0402 0 Ω** link from R8 and solder it at R9; visually inspect for bridges and shorts; reconnect; then check the touchscreen and sensor scan. **Do not populate R8 and R9 together** because that would connect 3.3 V directly to ground through the links. Board revisions may have different silkscreen positions; verify rather than relying solely on the illustrative picture.

If the touch panel is still unresponsive, also check that the shared GT911/FeatherWing bus is wired to **ESP32-P4 GPIO7 (SDA) and GPIO8 (SCL)**, that supply and ground are correct and that no second driver calls `Wire.begin()` on the bus. This firmware uses the existing **ESP-IDF I²C1 master bus**, shared with the touch controller.

## What is included

| Function/page | Behaviour in the current source |
|---|---|
| **Attitude** | Moving blue/brown artificial horizon, roll/pitch readouts, fixed aircraft symbol, bank ticks and gyro Z turn-rate indicator |
| **WSEN-ISDS mode** | Preferred 6-axis IMU at `0x6A` or `0x6B`; configured at 104 Hz, ±4 g and ±500 °/s |
| **WSEN-ITDS mode** | Automatically selected if WSEN-ISDS is absent; accelerometer-only tilt at `0x18` / `0x19` |
| **Calibration** | Quick level zero, gyro turn-rate zero, five-position sensor-axis calibration, reset; saved to Preferences/NVS |
| **Timers (`TMR`)** | Separate engine and flight timers with Start, Stop and Reset; stored settings |
| **Pressure (`QFE`)** | WSEN-PADS barometric pressure, QFE and adjustable QNH reference demonstrations, relative altitude calculation |
| **Environment (`ENV`)** | WSEN-TIDS temperature and WSEN-HIDS humidity, where detected |
| **Battery (`BAT`)** | **Display/UI placeholder only in this hardware build**; no installed battery measurement circuit; ADC pin disabled |
| **Trim** | Display/UI placeholder only; analogue input disabled and not wired to an external trim signal |
| **Enclosure** | `Display Case V2.f3d` editable Fusion 360 model, `Display Case V2.stl` ready for slicing/printing |

### Hardware used

- **Guition JC4880P443C**: ESP32-P4, ST7701 MIPI-DSI 480 × 800 portrait display and GT911 capacitive touchscreen.
- **Würth Sensor FeatherWing 2501000201291**: WSEN-ITDS acceleration, WSEN-PADS absolute pressure, WSEN-TIDS temperature and WSEN-HIDS humidity.
- **Optional WSEN-ISDS six-axis evaluation board**: accelerometer and gyroscope; preferred source for moving attitude and turn-rate indication.
- A correct 3.3 V supply, common ground and the shared I²C connections. Verify connector pin assignments and I/O voltage compatibility with the actual board.

![Official Würth Sensor FeatherWing product photograph](docs/sensor-featherwing-photo.jpg)

*Würth Elektronik Sensor FeatherWing. The sensor used for inclination in this assembly is WSEN-ITDS; the six-axis WSEN-ISDS is a separate optional board.*

## Calibrating for the FeatherWing mounting orientation

**You do not need to mount the FeatherWing perfectly parallel to the case.** The full calibration routine learns which physical sensor axes correspond to *forward*, *right* and *down* in the completed instrument. Perform it **after** fitting the FeatherWing into the printed enclosure and securing it in its final position. Moving the board after calibration means you should calibrate again.

The current firmware has a **CAL calibration screen**; it does not contain a separate on-device **Help** menu. Use this section as the calibration help manual.

### Opening the calibration screen

1. Power up the instrument with the touchscreen functioning and the IMU detected.
2. Tap **CAL** in the top-right of the attitude page. **CAL is only shown for roughly 10 seconds** after the page's calibration-button window starts; the other navigation buttons move upwards once it disappears.
3. Alternatively, open the PlatformIO serial monitor at **115200 baud**, then send **`c`** to start full calibration directly, **`z`** to set level, or **`t`** to zero turn-rate bias. The serial interface is also useful if you miss the CAL window.

On the calibration screen the controls are **ZERO LEVEL + TURN**, **ZERO TURN RATE**, **FULL CALIBRATION**, **RESET CALIBRATION** and **RETURN TO ATTITUDE**.

### Full five-position calibration (recommended after installing the board)

1. Place the assembled instrument in its **normal level/upright installed orientation**, then tap **FULL CALIBRATION**. The first step records **LEVEL**.
2. When prompted **NOSE UP 30–45**, tilt the **front/top of the completed instrument** up by roughly 30–45° and hold steady.
3. When prompted **NOSE DOWN 30–45**, tip the case forwards/downwards by roughly 30–45° and hold steady.
4. At **ROLL RIGHT 30–45**, bank the **instrument** to the right by roughly 30–45°; hold it steady.
5. At **ROLL LEFT 30–45**, bank the instrument left by roughly 30–45°; hold it steady.
6. The firmware calculates an orthogonal aircraft reference frame and stores the offset, axis mapping and gyro bias in **non-volatile storage (NVS)**. Return to **ATTITUDE** and check that the level case shows approximately **0° pitch and 0° roll**, positive pitch when nose-up and the expected roll direction when banked right.

**Important timing:** The current wizard **advances automatically**. Each step displays a prompt, allows approximately **2.2 seconds** to reposition the instrument and then samples about **300 readings** (approximately 1.5 seconds plus read overhead). It does not wait for a separate Next button. Have a steady support ready and practice the sequence before starting. Avoid sudden acceleration and vibration during sampling.

If the sensor is fitted at an unusual angle and readings are reversed or offset, repeat the full sequence **with the complete enclosure** rather than trying to align the bare PCB by eye. If only the level has shifted after mounting, use **ZERO LEVEL + TURN** while the case is held level; that action corrects the zero within the *existing* axis map, rather than relearning the full mounting orientation.

### Other calibration controls

| Control | Use it when | What it does |
|---|---|---|
| **ZERO LEVEL + TURN** | Case is stationary and held in its normal level orientation | Sets displayed pitch/roll level and gyro-bias reference; retains existing axis orientation mapping |
| **ZERO TURN RATE** | Unit is completely stationary | Updates gyro zero without changing pitch/roll calibration |
| **FULL CALIBRATION** | First build, board moved or orientation changed | Learns the complete level / forward / right / down axis mapping using five positions |
| **RESET CALIBRATION** | Deliberately starting from scratch | Erases calibration from NVS; requires recalibration |

Calibration persists across resets. **Do not use serial `r` as a normal navigation command**: the current code binds it to both *reset calibration* and *toggle trim page*, which is a known software issue. Use the on-screen buttons instead. If only WSEN-ITDS is present, it can provide static roll/pitch, but **cannot measure turn rate** because it has no gyroscope.

For a printable step-by-step version, see [Calibration guide](docs/calibration-guide.md).

## Battery voltage and analogue input limitation

> **No working battery ADC measurement is fitted or enabled in this particular project build.** The Battery and Trim screens are interface demonstrations, not real voltage measurements.

To be precise, the **ESP32-P4 silicon *does* include 12-bit ADC controllers** (see [Espressif ESP32-P4 datasheet](https://documentation.espressif.com/esp32-p4_datasheet_en.html) and [ADC programming guide](https://docs.espressif.com/projects/esp-idf/en/stable/esp32p4/api-reference/peripherals/adc/index.html)). However:

1. No dedicated external battery measurement/ADC circuit has been fitted to this assembly, and there is no verified battery-voltage divider wired to an ESP32-P4 ADC-capable pad.
2. The current firmware explicitly sets **`BATTERY_ADC_PIN = -1`** and **`TRIM_ADC_PIN = -1`** in [`include/app_config.h`](include/app_config.h), so these channels are disabled; the analogue display values remain zero unless hardware and firmware are changed.
3. Not every ADC-capable silicon pin is necessarily free or routed to a usable header on this display module. Verify the **exact board schematic, pin mux, input range, protection and scaling** before assigning an ADC pin. GPIO7/8 are the I²C bus and GPIO23 is already assigned to the LCD backlight in the current board configuration.

**Do not connect a battery or 12 V trim signal directly to a GPIO pin.** A future hardware revision could add a suitable resistor divider, protection/filtering and a verified ESP32-P4 ADC input, or an external I²C ADC. The present project does neither.

## Other screen functions

**Attitude:** Reads roll, pitch and gyro Z rate. The estimator is a complementary filter (alpha `0.985`), not a full quaternion AHRS. Gyro Z is **body-axis turn rate**, not measured heading. The turn-rate graphic in the *current code* uses a **±24°/s full scale**, with ±3°/s reference labels. The artificial horizon is a demonstration of display technology and sensor orientation, not a flight-certified horizon.

**Timers:** Independent **engine** and **flight** timers, with Start / Stop / Reset controls and stored state.

**Pressure:** Reads the WSEN-PADS over I²C (`0x5C` in the modified FeatherWing). Includes QFE-zero and QNH-adjustment interfaces with a barometric altitude estimate. This is a reference demonstration, not an aviation-calibrated altimeter; the application's QNH logic should not be assumed to replicate a certified aviation instrument.

**Environment:** Displays temperature from WSEN-TIDS (or WSEN-HIDS fallback) and relative humidity from WSEN-HIDS, if fitted and detected. Missing devices are reported rather than silently treated as real measurements.

**Battery/Trim:** UI pages included for future work only; analogue data acquisition is disabled (see above).

## Build and upload

Install Visual Studio Code with PlatformIO and open the project root (the folder containing `platformio.ini`). Confirm your correct USB upload port. Then:

```sh
pio run -e jc4880p443c
pio run -e jc4880p443c -t upload
pio device monitor -b 115200
```

The existing project uses `board = esp32-p4-evboard`, the Arduino framework, an unpinned pioarduino ESP32 platform source and LVGL 8.4.0. For repeatable builds, record and pin the version that has been tested on your own hardware. **Do not call `Wire.begin()`** on the touch/IMU I²C bus: the GT911 and sensors share the firmware's ESP-IDF I²C1 bus at GPIO7/GPIO8.

## Printable enclosure – Fusion 360

The design files are stored at the repository root:

- [`Display Case V2.f3d`](Display%20Case%20V2.f3d): editable **Autodesk Fusion 360** source design; use this to modify mounting details and clearances.
- [`Display Case V2.stl`](Display%20Case%20V2.stl): triangulated geometry for **3D-printing / slicer software**.

Inspect the model's size, fasteners, cut-outs, orientation, ventilation and available room for the FeatherWing before printing. Once the board has been secured in its final case position, run **FULL CALIBRATION** as described above.

## Files, images and further reading

| Path | Purpose |
|---|---|
| `src/main.cpp` | Instrument graphics, on-screen menus, sensor pages and calibration UI |
| `src/attitude.cpp` | Axis mapping, estimator, calibration and NVS persistence |
| `src/imu_wsen_isds.cpp` | WSEN-ISDS six-axis mode and WSEN-ITDS fallback |
| `src/shared_i2c.cpp` | Shared ESP-IDF I²C master |
| `include/app_config.h` | Sensor / analogue configuration and render settings |
| `docs/attitude-preview.png` | Revised illustrative attitude screen derived from current code |
| `docs/featherwing-r8-r9-guide.png` | Annotated resistor link/PCB location drawing |
| `docs/calibration-guide.md` | Standalone five-position calibration manual |
| `docs/hardware.md`, `docs/software.md`, `docs/validation.md` | Additional engineering references |
| `Display Case V2.f3d` / `.stl` | Editable CAD / printable enclosure geometry |

Resources: [Würth Sensor FeatherWing hardware](https://github.com/WurthElektronik/FeatherWings/tree/main/SensorFeatherWing) · [Espressif ESP32-P4 technical documentation](https://documentation.espressif.com/esp32-p4_datasheet_en.html).

**Graphic accuracy note:** The revised preview follows the current drawing routines more closely, including the larger bank scale and actual menu labels. It also reveals that pitch-ladder markings can visually overlap navigation buttons or the turn-rate area at large angles; that is a **firmware drawing/layout issue**, not a documentation image error. This package does **not** modify the firmware graphics code.

**Illustration note:** Screen graphics are intentionally code-informed approximations rather than photographs of running hardware. The R8/R9 locator is a simplified top-view from official Eagle V3.0 placement data; inspect your own PCB revision. The Würth product photo is attributed to Würth Elektronik.

## Status, credits and disclaimer

Independent engineering demonstrator; not an official Würth reference design. Uses Würth sensor hardware, Espressif/Guition display hardware, LVGL and other third-party components. See [`NOTICE.md`](NOTICE.md) for licensing details. Firmware functionality has been reviewed against the repository source but **not rebuilt, re-flashed or physically validated** as part of this documentation update.
