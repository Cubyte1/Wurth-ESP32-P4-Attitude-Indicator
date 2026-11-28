# Hardware

| Item | Configuration in supplied code |
|---|---|
| Display | Guition JC4880P443C / JC4880P443 series, ESP32-P4 |
| Panel | ST7701 MIPI, 480 × 800 portrait |
| Touch | GT911 |
| Shared I²C | ESP-IDF I2C1, SDA GPIO7, SCL GPIO8 |
| IMU bus speed | 400 kHz |
| WSEN-ISDS | 7-bit address 0x6A or 0x6B; configured 104 Hz, ±4 g, ±500 °/s |
| WSEN-ITDS fallback | 0x18 or 0x19, ±2 g configured |

Connect sensor SDA/SCL to the shared bus and common ground. Verify exact evaluation board supply voltage, logic levels, connector pinout and pull-ups against its documentation before wiring. Do not call Arduino Wire.begin() on this shared bus: it conflicts with the ESP-IDF touch driver. Do not assume header pin numbers equal GPIO numbers.

ISDS is probed first; ITDS is used if ISDS is absent. ITDS supplies acceleration only, not measured turn rate. Additional FeatherWing devices are probed by the application. Battery and trim ADC pins default to -1 (disabled); do not connect external voltages directly. Confirm safe ADC pins and divider/protection design independently.
