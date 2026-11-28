# Software and calibration

`main.cpp` handles sensor discovery, LVGL canvas, touch and instrument pages. `shared_i2c.cpp` manages the common bus. `imu_wsen_isds.cpp` acquires IMU data and supports ITDS fallback. `attitude.cpp` maps sensor axes and estimates roll/pitch with a complementary filter (alpha 0.985), using elapsed time and gyro prediction plus accelerometer correction. Display target is 10 Hz, distinct from the configured ISDS 104 Hz ODR. Calibration is stored in Preferences/NVS.

## Calibration
Use the on-screen calibration controls or serial monitor at 115200. Five-stage calibration: level, nose up, nose down, roll right, roll left. Follow on-screen instructions and hold each pose steady. `z` quick zero; `c` full calibration; `t` zero turn rate. **Avoid `r` unless intending to erase calibration:** the supplied code also toggles trim view on the same key. `n`, `p`, `e`, `a`/`b` select timer, pressure, environment and battery views.

Accelerometer-only inclination is affected by linear acceleration. Six-axis fusion improves short-term dynamic response but does not provide absolute heading. The estimator uses small-angle gyro prediction, not a full quaternion AHRS. Gyro Z body rate is not necessarily true heading rate in arbitrary attitudes.
