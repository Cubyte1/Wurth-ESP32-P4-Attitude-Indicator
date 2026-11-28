# Validation checklist and known issues

- Build and flash on the exact board; record platform commit, compiler and library versions.
- Verify touch and I²C coexist, sensor identity, correct axes, static tilt and return to level.
- Test both sensor modes separately; verify missing-sensor indication and do not interpret zero fallback turn rate as measured zero.
- Verify calibration persistence, dynamic response, timing and display refresh.
- Check disconnects, bus faults, stale readings and watchdog behaviour before any further use.

Known source-review issues: ISDS detection accepts any WHO_AM_I other than 0/255 and does not check configuration write results; tighten identity and error handling against the exact datasheet. The `r` serial command has two actions. Turn-rate scale in current code is ±24 °/s while historical README mentions ±12; tick labels need verification. ADC configuration comments mention ESP32-S3 although target is P4. No hardware screenshots or new build results were supplied. Firmware is preserved unchanged rather than silently fixing these issues.
