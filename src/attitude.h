#pragma once
#include <Arduino.h>
#include <Preferences.h>
#include "imu_wsen_isds.h"

struct Vec3 { float x, y, z; };

struct AttitudeState {
  float pitch_deg = 0;
  float roll_deg = 0;
  float turn_rate_dps = 0;
  bool calibrated = false;
};

class AttitudeEstimator {
public:
  void begin();
  void resetRuntime();
  void update(const ImuSample &s, float dt);
  AttitudeState state() const { return _state; }

  bool loadCalibration();
  void saveCalibration();
  void clearCalibration();
  void quickZero(const Vec3 &accelAvg, const Vec3 &gyroAvg);
  void zeroTurnRate(const Vec3 &gyroAvg);
  void fullCalibration(const Vec3 &level, const Vec3 &noseUp, const Vec3 &noseDown,
                       const Vec3 &rightBank, const Vec3 &leftBank, const Vec3 &gyroAvg);

private:
  Preferences _prefs;
  AttitudeState _state;
  Vec3 _gyroBias {0,0,0};
  Vec3 _accelZero {0,0,0};
  Vec3 _fwd {1,0,0};
  Vec3 _right {0,1,0};
  Vec3 _down {0,0,1};
  bool _haveMap = false;
  bool _first = true;

  Vec3 mapAccel(const ImuSample &s) const;
  Vec3 mapGyro(const ImuSample &s) const;
};

Vec3 vecAdd(Vec3 a, Vec3 b);
Vec3 vecSub(Vec3 a, Vec3 b);
Vec3 vecScale(Vec3 a, float k);
float vecDot(Vec3 a, Vec3 b);
Vec3 vecCross(Vec3 a, Vec3 b);
float vecLen(Vec3 a);
Vec3 vecNorm(Vec3 a);
float wrap180(float x);
