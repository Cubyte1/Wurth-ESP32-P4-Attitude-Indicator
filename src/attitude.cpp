#include "attitude.h"
#include "app_config.h"
#include <math.h>

Vec3 vecAdd(Vec3 a, Vec3 b){ return {a.x+b.x,a.y+b.y,a.z+b.z}; }
Vec3 vecSub(Vec3 a, Vec3 b){ return {a.x-b.x,a.y-b.y,a.z-b.z}; }
Vec3 vecScale(Vec3 a, float k){ return {a.x*k,a.y*k,a.z*k}; }
float vecDot(Vec3 a, Vec3 b){ return a.x*b.x+a.y*b.y+a.z*b.z; }
Vec3 vecCross(Vec3 a, Vec3 b){ return {a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x}; }
float vecLen(Vec3 a){ return sqrtf(vecDot(a,a)); }
Vec3 vecNorm(Vec3 a){ float l=vecLen(a); return l > 1e-6f ? vecScale(a, 1.0f/l) : Vec3{0,0,0}; }
float wrap180(float x){ while(x>180)x-=360; while(x<-180)x+=360; return x; }

void AttitudeEstimator::begin() { loadCalibration(); resetRuntime(); }
void AttitudeEstimator::resetRuntime() {
  _first = true;
  _state.pitch_deg = 0;
  _state.roll_deg = 0;
  _state.turn_rate_dps = 0;
  _state.calibrated = _haveMap;
}

Vec3 AttitudeEstimator::mapAccel(const ImuSample &s) const {
  Vec3 raw = vecSub({s.ax_g, s.ay_g, s.az_g}, _accelZero);
  if (!_haveMap) return raw;
  return {vecDot(raw, _fwd), vecDot(raw, _right), vecDot(raw, _down)};
}

Vec3 AttitudeEstimator::mapGyro(const ImuSample &s) const {
  Vec3 raw = vecSub({s.gx_dps, s.gy_dps, s.gz_dps}, _gyroBias);
  if (!_haveMap) return raw;
  return {vecDot(raw, _fwd), vecDot(raw, _right), vecDot(raw, _down)};
}

void AttitudeEstimator::update(const ImuSample &s, float dt) {
  Vec3 a = mapAccel(s);
  Vec3 g = mapGyro(s);
  // Pitch sign corrected: nose-up should display positive and move the horizon down.
  // Original sign was reversed for this physical IMU mounting.
  float accPitch = atan2f(a.x, sqrtf(a.y*a.y + a.z*a.z)) * 57.2957795f;
  // Roll sign corrected: right bank should display positive and rotate the horizon clockwise.
  // Original sign was reversed for this physical IMU mounting.
  float accRoll  = -atan2f(a.y, a.z) * 57.2957795f;

  if (_first) {
    _state.pitch_deg = accPitch;
    _state.roll_deg = accRoll;
    _state.turn_rate_dps = g.z;
    _first = false;
  } else {
    // Small-angle gyro prediction plus accelerometer correction.
    // Body gyro axes after calibration: x=forward/roll rate, y=right/pitch rate, z=down/yaw rate.
    float predictedRoll  = _state.roll_deg  - g.x * dt;
    float predictedPitch = _state.pitch_deg + g.y * dt;
    _state.roll_deg  = COMPLEMENTARY_ALPHA * predictedRoll  + (1.0f - COMPLEMENTARY_ALPHA) * accRoll;
    _state.pitch_deg = COMPLEMENTARY_ALPHA * predictedPitch + (1.0f - COMPLEMENTARY_ALPHA) * accPitch;
    // Turn rate replaces yaw/heading. Yaw from a 6-axis IMU drifts continuously,
    // but gyro Z rate is useful as an aircraft-style turn-rate indication.
    _state.turn_rate_dps = 0.93f * _state.turn_rate_dps + 0.07f * g.z;
  }
  _state.calibrated = _haveMap;
}

bool AttitudeEstimator::loadCalibration() {
  // Open read/write here, not read-only. On a fresh board the namespace
  // does not exist yet; read-only open prints Preferences.cpp NOT_FOUND.
  // Opening read/write creates the namespace once and then we only read values.
  if (!_prefs.begin("attitude", false)) {
    Serial.println("NVS: attitude namespace open failed");
    _haveMap = false;
    return false;
  }
  uint32_t magic = _prefs.getUInt("magic", 0);
  if (magic == 0xA7717U) {
    _gyroBias = {_prefs.getFloat("gbx",0), _prefs.getFloat("gby",0), _prefs.getFloat("gbz",0)};
    _accelZero = {_prefs.getFloat("azx",0), _prefs.getFloat("azy",0), _prefs.getFloat("azz",0)};
    _fwd = {_prefs.getFloat("fx",1), _prefs.getFloat("fy",0), _prefs.getFloat("fz",0)};
    _right = {_prefs.getFloat("rx",0), _prefs.getFloat("ry",1), _prefs.getFloat("rz",0)};
    _down = {_prefs.getFloat("dx",0), _prefs.getFloat("dy",0), _prefs.getFloat("dz",1)};
    _haveMap = true;
  }
  _prefs.end();
  return _haveMap;
}

void AttitudeEstimator::saveCalibration() {
  _prefs.begin("attitude", false);
  _prefs.putUInt("magic", 0xA7717U);
  _prefs.putFloat("gbx", _gyroBias.x); _prefs.putFloat("gby", _gyroBias.y); _prefs.putFloat("gbz", _gyroBias.z);
  _prefs.putFloat("azx", _accelZero.x); _prefs.putFloat("azy", _accelZero.y); _prefs.putFloat("azz", _accelZero.z);
  _prefs.putFloat("fx", _fwd.x); _prefs.putFloat("fy", _fwd.y); _prefs.putFloat("fz", _fwd.z);
  _prefs.putFloat("rx", _right.x); _prefs.putFloat("ry", _right.y); _prefs.putFloat("rz", _right.z);
  _prefs.putFloat("dx", _down.x); _prefs.putFloat("dy", _down.y); _prefs.putFloat("dz", _down.z);
  _prefs.end();
}

void AttitudeEstimator::clearCalibration() {
  _prefs.begin("attitude", false);
  _prefs.clear();
  _prefs.end();
  _gyroBias = {0,0,0}; _accelZero = {0,0,0}; _fwd={1,0,0}; _right={0,1,0}; _down={0,0,1};
  _haveMap = false;
  resetRuntime();
}

void AttitudeEstimator::quickZero(const Vec3 &accelAvg, const Vec3 &gyroAvg) {
  _gyroBias = gyroAvg;
  // Keep current axis map, but shift zero so the installed level vector is exactly down.
  if (!_haveMap) {
    _down = vecNorm(accelAvg);
    Vec3 ref = fabsf(_down.z) < 0.9f ? Vec3{0,0,1} : Vec3{1,0,0};
    _right = vecNorm(vecCross(_down, ref));
    _fwd = vecNorm(vecCross(_right, _down));
    _haveMap = true;
  }
  Vec3 desiredSensor = _down; // 1 g down in sensor coords after zero.
  _accelZero = vecSub(accelAvg, desiredSensor);
  saveCalibration();
  resetRuntime();
}


void AttitudeEstimator::zeroTurnRate(const Vec3 &gyroAvg) {
  _gyroBias = gyroAvg;
  // Do not mark an otherwise uncalibrated unit as calibrated just because
  // the turn-rate gyro bias was zeroed. Save only if a valid axis/level
  // calibration already exists.
  if (_haveMap) saveCalibration();
  resetRuntime();
}

void AttitudeEstimator::fullCalibration(const Vec3 &level, const Vec3 &noseUp, const Vec3 &noseDown,
                                        const Vec3 &rightBank, const Vec3 &leftBank, const Vec3 &gyroAvg) {
  _gyroBias = gyroAvg;
  _accelZero = {0,0,0};
  Vec3 down = vecNorm(level);
  Vec3 fwd = vecNorm(vecSub(noseDown, noseUp));
  fwd = vecNorm(vecSub(fwd, vecScale(down, vecDot(fwd, down))));
  Vec3 right = vecNorm(vecSub(rightBank, leftBank));
  right = vecNorm(vecSub(right, vecScale(down, vecDot(right, down))));

  // Force an orthonormal right-handed aircraft frame.
  Vec3 rightFromCross = vecNorm(vecCross(down, fwd));
  if (vecDot(rightFromCross, right) < 0) rightFromCross = vecScale(rightFromCross, -1.0f);
  right = rightFromCross;
  fwd = vecNorm(vecCross(right, down));

  _down = down; _fwd = fwd; _right = right; _haveMap = true;
  // Now make the level position exactly 0/0 by removing residual horizontal error.
  _accelZero = vecSub(level, _down);
  saveCalibration();
  resetRuntime();
}
