#pragma once

// ─────────────────────────────────────────────────────────────
//  pid.h  —  Generic PID controller with basic anti-windup
// ─────────────────────────────────────────────────────────────

class PID {
public:
  // integralMax: optional hard cap on the magnitude of the internal
  // integral accumulator (in the SAME units as the error/setpoint,
  // not output units). Leave at the default (-1) to disable — the
  // existing conditional-integration anti-windup below still applies
  // either way. Pass a positive value to additionally hard-limit how
  // much steady-state error the integral term can ever "remember",
  // useful for axes like navigation heading where a long, gentle
  // crosswind could otherwise let it accumulate unboundedly.
  PID(float kp, float ki, float kd, float outMin, float outMax,
      float integralMax = -1.0f);

  // Returns a clamped output given setpoint, current measurement,
  // and the elapsed time (seconds) since the last call.
  float update(float setpoint, float measured, float dt);

  void reset();
  void setGains(float kp, float ki, float kd);

private:
  float _kp, _ki, _kd;
  float _outMin, _outMax;
  float _integral;
  float _integralMax;
  float _prevError;
  bool  _firstRun;
};
