#include "pid.h"
#include <Arduino.h>

// ─────────────────────────────────────────────────────────────
//  pid.cpp  —  PID implementation
// ─────────────────────────────────────────────────────────────

PID::PID(float kp, float ki, float kd, float outMin, float outMax,
         float integralMax)
  : _kp(kp), _ki(ki), _kd(kd), _outMin(outMin), _outMax(outMax),
    _integral(0.0f), _integralMax(integralMax),
    _prevError(0.0f), _firstRun(true) {}

void PID::setGains(float kp, float ki, float kd) {
  _kp = kp; _ki = ki; _kd = kd;
}

void PID::reset() {
  _integral  = 0.0f;
  _prevError = 0.0f;
  _firstRun  = true;
}

float PID::update(float setpoint, float measured, float dt) {
  if (dt <= 0.0f) return 0.0f;

  float error = setpoint - measured;

  // Anti-windup, two layers:
  //  1) Hard cap on the integral's own magnitude (if integralMax > 0)
  //     — bounds how much steady-state error it can ever "remember",
  //     regardless of how long that error persists.
  //  2) Conditional integration — only commit the accumulation if
  //     doing so would NOT push the combined P+I output past its
  //     clamp range this instant.
  float testIntegral = _integral + error * dt;
  if (_integralMax > 0.0f) {
    testIntegral = constrain(testIntegral, -_integralMax, _integralMax);
  }
  float testOutput = _kp * error + _ki * testIntegral;
  if (testOutput > _outMin && testOutput < _outMax) {
    _integral = testIntegral;
  }

  float derivative = _firstRun ? 0.0f : (error - _prevError) / dt;
  _firstRun  = false;
  _prevError = error;

  float output = _kp * error + _ki * _integral + _kd * derivative;
  return constrain(output, _outMin, _outMax);
}
