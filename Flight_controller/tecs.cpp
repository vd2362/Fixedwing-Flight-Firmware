#include "tecs.h"
#include "config.h"

static float _integEnergyError = 0.0f;
static float _integBalanceError = 0.0f;
static const float GRAVITY = 9.81f;

void tecsReset() {
  _integEnergyError = 0.0f;
  _integBalanceError = 0.0f;
}

void tecsUpdate(float targetAlt, float currentAlt, 
                float targetSpeed, float currentSpeed, 
                float dt, 
                float &outPitchDeg, float &outThrottlePct) {
                
  if (dt <= 0.0f) return;

  // Clamp speeds to safe physical limits
  targetSpeed = constrain(targetSpeed, TECS_MIN_SPEED_MPS, TECS_MAX_SPEED_MPS);
  currentSpeed = constrain(currentSpeed, 2.0f, 40.0f); // Avoid div by zero / extreme noise

  // 1. Calculate Specific Energy (expressed in meters of head)
  // Potential Energy = Altitude (h)
  // Kinetic Energy = v^2 / 2g
  float peTarget = targetAlt;
  float peCurrent = currentAlt;
  
  float keTarget = (targetSpeed * targetSpeed) / (2.0f * GRAVITY);
  float keCurrent = (currentSpeed * currentSpeed) / (2.0f * GRAVITY);

  // 2. Calculate Errors
  float peError = peTarget - peCurrent;
  float keError = keTarget - keCurrent;

  // Total Energy Error: Drives the Throttle.
  // Positive means we need to add energy to the system (throttle up).
  float energyError = peError + keError;

  // Energy Balance Error: Drives the Elevator (Pitch).
  // Positive means we need more altitude and less speed (pitch up).
  float balanceError = peError - keError;

  // 3. Throttle PID (Total Energy)
  _integEnergyError += energyError * dt;
  // Anti-windup for throttle
  _integEnergyError = constrain(_integEnergyError, -20.0f, 20.0f);
  
  float throttleCmd = (energyError * TECS_THROTTLE_KP) + (_integEnergyError * TECS_THROTTLE_KI);
  
  // Base cruise throttle is assumed at 0 error (e.g., ~45% throttle to maintain level flight)
  outThrottlePct = constrain(45.0f + throttleCmd, TECS_MIN_THROTTLE_PCT, TECS_MAX_THROTTLE_PCT);

  // 4. Pitch PID (Energy Balance)
  _integBalanceError += balanceError * dt;
  // Anti-windup for pitch
  _integBalanceError = constrain(_integBalanceError, -15.0f, 15.0f);

  float pitchCmd = (balanceError * TECS_PITCH_KP) + (_integBalanceError * TECS_PITCH_KI);
  
  outPitchDeg = constrain(pitchCmd, TECS_MIN_PITCH_DEG, TECS_MAX_PITCH_DEG);
}