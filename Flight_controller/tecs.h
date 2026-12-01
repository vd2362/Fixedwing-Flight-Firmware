#pragma once
#include <Arduino.h>

// ─────────────────────────────────────────────────────────────
//  tecs.h  —  Total Energy Control System
// ─────────────────────────────────────────────────────────────

void tecsReset();

// Calculates specific energy states and updates the throttle and pitch
// commands to achieve the target altitude and target speed.
// dt: loop delta time in seconds.
// outPitchDeg: commanded pitch angle (feeds into the inner rate loop).
// outThrottlePct: commanded throttle percentage (0-100%).
void tecsUpdate(float targetAlt, float currentAlt, 
                float targetSpeed, float currentSpeed, 
                float dt, 
                float &outPitchDeg, float &outThrottlePct);