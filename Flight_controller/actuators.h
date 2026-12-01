#pragma once
#include <Arduino.h>

// ─────────────────────────────────────────────────────────────
//  actuators.h  —  Hardware LEDC PWM Output
//  Zero software-timer interrupts. Offloaded to silicon.
// ─────────────────────────────────────────────────────────────

void actuatorsInit();

// Writes raw microsecond pulses (1000–2000) to each output.
void actuatorsWrite(uint16_t aileronUs, uint16_t elevatorUs,
                    uint16_t rudderUs, uint16_t escUs, bool armed);

bool actuatorsThrottleIsLow(uint16_t throttleStickUs);