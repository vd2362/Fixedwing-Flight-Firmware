#pragma once
#include <Arduino.h>
#include "packet.h"

// ─────────────────────────────────────────────────────────────
//  flightcontrol.h  —  Flight mode mixer
//  Combines stick input + IMU/baro/nav data into final servo
//  microsecond outputs, depending on the active flight mode.
// ─────────────────────────────────────────────────────────────

void flightControlInit();

// `effectiveMode` is the mode AFTER failsafe override has already
// been applied by the caller (fc.ino) — this function does not
// know or care whether the signal is currently live.
void flightControlUpdate(const ControlPacket& ctrl,
                         uint8_t effectiveMode,
                         bool homeValid,
                         uint16_t& outAileronUs,
                         uint16_t& outElevatorUs,
                         uint16_t& outRudderUs,
                         uint16_t& outEscUs);
