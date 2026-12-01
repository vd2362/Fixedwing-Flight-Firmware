#pragma once
#include <Arduino.h>

// ─────────────────────────────────────────────────────────────
//  telemetry.h  —  Builds and sends telemetry packets back to TX
// ─────────────────────────────────────────────────────────────

void telemetryInit();

// Builds a fresh TelemetryPacket from all current sensor/state data
// and sends it via radio. Internally rate-limited to TELEMETRY_RATE_HZ
// (kept low deliberately — see config.h comment on the shared link).
void telemetrySend(uint8_t flightMode, bool armed, bool rthActive,
                   float battVoltage, uint8_t battPercent);
