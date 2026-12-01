#pragma once

// ─────────────────────────────────────────────────────────────
//  barometer.h  —  BMP280 altitude sensor
//  Requires library: "Adafruit BMP280 Library" (+ Adafruit Unified Sensor)
// ─────────────────────────────────────────────────────────────

void barometerInit();

// Internally rate-limited (~50Hz) — safe to call every loop.
void barometerUpdate();

// Call at arm — sets the current pressure altitude as the zero
// reference, so altitude hold/RTH work relative to launch point.
void barometerZero();

float barometerGetAltitude();     // metres, relative to last zero
float barometerGetRawAltitude();  // metres, absolute (sea-level estimate)
bool  barometerIsHealthy();
