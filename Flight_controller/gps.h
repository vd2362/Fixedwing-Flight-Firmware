#pragma once
#include <Arduino.h>

// ─────────────────────────────────────────────────────────────
//  gps.h  —  NEO-7M UBX Binary Protocol (Zero-overhead parsing)
//  No external libraries required.
// ─────────────────────────────────────────────────────────────

void gpsInit();

// Call every loop — processes the incoming binary UBX stream.
void gpsUpdate();

bool    gpsHasFix();          // true once 3D fix is obtained
double  gpsGetLat();          // Decimal degrees
double  gpsGetLon();          // Decimal degrees
float   gpsGetAltitude();     // metres MSL
float   gpsGetSpeed();        // m/s
float   gpsGetCourse();       // degrees 0–360
uint8_t gpsGetSatellites();