#include "telemetry.h"
#include "config.h"
#include "packet.h"
#include "radio.h"
#include "imu.h"
#include "barometer.h"
#include "gps.h"
#include "navigation.h"
#include "failsafe.h"

// ─────────────────────────────────────────────────────────────
//  telemetry.cpp  —  Builds + sends TelemetryPacket
// ─────────────────────────────────────────────────────────────

static uint32_t _seq = 0;

void telemetryInit() {
  Serial.printf("[TLM] Sending telemetry at %dHz\n", TELEMETRY_RATE_HZ);
}

void telemetrySend(uint8_t flightMode, bool armed, bool rthActive,
                   float battVoltage, uint8_t battPercent) {
                   
  // Internal rate limit removed — rcfc.ino now manages the 5Hz schedule entirely 
  // so the ADC polling and telemetry transmission stay perfectly synced.

  TelemetryPacket pkt = {};
  pkt.header      = PACKET_HEADER;
  pkt.packetId    = TELEMETRY_PACKET_ID;
  pkt.seqNum      = ++_seq;
  pkt.latitude    = (int32_t)(gpsGetLat() * 1e7);
  pkt.longitude   = (int32_t)(gpsGetLon() * 1e7);
  pkt.altitude    = gpsGetAltitude();
  pkt.baroAlt     = barometerGetAltitude();
  pkt.pitch       = imuGetPitch();
  pkt.roll        = imuGetRoll();
  // No magnetometer fusion (see imu.cpp) — GPS course is used as a
  // practical heading proxy, only meaningful above a few m/s.
  pkt.yaw         = gpsGetCourse();
  pkt.speed       = gpsGetSpeed();
  pkt.distHome    = navigationDistanceToHome();
  pkt.heading     = (uint16_t)gpsGetCourse();
  pkt.satellites  = gpsGetSatellites();
  pkt.battPercent = battPercent;
  pkt.battVoltage = battVoltage;
  pkt.flightMode  = flightMode;
  pkt.armed       = armed ? 1 : 0;
  pkt.rthActive   = rthActive ? 1 : 0;
  pkt.rssi        = failsafeLinkQualityDbmEstimate();

  radioSendTelemetry(pkt);
}