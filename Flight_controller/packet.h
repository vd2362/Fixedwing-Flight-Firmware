#pragma once
#include <stdint.h>
#include <Arduino.h>

// ─────────────────────────────────────────────────────────────
//  packet.h  —  Wire packet definitions
//  ⚠ MUST STAY BYTE-IDENTICAL TO THE TRANSMITTER'S packet.h
//    or the checksum/parsing will silently fail.
// ─────────────────────────────────────────────────────────────

// 2-Mode Flight Configuration (+ Failsafe RTH)
enum FlightMode : uint8_t {
  FLIGHT_MODE_MANUAL     = 0,  // Mode 1: Full user control
  FLIGHT_MODE_STABILIZED = 2,  // Mode 2: Altitude & speed lock (direction control only)
  FLIGHT_MODE_RTH        = 4   // Failsafe Override: Autonomous Return to Home
};

// ── Control Packet  (TX → Plane, 20 Hz) ─────────────────────
#pragma pack(push, 1)
struct ControlPacket {
  uint8_t  header;       // Always PACKET_HEADER (0x55)
  uint8_t  packetId;     // CONTROL_PACKET_ID   (0xA1)
  uint16_t bindKey;      // Auth key — must match receiver
  uint32_t seqNum;       // Rolling sequence number
  uint16_t throttle;     // 1000–2000 µs
  uint16_t yaw;          // 1000–2000 µs
  uint16_t pitch;        // 1000–2000 µs
  uint16_t roll;         // 1000–2000 µs
  uint8_t  aux1;         // 0 = Manual, 1 = Stabilized (2-pos mode switch)
  uint8_t  aux2;         // 0 (Unused)
  uint8_t  aux3;         // 0 or 1  (Arm/Disarm)
  uint8_t  flightMode;   // 0 = Manual, 2 = Stabilized (Alt+Spd Lock), 4 = Failsafe RTH
  uint8_t  checksum;     // CRC-8 (Dallas/Maxim) of all preceding bytes
};

// ── Telemetry Packet  (Plane → TX) ──────────────────────────
struct TelemetryPacket {
  uint8_t  header;
  uint8_t  packetId;     // TELEMETRY_PACKET_ID (0xB2)
  uint32_t seqNum;
  int32_t  latitude;
  int32_t  longitude;
  float    altitude;     // GPS altitude (m)
  float    baroAlt;      // BMP280 altitude (m), relative to arm point
  float    pitch;        // degrees
  float    roll;
  float    yaw;
  float    speed;        // m/s (or km/h depending on telemetry packing)
  float    distHome;     // metres from home
  uint16_t heading;      // 0–360°
  uint8_t  satellites;
  uint8_t  battPercent;
  float    battVoltage;
  uint8_t  flightMode;
  uint8_t  armed;
  uint8_t  rthActive;
  int8_t   rssi;         // dBm as reported by FC
  uint8_t  checksum;
};
#pragma pack(pop)

// ── Utility ──────────────────────────────────────────────────
uint8_t calcChecksum(const uint8_t* data, size_t len);
const char* getFlightModeName(uint8_t mode);