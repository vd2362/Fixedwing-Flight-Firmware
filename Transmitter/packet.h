#pragma once
#include <stdint.h>
#include <Arduino.h>

// ─────────────────────────────────────────────────────────────
//  packet.h  —  Wire packet definitions
// ─────────────────────────────────────────────────────────────

// 2-Mode Flight Configuration
enum FlightMode : uint8_t {
  FLIGHT_MODE_MANUAL     = 0,  // Mode 1: Full user control
  FLIGHT_MODE_STABILIZED = 2   // Mode 2: Altitude & speed lock (direction control only)
};

#pragma pack(push, 1)
struct ControlPacket {
  uint8_t  header;       
  uint8_t  packetId;     
  uint16_t bindKey;      
  uint32_t seqNum;       
  uint16_t throttle;     
  uint16_t yaw;          
  uint16_t pitch;        
  uint16_t roll;         
  uint8_t  aux1;         
  uint8_t  aux2;         
  uint8_t  aux3;         
  uint8_t  flightMode;   
  uint8_t  checksum;     
};

struct TelemetryPacket {
  uint8_t  header;
  uint8_t  packetId;     
  uint32_t seqNum;
  int32_t  latitude;
  int32_t  longitude;
  float    altitude;     
  float    baroAlt;      
  float    pitch;        
  float    roll;
  float    yaw;
  float    speed;        
  float    distHome;     
  uint16_t heading;      
  uint8_t  satellites;
  uint8_t  battPercent;
  float    battVoltage;
  uint8_t  flightMode;
  uint8_t  armed;
  uint8_t  rthActive;
  int8_t   rssi;         
  uint8_t  checksum;
};
#pragma pack(pop)

uint8_t calcChecksum(const uint8_t* data, size_t len);
const char* getFlightModeName(uint8_t mode);