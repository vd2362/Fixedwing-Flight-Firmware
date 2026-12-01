#include "packet.h"

// ─────────────────────────────────────────────────────────────
//  packet.cpp  —  Packet utility implementations
// ─────────────────────────────────────────────────────────────

/**
 * 8-bit CRC, Dallas/Maxim 1-Wire polynomial (x^8 + x^5 + x^4 + 1).
 *
 * ⚠ Must stay byte-identical to the transmitter's packet.cpp
 *   — both sides compute this the same way to validate each other.
 * Call with sizeof(packet)-1 to skip the checksum byte itself.
 */
uint8_t calcChecksum(const uint8_t* data, size_t len) {
  uint8_t crc = 0;
  for (size_t i = 0; i < len; i++) {
    uint8_t inbyte = data[i];
    for (uint8_t b = 0; b < 8; b++) {
      uint8_t mix = (crc ^ inbyte) & 0x01;
      crc >>= 1;
      if (mix) crc ^= 0x8C;
      inbyte >>= 1;
    }
  }
  return crc;
}

const char* getFlightModeName(uint8_t mode) {
  switch (mode) {
    case FLIGHT_MODE_MANUAL:
      return "MANUAL";
    case 1:
    case FLIGHT_MODE_STABILIZED:
      return "STABILIZED"; // Locks Altitude & Speed; user controls direction
    case FLIGHT_MODE_RTH:
      return "RTH";        // Failsafe Return to Home
    default:
      return "UNKNOWN";
  }
}