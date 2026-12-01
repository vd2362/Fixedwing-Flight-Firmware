#include "radio.h"
#include "config.h"
#include <string.h>

static uint8_t  _rxBuf[sizeof(TelemetryPacket)];
static uint16_t _rxIdx = 0;

static bool validateTelemetryFrame(const uint8_t* buf, size_t len) {
  if (len != sizeof(TelemetryPacket)) return false;
  if (buf[0] != PACKET_HEADER) return false;
  if (buf[1] != TELEMETRY_PACKET_ID) return false;

  const uint8_t expectedChecksum = calcChecksum(buf, sizeof(TelemetryPacket) - 1);
  return (expectedChecksum == buf[sizeof(TelemetryPacket) - 1]);
}

void radioInit() {
  pinMode(PIN_E32_M0,  OUTPUT);
  pinMode(PIN_E32_M1,  OUTPUT);
  pinMode(PIN_E32_AUX, INPUT);

  E32_SERIAL.begin(E32_BAUD, SERIAL_8N1, PIN_E32_RX, PIN_E32_TX);

  radioSetMode(E32_NORMAL);
  Serial.println("[RADIO] E32-900T30D ready — NORMAL mode, 868 MHz");
}

void radioSetMode(E32Mode mode) {
  digitalWrite(PIN_E32_M0, (mode & 0x01) ? HIGH : LOW);
  digitalWrite(PIN_E32_M1, (mode & 0x02) ? HIGH : LOW);

  uint32_t t = millis();
  while (digitalRead(PIN_E32_AUX) == LOW && millis() - t < 500) {
    delay(1);
  }
  delay(10);  
}

// Added missing implementation for radioIsReady()
bool radioIsReady() {
  return digitalRead(PIN_E32_AUX) == HIGH;
}

// Updated return type from void to bool to match header and calling logic
bool radioSendControl(ControlPacket& pkt) {
  if (pkt.header != PACKET_HEADER || pkt.packetId != CONTROL_PACKET_ID) {
    return false;
  }

  uint32_t t = millis();
  while (digitalRead(PIN_E32_AUX) == LOW && millis() - t < 20) {
    delayMicroseconds(500); 
  }
  
  if (digitalRead(PIN_E32_AUX) == LOW) {
    return false; // Module remained busy, tx failed
  }
  
  pkt.checksum = calcChecksum(reinterpret_cast<uint8_t*>(&pkt), sizeof(ControlPacket) - 1);
  E32_SERIAL.write(reinterpret_cast<uint8_t*>(&pkt), sizeof(ControlPacket));
  return true;
}

bool radioReceiveTelemetry(TelemetryPacket& out) {
  while (E32_SERIAL.available()) {
    const uint8_t b = static_cast<uint8_t>(E32_SERIAL.read());

    if (_rxIdx == 0) {
      if (b != PACKET_HEADER) {
        continue;
      }
      _rxBuf[_rxIdx++] = b;
      continue;
    }

    _rxBuf[_rxIdx++] = b;

    if (_rxIdx < sizeof(TelemetryPacket)) {
      if (_rxIdx == 2 && _rxBuf[1] != TELEMETRY_PACKET_ID) {
        _rxIdx = 0;
      }
      continue;
    }

    if (validateTelemetryFrame(_rxBuf, sizeof(TelemetryPacket))) {
      memcpy(&out, _rxBuf, sizeof(TelemetryPacket));
      _rxIdx = 0;
      return true;
    }

    // Packet is corrupt or split. Slide the window left one byte and keep searching.
    memmove(_rxBuf, _rxBuf + 1, sizeof(TelemetryPacket) - 1);
    _rxIdx = sizeof(TelemetryPacket) - 1;
  }
  return false;
}