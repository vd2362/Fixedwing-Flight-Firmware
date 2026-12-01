#include "radio.h"
#include "config.h"

// ─────────────────────────────────────────────────────────────
//  radio.cpp  —  E32-900T30D driver (plane side)
// ─────────────────────────────────────────────────────────────

static uint8_t  _rxBuf[sizeof(ControlPacket)];
static uint16_t _rxIdx = 0;

void radioInit() {
  pinMode(PIN_E32_M0,  OUTPUT);
  pinMode(PIN_E32_M1,  OUTPUT);
  pinMode(PIN_E32_AUX, INPUT);

  E32_SERIAL.begin(E32_BAUD, SERIAL_8N1, PIN_E32_RX, PIN_E32_TX);

  radioSetMode(E32_NORMAL);
  Serial.println("[RADIO] E32-900T30D ready — NORMAL mode, 868MHz");
}

void radioSetMode(E32Mode mode) {
  digitalWrite(PIN_E32_M0, (mode & 0x01) ? HIGH : LOW);
  digitalWrite(PIN_E32_M1, (mode & 0x02) ? HIGH : LOW);

  // Keep the AUX wait bounded and short. A long blocking wait during boot can
  // trigger the ESP32 task watchdog and reset the board before tasks start.
  uint32_t t = millis();
  while (digitalRead(PIN_E32_AUX) == LOW && millis() - t < 100) delay(1);
  delay(1);
}

bool radioReceiveControl(ControlPacket& out) {
  while (E32_SERIAL.available()) {
    uint8_t b = E32_SERIAL.read();

    // Append to buffer or slide the window left if full
    if (_rxIdx < sizeof(ControlPacket)) {
      _rxBuf[_rxIdx++] = b;
    } else {
      memmove(_rxBuf, _rxBuf + 1, sizeof(ControlPacket) - 1);
      _rxBuf[sizeof(ControlPacket) - 1] = b;
    }

    // Early rejection: prevent filling buffer with garbage
    if (_rxIdx == 1 && _rxBuf[0] != PACKET_HEADER) {
      _rxIdx = 0;
    } 
    else if (_rxIdx == 2 && _rxBuf[1] != CONTROL_PACKET_ID) {
      if (_rxBuf[1] == PACKET_HEADER) {
        _rxBuf[0] = PACKET_HEADER;
        _rxIdx = 1;
      } else {
        _rxIdx = 0;
      }
    } 
    // Buffer is full: Verify Checksum and Bind Key
    else if (_rxIdx == sizeof(ControlPacket)) {
      uint8_t cs = calcChecksum(_rxBuf, sizeof(ControlPacket) - 1);
      
      if (cs == _rxBuf[sizeof(ControlPacket) - 1]) {
        ControlPacket tmp;
        memcpy(&tmp, _rxBuf, sizeof(ControlPacket));
        
        if (tmp.bindKey == BIND_KEY) {
          memcpy(&out, &tmp, sizeof(ControlPacket));
          _rxIdx = 0; 
          return true;  
        }
      }
      
      // Checksum or Bind Key failed (dropped byte mid-packet). 
      // Slide left by 1 to recover sync instantly.
      memmove(_rxBuf, _rxBuf + 1, sizeof(ControlPacket) - 1);
      _rxIdx--; 
    }
  }
  return false;
}

void radioSendTelemetry(TelemetryPacket& pkt) {
  // Non-blocking check. If the module is busy receiving or transmitting, 
  // DO NOT BLOCK the FC loop. Just drop this telemetry frame; we will try again next cycle.
  if (digitalRead(PIN_E32_AUX) == LOW) {
    return;
  }

  pkt.checksum = calcChecksum(reinterpret_cast<uint8_t*>(&pkt),
                              sizeof(TelemetryPacket) - 1);
  E32_SERIAL.write(reinterpret_cast<uint8_t*>(&pkt), sizeof(TelemetryPacket));
}