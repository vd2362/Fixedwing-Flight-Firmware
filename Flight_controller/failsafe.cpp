#include "failsafe.h"
#include "config.h"

static uint32_t _lastPacketMs        = 0;
static uint32_t _recoveryStartMs     = 0;
static bool     _triggered           = false;
static uint32_t _packetsInWindow     = 0;
static uint32_t _windowStartMs       = 0;
static float    _successRatio         = 1.0f;

void failsafeInit() {
  uint32_t now = millis();
  _lastPacketMs    = now;
  _windowStartMs   = now;
  _recoveryStartMs = now;
}

void failsafeNotifyPacketReceived() {
  uint32_t now = millis();

  // If the link resumes after a gap, start a fresh recovery window.
  if (now - _lastPacketMs > 100) {
    _recoveryStartMs = now;
  }

  _lastPacketMs = now;
  _packetsInWindow++;
}

bool failsafeUpdate() {
  uint32_t now = millis();

  if (now - _windowStartMs >= 1000) {
    _successRatio = constrain((float)_packetsInWindow / ASSUMED_TX_HZ, 0.0f, 1.0f);
    _packetsInWindow = 0;
    _windowStartMs = now;
  }

  // Trigger failsafe if no packets have arrived within the timeout.
  if (now - _lastPacketMs > FAILSAFE_TIMEOUT_MS) {
    if (!_triggered) {
      Serial.println("[FAILSAFE] *** SIGNAL LOST — FORCING RTH ***");
    }
    _triggered = true;
    _recoveryStartMs = now;
  }
  // Recover only after a continuous, healthy packet stream is observed for 500ms.
  else if (_triggered) {
    if (now - _lastPacketMs <= 100) {
      if (_recoveryStartMs == 0) {
        _recoveryStartMs = now;
      }

      if ((now - _recoveryStartMs) > 500) {
        Serial.println("[FAILSAFE] Signal RECOVERED and stable. Releasing RTH.");
        _triggered = false;
        _recoveryStartMs = now;
      }
    } else {
      _recoveryStartMs = now;
    }
  }

  return _triggered;
}

bool failsafeIsTriggered() { return _triggered; }

int8_t failsafeLinkQualityDbmEstimate() {
  return (int8_t)(-100 + (int)(_successRatio * 70.0f));
}