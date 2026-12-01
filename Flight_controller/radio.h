#pragma once
#include <Arduino.h>
#include "packet.h"

// ─────────────────────────────────────────────────────────────
//  radio.h  —  E32-900T30D radio interface (plane side)
// ─────────────────────────────────────────────────────────────

enum E32Mode {
  E32_NORMAL    = 0,
  E32_WAKEUP    = 1,
  E32_POWERSAVE = 2,
  E32_SLEEP     = 3
};

void radioInit();
void radioSetMode(E32Mode mode);

// Non-blocking. Returns true & fills `out` only when a full packet
// with a valid header, checksum, AND matching bindKey is received.
bool radioReceiveControl(ControlPacket& out);

// Sends a telemetry packet. Waits briefly for AUX (module idle)
// before transmitting, to reduce collision with the TX's stream.
void radioSendTelemetry(TelemetryPacket& pkt);
