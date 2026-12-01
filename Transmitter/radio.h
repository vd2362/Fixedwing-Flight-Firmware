#pragma once
#include <Arduino.h>
#include "packet.h"

// ─────────────────────────────────────────────────────────────
//  radio.h  —  E32-900T30D radio interface
// ─────────────────────────────────────────────────────────────

enum E32Mode {
  E32_NORMAL    = 0,   
  E32_WAKEUP    = 1,   
  E32_POWERSAVE = 2,   
  E32_SLEEP     = 3    
};

void radioInit();
void radioSetMode(E32Mode mode);
bool radioIsReady(); 
bool radioSendControl(ControlPacket& pkt);
bool radioReceiveTelemetry(TelemetryPacket& out);