#pragma once
#include <Arduino.h>
#include "packet.h"

// ─────────────────────────────────────────────────────────────
//  telemetry.h  —  Telemetry state management & Alarm Engine
// ─────────────────────────────────────────────────────────────

enum AlarmPriority {
  ALARM_NONE = 0,
  ALARM_BATT_LOW,    // Single pulse
  ALARM_BATT_CRIT,   // Fast double pulse
  ALARM_LINK_LOST    // Continuous SOS / heavy vibration
};

void telemetryInit();
void telemetryOnReceive(const TelemetryPacket& pkt);

// Evaluates current system state and queues alarms to the FreeRTOS task
void telemetryUpdate();

void telemetryPrint();
bool telemetryIsLinked();
const TelemetryPacket& telemetryLatest();