#pragma once
#include <Arduino.h>

// ─────────────────────────────────────────────────────────────
//  failsafe.h  —  Signal-loss detection → forces RTH
// ─────────────────────────────────────────────────────────────

void failsafeInit();

// Call every time a valid, checksum-passed control packet arrives.
void failsafeNotifyPacketReceived();

// Call every loop. Returns true if no valid packet has arrived
// within FAILSAFE_TIMEOUT_MS — the caller should then force RTH.
bool failsafeUpdate();

bool failsafeIsTriggered();

// Rough link-quality estimate from recent packet success rate,
// expressed as a pseudo-RSSI (dBm) for display purposes ONLY.
// This is NOT real hardware RSSI — true RSSI requires enabling
// the E32's RSSI-byte feature via its config tool / AT commands.
int8_t failsafeLinkQualityDbmEstimate();
