#pragma once
#include <Arduino.h>
#include "packet.h"
#include <TFT_eSPI.h>
#include <math.h>

// ─────────────────────────────────────────────────────────────
//  display.h  —  ST7789 240x240 TFT Interface (TFT_eSPI)
//                Graphical Primary Flight Display (PFD)
// ─────────────────────────────────────────────────────────────

#define TFT_WIDTH     240
#define TFT_HEIGHT    240

void displayInit();
void displayUpdate(const ControlPacket& ctrl, const TelemetryPacket& tlm, bool linked);
void displayForceRefresh();
void displayWarning(const char* line1, const char* line2 = nullptr);
void displaySplash();