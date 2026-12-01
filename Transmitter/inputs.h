#pragma once
#include <Arduino.h>
#include "packet.h"

// ─────────────────────────────────────────────────────────────
//  inputs.h  —  Joystick reading, calibration & kinematics
// ─────────────────────────────────────────────────────────────

struct AxisCal {
  int minVal  = 0;
  int center  = 2048;
  int maxVal  = 4095;
};

struct InputConfig {
  AxisCal calThr, calYaw, calPitch, calRoll;
  int     trimThr   = 0;    
  int     trimYaw   = 0;
  int     trimPitch = 0;
  int     trimRoll  = 0;

  // Betaflight-Style Kinematics
  float   rcRateRoll  = 1.00f;  
  float   sRateRoll   = 0.70f;
  float   expoRoll    = 0.00f; 

  float   rcRatePitch = 1.00f;  
  float   sRatePitch  = 0.70f;
  float   expoPitch   = 0.00f; 

  float   rcRateYaw   = 1.00f;  
  float   sRateYaw    = 0.70f;
  float   expoYaw     = 0.00f; 

  uint8_t cellCount   = 4; // Defaulting to 4S
};

extern InputConfig gInputCfg;

void inputsInit();
void inputsRead(ControlPacket& pkt, uint32_t seqNum);
void inputsCalibrate();
void inputsAdjustPitchTrim(int step);
void inputsPrintDebug();