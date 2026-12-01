#include "storage.h"
#include "inputs.h"    // gInputCfg, InputConfig
#include "config.h"    // NVS_NAMESPACE
#include <Preferences.h>

// ─────────────────────────────────────────────────────────────
//  storage.cpp  —  NVS flash persistence
// ─────────────────────────────────────────────────────────────

static Preferences prefs;

void storageLoad() {
  if (!prefs.begin(NVS_NAMESPACE, /*readOnly=*/false)) {
    Serial.println("[NVS] Failed to open namespace — using defaults.");
    return;
  }

  InputConfig& c = gInputCfg;

  if (prefs.isKey("calThr") && prefs.getBytesLength("calThr") == sizeof(AxisCal)) {
    prefs.getBytes("calThr",   &c.calThr,   sizeof(AxisCal));
    prefs.getBytes("calYaw",   &c.calYaw,   sizeof(AxisCal));
    prefs.getBytes("calPitch", &c.calPitch, sizeof(AxisCal));
    prefs.getBytes("calRoll",  &c.calRoll,  sizeof(AxisCal));
  } else {
    Serial.println("[NVS] No saved stick calibration — using defaults for axes.");
  }

  c.trimThr   = prefs.getInt("trimThr",   0);
  c.trimYaw   = prefs.getInt("trimYaw",   0);
  c.trimPitch = prefs.getInt("trimPitch", 0);
  c.trimRoll  = prefs.getInt("trimRoll",  0);

  // Betaflight-style Kinematics Defaults (RC Rate, Super Rate, RC Expo)
  c.rcRateRoll    = prefs.getFloat("rcR_Roll",  1.00f);
  c.sRateRoll     = prefs.getFloat("sR_Roll",   0.70f);
  c.expoRoll      = prefs.getFloat("ex_Roll",   0.00f);

  c.rcRatePitch   = prefs.getFloat("rcR_Pit",   1.00f);
  c.sRatePitch    = prefs.getFloat("sR_Pit",    0.70f);
  c.expoPitch     = prefs.getFloat("ex_Pit",    0.00f);

  c.rcRateYaw     = prefs.getFloat("rcR_Yaw",   1.00f);
  c.sRateYaw      = prefs.getFloat("sR_Yaw",    0.70f);
  c.expoYaw       = prefs.getFloat("ex_Yaw",    0.00f);

  c.cellCount     = prefs.getUChar("cells",     4);

  prefs.end();

  Serial.println("[NVS] Calibration & kinematics loaded from flash.");
}

void storageSave() {
  prefs.begin(NVS_NAMESPACE, /*readOnly=*/false);

  const InputConfig& c = gInputCfg;

  prefs.putBytes("calThr",   &c.calThr,   sizeof(AxisCal));
  prefs.putBytes("calYaw",   &c.calYaw,   sizeof(AxisCal));
  prefs.putBytes("calPitch", &c.calPitch, sizeof(AxisCal));
  prefs.putBytes("calRoll",  &c.calRoll,  sizeof(AxisCal));

  prefs.putInt("trimThr",   c.trimThr);
  prefs.putInt("trimYaw",   c.trimYaw);
  prefs.putInt("trimPitch", c.trimPitch);
  prefs.putInt("trimRoll",  c.trimRoll);

  // Save kinematic curves
  prefs.putFloat("rcR_Roll", c.rcRateRoll);
  prefs.putFloat("sR_Roll",  c.sRateRoll);
  prefs.putFloat("ex_Roll",  c.expoRoll);

  prefs.putFloat("rcR_Pit",  c.rcRatePitch);
  prefs.putFloat("sR_Pit",   c.sRatePitch);
  prefs.putFloat("ex_Pit",   c.expoPitch);

  prefs.putFloat("rcR_Yaw",  c.rcRateYaw);
  prefs.putFloat("sR_Yaw",   c.sRateYaw);
  prefs.putFloat("ex_Yaw",   c.expoYaw);

  prefs.putUChar("cells",    c.cellCount);

  prefs.end();
  Serial.println("[NVS] Config saved to flash.");
}

void storageErase() {
  prefs.begin(NVS_NAMESPACE, false);
  prefs.clear();
  prefs.end();
  Serial.println("[NVS] ⚠ All stored data ERASED. Defaults will apply on next boot.");
}