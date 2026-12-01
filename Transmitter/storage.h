#pragma once

// ─────────────────────────────────────────────────────────────
//  storage.h  —  NVS flash persistence (calibration & kinematics)
// ─────────────────────────────────────────────────────────────

void storageLoad();
void storageSave();
void storageErase();