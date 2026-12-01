#pragma once
#include <Arduino.h>

// ─────────────────────────────────────────────────────────────
//  imu.h  —  MPU-9250 (accel+gyro) Hardware SPI driver
//            + Madgwick Quaternion AHRS (6-DoF)
// ─────────────────────────────────────────────────────────────

void imuInit();

// Call every loop — reads the sensor over SPI and updates the
// Madgwick filter.
void imuUpdate();

// Euler Angles (Extracted from Quaternion)
float imuGetRoll();          // degrees, + = right wing down
float imuGetPitch();         // degrees, + = nose up
float imuGetYaw();           // degrees, relative to boot heading

// Raw Gyro Rates
float imuGetGyroRollRate();  // deg/s
float imuGetGyroPitchRate(); // deg/s
float imuGetGyroYawRate();   // deg/s

// Quaternion State (For Blackbox/Telemetry)
void  imuGetQuaternion(float &w, float &x, float &y, float &z);

bool  imuIsHealthy();