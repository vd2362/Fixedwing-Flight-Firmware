#include "flightcontrol.h"
#include "config.h"
#include "imu.h"
#include "barometer.h"
#include "navigation.h"
#include "gps.h"
#include "pid.h"
#include "tecs.h"

// ── Inner Loop Rate PIDs ─────────────────────────────────────────────
static PID rollRatePID (ROLL_RATE_KP,  ROLL_RATE_KI,  ROLL_RATE_KD,  -500.0f, 500.0f);
static PID pitchRatePID(PITCH_RATE_KP, PITCH_RATE_KI, PITCH_RATE_KD, -500.0f, 500.0f);

static uint32_t _lastUpdateUs    = 0;       
static uint8_t  _lastMode        = 255;     
static float    _rthTargetAlt    = RTH_MIN_ALTITUDE_M;
static float    _altHoldTarget   = 0.0f;
static float    _lockedSpeedMps  = TECS_CRUISE_SPEED_MPS;

void flightControlInit() {
  Serial.println("[FC] 2-Mode (Manual / Stabilized Alt+Spd Lock) + Failsafe RTH mixer ready.");
}

static float stickToScale(uint16_t us, float maxScale) {
  float norm = (us - 1500) / 500.0f;
  return constrain(norm, -1.0f, 1.0f) * maxScale;
}

void flightControlUpdate(const ControlPacket& ctrl,
                         uint8_t effectiveMode,
                         bool homeValid,
                         uint16_t& outAileronUs,
                         uint16_t& outElevatorUs,
                         uint16_t& outRudderUs,
                         uint16_t& outEscUs) {
                         
  uint32_t nowUs = micros();
  float dt = (_lastUpdateUs == 0) ? 0.002f : (nowUs - _lastUpdateUs) / 1000000.0f;
  dt = constrain(dt, 0.0001f, 0.1f);
  _lastUpdateUs = nowUs;

  // Normalize any legacy mode 1 signal into MODE_STABILIZED (2)
  if (effectiveMode == 1) {
    effectiveMode = MODE_STABILIZED;
  }

  // Reset inner PIDs and TECS integrals on mode transitions
  if (effectiveMode != _lastMode) {
    rollRatePID.reset();
    pitchRatePID.reset();
    tecsReset(); 
  }

  // MODE 2 (MODE_STABILIZED): Latch current altitude and lock speed on switch flip
  if (effectiveMode == MODE_STABILIZED && _lastMode != MODE_STABILIZED) {
    _altHoldTarget = barometerGetAltitude();
    // Lock current GPS speed if flying fast enough, otherwise lock to TECS_CRUISE_SPEED_MPS (12 m/s)
    float curSpd = gpsGetSpeed();
    _lockedSpeedMps = (curSpd >= TECS_MIN_SPEED_MPS)
                        ? constrain(curSpd, TECS_MIN_SPEED_MPS, TECS_MAX_SPEED_MPS)
                        : TECS_CRUISE_SPEED_MPS;
  }

  // FAILSAFE OVERRIDE (MODE_RTH): Latch RTH altitude and L1 track to Home
  if (effectiveMode == MODE_RTH && _lastMode != MODE_RTH) {
    _rthTargetAlt = max(barometerGetAltitude(), RTH_MIN_ALTITUDE_M);
    navigationSetRTHTrack();
  }
  _lastMode = effectiveMode;

  // ── MODE 1: MANUAL (Full User Control — Direct Stick Passthrough) ──
  if (effectiveMode == MODE_MANUAL) {
    outAileronUs  = constrain(ctrl.roll,     1000, 2000);
    outElevatorUs = constrain(ctrl.pitch,    1000, 2000);
    outRudderUs   = constrain(ctrl.yaw,      1000, 2000);
    outEscUs      = constrain(ctrl.throttle, 1000, 2000);
    return;
  }

  float    desiredRoll     = 0.0f;
  float    desiredPitch    = 0.0f;
  float    targetRollRate  = 0.0f;
  float    targetPitchRate = 0.0f;
  uint16_t rudderUs        = ctrl.yaw; 
  uint16_t escUs           = 1000;
  float    tecsThrottlePct = 0.0f;

  // ── Calculate Target Angles & Speeds for Stabilized & Failsafe RTH ─
  switch (effectiveMode) {
    // ── MODE 2: STABILIZED (Altitude & Speed Lock, User Steers Direction) ──
    case MODE_STABILIZED:
    default:
      // Pilot controls bank angle (Roll stick) and Rudder (Yaw stick) to change direction
      desiredRoll = stickToScale(ctrl.roll, MAX_BANK_ANGLE_DEG);
      rudderUs    = ctrl.yaw;
      // TECS automatically controls Pitch (Elevator) and Throttle (ESC) to lock Altitude & Speed
      tecsUpdate(_altHoldTarget, barometerGetAltitude(), _lockedSpeedMps, gpsGetSpeed(), dt, desiredPitch, tecsThrottlePct);
      escUs       = map((long)tecsThrottlePct, 0, 100, 1000, 2000);
      break;

    // ── FAILSAFE: RETURN TO HOME (Triggered Automatically on Link Loss) ────
    case MODE_RTH:
      if (homeValid) {
        desiredRoll = constrain(navigationGetRTHBankCommand(), -RTH_MAX_BANK_DEG, RTH_MAX_BANK_DEG);
        tecsUpdate(_rthTargetAlt, barometerGetAltitude(), TECS_CRUISE_SPEED_MPS, gpsGetSpeed(), dt, desiredPitch, tecsThrottlePct);
        escUs       = map((long)tecsThrottlePct, 0, 100, 1000, 2000);
        rudderUs    = 1500;  
      } else {
        // GPS fail: blind level glide
        desiredRoll  = 0.0f;
        desiredPitch = GLIDE_PITCH_DEG;
        rudderUs     = 1500;
        escUs        = map(GLIDE_THROTTLE_PCT, 0, 100, 1000, 2000);
      }
      break;
  }

  // ── OUTER LOOP: Angle P-Controller ──────────────────────────
  float rollAngle  = imuGetRoll();
  float pitchAngle = imuGetPitch();
  float rollRate   = imuGetGyroRollRate();
  float pitchRate  = imuGetGyroPitchRate();

  targetRollRate  = constrain((desiredRoll  - rollAngle)  * ROLL_ANGLE_P,  -MAX_ROLL_RATE_DPS,  MAX_ROLL_RATE_DPS);
  targetPitchRate = constrain((desiredPitch - pitchAngle) * PITCH_ANGLE_P, -MAX_PITCH_RATE_DPS, MAX_PITCH_RATE_DPS);

  // ── INNER LOOP: Rate PID Controller ─────────────────────────
  float rollOut  = rollRatePID.update(targetRollRate,  rollRate,  dt);
  float pitchOut = pitchRatePID.update(targetPitchRate, pitchRate, dt);

  // ── Apply outputs to actuators ──────────────────────────────
  outAileronUs  = (uint16_t)constrain(1500 + rollOut,  1000, 2000);
  outElevatorUs = (uint16_t)constrain(1500 + pitchOut, 1000, 2000);
  outRudderUs   = constrain(rudderUs, 1000, 2000);
  outEscUs      = (uint16_t)constrain(escUs, 1000, 2000);
}