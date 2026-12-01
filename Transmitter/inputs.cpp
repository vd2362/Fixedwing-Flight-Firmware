#include "inputs.h"
#include "config.h"
#include <math.h>

InputConfig gInputCfg;

struct BiquadFilter {
  float b0, b1, b2, a1, a2;
  float x1 = 0, x2 = 0, y1 = 0, y2 = 0;
  bool initialized = false;

  void configure(float sampleFreq, float cutoffFreq) {
    float omega = 2.0f * PI * cutoffFreq / sampleFreq;
    float sn = sin(omega);
    float cs = cos(omega);
    float alpha = sn / (2.0f * 0.70710678f); 

    float a0 = 1.0f + alpha;
    b0 = ((1.0f - cs) / 2.0f) / a0;
    b1 = (1.0f - cs) / a0;
    b2 = ((1.0f - cs) / 2.0f) / a0;
    a1 = (-2.0f * cs) / a0;
    a2 = (1.0f - alpha) / a0;
  }

  float apply(float x) {
    if (!initialized) {
      x1 = x2 = y1 = y2 = x;
      initialized = true;
    }
    float y = b0 * x + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
    x2 = x1;
    x1 = x;
    y2 = y1;
    y1 = y;
    return y;
  }
};

static BiquadFilter filterThr, filterYaw, filterPitch, filterRoll;

static int readADCFiltered(int pin, BiquadFilter &filter) {
  long sum = 0;
  for (int i = 0; i < ADC_SAMPLES; i++) {
    sum += analogRead(pin);
  }
  float avg = sum / (float)ADC_SAMPLES;
  return (int)filter.apply(avg);
}

static uint16_t mapThrottle(int raw, const AxisCal& cal, int trim) {
  int us = map(raw, cal.minVal, cal.maxVal, 1000, 2000);
  return (uint16_t)constrain(us + trim, 1000, 2000);
}

static uint16_t mapAxis(int raw, const AxisCal& cal, int trim) {
  int us;
  const int deadband = 20; 

  if (abs(raw - cal.center) <= deadband) {
    us = 1500; 
  } else if (raw < cal.center - deadband) {
    us = map(raw, cal.minVal, cal.center - deadband, 1000, 1500);
  } else {
    us = map(raw, cal.center + deadband, cal.maxVal, 1500, 2000);
  }
  
  return (uint16_t)constrain(us + trim, 1000, 2000);
}

static uint16_t applyBetaflightRates(uint16_t us, float rcRate, float sRate, float expo) {
  float x = (us - 1500.0f) / 500.0f; 
  float abs_x = abs(x);
  float x_expo = x * (pow(abs_x, 3.0f) * expo + (1.0f - expo));
  
  sRate = constrain(sRate, 0.0f, 0.99f); 
  float y = x_expo / (1.0f - (abs_x * sRate));
  float y_norm = y * (1.0f - sRate) * rcRate;

  return (uint16_t)constrain((int)(y_norm * 500.0f) + 1500, 1000, 2000);
}

void inputsInit() {
  analogReadResolution(ADC_RESOLUTION);
  analogSetAttenuation(ADC_11db);

  pinMode(PIN_SW_MODE, INPUT_PULLUP);
  pinMode(PIN_SW_ARM,  INPUT_PULLUP);

  filterThr.configure((float)TX_RATE_HZ, 5.0f);
  filterYaw.configure((float)TX_RATE_HZ, 5.0f);
  filterPitch.configure((float)TX_RATE_HZ, 5.0f);
  filterRoll.configure((float)TX_RATE_HZ, 5.0f);

  Serial.println("[INPUTS] ADC, 2-pos mode switch, arm switch, and Biquad filters initialised.");
}

void inputsRead(ControlPacket& pkt, uint32_t seqNum) {
  InputConfig& c = gInputCfg;

  uint16_t thr   = mapThrottle(readADCFiltered(PIN_THR_Y, filterThr), c.calThr, c.trimThr);
  uint16_t yaw   = mapAxis(readADCFiltered(PIN_YAW_X, filterYaw),     c.calYaw,   c.trimYaw);
  uint16_t pitch = mapAxis(readADCFiltered(PIN_PITCH_Y, filterPitch), c.calPitch, c.trimPitch);
  uint16_t roll  = mapAxis(readADCFiltered(PIN_ROLL_X, filterRoll),   c.calRoll,  c.trimRoll);

  roll  = applyBetaflightRates(roll,  c.rcRateRoll,  c.sRateRoll,  c.expoRoll);
  pitch = applyBetaflightRates(pitch, c.rcRatePitch, c.sRatePitch, c.expoPitch);
  yaw   = applyBetaflightRates(yaw,   c.rcRateYaw,   c.sRateYaw,   c.expoYaw);

  // 2-Position Switch Logic:
  // LOW (Grounded) = Stabilized Mode | HIGH (Open/Pull-up) = Manual Mode
  bool isStabilized = (digitalRead(PIN_SW_MODE) == LOW);
  bool armed        = (digitalRead(PIN_SW_ARM)  == LOW);

  uint8_t mode = isStabilized ? FLIGHT_MODE_STABILIZED : FLIGHT_MODE_MANUAL;

  pkt.header     = PACKET_HEADER;
  pkt.packetId   = CONTROL_PACKET_ID;
  pkt.bindKey    = BIND_KEY;
  pkt.seqNum     = seqNum;
  pkt.throttle   = thr;
  pkt.yaw        = yaw;
  pkt.pitch      = pitch;
  pkt.roll       = roll;
  pkt.aux1       = isStabilized ? 1 : 0;
  pkt.aux2       = 0;
  pkt.aux3       = armed ? 1 : 0;
  pkt.flightMode = mode;
  pkt.checksum   = calcChecksum(reinterpret_cast<uint8_t*>(&pkt), sizeof(ControlPacket) - 1);
}

void inputsCalibrate() {
  InputConfig& c = gInputCfg;
  Serial.println("\n[CAL] ════ STICK CALIBRATION ════");
  Serial.println("[CAL] THROTTLE: move it from FULL BOTTOM to FULL TOP slowly.");
  Serial.println("[CAL] OTHER STICKS: move to all 4 corners.");
  Serial.println("[CAL] Press ENTER (or toggle ARM switch) when done...");

  c.calThr.minVal = c.calYaw.minVal = c.calPitch.minVal = c.calRoll.minVal = 4095;
  c.calThr.maxVal = c.calYaw.maxVal = c.calPitch.maxVal = c.calRoll.maxVal = 0;

  const uint32_t calibrationTimeoutMs = 30000;
  uint32_t startMs = millis();
  bool initialArmState = digitalRead(PIN_SW_ARM);

  while (millis() - startMs < calibrationTimeoutMs &&
         !Serial.available() &&
         (digitalRead(PIN_SW_ARM) == initialArmState)) {
    c.calThr.minVal   = min(c.calThr.minVal,   (int)analogRead(PIN_THR_Y));
    c.calThr.maxVal   = max(c.calThr.maxVal,   (int)analogRead(PIN_THR_Y));
    c.calYaw.minVal   = min(c.calYaw.minVal,   (int)analogRead(PIN_YAW_X));
    c.calYaw.maxVal   = max(c.calYaw.maxVal,   (int)analogRead(PIN_YAW_X));
    c.calPitch.minVal = min(c.calPitch.minVal, (int)analogRead(PIN_PITCH_Y));
    c.calPitch.maxVal = max(c.calPitch.maxVal, (int)analogRead(PIN_PITCH_Y));
    c.calRoll.minVal  = min(c.calRoll.minVal,  (int)analogRead(PIN_ROLL_X));
    c.calRoll.maxVal  = max(c.calRoll.maxVal,  (int)analogRead(PIN_ROLL_X));
    delay(20);
  }

  if (millis() - startMs >= calibrationTimeoutMs) {
    Serial.println("[CAL] Calibration timed out; using current values.");
    return;
  }
  
  while (Serial.available()) Serial.read(); 
  delay(300); 

  c.calThr.maxVal   = max((int)c.calThr.maxVal,   c.calThr.minVal + 1);
  c.calYaw.maxVal   = max((int)c.calYaw.maxVal,   c.calYaw.minVal + 1);
  c.calPitch.maxVal = max((int)c.calPitch.maxVal, c.calPitch.minVal + 1);
  c.calRoll.maxVal  = max((int)c.calRoll.maxVal,  c.calRoll.minVal + 1);
  c.calThr.center   = (c.calThr.minVal + c.calThr.maxVal) / 2; 

  Serial.println("[CAL] Release YAW, PITCH, ROLL sticks to CENTER.");
  Serial.println("[CAL] Press ENTER (or toggle ARM switch) to confirm...");
  
  startMs = millis();
  initialArmState = digitalRead(PIN_SW_ARM);
  while (millis() - startMs < calibrationTimeoutMs &&
         !Serial.available() &&
         (digitalRead(PIN_SW_ARM) == initialArmState)) {
    delay(20);
  }
  if (millis() - startMs >= calibrationTimeoutMs) {
    Serial.println("[CAL] Centering step timed out; continuing with measured center values.");
  }
  while (Serial.available()) Serial.read();
  delay(300);

  long yawSum = 0, pitchSum = 0, rollSum = 0;
  for (int i = 0; i < 50; i++) {
    yawSum   += analogRead(PIN_YAW_X);
    pitchSum += analogRead(PIN_PITCH_Y);
    rollSum  += analogRead(PIN_ROLL_X);
    delay(2); 
  }

  c.calYaw.center   = yawSum / 50;
  c.calPitch.center = pitchSum / 50;
  c.calRoll.center  = rollSum / 50;
  Serial.println("[CAL] Calibration complete.");

  // --- SAFETY BLOCK ---
  // PIN_SW_ARM is LOW when ARMED. Block execution until DISARMED (HIGH).
  if (digitalRead(PIN_SW_ARM) == LOW) {
    Serial.println("[CAL] HAZARD: Switch is ARMED. Move to DISARM to resume transmission.");
    while (digitalRead(PIN_SW_ARM) == LOW) {
      delay(20);
    }
  }
  Serial.println("[CAL] Safe to resume.");
}

void inputsAdjustPitchTrim(int step) {
  gInputCfg.trimPitch = constrain(gInputCfg.trimPitch + step, -100, 100);
}

void inputsPrintDebug() {
  InputConfig& c = gInputCfg;
  bool isStabilized = (digitalRead(PIN_SW_MODE) == LOW);
  uint8_t mode = isStabilized ? FLIGHT_MODE_STABILIZED : FLIGHT_MODE_MANUAL;
  
  // Use raw analogRead() to prevent advancing the Biquad filter state out-of-band
  Serial.printf("[IN] Thr:%4d Yaw:%4d Pitch:%4d Roll:%4d | Mode: %s\n",
    mapThrottle(analogRead(PIN_THR_Y), c.calThr, c.trimThr),
    mapAxis(analogRead(PIN_YAW_X),     c.calYaw,   c.trimYaw),
    mapAxis(analogRead(PIN_PITCH_Y), c.calPitch, c.trimPitch),
    mapAxis(analogRead(PIN_ROLL_X),   c.calRoll,  c.trimRoll),
    getFlightModeName(mode));
}