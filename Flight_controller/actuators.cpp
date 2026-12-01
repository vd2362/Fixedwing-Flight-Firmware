#include "actuators.h"
#include "config.h"

static uint32_t usToDuty(uint16_t us) {
  // Period duration in microseconds
  float period_us = 1000000.0f / SERVO_PWM_FREQ_HZ;
  
  // Convert desired microseconds to a 14-bit duty cycle (0 to 16383)
  float duty = (us / period_us) * 16383.0f;
  return (uint32_t)duty;
}

void actuatorsInit() {
  // ESP32 v3.x LEDC setup (Automatically assigns channels under the hood)
  ledcAttach(PIN_SERVO_AILERON, SERVO_PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
  ledcAttach(PIN_SERVO_ELEVATOR, SERVO_PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
  ledcAttach(PIN_SERVO_RUDDER, SERVO_PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
  ledcAttach(PIN_ESC_THROTTLE, SERVO_PWM_FREQ_HZ, PWM_RESOLUTION_BITS);

  // Centre control surfaces immediately 
  ledcWrite(PIN_SERVO_AILERON, usToDuty(1500));
  ledcWrite(PIN_SERVO_ELEVATOR, usToDuty(1500));
  ledcWrite(PIN_SERVO_RUDDER, usToDuty(1500));

  // ESC Arming Sequence
  // Do not block here for 2s during boot. The watchdog on ESP32-S3 can reset the
  // board if setup takes too long, and the output is already forced to 1000us idle.
  Serial.println("[ACT] Arming ESC — forcing safe idle throttle (Hardware PWM)...");
  ledcWrite(PIN_ESC_THROTTLE, usToDuty(1000));

  Serial.println("[ACT] Hardware Actuators ready.");
}

void actuatorsWrite(uint16_t aileronUs, uint16_t elevatorUs,
                    uint16_t rudderUs, uint16_t escUs, bool armed) {
                    
  ledcWrite(PIN_SERVO_AILERON, usToDuty(constrain(aileronUs, 1000, 2000)));
  ledcWrite(PIN_SERVO_ELEVATOR, usToDuty(constrain(elevatorUs, 1000, 2000)));
  ledcWrite(PIN_SERVO_RUDDER, usToDuty(constrain(rudderUs, 1000, 2000)));

  // Hard safety gate
  if (armed) {
    ledcWrite(PIN_ESC_THROTTLE, usToDuty(constrain(escUs, 1000, 2000)));
  } else {
    ledcWrite(PIN_ESC_THROTTLE, usToDuty(1000));
  }
}

bool actuatorsThrottleIsLow(uint16_t throttleStickUs) {
  return throttleStickUs <= ARM_MAX_THROTTLE_US;
}