#include "imu.h"
#include "config.h"
#include "gps.h" 
#include <SPI.h>
#include <math.h>

#define REG_WHO_AM_I      0x75
#define REG_PWR_MGMT_1    0x6B
#define REG_USER_CTRL     0x6A
#define REG_CONFIG        0x1A
#define REG_GYRO_CONFIG   0x1B
#define REG_ACCEL_CONFIG  0x1C
#define REG_SMPLRT_DIV    0x19
#define REG_ACCEL_XOUT_H  0x3B

#define SPI_READ_FLAG     0x80

#define ACCEL_SCALE  8192.0f   
#define GYRO_SCALE   65.5f     

#define MADGWICK_BETA 0.041f   

static bool     _healthy = false;
static float    _roll = 0.0f, _pitch = 0.0f, _yaw = 0.0f;
static float    _gyroRollRate = 0, _gyroPitchRate = 0, _gyroYawRate = 0;
static uint32_t _lastUpdateUs = 0; 
static portMUX_TYPE imuMux = portMUX_INITIALIZER_UNLOCKED;

// Quaternion State Array: [q0, q1, q2, q3] -> [w, x, y, z]
static float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;

// 1 MHz for register configuration, 8 MHz for burst sensor reads
static SPISettings mpuRegSettings(1000000UL, MSBFIRST, SPI_MODE3);
static SPISettings mpuBurstSettings(SPI_CLOCK_HZ, MSBFIRST, SPI_MODE3);

static void writeReg(uint8_t reg, uint8_t val) {
  SPI.beginTransaction(mpuRegSettings);
  digitalWrite(PIN_SPI_CS, LOW);
  SPI.transfer(reg & ~SPI_READ_FLAG); 
  SPI.transfer(val);
  digitalWrite(PIN_SPI_CS, HIGH);
  SPI.endTransaction();
}

static uint8_t readReg(uint8_t reg) {
  SPI.beginTransaction(mpuRegSettings);
  digitalWrite(PIN_SPI_CS, LOW);
  SPI.transfer(reg | SPI_READ_FLAG);
  uint8_t val = SPI.transfer(0x00);
  digitalWrite(PIN_SPI_CS, HIGH);
  SPI.endTransaction();
  return val;
}

static inline float invSqrt(float x) {
  return (x > 0.0f) ? (1.0f / sqrtf(x)) : 0.0f;
}

void imuInit() {
  pinMode(PIN_SPI_CS, OUTPUT);
  digitalWrite(PIN_SPI_CS, HIGH);

  SPI.begin(PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI, PIN_SPI_CS);
  delay(10);

  writeReg(REG_USER_CTRL, 0x10); 
  delay(5);

  uint8_t whoami = readReg(REG_WHO_AM_I);
  if (whoami != 0x71 && whoami != 0x73 && whoami != 0x70 && whoami != 0x68) {
    Serial.printf("[IMU] ERROR — MPU-9250 not found on SPI! WHO_AM_I = 0x%02X\n", whoami);
    _healthy = false;
    return;
  }

  writeReg(REG_PWR_MGMT_1,   0x01); 
  delay(10);
  writeReg(REG_CONFIG,       0x03); 
  writeReg(REG_SMPLRT_DIV,   0x04); 
  writeReg(REG_GYRO_CONFIG,  0x08); 
  writeReg(REG_ACCEL_CONFIG, 0x08); 

  _healthy = true;
  _lastUpdateUs = micros(); 

  Serial.println("[IMU] MPU-9250 initialised via High-Speed SPI (Madgwick AHRS).");
}

void imuUpdate() {
  if (!_healthy) return;

  SPI.beginTransaction(mpuBurstSettings);
  digitalWrite(PIN_SPI_CS, LOW);
  SPI.transfer(REG_ACCEL_XOUT_H | SPI_READ_FLAG);
  
  int16_t ax = (SPI.transfer(0) << 8) | SPI.transfer(0);
  int16_t ay = (SPI.transfer(0) << 8) | SPI.transfer(0);
  int16_t az = (SPI.transfer(0) << 8) | SPI.transfer(0);
  SPI.transfer(0); SPI.transfer(0);             
  int16_t gx = (SPI.transfer(0) << 8) | SPI.transfer(0);
  int16_t gy = (SPI.transfer(0) << 8) | SPI.transfer(0);
  int16_t gz = (SPI.transfer(0) << 8) | SPI.transfer(0);
  
  digitalWrite(PIN_SPI_CS, HIGH);
  SPI.endTransaction();

  float axg = ax / ACCEL_SCALE;
  float ayg = ay / ACCEL_SCALE;
  float azg = az / ACCEL_SCALE;
  
  float rollRate  = gx / GYRO_SCALE;
  float pitchRate = gy / GYRO_SCALE;
  float yawRate   = gz / GYRO_SCALE;

  portENTER_CRITICAL(&imuMux);
  _gyroRollRate  = rollRate;
  _gyroPitchRate = pitchRate;
  _gyroYawRate   = yawRate;
  portEXIT_CRITICAL(&imuMux);

  float gx_rad = rollRate  * DEG_TO_RAD;
  float gy_rad = pitchRate * DEG_TO_RAD;
  float gz_rad = yawRate   * DEG_TO_RAD;

  uint32_t nowUs = micros();
  float dt = (nowUs - _lastUpdateUs) / 1000000.0f;
  _lastUpdateUs = nowUs;
  if (dt <= 0.0f || dt > 0.2f) dt = 0.002f;  

  // Centripetal acceleration compensation
  float speed = gpsGetSpeed();
  float centripetal_g = (speed * gz_rad) / 9.81f;
  ayg += centripetal_g;

  // ── MADGWICK AHRS ALGORITHM (6-DoF) ─────────────────────────
  float recipNorm;
  float s0, s1, s2, s3;
  float qDot1, qDot2, qDot3, qDot4;
  float _2q0, _2q1, _2q2, _2q3, _4q0, _4q1, _4q2, _8q1, _8q2, q0q0, q1q1, q2q2, q3q3;

  qDot1 = 0.5f * (-q1 * gx_rad - q2 * gy_rad - q3 * gz_rad);
  qDot2 = 0.5f * (q0 * gx_rad + q2 * gz_rad - q3 * gy_rad);
  qDot3 = 0.5f * (q0 * gy_rad - q1 * gz_rad + q3 * gx_rad);
  qDot4 = 0.5f * (q0 * gz_rad + q1 * gy_rad - q2 * gx_rad);

  float accelNormSq = axg * axg + ayg * ayg + azg * azg;
  if (accelNormSq > 0.0f) {
    recipNorm = invSqrt(accelNormSq);
    axg *= recipNorm;
    ayg *= recipNorm;
    azg *= recipNorm;

    _2q0 = 2.0f * q0;
    _2q1 = 2.0f * q1;
    _2q2 = 2.0f * q2;
    _2q3 = 2.0f * q3;
    _4q0 = 4.0f * q0;
    _4q1 = 4.0f * q1;
    _4q2 = 4.0f * q2;
    _8q1 = 8.0f * q1;
    _8q2 = 8.0f * q2;
    q0q0 = q0 * q0;
    q1q1 = q1 * q1;
    q2q2 = q2 * q2;
    q3q3 = q3 * q3;

    s0 = _4q0 * q2q2 + _2q2 * axg + _4q0 * q1q1 - _2q1 * ayg;
    s1 = _4q1 * q3q3 - _2q3 * axg + 4.0f * q0q0 * q1 - _2q0 * ayg - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * azg;
    s2 = 4.0f * q0q0 * q2 + _2q0 * axg + _4q2 * q3q3 - _2q3 * ayg - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * azg;
    s3 = 4.0f * q1q1 * q3 - _2q1 * axg + 4.0f * q2q2 * q3 - _2q2 * ayg;
    
    float sNormSq = s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3;
    if (sNormSq > 0.0f) {
      recipNorm = invSqrt(sNormSq); 
      s0 *= recipNorm;
      s1 *= recipNorm;
      s2 *= recipNorm;
      s3 *= recipNorm;

      qDot1 -= MADGWICK_BETA * s0;
      qDot2 -= MADGWICK_BETA * s1;
      qDot3 -= MADGWICK_BETA * s2;
      qDot4 -= MADGWICK_BETA * s3;
    }
  }

  portENTER_CRITICAL(&imuMux);
  q0 += qDot1 * dt;
  q1 += qDot2 * dt;
  q2 += qDot3 * dt;
  q3 += qDot4 * dt;

  recipNorm = invSqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
  q0 *= recipNorm;
  q1 *= recipNorm;
  q2 *= recipNorm;
  q3 *= recipNorm;

  _roll  = atan2f(2.0f * (q0 * q1 + q2 * q3), 1.0f - 2.0f * (q1 * q1 + q2 * q2)) * RAD_TO_DEG;
  
  float pitchArg = 2.0f * (q0 * q2 - q3 * q1);
  _pitch = asinf(constrain(pitchArg, -1.0f, 1.0f)) * RAD_TO_DEG;
  
  _yaw   = atan2f(2.0f * (q0 * q3 + q1 * q2), 1.0f - 2.0f * (q2 * q2 + q3 * q3)) * RAD_TO_DEG;
  portEXIT_CRITICAL(&imuMux);
}

float imuGetRoll() {
  portENTER_CRITICAL(&imuMux);
  float v = _roll;
  portEXIT_CRITICAL(&imuMux);
  return v;
}
float imuGetPitch() {
  portENTER_CRITICAL(&imuMux);
  float v = _pitch;
  portEXIT_CRITICAL(&imuMux);
  return v;
}
float imuGetYaw() {
  portENTER_CRITICAL(&imuMux);
  float v = _yaw;
  portEXIT_CRITICAL(&imuMux);
  return v;
}

float imuGetGyroRollRate() {
  portENTER_CRITICAL(&imuMux);
  float v = _gyroRollRate;
  portEXIT_CRITICAL(&imuMux);
  return v;
}
float imuGetGyroPitchRate() {
  portENTER_CRITICAL(&imuMux);
  float v = _gyroPitchRate;
  portEXIT_CRITICAL(&imuMux);
  return v;
}
float imuGetGyroYawRate() {
  portENTER_CRITICAL(&imuMux);
  float v = _gyroYawRate;
  portEXIT_CRITICAL(&imuMux);
  return v;
}

void imuGetQuaternion(float &w, float &x, float &y, float &z) {
  portENTER_CRITICAL(&imuMux);
  w = q0; x = q1; y = q2; z = q3;
  portEXIT_CRITICAL(&imuMux);
}

bool imuIsHealthy() { return _healthy; }