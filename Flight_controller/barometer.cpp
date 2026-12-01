#include "barometer.h"
#include "config.h"
#include <Wire.h>
#include <Adafruit_BMP280.h>

#define BARO_READ_INTERVAL_MS 20   // ~50Hz

static Adafruit_BMP280 bmp;
static bool     _healthy    = false;
static float    _zeroOffset = 0.0f;
static float    _lastRawAlt = 0.0f;
static uint32_t _lastReadMs = 0;
static portMUX_TYPE baroMux = portMUX_INITIALIZER_UNLOCKED;

void barometerInit() {
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_CLOCK_HZ);
  Wire.setTimeOut(I2C_TIMEOUT_MS);

  _healthy = bmp.begin(BMP280_ADDR);
  if (!_healthy) {
    Serial.println("[BARO] ERROR — BMP280 not found! Check wiring/address.");
    return;
  }

  bmp.setSampling(Adafruit_BMP280::MODE_NORMAL,
                   Adafruit_BMP280::SAMPLING_X2,
                   Adafruit_BMP280::SAMPLING_X16,
                   Adafruit_BMP280::FILTER_X4,
                   Adafruit_BMP280::STANDBY_MS_1);

  float initialAlt = bmp.readAltitude(1013.25);
  portENTER_CRITICAL(&baroMux);
  _lastRawAlt = initialAlt;
  portEXIT_CRITICAL(&baroMux);

  Serial.println("[BARO] BMP280 ready.");
}

void barometerUpdate() {
  if (!_healthy) return;
  uint32_t now = millis();
  if (now - _lastReadMs < BARO_READ_INTERVAL_MS) return;
  _lastReadMs = now;

  float rawAlt = bmp.readAltitude(1013.25);
  portENTER_CRITICAL(&baroMux);
  _lastRawAlt = rawAlt;
  portEXIT_CRITICAL(&baroMux);
}

void barometerZero() {
  portENTER_CRITICAL(&baroMux);
  _zeroOffset = _lastRawAlt;
  float offsetCopy = _zeroOffset;
  portEXIT_CRITICAL(&baroMux);
  Serial.printf("[BARO] Zeroed. Reference altitude: %.1fm\n", offsetCopy);
}

float barometerGetAltitude() {
  portENTER_CRITICAL(&baroMux);
  float rel = _lastRawAlt - _zeroOffset;
  portEXIT_CRITICAL(&baroMux);
  return rel;
}

float barometerGetRawAltitude() {
  portENTER_CRITICAL(&baroMux);
  float raw = _lastRawAlt;
  portEXIT_CRITICAL(&baroMux);
  return raw;
}

bool barometerIsHealthy() { return _healthy; }