#include "gps.h"
#include "config.h"

#define UBX_SYNC_1 0xB5
#define UBX_SYNC_2 0x62

#define UBX_CLASS_NAV 0x01
#define UBX_ID_PVT    0x07

#pragma pack(push, 1)
struct UBX_NAV_PVT {
  uint32_t iTOW;
  uint16_t year;       
  uint8_t  month, day, hour, min, sec;
  uint8_t  valid;
  uint32_t tAcc;
  int32_t  nano;       
  uint8_t  fixType;
  uint8_t  flags;
  uint8_t  flags2;     
  uint8_t  numSV;
  int32_t  lon;
  int32_t  lat;
  int32_t  height;
  int32_t  hMSL;
  uint32_t hAcc;
  uint32_t vAcc;
  int32_t  velN;
  int32_t  velE;
  int32_t  velD;
  int32_t  gSpeed;
  int32_t  headMot;
  uint32_t sAcc;
  uint32_t headAcc;
  uint16_t pDOP;
  uint8_t  reserved1[6];
  int32_t  headVeh;    
  int16_t  magDec;     
  uint16_t magAcc;     
};
#pragma pack(pop)

static UBX_NAV_PVT _pvt;
static bool _hasFix = false;
static portMUX_TYPE gpsMux = portMUX_INITIALIZER_UNLOCKED;

static uint8_t  _state = 0;
static uint16_t _payloadLen = 0;
static uint16_t _payloadIdx = 0;
static uint8_t  _ckA = 0, _ckB = 0;
static uint8_t  _msgClass = 0, _msgId = 0;
static uint8_t  _payloadBuf[sizeof(UBX_NAV_PVT)];

static void sendUBX(const uint8_t* msg, size_t len) {
  GPS_SERIAL.write(msg, len);
}

void gpsInit() {
  // 0. If the NEO-7M cold-booted at factory 9600 baud, command UART1 -> 115200 baud
  const uint8_t setBaud115200[] = {
    0xB5,0x62,0x06,0x00,0x14,0x00,0x01,0x00,0x00,0x00,0xD0,0x08,0x00,0x00,
    0x00,0xC2,0x01,0x00,0x07,0x00,0x03,0x00,0x00,0x00,0x00,0x00,0xC0,0x7E
  };
  GPS_SERIAL.begin(9600, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
  delay(20);
  sendUBX(setBaud115200, sizeof(setBaud115200));
  GPS_SERIAL.flush();
  delay(50);
  GPS_SERIAL.end();

  // Re-open at target 115200 baud
  GPS_SERIAL.begin(GPS_BAUD, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
  delay(20);

  // 1. Disable NMEA messages (GGA, GLL, GSA, GSV, RMC, VTG)
  const uint8_t disableNMEA[] = {
    0xB5,0x62,0x06,0x01,0x08,0x00,0xF0,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x00,0x24,
    0xB5,0x62,0x06,0x01,0x08,0x00,0xF0,0x01,0x00,0x00,0x00,0x00,0x00,0x01,0x01,0x2B,
    0xB5,0x62,0x06,0x01,0x08,0x00,0xF0,0x02,0x00,0x00,0x00,0x00,0x00,0x01,0x02,0x32,
    0xB5,0x62,0x06,0x01,0x08,0x00,0xF0,0x03,0x00,0x00,0x00,0x00,0x00,0x01,0x03,0x39,
    0xB5,0x62,0x06,0x01,0x08,0x00,0xF0,0x04,0x00,0x00,0x00,0x00,0x00,0x01,0x04,0x40,
    0xB5,0x62,0x06,0x01,0x08,0x00,0xF0,0x05,0x00,0x00,0x00,0x00,0x00,0x01,0x05,0x47
  };
  sendUBX(disableNMEA, sizeof(disableNMEA));
  delay(10);

  // 2. Set Dynamic Platform Model to Airborne <2g (UBX-CFG-NAV5, dynModel = 7)
  const uint8_t setAirborne2G[] = {
    0xB5,0x62,0x06,0x24,0x24,0x00,0x01,0x00,0x07,0x03,0x00,0x00,0x00,0x00,
    0x10,0x27,0x00,0x00,0x05,0x00,0xFA,0x00,0xFA,0x00,0x64,0x00,0x2C,0x01,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x14,0x96
  };
  sendUBX(setAirborne2G, sizeof(setAirborne2G));
  delay(10);

  // 3. Set Navigation Rate to 10Hz (100ms)
  const uint8_t setRate10Hz[] = {
    0xB5,0x62,0x06,0x08,0x06,0x00,0x64,0x00,0x01,0x00,0x01,0x00,0x7A,0x12
  };
  sendUBX(setRate10Hz, sizeof(setRate10Hz));
  delay(10);

  // 4. Enable UBX-NAV-PVT message on UART1
  const uint8_t enablePVT[] = {
    0xB5,0x62,0x06,0x01,0x08,0x00,0x01,0x07,0x00,0x01,0x00,0x00,0x00,0x00,0x18,0xE1
  };
  sendUBX(enablePVT, sizeof(enablePVT));

  Serial.println("[GPS] NEO-7M configured for 10Hz UBX Binary + Airborne <2g mode.");
}

static void processUBXByte(uint8_t c) {
  switch (_state) {
    case 0: if (c == UBX_SYNC_1) _state = 1; break;
    case 1: if (c == UBX_SYNC_2) _state = 2; else _state = 0; break;
    case 2: _msgClass = c; _ckA = c; _ckB = c; _state = 3; break;
    case 3: _msgId = c; _ckA += c; _ckB += _ckA; _state = 4; break;
    case 4: _payloadLen = c; _ckA += c; _ckB += _ckA; _state = 5; break;
    case 5: _payloadLen |= (uint16_t)c << 8; _ckA += c; _ckB += _ckA;
            if (_payloadLen > sizeof(UBX_NAV_PVT)) _state = 0;
            else { _state = 6; _payloadIdx = 0; }
            break;
    case 6: _payloadBuf[_payloadIdx++] = c; _ckA += c; _ckB += _ckA;
            if (_payloadIdx >= _payloadLen) _state = 7;
            break;
    case 7: if (c == _ckA) _state = 8; else _state = 0; break;
    case 8: 
      if (c == _ckB) {
        if (_msgClass == UBX_CLASS_NAV && _msgId == UBX_ID_PVT) {
          portENTER_CRITICAL(&gpsMux);
          memcpy(&_pvt, _payloadBuf, _payloadLen);
          _hasFix = (_pvt.fixType >= 3);
          portEXIT_CRITICAL(&gpsMux);
        }
      }
      _state = 0; 
      break;
  }
}

void gpsUpdate() {
  while (GPS_SERIAL.available()) {
    processUBXByte(GPS_SERIAL.read());
  }
}

bool gpsHasFix() {
  portENTER_CRITICAL(&gpsMux);
  bool ok = _hasFix;
  portEXIT_CRITICAL(&gpsMux);
  return ok;
}
double gpsGetLat() {
  portENTER_CRITICAL(&gpsMux);
  double v = _pvt.lat / 10000000.0;
  portEXIT_CRITICAL(&gpsMux);
  return v;
}
double gpsGetLon() {
  portENTER_CRITICAL(&gpsMux);
  double v = _pvt.lon / 10000000.0;
  portEXIT_CRITICAL(&gpsMux);
  return v;
}
float gpsGetAltitude() {
  portENTER_CRITICAL(&gpsMux);
  float v = _pvt.hMSL / 1000.0f;
  portEXIT_CRITICAL(&gpsMux);
  return v;
}
float gpsGetSpeed() {
  portENTER_CRITICAL(&gpsMux);
  float v = _pvt.gSpeed / 1000.0f;
  portEXIT_CRITICAL(&gpsMux);
  return v;
}
float gpsGetCourse() {
  portENTER_CRITICAL(&gpsMux);
  float v = _pvt.headMot / 100000.0f;
  portEXIT_CRITICAL(&gpsMux);
  return v;
}
uint8_t gpsGetSatellites() {
  portENTER_CRITICAL(&gpsMux);
  uint8_t v = _pvt.numSV;
  portEXIT_CRITICAL(&gpsMux);
  return v;
}