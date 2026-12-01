#include "navigation.h"
#include "config.h"
#include "gps.h"
#include <math.h>

static bool     _homeValid = false;
static double   _homeLat = 0.0, _homeLon = 0.0;
static float    _distHome = 0.0f;
static float    _bearingHome = 0.0f;
static portMUX_TYPE navMux = portMUX_INITIALIZER_UNLOCKED;

static bool     _trackSet = false;
static double   _originLat = 0.0, _originLon = 0.0;

static float haversine(double lat1, double lon1, double lat2, double lon2) {
  const double R = 6371000.0; 
  double dLat = radians(lat2 - lat1);
  double dLon = radians(lon2 - lon1);
  double a = sin(dLat / 2) * sin(dLat / 2) +
             cos(radians(lat1)) * cos(radians(lat2)) *
             sin(dLon / 2) * sin(dLon / 2);
  double c = 2 * atan2(sqrt(a), sqrt(1 - a));
  return (float)(R * c);
}

static float bearingTo(double lat1, double lon1, double lat2, double lon2) {
  double dLon = radians(lon2 - lon1);
  double y = sin(dLon) * cos(radians(lat2));
  double x = cos(radians(lat1)) * sin(radians(lat2)) -
             sin(radians(lat1)) * cos(radians(lat2)) * cos(dLon);
  float brng = degrees(atan2(y, x));
  return fmod(brng + 360.0f, 360.0f);
}

bool navigationSaveHome() {
  if (!gpsHasFix()) {
    Serial.println("[NAV] Cannot save home — no GPS fix.");
    portENTER_CRITICAL(&navMux);
    _homeValid = false;
    portEXIT_CRITICAL(&navMux);
    return false;
  }
  double lat = gpsGetLat();
  double lon = gpsGetLon();
  portENTER_CRITICAL(&navMux);
  _homeLat = lat;
  _homeLon = lon;
  _homeValid = true;
  portEXIT_CRITICAL(&navMux);
  Serial.printf("[NAV] Home saved: %.6f, %.6f\n", lat, lon);
  return true;
}

bool navigationHomeValid() {
  portENTER_CRITICAL(&navMux);
  bool ok = _homeValid;
  portEXIT_CRITICAL(&navMux);
  return ok;
}
double navigationHomeLat() {
  portENTER_CRITICAL(&navMux);
  double v = _homeLat;
  portEXIT_CRITICAL(&navMux);
  return v;
}
double navigationHomeLon() {
  portENTER_CRITICAL(&navMux);
  double v = _homeLon;
  portEXIT_CRITICAL(&navMux);
  return v;
}

void navigationUpdate() {
  if (!navigationHomeValid() || !gpsHasFix()) return;
  double lat = gpsGetLat();
  double lon = gpsGetLon();
  double hLat, hLon;
  portENTER_CRITICAL(&navMux);
  hLat = _homeLat;
  hLon = _homeLon;
  portEXIT_CRITICAL(&navMux);

  float dist = haversine(lat, lon, hLat, hLon);
  float brng = bearingTo(lat, lon, hLat, hLon);

  portENTER_CRITICAL(&navMux);
  _distHome = dist;
  _bearingHome = brng;
  portEXIT_CRITICAL(&navMux);
}

float navigationDistanceToHome() {
  portENTER_CRITICAL(&navMux);
  float v = _distHome;
  portEXIT_CRITICAL(&navMux);
  return v;
}
float navigationBearingToHome() {
  portENTER_CRITICAL(&navMux);
  float v = _bearingHome;
  portEXIT_CRITICAL(&navMux);
  return v;
}

void navigationSetRTHTrack() {
  if (gpsHasFix()) {
    double lat = gpsGetLat();
    double lon = gpsGetLon();
    portENTER_CRITICAL(&navMux);
    _originLat = lat;
    _originLon = lon;
    _trackSet = true;
    portEXIT_CRITICAL(&navMux);
  }
}

float navigationGetRTHBankCommand() {
  if (!navigationHomeValid()) return 0.0f;

  double lat = gpsGetLat();
  double lon = gpsGetLon();

  float speed = max(gpsGetSpeed(), 3.0f); 
  double homeLat, homeLon, originLat, originLon;
  bool trackSet;

  portENTER_CRITICAL(&navMux);
  homeLat   = _homeLat;
  homeLon   = _homeLon;
  originLat = _originLat;
  originLon = _originLon;
  trackSet  = _trackSet;
  portEXIT_CRITICAL(&navMux);

  float distHome = haversine(lat, lon, homeLat, homeLon);
  float bearingHome = bearingTo(lat, lon, homeLat, homeLon);

  float L1_dist = (NAV_L1_DAMPING * NAV_L1_PERIOD * speed) / PI;
  L1_dist = max(L1_dist, 10.0f);

  float targetBearing = bearingHome; 
  
  if (trackSet && distHome > L1_dist) {
    float bearingOriginToP = bearingTo(originLat, originLon, lat, lon);
    float distOriginToP = haversine(originLat, originLon, lat, lon);
    float bearingOriginToHome = bearingTo(originLat, originLon, homeLat, homeLon);
    
    float xtk = distOriginToP * sin(radians(bearingOriginToHome - bearingOriginToP));
    float l1_angle = asin(constrain(xtk / L1_dist, -1.0f, 1.0f));
    targetBearing = bearingOriginToHome - degrees(l1_angle);
  }

  float course = gpsGetCourse();
  float eta = targetBearing - course;
  
  while (eta > 180.0f)  eta -= 360.0f;   
  while (eta < -180.0f) eta += 360.0f;

  float a_cmd = 2.0f * (speed * speed / L1_dist) * sin(radians(eta));
  float desiredBankRad = atan2(a_cmd, 9.81f);
  float desiredBankDeg = degrees(desiredBankRad);

  return constrain(desiredBankDeg, -RTH_MAX_BANK_DEG, RTH_MAX_BANK_DEG);
}

void navigationReset() {
  portENTER_CRITICAL(&navMux);
  _homeValid = false;
  _trackSet = false;
  portEXIT_CRITICAL(&navMux);
}