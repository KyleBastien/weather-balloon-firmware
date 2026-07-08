#include "wb_gps.h"

bool hasFreshLocation() {
  return gps.location.isValid() && gps.location.age() <= GPS_FRESHNESS_MS;
}

bool hasFreshAltitude() {
  return gps.altitude.isValid() && gps.altitude.age() <= GPS_FRESHNESS_MS;
}

bool hasFreshSpeed() {
  return gps.speed.isValid() && gps.speed.age() <= GPS_FRESHNESS_MS;
}

bool hasFreshCourse() {
  return gps.course.isValid() && gps.course.age() <= GPS_FRESHNESS_MS;
}

bool hasFreshTime() {
  return gps.date.isValid() && gps.time.isValid() &&
         gps.date.age() <= GPS_FRESHNESS_MS &&
         gps.time.age() <= GPS_FRESHNESS_MS;
}

bool hasFreshSatellites() {
  return gps.satellites.isValid() && gps.satellites.age() <= GPS_FRESHNESS_MS;
}

bool hasFreshCustom(TinyGPSCustom& field) {
  return field.isValid() && field.age() <= GPS_FRESHNESS_MS;
}

bool readFreshCustomInt(TinyGPSCustom& primary,
                        TinyGPSCustom& secondary,
                        int& value,
                        unsigned long& ageMs) {
  TinyGPSCustom* selected = nullptr;
  if (hasFreshCustom(primary) &&
      (!hasFreshCustom(secondary) || primary.age() <= secondary.age())) {
    selected = &primary;
  } else if (hasFreshCustom(secondary)) {
    selected = &secondary;
  }

  if (selected == nullptr) {
    value = 0;
    ageMs = 0;
    return false;
  }

  ageMs = selected->age();
  value = atoi(selected->value());
  return true;
}

bool readFreshCustomFloat(TinyGPSCustom& primary,
                          TinyGPSCustom& secondary,
                          float& value,
                          unsigned long& ageMs) {
  TinyGPSCustom* selected = nullptr;
  if (hasFreshCustom(primary) &&
      (!hasFreshCustom(secondary) || primary.age() <= secondary.age())) {
    selected = &primary;
  } else if (hasFreshCustom(secondary)) {
    selected = &secondary;
  }

  if (selected == nullptr) {
    value = NAN;
    ageMs = 0;
    return false;
  }

  ageMs = selected->age();
  value = atof(selected->value());
  return true;
}

const char* gpsQualityToString(bool locationFresh,
                               bool fixQualityFresh,
                               int fixQuality,
                               bool satellitesFresh,
                               int satellites,
                               bool hdopFresh,
                               float hdop) {
  if (!locationFresh || (fixQualityFresh && fixQuality <= 0)) {
    return "NO_FIX";
  }

  if (satellitesFresh && satellites <= 0) {
    return "UNVERIFIED";
  }

  if ((satellitesFresh && satellites < GPS_OK_FIX_MIN_SATS) ||
      (hdopFresh && hdop > GPS_DEGRADED_HDOP)) {
    return "DEGRADED";
  }

  if (satellitesFresh &&
      satellites >= GPS_GOOD_FIX_MIN_SATS &&
      hdopFresh &&
      hdop <= GPS_GOOD_HDOP) {
    return "GOOD_FIX";
  }

  if ((satellitesFresh && satellites >= GPS_OK_FIX_MIN_SATS) ||
      (fixQualityFresh && fixQuality > 0)) {
    return "OK_FIX";
  }

  return "UNVERIFIED";
}
