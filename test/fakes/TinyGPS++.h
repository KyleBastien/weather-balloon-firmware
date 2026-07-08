#ifndef WB_FAKE_TINYGPSPLUS_H
#define WB_FAKE_TINYGPSPLUS_H

// Host fake of TinyGPS++. NMEA parsing is intentionally NOT reimplemented; the
// firmware only reads decoded values, so tests populate the decoded fields
// directly. encode() is a controllable stub so setup()/loop() can be driven.

#include <cstdint>
#include <string>

struct TinyGPSLocation {
  bool valid = false;
  bool updated = false;
  unsigned long ageMs = 0;
  double lat_ = 0.0;
  double lng_ = 0.0;
  bool isValid() const { return valid; }
  bool isUpdated() const { return updated; }
  unsigned long age() const { return ageMs; }
  double lat() const { return lat_; }
  double lng() const { return lng_; }
};

struct TinyGPSAltitude {
  bool valid = false;
  bool updated = false;
  unsigned long ageMs = 0;
  float meters_ = 0.0F;
  bool isValid() const { return valid; }
  bool isUpdated() const { return updated; }
  unsigned long age() const { return ageMs; }
  float meters() const { return meters_; }
};

struct TinyGPSSpeed {
  bool valid = false;
  bool updated = false;
  unsigned long ageMs = 0;
  float mps_ = 0.0F;
  bool isValid() const { return valid; }
  bool isUpdated() const { return updated; }
  unsigned long age() const { return ageMs; }
  float mps() const { return mps_; }
};

struct TinyGPSCourse {
  bool valid = false;
  bool updated = false;
  unsigned long ageMs = 0;
  double deg_ = 0.0;
  bool isValid() const { return valid; }
  bool isUpdated() const { return updated; }
  unsigned long age() const { return ageMs; }
  double deg() const { return deg_; }
};

struct TinyGPSDate {
  bool valid = false;
  bool updated = false;
  unsigned long ageMs = 0;
  uint16_t year_ = 2000;
  uint8_t month_ = 1;
  uint8_t day_ = 1;
  bool isValid() const { return valid; }
  bool isUpdated() const { return updated; }
  unsigned long age() const { return ageMs; }
  uint16_t year() const { return year_; }
  uint8_t month() const { return month_; }
  uint8_t day() const { return day_; }
};

struct TinyGPSTime {
  bool valid = false;
  bool updated = false;
  unsigned long ageMs = 0;
  uint8_t hour_ = 0;
  uint8_t minute_ = 0;
  uint8_t second_ = 0;
  bool isValid() const { return valid; }
  bool isUpdated() const { return updated; }
  unsigned long age() const { return ageMs; }
  uint8_t hour() const { return hour_; }
  uint8_t minute() const { return minute_; }
  uint8_t second() const { return second_; }
};

struct TinyGPSInteger {
  bool valid = false;
  bool updated = false;
  unsigned long ageMs = 0;
  int value_ = 0;
  bool isValid() const { return valid; }
  bool isUpdated() const { return updated; }
  unsigned long age() const { return ageMs; }
  int value() const { return value_; }
};

class TinyGPSPlus {
 public:
  TinyGPSLocation location;
  TinyGPSAltitude altitude;
  TinyGPSSpeed speed;
  TinyGPSCourse course;
  TinyGPSDate date;
  TinyGPSTime time;
  TinyGPSInteger satellites;

  // Controllable stub: tests set decoded fields directly, so parsing is skipped.
  bool encode(int c) {
    (void)c;
    return wbEncodeResult;
  }

  bool wbEncodeResult = false;
};

class TinyGPSCustom {
 public:
  TinyGPSCustom() {}
  TinyGPSCustom(TinyGPSPlus& gps, const char* sentence, int field) {
    (void)gps;
    (void)sentence;
    (void)field;
  }

  bool isValid() const { return valid; }
  bool isUpdated() const { return updated; }
  unsigned long age() const { return ageMs; }
  const char* value() { return val.c_str(); }

  // --- Test control surface ---
  bool valid = false;
  bool updated = false;
  unsigned long ageMs = 0;
  std::string val;
};

#endif // WB_FAKE_TINYGPSPLUS_H
