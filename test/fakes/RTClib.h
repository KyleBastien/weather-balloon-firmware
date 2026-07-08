#ifndef WB_FAKE_RTCLIB_H
#define WB_FAKE_RTCLIB_H

// Host fake of the RTClib DS3231 driver + DateTime.

#include <cstdint>
#include <cstring>
#include <cstdlib>

class DateTime {
 public:
  DateTime() {}
  DateTime(uint16_t year, uint8_t month, uint8_t day,
           uint8_t hour = 0, uint8_t minute = 0, uint8_t second = 0)
      : y_(year), mo_(month), d_(day), h_(hour), mi_(minute), s_(second) {}

  // Build-time constructor: DateTime(F(__DATE__), F(__TIME__)).
  // __DATE__ looks like "Jul  7 2026"; __TIME__ like "15:56:57".
  DateTime(const char* date, const char* time) {
    if (date) {
      static const char months[] = "JanFebMarAprMayJunJulAugSepOctNovDec";
      char mon[4] = {date[0], date[1], date[2], 0};
      const char* p = strstr(months, mon);
      mo_ = p ? static_cast<uint8_t>((p - months) / 3 + 1) : 1;
      d_ = static_cast<uint8_t>(atoi(date + 4));
      y_ = static_cast<uint16_t>(atoi(date + 7));
    }
    if (time) {
      h_ = static_cast<uint8_t>(atoi(time));
      mi_ = static_cast<uint8_t>(atoi(time + 3));
      s_ = static_cast<uint8_t>(atoi(time + 6));
    }
  }

  uint16_t year() const { return y_; }
  uint8_t month() const { return mo_; }
  uint8_t day() const { return d_; }
  uint8_t hour() const { return h_; }
  uint8_t minute() const { return mi_; }
  uint8_t second() const { return s_; }

 private:
  uint16_t y_ = 2000;
  uint8_t mo_ = 1;
  uint8_t d_ = 1;
  uint8_t h_ = 0;
  uint8_t mi_ = 0;
  uint8_t s_ = 0;
};

class RTC_DS3231 {
 public:
  bool begin() { return wbBeginResult; }
  void adjust(const DateTime& dt) {
    wbCurrent = dt;
    wbAdjustCount++;
  }
  DateTime now() { return wbCurrent; }

  // --- Test control surface ---
  bool wbBeginResult = true;
  int wbAdjustCount = 0;
  DateTime wbCurrent;
};

#endif // WB_FAKE_RTCLIB_H
