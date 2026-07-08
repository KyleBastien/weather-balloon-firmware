#ifndef WB_FAKE_ARDUINO_H
#define WB_FAKE_ARDUINO_H

// Minimal host-side fake of the Arduino core API, sufficient to compile and run
// the weather-balloon firmware modules under GoogleTest. Only the surface the
// firmware actually uses is implemented.

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdarg>
#include <string>
#include <math.h>

// --- Digital/analog levels and pin modes ---
#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2

// Arduino Nano ESP32: D2 maps to GPIO5 on the real target. The host fake mirrors
// that so RELAY_PIN-related logging matches on-device behavior.
#ifndef D2
#define D2 5
#endif

// Serial config constant (value irrelevant on host).
#ifndef SERIAL_8N1
#define SERIAL_8N1 0x800001c
#endif

// --- Angle helpers (match Arduino macros) ---
#ifndef DEG_TO_RAD
#define DEG_TO_RAD 0.017453292519943295769236907684886
#endif
#ifndef RAD_TO_DEG
#define RAD_TO_DEG 57.295779513082320876798154814105
#endif
#ifndef radians
#define radians(deg) ((deg) * DEG_TO_RAD)
#endif
#ifndef degrees
#define degrees(rad) ((rad) * RAD_TO_DEG)
#endif

// --- min/max as templates (avoid Arduino's macro clashing with the STL) ---
template <class T>
inline T min(T a, T b) { return a < b ? a : b; }
template <class T>
inline T max(T a, T b) { return a > b ? a : b; }

// --- Flash-string helper: no-op on host ---
#ifndef F
#define F(x) (x)
#endif

// --- Fake clock ---
extern unsigned long g_fakeMillis;
inline void wbFakeSetMillis(unsigned long v) { g_fakeMillis = v; }
inline void wbFakeAdvanceMillis(unsigned long d) { g_fakeMillis += d; }
inline unsigned long millis() { return g_fakeMillis; }
inline unsigned long micros() { return g_fakeMillis * 1000UL; }
// delay() advances the fake clock so time-bounded loops (e.g. the GPS warm-up in
// setup) terminate under host tests just as they would on hardware.
inline void delay(unsigned long ms) { g_fakeMillis += ms; }
inline void delayMicroseconds(unsigned int) {}

// --- Pin state tracking ---
constexpr int WB_FAKE_MAX_PINS = 64;
extern int g_fakePinMode[WB_FAKE_MAX_PINS];
extern int g_fakePinState[WB_FAKE_MAX_PINS];
inline void pinMode(int pin, int mode) {
  if (pin >= 0 && pin < WB_FAKE_MAX_PINS) g_fakePinMode[pin] = mode;
}
inline void digitalWrite(int pin, int value) {
  if (pin >= 0 && pin < WB_FAKE_MAX_PINS) g_fakePinState[pin] = value;
}
inline int digitalRead(int pin) {
  return (pin >= 0 && pin < WB_FAKE_MAX_PINS) ? g_fakePinState[pin] : LOW;
}

// --- Arduino String (backed by std::string) ---
class String {
 public:
  String() {}
  String(const char* s) : buf_(s ? s : "") {}
  String(const std::string& s) : buf_(s) {}
  String(const String& o) : buf_(o.buf_) {}

  String(int v) { format("%d", v); }
  String(unsigned int v) { format("%u", v); }
  String(long v) { format("%ld", v); }
  String(unsigned long v) { format("%lu", v); }

  String(double v, int precision = 2) { formatReal(v, precision); }
  String(float v, int precision = 2) { formatReal(static_cast<double>(v), precision); }

  const char* c_str() const { return buf_.c_str(); }
  size_t length() const { return buf_.size(); }
  const std::string& str() const { return buf_; }

  String& operator+=(const String& o) { buf_ += o.buf_; return *this; }
  String& operator+=(const char* s) { if (s) buf_ += s; return *this; }

  String operator+(const String& o) const { return String(buf_ + o.buf_); }
  String operator+(const char* s) const { return String(buf_ + (s ? s : "")); }

  bool operator==(const String& o) const { return buf_ == o.buf_; }
  bool operator==(const char* s) const { return buf_ == (s ? s : ""); }

 private:
  void format(const char* fmt, ...) {
    char tmp[64];
    va_list args;
    va_start(args, fmt);
    vsnprintf(tmp, sizeof(tmp), fmt, args);
    va_end(args);
    buf_ = tmp;
  }
  void formatReal(double v, int precision) {
    char tmp[64];
    snprintf(tmp, sizeof(tmp), "%.*f", precision, v);
    buf_ = tmp;
  }
  std::string buf_;
};

inline String operator+(const char* lhs, const String& rhs) {
  return String(std::string(lhs ? lhs : "") + rhs.str());
}

#include "HardwareSerial.h"

#endif // WB_FAKE_ARDUINO_H
