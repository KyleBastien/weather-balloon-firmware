#ifndef WB_FAKE_HARDWARESERIAL_H
#define WB_FAKE_HARDWARESERIAL_H

// Host fake of Arduino's HardwareSerial. Transmitted bytes are captured into a
// string buffer (so tests can assert on the CSV/event output) and received
// bytes are drained from a scriptable queue (so tests can feed GPS NMEA data).

#include <cstdint>
#include <cstdio>
#include <deque>
#include <string>

class String; // defined in Arduino.h

class HardwareSerial {
 public:
  // --- Arduino API used by the firmware ---
  void begin(unsigned long baud) {
    (void)baud;
    begun = true;
  }
  void begin(unsigned long baud, uint32_t config, int rxPin, int txPin) {
    (void)baud;
    (void)config;
    (void)rxPin;
    (void)txPin;
    begun = true;
  }

  int available() { return static_cast<int>(rx.size()); }
  int read() {
    if (rx.empty()) return -1;
    int c = rx.front();
    rx.pop_front();
    return c;
  }

  void print(const char* s) { if (s) tx += s; }
  void print(char c) { tx += c; }
  void print(int v) { appendf("%d", v); }
  void print(unsigned int v) { appendf("%u", v); }
  void print(long v) { appendf("%ld", v); }
  void print(unsigned long v) { appendf("%lu", v); }
  void print(double v, int precision = 2) { appendReal(v, precision); }
  void print(const String& s);

  void println() { tx += '\n'; }
  void println(const char* s) { if (s) tx += s; tx += '\n'; }
  void println(int v) { print(v); tx += '\n'; }
  void println(unsigned long v) { print(v); tx += '\n'; }
  void println(double v, int precision = 2) { appendReal(v, precision); tx += '\n'; }
  void println(const String& s);

  // --- Test control surface ---
  void wbInjectRx(const std::string& data) {
    for (char c : data) rx.push_back(static_cast<unsigned char>(c));
  }
  std::string wbTakeTx() {
    std::string out = tx;
    tx.clear();
    return out;
  }
  void wbClear() {
    tx.clear();
    rx.clear();
    begun = false;
  }

  std::string tx;
  std::deque<int> rx;
  bool begun = false;

 private:
  void appendf(const char* fmt, int v) {
    char tmp[32];
    snprintf(tmp, sizeof(tmp), fmt, v);
    tx += tmp;
  }
  void appendf(const char* fmt, unsigned int v) {
    char tmp[32];
    snprintf(tmp, sizeof(tmp), fmt, v);
    tx += tmp;
  }
  void appendf(const char* fmt, long v) {
    char tmp[32];
    snprintf(tmp, sizeof(tmp), fmt, v);
    tx += tmp;
  }
  void appendf(const char* fmt, unsigned long v) {
    char tmp[32];
    snprintf(tmp, sizeof(tmp), fmt, v);
    tx += tmp;
  }
  void appendReal(double v, int precision) {
    char tmp[64];
    snprintf(tmp, sizeof(tmp), "%.*f", precision, v);
    tx += tmp;
  }
};

extern HardwareSerial Serial;
extern HardwareSerial Serial1;
extern HardwareSerial Serial2;

#endif // WB_FAKE_HARDWARESERIAL_H
