#ifndef WB_FAKE_WIRE_H
#define WB_FAKE_WIRE_H

// Minimal I2C fake. The firmware includes <Wire.h> but drives the bus only
// through the sensor libraries, so a no-op TwoWire is enough on host.

#include <cstdint>

class TwoWire {
 public:
  void begin() {}
  void begin(int sda, int scl) { (void)sda; (void)scl; }
  void setClock(uint32_t) {}
};

extern TwoWire Wire;

#endif // WB_FAKE_WIRE_H
