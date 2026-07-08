#ifndef WB_FAKE_ADAFRUIT_BME280_H
#define WB_FAKE_ADAFRUIT_BME280_H

// Host fake of the Adafruit BME280 driver. Readings and the begin() result are
// directly settable by tests.

#include <cstdint>
#include <math.h>

class Adafruit_BME280 {
 public:
  bool begin(uint8_t addr = 0x77) {
    (void)addr;
    return wbBeginResult;
  }

  float readTemperature() { return wbTemperature; }
  float readHumidity() { return wbHumidity; }
  float readPressure() { return wbPressurePa; }

  // --- Test control surface ---
  bool wbBeginResult = true;
  float wbTemperature = NAN;
  float wbHumidity = NAN;
  float wbPressurePa = NAN; // Pascals (readPressure returns Pa, like the real lib)
};

#endif // WB_FAKE_ADAFRUIT_BME280_H
