// Weather-balloon ESP32 firmware entry point.
//
// All firmware logic lives in focused modules under src/ so it can be compiled
// and unit-tested on a host machine with the Arduino + sensor libraries faked
// out (see test/). This sketch is a thin shim: Arduino calls setup()/loop(),
// which forward to the host-testable wbSetup()/wbLoop() in src/wb_main.cpp.

#include "src/wb_main.h"

void setup() {
  wbSetup();
}

void loop() {
  wbLoop();
}
