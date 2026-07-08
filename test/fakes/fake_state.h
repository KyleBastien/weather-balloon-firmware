#ifndef WB_FAKE_STATE_H
#define WB_FAKE_STATE_H

// Helpers to reset both the fake hardware layer and the firmware's global state
// so each test runs in isolation.

// Reset fake hardware (clock, pins, serial buffers, sensor/RTC/GPS fakes).
void wbResetFakes();

// Reset every firmware global back to its power-on value.
void wbResetFirmwareState();

// Convenience: reset everything. Call at the start of each test.
void wbResetAll();

#endif // WB_FAKE_STATE_H
