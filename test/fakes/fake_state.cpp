#include "Arduino.h"
#include "Wire.h"
#include "fake_state.h"

#include "wb_state.h"

// --- Fake hardware global instances ---
unsigned long g_fakeMillis = 0;
int g_fakePinMode[WB_FAKE_MAX_PINS] = {0};
int g_fakePinState[WB_FAKE_MAX_PINS] = {0};

HardwareSerial Serial;
HardwareSerial Serial1;
HardwareSerial Serial2;
TwoWire Wire;

// Out-of-line HardwareSerial methods that need the complete String type.
void HardwareSerial::print(const String& s) { tx += s.c_str(); }
void HardwareSerial::println(const String& s) { tx += s.c_str(); tx += '\n'; }

void wbResetFakes() {
  g_fakeMillis = 0;
  for (int i = 0; i < WB_FAKE_MAX_PINS; i++) {
    g_fakePinMode[i] = 0;
    g_fakePinState[i] = 0;
  }
  Serial.wbClear();
  Serial1.wbClear();
  Serial2.wbClear();

  bme = Adafruit_BME280();
  rtc = RTC_DS3231();
  gps = TinyGPSPlus();

  TinyGPSCustom* customs[] = {&gpsFixQualityGpgga, &gpsFixQualityGngga,
                              &gpsHdopGpgga, &gpsHdopGngga};
  for (TinyGPSCustom* c : customs) {
    c->valid = false;
    c->updated = false;
    c->ageMs = 0;
    c->val.clear();
  }
}

void wbResetFirmwareState() {
  lastLogTime = 0;
  ledActive = false;
  ledBlinkOnPhase = false;
  ledPhaseEndsAtMs = 0;
  ledBlinkOnDurationMs = 0;
  ledBlinkOffDurationMs = 0;
  ledBlinkPulsesRemaining = 0;
  rtcSynced = false;
  bmeAvailable = false;
  rtcAvailable = false;
  sampleIndex = 0;
  launchPressure = -1;
  lastFlightAltitude = NAN;
  lastFlightAltitudeTime = 0;
  burstDetected = false;
  falling = false;

  maxAscentRate = 0.0;
  maxGPSspeed = 0.0;
  maxAltitude = 0.0;
  burstTemp = NAN;

  bootLat = NAN;
  bootLon = NAN;
  launchLat = NAN;
  launchLon = NAN;
  endLat = NAN;
  endLon = NAN;
  landingArmed = false;
  landingDetected = false;

  positionIndex = 0;
  for (int i = 0; i < LANDING_CHECK_COUNT; i++) {
    lastPositions[i][0] = NAN;
    lastPositions[i][1] = NAN;
  }

  prevLat = NAN;
  prevLon = NAN;
  prevLocationMillis = 0;
  pathDistance = 0.0;
  launchGPSAltitude = NAN;
  for (int i = 0; i < CUTDOWN_BASELINE_SAMPLE_COUNT; i++) {
    launchGPSAltitudeSamples[i] = 0.0F;
  }
  launchGPSAltitudeSampleCount = 0;
  launchGPSAltitudeSampleIndex = 0;
  launchGPSAltitudeReady = false;
  ascentConfirmSamples = 0;
  descentConfirmSamples = 0;
  baroRangeExitLogged = false;
  launchAtMs = 0;
  descentAtMs = 0;
  landingAtMs = 0;
  baroOutOfRangeAtMs = 0;
  lastAscentWindLat = NAN;
  lastAscentWindLon = NAN;
  lastAscentWindAltitude = NAN;
  lastAscentWindAt = 0;

  cutdownState = CUTDOWN_IDLE;
  cutdownTriggerReason = CUTDOWN_REASON_NONE;
  flightState = FLIGHT_PRELAUNCH;
  lastFlightAltitudeSource = FLIGHT_ALTITUDE_NONE;
  relayEnergized = false;
  cutdownArmedAt = 0;
  cutdownTriggeredAt = 0;
  cutdownTriggerAltitude = NAN;
  cutdownAirborneSamples = 0;
  lastMockAltitudeSampleAt = 0;
  mockAltitudeSampleInitialized = false;
  for (int i = 0; i < WIND_LAYER_COUNT; i++) {
    ascentWindLayers[i].northMpsSum = 0.0F;
    ascentWindLayers[i].eastMpsSum = 0.0F;
    ascentWindLayers[i].sampleCount = 0;
  }
}

void wbResetAll() {
  wbResetFakes();
  wbResetFirmwareState();
}
