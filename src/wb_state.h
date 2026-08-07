#ifndef WB_STATE_H
#define WB_STATE_H

// Shared firmware state: constants, enums, structs, and the mutable globals
// that the flight/cutdown/wind/logging modules operate on. Split out of the
// monolithic sketch so the logic can be compiled and unit-tested on a host with
// the Arduino + sensor libraries faked out.

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BME280.h>
#include <RTClib.h>
#include <TinyGPS++.h>
#include <HardwareSerial.h>
#include <math.h>

// === Constants and Pin Definitions ===
const int GPS_RX = 4;
const int GPS_TX = 3;
const int LOG_RX = 5;
const int LOG_TX = 6;
const unsigned long LOG_INTERVAL_MS = 5000; // 5 seconds
const unsigned long GPS_FRESHNESS_MS = 15000;
const unsigned long GPS_WARMUP_MS = 2000;
const int LED_PIN = 13;
const unsigned int LED_SINGLE_BLINK_ON_MS = 100;
const unsigned int LED_OK_FIX_BLINK_COUNT = 2;
const unsigned int LED_OK_FIX_BLINK_ON_MS = 60;
const unsigned int LED_OK_FIX_BLINK_OFF_MS = 60;
const unsigned int LED_GOOD_FIX_BLINK_COUNT = 3;
const unsigned int LED_GOOD_FIX_BLINK_ON_MS = 60;
const unsigned int LED_GOOD_FIX_BLINK_OFF_MS = 60;
// RELAY_PIN drives the cutdown. On the Arduino Nano ESP32 (real target), D2 maps
// to GPIO5, which is NOT an ESP32-S3 strapping pin (unlike A2 -> GPIO3). Keep an
// external pulldown on the relay input so it cannot glitch active during
// power-up/reset.
const int RELAY_PIN = D2;
const int RELAY_ACTIVE_STATE = HIGH;
const int RELAY_INACTIVE_STATE = LOW;

constexpr bool CUTDOWN_MOCK_MODE_ENABLED = false;
const float CUTDOWN_TRIGGER_ALTITUDE_M = 30480.0F; // 100,000 ft
const float CUTDOWN_AIRBORNE_ALTITUDE_M = 250.0F;
const int CUTDOWN_AIRBORNE_CONFIRM_COUNT = 3;
const int CUTDOWN_BASELINE_SAMPLE_COUNT = 5;
const float CUTDOWN_BASELINE_STABILITY_M = 25.0F;
const unsigned long CUTDOWN_FALLBACK_MS = 8100000UL; // 2 hours 15 minutes
const unsigned long CUTDOWN_RELAY_ON_MS = 120000UL;   // 2 minutes
const unsigned long CUTDOWN_MOCK_TRIGGER_DELAY_MS = 120000UL;
const unsigned long CUTDOWN_MOCK_SAMPLE_INTERVAL_MS = LOG_INTERVAL_MS;
const float CUTDOWN_MOCK_PRETRIGGER_ALTITUDE_M = CUTDOWN_TRIGGER_ALTITUDE_M - 100.0F;

#define BURST_MIN 32000.0   // meters (~105,000 ft)
#define BURST_MAX 35000.0   // meters (~115,000 ft)
#define BURST_ALT ((BURST_MIN + BURST_MAX) / 2.0) // average for prediction

const double EARTH_RADIUS = 6371000.0;

// Landing detection parameters
const int LANDING_CHECK_COUNT = 60;            // 60 samples (~5 minutes at 5s interval)
const float LANDING_MOVEMENT_THRESHOLD = 2.0; // meters
const float BME280_MIN_RELIABLE_PRESSURE_HPA = 300.0F;
const float FLIGHT_ASCENT_CONFIRM_ALTITUDE_M = 100.0F;
const int FLIGHT_ASCENT_CONFIRM_COUNT = 3;
const int FLIGHT_DESCENT_CONFIRM_COUNT = 3;
const float FLIGHT_DESCENT_TRIGGER_RATE_MPS = -2.0F;
const float FLIGHT_DESCENT_MIN_ALTITUDE_M = CUTDOWN_AIRBORNE_ALTITUDE_M;
const int GPS_OK_FIX_MIN_SATS = 4;
const int GPS_GOOD_FIX_MIN_SATS = 6;
const float GPS_GOOD_HDOP = 2.5F;
const float GPS_DEGRADED_HDOP = 5.0F;
const float LANDING_HDOP_TO_METERS = 5.0F;
const float WIND_LAYER_HEIGHT_M = 1000.0F;
constexpr int WIND_LAYER_COUNT = 37;
const float PREDICTED_DESCENT_RATE_MPS = 5.0F;

// === Enums and structs ===
enum CutdownState {
  CUTDOWN_IDLE,
  CUTDOWN_ARMED,
  CUTDOWN_FIRED,
  CUTDOWN_COMPLETE
};

enum CutdownTriggerReason {
  CUTDOWN_REASON_NONE,
  CUTDOWN_REASON_ALTITUDE,
  CUTDOWN_REASON_TIMEOUT,
  CUTDOWN_REASON_MOCK
};

struct CutdownInput {
  bool altitudeFresh;
  bool altitudeUpdated;
  float decisionAltitude;
  float airborneAltitude;
};

struct WindLayerProfile {
  float northMpsSum;
  float eastMpsSum;
  int sampleCount;
};

enum FlightState {
  FLIGHT_PRELAUNCH,
  FLIGHT_ASCENT,
  FLIGHT_DESCENT,
  FLIGHT_LANDED
};

enum FlightAltitudeSource {
  FLIGHT_ALTITUDE_NONE,
  FLIGHT_ALTITUDE_BARO,
  FLIGHT_ALTITUDE_GPS
};

// === Hardware driver objects ===
extern Adafruit_BME280 bme;
extern RTC_DS3231 rtc;
extern TinyGPSPlus gps;
extern HardwareSerial &gpsSerial;
extern HardwareSerial &openLog;
extern TinyGPSCustom gpsFixQualityGpgga;
extern TinyGPSCustom gpsFixQualityGngga;
extern TinyGPSCustom gpsHdopGpgga;
extern TinyGPSCustom gpsHdopGngga;

// === Mutable globals ===
extern unsigned long lastLogTime;
extern bool ledActive;
extern bool ledBlinkOnPhase;
extern unsigned long ledPhaseEndsAtMs;
extern unsigned int ledBlinkOnDurationMs;
extern unsigned int ledBlinkOffDurationMs;
extern unsigned int ledBlinkPulsesRemaining;
extern bool rtcSynced;
extern bool bmeAvailable;
extern bool rtcAvailable;
extern unsigned long sampleIndex;
extern float launchPressure;
extern float lastFlightAltitude;
extern unsigned long lastFlightAltitudeTime;
extern bool burstDetected;
extern bool falling;

extern float maxAscentRate;
extern float maxGPSspeed;
extern float maxAltitude;
extern float burstTemp;

extern double bootLat;
extern double bootLon;
extern double launchLat;
extern double launchLon;
extern double endLat;
extern double endLon;
extern bool landingArmed;
extern bool landingDetected;

extern double lastPositions[LANDING_CHECK_COUNT][2];
extern int positionIndex;

extern double prevLat;
extern double prevLon;
extern unsigned long prevLocationMillis;
extern double pathDistance;
extern float launchGPSAltitude;
extern float launchGPSAltitudeSamples[CUTDOWN_BASELINE_SAMPLE_COUNT];
extern int launchGPSAltitudeSampleCount;
extern int launchGPSAltitudeSampleIndex;
extern bool launchGPSAltitudeReady;
extern int ascentConfirmSamples;
extern int descentConfirmSamples;
extern bool baroRangeExitLogged;
extern unsigned long launchAtMs;
extern unsigned long descentAtMs;
extern unsigned long landingAtMs;
extern unsigned long baroOutOfRangeAtMs;
extern double lastAscentWindLat;
extern double lastAscentWindLon;
extern float lastAscentWindAltitude;
extern unsigned long lastAscentWindAt;

extern CutdownState cutdownState;
extern CutdownTriggerReason cutdownTriggerReason;
extern FlightState flightState;
extern FlightAltitudeSource lastFlightAltitudeSource;
extern bool relayEnergized;
extern unsigned long cutdownArmedAt;
extern unsigned long cutdownTriggeredAt;
extern float cutdownTriggerAltitude;
extern int cutdownAirborneSamples;
extern unsigned long lastMockAltitudeSampleAt;
extern bool mockAltitudeSampleInitialized;
extern WindLayerProfile ascentWindLayers[WIND_LAYER_COUNT];

// === Shared state helpers ===
void resetPositionHistory();
void startBlink(unsigned int duration = LED_SINGLE_BLINK_ON_MS);
void startOkFixBlink();
void startGoodFixBlink();
void updateBlink(unsigned long nowMillis);

#endif // WB_STATE_H
