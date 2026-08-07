#include "wb_state.h"

// === Hardware driver objects ===
Adafruit_BME280 bme;
RTC_DS3231 rtc;
TinyGPSPlus gps;
HardwareSerial &gpsSerial = Serial1;
HardwareSerial &openLog = Serial2;
TinyGPSCustom gpsFixQualityGpgga(gps, "GPGGA", 6);
TinyGPSCustom gpsFixQualityGngga(gps, "GNGGA", 6);
TinyGPSCustom gpsHdopGpgga(gps, "GPGGA", 8);
TinyGPSCustom gpsHdopGngga(gps, "GNGGA", 8);

// === Mutable globals ===
unsigned long lastLogTime = 0;
bool ledActive = false;
bool ledBlinkOnPhase = false;
unsigned long ledPhaseEndsAtMs = 0;
unsigned int ledBlinkOnDurationMs = 0;
unsigned int ledBlinkOffDurationMs = 0;
unsigned int ledBlinkPulsesRemaining = 0;
bool rtcSynced = false;
bool bmeAvailable = false;
bool rtcAvailable = false;
unsigned long sampleIndex = 0;
float launchPressure = -1;
float lastFlightAltitude = NAN;
unsigned long lastFlightAltitudeTime = 0;
bool burstDetected = false;
bool falling = false;

float maxAscentRate = 0.0;
float maxGPSspeed = 0.0;
float maxAltitude = 0.0;
float burstTemp = NAN;

double bootLat = NAN;
double bootLon = NAN;
double launchLat = NAN;
double launchLon = NAN;
double endLat = NAN;
double endLon = NAN;
bool landingArmed = false;
bool landingDetected = false;

double lastPositions[LANDING_CHECK_COUNT][2];
int positionIndex = 0;

double prevLat = NAN;
double prevLon = NAN;
unsigned long prevLocationMillis = 0;
double pathDistance = 0.0; // total ground path distance
float launchGPSAltitude = NAN;
float launchGPSAltitudeSamples[CUTDOWN_BASELINE_SAMPLE_COUNT];
int launchGPSAltitudeSampleCount = 0;
int launchGPSAltitudeSampleIndex = 0;
bool launchGPSAltitudeReady = false;
int ascentConfirmSamples = 0;
int descentConfirmSamples = 0;
bool baroRangeExitLogged = false;
unsigned long launchAtMs = 0;
unsigned long descentAtMs = 0;
unsigned long landingAtMs = 0;
unsigned long baroOutOfRangeAtMs = 0;
double lastAscentWindLat = NAN;
double lastAscentWindLon = NAN;
float lastAscentWindAltitude = NAN;
unsigned long lastAscentWindAt = 0;

CutdownState cutdownState = CUTDOWN_IDLE;
CutdownTriggerReason cutdownTriggerReason = CUTDOWN_REASON_NONE;
FlightState flightState = FLIGHT_PRELAUNCH;
FlightAltitudeSource lastFlightAltitudeSource = FLIGHT_ALTITUDE_NONE;
bool relayEnergized = false;
unsigned long cutdownArmedAt = 0;
unsigned long cutdownTriggeredAt = 0;
float cutdownTriggerAltitude = NAN;
int cutdownAirborneSamples = 0;
unsigned long lastMockAltitudeSampleAt = 0;
bool mockAltitudeSampleInitialized = false;
WindLayerProfile ascentWindLayers[WIND_LAYER_COUNT];

namespace {

void setLedState(bool enabled) {
  digitalWrite(LED_PIN, enabled ? HIGH : LOW);
  ledBlinkOnPhase = enabled;
}

void startBlinkSequence(unsigned int pulseCount,
                        unsigned int onDuration,
                        unsigned int offDuration) {
  if (pulseCount == 0) {
    setLedState(false);
    ledActive = false;
    ledBlinkPulsesRemaining = 0;
    ledPhaseEndsAtMs = 0;
    return;
  }

  ledBlinkOnDurationMs = onDuration;
  ledBlinkOffDurationMs = offDuration;
  ledBlinkPulsesRemaining = pulseCount;
  ledActive = true;
  setLedState(true);
  ledPhaseEndsAtMs = millis() + ledBlinkOnDurationMs;
}

} // namespace

void resetPositionHistory() {
  positionIndex = 0;
  for (int i = 0; i < LANDING_CHECK_COUNT; i++) {
    lastPositions[i][0] = NAN;
    lastPositions[i][1] = NAN;
  }
}

// === Non-blocking LED sequencer so GPS ingestion is not stalled during logging ===
void startBlink(unsigned int duration) {
  startBlinkSequence(1, duration, 0);
}

void startOkFixBlink() {
  startBlinkSequence(LED_OK_FIX_BLINK_COUNT,
                     LED_OK_FIX_BLINK_ON_MS,
                     LED_OK_FIX_BLINK_OFF_MS);
}

void startGoodFixBlink() {
  startBlinkSequence(LED_GOOD_FIX_BLINK_COUNT,
                     LED_GOOD_FIX_BLINK_ON_MS,
                     LED_GOOD_FIX_BLINK_OFF_MS);
}

void updateBlink(unsigned long nowMillis) {
  // Signed comparison keeps this correct across millis() rollover.
  if (!ledActive || (long)(nowMillis - ledPhaseEndsAtMs) < 0) {
    return;
  }

  if (ledBlinkOnPhase) {
    if (ledBlinkPulsesRemaining > 0) {
      ledBlinkPulsesRemaining--;
    }

    setLedState(false);
    if (ledBlinkPulsesRemaining == 0) {
      ledActive = false;
      return;
    }

    ledPhaseEndsAtMs = nowMillis + ledBlinkOffDurationMs;
    return;
  }

  setLedState(true);
  ledPhaseEndsAtMs = nowMillis + ledBlinkOnDurationMs;
}
