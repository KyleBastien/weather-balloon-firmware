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
// RELAY_PIN drives the cutdown. On the Arduino Nano ESP32 (real target), D2 maps
// to GPIO5, which is NOT an ESP32-S3 strapping pin (unlike A2 -> GPIO3). Keep an
// external pulldown on the relay input so it cannot glitch active during
// power-up/reset.
const int RELAY_PIN = D2;
const int RELAY_ACTIVE_STATE = HIGH;
const int RELAY_INACTIVE_STATE = LOW;

constexpr bool CUTDOWN_MOCK_MODE_ENABLED = false;
const float CUTDOWN_TRIGGER_ALTITUDE_M = 30000.0F;
const float CUTDOWN_AIRBORNE_ALTITUDE_M = 250.0F;
const int CUTDOWN_AIRBORNE_CONFIRM_COUNT = 3;
const int CUTDOWN_BASELINE_SAMPLE_COUNT = 5;
const float CUTDOWN_BASELINE_STABILITY_M = 25.0F;
const unsigned long CUTDOWN_FALLBACK_MS = 12600000UL; // 3.5 hours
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

// === Globals ===
Adafruit_BME280 bme;
RTC_DS3231 rtc;
TinyGPSPlus gps;
HardwareSerial &gpsSerial = Serial1;
HardwareSerial &openLog = Serial2;
TinyGPSCustom gpsFixQualityGpgga(gps, "GPGGA", 6);
TinyGPSCustom gpsFixQualityGngga(gps, "GNGGA", 6);
TinyGPSCustom gpsHdopGpgga(gps, "GPGGA", 8);
TinyGPSCustom gpsHdopGngga(gps, "GNGGA", 8);

unsigned long lastLogTime = 0;
unsigned long ledOffAtMs = 0;
bool ledActive = false;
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

// === Utility: Haversine distance (meters) ===
double haversine(double lat1, double lon1, double lat2, double lon2) {
  const double R = EARTH_RADIUS;
  double dLat = radians(lat2 - lat1);
  double dLon = radians(lon2 - lon1);
  double a = sin(dLat / 2) * sin(dLat / 2) +
             cos(radians(lat1)) * cos(radians(lat2)) *
             sin(dLon / 2) * sin(dLon / 2);
  double c = 2 * atan2(sqrt(a), sqrt(1 - a));
  return R * c;
}

// === Utility: Bearing (degrees from North) ===
double calculateBearing(double lat1, double lon1, double lat2, double lon2) {
  double dLon = radians(lon2 - lon1);
  lat1 = radians(lat1);
  lat2 = radians(lat2);

  double y = sin(dLon) * cos(lat2);
  double x = cos(lat1) * sin(lat2) - sin(lat1) * cos(lat2) * cos(dLon);
  double brng = atan2(y, x);
  brng = degrees(brng);
  return fmod((brng + 360.0), 360.0); // normalize to 0-360
}

// === Utility: Destination point given distance and bearing ===
void destinationPoint(double lat1, double lon1, double bearing, double distance, double &lat2, double &lon2) {
  double brngRad = radians(bearing);
  double phi1 = radians(lat1);
  double lambda1 = radians(lon1);
  double delta = distance / EARTH_RADIUS;

  double phi2 = asin(sin(phi1) * cos(delta) + cos(phi1) * sin(delta) * cos(brngRad));
  double lambda2 = lambda1 + atan2(sin(brngRad) * sin(delta) * cos(phi1),
                                    cos(delta) - sin(phi1) * sin(phi2));

  lat2 = degrees(phi2);
  lon2 = degrees(lambda2);
}

void resetPositionHistory() {
  positionIndex = 0;
  for (int i = 0; i < LANDING_CHECK_COUNT; i++) {
    lastPositions[i][0] = NAN;
    lastPositions[i][1] = NAN;
  }
}

bool hasFreshLocation() {
  return gps.location.isValid() && gps.location.age() <= GPS_FRESHNESS_MS;
}

bool hasFreshAltitude() {
  return gps.altitude.isValid() && gps.altitude.age() <= GPS_FRESHNESS_MS;
}

bool hasFreshSpeed() {
  return gps.speed.isValid() && gps.speed.age() <= GPS_FRESHNESS_MS;
}

bool hasFreshCourse() {
  return gps.course.isValid() && gps.course.age() <= GPS_FRESHNESS_MS;
}

bool hasFreshTime() {
  return gps.date.isValid() && gps.time.isValid() &&
         gps.date.age() <= GPS_FRESHNESS_MS &&
         gps.time.age() <= GPS_FRESHNESS_MS;
}

bool hasFreshSatellites() {
  return gps.satellites.isValid() && gps.satellites.age() <= GPS_FRESHNESS_MS;
}

bool hasFreshCustom(TinyGPSCustom& field) {
  return field.isValid() && field.age() <= GPS_FRESHNESS_MS;
}

bool readFreshCustomInt(TinyGPSCustom& primary,
                        TinyGPSCustom& secondary,
                        int& value,
                        unsigned long& ageMs) {
  TinyGPSCustom* selected = nullptr;
  if (hasFreshCustom(primary) &&
      (!hasFreshCustom(secondary) || primary.age() <= secondary.age())) {
    selected = &primary;
  } else if (hasFreshCustom(secondary)) {
    selected = &secondary;
  }

  if (selected == nullptr) {
    value = 0;
    ageMs = 0;
    return false;
  }

  ageMs = selected->age();
  value = atoi(selected->value());
  return true;
}

bool readFreshCustomFloat(TinyGPSCustom& primary,
                          TinyGPSCustom& secondary,
                          float& value,
                          unsigned long& ageMs) {
  TinyGPSCustom* selected = nullptr;
  if (hasFreshCustom(primary) &&
      (!hasFreshCustom(secondary) || primary.age() <= secondary.age())) {
    selected = &primary;
  } else if (hasFreshCustom(secondary)) {
    selected = &secondary;
  }

  if (selected == nullptr) {
    value = NAN;
    ageMs = 0;
    return false;
  }

  ageMs = selected->age();
  value = atof(selected->value());
  return true;
}

const char* flightStateToString(FlightState state) {
  switch (state) {
    case FLIGHT_PRELAUNCH:
      return "PRELAUNCH";
    case FLIGHT_ASCENT:
      return "ASCENT";
    case FLIGHT_DESCENT:
      return "DESCENT";
    case FLIGHT_LANDED:
      return "LANDED";
  }
  return "UNKNOWN";
}

const char* flightAltitudeSourceToString(FlightAltitudeSource source) {
  switch (source) {
    case FLIGHT_ALTITUDE_NONE:
      return "NONE";
    case FLIGHT_ALTITUDE_BARO:
      return "BARO";
    case FLIGHT_ALTITUDE_GPS:
      return "GPS";
  }
  return "UNKNOWN";
}

const char* cutdownStateToString(CutdownState state) {
  switch (state) {
    case CUTDOWN_IDLE:
      return "IDLE";
    case CUTDOWN_ARMED:
      return "ARMED";
    case CUTDOWN_FIRED:
      return "FIRED";
    case CUTDOWN_COMPLETE:
      return "COMPLETE";
  }
  return "UNKNOWN";
}

const char* cutdownReasonToString(CutdownTriggerReason reason) {
  switch (reason) {
    case CUTDOWN_REASON_ALTITUDE:
      return "ALTITUDE";
    case CUTDOWN_REASON_TIMEOUT:
      return "TIMEOUT";
    case CUTDOWN_REASON_MOCK:
      return "MOCK";
    case CUTDOWN_REASON_NONE:
      return "NA";
  }
  return "NA";
}

const char* cutdownModeToString() {
  return CUTDOWN_MOCK_MODE_ENABLED ? "MOCK" : "LIVE";
}

const char* relayStateToString() {
  return relayEnergized ? "ON" : "OFF";
}

const char* boolToYesNo(bool value) {
  return value ? "YES" : "NO";
}

const char* gpsQualityToString(bool locationFresh,
                               bool fixQualityFresh,
                               int fixQuality,
                               bool satellitesFresh,
                               int satellites,
                               bool hdopFresh,
                               float hdop) {
  if (!locationFresh || (fixQualityFresh && fixQuality <= 0)) {
    return "NO_FIX";
  }

  if (satellitesFresh && satellites <= 0) {
    return "UNVERIFIED";
  }

  if ((satellitesFresh && satellites < GPS_OK_FIX_MIN_SATS) ||
      (hdopFresh && hdop > GPS_DEGRADED_HDOP)) {
    return "DEGRADED";
  }

  if (satellitesFresh &&
      satellites >= GPS_GOOD_FIX_MIN_SATS &&
      hdopFresh &&
      hdop <= GPS_GOOD_HDOP) {
    return "GOOD_FIX";
  }

  if ((satellitesFresh && satellites >= GPS_OK_FIX_MIN_SATS) ||
      (fixQualityFresh && fixQuality > 0)) {
    return "OK_FIX";
  }

  return "UNVERIFIED";
}

bool cutdownHasTriggered() {
  return cutdownState == CUTDOWN_FIRED || cutdownState == CUTDOWN_COMPLETE;
}

void setRelayState(bool enabled) {
  digitalWrite(RELAY_PIN, enabled ? RELAY_ACTIVE_STATE : RELAY_INACTIVE_STATE);
  relayEnergized = enabled;
}

float getMockCutdownAltitude(unsigned long nowMillis) {
  if (nowMillis >= CUTDOWN_MOCK_TRIGGER_DELAY_MS) {
    return CUTDOWN_TRIGGER_ALTITUDE_M;
  }

  float progress = static_cast<float>(nowMillis) / static_cast<float>(CUTDOWN_MOCK_TRIGGER_DELAY_MS);
  return progress * CUTDOWN_MOCK_PRETRIGGER_ALTITUDE_M;
}

void updateLaunchGPSAltitudeBaseline(bool altitudeFresh, bool altitudeUpdated, float gpsAltitude) {
  if (CUTDOWN_MOCK_MODE_ENABLED || launchGPSAltitudeReady || !altitudeFresh || !altitudeUpdated) {
    return;
  }

  launchGPSAltitudeSamples[launchGPSAltitudeSampleIndex] = gpsAltitude;
  launchGPSAltitudeSampleIndex = (launchGPSAltitudeSampleIndex + 1) % CUTDOWN_BASELINE_SAMPLE_COUNT;
  if (launchGPSAltitudeSampleCount < CUTDOWN_BASELINE_SAMPLE_COUNT) {
    launchGPSAltitudeSampleCount++;
  }

  if (launchGPSAltitudeSampleCount < CUTDOWN_BASELINE_SAMPLE_COUNT) {
    return;
  }

  float minAltitude = launchGPSAltitudeSamples[0];
  float maxAltitude = launchGPSAltitudeSamples[0];
  float sumAltitude = 0.0F;

  for (int i = 0; i < CUTDOWN_BASELINE_SAMPLE_COUNT; i++) {
    float sample = launchGPSAltitudeSamples[i];
    if (sample < minAltitude) {
      minAltitude = sample;
    }
    if (sample > maxAltitude) {
      maxAltitude = sample;
    }
    sumAltitude += sample;
  }

  if (maxAltitude - minAltitude > CUTDOWN_BASELINE_STABILITY_M) {
    return;
  }

  launchGPSAltitude = sumAltitude / CUTDOWN_BASELINE_SAMPLE_COUNT;
  launchGPSAltitudeReady = true;
  logLine("LAUNCH_GPS_ALT," + String(launchGPSAltitude, 2));
}

CutdownInput buildCutdownInput(unsigned long nowMillis, bool altitudeFresh, bool altitudeUpdated, float gpsAltitude) {
  CutdownInput input = {altitudeFresh, altitudeUpdated, gpsAltitude, NAN};

  if (CUTDOWN_MOCK_MODE_ENABLED) {
    bool sampleDue = !mockAltitudeSampleInitialized ||
                     nowMillis - lastMockAltitudeSampleAt >= CUTDOWN_MOCK_SAMPLE_INTERVAL_MS;
    if (sampleDue) {
      lastMockAltitudeSampleAt = nowMillis;
      mockAltitudeSampleInitialized = true;
    }

    input.altitudeFresh = true;
    input.altitudeUpdated = sampleDue;
    input.decisionAltitude = getMockCutdownAltitude(nowMillis);
    input.airborneAltitude = input.decisionAltitude;
  } else if (launchGPSAltitudeReady && !isnan(gpsAltitude)) {
    input.airborneAltitude = gpsAltitude - launchGPSAltitude;
  }

  return input;
}

void armCutdown(unsigned long nowMillis) {
  if (cutdownState != CUTDOWN_IDLE) {
    return;
  }

  cutdownState = CUTDOWN_ARMED;
  cutdownArmedAt = nowMillis;
  logLine("CUTDOWN_ARMED," + String(cutdownArmedAt));
}

void fireCutdown(unsigned long nowMillis, CutdownTriggerReason reason, float decisionAltitude) {
  if (cutdownState == CUTDOWN_FIRED || cutdownState == CUTDOWN_COMPLETE) {
    return;
  }

  cutdownState = CUTDOWN_FIRED;
  cutdownTriggerReason = reason;
  cutdownTriggeredAt = nowMillis;
  cutdownTriggerAltitude = decisionAltitude;
  setRelayState(true);
  landingArmed = true;
  resetPositionHistory();

  logLine("CUTDOWN_FIRE," + String(cutdownReasonToString(reason)) + "," +
          String(cutdownTriggeredAt) + "," + String(cutdownTriggerAltitude, 2));
}

void completeCutdown(unsigned long nowMillis) {
  if (cutdownState != CUTDOWN_FIRED) {
    return;
  }

  setRelayState(false);
  cutdownState = CUTDOWN_COMPLETE;
  logLine("CUTDOWN_DONE," + String(nowMillis));
}

void updateCutdownController(unsigned long nowMillis, const CutdownInput& input) {
  if (cutdownState == CUTDOWN_FIRED) {
    if (nowMillis - cutdownTriggeredAt >= CUTDOWN_RELAY_ON_MS) {
      completeCutdown(nowMillis);
    }
    return;
  }

  if (cutdownState == CUTDOWN_COMPLETE) {
    return;
  }

  // Keep the altitude trigger live even after descent starts so the payload can
  // still separate from the balloon and shed that extra mass while falling.
  if (input.altitudeFresh && !isnan(input.decisionAltitude) &&
      input.decisionAltitude >= CUTDOWN_TRIGGER_ALTITUDE_M) {
    fireCutdown(nowMillis,
                CUTDOWN_MOCK_MODE_ENABLED ? CUTDOWN_REASON_MOCK : CUTDOWN_REASON_ALTITUDE,
                input.decisionAltitude);
    return;
  }

  if (cutdownState == CUTDOWN_IDLE && input.altitudeUpdated) {
    if (!isnan(input.airborneAltitude) && input.airborneAltitude >= CUTDOWN_AIRBORNE_ALTITUDE_M) {
      cutdownAirborneSamples++;
      if (cutdownAirborneSamples >= CUTDOWN_AIRBORNE_CONFIRM_COUNT) {
        armCutdown(nowMillis);
      }
    } else {
      cutdownAirborneSamples = 0;
    }
  }

  if (cutdownState != CUTDOWN_ARMED) {
    return;
  }

  if (nowMillis - cutdownArmedAt >= CUTDOWN_FALLBACK_MS) {
    fireCutdown(nowMillis, CUTDOWN_REASON_TIMEOUT, input.decisionAltitude);
  }
}

// === Non-blocking LED blink so GPS ingestion is not stalled during logging ===
void startBlink(unsigned int duration = 100) {
  digitalWrite(LED_PIN, HIGH);
  ledActive = true;
  ledOffAtMs = millis() + duration;
}

void updateBlink(unsigned long nowMillis) {
  // Signed comparison keeps this correct across millis() rollover.
  if (ledActive && (long)(nowMillis - ledOffAtMs) >= 0) {
    digitalWrite(LED_PIN, LOW);
    ledActive = false;
  }
}

// === Log to both OpenLog and Serial Monitor ===
void logLine(const char* line) {
  Serial.println(line);
}

void logLine(const String& line) {
  Serial.println(line);
}

void writeCsvLine(const char* line) {
  openLog.println(line);
  Serial.println(line);
}

void writeCsvLine(const String& line) {
  openLog.println(line);
  Serial.println(line);
}

void endCsvField(bool lastField = false) {
  if (lastField) {
    openLog.println();
    Serial.println();
  } else {
    openLog.print(',');
    Serial.print(',');
  }
}

void logCsvText(const char* value, bool lastField = false) {
  openLog.print(value);
  Serial.print(value);
  endCsvField(lastField);
}

void logCsvReal(double value, uint8_t precision, bool lastField = false) {
  if (isnan(value)) {
    openLog.print("NA");
    Serial.print("NA");
  } else {
    openLog.print(value, precision);
    Serial.print(value, precision);
  }
  endCsvField(lastField);
}

void logCsvFloat(float value, uint8_t precision, bool lastField = false) {
  logCsvReal(value, precision, lastField);
}

void logCsvDouble(double value, uint8_t precision, bool lastField = false) {
  logCsvReal(value, precision, lastField);
}

void logCsvInt(int value, bool lastField = false) {
  openLog.print(value);
  Serial.print(value);
  endCsvField(lastField);
}

void logCsvUnsignedLong(unsigned long value, bool lastField = false) {
  openLog.print(value);
  Serial.print(value);
  endCsvField(lastField);
}

void logCsvOptionalInt(int value, bool valid, bool lastField = false) {
  if (valid) {
    openLog.print(value);
    Serial.print(value);
  } else {
    openLog.print("NA");
    Serial.print("NA");
  }
  endCsvField(lastField);
}

void logCsvOptionalUnsignedLong(unsigned long value, bool valid, bool lastField = false) {
  if (valid) {
    openLog.print(value);
    Serial.print(value);
  } else {
    openLog.print("NA");
    Serial.print("NA");
  }
  endCsvField(lastField);
}

int altitudeToWindLayerIndex(float altitudeMeters) {
  if (isnan(altitudeMeters) || altitudeMeters <= 0.0F) {
    return 0;
  }

  int index = static_cast<int>(altitudeMeters / WIND_LAYER_HEIGHT_M);
  if (index < 0) {
    return 0;
  }
  if (index >= WIND_LAYER_COUNT) {
    return WIND_LAYER_COUNT - 1;
  }
  return index;
}

void resetAscentWindSampling() {
  lastAscentWindLat = NAN;
  lastAscentWindLon = NAN;
  lastAscentWindAltitude = NAN;
  lastAscentWindAt = 0;
}

void addWindLayerSample(float altitudeMeters, float northMps, float eastMps) {
  int layerIndex = altitudeToWindLayerIndex(altitudeMeters);
  ascentWindLayers[layerIndex].northMpsSum += northMps;
  ascentWindLayers[layerIndex].eastMpsSum += eastMps;
  ascentWindLayers[layerIndex].sampleCount++;
}

bool resolveWindLayerVector(int layerIndex,
                            float fallbackNorthMps,
                            float fallbackEastMps,
                            bool fallbackValid,
                            float& northMps,
                            float& eastMps) {
  if (layerIndex < 0) {
    layerIndex = 0;
  }
  if (layerIndex >= WIND_LAYER_COUNT) {
    layerIndex = WIND_LAYER_COUNT - 1;
  }

  if (ascentWindLayers[layerIndex].sampleCount > 0) {
    northMps = ascentWindLayers[layerIndex].northMpsSum / ascentWindLayers[layerIndex].sampleCount;
    eastMps = ascentWindLayers[layerIndex].eastMpsSum / ascentWindLayers[layerIndex].sampleCount;
    return true;
  }

  for (int offset = 1; offset < WIND_LAYER_COUNT; offset++) {
    int lower = layerIndex - offset;
    if (lower >= 0 && ascentWindLayers[lower].sampleCount > 0) {
      northMps = ascentWindLayers[lower].northMpsSum / ascentWindLayers[lower].sampleCount;
      eastMps = ascentWindLayers[lower].eastMpsSum / ascentWindLayers[lower].sampleCount;
      return true;
    }

    int upper = layerIndex + offset;
    if (upper < WIND_LAYER_COUNT && ascentWindLayers[upper].sampleCount > 0) {
      northMps = ascentWindLayers[upper].northMpsSum / ascentWindLayers[upper].sampleCount;
      eastMps = ascentWindLayers[upper].eastMpsSum / ascentWindLayers[upper].sampleCount;
      return true;
    }
  }

  if (!fallbackValid) {
    return false;
  }

  northMps = fallbackNorthMps;
  eastMps = fallbackEastMps;
  return true;
}

void accumulateWindDrift(float startAltitudeMeters,
                         float endAltitudeMeters,
                         float verticalRateMps,
                         float fallbackNorthMps,
                         float fallbackEastMps,
                         bool fallbackValid,
                         float& northDriftMeters,
                         float& eastDriftMeters) {
  if (isnan(startAltitudeMeters) ||
      isnan(endAltitudeMeters) ||
      verticalRateMps <= 0.0F ||
      fabs(endAltitudeMeters - startAltitudeMeters) < 0.01F) {
    return;
  }

  float lowerAltitude = min(startAltitudeMeters, endAltitudeMeters);
  float upperAltitude = max(startAltitudeMeters, endAltitudeMeters);
  int startLayer = altitudeToWindLayerIndex(lowerAltitude);
  int endLayer = altitudeToWindLayerIndex(upperAltitude);

  for (int layerIndex = startLayer; layerIndex <= endLayer; layerIndex++) {
    float layerStart = max(lowerAltitude, layerIndex * WIND_LAYER_HEIGHT_M);
    float layerEnd = min(upperAltitude, (layerIndex + 1) * WIND_LAYER_HEIGHT_M);
    float layerHeight = layerEnd - layerStart;
    if (layerHeight <= 0.0F) {
      continue;
    }

    float layerNorthMps = 0.0F;
    float layerEastMps = 0.0F;
    if (!resolveWindLayerVector(layerIndex,
                                fallbackNorthMps,
                                fallbackEastMps,
                                fallbackValid,
                                layerNorthMps,
                                layerEastMps)) {
      continue;
    }

    float segmentSeconds = layerHeight / verticalRateMps;
    northDriftMeters += layerNorthMps * segmentSeconds;
    eastDriftMeters += layerEastMps * segmentSeconds;
  }
}

void updateAscentWindProfile(unsigned long nowMillis,
                             float flightAltitude,
                             bool locationFresh,
                             double lat,
                             double lon) {
  if (flightState != FLIGHT_ASCENT || isnan(flightAltitude) || !locationFresh) {
    if (flightState != FLIGHT_ASCENT) {
      resetAscentWindSampling();
    }
    return;
  }

  if (isnan(lastAscentWindLat) ||
      isnan(lastAscentWindLon) ||
      lastAscentWindAt == 0 ||
      isnan(lastAscentWindAltitude)) {
    lastAscentWindLat = lat;
    lastAscentWindLon = lon;
    lastAscentWindAltitude = flightAltitude;
    lastAscentWindAt = nowMillis;
    return;
  }

  if (nowMillis <= lastAscentWindAt) {
    return;
  }

  float deltaSeconds = (nowMillis - lastAscentWindAt) / 1000.0F;
  if (deltaSeconds <= 0.0F) {
    return;
  }

  double segmentDistanceMeters = haversine(lastAscentWindLat, lastAscentWindLon, lat, lon);
  if (segmentDistanceMeters <= 0.0) {
    lastAscentWindLat = lat;
    lastAscentWindLon = lon;
    lastAscentWindAltitude = flightAltitude;
    lastAscentWindAt = nowMillis;
    return;
  }

  double segmentBearingDegrees = calculateBearing(lastAscentWindLat, lastAscentWindLon, lat, lon);
  float groundSpeedMps = segmentDistanceMeters / deltaSeconds;
  float segmentMidAltitude = (lastAscentWindAltitude + flightAltitude) / 2.0F;
  float segmentNorthMps = groundSpeedMps * cos(radians(segmentBearingDegrees));
  float segmentEastMps = groundSpeedMps * sin(radians(segmentBearingDegrees));
  addWindLayerSample(segmentMidAltitude, segmentNorthMps, segmentEastMps);

  lastAscentWindLat = lat;
  lastAscentWindLon = lon;
  lastAscentWindAltitude = flightAltitude;
  lastAscentWindAt = nowMillis;
}

bool predictRecoveryLocation(double lat,
                             double lon,
                             float flightAltitude,
                             float ascentRate,
                             float fallbackSpeedMps,
                             double fallbackBearingDeg,
                             double& predictedLat,
                             double& predictedLon,
                             const char*& predictionMode) {
  predictedLat = NAN;
  predictedLon = NAN;
  predictionMode = "NA";

  if (isnan(lat) || isnan(lon)) {
    return false;
  }

  if (flightState == FLIGHT_LANDED) {
    predictedLat = lat;
    predictedLon = lon;
    predictionMode = "LANDED";
    return true;
  }

  if (isnan(flightAltitude)) {
    return false;
  }

  bool fallbackValid = !isnan(fallbackSpeedMps) && !isnan(fallbackBearingDeg);
  float fallbackNorthMps = 0.0F;
  float fallbackEastMps = 0.0F;
  if (fallbackValid) {
    fallbackNorthMps = fallbackSpeedMps * cos(radians(fallbackBearingDeg));
    fallbackEastMps = fallbackSpeedMps * sin(radians(fallbackBearingDeg));
  }

  float totalNorthDriftMeters = 0.0F;
  float totalEastDriftMeters = 0.0F;

  if (flightState == FLIGHT_ASCENT && !isnan(ascentRate) && ascentRate > 0.1F) {
    accumulateWindDrift(flightAltitude,
                        BURST_ALT,
                        ascentRate,
                        fallbackNorthMps,
                        fallbackEastMps,
                        fallbackValid,
                        totalNorthDriftMeters,
                        totalEastDriftMeters);
    accumulateWindDrift(BURST_ALT,
                        0.0F,
                        PREDICTED_DESCENT_RATE_MPS,
                        fallbackNorthMps,
                        fallbackEastMps,
                        fallbackValid,
                        totalNorthDriftMeters,
                        totalEastDriftMeters);
    predictionMode = "ASCENT_PROFILE";
  } else if (flightState == FLIGHT_DESCENT) {
    accumulateWindDrift(flightAltitude,
                        0.0F,
                        PREDICTED_DESCENT_RATE_MPS,
                        fallbackNorthMps,
                        fallbackEastMps,
                        fallbackValid,
                        totalNorthDriftMeters,
                        totalEastDriftMeters);
    predictionMode = "DESCENT_PROFILE";
  } else {
    return false;
  }

  double driftDistanceMeters = sqrt(totalNorthDriftMeters * totalNorthDriftMeters +
                                    totalEastDriftMeters * totalEastDriftMeters);
  if (driftDistanceMeters <= 0.0) {
    return false;
  }

  double driftBearingDegrees = fmod(degrees(atan2(totalEastDriftMeters, totalNorthDriftMeters)) + 360.0, 360.0);
  destinationPoint(lat, lon, driftBearingDegrees, driftDistanceMeters, predictedLat, predictedLon);
  return true;
}

float selectFlightAltitude(float gpsAirborneAltitude,
                           bool baroAltitudeReliable,
                           float baroAltitude,
                           FlightAltitudeSource& altitudeSource) {
  if (!isnan(gpsAirborneAltitude)) {
    altitudeSource = FLIGHT_ALTITUDE_GPS;
    return gpsAirborneAltitude;
  }

  if (baroAltitudeReliable && !isnan(baroAltitude)) {
    altitudeSource = FLIGHT_ALTITUDE_BARO;
    return baroAltitude;
  }

  altitudeSource = FLIGHT_ALTITUDE_NONE;
  return NAN;
}

float computeFlightVerticalRate(unsigned long nowMillis,
                                float flightAltitude,
                                FlightAltitudeSource altitudeSource) {
  if (altitudeSource == FLIGHT_ALTITUDE_NONE || isnan(flightAltitude)) {
    lastFlightAltitude = NAN;
    lastFlightAltitudeTime = 0;
    lastFlightAltitudeSource = FLIGHT_ALTITUDE_NONE;
    return NAN;
  }

  if (lastFlightAltitudeSource != altitudeSource ||
      isnan(lastFlightAltitude) ||
      lastFlightAltitudeTime == 0) {
    lastFlightAltitude = flightAltitude;
    lastFlightAltitudeTime = nowMillis;
    lastFlightAltitudeSource = altitudeSource;
    return NAN;
  }

  float deltaT = (nowMillis - lastFlightAltitudeTime) / 1000.0F;
  float previousAltitude = lastFlightAltitude;
  lastFlightAltitude = flightAltitude;
  lastFlightAltitudeTime = nowMillis;
  lastFlightAltitudeSource = altitudeSource;

  if (deltaT <= 0.0F) {
    return NAN;
  }

  return (flightAltitude - previousAltitude) / deltaT;
}

void setFlightState(FlightState newState,
                    unsigned long nowMillis,
                    float flightAltitude,
                    float temperature) {
  if (flightState == newState) {
    return;
  }

  flightState = newState;
  String altitudeText = isnan(flightAltitude) ? "NA" : String(flightAltitude, 2);
  logLine("FLIGHT_STATE," + String(flightStateToString(newState)) + "," +
          String(nowMillis) + "," + altitudeText);

  if (newState == FLIGHT_ASCENT) {
    if (launchAtMs == 0) {
      launchAtMs = nowMillis;
    }
    falling = false;
    ascentConfirmSamples = 0;
    descentConfirmSamples = 0;
    resetAscentWindSampling();
    return;
  }

  if (newState == FLIGHT_DESCENT) {
    if (descentAtMs == 0) {
      descentAtMs = nowMillis;
    }
    falling = true;
    descentConfirmSamples = 0;
    resetAscentWindSampling();

    if (!cutdownHasTriggered()) {
      burstDetected = true;
      burstTemp = temperature;
    }

    if (!landingArmed) {
      landingArmed = true;
      resetPositionHistory();
    }
    return;
  }

  if (newState == FLIGHT_LANDED) {
    if (landingAtMs == 0) {
      landingAtMs = nowMillis;
    }
    falling = true;
    landingDetected = true;
  }
}

void setup() {
  // Drive the cutdown relay to its idle state first thing so the pin spends as
  // little time as possible floating during boot (avoids an accidental fire).
  pinMode(RELAY_PIN, OUTPUT);
  setRelayState(false);

  Serial.begin(115200);
  gpsSerial.begin(9600, SERIAL_8N1, GPS_RX, GPS_TX);
  openLog.begin(9600, SERIAL_8N1, LOG_RX, LOG_TX);

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  delay(2000); // Stabilization

  bmeAvailable = bme.begin(0x77);
  rtcAvailable = rtc.begin();
  bool gpsOK = false;

  char resetTime[20] = "UNKNOWN";
  if (rtcAvailable) {
    // Intentional: keep the RTC aligned to the firmware build timestamp on boot
    // until fresh GPS time is available later in the flight.
    rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
    DateTime now = rtc.now();
    snprintf(resetTime, sizeof(resetTime), "%04d-%02d-%02d %02d:%02d:%02d",
             now.year(), now.month(), now.day(),
             now.hour(), now.minute(), now.second());
  }

  // GPS warm-up check
  unsigned long start = millis();
  while (millis() - start < GPS_WARMUP_MS) {
    while (gpsSerial.available()) {
      if (gps.encode(gpsSerial.read())) {
        gpsOK = true;
      }
    }
    delay(10);
  }

  logLine("BEGIN NEW RUN");
  logLine("RESET," + String(resetTime));
  logLine("SELFTEST," + String(bmeAvailable ? "OK BME280" : "FAIL BME280") + "," +
          String(rtcAvailable ? "OK RTC" : "FAIL RTC") + "," +
          String(gpsOK ? "OK GPS" : "FAIL GPS"));
  logLine("CUTDOWN_CONFIG,MODE=" + String(cutdownModeToString()) +
          ",RELAY_PIN=" + String(RELAY_PIN) +
          ",TRIGGER_ALT_M=" + String(CUTDOWN_TRIGGER_ALTITUDE_M, 2) +
          ",FALLBACK_MS=" + String(CUTDOWN_FALLBACK_MS) +
          ",AIRBORNE_ALT_M=" + String(CUTDOWN_AIRBORNE_ALTITUDE_M, 2) +
          ",AIRBORNE_SAMPLES=" + String(CUTDOWN_AIRBORNE_CONFIRM_COUNT) +
          ",BASELINE_SAMPLES=" + String(CUTDOWN_BASELINE_SAMPLE_COUNT) +
          ",BASELINE_SPAN_M=" + String(CUTDOWN_BASELINE_STABILITY_M, 2) +
          ",RELAY_ON_MS=" + String(CUTDOWN_RELAY_ON_MS));

  // CSV Header
  writeCsvLine("Timestamp,Temp (C),Humidity (%),Pressure (hPa),Baro Alt (m),Lat,Lon,GPS Alt (m),EndLat,EndLon,Bearing (deg),Distance (m),PathDist (m),PredLandingLat,PredLandingLon,Ascent Rate (m/s),Max Ascent (m/s),Speed (m/s),Max Speed (m/s),Max Alt (m),Burst Detected,Falling,Landing Detected,Temp at Burst,TimeSrc,Fix,Sats,CutdownMode,CutdownDecisionAlt (m),CutdownState,RelayState,CutdownReason,CutdownArmedMs,CutdownTriggerMs,CutdownTriggerAlt (m),Sample,UptimeMs,FlightState,FlightAltSrc,FlightAlt (m),PredictionMode,BootLat,BootLon,LaunchLat,LaunchLon,LaunchMs,DescentMs,LandingMs,BaroOutOfRangeMs,GgaFixQuality,FixQualityAgeMs,HDOP,LocationFresh,AltitudeFresh,SpeedFresh,CourseFresh,TimeFresh,SatsFresh,HdopFresh,PressureValid,BaroReliable,LocationAgeMs,AltitudeAgeMs,SpeedAgeMs,CourseAgeMs,TimeAgeMs,SatsAgeMs,HdopAgeMs");
  logLine("FLIGHT_STATE," + String(flightStateToString(flightState)) + ",0,NA");

  // Initialize position history
  resetPositionHistory();
}

void loop() {
  // Feed GPS parser
  while (gpsSerial.available()) {
    gps.encode(gpsSerial.read());
  }

  unsigned long nowMillis = millis();
  updateBlink(nowMillis);
  bool altitudeFresh = hasFreshAltitude();
  bool altitudeUpdated = gps.altitude.isUpdated();
  float gpsAltitude = altitudeFresh ? gps.altitude.meters() : NAN;

  updateLaunchGPSAltitudeBaseline(altitudeFresh, altitudeUpdated, gpsAltitude);

  CutdownInput cutdownInput = buildCutdownInput(nowMillis, altitudeFresh, altitudeUpdated, gpsAltitude);
  updateCutdownController(nowMillis, cutdownInput);

  if (nowMillis - lastLogTime >= LOG_INTERVAL_MS || lastLogTime == 0) {
    lastLogTime = nowMillis;

    bool locationFresh = hasFreshLocation();
    bool speedFresh = hasFreshSpeed();
    bool courseFresh = hasFreshCourse();
    bool timeFresh = hasFreshTime();
    bool satellitesFresh = hasFreshSatellites();
    unsigned long locationAgeMs = gps.location.isValid() ? gps.location.age() : 0;
    unsigned long altitudeAgeMs = gps.altitude.isValid() ? gps.altitude.age() : 0;
    unsigned long speedAgeMs = gps.speed.isValid() ? gps.speed.age() : 0;
    unsigned long courseAgeMs = gps.course.isValid() ? gps.course.age() : 0;
    unsigned long timeAgeMs = (gps.date.isValid() && gps.time.isValid())
                                ? max(gps.date.age(), gps.time.age())
                                : 0;
    unsigned long satellitesAgeMs = gps.satellites.isValid() ? gps.satellites.age() : 0;
    int gpsFixQuality = 0;
    unsigned long gpsFixQualityAgeMs = 0;
    bool gpsFixQualityFresh = readFreshCustomInt(gpsFixQualityGpgga,
                                                 gpsFixQualityGngga,
                                                 gpsFixQuality,
                                                 gpsFixQualityAgeMs);
    float hdop = NAN;
    unsigned long hdopAgeMs = 0;
    bool hdopFresh = readFreshCustomFloat(gpsHdopGpgga, gpsHdopGngga, hdop, hdopAgeMs);
    int sats = gps.satellites.isValid() ? gps.satellites.value() : 0;
    const char* fix = gpsQualityToString(locationFresh,
                                         gpsFixQualityFresh,
                                         gpsFixQuality,
                                         satellitesFresh,
                                         sats,
                                         hdopFresh,
                                         hdop);
    bool recoveryFixReliable = locationFresh &&
                               satellitesFresh &&
                               sats >= GPS_OK_FIX_MIN_SATS &&
                               (!hdopFresh || hdop <= GPS_DEGRADED_HDOP);
    float landingMovementThreshold = LANDING_MOVEMENT_THRESHOLD;
    if (hdopFresh && !isnan(hdop)) {
      landingMovementThreshold = max(landingMovementThreshold, hdop * LANDING_HDOP_TO_METERS);
    }

    float temperature = NAN;
    float humidity = NAN;
    float pressure = NAN;
    bool pressureValid = false;
    if (bmeAvailable) {
      temperature = bme.readTemperature();
      humidity = bme.readHumidity();
      pressure = bme.readPressure() / 100.0F;
      pressureValid = !isnan(pressure) && pressure > 0.0F;
    }

    if (launchPressure < 0 && pressureValid) {
      launchPressure = pressure;
    }

    float baroAltitude = NAN;
    if (pressureValid && launchPressure > 0.0F) {
      baroAltitude = 44330.0F * (1.0F - pow(pressure / launchPressure, 0.1903F));
    }

    bool baroAltitudeReliable = pressureValid &&
                                launchPressure > 0.0F &&
                                pressure >= BME280_MIN_RELIABLE_PRESSURE_HPA;

    if (!baroRangeExitLogged &&
        pressureValid &&
        pressure < BME280_MIN_RELIABLE_PRESSURE_HPA) {
      baroRangeExitLogged = true;
      baroOutOfRangeAtMs = nowMillis;
      String gpsAltitudeText = isnan(gpsAltitude) ? "NA" : String(gpsAltitude, 2);
      logLine("BARO_OUT_OF_RANGE," + String(pressure, 2) + "," + gpsAltitudeText);
    }

    float speed = speedFresh ? gps.speed.mps() : NAN;
    if (!isnan(speed) && speed > maxGPSspeed) {
      maxGPSspeed = speed;
    }

    double lat = locationFresh ? gps.location.lat() : NAN;
    double lon = locationFresh ? gps.location.lng() : NAN;
    double travelBearing = NAN;
    double segmentDistance = NAN;
    float trackSpeed = NAN;

    if (locationFresh &&
        !isnan(prevLat) && !isnan(prevLon) &&
        prevLocationMillis != 0 &&
        nowMillis > prevLocationMillis &&
        nowMillis - prevLocationMillis <= GPS_FRESHNESS_MS) {
      segmentDistance = haversine(prevLat, prevLon, lat, lon);
      trackSpeed = segmentDistance / ((nowMillis - prevLocationMillis) / 1000.0F);
    }

    if (isnan(bootLat) && locationFresh) {
      bootLat = lat;
      bootLon = lon;
      logLine("BOOT_COORDS," + String(bootLat, 6) + "," + String(bootLon, 6));
    }

    FlightAltitudeSource flightAltitudeSource = FLIGHT_ALTITUDE_NONE;
    float flightAltitude = selectFlightAltitude(cutdownInput.airborneAltitude,
                                                baroAltitudeReliable,
                                                baroAltitude,
                                                flightAltitudeSource);
    float ascentRate = computeFlightVerticalRate(nowMillis, flightAltitude, flightAltitudeSource);
    if (!isnan(ascentRate) && ascentRate > maxAscentRate) {
      maxAscentRate = ascentRate;
    }

    if (!isnan(flightAltitude) && flightAltitude > maxAltitude) {
      maxAltitude = flightAltitude;
    }

    updateAscentWindProfile(nowMillis, flightAltitude, locationFresh, lat, lon);

    if (flightState == FLIGHT_PRELAUNCH) {
      if (!isnan(flightAltitude) && flightAltitude >= FLIGHT_ASCENT_CONFIRM_ALTITUDE_M) {
        ascentConfirmSamples++;
        if (ascentConfirmSamples >= FLIGHT_ASCENT_CONFIRM_COUNT) {
          setFlightState(FLIGHT_ASCENT, nowMillis, flightAltitude, temperature);
        }
      } else {
        ascentConfirmSamples = 0;
      }
    } else {
      ascentConfirmSamples = 0;
    }

    if (flightState == FLIGHT_ASCENT) {
      // A momentary altitude gap (e.g. GPS<->BARO source flip) produces a NaN
      // rate. Hold the descent-confirm counter in that case instead of zeroing
      // it, so a brief data dropout does not delay burst/descent detection.
      if (!isnan(ascentRate)) {
        bool descending = ascentRate <= FLIGHT_DESCENT_TRIGGER_RATE_MPS &&
                          maxAltitude >= FLIGHT_DESCENT_MIN_ALTITUDE_M;
        if (descending) {
          descentConfirmSamples++;
          if (descentConfirmSamples >= FLIGHT_DESCENT_CONFIRM_COUNT) {
            setFlightState(FLIGHT_DESCENT, nowMillis, flightAltitude, temperature);
          }
        } else {
          descentConfirmSamples = 0;
        }
      }
    } else {
      descentConfirmSamples = 0;
    }

    if (flightState != FLIGHT_PRELAUNCH && isnan(launchLat) && locationFresh) {
      launchLat = lat;
      launchLon = lon;
      logLine("LAUNCH_COORDS," + String(launchLat, 6) + "," + String(launchLon, 6));
    }

    // Calculate straight-line distance from launch
    double distance = NAN;
    if (!isnan(launchLat) && !isnan(lat)) {
      distance = haversine(launchLat, launchLon, lat, lon);
    }

    // Calculate bearing from launch
    double bearing = NAN;
    if (!isnan(launchLat) && !isnan(lat)) {
      bearing = calculateBearing(launchLat, launchLon, lat, lon);
    }

    if (locationFresh) {
      if (courseFresh) {
        travelBearing = gps.course.deg();
      } else if (!isnan(prevLat) && !isnan(prevLon) &&
                 prevLocationMillis != 0 &&
                 nowMillis - prevLocationMillis <= GPS_FRESHNESS_MS) {
        travelBearing = calculateBearing(prevLat, prevLon, lat, lon);
      }
    }

    // Update path distance
    if (!isnan(segmentDistance)) {
      pathDistance += segmentDistance;
    }
    if (locationFresh) {
      prevLat = lat;
      prevLon = lon;
      prevLocationMillis = nowMillis;
    }

    // Track positions for landing detection
    if (landingArmed && recoveryFixReliable) {
      lastPositions[positionIndex][0] = lat;
      lastPositions[positionIndex][1] = lon;
      positionIndex = (positionIndex + 1) % LANDING_CHECK_COUNT;
    }

    // Check for landing
    if (landingArmed && !landingDetected && recoveryFixReliable) {
      bool stable = true;
      for (int i = 0; i < LANDING_CHECK_COUNT; i++) {
        if (isnan(lastPositions[i][0]) || isnan(lastPositions[i][1])) {
          stable = false;
          break;
        }
        double d = haversine(lat, lon, lastPositions[i][0], lastPositions[i][1]);
        if (d > landingMovementThreshold) {
          stable = false;
          break;
        }
      }
      if (stable) {
        landingDetected = true;
        endLat = lat;
        endLon = lon;
        logLine("LANDING_COORDS," + String(endLat, 6) + "," + String(endLon, 6));
        setFlightState(FLIGHT_LANDED, nowMillis, flightAltitude, temperature);
      }
    }

    // Predict landing location
    double predLat = NAN;
    double predLon = NAN;
    const char* predictionMode = "NA";
    float predictionSpeed = !isnan(speed) ? speed : trackSpeed;
    predictRecoveryLocation(lat,
                            lon,
                            flightAltitude,
                            ascentRate,
                            predictionSpeed,
                            travelBearing,
                            predLat,
                            predLon,
                            predictionMode);

    char timestamp[20];
    const char* timeSource = "NONE";

    if (timeFresh) {
      snprintf(timestamp, sizeof(timestamp), "%04d-%02d-%02d %02d:%02d:%02d",
               gps.date.year(), gps.date.month(), gps.date.day(),
               gps.time.hour(), gps.time.minute(), gps.time.second());
      timeSource = "GPS";

      if (rtcAvailable && !rtcSynced) {
        rtc.adjust(DateTime(gps.date.year(), gps.date.month(), gps.date.day(),
                            gps.time.hour(), gps.time.minute(), gps.time.second()));
        rtcSynced = true;
      }
    } else if (rtcAvailable) {
      DateTime now = rtc.now();
      snprintf(timestamp, sizeof(timestamp), "%04d-%02d-%02d %02d:%02d:%02d",
               now.year(), now.month(), now.day(),
               now.hour(), now.minute(), now.second());
      timeSource = "RTC";
      rtcSynced = false;
    } else {
      snprintf(timestamp, sizeof(timestamp), "UNKNOWN");
    }

    sampleIndex++;
    logCsvText(timestamp);
    logCsvFloat(temperature, 2);
    logCsvFloat(humidity, 2);
    logCsvFloat(pressure, 2);
    logCsvFloat(baroAltitude, 2);
    logCsvDouble(lat, 6);
    logCsvDouble(lon, 6);
    logCsvFloat(gpsAltitude, 2);
    logCsvDouble(endLat, 6);
    logCsvDouble(endLon, 6);
    logCsvDouble(bearing, 2);
    logCsvDouble(distance, 2);
    logCsvDouble(pathDistance, 2);
    logCsvDouble(predLat, 6);
    logCsvDouble(predLon, 6);
    logCsvFloat(ascentRate, 2);
    logCsvFloat(maxAscentRate, 2);
    logCsvFloat(speed, 2);
    logCsvFloat(maxGPSspeed, 2);
    logCsvFloat(maxAltitude, 2);
    logCsvText(burstDetected ? "YES" : "NO");
    logCsvText(falling ? "YES" : "NO");
    logCsvText(landingDetected ? "YES" : "NO");
    logCsvFloat(burstTemp, 2);
    logCsvText(timeSource);
    logCsvText(fix);
    logCsvInt(sats);
    logCsvText(cutdownModeToString());
    logCsvFloat(cutdownInput.decisionAltitude, 2);
    logCsvText(cutdownStateToString(cutdownState));
    logCsvText(relayStateToString());
    logCsvText(cutdownReasonToString(cutdownTriggerReason));
    logCsvOptionalUnsignedLong(cutdownArmedAt, cutdownArmedAt > 0);
    logCsvOptionalUnsignedLong(cutdownTriggeredAt, cutdownTriggeredAt > 0);
    logCsvFloat(cutdownTriggerAltitude, 2);
    logCsvUnsignedLong(sampleIndex);
    logCsvUnsignedLong(nowMillis);
    logCsvText(flightStateToString(flightState));
    logCsvText(flightAltitudeSourceToString(flightAltitudeSource));
    logCsvFloat(flightAltitude, 2);
    logCsvText(predictionMode);
    logCsvDouble(bootLat, 6);
    logCsvDouble(bootLon, 6);
    logCsvDouble(launchLat, 6);
    logCsvDouble(launchLon, 6);
    logCsvOptionalUnsignedLong(launchAtMs, launchAtMs > 0);
    logCsvOptionalUnsignedLong(descentAtMs, descentAtMs > 0);
    logCsvOptionalUnsignedLong(landingAtMs, landingAtMs > 0);
    logCsvOptionalUnsignedLong(baroOutOfRangeAtMs, baroOutOfRangeAtMs > 0);
    logCsvOptionalInt(gpsFixQuality, gpsFixQualityFresh);
    logCsvOptionalUnsignedLong(gpsFixQualityAgeMs, gpsFixQualityFresh);
    logCsvFloat(hdop, 2);
    logCsvText(boolToYesNo(locationFresh));
    logCsvText(boolToYesNo(altitudeFresh));
    logCsvText(boolToYesNo(speedFresh));
    logCsvText(boolToYesNo(courseFresh));
    logCsvText(boolToYesNo(timeFresh));
    logCsvText(boolToYesNo(satellitesFresh));
    logCsvText(boolToYesNo(hdopFresh));
    logCsvText(boolToYesNo(pressureValid));
    logCsvText(boolToYesNo(baroAltitudeReliable));
    logCsvOptionalUnsignedLong(locationAgeMs, gps.location.isValid());
    logCsvOptionalUnsignedLong(altitudeAgeMs, gps.altitude.isValid());
    logCsvOptionalUnsignedLong(speedAgeMs, gps.speed.isValid());
    logCsvOptionalUnsignedLong(courseAgeMs, gps.course.isValid());
    logCsvOptionalUnsignedLong(timeAgeMs, gps.date.isValid() && gps.time.isValid());
    logCsvOptionalUnsignedLong(satellitesAgeMs, gps.satellites.isValid());
    logCsvOptionalUnsignedLong(hdopAgeMs, hdopFresh, true);
    startBlink();
  }
}
