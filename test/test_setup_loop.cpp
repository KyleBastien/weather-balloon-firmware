#include <gtest/gtest.h>
#include <cmath>
#include <sstream>
#include <string>
#include <vector>

#include "Arduino.h"
#include "fakes/fake_state.h"
#include "wb_main.h"
#include "wb_state.h"

namespace {

// Configure a valid GPS fix on the fake receiver.
void setGpsFix(double lat, double lon, float altM, bool altUpdated, int sats = 9) {
  gps.location.valid = true;  gps.location.ageMs = 0;
  gps.location.lat_ = lat;    gps.location.lng_ = lon;
  gps.altitude.valid = true;  gps.altitude.ageMs = 0;
  gps.altitude.updated = altUpdated; gps.altitude.meters_ = altM;
  gps.satellites.valid = true; gps.satellites.ageMs = 0; gps.satellites.value_ = sats;
  gps.speed.valid = true; gps.speed.ageMs = 0; gps.speed.mps_ = 3.0F;
  gps.course.valid = true; gps.course.ageMs = 0; gps.course.deg_ = 45.0;
}

void setGpsFixQuality(int quality, float hdop) {
  gpsFixQualityGpgga.valid = true;
  gpsFixQualityGpgga.ageMs = 0;
  gpsFixQualityGpgga.val = std::to_string(quality);

  gpsHdopGpgga.valid = true;
  gpsHdopGpgga.ageMs = 0;
  gpsHdopGpgga.val = std::to_string(hdop);
}

void setBmeReading(float tempC, float humidity, float pressurePa) {
  bme.wbTemperature = tempC;
  bme.wbHumidity = humidity;
  bme.wbPressurePa = pressurePa;
}

// Number of comma-separated fields in a single line.
int fieldCount(const std::string& line) {
  if (line.empty()) return 0;
  int count = 1;
  for (char c : line) if (c == ',') count++;
  return count;
}

std::vector<std::string> splitLines(const std::string& s) {
  std::vector<std::string> lines;
  std::stringstream ss(s);
  std::string line;
  while (std::getline(ss, line)) lines.push_back(line);
  return lines;
}

class SetupLoopTest : public ::testing::Test {
 protected:
  void SetUp() override { wbResetAll(); }
};

TEST_F(SetupLoopTest, SetupHappyPathInitializesAndLogsHeader) {
  setBmeReading(15.0F, 50.0F, 101325.0F);
  gps.wbEncodeResult = true;
  gpsSerial.wbInjectRx("$GPGGA,dummy\r\n");

  wbSetup();

  EXPECT_TRUE(bmeAvailable);
  EXPECT_TRUE(rtcAvailable);
  EXPECT_EQ(g_fakePinMode[RELAY_PIN], OUTPUT);
  EXPECT_EQ(g_fakePinState[RELAY_PIN], RELAY_INACTIVE_STATE);
  EXPECT_GE(rtc.wbAdjustCount, 1);  // build-time RTC sync on boot
  EXPECT_EQ(flightState, FLIGHT_PRELAUNCH);

  // Human-readable events go to Serial; the CSV header goes to OpenLog.
  EXPECT_NE(Serial.tx.find("BEGIN NEW RUN"), std::string::npos);
  EXPECT_NE(Serial.tx.find("OK GPS"), std::string::npos);
  EXPECT_NE(openLog.tx.find("Timestamp,"), std::string::npos);
}

TEST_F(SetupLoopTest, SetupWithoutSensorsReportsFailures) {
  bme.wbBeginResult = false;
  rtc.wbBeginResult = false;

  wbSetup();

  EXPECT_FALSE(bmeAvailable);
  EXPECT_FALSE(rtcAvailable);
  EXPECT_EQ(rtc.wbAdjustCount, 0);
  EXPECT_NE(Serial.tx.find("FAIL BME280"), std::string::npos);
  EXPECT_NE(Serial.tx.find("FAIL RTC"), std::string::npos);
  EXPECT_NE(Serial.tx.find("FAIL GPS"), std::string::npos);
}

TEST_F(SetupLoopTest, HeaderAndDataRowHaveMatchingFieldCounts) {
  setBmeReading(15.0F, 50.0F, 101325.0F);
  wbSetup();

  wbFakeSetMillis(10000);
  setGpsFix(45.0, -93.0, 100.0F, true);
  gps.date.valid = true; gps.date.ageMs = 0;
  gps.time.valid = true; gps.time.ageMs = 0;
  wbLoop();

  // OpenLog stream contains the CSV header (from setup) followed by the data row.
  auto lines = splitLines(openLog.tx);
  std::string header, dataRow;
  for (const auto& line : lines) {
    if (line.rfind("Timestamp,", 0) == 0) {
      header = line;
    } else if (!header.empty() && dataRow.empty() && !line.empty()) {
      dataRow = line;
    }
  }
  ASSERT_FALSE(header.empty());
  ASSERT_FALSE(dataRow.empty());
  EXPECT_EQ(fieldCount(dataRow), fieldCount(header));
}

TEST_F(SetupLoopTest, BaroOutOfRangeLoggedOnce) {
  setBmeReading(-40.0F, 5.0F, 101325.0F);
  wbSetup();
  // First establish launch pressure at sea level.
  wbFakeSetMillis(10000);
  wbLoop();
  Serial.wbClear();

  // Now pressure drops below the reliable threshold (300 hPa = 30000 Pa).
  setBmeReading(-50.0F, 5.0F, 20000.0F);
  wbFakeSetMillis(20000);
  wbLoop();
  EXPECT_NE(Serial.tx.find("BARO_OUT_OF_RANGE"), std::string::npos);

  // Subsequent low-pressure samples do not re-log the event.
  Serial.wbClear();
  wbFakeSetMillis(30000);
  wbLoop();
  EXPECT_EQ(Serial.tx.find("BARO_OUT_OF_RANGE"), std::string::npos);
}

TEST_F(SetupLoopTest, RtcTimestampWhenGpsTimeMissing) {
  setBmeReading(15.0F, 50.0F, 101325.0F);
  wbSetup();
  openLog.wbClear();
  wbFakeSetMillis(10000);
  setGpsFix(45.0, -93.0, 100.0F, true);
  // No fresh GPS date/time -> RTC fallback path.
  wbLoop();
  EXPECT_NE(openLog.tx.find("RTC"), std::string::npos);
}

TEST_F(SetupLoopTest, UnknownTimestampWhenNoRtcNoGpsTime) {
  bme.wbBeginResult = false;
  rtc.wbBeginResult = false;
  wbSetup();
  openLog.wbClear();
  wbFakeSetMillis(10000);
  wbLoop();
  EXPECT_NE(openLog.tx.find("UNKNOWN"), std::string::npos);
}

TEST_F(SetupLoopTest, GpsTimeSyncsRtcOnce) {
  setBmeReading(15.0F, 50.0F, 101325.0F);
  wbSetup();
  int adjustsAfterSetup = rtc.wbAdjustCount;
  wbFakeSetMillis(10000);
  setGpsFix(45.0, -93.0, 100.0F, true);
  gps.date.valid = true; gps.date.ageMs = 0;
  gps.date.year_ = 2026; gps.date.month_ = 7; gps.date.day_ = 7;
  gps.time.valid = true; gps.time.ageMs = 0;
  gps.time.hour_ = 12; gps.time.minute_ = 0; gps.time.second_ = 0;
  wbLoop();
  EXPECT_GT(rtc.wbAdjustCount, adjustsAfterSetup);  // GPS time synced RTC
  EXPECT_TRUE(rtcSynced);
}

TEST_F(SetupLoopTest, DegradedFixWriteKeepsSingleBlinkPattern) {
  setBmeReading(15.0F, 50.0F, 101325.0F);
  wbSetup();

  wbFakeSetMillis(10000);
  setGpsFix(45.0, -93.0, 100.0F, true, 3);
  wbLoop();

  EXPECT_TRUE(ledActive);
  EXPECT_TRUE(ledBlinkOnPhase);
  EXPECT_EQ(ledBlinkPulsesRemaining, 1u);
  EXPECT_EQ(ledBlinkOnDurationMs, LED_SINGLE_BLINK_ON_MS);
  EXPECT_EQ(g_fakePinState[LED_PIN], HIGH);

  wbFakeAdvanceMillis(LED_SINGLE_BLINK_ON_MS);
  updateBlink(millis());
  EXPECT_FALSE(ledActive);
  EXPECT_FALSE(ledBlinkOnPhase);
  EXPECT_EQ(ledBlinkPulsesRemaining, 0u);
  EXPECT_EQ(g_fakePinState[LED_PIN], LOW);
}

TEST_F(SetupLoopTest, OkFixWriteUsesTwoQuickBlinks) {
  setBmeReading(15.0F, 50.0F, 101325.0F);
  wbSetup();

  wbFakeSetMillis(10000);
  setGpsFix(45.0, -93.0, 100.0F, true, 8);
  wbLoop();

  EXPECT_TRUE(ledActive);
  EXPECT_TRUE(ledBlinkOnPhase);
  EXPECT_EQ(ledBlinkPulsesRemaining, LED_OK_FIX_BLINK_COUNT);
  EXPECT_EQ(ledBlinkOnDurationMs, LED_OK_FIX_BLINK_ON_MS);
  EXPECT_EQ(ledBlinkOffDurationMs, LED_OK_FIX_BLINK_OFF_MS);
  EXPECT_EQ(g_fakePinState[LED_PIN], HIGH);

  wbFakeAdvanceMillis(LED_OK_FIX_BLINK_ON_MS);
  updateBlink(millis());
  EXPECT_TRUE(ledActive);
  EXPECT_FALSE(ledBlinkOnPhase);
  EXPECT_EQ(ledBlinkPulsesRemaining, 1u);
  EXPECT_EQ(g_fakePinState[LED_PIN], LOW);

  wbFakeAdvanceMillis(LED_OK_FIX_BLINK_OFF_MS);
  updateBlink(millis());
  EXPECT_TRUE(ledActive);
  EXPECT_TRUE(ledBlinkOnPhase);
  EXPECT_EQ(ledBlinkPulsesRemaining, 1u);
  EXPECT_EQ(g_fakePinState[LED_PIN], HIGH);

  wbFakeAdvanceMillis(LED_OK_FIX_BLINK_ON_MS);
  updateBlink(millis());
  EXPECT_FALSE(ledActive);
  EXPECT_FALSE(ledBlinkOnPhase);
  EXPECT_EQ(ledBlinkPulsesRemaining, 0u);
  EXPECT_EQ(g_fakePinState[LED_PIN], LOW);
}

TEST_F(SetupLoopTest, GoodFixWriteUsesThreeQuickBlinks) {
  setBmeReading(15.0F, 50.0F, 101325.0F);
  wbSetup();

  wbFakeSetMillis(10000);
  setGpsFix(45.0, -93.0, 100.0F, true, 8);
  setGpsFixQuality(1, 1.0F);
  wbLoop();

  EXPECT_TRUE(ledActive);
  EXPECT_TRUE(ledBlinkOnPhase);
  EXPECT_EQ(ledBlinkPulsesRemaining, LED_GOOD_FIX_BLINK_COUNT);
  EXPECT_EQ(ledBlinkOnDurationMs, LED_GOOD_FIX_BLINK_ON_MS);
  EXPECT_EQ(ledBlinkOffDurationMs, LED_GOOD_FIX_BLINK_OFF_MS);
  EXPECT_EQ(g_fakePinState[LED_PIN], HIGH);

  wbFakeAdvanceMillis(LED_GOOD_FIX_BLINK_ON_MS);
  updateBlink(millis());
  EXPECT_TRUE(ledActive);
  EXPECT_FALSE(ledBlinkOnPhase);
  EXPECT_EQ(ledBlinkPulsesRemaining, 2u);
  EXPECT_EQ(g_fakePinState[LED_PIN], LOW);

  wbFakeAdvanceMillis(LED_GOOD_FIX_BLINK_OFF_MS);
  updateBlink(millis());
  EXPECT_TRUE(ledActive);
  EXPECT_TRUE(ledBlinkOnPhase);
  EXPECT_EQ(ledBlinkPulsesRemaining, 2u);
  EXPECT_EQ(g_fakePinState[LED_PIN], HIGH);

  wbFakeAdvanceMillis(LED_GOOD_FIX_BLINK_ON_MS);
  updateBlink(millis());
  EXPECT_TRUE(ledActive);
  EXPECT_FALSE(ledBlinkOnPhase);
  EXPECT_EQ(ledBlinkPulsesRemaining, 1u);
  EXPECT_EQ(g_fakePinState[LED_PIN], LOW);

  wbFakeAdvanceMillis(LED_GOOD_FIX_BLINK_OFF_MS);
  updateBlink(millis());
  EXPECT_TRUE(ledActive);
  EXPECT_TRUE(ledBlinkOnPhase);
  EXPECT_EQ(ledBlinkPulsesRemaining, 1u);
  EXPECT_EQ(g_fakePinState[LED_PIN], HIGH);

  wbFakeAdvanceMillis(LED_GOOD_FIX_BLINK_ON_MS);
  updateBlink(millis());
  EXPECT_FALSE(ledActive);
  EXPECT_FALSE(ledBlinkOnPhase);
  EXPECT_EQ(ledBlinkPulsesRemaining, 0u);
  EXPECT_EQ(g_fakePinState[LED_PIN], LOW);
}

// Full flight arc: prelaunch -> ascent -> descent -> landed, driving the bulk of
// loop()'s branches (baseline, cutdown arm, flight-state transitions, wind
// profiling, landing detection, prediction, and the full CSV row emit).
TEST_F(SetupLoopTest, FullFlightSimulationReachesLanded) {
  setBmeReading(15.0F, 50.0F, 101325.0F);
  wbSetup();

  unsigned long t = 10000;
  double lat = 45.0;
  double lon = -93.0;

  // Phase 1: build the GPS altitude baseline on the ground (~100 m).
  for (int i = 0; i < 5; i++) {
    wbFakeSetMillis(t);
    setGpsFix(lat, lon, 100.0F, true);
    wbLoop();
    t += 5000;
  }
  EXPECT_TRUE(launchGPSAltitudeReady);

  // Phase 2: ascent. Airborne altitude climbs well past confirm thresholds.
  float alt = 500.0F;
  for (int i = 0; i < 6; i++) {
    wbFakeSetMillis(t);
    lat += 0.01;  // drift so wind profiling and launch coords engage
    setGpsFix(lat, lon, alt, true);
    wbLoop();
    t += 5000;
    alt += 400.0F;
  }
  EXPECT_EQ(flightState, FLIGHT_ASCENT);
  EXPECT_EQ(cutdownState, CUTDOWN_ARMED);
  EXPECT_FALSE(std::isnan(launchLat));

  // Phase 3: rapid descent (drop > 2 m/s) to trigger burst/descent detection.
  float descAlt = alt;
  for (int i = 0; i < 4; i++) {
    wbFakeSetMillis(t);
    descAlt -= 300.0F;
    setGpsFix(lat, lon, descAlt, true);
    wbLoop();
    t += 5000;
  }
  EXPECT_EQ(flightState, FLIGHT_DESCENT);
  EXPECT_TRUE(burstDetected);
  EXPECT_TRUE(landingArmed);

  // Phase 4: hold a stable position long enough for landing detection.
  for (int i = 0; i < LANDING_CHECK_COUNT + 3; i++) {
    wbFakeSetMillis(t);
    setGpsFix(45.5, -93.0, 200.0F, true);
    wbLoop();
    t += 5000;
  }
  EXPECT_EQ(flightState, FLIGHT_LANDED);
  EXPECT_TRUE(landingDetected);
  EXPECT_FALSE(std::isnan(endLat));
}

TEST_F(SetupLoopTest, LoopWithoutBmeUsesGpsAltitudeOnly) {
  bme.wbBeginResult = false;  // no barometric sensor
  wbSetup();
  wbFakeSetMillis(10000);
  // Build baseline then climb using GPS altitude only.
  for (int i = 0; i < 5; i++) {
    wbFakeSetMillis(10000 + i * 5000);
    setGpsFix(45.0, -93.0, 100.0F, true);
    wbLoop();
  }
  EXPECT_TRUE(launchGPSAltitudeReady);
  EXPECT_FALSE(bmeAvailable);
}

}  // namespace
