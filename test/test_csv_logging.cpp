#include <gtest/gtest.h>
#include <cmath>
#include <string>

#include "Arduino.h"
#include "fakes/fake_state.h"
#include "wb_logging.h"
#include "wb_state.h"

namespace {

class CsvLoggingTest : public ::testing::Test {
 protected:
  void SetUp() override {
    wbResetAll();
    openLog.wbClear();
  }
  std::string out() { return openLog.tx; }
};

TEST_F(CsvLoggingTest, FlightStateStrings) {
  EXPECT_STREQ(flightStateToString(FLIGHT_PRELAUNCH), "PRELAUNCH");
  EXPECT_STREQ(flightStateToString(FLIGHT_ASCENT), "ASCENT");
  EXPECT_STREQ(flightStateToString(FLIGHT_DESCENT), "DESCENT");
  EXPECT_STREQ(flightStateToString(FLIGHT_LANDED), "LANDED");
  EXPECT_STREQ(flightStateToString(static_cast<FlightState>(99)), "UNKNOWN");
}

TEST_F(CsvLoggingTest, AltitudeSourceStrings) {
  EXPECT_STREQ(flightAltitudeSourceToString(FLIGHT_ALTITUDE_NONE), "NONE");
  EXPECT_STREQ(flightAltitudeSourceToString(FLIGHT_ALTITUDE_BARO), "BARO");
  EXPECT_STREQ(flightAltitudeSourceToString(FLIGHT_ALTITUDE_GPS), "GPS");
  EXPECT_STREQ(flightAltitudeSourceToString(static_cast<FlightAltitudeSource>(99)), "UNKNOWN");
}

TEST_F(CsvLoggingTest, CutdownStateStrings) {
  EXPECT_STREQ(cutdownStateToString(CUTDOWN_IDLE), "IDLE");
  EXPECT_STREQ(cutdownStateToString(CUTDOWN_ARMED), "ARMED");
  EXPECT_STREQ(cutdownStateToString(CUTDOWN_FIRED), "FIRED");
  EXPECT_STREQ(cutdownStateToString(CUTDOWN_COMPLETE), "COMPLETE");
  EXPECT_STREQ(cutdownStateToString(static_cast<CutdownState>(99)), "UNKNOWN");
}

TEST_F(CsvLoggingTest, CutdownReasonStrings) {
  EXPECT_STREQ(cutdownReasonToString(CUTDOWN_REASON_ALTITUDE), "ALTITUDE");
  EXPECT_STREQ(cutdownReasonToString(CUTDOWN_REASON_TIMEOUT), "TIMEOUT");
  EXPECT_STREQ(cutdownReasonToString(CUTDOWN_REASON_MOCK), "MOCK");
  EXPECT_STREQ(cutdownReasonToString(CUTDOWN_REASON_NONE), "NA");
}

TEST_F(CsvLoggingTest, ModeRelayAndBoolStrings) {
  EXPECT_STREQ(cutdownModeToString(), "LIVE");  // mock mode disabled
  relayEnergized = true;
  EXPECT_STREQ(relayStateToString(), "ON");
  relayEnergized = false;
  EXPECT_STREQ(relayStateToString(), "OFF");
  EXPECT_STREQ(boolToYesNo(true), "YES");
  EXPECT_STREQ(boolToYesNo(false), "NO");
}

TEST_F(CsvLoggingTest, TextFieldWithSeparatorAndTerminator) {
  logCsvText("hello");
  EXPECT_EQ(out(), "hello,");
  openLog.wbClear();
  logCsvText("bye", true);
  EXPECT_EQ(out(), "bye\n");
}

TEST_F(CsvLoggingTest, RealFieldFormatsNanAndPrecision) {
  logCsvReal(NAN, 2);
  EXPECT_EQ(out(), "NA,");
  openLog.wbClear();
  logCsvReal(3.14159, 2);
  EXPECT_EQ(out(), "3.14,");
}

TEST_F(CsvLoggingTest, FloatAndDoubleDelegateToReal) {
  logCsvFloat(1.5F, 1);
  EXPECT_EQ(out(), "1.5,");
  openLog.wbClear();
  logCsvDouble(2.25, 2, true);
  EXPECT_EQ(out(), "2.25\n");
}

TEST_F(CsvLoggingTest, IntAndUnsignedLongFields) {
  logCsvInt(-42);
  EXPECT_EQ(out(), "-42,");
  openLog.wbClear();
  logCsvUnsignedLong(4000000000UL, true);
  EXPECT_EQ(out(), "4000000000\n");
}

TEST_F(CsvLoggingTest, OptionalIntValidAndInvalid) {
  logCsvOptionalInt(5, true);
  EXPECT_EQ(out(), "5,");
  openLog.wbClear();
  logCsvOptionalInt(5, false);
  EXPECT_EQ(out(), "NA,");
}

TEST_F(CsvLoggingTest, OptionalUnsignedLongValidAndInvalid) {
  logCsvOptionalUnsignedLong(123UL, true);
  EXPECT_EQ(out(), "123,");
  openLog.wbClear();
  logCsvOptionalUnsignedLong(123UL, false, true);
  EXPECT_EQ(out(), "NA\n");
}

TEST_F(CsvLoggingTest, WriteCsvLineAppendsNewline) {
  writeCsvLine("a,b,c");
  EXPECT_EQ(out(), "a,b,c\n");
}

TEST_F(CsvLoggingTest, EndFieldSeparatorVsTerminator) {
  endCsvField();
  EXPECT_EQ(out(), ",");
  openLog.wbClear();
  endCsvField(true);
  EXPECT_EQ(out(), "\n");
}

TEST_F(CsvLoggingTest, LogLineGoesToSerialNotOpenLog) {
  Serial.wbClear();
  logLine("EVENT");
  EXPECT_EQ(openLog.tx, "");         // events are serial-side only
  EXPECT_EQ(Serial.tx, "EVENT\n");
}

}  // namespace
