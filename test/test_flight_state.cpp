#include <gtest/gtest.h>
#include <cmath>

#include "fakes/fake_state.h"
#include "wb_flight.h"
#include "wb_state.h"

namespace {

class FlightStateTest : public ::testing::Test {
 protected:
  void SetUp() override { wbResetAll(); }
};

TEST_F(FlightStateTest, SelectPrefersGpsAltitude) {
  FlightAltitudeSource src = FLIGHT_ALTITUDE_NONE;
  float alt = selectFlightAltitude(1234.0F, true, 999.0F, src);
  EXPECT_FLOAT_EQ(alt, 1234.0F);
  EXPECT_EQ(src, FLIGHT_ALTITUDE_GPS);
}

TEST_F(FlightStateTest, SelectFallsBackToReliableBaro) {
  FlightAltitudeSource src = FLIGHT_ALTITUDE_NONE;
  float alt = selectFlightAltitude(NAN, true, 5000.0F, src);
  EXPECT_FLOAT_EQ(alt, 5000.0F);
  EXPECT_EQ(src, FLIGHT_ALTITUDE_BARO);
}

TEST_F(FlightStateTest, SelectNoneWhenNothingReliable) {
  FlightAltitudeSource src = FLIGHT_ALTITUDE_GPS;
  float alt = selectFlightAltitude(NAN, false, 5000.0F, src);
  EXPECT_TRUE(std::isnan(alt));
  EXPECT_EQ(src, FLIGHT_ALTITUDE_NONE);
}

TEST_F(FlightStateTest, VerticalRateSeedsThenComputes) {
  EXPECT_TRUE(std::isnan(
      computeFlightVerticalRate(1000, 100.0F, FLIGHT_ALTITUDE_GPS)));
  float rate = computeFlightVerticalRate(2000, 200.0F, FLIGHT_ALTITUDE_GPS);
  EXPECT_NEAR(rate, 100.0F, 1e-3);  // 100 m over 1 s
}

TEST_F(FlightStateTest, VerticalRateResetsOnNoneSource) {
  computeFlightVerticalRate(1000, 100.0F, FLIGHT_ALTITUDE_GPS);
  EXPECT_TRUE(std::isnan(
      computeFlightVerticalRate(2000, NAN, FLIGHT_ALTITUDE_NONE)));
  EXPECT_TRUE(std::isnan(lastFlightAltitude));
  EXPECT_EQ(lastFlightAltitudeTime, 0u);
}

TEST_F(FlightStateTest, VerticalRateReseedsOnSourceChange) {
  computeFlightVerticalRate(1000, 100.0F, FLIGHT_ALTITUDE_GPS);
  // Source flip re-seeds instead of computing a bogus rate.
  EXPECT_TRUE(std::isnan(
      computeFlightVerticalRate(2000, 500.0F, FLIGHT_ALTITUDE_BARO)));
}

TEST_F(FlightStateTest, VerticalRateNanOnZeroDelta) {
  computeFlightVerticalRate(1000, 100.0F, FLIGHT_ALTITUDE_GPS);
  EXPECT_TRUE(std::isnan(
      computeFlightVerticalRate(1000, 150.0F, FLIGHT_ALTITUDE_GPS)));
}

TEST_F(FlightStateTest, SetSameStateIsNoOp) {
  setFlightState(FLIGHT_PRELAUNCH, 1000, 10.0F, 20.0F);
  EXPECT_EQ(flightState, FLIGHT_PRELAUNCH);
  EXPECT_EQ(launchAtMs, 0u);
}

TEST_F(FlightStateTest, TransitionToAscentSetsLaunch) {
  setFlightState(FLIGHT_ASCENT, 1500, 120.0F, -10.0F);
  EXPECT_EQ(flightState, FLIGHT_ASCENT);
  EXPECT_EQ(launchAtMs, 1500u);
  EXPECT_FALSE(falling);
}

TEST_F(FlightStateTest, TransitionToDescentMarksBurst) {
  setFlightState(FLIGHT_ASCENT, 1500, 120.0F, -10.0F);
  setFlightState(FLIGHT_DESCENT, 9000, 30000.0F, -55.0F);
  EXPECT_EQ(flightState, FLIGHT_DESCENT);
  EXPECT_EQ(descentAtMs, 9000u);
  EXPECT_TRUE(falling);
  EXPECT_TRUE(burstDetected);
  EXPECT_FLOAT_EQ(burstTemp, -55.0F);
  EXPECT_TRUE(landingArmed);
}

TEST_F(FlightStateTest, DescentAfterCutdownDoesNotFlagBurst) {
  cutdownState = CUTDOWN_FIRED;  // cutdown already triggered
  setFlightState(FLIGHT_ASCENT, 1500, 120.0F, -10.0F);
  setFlightState(FLIGHT_DESCENT, 9000, 30000.0F, -55.0F);
  EXPECT_FALSE(burstDetected);
}

TEST_F(FlightStateTest, TransitionToLandedSetsFlags) {
  setFlightState(FLIGHT_ASCENT, 1500, 120.0F, -10.0F);
  setFlightState(FLIGHT_DESCENT, 9000, 30000.0F, -55.0F);
  setFlightState(FLIGHT_LANDED, 15000, 5.0F, -5.0F);
  EXPECT_EQ(flightState, FLIGHT_LANDED);
  EXPECT_EQ(landingAtMs, 15000u);
  EXPECT_TRUE(landingDetected);
}

}  // namespace
