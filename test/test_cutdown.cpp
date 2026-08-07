#include <gtest/gtest.h>
#include <cmath>

#include "Arduino.h"
#include "fakes/fake_state.h"
#include "wb_cutdown.h"
#include "wb_state.h"

namespace {

class CutdownTest : public ::testing::Test {
 protected:
  void SetUp() override { wbResetAll(); }
};

TEST_F(CutdownTest, HasTriggeredReflectsState) {
  EXPECT_FALSE(cutdownHasTriggered());
  cutdownState = CUTDOWN_ARMED;
  EXPECT_FALSE(cutdownHasTriggered());
  cutdownState = CUTDOWN_FIRED;
  EXPECT_TRUE(cutdownHasTriggered());
  cutdownState = CUTDOWN_COMPLETE;
  EXPECT_TRUE(cutdownHasTriggered());
}

TEST_F(CutdownTest, TriggerAndTimeoutConstantsMatchRequestedValues) {
  EXPECT_FLOAT_EQ(CUTDOWN_TRIGGER_ALTITUDE_M, 30480.0F);
  EXPECT_EQ(CUTDOWN_FALLBACK_MS, 8100000UL);
}

TEST_F(CutdownTest, SetRelayStateDrivesPinAndFlag) {
  setRelayState(true);
  EXPECT_EQ(g_fakePinState[RELAY_PIN], RELAY_ACTIVE_STATE);
  EXPECT_TRUE(relayEnergized);

  setRelayState(false);
  EXPECT_EQ(g_fakePinState[RELAY_PIN], RELAY_INACTIVE_STATE);
  EXPECT_FALSE(relayEnergized);
}

TEST_F(CutdownTest, MockCutdownAltitudeRampAndClamp) {
  EXPECT_NEAR(getMockCutdownAltitude(0), 0.0F, 1e-3);
  EXPECT_FLOAT_EQ(getMockCutdownAltitude(CUTDOWN_MOCK_TRIGGER_DELAY_MS),
                  CUTDOWN_TRIGGER_ALTITUDE_M);
  EXPECT_FLOAT_EQ(getMockCutdownAltitude(CUTDOWN_MOCK_TRIGGER_DELAY_MS + 5000),
                  CUTDOWN_TRIGGER_ALTITUDE_M);
  float mid = getMockCutdownAltitude(CUTDOWN_MOCK_TRIGGER_DELAY_MS / 2);
  EXPECT_GT(mid, 0.0F);
  EXPECT_LT(mid, CUTDOWN_TRIGGER_ALTITUDE_M);
}

TEST_F(CutdownTest, BaselineReadyAfterStableSamples) {
  const float samples[] = {100.0F, 101.0F, 99.0F, 100.0F, 100.0F};
  for (float s : samples) {
    updateLaunchGPSAltitudeBaseline(true, true, s);
  }
  EXPECT_TRUE(launchGPSAltitudeReady);
  EXPECT_NEAR(launchGPSAltitude, 100.0F, 1.0F);
}

TEST_F(CutdownTest, BaselineRejectsUnstableSamples) {
  const float samples[] = {100.0F, 100.0F, 100.0F, 100.0F, 300.0F};
  for (float s : samples) {
    updateLaunchGPSAltitudeBaseline(true, true, s);
  }
  EXPECT_FALSE(launchGPSAltitudeReady);
}

TEST_F(CutdownTest, BaselineIgnoresStaleOrNonUpdatedSamples) {
  updateLaunchGPSAltitudeBaseline(false, true, 100.0F);
  updateLaunchGPSAltitudeBaseline(true, false, 100.0F);
  EXPECT_EQ(launchGPSAltitudeSampleCount, 0);
}

TEST_F(CutdownTest, BuildInputComputesAirborneAltitude) {
  launchGPSAltitudeReady = true;
  launchGPSAltitude = 100.0F;
  CutdownInput in = buildCutdownInput(1000, true, true, 350.0F);
  EXPECT_FLOAT_EQ(in.decisionAltitude, 350.0F);
  EXPECT_FLOAT_EQ(in.airborneAltitude, 250.0F);
  EXPECT_TRUE(in.altitudeFresh);
}

TEST_F(CutdownTest, BuildInputAirborneNanWhenBaselineNotReady) {
  CutdownInput in = buildCutdownInput(1000, true, true, 350.0F);
  EXPECT_TRUE(std::isnan(in.airborneAltitude));
}

TEST_F(CutdownTest, ArmOnlyFromIdle) {
  armCutdown(1000);
  EXPECT_EQ(cutdownState, CUTDOWN_ARMED);
  EXPECT_EQ(cutdownArmedAt, 1000u);

  armCutdown(2000);  // no-op: already armed
  EXPECT_EQ(cutdownArmedAt, 1000u);
}

TEST_F(CutdownTest, FireSetsStateRelayAndLandingArm) {
  fireCutdown(5000, CUTDOWN_REASON_ALTITUDE, CUTDOWN_TRIGGER_ALTITUDE_M);
  EXPECT_EQ(cutdownState, CUTDOWN_FIRED);
  EXPECT_EQ(cutdownTriggerReason, CUTDOWN_REASON_ALTITUDE);
  EXPECT_EQ(cutdownTriggeredAt, 5000u);
  EXPECT_FLOAT_EQ(cutdownTriggerAltitude, CUTDOWN_TRIGGER_ALTITUDE_M);
  EXPECT_TRUE(relayEnergized);
  EXPECT_TRUE(landingArmed);
}

TEST_F(CutdownTest, FireIgnoredWhenAlreadyFired) {
  fireCutdown(5000, CUTDOWN_REASON_ALTITUDE, CUTDOWN_TRIGGER_ALTITUDE_M);
  fireCutdown(6000, CUTDOWN_REASON_TIMEOUT, 10.0F);
  EXPECT_EQ(cutdownTriggerReason, CUTDOWN_REASON_ALTITUDE);
  EXPECT_EQ(cutdownTriggeredAt, 5000u);
}

TEST_F(CutdownTest, CompleteOnlyFromFired) {
  completeCutdown(5000);  // no-op from idle
  EXPECT_EQ(cutdownState, CUTDOWN_IDLE);

  fireCutdown(5000, CUTDOWN_REASON_ALTITUDE, CUTDOWN_TRIGGER_ALTITUDE_M);
  completeCutdown(6000);
  EXPECT_EQ(cutdownState, CUTDOWN_COMPLETE);
  EXPECT_FALSE(relayEnergized);
}

TEST_F(CutdownTest, ControllerFiresOnAltitudeThreshold) {
  CutdownInput in = {true, true, CUTDOWN_TRIGGER_ALTITUDE_M + 10.0F, NAN};
  updateCutdownController(1000, in);
  EXPECT_EQ(cutdownState, CUTDOWN_FIRED);
  EXPECT_EQ(cutdownTriggerReason, CUTDOWN_REASON_ALTITUDE);
}

TEST_F(CutdownTest, ControllerArmsAfterAirborneConfirmCount) {
  CutdownInput in = {true, true, NAN, 300.0F};
  for (int i = 0; i < CUTDOWN_AIRBORNE_CONFIRM_COUNT - 1; i++) {
    updateCutdownController(1000 + i, in);
    EXPECT_EQ(cutdownState, CUTDOWN_IDLE);
  }
  updateCutdownController(2000, in);
  EXPECT_EQ(cutdownState, CUTDOWN_ARMED);
}

TEST_F(CutdownTest, ControllerResetsAirborneCounterBelowThreshold) {
  CutdownInput high = {true, true, NAN, 300.0F};
  CutdownInput low = {true, true, NAN, 10.0F};
  updateCutdownController(1000, high);
  EXPECT_EQ(cutdownAirborneSamples, 1);
  updateCutdownController(1001, low);
  EXPECT_EQ(cutdownAirborneSamples, 0);
}

TEST_F(CutdownTest, ControllerFiresOnFallbackTimeout) {
  armCutdown(1000);
  CutdownInput in = {true, false, NAN, NAN};
  updateCutdownController(1000 + CUTDOWN_FALLBACK_MS, in);
  EXPECT_EQ(cutdownState, CUTDOWN_FIRED);
  EXPECT_EQ(cutdownTriggerReason, CUTDOWN_REASON_TIMEOUT);
}

TEST_F(CutdownTest, ControllerCompletesAfterRelayWindow) {
  fireCutdown(5000, CUTDOWN_REASON_ALTITUDE, CUTDOWN_TRIGGER_ALTITUDE_M);
  CutdownInput in = {true, false, NAN, NAN};
  updateCutdownController(5000 + CUTDOWN_RELAY_ON_MS, in);
  EXPECT_EQ(cutdownState, CUTDOWN_COMPLETE);
  EXPECT_FALSE(relayEnergized);
}

TEST_F(CutdownTest, ControllerNoOpWhenComplete) {
  cutdownState = CUTDOWN_COMPLETE;
  CutdownInput in = {true, true, CUTDOWN_TRIGGER_ALTITUDE_M + 100.0F, 500.0F};
  updateCutdownController(9999, in);
  EXPECT_EQ(cutdownState, CUTDOWN_COMPLETE);
}

}  // namespace
