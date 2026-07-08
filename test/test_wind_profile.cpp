#include <gtest/gtest.h>
#include <cmath>

#include "fakes/fake_state.h"
#include "wb_wind.h"
#include "wb_state.h"

namespace {

class WindProfileTest : public ::testing::Test {
 protected:
  void SetUp() override { wbResetAll(); }
};

TEST_F(WindProfileTest, LayerIndexClampsAndBuckets) {
  EXPECT_EQ(altitudeToWindLayerIndex(NAN), 0);
  EXPECT_EQ(altitudeToWindLayerIndex(-50.0F), 0);
  EXPECT_EQ(altitudeToWindLayerIndex(0.0F), 0);
  EXPECT_EQ(altitudeToWindLayerIndex(500.0F), 0);
  EXPECT_EQ(altitudeToWindLayerIndex(1500.0F), 1);
  EXPECT_EQ(altitudeToWindLayerIndex(1.0e9F), WIND_LAYER_COUNT - 1);
}

TEST_F(WindProfileTest, AddSampleThenResolveSameLayer) {
  addWindLayerSample(1500.0F, 10.0F, 5.0F);
  addWindLayerSample(1500.0F, 20.0F, 15.0F);
  float north = 0, east = 0;
  ASSERT_TRUE(resolveWindLayerVector(1, 0.0F, 0.0F, false, north, east));
  EXPECT_NEAR(north, 15.0F, 1e-4);  // (10 + 20) / 2
  EXPECT_NEAR(east, 10.0F, 1e-4);   // (5 + 15) / 2
}

TEST_F(WindProfileTest, ResolveEmptyLayerWithoutFallbackFails) {
  float north = 0, east = 0;
  EXPECT_FALSE(resolveWindLayerVector(3, 0.0F, 0.0F, false, north, east));
}

TEST_F(WindProfileTest, ResolveEmptyLayerUsesFallback) {
  float north = 0, east = 0;
  ASSERT_TRUE(resolveWindLayerVector(3, 7.0F, -2.0F, true, north, east));
  EXPECT_NEAR(north, 7.0F, 1e-4);
  EXPECT_NEAR(east, -2.0F, 1e-4);
}

TEST_F(WindProfileTest, ResolveFallsBackToNeighborLayer) {
  addWindLayerSample(5500.0F, 4.0F, 3.0F);  // layer 5
  float north = 0, east = 0;
  // Layer 3 empty; search should find nearest populated layer (5).
  ASSERT_TRUE(resolveWindLayerVector(3, 0.0F, 0.0F, false, north, east));
  EXPECT_NEAR(north, 4.0F, 1e-4);
  EXPECT_NEAR(east, 3.0F, 1e-4);
}

TEST_F(WindProfileTest, AccumulateDriftIgnoresNonPositiveRate) {
  float north = 0, east = 0;
  accumulateWindDrift(0.0F, 1000.0F, 0.0F, 2.0F, 0.0F, true, north, east);
  EXPECT_EQ(north, 0.0F);
  EXPECT_EQ(east, 0.0F);
}

TEST_F(WindProfileTest, AccumulateDriftIgnoresNanAltitude) {
  float north = 0, east = 0;
  accumulateWindDrift(NAN, 1000.0F, 5.0F, 2.0F, 0.0F, true, north, east);
  EXPECT_EQ(north, 0.0F);
}

TEST_F(WindProfileTest, AccumulateDriftWithFallbackWind) {
  float north = 0, east = 0;
  // 0 -> 1000 m at 5 m/s = 200 s in layer 0; wind 2 m/s north => 400 m drift.
  accumulateWindDrift(0.0F, 1000.0F, 5.0F, 2.0F, 0.0F, true, north, east);
  EXPECT_NEAR(north, 400.0F, 1e-2);
  EXPECT_NEAR(east, 0.0F, 1e-4);
}

TEST_F(WindProfileTest, UpdateAscentWindProfileSeedsThenSamples) {
  flightState = FLIGHT_ASCENT;
  // First call seeds the reference point, no sample recorded yet.
  updateAscentWindProfile(1000, 500.0F, true, 45.0, -93.0);
  int populated = 0;
  for (int i = 0; i < WIND_LAYER_COUNT; i++) {
    if (ascentWindLayers[i].sampleCount > 0) populated++;
  }
  EXPECT_EQ(populated, 0);

  // Second call: moved position + time advance records a sample.
  updateAscentWindProfile(2000, 1500.0F, true, 45.01, -93.0);
  populated = 0;
  for (int i = 0; i < WIND_LAYER_COUNT; i++) {
    if (ascentWindLayers[i].sampleCount > 0) populated++;
  }
  EXPECT_EQ(populated, 1);
}

TEST_F(WindProfileTest, UpdateAscentWindProfileResetsWhenNotAscent) {
  lastAscentWindLat = 45.0;
  lastAscentWindAt = 1234;
  flightState = FLIGHT_DESCENT;
  updateAscentWindProfile(2000, 1500.0F, true, 45.0, -93.0);
  EXPECT_TRUE(std::isnan(lastAscentWindLat));
  EXPECT_EQ(lastAscentWindAt, 0u);
}

TEST_F(WindProfileTest, PredictReturnsFalseForNanPosition) {
  double pLat = 0, pLon = 0;
  const char* mode = "x";
  EXPECT_FALSE(predictRecoveryLocation(NAN, NAN, 1000.0F, 3.0F, 5.0F, 90.0,
                                       pLat, pLon, mode));
  EXPECT_STREQ(mode, "NA");
}

TEST_F(WindProfileTest, PredictLandedReturnsCurrentPosition) {
  flightState = FLIGHT_LANDED;
  double pLat = 0, pLon = 0;
  const char* mode = "x";
  ASSERT_TRUE(predictRecoveryLocation(44.0, -93.0, NAN, NAN, NAN, NAN,
                                      pLat, pLon, mode));
  EXPECT_DOUBLE_EQ(pLat, 44.0);
  EXPECT_DOUBLE_EQ(pLon, -93.0);
  EXPECT_STREQ(mode, "LANDED");
}

TEST_F(WindProfileTest, PredictAscentProfileProjectsDownrange) {
  flightState = FLIGHT_ASCENT;
  double pLat = 0, pLon = 0;
  const char* mode = "x";
  ASSERT_TRUE(predictRecoveryLocation(45.0, -93.0, 1000.0F, 4.0F, 8.0F, 90.0,
                                      pLat, pLon, mode));
  EXPECT_STREQ(mode, "ASCENT_PROFILE");
  EXPECT_FALSE(std::isnan(pLat));
  EXPECT_FALSE(std::isnan(pLon));
}

TEST_F(WindProfileTest, PredictDescentProfileMode) {
  flightState = FLIGHT_DESCENT;
  double pLat = 0, pLon = 0;
  const char* mode = "x";
  ASSERT_TRUE(predictRecoveryLocation(45.0, -93.0, 5000.0F, NAN, 6.0F, 45.0,
                                      pLat, pLon, mode));
  EXPECT_STREQ(mode, "DESCENT_PROFILE");
}

TEST_F(WindProfileTest, PredictPrelaunchReturnsFalse) {
  flightState = FLIGHT_PRELAUNCH;
  double pLat = 0, pLon = 0;
  const char* mode = "x";
  EXPECT_FALSE(predictRecoveryLocation(45.0, -93.0, 50.0F, 0.0F, 5.0F, 90.0,
                                       pLat, pLon, mode));
}

}  // namespace
