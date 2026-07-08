#include <gtest/gtest.h>
#include <cmath>

#include "fakes/fake_state.h"
#include "wb_geo.h"
#include "wb_state.h"

namespace {

class GeoMathTest : public ::testing::Test {
 protected:
  void SetUp() override { wbResetAll(); }
};

// Reference values computed independently (great-circle, R = 6371000 m).
TEST_F(GeoMathTest, HaversineZeroForSamePoint) {
  EXPECT_NEAR(haversine(45.0, -93.0, 45.0, -93.0), 0.0, 1e-6);
}

TEST_F(GeoMathTest, HaversineOneDegreeLatitude) {
  // 1 degree of latitude ~= 111194.9 m on a sphere of radius 6371 km.
  double d = haversine(0.0, 0.0, 1.0, 0.0);
  EXPECT_NEAR(d, 111194.9, 5.0);
}

TEST_F(GeoMathTest, HaversineKnownCityPair) {
  // Minneapolis (44.98, -93.27) to Chicago (41.88, -87.63) ~= 570 km.
  double d = haversine(44.98, -93.27, 41.88, -87.63);
  EXPECT_NEAR(d, 570000.0, 15000.0);
}

TEST_F(GeoMathTest, BearingDueNorth) {
  EXPECT_NEAR(calculateBearing(0.0, 0.0, 1.0, 0.0), 0.0, 1e-6);
}

TEST_F(GeoMathTest, BearingDueEast) {
  EXPECT_NEAR(calculateBearing(0.0, 0.0, 0.0, 1.0), 90.0, 1e-6);
}

TEST_F(GeoMathTest, BearingDueWestNormalizedTo360) {
  double b = calculateBearing(0.0, 0.0, 0.0, -1.0);
  EXPECT_NEAR(b, 270.0, 1e-6);
  EXPECT_GE(b, 0.0);
  EXPECT_LT(b, 360.0);
}

TEST_F(GeoMathTest, DestinationPointNorth) {
  double lat2 = 0, lon2 = 0;
  destinationPoint(0.0, 0.0, 0.0, 111194.9, lat2, lon2);
  EXPECT_NEAR(lat2, 1.0, 1e-3);
  EXPECT_NEAR(lon2, 0.0, 1e-6);
}

TEST_F(GeoMathTest, DestinationPointEast) {
  double lat2 = 0, lon2 = 0;
  destinationPoint(0.0, 0.0, 90.0, 111194.9, lat2, lon2);
  EXPECT_NEAR(lat2, 0.0, 1e-3);
  EXPECT_NEAR(lon2, 1.0, 1e-3);
}

TEST_F(GeoMathTest, DestinationRoundTripWithHaversine) {
  // Projecting a known distance and bearing then measuring back should match.
  double lat2 = 0, lon2 = 0;
  destinationPoint(40.0, -105.0, 45.0, 25000.0, lat2, lon2);
  double back = haversine(40.0, -105.0, lat2, lon2);
  EXPECT_NEAR(back, 25000.0, 5.0);
}

}  // namespace
