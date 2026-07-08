#include <gtest/gtest.h>
#include <cmath>

#include "fakes/fake_state.h"
#include "wb_gps.h"
#include "wb_state.h"

namespace {

class GpsFreshnessTest : public ::testing::Test {
 protected:
  void SetUp() override { wbResetAll(); }
};

TEST_F(GpsFreshnessTest, LocationFreshnessRespectsValidityAndAge) {
  gps.location.valid = true;
  gps.location.ageMs = GPS_FRESHNESS_MS;
  EXPECT_TRUE(hasFreshLocation());

  gps.location.ageMs = GPS_FRESHNESS_MS + 1;
  EXPECT_FALSE(hasFreshLocation());

  gps.location.ageMs = 0;
  gps.location.valid = false;
  EXPECT_FALSE(hasFreshLocation());
}

TEST_F(GpsFreshnessTest, AltitudeSpeedCourseSatellitesFreshness) {
  gps.altitude.valid = true; gps.altitude.ageMs = 100;
  gps.speed.valid = true;    gps.speed.ageMs = 100;
  gps.course.valid = true;   gps.course.ageMs = 100;
  gps.satellites.valid = true; gps.satellites.ageMs = 100;
  EXPECT_TRUE(hasFreshAltitude());
  EXPECT_TRUE(hasFreshSpeed());
  EXPECT_TRUE(hasFreshCourse());
  EXPECT_TRUE(hasFreshSatellites());

  gps.speed.ageMs = GPS_FRESHNESS_MS + 1;
  EXPECT_FALSE(hasFreshSpeed());
}

TEST_F(GpsFreshnessTest, TimeFreshnessRequiresBothDateAndTime) {
  gps.date.valid = true; gps.date.ageMs = 100;
  gps.time.valid = true; gps.time.ageMs = 100;
  EXPECT_TRUE(hasFreshTime());

  gps.time.valid = false;
  EXPECT_FALSE(hasFreshTime());

  gps.time.valid = true;
  gps.date.ageMs = GPS_FRESHNESS_MS + 1;
  EXPECT_FALSE(hasFreshTime());
}

TEST_F(GpsFreshnessTest, CustomFieldFreshness) {
  gpsHdopGpgga.valid = true;
  gpsHdopGpgga.ageMs = 100;
  EXPECT_TRUE(hasFreshCustom(gpsHdopGpgga));
  gpsHdopGpgga.ageMs = GPS_FRESHNESS_MS + 1;
  EXPECT_FALSE(hasFreshCustom(gpsHdopGpgga));
}

TEST_F(GpsFreshnessTest, ReadCustomIntPrefersFresherField) {
  gpsFixQualityGpgga.valid = true; gpsFixQualityGpgga.ageMs = 200; gpsFixQualityGpgga.val = "1";
  gpsFixQualityGngga.valid = true; gpsFixQualityGngga.ageMs = 100; gpsFixQualityGngga.val = "2";
  int value = -1;
  unsigned long age = 0;
  ASSERT_TRUE(readFreshCustomInt(gpsFixQualityGpgga, gpsFixQualityGngga, value, age));
  EXPECT_EQ(value, 2);   // secondary is fresher (lower age)
  EXPECT_EQ(age, 100u);
}

TEST_F(GpsFreshnessTest, ReadCustomIntFailsWhenBothStale) {
  int value = 7;
  unsigned long age = 99;
  EXPECT_FALSE(readFreshCustomInt(gpsFixQualityGpgga, gpsFixQualityGngga, value, age));
  EXPECT_EQ(value, 0);
  EXPECT_EQ(age, 0u);
}

TEST_F(GpsFreshnessTest, ReadCustomFloatParsesPrimary) {
  gpsHdopGpgga.valid = true; gpsHdopGpgga.ageMs = 50; gpsHdopGpgga.val = "2.5";
  float value = -1.0F;
  unsigned long age = 0;
  ASSERT_TRUE(readFreshCustomFloat(gpsHdopGpgga, gpsHdopGngga, value, age));
  EXPECT_NEAR(value, 2.5F, 1e-4);
  EXPECT_EQ(age, 50u);
}

TEST_F(GpsFreshnessTest, ReadCustomFloatFailsWhenStale) {
  float value = 9.0F;
  unsigned long age = 5;
  EXPECT_FALSE(readFreshCustomFloat(gpsHdopGpgga, gpsHdopGngga, value, age));
  EXPECT_TRUE(std::isnan(value));
}

TEST_F(GpsFreshnessTest, QualityNoFixWhenLocationStale) {
  EXPECT_STREQ(gpsQualityToString(false, false, 0, false, 0, false, NAN), "NO_FIX");
}

TEST_F(GpsFreshnessTest, QualityNoFixWhenFixQualityZero) {
  EXPECT_STREQ(gpsQualityToString(true, true, 0, true, 8, true, 1.0F), "NO_FIX");
}

TEST_F(GpsFreshnessTest, QualityUnverifiedWhenZeroSats) {
  EXPECT_STREQ(gpsQualityToString(true, false, 0, true, 0, false, NAN), "UNVERIFIED");
}

TEST_F(GpsFreshnessTest, QualityDegradedByLowSats) {
  EXPECT_STREQ(gpsQualityToString(true, false, 0, true, 3, false, NAN), "DEGRADED");
}

TEST_F(GpsFreshnessTest, QualityDegradedByHighHdop) {
  EXPECT_STREQ(gpsQualityToString(true, false, 0, true, 8, true, 6.0F), "DEGRADED");
}

TEST_F(GpsFreshnessTest, QualityGoodFix) {
  EXPECT_STREQ(gpsQualityToString(true, true, 1, true, 8, true, 1.0F), "GOOD_FIX");
}

TEST_F(GpsFreshnessTest, QualityOkFixBySats) {
  EXPECT_STREQ(gpsQualityToString(true, false, 0, true, 5, false, NAN), "OK_FIX");
}

TEST_F(GpsFreshnessTest, QualityOkFixByFixQuality) {
  EXPECT_STREQ(gpsQualityToString(true, true, 1, false, 0, false, NAN), "OK_FIX");
}

TEST_F(GpsFreshnessTest, QualityUnverifiedFallthrough) {
  EXPECT_STREQ(gpsQualityToString(true, false, 0, false, 0, false, NAN), "UNVERIFIED");
}

}  // namespace
