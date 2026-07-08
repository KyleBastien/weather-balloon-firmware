#include "wb_wind.h"

#include "wb_geo.h"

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
