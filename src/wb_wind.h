#ifndef WB_WIND_H
#define WB_WIND_H

#include "wb_state.h"

// Ascent wind-layer profiling and wind-drift-based recovery prediction.

int altitudeToWindLayerIndex(float altitudeMeters);
void resetAscentWindSampling();
void addWindLayerSample(float altitudeMeters, float northMps, float eastMps);
bool resolveWindLayerVector(int layerIndex,
                            float fallbackNorthMps,
                            float fallbackEastMps,
                            bool fallbackValid,
                            float& northMps,
                            float& eastMps);
void accumulateWindDrift(float startAltitudeMeters,
                         float endAltitudeMeters,
                         float verticalRateMps,
                         float fallbackNorthMps,
                         float fallbackEastMps,
                         bool fallbackValid,
                         float& northDriftMeters,
                         float& eastDriftMeters);
void updateAscentWindProfile(unsigned long nowMillis,
                             float flightAltitude,
                             bool locationFresh,
                             double lat,
                             double lon);
bool predictRecoveryLocation(double lat,
                             double lon,
                             float flightAltitude,
                             float ascentRate,
                             float fallbackSpeedMps,
                             double fallbackBearingDeg,
                             double& predictedLat,
                             double& predictedLon,
                             const char*& predictionMode);

#endif // WB_WIND_H
