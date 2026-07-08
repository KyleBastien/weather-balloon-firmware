#include "wb_flight.h"

#include "wb_cutdown.h"
#include "wb_logging.h"
#include "wb_wind.h"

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
