#ifndef WB_FLIGHT_H
#define WB_FLIGHT_H

#include "wb_state.h"

// Flight-state selection, vertical-rate estimation, and state transitions.

float selectFlightAltitude(float gpsAirborneAltitude,
                           bool baroAltitudeReliable,
                           float baroAltitude,
                           FlightAltitudeSource& altitudeSource);
float computeFlightVerticalRate(unsigned long nowMillis,
                                float flightAltitude,
                                FlightAltitudeSource altitudeSource);
void setFlightState(FlightState newState,
                    unsigned long nowMillis,
                    float flightAltitude,
                    float temperature);

#endif // WB_FLIGHT_H
