#ifndef WB_CUTDOWN_H
#define WB_CUTDOWN_H

#include "wb_state.h"

// Cutdown controller: airborne baseline detection, arming, firing the relay,
// and the altitude/timeout trigger state machine.

bool cutdownHasTriggered();
void setRelayState(bool enabled);
float getMockCutdownAltitude(unsigned long nowMillis);
void updateLaunchGPSAltitudeBaseline(bool altitudeFresh, bool altitudeUpdated, float gpsAltitude);
CutdownInput buildCutdownInput(unsigned long nowMillis, bool altitudeFresh, bool altitudeUpdated, float gpsAltitude);
void armCutdown(unsigned long nowMillis);
void fireCutdown(unsigned long nowMillis, CutdownTriggerReason reason, float decisionAltitude);
void completeCutdown(unsigned long nowMillis);
void updateCutdownController(unsigned long nowMillis, const CutdownInput& input);

#endif // WB_CUTDOWN_H
