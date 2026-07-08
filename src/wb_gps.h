#ifndef WB_GPS_H
#define WB_GPS_H

#include "wb_state.h"

// GPS freshness checks and fix-quality classification.

bool hasFreshLocation();
bool hasFreshAltitude();
bool hasFreshSpeed();
bool hasFreshCourse();
bool hasFreshTime();
bool hasFreshSatellites();
bool hasFreshCustom(TinyGPSCustom& field);
bool readFreshCustomInt(TinyGPSCustom& primary,
                        TinyGPSCustom& secondary,
                        int& value,
                        unsigned long& ageMs);
bool readFreshCustomFloat(TinyGPSCustom& primary,
                          TinyGPSCustom& secondary,
                          float& value,
                          unsigned long& ageMs);
const char* gpsQualityToString(bool locationFresh,
                               bool fixQualityFresh,
                               int fixQuality,
                               bool satellitesFresh,
                               int satellites,
                               bool hdopFresh,
                               float hdop);

#endif // WB_GPS_H
