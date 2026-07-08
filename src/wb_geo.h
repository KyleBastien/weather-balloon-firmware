#ifndef WB_GEO_H
#define WB_GEO_H

// Great-circle geometry helpers (pure functions).

double haversine(double lat1, double lon1, double lat2, double lon2);
double calculateBearing(double lat1, double lon1, double lat2, double lon2);
void destinationPoint(double lat1, double lon1, double bearing, double distance, double &lat2, double &lon2);

#endif // WB_GEO_H
