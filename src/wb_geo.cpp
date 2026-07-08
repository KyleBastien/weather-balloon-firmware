#include "wb_geo.h"

#include "wb_state.h"

// === Utility: Haversine distance (meters) ===
double haversine(double lat1, double lon1, double lat2, double lon2) {
  const double R = EARTH_RADIUS;
  double dLat = radians(lat2 - lat1);
  double dLon = radians(lon2 - lon1);
  double a = sin(dLat / 2) * sin(dLat / 2) +
             cos(radians(lat1)) * cos(radians(lat2)) *
             sin(dLon / 2) * sin(dLon / 2);
  double c = 2 * atan2(sqrt(a), sqrt(1 - a));
  return R * c;
}

// === Utility: Bearing (degrees from North) ===
double calculateBearing(double lat1, double lon1, double lat2, double lon2) {
  double dLon = radians(lon2 - lon1);
  lat1 = radians(lat1);
  lat2 = radians(lat2);

  double y = sin(dLon) * cos(lat2);
  double x = cos(lat1) * sin(lat2) - sin(lat1) * cos(lat2) * cos(dLon);
  double brng = atan2(y, x);
  brng = degrees(brng);
  return fmod((brng + 360.0), 360.0); // normalize to 0-360
}

// === Utility: Destination point given distance and bearing ===
void destinationPoint(double lat1, double lon1, double bearing, double distance, double &lat2, double &lon2) {
  double brngRad = radians(bearing);
  double phi1 = radians(lat1);
  double lambda1 = radians(lon1);
  double delta = distance / EARTH_RADIUS;

  double phi2 = asin(sin(phi1) * cos(delta) + cos(phi1) * sin(delta) * cos(brngRad));
  double lambda2 = lambda1 + atan2(sin(brngRad) * sin(delta) * cos(phi1),
                                    cos(delta) - sin(phi1) * sin(phi2));

  lat2 = degrees(phi2);
  lon2 = degrees(lambda2);
}
