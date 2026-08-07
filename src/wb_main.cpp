#include <cstring>

#include "wb_main.h"

#include "wb_state.h"
#include "wb_geo.h"
#include "wb_gps.h"
#include "wb_logging.h"
#include "wb_wind.h"
#include "wb_cutdown.h"
#include "wb_flight.h"

void wbSetup() {
  // Drive the cutdown relay to its idle state first thing so the pin spends as
  // little time as possible floating during boot (avoids an accidental fire).
  pinMode(RELAY_PIN, OUTPUT);
  setRelayState(false);

  Serial.begin(115200);
  gpsSerial.begin(9600, SERIAL_8N1, GPS_RX, GPS_TX);
  openLog.begin(9600, SERIAL_8N1, LOG_RX, LOG_TX);

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  delay(2000); // Stabilization

  bmeAvailable = bme.begin(0x77);
  rtcAvailable = rtc.begin();
  bool gpsOK = false;

  char resetTime[20] = "UNKNOWN";
  if (rtcAvailable) {
    // Intentional: keep the RTC aligned to the firmware build timestamp on boot
    // until fresh GPS time is available later in the flight.
    rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
    DateTime now = rtc.now();
    snprintf(resetTime, sizeof(resetTime), "%04d-%02d-%02d %02d:%02d:%02d",
             now.year(), now.month(), now.day(),
             now.hour(), now.minute(), now.second());
  }

  // GPS warm-up check
  unsigned long start = millis();
  while (millis() - start < GPS_WARMUP_MS) {
    while (gpsSerial.available()) {
      if (gps.encode(gpsSerial.read())) {
        gpsOK = true;
      }
    }
    delay(10);
  }

  logLine("BEGIN NEW RUN");
  logLine("RESET," + String(resetTime));
  logLine("SELFTEST," + String(bmeAvailable ? "OK BME280" : "FAIL BME280") + "," +
          String(rtcAvailable ? "OK RTC" : "FAIL RTC") + "," +
          String(gpsOK ? "OK GPS" : "FAIL GPS"));
  logLine("CUTDOWN_CONFIG,MODE=" + String(cutdownModeToString()) +
          ",RELAY_PIN=" + String(RELAY_PIN) +
          ",TRIGGER_ALT_M=" + String(CUTDOWN_TRIGGER_ALTITUDE_M, 2) +
          ",FALLBACK_MS=" + String(CUTDOWN_FALLBACK_MS) +
          ",AIRBORNE_ALT_M=" + String(CUTDOWN_AIRBORNE_ALTITUDE_M, 2) +
          ",AIRBORNE_SAMPLES=" + String(CUTDOWN_AIRBORNE_CONFIRM_COUNT) +
          ",BASELINE_SAMPLES=" + String(CUTDOWN_BASELINE_SAMPLE_COUNT) +
          ",BASELINE_SPAN_M=" + String(CUTDOWN_BASELINE_STABILITY_M, 2) +
          ",RELAY_ON_MS=" + String(CUTDOWN_RELAY_ON_MS));

  // CSV Header
  writeCsvLine("Timestamp,Temp (C),Humidity (%),Pressure (hPa),Baro Alt (m),Lat,Lon,GPS Alt (m),EndLat,EndLon,Bearing (deg),Distance (m),PathDist (m),PredLandingLat,PredLandingLon,Ascent Rate (m/s),Max Ascent (m/s),Speed (m/s),Max Speed (m/s),Max Alt (m),Burst Detected,Falling,Landing Detected,Temp at Burst,TimeSrc,Fix,Sats,CutdownMode,CutdownDecisionAlt (m),CutdownState,RelayState,CutdownReason,CutdownArmedMs,CutdownTriggerMs,CutdownTriggerAlt (m),Sample,UptimeMs,FlightState,FlightAltSrc,FlightAlt (m),PredictionMode,BootLat,BootLon,LaunchLat,LaunchLon,LaunchMs,DescentMs,LandingMs,BaroOutOfRangeMs,GgaFixQuality,FixQualityAgeMs,HDOP,LocationFresh,AltitudeFresh,SpeedFresh,CourseFresh,TimeFresh,SatsFresh,HdopFresh,PressureValid,BaroReliable,LocationAgeMs,AltitudeAgeMs,SpeedAgeMs,CourseAgeMs,TimeAgeMs,SatsAgeMs,HdopAgeMs");
  logLine("FLIGHT_STATE," + String(flightStateToString(flightState)) + ",0,NA");

  // Initialize position history
  resetPositionHistory();
}

void wbLoop() {
  // Feed GPS parser
  while (gpsSerial.available()) {
    gps.encode(gpsSerial.read());
  }

  unsigned long nowMillis = millis();
  updateBlink(nowMillis);
  bool altitudeFresh = hasFreshAltitude();
  bool altitudeUpdated = gps.altitude.isUpdated();
  float gpsAltitude = altitudeFresh ? gps.altitude.meters() : NAN;

  updateLaunchGPSAltitudeBaseline(altitudeFresh, altitudeUpdated, gpsAltitude);

  CutdownInput cutdownInput = buildCutdownInput(nowMillis, altitudeFresh, altitudeUpdated, gpsAltitude);
  updateCutdownController(nowMillis, cutdownInput);

  if (nowMillis - lastLogTime >= LOG_INTERVAL_MS || lastLogTime == 0) {
    lastLogTime = nowMillis;

    bool locationFresh = hasFreshLocation();
    bool speedFresh = hasFreshSpeed();
    bool courseFresh = hasFreshCourse();
    bool timeFresh = hasFreshTime();
    bool satellitesFresh = hasFreshSatellites();
    unsigned long locationAgeMs = gps.location.isValid() ? gps.location.age() : 0;
    unsigned long altitudeAgeMs = gps.altitude.isValid() ? gps.altitude.age() : 0;
    unsigned long speedAgeMs = gps.speed.isValid() ? gps.speed.age() : 0;
    unsigned long courseAgeMs = gps.course.isValid() ? gps.course.age() : 0;
    unsigned long timeAgeMs = (gps.date.isValid() && gps.time.isValid())
                                ? max(gps.date.age(), gps.time.age())
                                : 0;
    unsigned long satellitesAgeMs = gps.satellites.isValid() ? gps.satellites.age() : 0;
    int gpsFixQuality = 0;
    unsigned long gpsFixQualityAgeMs = 0;
    bool gpsFixQualityFresh = readFreshCustomInt(gpsFixQualityGpgga,
                                                 gpsFixQualityGngga,
                                                 gpsFixQuality,
                                                 gpsFixQualityAgeMs);
    float hdop = NAN;
    unsigned long hdopAgeMs = 0;
    bool hdopFresh = readFreshCustomFloat(gpsHdopGpgga, gpsHdopGngga, hdop, hdopAgeMs);
    int sats = gps.satellites.isValid() ? gps.satellites.value() : 0;
    const char* fix = gpsQualityToString(locationFresh,
                                         gpsFixQualityFresh,
                                         gpsFixQuality,
                                         satellitesFresh,
                                         sats,
                                         hdopFresh,
                                         hdop);
    bool okFixBlink = strcmp(fix, "OK_FIX") == 0;
    bool goodFixBlink = strcmp(fix, "GOOD_FIX") == 0;
    bool recoveryFixReliable = locationFresh &&
                               satellitesFresh &&
                               sats >= GPS_OK_FIX_MIN_SATS &&
                               (!hdopFresh || hdop <= GPS_DEGRADED_HDOP);
    float landingMovementThreshold = LANDING_MOVEMENT_THRESHOLD;
    if (hdopFresh && !isnan(hdop)) {
      landingMovementThreshold = max(landingMovementThreshold, hdop * LANDING_HDOP_TO_METERS);
    }

    float temperature = NAN;
    float humidity = NAN;
    float pressure = NAN;
    bool pressureValid = false;
    if (bmeAvailable) {
      temperature = bme.readTemperature();
      humidity = bme.readHumidity();
      pressure = bme.readPressure() / 100.0F;
      pressureValid = !isnan(pressure) && pressure > 0.0F;
    }

    if (launchPressure < 0 && pressureValid) {
      launchPressure = pressure;
    }

    float baroAltitude = NAN;
    if (pressureValid && launchPressure > 0.0F) {
      baroAltitude = 44330.0F * (1.0F - pow(pressure / launchPressure, 0.1903F));
    }

    bool baroAltitudeReliable = pressureValid &&
                                launchPressure > 0.0F &&
                                pressure >= BME280_MIN_RELIABLE_PRESSURE_HPA;

    if (!baroRangeExitLogged &&
        pressureValid &&
        pressure < BME280_MIN_RELIABLE_PRESSURE_HPA) {
      baroRangeExitLogged = true;
      baroOutOfRangeAtMs = nowMillis;
      String gpsAltitudeText = isnan(gpsAltitude) ? "NA" : String(gpsAltitude, 2);
      logLine("BARO_OUT_OF_RANGE," + String(pressure, 2) + "," + gpsAltitudeText);
    }

    float speed = speedFresh ? gps.speed.mps() : NAN;
    if (!isnan(speed) && speed > maxGPSspeed) {
      maxGPSspeed = speed;
    }

    double lat = locationFresh ? gps.location.lat() : NAN;
    double lon = locationFresh ? gps.location.lng() : NAN;
    double travelBearing = NAN;
    double segmentDistance = NAN;
    float trackSpeed = NAN;

    if (locationFresh &&
        !isnan(prevLat) && !isnan(prevLon) &&
        prevLocationMillis != 0 &&
        nowMillis > prevLocationMillis &&
        nowMillis - prevLocationMillis <= GPS_FRESHNESS_MS) {
      segmentDistance = haversine(prevLat, prevLon, lat, lon);
      trackSpeed = segmentDistance / ((nowMillis - prevLocationMillis) / 1000.0F);
    }

    if (isnan(bootLat) && locationFresh) {
      bootLat = lat;
      bootLon = lon;
      logLine("BOOT_COORDS," + String(bootLat, 6) + "," + String(bootLon, 6));
    }

    FlightAltitudeSource flightAltitudeSource = FLIGHT_ALTITUDE_NONE;
    float flightAltitude = selectFlightAltitude(cutdownInput.airborneAltitude,
                                                baroAltitudeReliable,
                                                baroAltitude,
                                                flightAltitudeSource);
    float ascentRate = computeFlightVerticalRate(nowMillis, flightAltitude, flightAltitudeSource);
    if (!isnan(ascentRate) && ascentRate > maxAscentRate) {
      maxAscentRate = ascentRate;
    }

    if (!isnan(flightAltitude) && flightAltitude > maxAltitude) {
      maxAltitude = flightAltitude;
    }

    updateAscentWindProfile(nowMillis, flightAltitude, locationFresh, lat, lon);

    if (flightState == FLIGHT_PRELAUNCH) {
      if (!isnan(flightAltitude) && flightAltitude >= FLIGHT_ASCENT_CONFIRM_ALTITUDE_M) {
        ascentConfirmSamples++;
        if (ascentConfirmSamples >= FLIGHT_ASCENT_CONFIRM_COUNT) {
          setFlightState(FLIGHT_ASCENT, nowMillis, flightAltitude, temperature);
        }
      } else {
        ascentConfirmSamples = 0;
      }
    } else {
      ascentConfirmSamples = 0;
    }

    if (flightState == FLIGHT_ASCENT) {
      // A momentary altitude gap (e.g. GPS<->BARO source flip) produces a NaN
      // rate. Hold the descent-confirm counter in that case instead of zeroing
      // it, so a brief data dropout does not delay burst/descent detection.
      if (!isnan(ascentRate)) {
        bool descending = ascentRate <= FLIGHT_DESCENT_TRIGGER_RATE_MPS &&
                          maxAltitude >= FLIGHT_DESCENT_MIN_ALTITUDE_M;
        if (descending) {
          descentConfirmSamples++;
          if (descentConfirmSamples >= FLIGHT_DESCENT_CONFIRM_COUNT) {
            setFlightState(FLIGHT_DESCENT, nowMillis, flightAltitude, temperature);
          }
        } else {
          descentConfirmSamples = 0;
        }
      }
    } else {
      descentConfirmSamples = 0;
    }

    if (flightState != FLIGHT_PRELAUNCH && isnan(launchLat) && locationFresh) {
      launchLat = lat;
      launchLon = lon;
      logLine("LAUNCH_COORDS," + String(launchLat, 6) + "," + String(launchLon, 6));
    }

    // Calculate straight-line distance from launch
    double distance = NAN;
    if (!isnan(launchLat) && !isnan(lat)) {
      distance = haversine(launchLat, launchLon, lat, lon);
    }

    // Calculate bearing from launch
    double bearing = NAN;
    if (!isnan(launchLat) && !isnan(lat)) {
      bearing = calculateBearing(launchLat, launchLon, lat, lon);
    }

    if (locationFresh) {
      if (courseFresh) {
        travelBearing = gps.course.deg();
      } else if (!isnan(prevLat) && !isnan(prevLon) &&
                 prevLocationMillis != 0 &&
                 nowMillis - prevLocationMillis <= GPS_FRESHNESS_MS) {
        travelBearing = calculateBearing(prevLat, prevLon, lat, lon);
      }
    }

    // Update path distance
    if (!isnan(segmentDistance)) {
      pathDistance += segmentDistance;
    }
    if (locationFresh) {
      prevLat = lat;
      prevLon = lon;
      prevLocationMillis = nowMillis;
    }

    // Track positions for landing detection
    if (landingArmed && recoveryFixReliable) {
      lastPositions[positionIndex][0] = lat;
      lastPositions[positionIndex][1] = lon;
      positionIndex = (positionIndex + 1) % LANDING_CHECK_COUNT;
    }

    // Check for landing
    if (landingArmed && !landingDetected && recoveryFixReliable) {
      bool stable = true;
      for (int i = 0; i < LANDING_CHECK_COUNT; i++) {
        if (isnan(lastPositions[i][0]) || isnan(lastPositions[i][1])) {
          stable = false;
          break;
        }
        double d = haversine(lat, lon, lastPositions[i][0], lastPositions[i][1]);
        if (d > landingMovementThreshold) {
          stable = false;
          break;
        }
      }
      if (stable) {
        landingDetected = true;
        endLat = lat;
        endLon = lon;
        logLine("LANDING_COORDS," + String(endLat, 6) + "," + String(endLon, 6));
        setFlightState(FLIGHT_LANDED, nowMillis, flightAltitude, temperature);
      }
    }

    // Predict landing location
    double predLat = NAN;
    double predLon = NAN;
    const char* predictionMode = "NA";
    float predictionSpeed = !isnan(speed) ? speed : trackSpeed;
    predictRecoveryLocation(lat,
                            lon,
                            flightAltitude,
                            ascentRate,
                            predictionSpeed,
                            travelBearing,
                            predLat,
                            predLon,
                            predictionMode);

    char timestamp[20];
    const char* timeSource = "NONE";

    if (timeFresh) {
      snprintf(timestamp, sizeof(timestamp), "%04d-%02d-%02d %02d:%02d:%02d",
               gps.date.year(), gps.date.month(), gps.date.day(),
               gps.time.hour(), gps.time.minute(), gps.time.second());
      timeSource = "GPS";

      if (rtcAvailable && !rtcSynced) {
        rtc.adjust(DateTime(gps.date.year(), gps.date.month(), gps.date.day(),
                            gps.time.hour(), gps.time.minute(), gps.time.second()));
        rtcSynced = true;
      }
    } else if (rtcAvailable) {
      DateTime now = rtc.now();
      snprintf(timestamp, sizeof(timestamp), "%04d-%02d-%02d %02d:%02d:%02d",
               now.year(), now.month(), now.day(),
               now.hour(), now.minute(), now.second());
      timeSource = "RTC";
      rtcSynced = false;
    } else {
      snprintf(timestamp, sizeof(timestamp), "UNKNOWN");
    }

    sampleIndex++;
    logCsvText(timestamp);
    logCsvFloat(temperature, 2);
    logCsvFloat(humidity, 2);
    logCsvFloat(pressure, 2);
    logCsvFloat(baroAltitude, 2);
    logCsvDouble(lat, 6);
    logCsvDouble(lon, 6);
    logCsvFloat(gpsAltitude, 2);
    logCsvDouble(endLat, 6);
    logCsvDouble(endLon, 6);
    logCsvDouble(bearing, 2);
    logCsvDouble(distance, 2);
    logCsvDouble(pathDistance, 2);
    logCsvDouble(predLat, 6);
    logCsvDouble(predLon, 6);
    logCsvFloat(ascentRate, 2);
    logCsvFloat(maxAscentRate, 2);
    logCsvFloat(speed, 2);
    logCsvFloat(maxGPSspeed, 2);
    logCsvFloat(maxAltitude, 2);
    logCsvText(burstDetected ? "YES" : "NO");
    logCsvText(falling ? "YES" : "NO");
    logCsvText(landingDetected ? "YES" : "NO");
    logCsvFloat(burstTemp, 2);
    logCsvText(timeSource);
    logCsvText(fix);
    logCsvInt(sats);
    logCsvText(cutdownModeToString());
    logCsvFloat(cutdownInput.decisionAltitude, 2);
    logCsvText(cutdownStateToString(cutdownState));
    logCsvText(relayStateToString());
    logCsvText(cutdownReasonToString(cutdownTriggerReason));
    logCsvOptionalUnsignedLong(cutdownArmedAt, cutdownArmedAt > 0);
    logCsvOptionalUnsignedLong(cutdownTriggeredAt, cutdownTriggeredAt > 0);
    logCsvFloat(cutdownTriggerAltitude, 2);
    logCsvUnsignedLong(sampleIndex);
    logCsvUnsignedLong(nowMillis);
    logCsvText(flightStateToString(flightState));
    logCsvText(flightAltitudeSourceToString(flightAltitudeSource));
    logCsvFloat(flightAltitude, 2);
    logCsvText(predictionMode);
    logCsvDouble(bootLat, 6);
    logCsvDouble(bootLon, 6);
    logCsvDouble(launchLat, 6);
    logCsvDouble(launchLon, 6);
    logCsvOptionalUnsignedLong(launchAtMs, launchAtMs > 0);
    logCsvOptionalUnsignedLong(descentAtMs, descentAtMs > 0);
    logCsvOptionalUnsignedLong(landingAtMs, landingAtMs > 0);
    logCsvOptionalUnsignedLong(baroOutOfRangeAtMs, baroOutOfRangeAtMs > 0);
    logCsvOptionalInt(gpsFixQuality, gpsFixQualityFresh);
    logCsvOptionalUnsignedLong(gpsFixQualityAgeMs, gpsFixQualityFresh);
    logCsvFloat(hdop, 2);
    logCsvText(boolToYesNo(locationFresh));
    logCsvText(boolToYesNo(altitudeFresh));
    logCsvText(boolToYesNo(speedFresh));
    logCsvText(boolToYesNo(courseFresh));
    logCsvText(boolToYesNo(timeFresh));
    logCsvText(boolToYesNo(satellitesFresh));
    logCsvText(boolToYesNo(hdopFresh));
    logCsvText(boolToYesNo(pressureValid));
    logCsvText(boolToYesNo(baroAltitudeReliable));
    logCsvOptionalUnsignedLong(locationAgeMs, gps.location.isValid());
    logCsvOptionalUnsignedLong(altitudeAgeMs, gps.altitude.isValid());
    logCsvOptionalUnsignedLong(speedAgeMs, gps.speed.isValid());
    logCsvOptionalUnsignedLong(courseAgeMs, gps.course.isValid());
    logCsvOptionalUnsignedLong(timeAgeMs, gps.date.isValid() && gps.time.isValid());
    logCsvOptionalUnsignedLong(satellitesAgeMs, gps.satellites.isValid());
    logCsvOptionalUnsignedLong(hdopAgeMs, hdopFresh, true);
    if (goodFixBlink) {
      startGoodFixBlink();
    } else if (okFixBlink) {
      startOkFixBlink();
    } else {
      startBlink();
    }
  }
}
