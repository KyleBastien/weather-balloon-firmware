#include "wb_logging.h"

const char* flightStateToString(FlightState state) {
  switch (state) {
    case FLIGHT_PRELAUNCH:
      return "PRELAUNCH";
    case FLIGHT_ASCENT:
      return "ASCENT";
    case FLIGHT_DESCENT:
      return "DESCENT";
    case FLIGHT_LANDED:
      return "LANDED";
  }
  return "UNKNOWN";
}

const char* flightAltitudeSourceToString(FlightAltitudeSource source) {
  switch (source) {
    case FLIGHT_ALTITUDE_NONE:
      return "NONE";
    case FLIGHT_ALTITUDE_BARO:
      return "BARO";
    case FLIGHT_ALTITUDE_GPS:
      return "GPS";
  }
  return "UNKNOWN";
}

const char* cutdownStateToString(CutdownState state) {
  switch (state) {
    case CUTDOWN_IDLE:
      return "IDLE";
    case CUTDOWN_ARMED:
      return "ARMED";
    case CUTDOWN_FIRED:
      return "FIRED";
    case CUTDOWN_COMPLETE:
      return "COMPLETE";
  }
  return "UNKNOWN";
}

const char* cutdownReasonToString(CutdownTriggerReason reason) {
  switch (reason) {
    case CUTDOWN_REASON_ALTITUDE:
      return "ALTITUDE";
    case CUTDOWN_REASON_TIMEOUT:
      return "TIMEOUT";
    case CUTDOWN_REASON_MOCK:
      return "MOCK";
    case CUTDOWN_REASON_NONE:
      return "NA";
  }
  return "NA";
}

const char* cutdownModeToString() {
  return CUTDOWN_MOCK_MODE_ENABLED ? "MOCK" : "LIVE";
}

const char* relayStateToString() {
  return relayEnergized ? "ON" : "OFF";
}

const char* boolToYesNo(bool value) {
  return value ? "YES" : "NO";
}

// === Log to both OpenLog and Serial Monitor ===
void logLine(const char* line) {
  Serial.println(line);
}

void logLine(const String& line) {
  Serial.println(line);
}

void writeCsvLine(const char* line) {
  openLog.println(line);
  Serial.println(line);
}

void writeCsvLine(const String& line) {
  openLog.println(line);
  Serial.println(line);
}

void endCsvField(bool lastField) {
  if (lastField) {
    openLog.println();
    Serial.println();
  } else {
    openLog.print(',');
    Serial.print(',');
  }
}

void logCsvText(const char* value, bool lastField) {
  openLog.print(value);
  Serial.print(value);
  endCsvField(lastField);
}

void logCsvReal(double value, uint8_t precision, bool lastField) {
  if (isnan(value)) {
    openLog.print("NA");
    Serial.print("NA");
  } else {
    openLog.print(value, precision);
    Serial.print(value, precision);
  }
  endCsvField(lastField);
}

void logCsvFloat(float value, uint8_t precision, bool lastField) {
  logCsvReal(value, precision, lastField);
}

void logCsvDouble(double value, uint8_t precision, bool lastField) {
  logCsvReal(value, precision, lastField);
}

void logCsvInt(int value, bool lastField) {
  openLog.print(value);
  Serial.print(value);
  endCsvField(lastField);
}

void logCsvUnsignedLong(unsigned long value, bool lastField) {
  openLog.print(value);
  Serial.print(value);
  endCsvField(lastField);
}

void logCsvOptionalInt(int value, bool valid, bool lastField) {
  if (valid) {
    openLog.print(value);
    Serial.print(value);
  } else {
    openLog.print("NA");
    Serial.print("NA");
  }
  endCsvField(lastField);
}

void logCsvOptionalUnsignedLong(unsigned long value, bool valid, bool lastField) {
  if (valid) {
    openLog.print(value);
    Serial.print(value);
  } else {
    openLog.print("NA");
    Serial.print("NA");
  }
  endCsvField(lastField);
}
