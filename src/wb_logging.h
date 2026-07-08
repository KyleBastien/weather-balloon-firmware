#ifndef WB_LOGGING_H
#define WB_LOGGING_H

#include "wb_state.h"

// Human-readable event logging and machine-readable CSV field formatting.
// CSV output goes to both the OpenLog stream and the serial monitor.

const char* flightStateToString(FlightState state);
const char* flightAltitudeSourceToString(FlightAltitudeSource source);
const char* cutdownStateToString(CutdownState state);
const char* cutdownReasonToString(CutdownTriggerReason reason);
const char* cutdownModeToString();
const char* relayStateToString();
const char* boolToYesNo(bool value);

void logLine(const char* line);
void logLine(const String& line);
void writeCsvLine(const char* line);
void writeCsvLine(const String& line);
void endCsvField(bool lastField = false);
void logCsvText(const char* value, bool lastField = false);
void logCsvReal(double value, uint8_t precision, bool lastField = false);
void logCsvFloat(float value, uint8_t precision, bool lastField = false);
void logCsvDouble(double value, uint8_t precision, bool lastField = false);
void logCsvInt(int value, bool lastField = false);
void logCsvUnsignedLong(unsigned long value, bool lastField = false);
void logCsvOptionalInt(int value, bool valid, bool lastField = false);
void logCsvOptionalUnsignedLong(unsigned long value, bool valid, bool lastField = false);

#endif // WB_LOGGING_H
