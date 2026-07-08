#include "wb_cutdown.h"

#include "wb_logging.h"

bool cutdownHasTriggered() {
  return cutdownState == CUTDOWN_FIRED || cutdownState == CUTDOWN_COMPLETE;
}

void setRelayState(bool enabled) {
  digitalWrite(RELAY_PIN, enabled ? RELAY_ACTIVE_STATE : RELAY_INACTIVE_STATE);
  relayEnergized = enabled;
}

float getMockCutdownAltitude(unsigned long nowMillis) {
  if (nowMillis >= CUTDOWN_MOCK_TRIGGER_DELAY_MS) {
    return CUTDOWN_TRIGGER_ALTITUDE_M;
  }

  float progress = static_cast<float>(nowMillis) / static_cast<float>(CUTDOWN_MOCK_TRIGGER_DELAY_MS);
  return progress * CUTDOWN_MOCK_PRETRIGGER_ALTITUDE_M;
}

void updateLaunchGPSAltitudeBaseline(bool altitudeFresh, bool altitudeUpdated, float gpsAltitude) {
  if (CUTDOWN_MOCK_MODE_ENABLED || launchGPSAltitudeReady || !altitudeFresh || !altitudeUpdated) {
    return;
  }

  launchGPSAltitudeSamples[launchGPSAltitudeSampleIndex] = gpsAltitude;
  launchGPSAltitudeSampleIndex = (launchGPSAltitudeSampleIndex + 1) % CUTDOWN_BASELINE_SAMPLE_COUNT;
  if (launchGPSAltitudeSampleCount < CUTDOWN_BASELINE_SAMPLE_COUNT) {
    launchGPSAltitudeSampleCount++;
  }

  if (launchGPSAltitudeSampleCount < CUTDOWN_BASELINE_SAMPLE_COUNT) {
    return;
  }

  float minAltitude = launchGPSAltitudeSamples[0];
  float maxAltitude = launchGPSAltitudeSamples[0];
  float sumAltitude = 0.0F;

  for (int i = 0; i < CUTDOWN_BASELINE_SAMPLE_COUNT; i++) {
    float sample = launchGPSAltitudeSamples[i];
    if (sample < minAltitude) {
      minAltitude = sample;
    }
    if (sample > maxAltitude) {
      maxAltitude = sample;
    }
    sumAltitude += sample;
  }

  if (maxAltitude - minAltitude > CUTDOWN_BASELINE_STABILITY_M) {
    return;
  }

  launchGPSAltitude = sumAltitude / CUTDOWN_BASELINE_SAMPLE_COUNT;
  launchGPSAltitudeReady = true;
  logLine("LAUNCH_GPS_ALT," + String(launchGPSAltitude, 2));
}

CutdownInput buildCutdownInput(unsigned long nowMillis, bool altitudeFresh, bool altitudeUpdated, float gpsAltitude) {
  CutdownInput input = {altitudeFresh, altitudeUpdated, gpsAltitude, NAN};

  if (CUTDOWN_MOCK_MODE_ENABLED) {
    bool sampleDue = !mockAltitudeSampleInitialized ||
                     nowMillis - lastMockAltitudeSampleAt >= CUTDOWN_MOCK_SAMPLE_INTERVAL_MS;
    if (sampleDue) {
      lastMockAltitudeSampleAt = nowMillis;
      mockAltitudeSampleInitialized = true;
    }

    input.altitudeFresh = true;
    input.altitudeUpdated = sampleDue;
    input.decisionAltitude = getMockCutdownAltitude(nowMillis);
    input.airborneAltitude = input.decisionAltitude;
  } else if (launchGPSAltitudeReady && !isnan(gpsAltitude)) {
    input.airborneAltitude = gpsAltitude - launchGPSAltitude;
  }

  return input;
}

void armCutdown(unsigned long nowMillis) {
  if (cutdownState != CUTDOWN_IDLE) {
    return;
  }

  cutdownState = CUTDOWN_ARMED;
  cutdownArmedAt = nowMillis;
  logLine("CUTDOWN_ARMED," + String(cutdownArmedAt));
}

void fireCutdown(unsigned long nowMillis, CutdownTriggerReason reason, float decisionAltitude) {
  if (cutdownState == CUTDOWN_FIRED || cutdownState == CUTDOWN_COMPLETE) {
    return;
  }

  cutdownState = CUTDOWN_FIRED;
  cutdownTriggerReason = reason;
  cutdownTriggeredAt = nowMillis;
  cutdownTriggerAltitude = decisionAltitude;
  setRelayState(true);
  landingArmed = true;
  resetPositionHistory();

  logLine("CUTDOWN_FIRE," + String(cutdownReasonToString(reason)) + "," +
          String(cutdownTriggeredAt) + "," + String(cutdownTriggerAltitude, 2));
}

void completeCutdown(unsigned long nowMillis) {
  if (cutdownState != CUTDOWN_FIRED) {
    return;
  }

  setRelayState(false);
  cutdownState = CUTDOWN_COMPLETE;
  logLine("CUTDOWN_DONE," + String(nowMillis));
}

void updateCutdownController(unsigned long nowMillis, const CutdownInput& input) {
  if (cutdownState == CUTDOWN_FIRED) {
    if (nowMillis - cutdownTriggeredAt >= CUTDOWN_RELAY_ON_MS) {
      completeCutdown(nowMillis);
    }
    return;
  }

  if (cutdownState == CUTDOWN_COMPLETE) {
    return;
  }

  // Keep the altitude trigger live even after descent starts so the payload can
  // still separate from the balloon and shed that extra mass while falling.
  if (input.altitudeFresh && !isnan(input.decisionAltitude) &&
      input.decisionAltitude >= CUTDOWN_TRIGGER_ALTITUDE_M) {
    fireCutdown(nowMillis,
                CUTDOWN_MOCK_MODE_ENABLED ? CUTDOWN_REASON_MOCK : CUTDOWN_REASON_ALTITUDE,
                input.decisionAltitude);
    return;
  }

  if (cutdownState == CUTDOWN_IDLE && input.altitudeUpdated) {
    if (!isnan(input.airborneAltitude) && input.airborneAltitude >= CUTDOWN_AIRBORNE_ALTITUDE_M) {
      cutdownAirborneSamples++;
      if (cutdownAirborneSamples >= CUTDOWN_AIRBORNE_CONFIRM_COUNT) {
        armCutdown(nowMillis);
      }
    } else {
      cutdownAirborneSamples = 0;
    }
  }

  if (cutdownState != CUTDOWN_ARMED) {
    return;
  }

  if (nowMillis - cutdownArmedAt >= CUTDOWN_FALLBACK_MS) {
    fireCutdown(nowMillis, CUTDOWN_REASON_TIMEOUT, input.decisionAltitude);
  }
}
