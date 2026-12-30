#ifndef GAGGIA_V2_PRESSURE_RISE_H
#define GAGGIA_V2_PRESSURE_RISE_H

class GaggiaV2PressureRise {
  // Six consecutive intervals are about 300 ms at REFRESH_FLOW_EVERY.
  static constexpr float minExcessRiseBar = 0.02f;
  static constexpr unsigned int requiredIntervals = 6;

  float previousPressure = 0.0f;
  float previousFlow = 0.0f;
  float previousValveDrop = 0.0f;
  unsigned int risingIntervals = 0;

public:
  void reset() {
    previousFlow = 0.0f;
    risingIntervals = 0;
  }

  bool update(bool eligible, float pressure, float flow, float valveDrop) {
    if (!eligible) {
      reset();
      return false;
    }

    if (previousFlow > 0.0f) {
      const float deltaPressure = pressure - previousPressure;
      const float deltaFlow = flow - previousFlow;
      float expectedRise = 0.0f;
      if (deltaFlow > 0.0f) {
        // Estimate the rise from the empty-group curve and unchanged puck resistance.
        const float previousPuckPressure = previousPressure - previousValveDrop;
        expectedRise = (valveDrop - previousValveDrop)
                     + previousPuckPressure * deltaFlow / previousFlow;
      }

      // A falling inlet flow must never contribute to a positive pressure rise.
      if (deltaPressure > 0.0f && deltaPressure - expectedRise >= minExcessRiseBar) {
        if (risingIntervals < requiredIntervals) ++risingIntervals;
      } else {
        risingIntervals = 0;
      }
    }

    previousPressure = pressure;
    previousFlow = flow;
    previousValveDrop = valveDrop;
    return risingIntervals == requiredIntervals;
  }
};

#endif
