/* 09:32 15/03/2023 - change triggering comment */
#include "pump.h"
#include "pindef.h"
#include <PSM.h>
#include "utils.h"
#include "internal_watchdog.h"
//gcc 12 std::array
#include <array>
PSM pump(zcPin, dimmerPin, PUMP_RANGE, ZC_MODE, 1, 6);

#ifdef ZERO_CROSS_LCD_DIAGNOSTIC
static volatile uint32_t zeroCrossEvents = 0;

// PSM calls this hook after accepting an edge, including while the pump is idle.
void onPSMInterrupt() {
  ++zeroCrossEvents;
}

uint32_t getZeroCrossEvents() {
  return zeroCrossEvents;
}
#endif

float flowPerClickAtZeroBar = 0.27f;
int maxPumpClicksPerSecond = 50;
// E5/ULKA normalized flow curve fit from the CEME pressure/flow data.
// https://www.cemegroup.com/solenoid-pump/e5-60
// Previous Smith fit for the 0-10 bar overlap: https://www.desmos.com/calculator/axyl70gjae
constexpr std::array<float, 10> pumpFlowRatioCoefficients {{
  1.f,
  -0.512564657555f,
  0.52727349633f,
  -0.264209487044f,
  0.0694678169033f,
  -0.0105119683554f,
  0.000948258338853f,
  -0.0000503222182893f,
  0.00000144832845721f,
  -0.000000017419474264f
}};
// Initialising some pump specific specs, mainly:
// - max pump clicks(dependant on region power grid spec)
// - calibrated pump displacement per click at 0 pressure in the system
void pumpInit(const int powerLineFrequency, const float pumpFlowAtZero) {
  maxPumpClicksPerSecond = powerLineFrequency;
  flowPerClickAtZeroBar = pumpFlowAtZero;
}

// Function that returns the percentage of clicks the pump makes in it's current phase
inline float getPumpPct(const float targetPressure, const float flowRestriction, const SensorState &currentState) {
  if (targetPressure == 0.f) {
      return 0.f;
  }

  float diff = targetPressure - currentState.smoothedPressure;
  float maxPumpPct = flowRestriction <= 0.f ? 1.f : getClicksPerSecondForFlow(flowRestriction, currentState.smoothedPressure) / (float) maxPumpClicksPerSecond;
  float pumpPctToMaintainFlow = getClicksPerSecondForFlow(currentState.smoothedPumpFlow, currentState.smoothedPressure) / (float) maxPumpClicksPerSecond;

  if (diff > 2.f) {
    return fminf(maxPumpPct, 0.25f + 0.2f * diff);
  }

  if (diff > 0.f) {
    return fminf(maxPumpPct, pumpPctToMaintainFlow * 0.95f + 0.1f + 0.2f * diff);
  }

  if (currentState.pressureChangeSpeed < 0) {
    return fminf(maxPumpPct, pumpPctToMaintainFlow * 0.2f);
  }

  return 0;
}

// Sets the pump output based on a couple input params:
// - live system pressure
// - expected target
// - flow
// - pressure direction
void setPumpPressure(const float targetPressure, const float flowRestriction, const SensorState &currentState) {
  float pumpPct = getPumpPct(targetPressure, flowRestriction, currentState);
  setPumpToRawValue((uint8_t)(pumpPct * PUMP_RANGE));
}

void setPumpOff(void) {
  #ifdef HAVE_GAGGIA_V2
    getPumpLoadState(0u);
  #endif
  pump.set(0);

}

void setPumpFullOn(void) {
  #ifdef HAVE_GAGGIA_V2
    getPumpLoadState(PUMP_RANGE);
  #endif
  pump.set(PUMP_RANGE);
}

void setPumpToRawValue(const uint8_t val) {
  #ifdef HAVE_GAGGIA_V2
    getPumpLoadState(val);
  #endif
  pump.set(val);
}

void pumpStopAfter(const uint8_t val) {
  #ifdef HAVE_GAGGIA_V2
    getPumpLoadState(val);
  #endif
  pump.stopAfter(val);
}

long getAndResetClickCounter(void) {
  long counter = pump.getCounter();
  pump.resetCounter();
  return counter;
}

int getCPS(void) {
  watchdogReload();
  unsigned int cps = pump.cps();
  watchdogReload();
  if (cps > 80u) {
    pump.setDivider(2);
    pump.initTimer(cps > 110u ? 5000u : 6000u, TIM9);
  }
  else {
   pump.initTimer(cps > 55u ? 5000u : 6000u, TIM9);
  }
  return cps;
}

void pumpPhaseShift(void) {
  pump.shiftDividerCounter();
}

// Models E5/ULKA flow per click across the pump's working range.
// The calibration is ml/click, so line frequency affects only clicks per second.
// Previous FPC plot: https://www.desmos.com/calculator/eqynzclagu
float getPumpFlowPerClick(const float pressure) {
  if (pressure <= 0.f) return flowPerClickAtZeroBar;
  if (pressure >= 15.f) return 0.f;

  float flowRatio = pumpFlowRatioCoefficients[9];
  for (int i = 8; i >= 0; i--) {
    flowRatio = flowRatio * pressure + pumpFlowRatioCoefficients[i];
  }
  flowRatio = fmaxf(0.f, fminf(1.f, flowRatio));
  return flowPerClickAtZeroBar * flowRatio;
}

float getPumpFlow(const float cps, const float pressure) {
  return cps * getPumpFlowPerClick(pressure);
}

// Currently there is no compensation for pressure measured at the puck, resulting in incorrect estimates
float getClicksPerSecondForFlow(const float flow, const float pressure) {
  if (flow == 0.f) return 0;
  float flowPerClick = getPumpFlowPerClick(pressure);
  if (flowPerClick <= 0.f) return maxPumpClicksPerSecond;
  float cps = flow / flowPerClick;
  return fminf(cps, (float)maxPumpClicksPerSecond);
}

// Calculates pump percentage for the requested flow and updates the pump raw value
void setPumpFlow(const float targetFlow, const float pressureRestriction, const SensorState &currentState) {
  // If a pressure restriction exists then the we go into pressure profile with a flowRestriction
  // which is equivalent but will achieve smoother pressure management
  if (pressureRestriction > 0.f && currentState.smoothedPressure > pressureRestriction * 0.5f) {
    setPumpPressure(pressureRestriction, targetFlow, currentState);
  }
  else {
    float pumpPct = getClicksPerSecondForFlow(targetFlow, currentState.smoothedPressure) / (float)maxPumpClicksPerSecond;
    setPumpToRawValue(pumpPct * PUMP_RANGE);
  }
}


#ifdef HAVE_GAGGIA_V2
#ifdef __cplusplus
extern "C" {
#endif
extern SensorState currentState;
#ifdef __cplusplus
}
#endif

// This function is used to set the pump load state for the Gaggia V2
void getPumpLoadState(uint8_t val) {
  currentState.pumpLoadState = val;
}
#endif
