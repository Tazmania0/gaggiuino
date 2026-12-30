/* 09:32 15/03/2023 - change triggering comment */
#ifndef PREDICTIVE_WEIGHT_H
#define PREDICTIVE_WEIGHT_H

#include "profiling_phases.h"
#include "sensors_state.h"
#include "../eeprom_data/eeprom_data.h"

extern int preInfusionFinishedPhaseIdx;
constexpr float crossSectionalArea = 0.0026f; // avg puck crossectional area.
constexpr float dynamicViscosity = 0.0002964f; // avg water dynamic viscosity at 90-95 celsius.
bool predictiveTargetReached = false;
int predictivePreinfusionFinishedCheck = 0.f;
#ifdef HAVE_GAGGIA_V2
#include "gaggia_v2_pressure_rise.h"
#include "gaggia_v2_valve.h"
constexpr uint8_t GAGGIA_V2_RESISTANCE_STABLE_SAMPLES = 6u; // 300 ms at REFRESH_FLOW_EVERY.
#ifndef G2VALVE_PRESSURE
#define G2VALVE_PRESSURE 4.5f
#warning "Using default Gaggia mechanical valve pressure of 4.5bar"
#endif
#endif

class PredictiveWeight {
private:
  bool outputFlowStarted;
  bool isForceStarted;
  float puckResistance;
  float truePuckResistance;
  float resistanceDelta;
  float pressureDrop;
  #ifdef HAVE_GAGGIA_V2
  float valveDrop;
  float waterPumpedOffset; //water filled during boiler fillup
  bool initialFillupFinished;
  // Physical output and virtual-scale counting are distinct on a Gaggia V2.
  // A resistance sample can observe output before the puck/headspace has taken dose + 5 ml.
  bool predictiveWeightStarted;
  uint8_t resistanceStableSamples;
  GaggiaV2PressureRise pressureRise;
  #endif

public:
  bool preinfusionFinished;
  PredictiveWeight() :
    outputFlowStarted(false),
    isForceStarted(false),
    puckResistance(0.f),
    truePuckResistance(0.f),
    resistanceDelta(0.f),
    pressureDrop(0.f)
    #ifdef HAVE_GAGGIA_V2
    ,valveDrop(0.0f),
    waterPumpedOffset(0.0f),
    initialFillupFinished(false),
    predictiveWeightStarted(false),
    resistanceStableSamples(0u)
    #endif
  {}

  bool isOutputFlow() {
    #ifdef HAVE_GAGGIA_V2
    return predictiveWeightStarted;
    #else
    return outputFlowStarted;
    #endif
  }

  inline float calculatePuckResistance(float waterFlowRate, float crossSectionalArea, float dynamicViscosity, float pressureDrop) {
    float resistance = -(dynamicViscosity * waterFlowRate) / (crossSectionalArea * pressureDrop);
    return resistance;
  }
  #ifdef HAVE_GAGGIA_V2
  //Puck valve pressure vs flow calculation
  // Empty-group pressure loss, including the valve and shower screen.
  // Historical model: -0.033f * flow * flow + 0.53f * flow + 4.8f.
  // The new manual-brew observations give 5.9 bar at 1 ml/s and 6.2 bar at
  // 2 ml/s, versus 5.297 and 5.728 bar from that polynomial. Subtracting the
  // old baseline therefore attributed empty-group loss to the puck.
  inline float valvePressureCurve(float flow)
  {
    return gaggiaV2ValvePressure(flow);
  }
  #endif


  void update( SensorState& state, CurrentPhase& phase, const eepromValues_t& cfg) {
    // If at least 50ml have been pumped, there has to be output (unless the water is going to the void)
    // No point going through all the below logic if we hardsetting the predictive scales to start counting
    #ifdef HAVE_GAGGIA_V2
    if (isForceStarted || state.waterPumped >= 65.f) {
      #ifdef EXTRA_PUCK_DATA
      const float waterAfterMushroom = max(state.waterPumped - waterPumpedOffset, 0.0f);
      // The predictor deliberately stops evaluating after flow start, but the HMI diagnostic
      // must remain live throughout the shot. Exclude water accumulated before the mushroom
      // valve opened so V and W use the same hydraulic reference as flow-start detection.
      if(!outputFlowStarted)
      {
        state.flowstartCondition = flowstart::forced;
        state.flowStartWaterPumped = waterAfterMushroom;
      }
      // Seed the diagnostic once. After predictive counting starts, calculateWeightAndFlow()
      // advances it with the same actualFlow used for virtual shot weight.
      if (!predictiveWeightStarted) state.waterPumpedInShot = waterAfterMushroom;
      #endif
      outputFlowStarted = true;
      predictiveWeightStarted = true;
      return;
    }

    if (outputFlowStarted) {
      if (predictiveWeightStarted) return;
      const float waterAfterMushroom = max(state.waterPumped - waterPumpedOffset, 0.0f);
      const float volumeFlowStart = ACTIVE_PROFILE(cfg).shotDose + 5.0f;
      #ifdef EXTRA_PUCK_DATA
      state.waterPumpedInShot = waterAfterMushroom;
      #endif
      // A pressure-target transition has observed outlet flow but is not a reliable V2
      // extraction start. Keep its existing dose + headspace fill requirement. A normal
      // (status 1) hydraulic-resistance start enables predictiveWeightStarted directly below.
      // The pressure-rise condition (status 4) can also start weighing while waiting for fill volume.
      if (waterAfterMushroom > volumeFlowStart) {
        predictiveWeightStarted = true;
        return;
      }
    }
    #else
    if (isForceStarted || outputFlowStarted || state.waterPumped >= 65.f) {
      #ifdef EXTRA_PUCK_DATA
      if(!outputFlowStarted)
      {
        state.flowstartCondition = flowstart::forced;
      }
      #endif
      outputFlowStarted = true;
      return;
    }
    #endif

    float previousPuckResistance = puckResistance;
    #ifdef HAVE_GAGGIA_V2
    // Account for water used to fill and pressurize the boiler before its pressure
    // reaches the mushroom valve's zero-flow opening pressure.
    if((state.smoothedPressure < 4.8f) && !initialFillupFinished)
    {
      waterPumpedOffset = state.waterPumped;
    } else initialFillupFinished = true;

    // Historical direct calculation, retained for comparison only:
    //valveDrop = - 0.033f * state.smoothedPumpFlow * state.smoothedPumpFlow + 0.53f * state.smoothedPumpFlow + 4.8f;
    valveDrop = valvePressureCurve(state.smoothedPumpFlow);
    const float puckPressure = state.smoothedPressure - valveDrop;
    const bool valveOpen = state.smoothedPressure > (valveDrop + 0.1f);
    const bool mechanicalValveOpen = state.smoothedPressure > (G2VALVE_PRESSURE + 0.1f);
    const float waterAfterMushroom = max(state.waterPumped - waterPumpedOffset, 0.0f);
    // Include the estimated 2 ml fill between the mushroom valve and shower screen.
    const float volumeFlowStart = ACTIVE_PROFILE(cfg).shotDose + 7.0f;
    // Resistance remains secondary to the deterministic volume start. Half the dose must
    // pass the valve before it can qualify, then six stable samples reject valve-opening noise.
    const float resistanceStartVolume = max(ACTIVE_PROFILE(cfg).shotDose * 0.5f, 5.0f);
    const bool validHydraulicSample = valveOpen
                                  && state.smoothedPumpFlow > 0.5f
                                  // Do not treat the boiler fill before the mushroom valve opens as puck flow.
                                  && waterAfterMushroom >= 5.0f
                                  && fabsf(state.pressureChangeSpeed) <= 5.f;

    //artificial puck resistance calculation based on increased boiler pressure for given flow
    //Avoid wrong calculation of puck resistance if initial boiler pressure is near mushroom valve pressure opening.
    puckResistance = validHydraulicSample ? 1000.0f * puckPressure / state.smoothedPumpFlow : 0.0f;
    // Keep publishing weak samples, but exclude them from the consecutive start count.
    const bool resistanceStartEligible = validHydraulicSample
                                     && waterAfterMushroom >= resistanceStartVolume
                                     && puckResistance >= GAGGIA_V2_PUCK_RESISTANCE_MIN;
    resistanceDelta = puckResistance - previousPuckResistance;
    pressureDrop = validHydraulicSample ? max(puckPressure * 10.f, 1.0f) : 1.0f;
    //pressureDrop -= pressureDrop - state.pumpClicks;
   // pressureDrop = (pressureDrop > 0.f)  && (state.smoothedPumpFlow > 0.5f) &&(state.waterPumped > 10.0f) ? pressureDrop : 1.f;
    //pressureDrop =  (state.smoothedPumpFlow > 0.8f)  ? pressureDrop : 0.15f;
    truePuckResistance = validHydraulicSample ? calculatePuckResistance(state.smoothedPumpFlow, crossSectionalArea, dynamicViscosity, pressureDrop) : 0.0f;
    const bool trueResistanceInWindow = truePuckResistance >= GAGGIA_V2_TRUE_PUCK_RESISTANCE_MIN &&
                                        truePuckResistance <= GAGGIA_V2_TRUE_PUCK_RESISTANCE_MAX;
    // A single 50 ms ratio sample is noisy around mushroom-valve opening. It remains visible
    // on the HMI, but only consecutive late-fill samples can contribute to status 1.
    if (!resistanceStartEligible || !trueResistanceInWindow) resistanceStableSamples = 0u;
    #else
    puckResistance = state.smoothedPressure * 1000.f / state.smoothedPumpFlow; // Resistance in mBar * s / g
    resistanceDelta = puckResistance - previousPuckResistance;
    pressureDrop = state.smoothedPressure * 10.f;
    pressureDrop -= pressureDrop - state.pumpClicks;
    pressureDrop = pressureDrop > 0.f ? pressureDrop : 1.f;
    truePuckResistance = calculatePuckResistance(state.smoothedPumpFlow, crossSectionalArea, dynamicViscosity, pressureDrop);
    #endif

    #ifdef EXTRA_PUCK_DATA
    state.truePuckResistance = truePuckResistance;
    state.puckResistance = puckResistance;
    #ifdef HAVE_GAGGIA_V2
    state.valvePressure = valveDrop;
    state.puckPressure = max(puckPressure, 0.0f);
    // V2 diagnostics report only water accumulated after the mushroom valve opens.
    state.waterPumpedInShot = waterAfterMushroom;
    #endif
    #endif

    #ifdef HAVE_GAGGIA_V2
    // Keep the robust volume fallback independent from preinfusion, soak and inserted
    // transition phases. Those phase handlers intentionally return early while waiting
    // for pressure targets; placing this check below them delayed status 3 even after the
    // puck and group headspace had already received dose + 7 ml.
    if (mechanicalValveOpen && waterAfterMushroom > volumeFlowStart)
    {
       #ifdef EXTRA_PUCK_DATA
       state.flowstartCondition = flowstart::WaterInShot;
       state.flowStartWaterPumped = waterAfterMushroom;
       #endif
       outputFlowStarted = true;
       predictiveWeightStarted = true;
       return;
    }

    const bool pressureRiseEligible = validHydraulicSample && waterAfterMushroom >= resistanceStartVolume;
    if (pressureRise.update(pressureRiseEligible, state.smoothedPressure, state.smoothedPumpFlow, valveDrop)) {
      #ifdef EXTRA_PUCK_DATA
      state.flowstartCondition = flowstart::PressureChangeSpeed;
      state.flowStartWaterPumped = waterAfterMushroom;
      #endif
      outputFlowStarted = true;
      predictiveWeightStarted = true;
      return;
    }
    if (outputFlowStarted) return; // A pressure-target transition is already latched.
    #endif

    /* ::OBSERVATIONS::
    Through empirical testing it's been observed that ~2 bars is the indicator of the pf headspace being full
    as well as there being enough pressure for water to wet the puck enough to start the output.
    On profiles whare pressure drop is of concern ~1 bar of drop is the point where liquid output starts. */

    bool phaseTypePressure = phase.getType() == PHASE_TYPE::PHASE_TYPE_PRESSURE;
    predictivePreinfusionFinishedCheck = phase.getIndex();
    preinfusionFinished = ACTIVE_PROFILE(cfg).preinfusionState && ACTIVE_PROFILE(cfg).soakState
                              ? predictivePreinfusionFinishedCheck >= preInfusionFinishedPhaseIdx-1
                              : predictivePreinfusionFinishedCheck >= preInfusionFinishedPhaseIdx;

    bool soakEnabled = false;
    soakEnabled = ACTIVE_PROFILE(cfg).soakState
                    ? phaseTypePressure
                      ? ACTIVE_PROFILE(cfg).soakTimePressure > 0
                      : ACTIVE_PROFILE(cfg).soakTimeFlow > 0
                    : false;
    float pressureTarget = phaseTypePressure ? ACTIVE_PROFILE(cfg).preinfusionBar : ACTIVE_PROFILE(cfg).preinfusionFlowPressureTarget;


    // Pressure has to reach full pi target bar threshold.
    if (!preinfusionFinished  && soakEnabled) {
      if (predictiveTargetReached) {
        // pressure drop needs to be around 1.5bar since target hit for output flow to be considered started.
        #ifdef HAVE_GAGGIA_V2
        if ((pressureTarget - state.smoothedPressure > 1.f) && (state.smoothedPressure > valveDrop))
          {
            #ifdef EXTRA_PUCK_DATA
            state.flowStartWaterPumped = waterAfterMushroom;
            #endif
            outputFlowStarted = true;
        #else
         if (pressureTarget - state.smoothedPressure > 1.f) {outputFlowStarted = true;
        #endif
        #ifdef EXTRA_PUCK_DATA
        state.flowstartCondition = flowstart::PressureTarget;
        #endif
        }
        else return;
      }
      if (!predictiveTargetReached && state.smoothedPressure < pressureTarget) {
        return;
      } else {
        predictiveTargetReached = true;
        return;
      }
    }
    #ifdef HAVE_GAGGIA_V2
    // Pressure has to cross the 5.5 bar threshold to opens meacanical grouphead valve
    //testing +1.5f
    //  if (state.smoothedPressure < (G2VALVE_PRESSURE + 1.5f)) return;
    if (!valveOpen) return;

    // By observation the puck can absorb approximately its dry dose, with another
    // 2-5 ml filling the space above it. The phase-independent volume check above is
    // therefore the primary V2 decision; resistance below remains a secondary signal.
    #else
    // Pressure has to cross the 2 bar threshold.
    if (state.smoothedPressure < 2.1f) return;
    #endif

    if (phaseTypePressure) {
      // If the pressure or flow are raising too fast dismiss the spike from the output.
      #ifdef HAVE_GAGGIA_V2
      if (!validHydraulicSample) return;
      #else
      if (fabsf(state.pressureChangeSpeed) > 5.f || fabsf(state.pumpFlowChangeSpeed) > 2.f) return;
      #endif
      // If flow is too big for given pressure or the delta is changing too quickly we're not there yet
      #ifndef HAVE_GAGGIA_V2
      if (resistanceDelta > 500.f || puckResistance < 1100.f) return;
      #else
      // disabled on 20.04.2025
      //if (resistanceDelta > 150.f || puckResistance < 350.f) return;
      #endif
    }

    // If flow is too big for given pressure or the delta is changing too quickly we're not there yet
    // if (puckResistance < 1100.f) return;

    #ifdef HAVE_GAGGIA_V2
    // True puck resistance can start only in the narrow, late-fill window above. The old
    // T005..T035 range admitted transient valve-opening samples too readily.
    if (!resistanceStartEligible) return;
    if (!trueResistanceInWindow) return;
    if (++resistanceStableSamples < GAGGIA_V2_RESISTANCE_STABLE_SAMPLES) return;
    #else
    if (truePuckResistance < -0.015f) return;
    #endif

    // We're there!
    #if defined(HAVE_GAGGIA_V2) && defined(EXTRA_PUCK_DATA)
    state.flowStartWaterPumped = waterAfterMushroom;
    #endif
    outputFlowStarted = true;
    // Status 1 is the observed change from filling to extraction. Do not apply the
    // dose + 5 ml fallback a second time here: that volume has already passed the
    // mushroom valve before the hydraulic condition was satisfied.
    #ifdef HAVE_GAGGIA_V2
    predictiveWeightStarted = true;
    #endif

    #ifdef EXTRA_PUCK_DATA
    state.flowstartCondition = flowstart::Normal;
    #endif
  }

  void setIsForceStarted(bool value) {
    isForceStarted = value;
  }

  void reset() {
    puckResistance = 0.f;
    resistanceDelta = 0.f;
    isForceStarted = false;
    outputFlowStarted = false;
    predictiveTargetReached = false;
    #ifdef HAVE_GAGGIA_V2
    waterPumpedOffset = 0.0f;
    initialFillupFinished = false;
    predictiveWeightStarted = false;
    resistanceStableSamples = 0u;
    pressureRise.reset();
    #endif
  }

  void reset(SensorState& state) {
    puckResistance = 0.f;
    resistanceDelta = 0.f;
    isForceStarted = false;
    outputFlowStarted = false;
    predictiveTargetReached = false;
    #ifdef HAVE_GAGGIA_V2
    waterPumpedOffset = 0.0f;
    initialFillupFinished = false;
    predictiveWeightStarted = false;
    resistanceStableSamples = 0u;
    pressureRise.reset();
    #endif
    #ifdef EXTRA_PUCK_DATA
    state.flowstartCondition = flowstart::noflow;
    state.puckResistance = 0.0f;
    state.truePuckResistance = 0.0f;
    #ifdef HAVE_GAGGIA_V2
    state.valvePressure = 0.0f;
    state.puckPressure = 0.0f;
    state.waterPumpedInShot = 0.0f;
    state.flowStartWaterPumped = 0.0f;
    #endif
    #endif

  }
};

#endif
