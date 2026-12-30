/* 09:32 15/03/2023 - change triggering comment */
#include "descale.h"
#include "just_do_coffee.h"
#include "../lcd/lcd.h"
const int DESCALE_MAX_CYCLES = 100;

DescalingState descalingState = DescalingState::IDLE;

short flushCounter = 0;
uint8_t counter = 0;
uint32_t descalingTimer = 0;
int descalingCycle = 0;

namespace {
#ifdef HAVE_GAGGIA_V2
constexpr uint16_t pulseDurationsMs[] = {500, 1200, 500, 1200};
#else
constexpr uint16_t pulseDurationsMs[] = {1000, 200, 1000, 200, 1000};
#endif
uint8_t pulseStep = 0;

void stopDescaleOutputs() {
  setPumpOff();
  closeValve();
  setSteamValveRelayOff();
}

void startPulseStep(uint32_t now) {
  descalingTimer = now;
#ifdef HAVE_GAGGIA_V2
  if (pulseStep % 2 == 0) setPumpFullOn();
  else setPumpOff();
#else
  if (pulseStep == 0) setPumpFullOn();
  if (pulseStep % 2 == 0) closeValve();
  else openValve();
#endif
}
}

void cancelDescalePulse() {
  if (descalingState != DescalingState::PULSE) return;
  stopDescaleOutputs();
  descalingState = DescalingState::FINISHED;
}

void deScale(const eepromValues_t &runningCfg, const SensorState &currentState) {
  const bool cleaningWasActive = descalingState != DescalingState::IDLE;
  const bool brewRequested = currentState.brewSwitchState && brewState();
  // Enter the stop branch before evaluating any phase timer. A release
  // on a phase boundary must not start another pump command or pulse.
  if (cleaningWasActive && !brewRequested) descalingState = DescalingState::FINISHED;

  if (currentState.waterLvl <= 4u) {
    if (descalingState == DescalingState::PULSE) descalingState = DescalingState::FINISHED;
    stopDescaleOutputs();
    lcdShowPopup("Fill tank with fresh water to clean the system!");
    return;
  }  
  switch (descalingState) {
    case DescalingState::IDLE: // Waiting for fuckfest to begin
      if (brewRequested) {
        openValve();
        setSteamValveRelayOn();
        descalingState = DescalingState::PHASE1;
        descalingCycle = 0;
        descalingTimer = millis();
      }
      break;
    case DescalingState::PHASE1: // Slowly penetrating that scale
      setPumpToRawValue(10);
      if (millis() - descalingTimer > DESCALE_PHASE1_EVERY) {
        lcdSetDescaleCycle(descalingCycle++);
        if (descalingCycle <  DESCALE_MAX_CYCLES) {
          descalingTimer = millis();
          descalingState = DescalingState::PHASE2;
        } else {
          descalingState = DescalingState::FINISHED;
        }
      }
      break;
    case DescalingState::PHASE2: // Softening the f outta that scale
      setPumpOff();
      if (millis() - descalingTimer > DESCALE_PHASE2_EVERY) {
        descalingTimer = millis();
        lcdSetDescaleCycle(descalingCycle++);
        descalingState = DescalingState::PHASE3;
      }
      break;
    case DescalingState::PHASE3: // Fucking up that scale big time
      if (millis() - descalingTimer > DESCALE_PHASE3_EVERY) {
        descalingState = DescalingState::PULSE;
        pulseStep = 0;
        startPulseStep(millis());
      } else {
        setPumpToRawValue(30);
      }
      break;
    case DescalingState::PULSE: {
      // Advance a single timed step per loop so switch, water-level and
      // sensor checks stay live between steps.
      const uint32_t now = millis();
      if (now - descalingTimer < pulseDurationsMs[pulseStep]) break;
      if (++pulseStep < sizeof(pulseDurationsMs) / sizeof(pulseDurationsMs[0])) {
        startPulseStep(now);
        break;
      }
#ifndef HAVE_GAGGIA_V2
      openValve();
#endif
      setPumpOff();
      lcdSetDescaleCycle(descalingCycle++);
      descalingTimer = now;
      descalingState = descalingCycle < DESCALE_MAX_CYCLES ? DescalingState::PHASE1 : DescalingState::FINISHED;
      break;
    }
    case DescalingState::FINISHED: // Scale successufuly fucked
      stopDescaleOutputs();
      descalingState = brewRequested ? DescalingState::FINISHED : DescalingState::IDLE;
      if (millis() - descalingTimer > 1000) {
        lcdBrewTimerStop();
        lcdShowPopup("FINISHED");
        descalingTimer = millis();
      }
      break;
  }
  // Keep the 9°C cleaning target local to the cycle. The brew profile
  // remains intact whether cleaning finishes or the user leaves this mode.
  constexpr uint16_t descaleTargetCelsius = 9;
  // Keep the cold target for the stop iteration so ordinary cooldown
  // logic cannot request auxiliary pumping immediately after the stop.
  if (descalingState == DescalingState::IDLE && !cleaningWasActive) {
    justDoCoffee(runningCfg, currentState, false);
  } else {
    controlBoilerAtTarget(runningCfg, currentState, false, descaleTargetCelsius);
  }
}

void backFlush(const SensorState &currentState) {
  static unsigned long backflushTimer = millis();
  unsigned long elapsedTime = millis() - backflushTimer;
  if (currentState.brewSwitchState) {
    if (flushCounter >= 11) {
      flushDeactivated();
      return;
    }
    else if (elapsedTime > 7000UL && currentState.smoothedPressure > 5.f) {
      flushPhases();
    } else flushActivated();
  } else {
    flushDeactivated();
    flushCounter = 0;
    backflushTimer = millis();
  }
}


void flushActivated(void) {
  #if defined SINGLE_BOARD || defined LEGO_VALVE_RELAY
      openValve();
  #endif
  setPumpFullOn();
}

void flushDeactivated(void) {
  #if defined SINGLE_BOARD || defined LEGO_VALVE_RELAY
      closeValve();
  #endif
  setPumpOff();
}

void flushPhases(void) {
  static long timer = millis();
  if (flushCounter <= 10) {
    if (flushCounter % 2) {
      if (millis() - timer >= 5000) {
        flushCounter++;
        timer = millis();
      }
      openValve();
      setPumpFullOn();
    } else {
      if (millis() - timer >= 5000) {
        flushCounter++;
        timer = millis();
      }
      closeValve();
      setPumpOff();
    }
  } else {
    flushDeactivated();
    timer = millis();
  }
}
