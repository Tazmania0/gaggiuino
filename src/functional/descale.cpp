/* 09:32 15/03/2023 - change triggering comment */
#include "descale.h"
#include "just_do_coffee.h"
#include "../peripherals/internal_watchdog.h"
#include "../lcd/lcd.h"
const int DESCALE_MAX_CYCLES = 100;

DescalingState descalingState = DescalingState::IDLE;

short flushCounter = 0;
uint8_t counter = 0;
uint32_t descalingTimer = 0;
int descalingCycle = 0;

void deScale(const eepromValues_t &runningCfg, const SensorState &currentState) {
  const bool cleaningWasActive = descalingState != DescalingState::IDLE;
  const bool brewRequested = currentState.brewSwitchState && brewState();
  // Enter the stop branch before evaluating any phase timer. A release
  // on a phase boundary must not start another pump command or pulse.
  if (cleaningWasActive && !brewRequested) descalingState = DescalingState::FINISHED;

  if (currentState.waterLvl <= 4u) {
    setPumpOff();
    closeValve();
    setSteamValveRelayOff();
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
      setPumpToRawValue(30);
      if (millis() - descalingTimer > DESCALE_PHASE3_EVERY) {
        solenoidBeat();
        lcdSetDescaleCycle(descalingCycle++);
        if (descalingCycle <  DESCALE_MAX_CYCLES) {
          descalingTimer = millis();
          descalingState = DescalingState::PHASE1;
        } else {
          descalingState = DescalingState::FINISHED;
        }
      }
      break;
    case DescalingState::FINISHED: // Scale successufuly fucked
      setPumpOff();
      closeValve();
      setSteamValveRelayOff();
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

void solenoidBeat() {
  setPumpFullOn();
  #ifndef HAVE_GAGGIA_V2
  closeValve();
  delay(1000);
  watchdogReload();
  openValve();
  delay(200);
  closeValve();
  delay(1000);
  watchdogReload();
  openValve();
  delay(200);
  closeValve();
  delay(1000);
  watchdogReload();
  openValve();
  setPumpOff();
  #else
  delay(500);
  watchdogReload();
  setPumpOff();
  delay(1200);
  setPumpFullOn();
  watchdogReload();
  delay(500);
  watchdogReload();
  setPumpOff();
  delay(1200);
  watchdogReload();
  #endif
 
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
