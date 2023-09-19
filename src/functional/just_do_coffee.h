/* 09:32 15/03/2023 - change triggering comment */
#ifndef JUST_DO_COFFEE_H
#define JUST_DO_COFFEE_H

#include "utils.h"
#include "../peripherals/peripherals.h"
#include "../peripherals/pump.h"
#include "../eeprom_data/eeprom_data.h"
#include "sensors_state.h"
#include <Arduino.h>

#ifdef PREDICTIVE_POWER
#include "functional/powerProfile.h"
extern PowerProfile powerprofile;
#endif //PREDICTIVE_POWER


const uint32_t STEAM_TIMEOUT = 900000UL; // steam mode timeout
const float MAX_WATER_TEMP = 105.f; // max temp allowed in hot water mode
#ifdef HAVE_GAGGIA_V2
const float steamThreshold_ = 4.5f; // max allowed pressure before heaters are disabled
const float activeSteamPressure_ = 1.5f; // DreamSteam enabling threshold.
const float passiveSteamPressure_ = 3.f; // DreamSteam disabling threshold.
#else
const float steamThreshold_ = 11.f; // max allowed pressure before heaters are disabled
const float activeSteamPressure_ = 2.f; // DreamSteam enabling threshold.
const float passiveSteamPressure_ = 3.f; // DreamSteam disabling threshold.
#endif

enum class HEATING {
  MODE_brew,
  MODE_steam,
  MODE_hotWater
};

void justDoCoffee(const eepromValues_t &runningCfg, const SensorState &currentState, const bool brewActive);
void pulseHeaters(const uint32_t pulseLength, const int factor_1, const int factor_2, const bool brewActive);
void steamCtrl(const eepromValues_t &runningCfg, SensorState &currentState);
void hotWaterMode(const SensorState &currentState);
#ifdef PREDICTIVE_POWER
//void predictivePower(const SensorState &currentState, float delta, int *factor1, int *factor2, bool *brewSet);
void predictivePower(const SensorState &currentState, float delta, const eepromValues_t &eepromvalues);
#endif
#ifdef HAVE_PID
extern float pidSetpoint;
extern float pidInput;
#endif
#endif


