/* 09:32 15/03/2023 - change triggering comment */
#ifndef EEPROM_DATA_H
#define EEPROM_DATA_H

#include <Arduino.h>

/**
* NOTE: changing these constants requires:
*        - bumping the version number! the serialized data will have
*          a different layout to accommodate more array elements
*          or longer strings
*        - hardcoding the current value in the archived version and
*          its upgrade function, to ensure loading that version
*          deserializes correctly
*/
#define MAX_PROFILES 5
#define PROFILE_NAME_LENGTH 25
#define FLOWDATA 64

/**
* current data version definition below
*
* changing the schema requires bumping version number. this forces a schema update
* on boards with a lower version after flash. to make this graceful for users:
* - archive the current version in its corresponding header in legacy/
* - in that header, make sure to register the upgrade function for
*   the loader to pick it up
* - bump up the version in eeprom_metadata.h
* - make schema changes
*
* adding fields to data below shouldn't require changes to legacy upgrade
* functions - they just won't populate the new field, and it will use
* default value.
*
* removing fields might require deleting assignments in existing legacy
* functions that reference them. this will pop up as a compile time failure
*/

/**
* Version 13:
* - Add DreamSteam runtime setting
* - add preheat support 
* - add PI and power profile parameters
*/
struct eepromValues_t {
  #ifdef DREAMSTEAM_GUI
  bool dreamSteamEnabled;
  #endif
  uint16_t steamSetPoint;
  uint16_t offsetTemp;
  uint16_t hpwr;
  uint16_t mainDivider;
  uint16_t brewDivider;
  uint8_t activeProfile;
  struct profile_t {
    char     name[PROFILE_NAME_LENGTH];
    // Preinfusion vars section
    bool     preinfusionState;
    bool     preinfusionFlowState;
    uint16_t preinfusionSec;
    float    preinfusionBar;
    float    preinfusionFlowVol;
    uint16_t preinfusionFlowTime;
    float    preinfusionFlowPressureTarget;
    float    preinfusionPressureFlowTarget;
    float    preinfusionFilled;
    bool     preinfusionPressureAbove;
    float    preinfusionWeightAbove;
    // Soak vars section
    bool     soakState;
    uint16_t soakTimePressure;
    uint16_t soakTimeFlow;
    float    soakKeepPressure;
    float    soakKeepFlow;
    float    soakBelowPressure;
    float    soakAbovePressure;
    float    soakAboveWeight;
    // PI -> PF ramp settings
    uint16_t preinfusionRamp;
    uint16_t preinfusionRampSlope;
    // Profiling vars section
    bool     tpState;
    bool     tpType;
    float    tpProfilingStart;
    float    tpProfilingFinish;
    uint16_t tpProfilingHold;
    float    tpProfilingHoldLimit;
    uint16_t tpProfilingSlope;
    uint16_t tpProfilingSlopeShape;
    float    tpProfilingFlowRestriction;
    float    tfProfileStart;
    float    tfProfileEnd;
    uint16_t tfProfileHold;
    float    tfProfileHoldLimit;
    uint16_t tfProfileSlope;
    uint16_t tfProfileSlopeShape;
    float    tfProfilingPressureRestriction;
    bool     profilingState;
    bool     mfProfileState;
    float    mpProfilingStart;
    float    mpProfilingFinish;
    uint16_t mpProfilingSlope;
    uint16_t mpProfilingSlopeShape;
    float    mpProfilingFlowRestriction;
    float    mfProfileStart;
    float    mfProfileEnd;
    uint16_t mfProfileSlope;
    uint16_t mfProfileSlopeShape;
    float    mfProfilingPressureRestriction;
    /*-----------OTHER---------------------*/
    uint16_t setpoint;
    bool     stopOnWeightState;
    float    shotDose;
    float    shotStopOnCustomWeight;
    uint16_t shotPreset;
  } profiles[MAX_PROFILES];
  uint8_t flowData[MAX_PROFILES][FLOWDATA]; 
  // Settings vars section
  uint16_t powerLineFrequency;
  uint16_t lcdSleep;
  bool     warmupState;
  bool     homeOnShotFinish;
  bool     brewDeltaState;
  bool     basketPrefill;
  int      scalesF1;
  int      scalesF2;
  float    pumpFlowAtZero;
  bool     ledState;
  bool     ledDisco;
  #ifdef EXTRA_OPTIONS
  bool     CoolingDown; // Cooling down after steam mode
  uint8_t  TimeOut;     // Option ECO function
  #endif
  uint8_t  ledR;
  uint8_t  ledG;
  uint8_t  ledB;
  uint8_t  ledW; // White LED brightness
  #ifdef HAVE_PID
  float bGain; //Boiler gain
  uint16_t bTimeConstant; //Boiler timeconstant
  uint8_t bDelay; //Boiler-heater time delay
  float PGain; //PI controller gain
  float IGain; //PI controller integration gain
  #endif 
  #ifdef PREDICTIVE_POWER
  uint16_t HPower; //Heater power
  uint16_t Preheat; //preheat time
  bool brewPreheat; //brew preheat enabled
  uint8_t powerfactor; //power factor 34000 / Hpower
  #endif //PREDICTIVE_POWER
};

// Nextion thsp accepts zero (disabled) or 3–65535 seconds.
constexpr bool validLcdSleepTimeout(uint32_t seconds) {
  return seconds == 0 || (seconds >= 3 && seconds <= UINT16_MAX);
}

namespace Calibration {
constexpr int32_t scaleFactorLimit = 20000;
constexpr uint32_t pumpFlowUnits = 10000;
constexpr uint32_t pumpFlowMin = 2100;
constexpr uint32_t pumpFlowMax = 3100;

inline bool validScaleFactor(int32_t value) {
  // Both polarities are valid. A zero factor leaves HX711 readings unscaled.
  return value != 0 && value >= -scaleFactorLimit && value <= scaleFactorLimit;
}

inline bool validPumpFlow(float value) {
  return value >= static_cast<float>(pumpFlowMin) / pumpFlowUnits &&
         value <= static_cast<float>(pumpFlowMax) / pumpFlowUnits;
}
}

void eepromInit(void);
enum class EepromWriteResult { Saved, InvalidValues, StorageError };
EepromWriteResult eepromWrite(const eepromValues_t &values);
struct eepromValues_t eepromGetDefaultValues(void);
struct eepromValues_t eepromGetCurrentValues(void);

#define ACTIVE_PROFILE(eepromValues) eepromValues.profiles[eepromValues.activeProfile]
#endif
