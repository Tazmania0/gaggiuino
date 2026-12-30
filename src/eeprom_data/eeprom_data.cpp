#include "EEPROM.h"
#include "eeprom_data.h"
//#include <FlashStorage_STM32.h>
#include "eeprom_metadata.h"
#include "default_profiles.h"
#include "legacy/eeprom_data_v4.h"
#include "legacy/eeprom_data_v5.h"
#include "legacy/eeprom_data_v6.h"
#include "legacy/eeprom_data_v7.h"
#include "legacy/eeprom_data_v8.h"
#include "legacy/eeprom_data_v9.h"
#include "legacy/eeprom_data_v10.h"
#include "legacy/eeprom_data_v11.h"
#include "legacy/eeprom_data_v12.h"
#include "../log.h"
extern bool defaultData;
namespace {

  struct eepromMetadata_t eepromMetadata;
  constexpr uint16_t incompleteSaveVersion = 0;
  constexpr uint16_t defaultLcdSleepSeconds = 600;
  bool eepromCacheVerified = false;

  eepromValues_t getEepromDefaults(void) {
    eepromValues_t defaultData;

    //initialise structure members and padding bytes with zeros
    memset(&defaultData, 0, sizeof(defaultData));
    // Profiles
    defaultData.activeProfile = 0;
    for (int i = 0; i < MAX_PROFILES; i++) {
      snprintf(defaultData.profiles[i].name, PROFILE_NAME_LENGTH, "%s", defaultsProfile[i].name);
      // temp

      // PI
      defaultData.profiles[i].preinfusionState = defaultsProfile[i].preinfusionState;
      defaultData.profiles[i].preinfusionSec = defaultsProfile[i].preinfusionSec;
      defaultData.profiles[i].preinfusionBar = defaultsProfile[i].preinfusionBar;
      defaultData.profiles[i].preinfusionRamp = defaultsProfile[i].preinfusionRamp;
      defaultData.profiles[i].preinfusionFlowState = defaultsProfile[i].preinfusionFlowState;
      defaultData.profiles[i].preinfusionFlowVol = defaultsProfile[i].preinfusionFlowVol;
      defaultData.profiles[i].preinfusionFlowTime = defaultsProfile[i].preinfusionFlowTime;
      defaultData.profiles[i].preinfusionFlowPressureTarget = defaultsProfile[i].preinfusionFlowPressureTarget;
      defaultData.profiles[i].preinfusionPressureFlowTarget = defaultsProfile[i].preinfusionPressureFlowTarget;
      defaultData.profiles[i].preinfusionFilled = defaultsProfile[i].preinfusionFilled;
      defaultData.profiles[i].preinfusionPressureAbove = defaultsProfile[i].preinfusionPressureAbove;
      defaultData.profiles[i].preinfusionWeightAbove = defaultsProfile[i].preinfusionWeightAbove;
      // SOAK
      defaultData.profiles[i].soakState = defaultsProfile[i].soakState;
      defaultData.profiles[i].soakTimePressure = defaultsProfile[i].soakTimePressure;
      defaultData.profiles[i].soakTimeFlow = defaultsProfile[i].soakTimeFlow;
      defaultData.profiles[i].soakKeepPressure = defaultsProfile[i].soakKeepPressure;
      defaultData.profiles[i].soakKeepFlow = defaultsProfile[i].soakKeepFlow;
      defaultData.profiles[i].soakBelowPressure = defaultsProfile[i].soakBelowPressure;
      defaultData.profiles[i].soakAbovePressure = defaultsProfile[i].soakAbovePressure;
      defaultData.profiles[i].soakAboveWeight = defaultsProfile[i].soakAboveWeight;
      // PI -> TP/PF
      defaultData.profiles[i].preinfusionRamp = defaultsProfile[i].preinfusionRamp;
      defaultData.profiles[i].preinfusionRampSlope = defaultsProfile[i].preinfusionRampSlope;
      // Transition Profile - ramp&hold || advanced profiling
      defaultData.profiles[i].tpState = defaultsProfile[i].tpState;
      defaultData.profiles[i].tpType = defaultsProfile[i].tpType; // transtion profile type :pressure|flow:
      defaultData.profiles[i].tpProfilingStart = defaultsProfile[i].tpProfilingStart;
      defaultData.profiles[i].tpProfilingFinish = defaultsProfile[i].tpProfilingFinish;
      defaultData.profiles[i].tpProfilingHold = defaultsProfile[i].tpProfilingHold;
      defaultData.profiles[i].tpProfilingHoldLimit = defaultsProfile[i].tpProfilingHoldLimit;
      defaultData.profiles[i].tpProfilingSlope = defaultsProfile[i].tpProfilingSlope;
      defaultData.profiles[i].tpProfilingSlopeShape = defaultsProfile[i].tpProfilingSlopeShape;
      defaultData.profiles[i].tpProfilingFlowRestriction = defaultsProfile[i].tpProfilingFlowRestriction;
      defaultData.profiles[i].tfProfileStart = defaultsProfile[i].tfProfileStart;
      defaultData.profiles[i].tfProfileEnd = defaultsProfile[i].tfProfileEnd;
      defaultData.profiles[i].tfProfileHold = defaultsProfile[i].tfProfileHold;
      defaultData.profiles[i].tfProfileHoldLimit = defaultsProfile[i].tfProfileHoldLimit;
      defaultData.profiles[i].tfProfileSlope = defaultsProfile[i].tfProfileSlope;
      defaultData.profiles[i].tfProfileSlopeShape = defaultsProfile[i].tfProfileSlopeShape;
      defaultData.profiles[i].tfProfilingPressureRestriction = defaultsProfile[i].tfProfilingPressureRestriction;
      // Profiling
      defaultData.profiles[i].profilingState = defaultsProfile[i].profilingState;
      defaultData.profiles[i].mfProfileState = defaultsProfile[i].mfProfileState;
      defaultData.profiles[i].mpProfilingStart = defaultsProfile[i].mpProfilingStart;
      defaultData.profiles[i].mpProfilingFinish = defaultsProfile[i].mpProfilingFinish;
      defaultData.profiles[i].mpProfilingSlope = defaultsProfile[i].mpProfilingSlope;
      defaultData.profiles[i].mpProfilingSlopeShape = defaultsProfile[i].mpProfilingSlopeShape;
      defaultData.profiles[i].mpProfilingFlowRestriction = defaultsProfile[i].mpProfilingFlowRestriction;
      defaultData.profiles[i].mfProfileStart = defaultsProfile[i].mfProfileStart;
      defaultData.profiles[i].mfProfileEnd = defaultsProfile[i].mfProfileEnd;
      defaultData.profiles[i].mfProfileSlope = defaultsProfile[i].mfProfileSlope;
      defaultData.profiles[i].mfProfileSlopeShape = defaultsProfile[i].mfProfileSlopeShape;
      defaultData.profiles[i].mfProfilingPressureRestriction = defaultsProfile[i].mfProfilingPressureRestriction;
      /*-----------------------OTHER-----------------*/
      defaultData.profiles[i].setpoint = defaultsProfile[i].setpoint;
      // Dose settings
      defaultData.profiles[i].stopOnWeightState = defaultsProfile[i].stopOnWeightState;
      defaultData.profiles[i].shotDose = defaultsProfile[i].shotDose;
      defaultData.profiles[i].shotStopOnCustomWeight = defaultsProfile[i].shotStopOnCustomWeight;
      defaultData.profiles[i].shotPreset = defaultsProfile[i].shotPreset;
    }
    // General brew settings
    defaultData.homeOnShotFinish = false;
    defaultData.brewDeltaState = true;
    defaultData.basketPrefill = false;
#ifdef BREW_PREHEAT
    defaultData.brewPreheat = 0;  //added brew preheat support 
#endif
    // System settings
#ifdef DREAMSTEAM_GUI
    defaultData.dreamSteamEnabled = true;
#endif
#ifndef HAVE_GAGGIA_V2
    defaultData.steamSetPoint = 155;
    defaultData.offsetTemp = 7;
#else
    defaultData.steamSetPoint = 130;
    defaultData.offsetTemp = 5;
#endif
#ifndef HAVE_GAGGIA_V2
    defaultData.hpwr = 550;
    defaultData.mainDivider = 5;
    defaultData.brewDivider = 3;
#else
    defaultData.hpwr = 1000;
    defaultData.mainDivider = 7;
    defaultData.brewDivider = 4;
#endif
    defaultData.powerLineFrequency = 50;
    defaultData.lcdSleep = defaultLcdSleepSeconds;
    defaultData.warmupState = false;
    defaultData.scalesF1 = 3920;
    defaultData.scalesF2 = 4210;
    defaultData.pumpFlowAtZero = 0.2225f;
    defaultData.ledState = true;
    defaultData.ledDisco = true;
    defaultData.ledR = 9;
    defaultData.ledG = 0;
    defaultData.ledB = 9;
    defaultData.ledW = 252;
    #ifdef EXTRA_OPTIONS
    defaultData.CoolingDown = true;
    defaultData.TimeOut = 0u;
    #endif
#ifndef HAVE_GAGGIA_V2
    #ifdef HAVE_PID
    defaultData.bGain = 42.0f;
    defaultData.bTimeConstant = 2000;
    defaultData.bDelay = 12;

    defaultData.PGain = 0.7f;
    defaultData.IGain = 29.0f;
    #endif
    #ifdef PREDICTIVE_POWER
    defaultData.HPower = 1200;
    defaultData.Preheat = 8000; //8 seconds preheat time
    defaultData.powerfactor = 34000 / 1200;
    #endif
#else
    #ifdef HAVE_PID
    defaultData.bGain = 31.5f;
    defaultData.bTimeConstant = 3500;
    defaultData.bDelay = 20;
    defaultData.PGain = 1.2f;
    defaultData.IGain = 27.0f;
    #endif
    #ifdef PREDICTIVE_POWER
    defaultData.HPower = 900;
    defaultData.Preheat = 12000; //12 seconds preheat time
    defaultData.powerfactor = 34000 / 900;
    #endif
#endif
    #ifdef PREDICTIVE_POWER
    defaultData.brewPreheat = true;
    for (uint8_t i = 0; i < MAX_PROFILES; i++)
    {
      for (uint8_t j = 0; j < FLOWDATA; j++) defaultData.flowData[i][j] = j < 30 ? 40 : 0;
    }
    #endif
    return defaultData;
  }

  bool loadCurrentEepromData() {
    eepromMetadata_t stored{};
    EEPROM.get(0, stored);
    if (stored.version != EEPROM_DATA_VERSION ||
        stored.versionTimestampXOR != (stored.timestamp ^ stored.version)) return false;
    memcpy(&eepromMetadata, &stored, sizeof(stored));
    return true;
  }

}


// Keep the stored layout and legacy loader compatible. The existing metadata
// only checks the header, so guard fields that affect indexing and actuation.
static bool hasUsableControlSettings(const eepromValues_t &values) {
  if (values.activeProfile >= MAX_PROFILES || values.hpwr == 0 ||
      values.steamSetPoint == 0 || values.steamSetPoint > 165 ||
      values.mainDivider == 0 || values.brewDivider == 0) return false;
  for (const auto &profile : values.profiles) {
    if (profile.setpoint == 0 || profile.setpoint > 165 ||
        !memchr(profile.name, '\0', sizeof(profile.name))) return false;
  }
#ifdef PREDICTIVE_POWER
  if (values.HPower == 0 || values.HPower > 3000) return false;
#endif
#ifdef HAVE_PID
  if (values.bTimeConstant == 0 || values.bTimeConstant > 10000 || values.bDelay > 100 ||
      !(values.bGain >= 0.0f && values.bGain <= 100.0f) ||
      !(values.PGain >= 0.0f && values.PGain <= 200.0f) ||
      !(values.IGain >= 0.0f && values.IGain <= 99.9f)) return false;
#endif
  return true;
}

static bool writeVerifiedEepromWord(uint16_t address, uint16_t expected) {
  const uint16_t status = EEPROM.write(address, expected);
  if (status != EEPROM_OK && status != FLASH_COMPLETE) {
    LOG_ERROR("EEPROM write failed at %u (status %u)", unsigned(address), unsigned(status));
    return false;
  }
  uint16_t stored;
  if (EEPROM.read(address, &stored) != EEPROM_OK || stored != expected) {
    LOG_ERROR("EEPROM verification failed at %u", unsigned(address));
    return false;
  }
  return true;
}

static bool persistEepromSettings(const eepromValues_t &values) {
  eepromMetadata_t candidate;
  memcpy(&candidate, &eepromMetadata, sizeof(candidate));
  if (candidate.version != EEPROM_DATA_VERSION ||
      memcmp(&candidate.values, &values, sizeof(values)) != 0) {
    memcpy(&candidate.values, &values, sizeof(values));
    candidate.version = EEPROM_DATA_VERSION;
    candidate.timestamp = millis();
    candidate.versionTimestampXOR = candidate.timestamp ^ candidate.version;
  }

  static_assert(offsetof(eepromMetadata_t, version) == 0, "EEPROM version must be the first word");
  static_assert(sizeof(candidate) % sizeof(uint16_t) == 0, "EEPROM layout must contain whole halfwords");
  const auto *candidateBytes = reinterpret_cast<const uint8_t*>(&candidate);
  const auto *cachedBytes = reinterpret_cast<const uint8_t*>(&eepromMetadata);

  // After a failed save, check the actual flash rather than trusting the RAM copy.
  const bool useCache = eepromCacheVerified;
  eepromCacheVerified = false;
  uint16_t storedVersion = eepromMetadata.version;
  if (!useCache) {
    const uint16_t status = EEPROM.read(0, &storedVersion);
    if (status == EEPROM_BAD_ADDRESS) storedVersion = UINT16_MAX;
    else if (status != EEPROM_OK) {
      LOG_ERROR("EEPROM version read failed (status %u)", unsigned(status));
      return false;
    }
  }

  for (uint16_t address = 1; address < sizeof(candidate) / sizeof(uint16_t); ++address) {
    const size_t offset = address * sizeof(uint16_t);
    uint16_t expected;
    memcpy(&expected, candidateBytes + offset, sizeof(expected));
    uint16_t stored;
    if (useCache) {
      memcpy(&stored, cachedBytes + offset, sizeof(stored));
      if (stored == expected) continue;
    } else {
      const uint16_t status = EEPROM.read(address, &stored);
      if (status == EEPROM_OK && stored == expected) continue;
      if (status != EEPROM_OK && status != EEPROM_BAD_ADDRESS) {
        LOG_ERROR("EEPROM read failed at %u (status %u)", unsigned(address), unsigned(status));
        return false;
      }
    }

    // Invalidate the version before changing any payload. A reboot during
    // the write then rejects the incomplete record using the existing layout.
    if (storedVersion != incompleteSaveVersion) {
      if (!writeVerifiedEepromWord(0, incompleteSaveVersion)) return false;
      storedVersion = incompleteSaveVersion;
    }
    if (!writeVerifiedEepromWord(address, expected)) return false;
  }

  // Publish the current version only after the remaining words are verified.
  if (storedVersion != candidate.version && !writeVerifiedEepromWord(0, candidate.version)) return false;

  memcpy(&eepromMetadata, &candidate, sizeof(candidate));
  eepromCacheVerified = true;
  return true;
}

EepromWriteResult eepromWrite(const eepromValues_t &eepromValuesNew) {
  const char* errMsg = "Data out of range";
  if (!hasUsableControlSettings(eepromValuesNew)) {
    LOG_ERROR(errMsg);
    return EepromWriteResult::InvalidValues;
  }
  /* Check various profile array values */
  for (int i = 0; i < MAX_PROFILES; i++) {
    if (eepromValuesNew.profiles[i].preinfusionFlowVol < 0.f
      || eepromValuesNew.profiles[i].mfProfileStart < 0.f
      || eepromValuesNew.profiles[i].mfProfileEnd < 0.f
      || eepromValuesNew.profiles[i].mpProfilingStart < 0.f
      || eepromValuesNew.profiles[i].mpProfilingFinish < 0.f
      || eepromValuesNew.profiles[i].setpoint < 1)
    {
      LOG_ERROR(errMsg);
      return EepromWriteResult::InvalidValues;
    }
  }
  /* Check various global values */
  if (eepromValuesNew.steamSetPoint < 1
    || eepromValuesNew.steamSetPoint > 165
    || eepromValuesNew.mainDivider < 1
    || eepromValuesNew.brewDivider < 1
    || !validLcdSleepTimeout(eepromValuesNew.lcdSleep)
    || !Calibration::validPumpFlow(eepromValuesNew.pumpFlowAtZero)
    || !Calibration::validScaleFactor(eepromValuesNew.scalesF1)
    || !Calibration::validScaleFactor(eepromValuesNew.scalesF2)
    #ifdef HAVE_PID
    || eepromValuesNew.bDelay > 100
    || eepromValuesNew.bTimeConstant > 10000
    || eepromValuesNew.bGain < 0.f
    || eepromValuesNew.bGain > 100.0f
    || eepromValuesNew.PGain < 0.0f
    || eepromValuesNew.PGain > 200.0f
    || eepromValuesNew.IGain < 0.0f
    || eepromValuesNew.IGain > 99.9f
    #endif
    #ifdef PREDICTIVE_POWER
    || eepromValuesNew.HPower > 3000
    || eepromValuesNew.Preheat > 40000
    #endif
    #ifdef HAVE_GAGGIA_V2
    || eepromValuesNew.TimeOut > 250
    #endif
    )
  {
    LOG_ERROR(errMsg);
    return EepromWriteResult::InvalidValues;
  }

  return persistEepromSettings(eepromValuesNew) ? EepromWriteResult::Saved : EepromWriteResult::StorageError;
}

static void restoreInvalidCalibration(eepromValues_t &values) {
  const bool validF1 = Calibration::validScaleFactor(values.scalesF1);
  const bool validF2 = Calibration::validScaleFactor(values.scalesF2);
  const bool validPump = Calibration::validPumpFlow(values.pumpFlowAtZero);
  if (validF1 && validF2 && validPump) return;

  // Older saves could contain an invalid calibration. Preserve the rest of
  // the loaded settings and restore only the affected fields before use.
  const eepromValues_t defaults = getEepromDefaults();
  if (!validF1) values.scalesF1 = defaults.scalesF1;
  if (!validF2) values.scalesF2 = defaults.scalesF2;
  if (!validPump) values.pumpFlowAtZero = defaults.pumpFlowAtZero;
  LOG_ERROR("Invalid EEPROM calibration restored to defaults");
}

void eepromInit(void) {
  eepromCacheVerified = false;

  //sets 0 to structures padding bytes
  memset(&eepromMetadata, 0, sizeof(eepromMetadata));

  // initialiaze defaults on memory
  eepromMetadata.values = getEepromDefaults();
  EEPROM.init();
  // read version
  uint16_t version;
  EEPROM.get(0, version);

  // load appropriate version (including current)
  bool readSuccess = false;
  if (version == incompleteSaveVersion) {
    LOG_ERROR("EEPROM save was interrupted");
  } else if (version < EEPROM_DATA_VERSION && legacyEepromDataLoaders[version] != nullptr) {
    readSuccess = (*legacyEepromDataLoaders[version])(eepromMetadata.values);
  }
  else {                                                          
    readSuccess = loadCurrentEepromData();
    defaultData = false;
  }

  readSuccess = readSuccess && hasUsableControlSettings(eepromMetadata.values);
  if (!readSuccess) {
    LOG_ERROR("SECU_CHECK FAILED! Applying defaults! eepromMetadata.version=%d", version);
    eepromMetadata.values = getEepromDefaults();
    defaultData = true;
  } else {
    restoreInvalidCalibration(eepromMetadata.values);
    // Older firmware could save 1 or 2 seconds. Recover only the sleep field.
    if (!validLcdSleepTimeout(eepromMetadata.values.lcdSleep)) {
      eepromMetadata.values.lcdSleep = defaultLcdSleepSeconds;
      LOG_ERROR("Invalid EEPROM LCD sleep timeout restored to default");
    }
  }

  if (!readSuccess || version != EEPROM_DATA_VERSION) {
    if (!persistEepromSettings(eepromMetadata.values)) {
      LOG_ERROR("Unable to persist EEPROM startup settings");
    }
  }
}

struct eepromValues_t eepromGetCurrentValues(void) {
  return eepromMetadata.values;
}
struct eepromValues_t eepromGetDefaultValues(void) {
  return getEepromDefaults();
}
