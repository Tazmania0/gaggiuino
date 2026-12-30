/* 09:32 15/03/2023 - change triggering comment */
#ifndef LCD_H
#define LCD_H

#include <EasyNextionLibrary.h>
#include "eeprom_data/eeprom_data.h"
#include "../../lib/Common/system_state.h"
#include "EEPROM.h"
#ifdef EXTRA_PUCK_DATA
#include "sensors_state.h"
#endif

enum class NextionPage: byte {
  /* 00 */ Home,
  /* 01 */ BrewPreinfusion,
  /* 02 */ BrewSoak,
  /* 03 */ BrewProfiling,
  /* 04 */ BrewManual,
  /* 05 */ Flush,
  /* 06 */ Descale,
  /* 07 */ SettingsBoiler,
  /* 08 */ SettingsSystem,
  /* 09 */ BrewGraph,
  /* 0A */ BrewMore,
  /* 0B */ ShotSettings,
  /* 0C */ BrewTransitionProfile,
  /* 0D */ GraphPreview,
  /* 0E */ KeyboardNumeric,
  /* 0F */ Led,
  Unknown = 0xFF
};

extern volatile NextionPage lcdCurrentPageId;
extern volatile NextionPage lcdLastCurrentPageId;

bool lcdInit(void);
bool lcdCheckSerialInit(const char* expectedOutput, size_t expectedLen);
void lcdUploadProfile(eepromValues_t &eepromCurrentValues);
void lcdUploadCfg(eepromValues_t &eepromCurrentValues);
void uploadPageCfg(eepromValues_t &eepromCurrentValues, SystemState &sys);
void lcdListen(void);
bool lcdServiceControlFault(const char *message);
bool lcdNeedsRestore();
bool lcdRestoreAfterReset(eepromValues_t &runningSettings);
void lcdWakeUp(void);

void lcdPollLedPreview(eepromValues_t &settings, bool enabled);
enum class LcdSettingsResult { Pending, Ready, Failed, Cancelled };
struct LcdPageValues {
  int scalesEnabled = -1;
  int mode = -1;
};
uint32_t lcdPageGeneration();
uint32_t lcdTouchPageGeneration();
bool lcdStartSettingsRead(NextionPage page, int targetProfile, bool fullProfile = false);
LcdSettingsResult lcdPollSettingsRead(eepromValues_t &settings, LcdPageValues *pageValues = nullptr);
void lcdCancelSettingsRead();
int lcdGetSelectedProfile(void);
// Return false without changing flow when the type reply is invalid or stale.
bool lcdGetPreinfusionFlowState(bool &flow);
bool lcdGetProfileFlowState(bool &flow);
bool lcdGetTransitionFlowState(bool &flow);
// Refresh from Home when available and keep the last valid value on read failure.
void lcdUpdateHomeScreenScalesEnabled(bool &enabled);
#ifdef ZERO_CROSS_LCD_DIAGNOSTIC
void lcdShowZeroCrossRate();
#endif
int lcdGetSelectedOperationalMode(bool retry = false);
// Manual slider value in tenths of a milliliter per second, or -1 if invalid.
int lcdGetManualFlowVol(void);
void lcdCancelManualFlowRead();
bool lcdNumberReadBusy();
int lcdGetDescaleCycle(void);

void lcdSetDescaleCycle(int cycle);
void lcdSetPressure(float val);
void lcdSetTemperature(uint16_t val);
void lcdSetHeater(uint16_t val, NextionPage page);
void lcdSetTemperatureDecimal(uint16_t val);
void lcdTargetState(int val);
void lcdSetWeight(float val);
void lcdSetFlow(int val);
void lcdSetUpTime(uint32_t seconds);
void lcdSetTankWaterLvl(uint16_t val);

void lcdShowDebug(int val1, int val2);
void lcdShowPopup(const char *msg);

void lcdBrewTimerStart(void);
void lcdBrewTimerStop(void);
void lcdSetBrewTimer(int seconds);
void lcdWarmupStateStop(void);

#ifdef PREDICTIVE_POWER
void lcdSendFlowData(const eepromValues_t &settings);
void  lcdWriteVolumeError(uint8_t flowerror);
#endif 
#ifdef HAVE_GAGGIA_V2
void disableFlush();
#endif
#ifdef EXTRA_PUCK_DATA
void lcdSetPuckData(NextionPage page, const SensorState& state);
#endif
/* Triggers */
void lcdSaveSettingsTrigger(void);
void lcdScalesTareTrigger(void);
void lcdHomeScreenScalesTrigger(void);
void lcdBrewGraphScalesTareTrigger(void);
void lcdRefreshElementsTrigger(void);
void lcdQuickProfileSwitch(void);
void lcdSaveProfileTrigger(void);
void lcdResetSettingsTrigger(void);
void lcdLoadDefaultProfileTrigger(void);
void lcdSaveFlowDataTrigger(void);

//Macro to set nth-bit
/* 
Set single bit at pos to '1' by generating a mask
in the proper bit location and ORing (|) x with the mask. 
*/
#define SET_BIT_VAL(x, pos) (x |= (1U << pos))

//Macro to clear nth-bit
/* 
Set single bit at pos to '0' by generating a mask
in the proper bit location and Anding x with the mask. 
*/
#define CLEAR_BIT_VAL(x, pos) (x &= (~(1U<< pos)))

//Macro to toggle nth-bit
/*
Set single bit at pos to '1' by generating a mask
in the proper bit location and ex-ORing x with the mask. 
*/
#define TOGGLE_BIT_VAL(x, pos) x ^= (1U<< pos)

//Macro to check nth-bit
/*
Set single bit at pos to '1' by generating a mask
in the proper bit location and Anding x with the mask.
It evaluates 1 if a bit is set otherwise 0.
*/
#define CHECK_BIT_VAL(x, pos) (x & (1UL << pos) )

enum NextionFlags 
{
  warmupState = 0,
  stopOnWeightState,
  homeOnShotFinish,
  brewDeltaState,
  basketPrefill,
  brewPreheat,
  noPreheat,
  noPID
  #ifdef EXTRA_OPTIONS
  ,CoolDown
  #endif
};
#endif
