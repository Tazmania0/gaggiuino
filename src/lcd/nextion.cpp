/* 09:32 15/03/2023 - change triggering comment */
#include "lcd.h"
//#include "pindef.h"
#include "log.h"
#include <Arduino.h>
#ifdef ZERO_CROSS_LCD_DIAGNOSTIC
#include "../peripherals/pump.h"
#endif

EasyNex myNex(USART_LCD);
volatile NextionPage lcdCurrentPageId;
volatile NextionPage lcdLastCurrentPageId;


// https://github.com/SomeLucky1/LegoPCB/blob/release/stm32-blackpill/src/lcd/nextion.cpp
// decode/encode bit packing.
// format is wwwwwwsd rrrrrrrr gggggggg bbbbbbbb, where s = state, d = disco, r/g/b/w = colors
void lcdDecodeLedSettings(uint32_t code, bool &state, bool &disco, uint8_t &r, uint8_t &g, uint8_t &b, uint8_t &w) {
  state = (code & 0x02000000);
  disco = (code & 0x01000000);
  w     = (code & 0xFC000000) >> 24;
  r     = (code & 0x00FF0000) >> 16;
  g     = (code & 0x0000FF00) >> 8;
  b     = (code & 0x000000FF);
}

uint32_t lcdEncodeLedSettings(bool state, bool disco, uint8_t r, uint8_t g, uint8_t b, uint8_t w) {
  uint32_t code = 0u;
  code = code | (w & 0xFC);
  code = (code >> 1) | (state ? 0x01 : 0x00);
  code = (code << 1) | (disco ? 0x01 : 0x00);
  code = (code << 8) | (r & 0xFF);
  code = (code << 8) | (g & 0xFF);
  code = (code << 8) | (b & 0xFF);
  return code;
}

void lcdInit(void) {
  myNex.begin(115200);
  //try to send reset command first
  // myNex.writeStr("rest");

  while (!lcdCheckSerialInit("\x88\xFF\xFF\xFF", 4)) {
    LOG_VERBOSE("Connecting to Nextion LCD...");
    delay(5);
  }
  myNex.writeStr("splash.build_version.txt", AUTO_VERSION);
  lcdCurrentPageId = static_cast<NextionPage>(myNex.currentPageId);
  lcdLastCurrentPageId = static_cast<NextionPage>(myNex.currentPageId);
}

bool lcdCheckSerialInit(const char* expectedOutput, size_t expectedLen) {
  size_t receivedLen = 0;
  uint32_t timeout = millis() + 2000;
  bool reset = false;
  while (receivedLen < expectedLen) {
    //if 2000ms timeout expires and no valid bytes received try to reset Nextion
    if ((millis() > timeout) && (!reset) && (receivedLen < 1))
    {
      myNex.writeStr("rest");
      reset = true;
    }
    int receivedByte = myNex.readByte();
    if (receivedByte != -1) {
      if (receivedByte == expectedOutput[receivedLen]) {
        receivedLen++;
      }
      else {
        // Reset receivedLen if the received byte doesn't match
        receivedLen = 0;
        if ((millis() > timeout) && (!reset))
        {
          myNex.writeStr("rest");
          reset = true;
        }
      }
    }
  }

  // Serial output matches expected output
  return true;
}

void lcdListen(void) {
  myNex.NextionListen();
  lcdCurrentPageId = static_cast<NextionPage>(myNex.currentPageId);
}

void lcdWakeUp(void) {
  myNex.writeNum("sleep", 0);
}

void lcdUploadProfile(eepromValues_t &eepromCurrentValues) {
  // Highlight the active profile
  myNex.writeNum("pId", eepromCurrentValues.activeProfile + 1  /* 1-offset in nextion */);
  String buttonElemId = String("home.qPf") + (eepromCurrentValues.activeProfile + 1) + ".txt";
  myNex.writeStr(buttonElemId, ACTIVE_PROFILE(eepromCurrentValues).name);

  // Temp
  myNex.writeNum("sT.setPoint.val", ACTIVE_PROFILE(eepromCurrentValues).setpoint);
  // PI
  myNex.writeNum("piState", ACTIVE_PROFILE(eepromCurrentValues).preinfusionState);
  myNex.writeNum("piFlowState", ACTIVE_PROFILE(eepromCurrentValues).preinfusionFlowState);

  if(ACTIVE_PROFILE(eepromCurrentValues).preinfusionFlowState == 0) {
    myNex.writeNum("pi.piTime.val", ACTIVE_PROFILE(eepromCurrentValues).preinfusionSec);
    myNex.writeNum("pi.piFlow.val", ACTIVE_PROFILE(eepromCurrentValues).preinfusionPressureFlowTarget * 10.f);
    myNex.writeNum("pi.piBar.val", ACTIVE_PROFILE(eepromCurrentValues).preinfusionBar * 10.f);
  }
  else {
    myNex.writeNum("pi.piTime.val", ACTIVE_PROFILE(eepromCurrentValues).preinfusionFlowTime);
    myNex.writeNum("pi.piFlow.val", ACTIVE_PROFILE(eepromCurrentValues).preinfusionFlowVol * 10.f);
    myNex.writeNum("pi.piBar.val", ACTIVE_PROFILE(eepromCurrentValues).preinfusionFlowPressureTarget * 10.f);
  }
  myNex.writeNum("pi.piPumped.val", ACTIVE_PROFILE(eepromCurrentValues).preinfusionFilled/10.f);
  myNex.writeNum("piRPressure", ACTIVE_PROFILE(eepromCurrentValues).preinfusionPressureAbove);
  myNex.writeNum("pi.piAbove.val", ACTIVE_PROFILE(eepromCurrentValues).preinfusionWeightAbove * 10.f);

  // SOAK
  myNex.writeNum("skState", ACTIVE_PROFILE(eepromCurrentValues).soakState);

  if(ACTIVE_PROFILE(eepromCurrentValues).preinfusionFlowState == 0)
    myNex.writeNum("sk.skTime.val", ACTIVE_PROFILE(eepromCurrentValues).soakTimePressure);
  else
    myNex.writeNum("sk.skTime.val", ACTIVE_PROFILE(eepromCurrentValues).soakTimeFlow);

  myNex.writeNum("sk.skBar.val", ACTIVE_PROFILE(eepromCurrentValues).soakKeepPressure * 10.f);
  myNex.writeNum("sk.skFlow.val", ACTIVE_PROFILE(eepromCurrentValues).soakKeepFlow * 10.f);
  myNex.writeNum("sk.skBelow.val", ACTIVE_PROFILE(eepromCurrentValues).soakBelowPressure * 10.f);
  myNex.writeNum("sk.skAbv.val", ACTIVE_PROFILE(eepromCurrentValues).soakAbovePressure * 10.f);
  myNex.writeNum("sk.skWAbv.val", ACTIVE_PROFILE(eepromCurrentValues).soakAboveWeight * 10.f);
  // PI -> PF
  myNex.writeNum("sk.skRamp.val", ACTIVE_PROFILE(eepromCurrentValues).preinfusionRamp);
  myNex.writeNum("skCrv", ACTIVE_PROFILE(eepromCurrentValues).preinfusionRampSlope);
  // PROFILING
  // Adnvanced transition profile
  myNex.writeNum("paState", ACTIVE_PROFILE(eepromCurrentValues).tpState);
  myNex.writeNum("paType", ACTIVE_PROFILE(eepromCurrentValues).tpType);
  if(ACTIVE_PROFILE(eepromCurrentValues).tpType == 0) {
    myNex.writeNum("tp.tStart.val", ACTIVE_PROFILE(eepromCurrentValues).tpProfilingStart * 10.f);
    myNex.writeNum("tp.tEnd.val", ACTIVE_PROFILE(eepromCurrentValues).tpProfilingFinish * 10.f);
    myNex.writeNum("tp.tHold.val", ACTIVE_PROFILE(eepromCurrentValues).tpProfilingHold);
    myNex.writeNum("tp.hLim.val", ACTIVE_PROFILE(eepromCurrentValues).tpProfilingHoldLimit * 10.f);
    myNex.writeNum("tp.tSlope.val", ACTIVE_PROFILE(eepromCurrentValues).tpProfilingSlope);
    myNex.writeNum("paCrv", ACTIVE_PROFILE(eepromCurrentValues).tpProfilingSlopeShape);
    myNex.writeNum("tp.tLim.val", ACTIVE_PROFILE(eepromCurrentValues).tpProfilingFlowRestriction * 10.f);
  } else {
    myNex.writeNum("tp.tStart.val", ACTIVE_PROFILE(eepromCurrentValues).tfProfileStart * 10.f);
    myNex.writeNum("tp.tEnd.val", ACTIVE_PROFILE(eepromCurrentValues).tfProfileEnd * 10.f);
    myNex.writeNum("tp.tHold.val", ACTIVE_PROFILE(eepromCurrentValues).tfProfileHold);
    myNex.writeNum("tp.hLim.val", ACTIVE_PROFILE(eepromCurrentValues).tfProfileHoldLimit * 10.f);
    myNex.writeNum("tp.tSlope.val", ACTIVE_PROFILE(eepromCurrentValues).tfProfileSlope);
    myNex.writeNum("paCrv", ACTIVE_PROFILE(eepromCurrentValues).tfProfileSlopeShape);
    myNex.writeNum("tp.tLim.val", ACTIVE_PROFILE(eepromCurrentValues).tfProfilingPressureRestriction * 10.f);
  }
  // Main profile
  myNex.writeNum("ppState", ACTIVE_PROFILE(eepromCurrentValues).profilingState);
  myNex.writeNum("ppType", ACTIVE_PROFILE(eepromCurrentValues).mfProfileState);
  if(ACTIVE_PROFILE(eepromCurrentValues).mfProfileState == 0) {
    myNex.writeNum("pf.pStart.val", ACTIVE_PROFILE(eepromCurrentValues).mpProfilingStart * 10.f);
    myNex.writeNum("pf.pEnd.val", ACTIVE_PROFILE(eepromCurrentValues).mpProfilingFinish * 10.f);
    myNex.writeNum("pf.pSlope.val", ACTIVE_PROFILE(eepromCurrentValues).mpProfilingSlope);
    myNex.writeNum("pfCrv", ACTIVE_PROFILE(eepromCurrentValues).mpProfilingSlopeShape);
    myNex.writeNum("pf.pLim.val", ACTIVE_PROFILE(eepromCurrentValues).mpProfilingFlowRestriction * 10.f);
  } else {
    myNex.writeNum("pf.pStart.val", ACTIVE_PROFILE(eepromCurrentValues).mfProfileStart * 10.f);
    myNex.writeNum("pf.pEnd.val", ACTIVE_PROFILE(eepromCurrentValues).mfProfileEnd * 10.f);
    myNex.writeNum("pf.pSlope.val", ACTIVE_PROFILE(eepromCurrentValues).mfProfileSlope);
    myNex.writeNum("pfCrv", ACTIVE_PROFILE(eepromCurrentValues).mfProfileSlopeShape);
    myNex.writeNum("pf.pLim.val", ACTIVE_PROFILE(eepromCurrentValues).mfProfilingPressureRestriction * 10.f);
  }
  // Dose settings
  #ifndef USE_NEXTION_FLAGS
  myNex.writeNum("shotState", ACTIVE_PROFILE(eepromCurrentValues).stopOnWeightState);
  #else
 // lcdWakeUp();
  uint32_t flags = myNex.readNumber("flags");
  ACTIVE_PROFILE(eepromCurrentValues).stopOnWeightState ?  SET_BIT_VAL(flags,NextionFlags::stopOnWeightState): CLEAR_BIT_VAL(flags,NextionFlags::stopOnWeightState);
  myNex.writeNum("flags",flags);
  #endif
  myNex.writeNum("dS.numDose.val", ACTIVE_PROFILE(eepromCurrentValues).shotDose * 10.f);
  myNex.writeNum("shotPreset", ACTIVE_PROFILE(eepromCurrentValues).shotPreset);
  myNex.writeNum("dS.numDoseForced.val", ACTIVE_PROFILE(eepromCurrentValues).shotStopOnCustomWeight * 10.f);
}

// This is never called again after boot
void lcdUploadCfg(eepromValues_t &eepromCurrentValues) {
  // Profile names for all buttons
  myNex.writeStr("home.qPf1.txt", eepromCurrentValues.profiles[0].name);
  myNex.writeStr("home.qPf2.txt", eepromCurrentValues.profiles[1].name);
  myNex.writeStr("home.qPf3.txt", eepromCurrentValues.profiles[2].name);
  myNex.writeStr("home.qPf4.txt", eepromCurrentValues.profiles[3].name);
  myNex.writeStr("home.qPf5.txt", eepromCurrentValues.profiles[4].name);

  // More brew settings
  #ifndef USE_NEXTION_FLAGS
  myNex.writeNum("bckHome", eepromCurrentValues.homeOnShotFinish);
  myNex.writeNum("basketPrefill", eepromCurrentValues.basketPrefill);
  myNex.writeNum("deltaState", eepromCurrentValues.brewDeltaState);
  #ifdef PREDICTIVE_POWER
  myNex.writeNum("brewPreheat", eepromCurrentValues.brewPreheat);
  #endif
  #endif
  
   // System settings
#ifdef DREAMSTEAM_GUI
  myNex.writeNum("dreamSteam", eepromCurrentValues.dreamSteamEnabled);
#endif
  myNex.writeNum("sT.steamSetPoint.val", eepromCurrentValues.steamSetPoint);
  myNex.writeNum("sT.offSet.val", eepromCurrentValues.offsetTemp);
  myNex.writeNum("sT.hpwr.val", eepromCurrentValues.hpwr);
  #ifndef HAVE_PID
  myNex.writeNum("sT.mDiv.val", eepromCurrentValues.mainDivider);
  myNex.writeNum("sT.bDiv.val", eepromCurrentValues.brewDivider);
  #else
  //Smith predictor settings 
  myNex.writeNum("sT.bG.val", eepromCurrentValues.bGain * 10.0f);
  myNex.writeNum("sT.bTC.val", eepromCurrentValues.bTimeConstant);
  myNex.writeNum("sT.bD.val", eepromCurrentValues.bDelay);
  myNex.writeNum("sT.gT.val", eepromCurrentValues.PGain * 10.0f);
  myNex.writeNum("sT.iT.val", eepromCurrentValues.IGain * 100.0f);
  #endif
  #ifdef PREDICTIVE_POWER
  myNex.writeNum("sT.HP.val", eepromCurrentValues.HPower);
  myNex.writeNum("sT.prT.val", eepromCurrentValues.Preheat / 1000);
  #endif
  myNex.writeNum("sP.n1.val", eepromCurrentValues.lcdSleep);
  myNex.writeNum("sP.lc1.val", eepromCurrentValues.scalesF1);
  myNex.writeNum("sP.lc2.val", eepromCurrentValues.scalesF2);
  myNex.writeNum("sP.pump_zero.val", eepromCurrentValues.pumpFlowAtZero * 10000.f);

  char tmp[13];
  uint16_t writecnt = 0;
  EEPROM.erases(&writecnt);
  int check = snprintf(tmp, sizeof(tmp), "FLCNT\n %5u", writecnt);
  if (check > 0 && static_cast<unsigned int>(check) <= sizeof(tmp)) {
    myNex.writeStr("sP.cnt.txt", tmp);
  }
  #ifndef USE_NEXTION_FLAGS
  myNex.writeNum("warmupState", eepromCurrentValues.warmupState);
  #endif
  // Led
  myNex.writeNum("ledNum",
    lcdEncodeLedSettings(
      eepromCurrentValues.ledState,
      eepromCurrentValues.ledDisco,
      eepromCurrentValues.ledR,
      eepromCurrentValues.ledG,
      eepromCurrentValues.ledB,
      eepromCurrentValues.ledW
    )
  );
  #ifdef USE_NEXTION_FLAGS
  uint32_t flags = 0u;
  #ifndef PREDICTIVE_POWER //bit 6
  //flags = flags | 0b1000000; 
  SET_BIT_VAL(flags,NextionFlags::noPreheat);
  #else
  //flags = flags | 0b100000; //bit 5
  eepromCurrentValues.brewPreheat ?  SET_BIT_VAL(flags,NextionFlags::brewPreheat): flags;
  #endif 

  #ifndef HAVE_PID //bit 7
  // flags = flags | 0b10000000;
  SET_BIT_VAL(flags,NextionFlags::noPID);
  #endif
  //bit 4 
  eepromCurrentValues.basketPrefill ?  SET_BIT_VAL(flags,NextionFlags::basketPrefill): flags;
  //bit 3  
  eepromCurrentValues.brewDeltaState ?  SET_BIT_VAL(flags,NextionFlags::brewDeltaState): flags;
  //bit 2 
  eepromCurrentValues.homeOnShotFinish ?  SET_BIT_VAL(flags,NextionFlags::homeOnShotFinish): flags;
  //bit 1 shotState -- stopOnWeightState
  //myNex.writeNum("shotState", ACTIVE_PROFILE(eepromCurrentValues).stopOnWeightState);
  ACTIVE_PROFILE(eepromCurrentValues).stopOnWeightState ? SET_BIT_VAL(flags,NextionFlags::stopOnWeightState) : flags;
  //bit 0 -- warmupState, 
  // myNex.writeNum("warmupState", eepromCurrentValues.warmupState);
  eepromCurrentValues.warmupState ? SET_BIT_VAL(flags,NextionFlags::warmupState) : flags;
  #ifdef EXTRA_OPTIONS
  eepromCurrentValues.CoolingDown ? SET_BIT_VAL(flags,NextionFlags::CoolDown) : flags;
  #endif
  myNex.writeNum("flags",flags);
  #endif

  lcdUploadProfile(eepromCurrentValues);
}

void uploadPageCfg(eepromValues_t &eepromCurrentValues, SystemState &sys) {
  // Updating only page specific elements as necessary to speed up things and avoid needless writes.
  switch (lcdCurrentPageId) {
    case NextionPage::BrewPreinfusion:
      // PI
      myNex.writeNum("piState", ACTIVE_PROFILE(eepromCurrentValues).preinfusionState);
      myNex.writeNum("piFlowState", ACTIVE_PROFILE(eepromCurrentValues).preinfusionFlowState);

      if(ACTIVE_PROFILE(eepromCurrentValues).preinfusionFlowState == 0) {
        myNex.writeNum("pi.piTime.val", ACTIVE_PROFILE(eepromCurrentValues).preinfusionSec);
        myNex.writeNum("pi.piFlow.val", ACTIVE_PROFILE(eepromCurrentValues).preinfusionPressureFlowTarget * 10.f);
        myNex.writeNum("pi.piBar.val", ACTIVE_PROFILE(eepromCurrentValues).preinfusionBar * 10.f);
      }
      else {
        myNex.writeNum("pi.piTime.val", ACTIVE_PROFILE(eepromCurrentValues).preinfusionFlowTime);
        myNex.writeNum("pi.piFlow.val", ACTIVE_PROFILE(eepromCurrentValues).preinfusionFlowVol * 10.f);
        myNex.writeNum("pi.piBar.val", ACTIVE_PROFILE(eepromCurrentValues).preinfusionFlowPressureTarget * 10.f);
      }
      myNex.writeNum("pi.piPumped.val", ACTIVE_PROFILE(eepromCurrentValues).preinfusionFilled/10.f);
      myNex.writeNum("piRPressure", ACTIVE_PROFILE(eepromCurrentValues).preinfusionPressureAbove);
      myNex.writeNum("pi.piAbove.val", ACTIVE_PROFILE(eepromCurrentValues).preinfusionWeightAbove * 10.f);
      break;
    case NextionPage::BrewSoak:
      myNex.writeNum("skState", ACTIVE_PROFILE(eepromCurrentValues).soakState);

      if(ACTIVE_PROFILE(eepromCurrentValues).preinfusionFlowState == 0)
        myNex.writeNum("sk.skTime.val", ACTIVE_PROFILE(eepromCurrentValues).soakTimePressure);
      else
        myNex.writeNum("sk.skTime.val", ACTIVE_PROFILE(eepromCurrentValues).soakTimeFlow);

      myNex.writeNum("sk.skBar.val", ACTIVE_PROFILE(eepromCurrentValues).soakKeepPressure * 10.f);
      myNex.writeNum("sk.skFlow.val", ACTIVE_PROFILE(eepromCurrentValues).soakKeepFlow * 10.f);
      myNex.writeNum("sk.skBelow.val", ACTIVE_PROFILE(eepromCurrentValues).soakBelowPressure * 10.f);
      myNex.writeNum("sk.skAbv.val", ACTIVE_PROFILE(eepromCurrentValues).soakAbovePressure * 10.f);
      myNex.writeNum("sk.skWAbv.val", ACTIVE_PROFILE(eepromCurrentValues).soakAboveWeight * 10.f);
      // PI -> PF
      myNex.writeNum("sk.skRamp.val", ACTIVE_PROFILE(eepromCurrentValues).preinfusionRamp);
      myNex.writeNum("skCrv", ACTIVE_PROFILE(eepromCurrentValues).preinfusionRampSlope);
      break;
    case NextionPage::BrewProfiling:
      // PROFILING
      myNex.writeNum("ppState", ACTIVE_PROFILE(eepromCurrentValues).profilingState);
      myNex.writeNum("ppType", ACTIVE_PROFILE(eepromCurrentValues).mfProfileState);

      if(ACTIVE_PROFILE(eepromCurrentValues).mfProfileState == 0) {
        myNex.writeNum("pf.pStart.val", ACTIVE_PROFILE(eepromCurrentValues).mpProfilingStart * 10.f);
        myNex.writeNum("pf.pEnd.val", ACTIVE_PROFILE(eepromCurrentValues).mpProfilingFinish * 10.f);
        myNex.writeNum("pf.pSlope.val", ACTIVE_PROFILE(eepromCurrentValues).mpProfilingSlope);
        myNex.writeNum("pfCrv", ACTIVE_PROFILE(eepromCurrentValues).mpProfilingSlopeShape);
        myNex.writeNum("pf.pLim.val", ACTIVE_PROFILE(eepromCurrentValues).mpProfilingFlowRestriction * 10.f);
      } else {
        myNex.writeNum("pf.pStart.val", ACTIVE_PROFILE(eepromCurrentValues).mfProfileStart * 10.f);
        myNex.writeNum("pf.pEnd.val", ACTIVE_PROFILE(eepromCurrentValues).mfProfileEnd * 10.f);
        myNex.writeNum("pf.pSlope.val", ACTIVE_PROFILE(eepromCurrentValues).mfProfileSlope);
        myNex.writeNum("pfCrv", ACTIVE_PROFILE(eepromCurrentValues).mfProfileSlopeShape);
        myNex.writeNum("pf.pLim.val", ACTIVE_PROFILE(eepromCurrentValues).mfProfilingPressureRestriction * 10.f);
      }
      break;
    case NextionPage::BrewTransitionProfile:
      myNex.writeNum("paState", ACTIVE_PROFILE(eepromCurrentValues).tpState);
      myNex.writeNum("paType", ACTIVE_PROFILE(eepromCurrentValues).tpType);
      // Adnvanced transition profile
      if(ACTIVE_PROFILE(eepromCurrentValues).tpType == 0) {
        myNex.writeNum("tp.tStart.val", ACTIVE_PROFILE(eepromCurrentValues).tpProfilingStart * 10.f);
        myNex.writeNum("tp.tEnd.val", ACTIVE_PROFILE(eepromCurrentValues).tpProfilingFinish * 10.f);
        myNex.writeNum("tp.tHold.val", ACTIVE_PROFILE(eepromCurrentValues).tpProfilingHold);
        myNex.writeNum("tp.hLim.val", ACTIVE_PROFILE(eepromCurrentValues).tpProfilingHoldLimit * 10.f);
        myNex.writeNum("tp.tSlope.val", ACTIVE_PROFILE(eepromCurrentValues).tpProfilingSlope);
        myNex.writeNum("paCrv", ACTIVE_PROFILE(eepromCurrentValues).tpProfilingSlopeShape);
        myNex.writeNum("tp.tLim.val", ACTIVE_PROFILE(eepromCurrentValues).tpProfilingFlowRestriction * 10.f);
      } else {
        myNex.writeNum("tp.tStart.val", ACTIVE_PROFILE(eepromCurrentValues).tfProfileStart * 10.f);
        myNex.writeNum("tp.tEnd.val", ACTIVE_PROFILE(eepromCurrentValues).tfProfileEnd * 10.f);
        myNex.writeNum("tp.tHold.val", ACTIVE_PROFILE(eepromCurrentValues).tfProfileHold);
        myNex.writeNum("tp.hLim.val", ACTIVE_PROFILE(eepromCurrentValues).tfProfileHoldLimit * 10.f);
        myNex.writeNum("tp.tSlope.val", ACTIVE_PROFILE(eepromCurrentValues).tfProfileSlope);
        myNex.writeNum("paCrv", ACTIVE_PROFILE(eepromCurrentValues).tfProfileSlopeShape);
        myNex.writeNum("tp.tLim.val", ACTIVE_PROFILE(eepromCurrentValues).tfProfilingPressureRestriction * 10.f);
      }
      break;
    default:
      lcdUploadCfg(eepromCurrentValues);
      break;
  }
}

void lcdFetchProfileName(eepromValues_t::profile_t &profile, uint8_t index /* 0-offset */) {
  String buttonElemId = String("home.qPf") + (index + 1) + ".txt";
  snprintf(profile.name, sizeof(profile.name), "%s", myNex.readStr(buttonElemId).c_str());
}

void lcdFetchPreinfusion(eepromValues_t::profile_t &profile) {
  profile.preinfusionState = myNex.readNumber("piState");
  profile.preinfusionFlowState = lcdGetPreinfusionFlowState();

  if(profile.preinfusionFlowState == 0) {
    profile.preinfusionSec = myNex.readNumber("pi.piTime.val");
    profile.preinfusionPressureFlowTarget = myNex.readNumber("pi.piFlow.val") / 10.f;
    profile.preinfusionBar = myNex.readNumber("pi.piBar.val") / 10.f;
  }
  else {
    profile.preinfusionFlowTime = myNex.readNumber("pi.piTime.val");
    profile.preinfusionFlowVol = myNex.readNumber("pi.piFlow.val") / 10.f;
    profile.preinfusionFlowPressureTarget = myNex.readNumber("pi.piBar.val") / 10.f;
  }
  profile.preinfusionFilled = myNex.readNumber("pi.piPumped.val")*10.f;
  profile.preinfusionPressureAbove = myNex.readNumber("piRPressure");
  profile.preinfusionWeightAbove = myNex.readNumber("pi.piAbove.val") / 10.f;
}

void lcdFetchSoak(eepromValues_t::profile_t &profile) {
  // SOAK
  profile.soakState = myNex.readNumber("skState");

  if(profile.preinfusionFlowState == 0)
    profile.soakTimePressure = myNex.readNumber("sk.skTime.val");
  else
    profile.soakTimeFlow = myNex.readNumber("sk.skTime.val");

  profile.soakKeepPressure = myNex.readNumber("sk.skBar.val") / 10.f;
  profile.soakKeepFlow = myNex.readNumber("sk.skFlow.val") / 10.f;
  profile.soakBelowPressure = myNex.readNumber("sk.skBelow.val") / 10.f;
  profile.soakAbovePressure = myNex.readNumber("sk.skAbv.val") / 10.f;
  profile.soakAboveWeight = myNex.readNumber("sk.skWAbv.val") / 10.f;
  // PI -> PF
  profile.preinfusionRamp = myNex.readNumber("sk.skRamp.val");
  profile.preinfusionRampSlope = myNex.readNumber("skCrv");
}

void lcdFetchBrewProfile(eepromValues_t::profile_t &profile) {
  // PROFILING
  profile.profilingState = myNex.readNumber("ppState");
  profile.mfProfileState = lcdGetProfileFlowState();

  if(profile.mfProfileState == 0) {
    profile.mpProfilingStart = myNex.readNumber("pf.pStart.val") / 10.f;
    profile.mpProfilingFinish = myNex.readNumber("pf.pEnd.val") / 10.f;
    profile.mpProfilingSlope = myNex.readNumber("pf.pSlope.val");
    profile.mpProfilingSlopeShape = myNex.readNumber("pfCrv");
    profile.mpProfilingFlowRestriction = myNex.readNumber("pf.pLim.val") / 10.f;
  } else {
    profile.mfProfileStart = myNex.readNumber("pf.pStart.val") / 10.f;
    profile.mfProfileEnd = myNex.readNumber("pf.pEnd.val") / 10.f;
    profile.mfProfileSlope = myNex.readNumber("pf.pSlope.val");
    profile.mfProfileSlopeShape = myNex.readNumber("pfCrv");
    profile.mfProfilingPressureRestriction = myNex.readNumber("pf.pLim.val") / 10.f;
  }
}

void lcdFetchTransitionProfile(eepromValues_t::profile_t &profile) {
  profile.tpState = myNex.readNumber("paState");
  profile.tpType = lcdGetTransitionFlowState();

  if(profile.tpType == 0) {
    profile.tpProfilingStart = myNex.readNumber("tp.tStart.val") / 10.f;
    profile.tpProfilingFinish = myNex.readNumber("tp.tEnd.val") / 10.f;
    profile.tpProfilingHold = myNex.readNumber("tp.tHold.val");
    profile.tpProfilingHoldLimit = myNex.readNumber("tp.hLim.val") / 10.f;
    profile.tpProfilingSlope = myNex.readNumber("tp.tSlope.val");
    profile.tpProfilingSlopeShape = myNex.readNumber("paCrv");
    profile.tpProfilingFlowRestriction = myNex.readNumber("tp.tLim.val") / 10.f;
  } else {
    profile.tfProfileStart = myNex.readNumber("tp.tStart.val") / 10.f;
    profile.tfProfileEnd = myNex.readNumber("tp.tEnd.val") / 10.f;
    profile.tfProfileHold = myNex.readNumber("tp.tHold.val");
    profile.tfProfileHoldLimit = myNex.readNumber("tp.tLim.val") / 10.f;
    profile.tfProfileSlope = myNex.readNumber("tp.tSlope.val");
    profile.tfProfileSlopeShape = myNex.readNumber("paCrv");
    profile.tfProfilingPressureRestriction = myNex.readNumber("tp.tLim.val") / 10.f;
  }
}

void lcdFetchDoseSettings(eepromValues_t::profile_t &profile) {
  // DOse settings
  #ifndef USE_NEXTION_FLAGS
  profile.stopOnWeightState              = myNex.readNumber("shotState");
  #else
  profile.stopOnWeightState              = CHECK_BIT_VAL(myNex.readNumber("flags"),NextionFlags::stopOnWeightState);
  #endif
  profile.shotDose                       = myNex.readNumber("dS.numDose.val") / 10.f;
  profile.shotStopOnCustomWeight         = myNex.readNumber("dS.numDoseForced.val") / 10.f;
  profile.shotPreset                     = myNex.readNumber("shotPreset");
}

void lcdFetchTemp(eepromValues_t::profile_t &profile) {
  profile.setpoint       = myNex.readNumber("sT.setPoint.val");
}

/**
* Overwrites the entire profile in the index corresponding to
* the currently selected profile on the screen.
*/
void lcdFetchCurrentProfile(eepromValues_t & settings) {
  // Target save to the currently selected profile on screen (can be different from runningCfg on long press)
  settings.activeProfile = lcdGetSelectedProfile();
  eepromValues_t::profile_t *profile = &settings.profiles[settings.activeProfile];

  lcdFetchProfileName(*profile, settings.activeProfile);
  lcdFetchPreinfusion(*profile);
  lcdFetchSoak(*profile);
  lcdFetchBrewProfile(*profile);
  lcdFetchTransitionProfile(*profile);
  lcdFetchDoseSettings(*profile);
  lcdFetchTemp(*profile);
}

void lcdFetchBrewSettings(eepromValues_t &settings) {
  // More brew settings
  #ifndef USE_NEXTION_FLAGS
  settings.homeOnShotFinish               = myNex.readNumber("bckHome");
  settings.basketPrefill                  = myNex.readNumber("basketPrefill");
  settings.brewDeltaState                 = myNex.readNumber("deltaState");
  #ifdef PREDICTIVE_POWER
  settings.brewPreheat                    = myNex.readNumber("brewPreheat");
  #endif
  #else
  lcdWakeUp();
  uint32_t flags                          = myNex.readNumber("flags");
  settings.homeOnShotFinish               = CHECK_BIT_VAL(flags,NextionFlags::homeOnShotFinish);
  settings.basketPrefill                  = CHECK_BIT_VAL(flags,NextionFlags::basketPrefill);
  settings.brewDeltaState                 = CHECK_BIT_VAL(flags,NextionFlags::brewDeltaState);
  #ifdef PREDICTIVE_POWER
  settings.brewPreheat                    = CHECK_BIT_VAL(flags,NextionFlags::brewPreheat);
  #endif
  #endif

}

void lcdFetchBoiler(eepromValues_t& settings) {

  #ifdef DREAMSTEAM_GUI
  settings.dreamSteamEnabled              = myNex.readNumber("dreamSteam");
  #endif
  settings.steamSetPoint                  = myNex.readNumber("sT.steamSetPoint.val");
  settings.offsetTemp                     = myNex.readNumber("sT.offSet.val");
  settings.hpwr                           = myNex.readNumber("sT.hpwr.val");
  #ifndef HAVE_PID 
  settings.mainDivider = myNex.readNumber("sT.mDiv.val");
  settings.brewDivider = myNex.readNumber("sT.bDiv.val");
  #else
  float tempf = 0.0f;
  uint16_t temp = 0U;
  bool is_changed = false;
  tempf = settings.bGain;
  settings.bGain = myNex.readNumber("sT.bG.val") / 10.0f;
  is_changed = tempf != settings.bGain ? true : false;

  temp = settings.bTimeConstant;
  settings.bTimeConstant = myNex.readNumber("sT.bTC.val");
  is_changed = temp != settings.bTimeConstant ? true : false;


  temp = settings.bDelay;
  settings.bDelay = myNex.readNumber("sT.bD.val");
  is_changed = temp != settings.bDelay ? true : false;

  //update boiler model parameters
  //disable change of boiler model parameters estimator is getting confused
  //to check if turning pid off and on helps
  //if(is_changed) heaterControl.setEstimatorParameter(settings.bGain,settings.bTimeConstant,settings.bDelay);

  tempf = settings.PGain;
  settings.PGain = myNex.readNumber("sT.gT.val") / 10.0f;
  is_changed = tempf != settings.PGain ? true : false;

  tempf = settings.IGain;
  settings.IGain = myNex.readNumber("sT.iT.val") / 100.0f;
  is_changed = tempf != settings.IGain ? true : false;

  //update boiler model parameters
  if (is_changed) heaterControl.SetTunings(settings.PGain, settings.IGain, 0.0f);
  #endif
  #ifdef PREDICTIVE_POWER
  settings.HPower = myNex.readNumber("sT.HP.val");

  powerprofile.flowCapacity(settings.HPower);

  settings.powerfactor = 34000U / settings.HPower;

  settings.Preheat = myNex.readNumber("sT.prT.val") * 1000;
  #endif
}

void lcdFetchSystem(eepromValues_t &settings) {
  // System settings
  settings.lcdSleep                       = myNex.readNumber("sP.n1.val"); // nextion sleep var
  #ifndef USE_NEXTION_FLAGS
  settings.warmupState                    = myNex.readNumber("warmupState");
  #else
  settings.warmupState                    = CHECK_BIT_VAL(myNex.readNumber("flags"),NextionFlags::warmupState);
  #ifdef EXTRA_OPTIONS
  settings.CoolingDown                    = CHECK_BIT_VAL(myNex.readNumber("flags"),NextionFlags::CoolDown);
  #endif
  #endif
  settings.scalesF1                       = myNex.readNumber("sP.lc1.val");
  settings.scalesF2                       = myNex.readNumber("sP.lc2.val");
  settings.pumpFlowAtZero                 = myNex.readNumber("sP.pump_zero.val") / 10000.f;
}

void lcdFetchLed(eepromValues_t &settings) {
  // Led Settings
  uint32_t ledNum = myNex.readNumber("ledNum");
  lcdDecodeLedSettings(ledNum, settings.ledState, settings.ledDisco, settings.ledR, settings.ledG, settings.ledB, settings.ledW);
}

void lcdFetchPage(eepromValues_t &settings, NextionPage page, int targetProfile) {
  switch (page) {
    case NextionPage::BrewMore:
      lcdFetchBrewSettings(settings);
      break;
    case NextionPage::BrewPreinfusion:
      lcdFetchPreinfusion(settings.profiles[targetProfile]);
      break;
    case NextionPage::BrewSoak:
      lcdFetchSoak(settings.profiles[targetProfile]);
      break;
    case NextionPage::BrewProfiling:
      lcdFetchBrewProfile(settings.profiles[targetProfile]);
      break;
    case NextionPage::BrewTransitionProfile:
      lcdFetchTransitionProfile(settings.profiles[targetProfile]);
      break;
    case NextionPage::SettingsBoiler:
      lcdFetchTemp(settings.profiles[targetProfile]);
      lcdFetchBoiler(settings);
      break;
    case NextionPage::SettingsSystem:
      lcdFetchSystem(settings);
      break;
    case NextionPage::ShotSettings:
      lcdFetchDoseSettings(settings.profiles[targetProfile]);
      break;
    case NextionPage::Led:
      lcdFetchLed(settings);
      break;
    default:
      break;
  }
}

uint8_t lcdGetSelectedProfile(void) {
  uint8_t pId = 0;
  int attempts = 2;
  do {
    if (attempts-- <= 0) {
      lcdShowPopup((String("getProfile rekt: ") + pId).c_str());
      return 0;
    }
    pId = myNex.readNumber("pId");
  } while (pId < 1 || pId > 5);
  return pId - 1; /* 1-offset in nextion */
}

bool lcdGetPreinfusionFlowState(void) {
  return myNex.readNumber("piFlowState");
}

bool lcdGetProfileFlowState(void) {
  return myNex.readNumber("ppType");
}

bool lcdGetTransitionFlowState(void) {
  return myNex.readNumber("paType");
}

int lcdGetManualFlowVol(void) {
  return myNex.readNumber("h0.val");
}

int lcdGetHomeScreenScalesEnabled(void) {
  return myNex.readNumber("scEn.val");
}

int lcdGetSelectedOperationalMode(void) {
  return  myNex.readNumber("modeSelect");
}

int lcdGetDescaleCycle(void) {
  return myNex.readNumber("j0.val");
}

void lcdSetDescaleCycle(int cycle) {
  myNex.writeNum("j0.val", cycle);
}

void lcdSetPressure(float val) {
  myNex.writeNum("pressure.val", val);
}

void lcdSetUpTime(float val) {
  myNex.writeNum("systemUpTime", val);
}

void lcdSetTemperature(uint16_t val) {
  myNex.writeNum("currentTemp", val);
 // myNex.writeNum("n5.pco",64171);//2016 sys
}

void lcdSetTemperatureDecimal(uint16_t val) {
  myNex.writeNum("dE.val", val);
}
void lcdSetHeater(uint16_t val, NextionPage page) {
  switch (page)
  {
      case NextionPage::Home:
        myNex.writeNum("home.n5.pco",val);
        break;
      case NextionPage::BrewGraph:
     //    myNex.writeNum("brewGraph.x3.pco",val);
      myNex.writeNum("brewGraph.tGauge.pco",val);
        break; 
      case NextionPage::BrewManual:
        myNex.writeNum("bM.n1.pco",val);
        break;
      default:
        break; 
  }
} 

void lcdSetWeight(float val) {
  char tmp[6];
  int check = snprintf(tmp, sizeof(tmp), "%.1f", static_cast<double>(val));
  if (check > 0 && static_cast<unsigned int>(check) <= sizeof(tmp)) {
    strcat(tmp, "g");
    myNex.writeStr("weight.txt", tmp);
  }
}

void lcdSetFlow(int val) {
  myNex.writeNum("flow.val", val);
}

void lcdShowDebug(int val1, int val2) {
  myNex.writeNum("debug1",val1);
  myNex.writeNum("debug2",val2);
}

#ifdef ZERO_CROSS_LCD_DIAGNOSTIC
void lcdShowZeroCrossRate() {
  const uint32_t now = millis();
  const uint32_t events = getZeroCrossEvents();
  static uint32_t lastUpdate = now;
  static uint32_t lastEvents = events;
  const uint32_t elapsed = now - lastUpdate;
  if (elapsed < 1000u) return;

  const uint32_t edges = events - lastEvents;
  lastUpdate = now;
  lastEvents = events;
  const unsigned long rate = (1000ULL * edges + elapsed / 2) / elapsed;
  char command[72];
  snprintf(command, sizeof(command), "xstr 0,0,84,14,0,WHITE,BLACK,0,1,1,\"ZC %lu/s\"", rate);
  myNex.writeStr(command);
}
#endif

void lcdShowPopup(const char *msg) {
  static unsigned int timer;
  if(millis() > timer + 1150) {
    myNex.writeStr("popupMSG.t0.txt", msg);
    myNex.writeStr("page popupMSG");
    timer = millis();
  }
}

void lcdSetTankWaterLvl(uint16_t val) {
  myNex.writeNum("j0.val", val);
}
void lcdTargetState(int val) {
  myNex.writeNum("targetState", val);
}

void lcdBrewTimerStart(void) {
  myNex.writeNum("timerState", 1);
}

void lcdBrewTimerStop(void) {
  myNex.writeNum("timerState", 0);
}

void lcdSetBrewTimer(int seconds) {
  myNex.writeNum("activeBrewTime", seconds);
}

#ifdef EXTRA_PUCK_DATA
void lcdSetPuckData(NextionPage page, const SensorState& state)
{
    //testing 
  if (page != NextionPage::BrewGraph) return;
  char tmp[60];
  int check;

  #ifdef HAVE_GAGGIA_V2
  const int heaterPowerPercent = constrain((int)roundf(state.heaterPower), 0, 100);
  check = snprintf(tmp, sizeof(tmp), "xstr 220,00,57,13,0,WHITE,BLACK,0,1,1,\"H%d%%\"",
                  heaterPowerPercent);
  if (check > 0 && static_cast<unsigned int>(check) <= sizeof(tmp)) {
    myNex.writeStr(tmp);
  }

  if (state.flowstartCondition == flowstart::noflow) {
    const int puckResistance = constrain((int)roundf(state.puckResistance), 0, 9999);
    check = snprintf(tmp, sizeof(tmp), "xstr 220,14,57,13,0,WHITE,BLACK,0,1,1,\"R%d\"", puckResistance);
  }
  else {
    const int flowStartWater = constrain((int)roundf(state.flowStartWaterPumped), 0, 99);
    check = snprintf(tmp, sizeof(tmp), "xstr 220,14,57,13,0,WHITE,BLACK,0,1,1,\"V%d\"", flowStartWater);
  }
  if (check > 0 && static_cast<unsigned int>(check) <= sizeof(tmp)) {
    myNex.writeStr(tmp);
  }

  const int waterPumpedInShot = constrain((int)roundf(state.waterPumpedInShot), 0, 999);
  check = snprintf(tmp, sizeof(tmp), "xstr 220,28,57,13,0,WHITE,BLACK,0,1,1,\"%1d:W%03d\"",
                  state.flowstartCondition, waterPumpedInShot);
  #else
  if(state.puckResistance < 1100.0f) 
  {
    check = snprintf(tmp, sizeof(tmp), "xstr 220,00,57,13,0,YELLOW,BLACK,0,1,1,\"R%d\"", (int)state.puckResistance);
  }
  else
  {
    check = snprintf(tmp, sizeof(tmp), "xstr 220,00,57,13,0,WHITE,BLACK,0,1,1,\"R%d\"", (int)state.puckResistance);
  }
  if (check > 0 && static_cast<unsigned int>(check) <= sizeof(tmp)) {
    myNex.writeStr(tmp);
  }

  check = snprintf(tmp, sizeof(tmp), "xstr 220,14,57,13,0,WHITE,BLACK,0,1,1,\"T%03d\"",
                  (int)constrain(fabsf(state.truePuckResistance) * 1000.0f, 0.0f, 999.0f));
  if (check > 0 && static_cast<unsigned int>(check) <= sizeof(tmp)) {
    myNex.writeStr(tmp);
  }

  check = snprintf(tmp, sizeof(tmp), "xstr 220,28,57,13,0,WHITE,BLACK,0,1,1,\"%1d\"",
                  state.flowstartCondition);
  #endif
  if (check > 0 && static_cast<unsigned int>(check) <= sizeof(tmp)) {
    myNex.writeStr(tmp);
  }
}
#endif

void lcdWarmupStateStop(void) {
  #ifdef USE_NEXTION_FLAGS
  //without delay flags does not update properly 
  delay(50);
  uint32_t flags = myNex.readNumber("flags");
  CLEAR_BIT_VAL(flags,NextionFlags::warmupState);
  myNex.writeNum("flags",flags);
  #else
  myNex.writeNum("warmupState", 0);
  #endif
}
#ifdef PREDICTIVE_POWER
/* Plots recorderd flow data in profile preview page*/
void  lcdSendFlowData(eepromValues_t& settings) {
  uint8_t flowSent;
  //check if we are at correct page and FD variable is initialized with proper value
  flowSent = myNex.readNumber("FD.val");
  if ((flowSent == 0))
  {
    USART_LCD.flush();
    uint16_t rowdata = 0;
    uint8_t receivedbytes = 0;
    char tmp[10];
    //Transparent mode acknowledgment from Nextion
    char TM[4] = { 0xFE,0xFF,0xFF,0xFF };
    //Waveform 1,chanel 2, 320bytes
    USART_LCD.write("addt 1,2,320\xFF\xFF\xFF");
    USART_LCD.flush();
    //Check for readiness  
    while (receivedbytes < 4)
    {
      if (myNex.readByte() == TM[receivedbytes])
        receivedbytes++;
    }
    for (uint8_t i = 0; (i < FLOWDATA) && (rowdata < 320); i++, rowdata += 8)
    { //sends flow data zero hold 
      //every point is approximately 250ms 
      memset(&tmp, settings.flowData[settings.activeProfile][i] >> 2, 8);
      USART_LCD.write(tmp, 8);
    }
     //exit transparent mode 
    TM[0] = 0xFD;
    receivedbytes = 0;
    while (receivedbytes < 4)
    {
      if (myNex.readByte() == TM[receivedbytes])
        receivedbytes++;
    }
    //mark data sent 
    myNex.writeNum("FD.val", 1);
  }
  //flush serial buffer 
  USART_LCD.flush();
}
#endif

#ifdef HAVE_GAGGIA_V2
/* Disable Flush page for Gaggia v2 */
void disableFlush()
{
  if(myNex.currentPageId == static_cast<int>(NextionPage::Flush))
  {
    myNex.writeStr("page cleanDescale");
    myNex.writeStr("vis b1,0");
    //avoid flickering during page update
    delay(10);
  }
}
#endif

#ifdef PREDICTIVE_POWER
void lcdWriteVolumeError(uint8_t error)
{
  char tmp[60];
  if (lcdCurrentPageId == NextionPage::BrewGraph) {
    const char *color = error < 8 ? "WHITE" : "YELLOW";
    unsigned int check = snprintf(tmp, sizeof(tmp), "xstr 220,00,57,13,0,%s,BLACK,0,1,1,\"E=%3u%%\"", color, error);
    if (check > 0 && check < sizeof(tmp)) {
      myNex.writeStr(tmp);
    }
  } else if (error > 8) {
    unsigned int check = snprintf(tmp, sizeof(tmp), "Volume error %2u%%.\\rConsider parameters save!", error);
    if (check > 0 && check < sizeof(tmp)) {
      lcdShowPopup(tmp);
    }
  }
}
#endif
void trigger1(void) { lcdSaveSettingsTrigger(); }
void trigger2(void) { lcdScalesTareTrigger(); }
void trigger3(void) { lcdHomeScreenScalesTrigger(); }
void trigger4(void) { lcdBrewGraphScalesTareTrigger(); }
void trigger6(void) { lcdRefreshElementsTrigger(); }
void trigger7(void) { lcdQuickProfileSwitch(); }
void trigger8(void) { lcdSaveProfileTrigger(); }
void trigger9(void) { lcdResetSettingsTrigger(); }
void trigger10(void) { lcdLoadDefaultProfileTrigger(); }
#ifdef PREDICTIVE_POWER
void trigger11(void) { lcdSaveFlowDataTrigger(); }
#endif
