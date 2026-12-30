/* 09:32 15/03/2023 - change triggering comment */
#include "lcd.h"
//#include "pindef.h"
#include "log.h"
#include "utils.h"
#include <Arduino.h>
#ifdef ZERO_CROSS_LCD_DIAGNOSTIC
#include "../peripherals/pump.h"
#endif

EasyNex myNex(USART_LCD);
volatile NextionPage lcdCurrentPageId;
volatile NextionPage lcdLastCurrentPageId;

namespace {
using TouchHandler = void (*)();

struct TouchEvent {
  TouchHandler handler;
  int pageId;
  uint32_t pageGeneration;
};

constexpr uint8_t touchQueueSize = 8;
TouchEvent touchQueue[touchQueueSize];
uint8_t touchHead = 0;
uint8_t touchCount = 0;
bool touchQueueOverflow = false;
uint32_t restoredGeneration = 0;
uint32_t touchPageGeneration = 0;

struct ManualFlowSample {
  int value = -1;
  uint32_t requestedAt = 0;
  uint32_t sampleAt = 0;
  bool requested = false;
};
ManualFlowSample manualFlow;

struct LedPreviewRead {
  bool pending = false;
  uint32_t pageGeneration = 0;
  uint32_t sample = UINT32_MAX;
};
LedPreviewRead ledPreview;

struct SettingsRead {
  enum class Reply { None, Number, Name };
  static constexpr uint8_t capacity = 48;
  uint32_t values[capacity];
  bool valid[capacity];
  char name[PROFILE_NAME_LENGTH];
  char nameComponent[sizeof("home.qPf1.txt")];
  const char *nextNumber = nullptr;
  NextionPage page;
  int targetProfile;
  uint32_t pageGeneration;
  uint32_t startedAt;
  uint8_t count = 0;
  uint8_t cursor = 0;
  bool active = false;
  bool fullProfile;
  bool wantName = false;
  bool nameRead = false;
  bool nameValid = false;
  Reply awaiting = Reply::None;
};
SettingsRead settingsRead{};

void queueTouch(TouchHandler handler) {
  // Keep the controller action outside the library callback. EasyNextion
  // also defers any touch it receives while waiting for a get reply.
  if (lcdNeedsRestore()) return;
  if (touchCount == touchQueueSize) {
    touchQueueOverflow = true;
    return;
  }
  const uint8_t tail = (touchHead + touchCount) % touchQueueSize;
  touchQueue[tail] = {handler, myNex.currentPageId, myNex.pageGeneration()};
  ++touchCount;
}
}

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

bool lcdInit(void) {
  myNex.begin(115200);
  //try to send reset command first
  // myNex.writeStr("rest");

  if (!lcdCheckSerialInit("\x88\xFF\xFF\xFF", 4)) {
    // A cold or already-running display may need one reset to send its startup frame.
    myNex.writeStr("rest");
    if (!lcdCheckSerialInit("\x88\xFF\xFF\xFF", 4)) return false;
  }
  myNex.writeStr("splash.build_version.txt", AUTO_VERSION);
  lcdCurrentPageId = static_cast<NextionPage>(myNex.currentPageId);
  lcdLastCurrentPageId = static_cast<NextionPage>(myNex.currentPageId);
  return true;
}

bool lcdCheckSerialInit(const char* expectedOutput, size_t expectedLen) {
  size_t receivedLen = 0;
  const uint32_t started = millis();
  while (millis() - started < 2000) {
    const int receivedByte = myNex.readByte();
    if (receivedByte < 0) continue;
    if (receivedByte == static_cast<uint8_t>(expectedOutput[receivedLen])) {
      if (++receivedLen == expectedLen) return true;
    } else {
      receivedLen = receivedByte == static_cast<uint8_t>(expectedOutput[0]) ? 1 : 0;
    }
  }
  return false;
}

void lcdListen(void) {
  // Service queued events before parsing another frame. Run at most one
  // action per call so a burst of touches doesn't run as one long batch.
  // Keep receiving while a background get owns the reply channel.
  if (touchCount == 0 || ledPreview.pending || settingsRead.active) myNex.NextionListen();
  lcdCurrentPageId = static_cast<NextionPage>(myNex.currentPageId);
  if (lcdNeedsRestore()) {
    touchHead = touchCount = 0;
    touchQueueOverflow = false;
    ledPreview = LedPreviewRead{};
    return;
  }
  if (ledPreview.pending && !myNex.numberChannelBusy()) {
    ledPreview.pending = false;
    uint32_t value;
    if (myNex.takeNumberResult(value) && lcdCurrentPageId == NextionPage::Led &&
        ledPreview.pageGeneration == myNex.pageGeneration()) {
      ledPreview.sample = value;
    }
  }
  // A queued Save can issue its own get as soon as the preview reply is
  // consumed or drained. Never apply a preview captured before the action.
  if (ledPreview.pending || settingsRead.active) return;
  if (touchCount != 0) {
    ledPreview.sample = UINT32_MAX;
    const TouchEvent event = touchQueue[touchHead];
    touchHead = (touchHead + 1) % touchQueueSize;
    --touchCount;
    // Drop actions after navigation to avoid applying a delayed touch to
    // a different settings page or profile.
    if (event.pageId == myNex.currentPageId) {
      touchPageGeneration = event.pageGeneration;
      event.handler();
    }
    lcdCurrentPageId = static_cast<NextionPage>(myNex.currentPageId);
  }
  if (touchQueueOverflow) {
    touchQueueOverflow = false;
    LOG_ERROR("Nextion touch queue full; dropped incoming touch");
  }
}

bool lcdServiceControlFault(const char *message) {
  static bool notified = false;
  static uint32_t notifiedGeneration = 0;
  static uint32_t popupPageGeneration = 0;
  if (!notified) {
    lcdCancelSettingsRead();
    myNex.cancelNumberRead();
    ledPreview = LedPreviewRead{};
  }

  // Process transport frames during the fault, but never execute any
  // queued HMI actions until the controller is restarted.
  myNex.discardPendingTouches();
  myNex.NextionListen();
  touchHead = touchCount = 0;
  touchQueueOverflow = false;
  lcdCurrentPageId = static_cast<NextionPage>(myNex.currentPageId);

  const uint32_t generation = myNex.readyGeneration();
  // After a display restart, let Home load before showing the fault again.
  // Keep the popup's normal return behavior so Home can still show uptime.
  if (myNex.currentPageId < 0) return false;
  if (!notified || notifiedGeneration != generation) {
    myNex.writeNum("timerState", 0);
    myNex.writeStr("popupMSG.t0.txt", message);
    myNex.writeStr("page popupMSG");
    popupPageGeneration = myNex.pageGeneration();
    notifiedGeneration = generation;
    notified = true;
    return false;
  }
  // The popup sends no page notification. Wait for the next page before
  // writing the page-local temperature decimal component.
  if (myNex.pageGeneration() == popupPageGeneration) return false;
  return lcdCurrentPageId == NextionPage::Home || lcdCurrentPageId == NextionPage::BrewManual ||
         lcdCurrentPageId == NextionPage::BrewGraph;
}

bool lcdNeedsRestore() {
  return myNex.readyGeneration() != restoredGeneration;
}

bool lcdRestoreAfterReset(eepromValues_t &runningSettings) {
  if (!lcdNeedsRestore() || myNex.currentPageId < 0) return false;
  // Wait for a page notification after splash, then retry sparingly if
  // communication is still unreliable.
  constexpr uint32_t retryIntervalMs = 1000;
  const uint32_t now = millis();
  static uint32_t lastAttempt = now - retryIntervalMs;
  if (now - lastAttempt < retryIntervalMs) return false;
  lastAttempt = now;

  const uint32_t generation = myNex.readyGeneration();
  lcdWakeUp();
  lcdUploadCfg(runningSettings);
  if (myNex.readyGeneration() != generation) return false;
  myNex.writeStr("page home");
  const uint32_t selected = myNex.readNumber("pId");
  if (myNex.readyGeneration() != generation ||
      myNex.currentPageId != static_cast<int>(NextionPage::Home) ||
      selected != runningSettings.activeProfile + 1U) return false;

  // The next page refresh may read Home's mode and visibility, but must
  // not import the settings from whichever page preceded the reset.
  myNex.discardPendingTouches();
  restoredGeneration = generation;
  lcdCurrentPageId = NextionPage::Home;
  lcdLastCurrentPageId = NextionPage::Unknown;
  return true;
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
  // Change only the stop-on-weight bit on the display. This preserves other
  // flags and avoids losing the update when a get reply is missing.
  static_assert(NextionFlags::stopOnWeightState == 1, "Stop-on-weight masks assume bit one");
  myNex.writeStr(ACTIVE_PROFILE(eepromCurrentValues).stopOnWeightState
                  ? "flags|=0x00000002" : "flags&=0xFFFFFFFD");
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
  // Send signed decimal literals for the Nextion Number fields.
  myNex.writeStr(String("sP.lc1.val=") + eepromCurrentValues.scalesF1);
  myNex.writeStr(String("sP.lc2.val=") + eepromCurrentValues.scalesF2);
  // Round to the nearest XFloat unit to preserve the value on a save round trip.
  myNex.writeNum("sP.pump_zero.val",
                static_cast<uint32_t>(eepromCurrentValues.pumpFlowAtZero * Calibration::pumpFlowUnits + 0.5f));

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

static bool readingSettings = false;
static bool settingsReadFailed = false;
static int readSelectedProfile();

static bool tryReadSetting(const char *component, uint32_t &value) {
  if (readingSettings) {
    if (settingsReadFailed) return false;
    if (settingsRead.cursor < settingsRead.count) {
      const uint8_t index = settingsRead.cursor++;
      if (settingsRead.valid[index]) {
        value = settingsRead.values[index];
        return true;
      }
    } else if (settingsRead.count < SettingsRead::capacity) {
      settingsRead.nextNumber = component;
    }
    settingsReadFailed = true;
    return false;
  }
  return myNex.readNumber(component, value);
}

static uint32_t readSetting(const char *component) {
  uint32_t value;
  if (!tryReadSetting(component, value)) return 0;
  if (value != UINT32_MAX) return value;
  // Retain the existing all-bits-set rejection for unsigned settings.
  if (readingSettings) settingsReadFailed = true;
  return 0;
}

static uint32_t readSettingInRange(const char *component, uint32_t minValue, uint32_t maxValue) {
  const uint32_t value = readSetting(component);
  // Validate the wire value before conversion. A negative Nextion integer or
  // an oversized value could otherwise wrap into a valid controller setting.
  if (value < minValue || value > maxValue) {
    settingsReadFailed = true;
    return 0;
  }
  return value;
}

static int32_t readScaleFactor(const char *component) {
  uint32_t raw;
  if (!tryReadSetting(component, raw)) return 0;
  // Interpret the same four reply bytes as a signed Nextion Number.
  int32_t value;
  memcpy(&value, &raw, sizeof(value));
  if (Calibration::validScaleFactor(value)) return value;
  settingsReadFailed = true;
  return 0;
}

static float readProfilePressure(const char *component) {
  // The controller's pressure sensor conversion is calibrated for 0–12 bar.
  return readSettingInRange(component, 0, 120) / 10.f;
}

static float readProfileFlow(const char *component) {
  // Use the same 0–13 mL/s range as the manual-flow slider.
  return readSettingInRange(component, 0, 130) / 10.f;
}

static float readProfileWeight(const char *component) {
  // XFloat replies encode signed tenths of a gram. Reject negative
  // values before scaling so they cannot become unreachable thresholds.
  return readSettingInRange(component, 0, INT32_MAX) / 10.f;
}

static uint16_t readProfileDuration(const char *component) {
  // The display sends signed 32-bit values; the profile stores seconds in 16 bits.
  return static_cast<uint16_t>(readSettingInRange(component, 0, UINT16_MAX));
}

static uint16_t readProfileCurve(const char *component) {
  // The Nextion curve buttons send IDs 0–4. Reject unknown IDs before
  // narrowing, since a value such as 65540 would otherwise select Instant.
  return static_cast<uint16_t>(readSettingInRange(component,
      static_cast<uint32_t>(TransitionCurve::EASE_IN_OUT),
      static_cast<uint32_t>(TransitionCurve::INSTANT)));
}

static bool lcdFetchProfileName(eepromValues_t::profile_t &profile, uint8_t index /* 0-offset */) {
  if (!settingsRead.nameRead) {
    snprintf(settingsRead.nameComponent, sizeof(settingsRead.nameComponent), "home.qPf%c.txt", '1' + index);
    settingsRead.wantName = true;
    return false;
  }
  if (!settingsRead.nameValid) return false;
  snprintf(profile.name, sizeof(profile.name), "%s", settingsRead.name);
  return true;
}

void lcdFetchPreinfusion(eepromValues_t::profile_t &profile) {
  profile.preinfusionState = readSettingInRange("piState", 0, 1);
  if (!lcdGetPreinfusionFlowState(profile.preinfusionFlowState)) return;

  if(profile.preinfusionFlowState == 0) {
    profile.preinfusionSec = readProfileDuration("pi.piTime.val");
    profile.preinfusionPressureFlowTarget = readProfileFlow("pi.piFlow.val");
    profile.preinfusionBar = readProfilePressure("pi.piBar.val");
  }
  else {
    profile.preinfusionFlowTime = readProfileDuration("pi.piTime.val");
    profile.preinfusionFlowVol = readProfileFlow("pi.piFlow.val");
    profile.preinfusionFlowPressureTarget = readProfilePressure("pi.piBar.val");
  }
  // Filled(ml) uses 10 mL per wire count. Zero leaves the fill stop disabled.
  profile.preinfusionFilled = readSettingInRange("pi.piPumped.val", 0, INT32_MAX) * 10.f;
  profile.preinfusionPressureAbove = readSettingInRange("piRPressure", 0, 1);
  profile.preinfusionWeightAbove = readProfileWeight("pi.piAbove.val");
}

void lcdFetchSoak(eepromValues_t::profile_t &profile) {
  // SOAK
  profile.soakState = readSettingInRange("skState", 0, 1);

  if(profile.preinfusionFlowState == 0)
    profile.soakTimePressure = readProfileDuration("sk.skTime.val");
  else
    profile.soakTimeFlow = readProfileDuration("sk.skTime.val");

  profile.soakKeepPressure = readProfilePressure("sk.skBar.val");
  profile.soakKeepFlow = readProfileFlow("sk.skFlow.val");
  profile.soakBelowPressure = readProfilePressure("sk.skBelow.val");
  profile.soakAbovePressure = readProfilePressure("sk.skAbv.val");
  profile.soakAboveWeight = readProfileWeight("sk.skWAbv.val");
  // PI -> PF
  profile.preinfusionRamp = readProfileDuration("sk.skRamp.val");
  profile.preinfusionRampSlope = readProfileCurve("skCrv");
}

void lcdFetchBrewProfile(eepromValues_t::profile_t &profile) {
  // PROFILING
  profile.profilingState = readSettingInRange("ppState", 0, 1);
  if (!lcdGetProfileFlowState(profile.mfProfileState)) return;

  if(profile.mfProfileState == 0) {
    profile.mpProfilingStart = readProfilePressure("pf.pStart.val");
    profile.mpProfilingFinish = readProfilePressure("pf.pEnd.val");
    profile.mpProfilingSlope = readProfileDuration("pf.pSlope.val");
    profile.mpProfilingSlopeShape = readProfileCurve("pfCrv");
    profile.mpProfilingFlowRestriction = readProfileFlow("pf.pLim.val");
  } else {
    profile.mfProfileStart = readProfileFlow("pf.pStart.val");
    profile.mfProfileEnd = readProfileFlow("pf.pEnd.val");
    profile.mfProfileSlope = readProfileDuration("pf.pSlope.val");
    profile.mfProfileSlopeShape = readProfileCurve("pfCrv");
    profile.mfProfilingPressureRestriction = readProfilePressure("pf.pLim.val");
  }
}

void lcdFetchTransitionProfile(eepromValues_t::profile_t &profile) {
  profile.tpState = readSettingInRange("paState", 0, 1);
  if (!lcdGetTransitionFlowState(profile.tpType)) return;

  if(profile.tpType == 0) {
    profile.tpProfilingStart = readProfilePressure("tp.tStart.val");
    profile.tpProfilingFinish = readProfilePressure("tp.tEnd.val");
    profile.tpProfilingHold = readProfileDuration("tp.tHold.val");
    profile.tpProfilingHoldLimit = readProfileFlow("tp.hLim.val");
    profile.tpProfilingSlope = readProfileDuration("tp.tSlope.val");
    profile.tpProfilingSlopeShape = readProfileCurve("paCrv");
    profile.tpProfilingFlowRestriction = readProfileFlow("tp.tLim.val");
  } else {
    profile.tfProfileStart = readProfileFlow("tp.tStart.val");
    profile.tfProfileEnd = readProfileFlow("tp.tEnd.val");
    profile.tfProfileHold = readProfileDuration("tp.tHold.val");
    // The hold phase has its own pressure limit, in tenths of a bar.
    profile.tfProfileHoldLimit = readProfilePressure("tp.hLim.val");
    profile.tfProfileSlope = readProfileDuration("tp.tSlope.val");
    profile.tfProfileSlopeShape = readProfileCurve("paCrv");
    profile.tfProfilingPressureRestriction = readProfilePressure("tp.tLim.val");
  }
}

void lcdFetchDoseSettings(eepromValues_t::profile_t &profile) {
  #ifndef USE_NEXTION_FLAGS
  profile.stopOnWeightState = readSettingInRange("shotState", 0, 1);
  #else
  profile.stopOnWeightState = CHECK_BIT_VAL(readSetting("flags"), NextionFlags::stopOnWeightState);
  #endif
  profile.shotDose = readProfileWeight("dS.numDose.val");
  profile.shotStopOnCustomWeight = readProfileWeight("dS.numDoseForced.val");
  // Zero is the unset preset. The four ratio buttons send 1 through 4.
  profile.shotPreset = static_cast<uint16_t>(readSettingInRange("shotPreset", 0, 4));
}

void lcdFetchTemp(eepromValues_t::profile_t &profile) {
  profile.setpoint = readSettingInRange("sT.setPoint.val", 1, 165);
}

/**
* Overwrites the entire profile in the index corresponding to
* the currently selected profile on the screen.
*/
static void lcdFetchCurrentProfile(eepromValues_t &settings) {
  // Target save to the currently selected profile on screen (can be different from runningCfg on long press)
  const uint32_t selected = readSettingInRange("pId", 1, MAX_PROFILES);
  if (settingsReadFailed) return;
  settings.activeProfile = selected - 1;
  eepromValues_t::profile_t *profile = &settings.profiles[settings.activeProfile];

  if (!lcdFetchProfileName(*profile, settings.activeProfile)) {
    settingsReadFailed = true;
    return;
  }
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
  settings.homeOnShotFinish               = readSetting("bckHome");
  settings.basketPrefill                  = readSetting("basketPrefill");
  settings.brewDeltaState                 = readSetting("deltaState");
  #ifdef PREDICTIVE_POWER
  settings.brewPreheat                    = readSetting("brewPreheat");
  #endif
  #else
  uint32_t flags                          = readSetting("flags");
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
  settings.dreamSteamEnabled = readSettingInRange("dreamSteam", 0, 1);
  #endif
  settings.steamSetPoint = readSettingInRange("sT.steamSetPoint.val", 1, 165);
  settings.offsetTemp = readSettingInRange("sT.offSet.val", 0, 30);
  settings.hpwr = readSettingInRange("sT.hpwr.val", 300, 3000);
  #ifndef HAVE_PID
  // The legacy heater control divides by these settings.
  settings.mainDivider = readSettingInRange("sT.mDiv.val", 1, UINT16_MAX);
  settings.brewDivider = readSettingInRange("sT.bDiv.val", 1, UINT16_MAX);
  #else
  settings.bGain = readSettingInRange("sT.bG.val", 0, 1000) / 10.0f;
  settings.bTimeConstant = readSettingInRange("sT.bTC.val", 1, 10000);
  settings.bDelay = readSettingInRange("sT.bD.val", 0, 100);

  // Boiler model changes still take effect at startup. Applying them live
  // would reset the estimator while the regulator is using it.

  settings.PGain = readSettingInRange("sT.gT.val", 0, 2000) / 10.0f;
  settings.IGain = readSettingInRange("sT.iT.val", 0, 9990) / 100.0f;
  #endif
  #ifdef PREDICTIVE_POWER
  settings.HPower = readSettingInRange("sT.HP.val", 200, 3000);
  // EEPROM accepts at most 40,000 ms. Check seconds before multiplying.
  settings.Preheat = readSettingInRange("sT.prT.val", 0, 40) * 1000U;
  if (!settingsReadFailed) settings.powerfactor = 34000U / settings.HPower;
  #endif
}

void lcdFetchSystem(eepromValues_t &settings) {
  // Validate the signed Nextion Number before narrowing into EEPROM seconds.
  const uint32_t sleepSeconds = readSetting("sP.n1.val");
  if (settingsReadFailed || !validLcdSleepTimeout(sleepSeconds)) {
    settingsReadFailed = true;
    return;
  }
  settings.lcdSleep = static_cast<uint16_t>(sleepSeconds);
  #ifndef USE_NEXTION_FLAGS
  settings.warmupState                    = readSetting("warmupState");
  #else
  settings.warmupState                    = CHECK_BIT_VAL(readSetting("flags"),NextionFlags::warmupState);
  #ifdef EXTRA_OPTIONS
  settings.CoolingDown                    = CHECK_BIT_VAL(readSetting("flags"),NextionFlags::CoolDown);
  #endif
  #endif
  settings.scalesF1 = readScaleFactor("sP.lc1.val");
  settings.scalesF2 = readScaleFactor("sP.lc2.val");
  const uint32_t pumpFlow = readSettingInRange("sP.pump_zero.val", Calibration::pumpFlowMin, Calibration::pumpFlowMax);
  settings.pumpFlowAtZero = static_cast<float>(pumpFlow) / Calibration::pumpFlowUnits;
}

static void applyLedSettings(eepromValues_t &settings, uint32_t value) {
  lcdDecodeLedSettings(value, settings.ledState, settings.ledDisco, settings.ledR, settings.ledG,
                      settings.ledB, settings.ledW);
}

void lcdPollLedPreview(eepromValues_t &settings, bool enabled) {
  if (!enabled || lcdNeedsRestore() || myNex.currentPageId != static_cast<int>(NextionPage::Led)) {
    ledPreview.sample = UINT32_MAX;
    return;
  }
  if (ledPreview.sample != UINT32_MAX && ledPreview.pageGeneration == myNex.pageGeneration()) {
    applyLedSettings(settings, ledPreview.sample);
  }
  ledPreview.sample = UINT32_MAX;

  constexpr uint32_t pollIntervalMs = 100;
  constexpr uint32_t replyTimeoutMs = 100;
  constexpr int requestBytes = sizeof("get ledNum") - 1 + 3;
  const uint32_t now = millis();
  static uint32_t lastRequestAt = now - pollIntervalMs;
  // Leave the numeric channel to manual flow and user actions. The listener
  // collects the LED reply later, so a missing sample leaves the preview alone.
  if (ledPreview.pending || manualFlow.requested || settingsRead.active || touchCount != 0 ||
      now - lastRequestAt < pollIntervalMs || USART_LCD.availableForWrite() < requestBytes) return;
  if (myNex.startNumberRead("ledNum", replyTimeoutMs)) {
    ledPreview.pending = true;
    ledPreview.pageGeneration = myNex.pageGeneration();
    lastRequestAt = now;
  }
}

static void lcdFetchLed(eepromValues_t &settings) {
  // Saving needs the current edit, even if the preview missed its last reply.
  const uint32_t ledNum = readSetting("ledNum");
  if (settingsReadFailed) return;
  applyLedSettings(settings, ledNum);
}

static void lcdFetchPage(eepromValues_t &settings, NextionPage page, int targetProfile) {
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

uint32_t lcdPageGeneration() {
  return myNex.pageGeneration();
}

uint32_t lcdTouchPageGeneration() {
  return touchPageGeneration;
}

bool lcdStartSettingsRead(NextionPage page, int targetProfile, bool fullProfile) {
  if (settingsRead.active || lcdNeedsRestore() || targetProfile < 0 || targetProfile >= MAX_PROFILES) return false;
  settingsRead = SettingsRead{};
  settingsRead.active = true;
  settingsRead.page = page;
  settingsRead.targetProfile = targetProfile;
  settingsRead.fullProfile = fullProfile;
  settingsRead.pageGeneration = lcdPageGeneration();
  settingsRead.startedAt = millis();
  return true;
}

void lcdCancelSettingsRead() {
  if (settingsRead.awaiting != SettingsRead::Reply::None) myNex.cancelNumberRead();
  settingsRead.awaiting = SettingsRead::Reply::None;
  settingsRead.active = false;
}

LcdSettingsResult lcdPollSettingsRead(eepromValues_t &destination, LcdPageValues *pageValues) {
  using Reply = SettingsRead::Reply;
  if (!settingsRead.active || lcdNeedsRestore() || settingsRead.pageGeneration != lcdPageGeneration()) {
    lcdCancelSettingsRead();
    return LcdSettingsResult::Cancelled;
  }
  // Keep the entire batch bounded, including time spent waiting for the bus.
  constexpr uint32_t batchTimeoutMs = 2000;
  constexpr uint32_t replyTimeoutMs = 100;
  if (millis() - settingsRead.startedAt >= batchTimeoutMs) {
    lcdCancelSettingsRead();
    return LcdSettingsResult::Failed;
  }
  if (settingsRead.awaiting == Reply::Number) {
    const uint8_t index = settingsRead.count;
    if (!myNex.takeNumberResult(settingsRead.values[index], settingsRead.valid[index])) return LcdSettingsResult::Pending;
    ++settingsRead.count;
  } else if (settingsRead.awaiting == Reply::Name) {
    if (!myNex.takeTextResult(settingsRead.nameValid)) return LcdSettingsResult::Pending;
    settingsRead.nameRead = true;
  }
  settingsRead.awaiting = Reply::None;

  // Replay the existing field validation against cached replies. Stop at
  // the first missing field and issue only that get on this control pass.
  eepromValues_t candidate = destination;
  settingsRead.cursor = 0;
  settingsRead.nextNumber = nullptr;
  settingsRead.wantName = false;
  readingSettings = true;
  settingsReadFailed = false;
  if (settingsRead.fullProfile) lcdFetchCurrentProfile(candidate);
  else lcdFetchPage(candidate, settingsRead.page, settingsRead.targetProfile);
  const bool validSettings = !settingsReadFailed;

  LcdPageValues values;
  if (pageValues && !settingsRead.nextNumber && !settingsRead.wantName) {
    uint32_t reply;
    // Scales visibility and mode are independent of settings validation.
    settingsReadFailed = false;
    if (lcdCurrentPageId == NextionPage::Home && tryReadSetting("scEn.val", reply) && reply <= 1) {
      values.scalesEnabled = reply;
    }
    if (!settingsRead.nextNumber) {
      settingsReadFailed = false;
      if (tryReadSetting("modeSelect", reply) && reply <= INT32_MAX) values.mode = reply;
    }
  }
  readingSettings = false;

  const char *component = settingsRead.wantName ? settingsRead.nameComponent : settingsRead.nextNumber;
  if (component) {
    constexpr size_t framingBytes = sizeof("get ") - 1 + 3;
    if (USART_LCD.availableForWrite() < static_cast<int>(strlen(component) + framingBytes)) return LcdSettingsResult::Pending;
    if (settingsRead.wantName) {
      if (myNex.startTextRead(component, settingsRead.name, sizeof(settingsRead.name), replyTimeoutMs)) {
        settingsRead.awaiting = Reply::Name;
      }
    } else if (myNex.startNumberRead(component, replyTimeoutMs)) {
      settingsRead.awaiting = Reply::Number;
    }
    return LcdSettingsResult::Pending;
  }

  settingsRead.active = false;
  if (pageValues) *pageValues = values;
  if (!validSettings) return LcdSettingsResult::Failed;
  destination = candidate;
  return LcdSettingsResult::Ready;
}

static int readSelectedProfile() {
  uint32_t pId = 0;
  int attempts = 2;
  do {
    if (lcdNeedsRestore()) return -1;
    if (attempts-- <= 0) {
      lcdShowPopup((String("getProfile rekt: ") + pId).c_str());
      return -1;
    }
    pId = myNex.readNumber("pId");
  } while (pId < 1 || pId > 5);
  return pId - 1; /* 1-offset in nextion */
}

int lcdGetSelectedProfile(void) {
  return readingSettings || lcdNeedsRestore() ? -1 : readSelectedProfile();
}

static bool readProfileType(const char *component, NextionPage page, bool &flow) {
  // A standalone toggle refresh writes fields on the current page. Full
  // settings transactions can read these global variables from any page.
  const bool refresh = !readingSettings;
  const uint32_t pageGeneration = myNex.pageGeneration();
  if (refresh && (lcdNeedsRestore() || myNex.currentPageId != static_cast<int>(page))) return false;

  uint32_t value;
  if (!tryReadSetting(component, value)) return false;
  // The dual-state buttons send 0 or 1. Keep failures distinct from pressure (0).
  if (value > 1 || lcdNeedsRestore()) {
    if (readingSettings) settingsReadFailed = true;
    return false;
  }
  if (refresh && myNex.pageGeneration() != pageGeneration) return false;
  flow = value == 1;
  return true;
}

bool lcdGetPreinfusionFlowState(bool &flow) {
  return readProfileType("piFlowState", NextionPage::BrewPreinfusion, flow);
}

bool lcdGetProfileFlowState(bool &flow) {
  return readProfileType("ppType", NextionPage::BrewProfiling, flow);
}

bool lcdGetTransitionFlowState(bool &flow) {
  return readProfileType("paType", NextionPage::BrewTransitionProfile, flow);
}

int lcdGetManualFlowVol(void) {
  // bM.h0 is page-local. Another page can have a different slider named h0.
  constexpr int manualPage = static_cast<int>(NextionPage::BrewManual);
  if (lcdNeedsRestore() || myNex.currentPageId != manualPage || ledPreview.pending || settingsRead.active) {
    lcdCancelManualFlowRead();
    return -1;
  }

  constexpr uint32_t pollIntervalMs = 50;
  constexpr uint32_t replyTimeoutMs = 100;
  constexpr uint32_t maxSampleAgeMs = 150;
  constexpr uint32_t maxSliderValue = 130;
  const uint32_t now = millis();
  uint32_t flow;
  if (myNex.takeNumberResult(flow)) {
    // Both timeouts and out-of-range replies invalidate the cached demand.
    manualFlow.value = flow <= maxSliderValue ? static_cast<int>(flow) : -1;
    manualFlow.sampleAt = manualFlow.requestedAt;
  }
  // The loop listener collects the reply. Pump control never waits for it.
  if (!manualFlow.requested || now - manualFlow.requestedAt >= pollIntervalMs) {
    if (myNex.startNumberRead("h0.val", replyTimeoutMs)) {
      manualFlow.requested = true;
      manualFlow.requestedAt = now;
    }
  }
  return now - manualFlow.sampleAt < maxSampleAgeMs ? manualFlow.value : -1;
}

void lcdCancelManualFlowRead() {
  if (manualFlow.requested) myNex.cancelNumberRead();
  manualFlow = ManualFlowSample{};
}

bool lcdNumberReadBusy() {
  return myNex.numberChannelBusy();
}

void lcdUpdateHomeScreenScalesEnabled(bool &enabled) {
  // scEn is Home-local. The library's page ID may be newer than the loop's
  // cached page ID when this runs inside a touch callback.
  if (myNex.currentPageId != static_cast<int>(NextionPage::Home)) return;
  const uint32_t value = myNex.readNumber("scEn.val");
  // Accept only the display's 0/1 values. EasyNextion reports timeouts as UINT32_MAX.
  if (value <= 1) enabled = value == 1;
}

int lcdGetSelectedOperationalMode(bool retry) {
  if (lcdNeedsRestore() || myNex.currentPageId != static_cast<int>(lcdCurrentPageId)) return -1;
  const uint32_t pageGeneration = myNex.pageGeneration();
  uint32_t mode;
  // Idle retries use a short deadline so a missing display cannot repeatedly
  // stall the control loop for the full settings-read timeout.
  constexpr uint32_t retryTimeoutMs = 20;
  const bool received = retry ? myNex.readNumber("modeSelect", mode, retryTimeoutMs)
                              : myNex.readNumber("modeSelect", mode);
  if (!received || lcdNeedsRestore() || myNex.pageGeneration() != pageGeneration ||
      mode > INT32_MAX) return -1;
  return static_cast<int>(mode);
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

void lcdSetUpTime(uint32_t seconds) {
  static uint32_t lastSentSeconds = UINT32_MAX;
  static uint32_t lastGeneration = 0;
  const uint32_t generation = myNex.readyGeneration();
  // The display uses whole seconds. Resend even the same second after a reset.
  if (seconds == lastSentSeconds && generation == lastGeneration) return;
  myNex.writeNum("systemUpTime", seconds);
  lastSentSeconds = seconds;
  lastGeneration = generation;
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
  char tmp[11]; // The display's weight fields accept up to ten characters.
  const int check = snprintf(tmp, sizeof(tmp), "%.1fg", static_cast<double>(val));
  if (check > 0 && static_cast<unsigned int>(check) < sizeof(tmp)) {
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
  constexpr uint32_t refreshIntervalMs = 1000;
  static int lastSentState = -1; // The heating modes sent to Nextion are nonnegative.
  static uint32_t lastSentAt = 0;
  const uint32_t now = millis();

  // Send mode changes immediately. Repeat unchanged state once a second so
  // a standalone display reset can recover the current heating indication.
  if (val == lastSentState && now - lastSentAt < refreshIntervalMs) return;
  myNex.writeNum("targetState", val);
  lastSentState = val;
  lastSentAt = now;
}

static void lcdSetBrewTimerState(int state) {
  constexpr uint32_t refreshIntervalMs = 1000;
  static int lastState = -1;
  static uint32_t lastSentAt = 0;
  static uint32_t lastGeneration = 0;
  const uint32_t now = millis();
  const uint32_t generation = myNex.readyGeneration();

  // Send start and stop transitions immediately. A restart invalidates the
  // cached state, and a periodic repeat covers a missed UART write.
  if (state == lastState && generation == lastGeneration && now - lastSentAt < refreshIntervalMs) return;
  myNex.writeNum("timerState", state);
  lastState = state;
  lastSentAt = now;
  lastGeneration = generation;
}

void lcdBrewTimerStart(void) {
  lcdSetBrewTimerState(1);
}

void lcdBrewTimerStop(void) {
  lcdSetBrewTimerState(0);
}

void lcdSetBrewTimer(int seconds) {
  static int lastSeconds = -1;
  static uint32_t lastGeneration = 0;
  const uint32_t generation = myNex.readyGeneration();
  // The display consumes whole seconds. A page change leaves this global
  // intact, while a display restart requires sending it again.
  if (seconds == lastSeconds && generation == lastGeneration) return;
  myNex.writeNum("activeBrewTime", seconds);
  lastSeconds = seconds;
  lastGeneration = generation;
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
  constexpr uint32_t retryIntervalMs = 150;
  const uint32_t now = millis();
  static uint32_t lastSentAt = now - retryIntervalMs;
  // Preheat calls this repeatedly. Allow a retry after the display wakes
  // without sending a command on every control iteration.
  if (now - lastSentAt < retryIntervalMs) return;

  // Clear only the warmup bit on Nextion. A read/modify/write over UART
  // would stall preheat and could overwrite other flags set by the display.
  static_assert(NextionFlags::warmupState == 0, "Warmup mask assumes bit zero");
  myNex.writeStr("flags&=0xFFFFFFFE");
  lastSentAt = now;
  #else
  myNex.writeNum("warmupState", 0);
  #endif
}
#ifdef PREDICTIVE_POWER
void lcdSendFlowData(const eepromValues_t &settings) {
  if (settingsRead.active || lcdNeedsRestore() || myNex.currentPageId != static_cast<int>(NextionPage::GraphPreview) ||
      settings.activeProfile >= MAX_PROFILES) return;

  constexpr uint16_t graphWidth = 320;
  constexpr uint8_t columnsPerSample = 8;
  constexpr uint8_t columnsPerBatch = 4;
  constexpr uint32_t batchIntervalMs = 10;
  static_assert(graphWidth % columnsPerSample == 0 &&
                graphWidth / columnsPerSample <= FLOWDATA, "Invalid graph preview dimensions");
  static uint8_t samples[graphWidth / columnsPerSample];
  static uint32_t generation = UINT32_MAX;
  static uint32_t lastWorkAt = 0;
  static uint16_t column = 0;
  static bool waitingForPage = false;
  static bool pageReady = false;
  static bool finished = false;

  const uint32_t now = millis();
  if (generation != myNex.pageGeneration()) {
    generation = myNex.pageGeneration();
    lastWorkAt = now - batchIntervalMs;
    column = 0;
    waitingForPage = pageReady = finished = false;
  }
  if (finished || now - lastWorkAt < batchIntervalMs) return;
  lastWorkAt = now;

  if (!pageReady) {
    // The page builds its other waveforms in preinitialize. Getting its
    // page-local FD value confirms the display can process graph commands.
    uint32_t fd = UINT32_MAX;
    if (waitingForPage && !myNex.takeNumberResult(fd)) return;
    if (fd == UINT32_MAX) {
      waitingForPage = myNex.startNumberRead("FD.val", 100);
      return;
    }
    waitingForPage = false;
    if (fd != 0) {
      finished = true;
      return;
    }
    memcpy(samples, settings.flowData[settings.activeProfile], sizeof(samples));
    pageReady = true;
  }

  // Use ordinary waveform commands so a lost handshake can't leave the
  // display treating later UART commands as raw waveform data.
  for (uint8_t i = 0; i < columnsPerBatch && column < graphWidth; ++i) {
    char command[16];
    const unsigned sample = samples[column / columnsPerSample] >> 2;
    const int length = snprintf(command, sizeof(command), "add 1,2,%u", sample);
    if (length <= 0 || length >= static_cast<int>(sizeof(command)) ||
        USART_LCD.availableForWrite() < length + 3) return;
    myNex.writeStr(command);
    ++column;
  }
  constexpr char doneCommand[] = "FD.val=1";
  if (column == graphWidth && USART_LCD.availableForWrite() >= static_cast<int>(sizeof(doneCommand) - 1 + 3)) {
    myNex.writeStr(doneCommand);
    finished = true;
  }
}
#endif

#ifdef HAVE_GAGGIA_V2
/* Disable Flush page for Gaggia v2 */
void disableFlush()
{
  if(myNex.currentPageId == static_cast<int>(NextionPage::Flush))
  {
    myNex.writeNum("flushState", 0);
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
void trigger1(void) {
  // Only these pages emit the settings Save trigger. In particular, a
  // stray trigger on another page must not write an unchanged settings copy.
  switch (static_cast<NextionPage>(myNex.currentPageId)) {
    case NextionPage::BrewPreinfusion:
    case NextionPage::BrewSoak:
    case NextionPage::BrewProfiling:
    case NextionPage::BrewTransitionProfile:
    case NextionPage::BrewMore:
    case NextionPage::ShotSettings:
    case NextionPage::SettingsBoiler:
    case NextionPage::SettingsSystem:
    case NextionPage::Led:
      queueTouch(lcdSaveSettingsTrigger);
      break;
    default:
      break;
  }
}
void trigger2(void) { queueTouch(lcdScalesTareTrigger); }
void trigger3(void) { queueTouch(lcdHomeScreenScalesTrigger); }
void trigger4(void) { queueTouch(lcdBrewGraphScalesTareTrigger); }
void trigger6(void) {
  // A profile type toggle can only originate on one of the three type pages.
  const auto page = static_cast<NextionPage>(myNex.currentPageId);
  if (page == NextionPage::BrewPreinfusion || page == NextionPage::BrewProfiling ||
      page == NextionPage::BrewTransitionProfile) {
    queueTouch(lcdRefreshElementsTrigger);
  }
}
void trigger7(void) { queueTouch(lcdQuickProfileSwitch); }
void trigger8(void) { queueTouch(lcdSaveProfileTrigger); }
void trigger9(void) {
  // The factory reset button exists only on the system settings page.
  if (myNex.currentPageId == static_cast<int>(NextionPage::SettingsSystem)) {
    queueTouch(lcdResetSettingsTrigger);
  }
}
void trigger10(void) { queueTouch(lcdLoadDefaultProfileTrigger); }
#ifdef PREDICTIVE_POWER
void trigger11(void) { queueTouch(lcdSaveFlowDataTrigger); }
#endif
