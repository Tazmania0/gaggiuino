/* 09:32 15/03/2023 - change triggering comment */
#pragma GCC optimize ("Ofast")
#if defined(DEBUG_ENABLED)
  #include "dbg.h"
#endif
#include "gaggiuino.h"
#include "functional/heater_safety.h"


#ifdef PREDICTIVE_POWER
#include "functional/powerProfile.h"
PowerProfile powerprofile;
#endif // PREDICTIVE_POWER

SimpleKalmanFilter smoothPressure(0.6f, 0.6f, 0.1f);
SimpleKalmanFilter smoothPumpFlow(0.1f, 0.1f, 0.01f);
SimpleKalmanFilter smoothScalesFlow(0.5f, 0.5f, 0.01f);
SimpleKalmanFilter smoothConsideredFlow(0.1f, 0.1f, 0.1f);
SimpleKalmanFilter smoothTemperture(2.0f,1.0f,0.3f);


//default phases. Updated in updateProfilerPhases.
Profile profile;
PhaseProfiler phaseProfiler{profile};

PredictiveWeight predictiveWeight;

SensorState currentState;

OPERATION_MODES selectedOperationalMode;

eepromValues_t runningCfg;

SystemState systemState;

LED led;
TOF tof;


#ifdef HAVE_PID
#include "functional/smithp.h"
using namespace PIDTimer;

//SmithPredictor(float, float, float, float,  uint32_t,float*, float*, float*,  float, float, float, QuickPID::Action);  
//SmithPredictor heaterControl(a1,a2,b1,deadTime,sampleTime,&pidInput,&pidOutput,&pidSetpoint,kp,ki,kd,(QuickPID::Action)0);
//SmithPredictor heaterControl(Gain,TimeConstant,deadTime,GET_KTYPE_READ_EVERY,&pidInput,&pidOutput,&pidSetpoint,kp,ki,kd,(QuickPID::Action)0);
SmithPredictor heaterControl(&pidInput,&pidOutput,&pidSetpoint, 0,0,0,(QuickPID::Action)0);
#endif

// A sensor or fill fault requires a restart so an active switch cannot resume a shot.
static const char *controlFaultMessage = nullptr;
static bool thermocoupleReady = false;
static bool pageRefreshPending = false;
static bool modeRefreshPending = false;
static bool defaultsRestartPending = false;
enum class SettingsJob { None, PageChange, SavePage, SaveProfileAfterHome, SaveProfile };
static SettingsJob settingsJob = SettingsJob::None;
static eepromValues_t settingsToSave;
static uint32_t profileSavePageGeneration;
static uint32_t profileSaveRequestedAt;
static void serviceSettingsReads();

static bool machineOperationInProgress() {
  #ifdef EXTRA_OPTIONS
  if (systemState.auxPumpAction) return true;
  #endif
  return brewActive || currentState.brewSwitchState ||
         currentState.steamSwitchState || currentState.hotWaterSwitchState;
}

static bool configurationActionBusy() {
  // Touch handlers also check the pins because some switch samples still
  // describe the previous control iteration.
  return machineOperationInProgress() || brewState() || steamState() || waterPinState();
}

static bool acceptDisplayMode(int mode) {
  if (mode < 0 || mode > static_cast<int>(OPERATION_MODES::OPMODE_pressureBasedPreinfusionAndFlowProfile)) {
    return false;
  }
  // Steam is controlled by the physical switch. Its display mode is valid
  // for navigation and leaves the last non-steam selection in place.
  if (mode != static_cast<int>(OPERATION_MODES::OPMODE_steam)) {
    selectedOperationalMode = static_cast<OPERATION_MODES>(mode);
  }
  return true;
}

static void retryDisplayMode() {
  if (!modeRefreshPending || !systemState.startupInitFinished || settingsJob != SettingsJob::None || pageRefreshPending ||
      lcdCurrentPageId != lcdLastCurrentPageId || lcdNeedsRestore() ||
      configurationActionBusy() || lcdNumberReadBusy()) return;

  constexpr uint32_t retryIntervalMs = 1000;
  const uint32_t now = millis();
  static uint32_t lastRetryAt = now - retryIntervalMs;
  if (now - lastRetryAt < retryIntervalMs) return;
  lastRetryAt = now;

  // Retry only the mode, so settings from the previous page are applied once.
  const int mode = lcdGetSelectedOperationalMode(true);
  if (!configurationActionBusy()) modeRefreshPending = !acceptDisplayMode(mode);
}

#ifdef HAVE_PID
static void setHeaterPwm(uint16_t on, uint16_t off) {
  // TIM11 must see both durations from the same command.
  const uint32_t previousMask = __get_PRIMASK();
  __disable_irq();
  onTime = on;
  offTime = off;
  if (on == 0) setBoilerOff();
  __set_PRIMASK(previousMask);
}
#endif

static void latchControlFault(const char *message) {
  controlFaultMessage = message;
  brewActive = false;
  setPumpOff();
  closeValve();
  setSteamValveRelayOff();
  setSteamBoilerRelayOff();
#ifdef HAVE_PID
  setHeaterPwm(0, runningCfg.hpwr);
  heaterControl.SetMode(QuickPID::Control::manual);
  pidOutput = 0.0f;
#else
  setBoilerOff();
#endif
}

void setup(void) {
  LOG_INIT();
  LOG_INFO("Gaggiuino (fw: %s) booting", AUTO_VERSION);

  // Various pins operation mode handling
  pinInit();
  LOG_INFO("Pin init");

  setBoilerOff();  // relayPin LOW
  setSteamValveRelayOff();
  setSteamBoilerRelayOff();
  LOG_INFO("Boiler turned off");

  //Pump
  setPumpOff();
  LOG_INFO("Pump turned off");

  // Valve
  closeValve();
  LOG_INFO("Valve closed");

  if (!lcdInit()) {
    iwdcInit();
    latchControlFault("NEXTION INIT ERROR");
    return;
  }
  LOG_INFO("LCD Init");

#if defined(DEBUG_ENABLED)
  // Debug init if enabled
  dbgInit();
  LOG_INFO("DBG init");
#endif

  // Initialise comms library for talking to the ESP mcu
  espCommsInit();

  // Initialize LED
  led.begin();
  led.setColor(9u, 0u, 9u, 0u); // WHITE
  // Init the tof sensor
  tof.init(currentState);
  //tof.init

  // Initialising the saved values or writing defaults if first start
  eepromInit();

  runningCfg = eepromGetCurrentValues();
  #ifdef PREDICTIVE_POWER
  runningCfg.powerfactor = 34000U / runningCfg.HPower;
  powerprofile.flowCapacity(runningCfg.HPower);
  #endif
  
  LOG_INFO("EEPROM Init");

  cpsInit(runningCfg);
  LOG_INFO("CPS Init");

  thermocoupleInit();
  const uint32_t thermocoupleStartedAt = millis();
  LOG_INFO("Thermocouple Init");

  lcdUploadCfg(runningCfg);
  LOG_INFO("LCD cfg uploaded");

  adsInit();
  LOG_INFO("Pressure sensor init");

  // Scales handling
  scalesInit(runningCfg.scalesF1, runningCfg.scalesF2);
  LOG_INFO("Scales init");

  // Pump init
  pumpInit(runningCfg.powerLineFrequency, runningCfg.pumpFlowAtZero);
  LOG_INFO("Pump init");

  updateProfilerPhases();
  pageRefreshPending = true;
  LOG_INFO("Setup sequence finished");

  // Change LED colour on setup exit.
  led.setColor(9u, 0u, 9u); // 64171

  // Give the converter a full first conversion before validating its reading.
  constexpr uint32_t firstConversionMs = 250;
  const uint32_t conversionElapsed = millis() - thermocoupleStartedAt;
  if (conversionElapsed < firstConversionMs) delay(firstConversionMs - conversionElapsed);
  thermocoupleReady = true;

#ifdef HAVE_PID
  // EEPROM has been loaded above, so initialise the PI controller and boiler model
  // together before the PID timer can execute its first control cycle.
  heaterControl.SetOutputLimits(0,100); // initialise limits
  heaterControl.SetSampleTime(GET_KTYPE_READ_EVERY); // sets sample time
  heaterControl.SetMode(QuickPID::Control::manual); // set mode manual
  heaterControl.SetTunings(runningCfg.PGain,runningCfg.IGain,0.0f); //Update loaded tuning
  heaterControl.setEstimatorParameter(runningCfg.bGain,runningCfg.bTimeConstant,runningCfg.bDelay * 1000,(uint32_t) GET_KTYPE_READ_EVERY);
  sensorsReadTemperature();
  sensorReadSwitches();
 /*
 
  if (currentState.brewSwitchState && currentState.steamSwitchState)
  {
  }

  */
//init pid timer
  if (!controlFaultMessage) PidTimer();
  // Report a failed EEPROM integrity check only after its replacement values are visible.
  if (defaultData)
  {
    lcdShowPopup("Applied defaults!!!");
    defaultData = false;
  }

  #endif
  iwdcInit();
}

//##############################################################################################################################
//############################################________________MAIN______________################################################
//##############################################################################################################################


//Main loop where all the logic is continuously run
void loop(void) {  
  if (controlFaultMessage) {
    watchdogReload();
    // Keep diagnostics alive without running any control or settings handlers.
    if (lcdServiceControlFault(controlFaultMessage)) updateFaultTemperature();
    updateStartupTimer();
    return;
  }
  sensorReadSteamSwitch();
  lcdListen();
  sensorsRead();
  if (controlFaultMessage) return;
  serviceSettingsReads();
  fillBoiler();
  if (controlFaultMessage) return;
  // Upload authoritative settings only while idle. An active shot keeps its
  // controller configuration even if the display reboots.
  if (systemState.startupInitFinished && lcdNeedsRestore() && !configurationActionBusy()) {
    lcdRestoreAfterReset(runningCfg);
  }
  retryDisplayMode();
  #ifdef EXTRA_OPTIONS
  // Release the auxiliary pump before any foreground mode takes ownership.
  serviceAuxPumpAction(currentState.brewSwitchState || currentState.steamSwitchState ||
                       currentState.hotWaterSwitchState);
  #endif
  brewDetect();

  modeSelect();
  lcdRefresh();
  
  #ifdef PREDICTIVE_POWER
  if(brewActive&&(!nonBrewModeActive)&&!currentState.hotWaterSwitchState && (selectedOperationalMode != OPERATION_MODES::OPMODE_manual))
  { 
  //do not count the prefill phase in actual flow 
  //if ((runningCfg.basketPrefill)&&(phaseProfiler.getCurrentPhase().getIndex() != 0))
    powerprofile.update(currentState.smoothedPumpFlow, &runningCfg.flowData, runningCfg.activeProfile);
  } 
  #endif
  #ifdef HAVE_PID
  dutyUpdate();
 // modelAdjust();  
  #endif
  #ifdef PREDICTIVE_POWER
  // The graph is optional background traffic. Give actuator updates priority.
  if (systemState.startupInitFinished && !configurationActionBusy()) {
    lcdSendFlowData(runningCfg);
  }
  #endif

  
//https://www.rapidtables.com/web/color/RGB_Color.html
  espCommsSendSensorData(currentState);
  sysHealthCheck(SYS_PRESSURE_IDLE);

}

//##############################################################################################################################
//#############################################___________SENSORS_READ________##################################################
//##############################################################################################################################


static void sensorsRead(void) {
  sensorReadSwitches();
  espCommsReadData();
  sensorsReadTemperature();
  if (controlFaultMessage) return;
  sensorsReadPressure();
  if (controlFaultMessage) return;
  sensorsReadWeight();
  calculateWeightAndFlow();
  updateStartupTimer();
  readTankWaterLevel();
  doLed();
}

static void sensorReadSteamSwitch(void) {
  const bool steamWasOn = currentState.steamSwitchState;
  currentState.steamSwitchState = steamState();
  if (steamWasOn && !currentState.steamSwitchState) {
    setPumpOff();
    setSteamValveRelayOff();
    setSteamBoilerRelayOff();
    #ifdef HAVE_PID
    setHeaterPwm(0, runningCfg.hpwr);
    pidOutput = 0.0f;
    #else
    setBoilerOff();
    #endif
    lcdTargetState(static_cast<int>(HEATING::MODE_brew));
  }
}

static void sensorReadSwitches(void) {
  #ifdef PREDICTIVE_POWER
  static bool brewSwitch = false;
  #endif

  currentState.brewSwitchState = brewState();
  sensorReadSteamSwitch();
  currentState.hotWaterSwitchState = waterPinState() || (currentState.brewSwitchState && currentState.steamSwitchState); // use either an actual switch, or the GC/GCP switch combo
  #ifdef PREDICTIVE_POWER
  if(currentState.brewSwitchState&&!currentState.hotWaterSwitchState)
  {
    if (!brewSwitch)
    brewpreheatTimer= runningCfg.brewPreheat && (selectedOperationalMode != OPERATION_MODES::OPMODE_manual) ?  millis() + runningCfg.Preheat : millis();
  }
  else brewpreheatTimer=millis();
  brewSwitch = currentState.brewSwitchState;
  #endif
}

static void sensorsReadTemperature(void) {
  static bool sampled = false;
  if (!sampled || millis() - thermoTimer > GET_KTYPE_READ_EVERY) {
    thermoTimer = millis();
    sampled = true;
    #ifndef DEBUG_MODE
    const float raw = thermocoupleRead();
    if (!validTemperatureEncoding(raw)) {
      latchControlFault("TEMP READ ERROR");
      return;
    }
    // Keep the absolute cutoff independent of the configured temperature offset.
    if (raw >= SafetyTemperature) {
      LOG_ERROR("Thermocouple over temperature: %u C before offset", static_cast<unsigned>(raw));
      latchControlFault("COOLDOWN");
      return;
    }
    currentState.temperature = raw - runningCfg.offsetTemp;
    if (currentState.temperature <= 0.0f) {
      latchControlFault("TEMP READ ERROR");
      return;
    }
    #else
    currentState.temperature = 94.0f + 2*(float)rand()/RAND_MAX-1.0f;
    #endif
    currentState.smootedTemperature=smoothTemperture.updateEstimate(currentState.temperature);
    currentState.temperature=currentState.smootedTemperature;
  }
}

static void updateFaultTemperature(void) {
  constexpr uint32_t faultSampleIntervalMs = 250;
  const uint32_t now = millis();
  if (!thermocoupleReady || now - thermoTimer < faultSampleIntervalMs) return;
  thermoTimer = now;

  // Read only for the display. Leave the control measurements and fault latch untouched.
  const float raw = thermocoupleRead();
  if (!validTemperatureEncoding(raw)) return;
  const float temperature = raw - runningCfg.offsetTemp;
  if (temperature <= 0.0f || temperature > UINT16_MAX) return;
  const auto degrees = static_cast<uint16_t>(temperature);
  lcdSetTemperature(degrees);
  lcdSetTemperatureDecimal(static_cast<uint16_t>((temperature - degrees) * 10.f));
}

static void sensorsReadWeight(void) {
  uint32_t elapsedTime = millis() - scalesTimer;

  if (elapsedTime > GET_SCALES_READ_EVERY) {
  currentState.scalesPresent = scalesIsPresent();
    if (currentState.scalesPresent) {
      if (currentState.tarePending) {
        scalesTare();
        weightMeasurements.clear();
        weightMeasurements.add(scalesGetWeight());
        currentState.tarePending = false;
    }
      else {
        weightMeasurements.add(scalesGetWeight());
      }
    currentState.weight = weightMeasurements.latest().value;

    if (brewActive) {
        currentState.shotWeight = currentState.tarePending ? 0.f : currentState.weight;
      currentState.weightFlow = fmax(0.f, weightMeasurements.measurementChange().changeSpeed());
      currentState.smoothedWeightFlow = smoothScalesFlow.updateEstimate(currentState.weightFlow);
    }
    }
    scalesTimer = millis();
  }
}

static void sensorsReadPressure(void) {
  static bool sampled = false;
  uint32_t elapsedTime = millis() - pressureTimer;

  if (!sampled || elapsedTime > GET_PRESSURE_READ_EVERY) {
    float elapsedTimeSec = elapsedTime / 1000.f;
    #ifndef DEBUG_MODE
    if (!getPressure(currentState.pressure)) {
      latchControlFault("PRESSURE READ ERROR");
      getAdsError(); // Try bus recovery only after the outputs are safe.
      return;
    }
    #else
    currentState.pressure = 3.0f;
    #endif
    previousSmoothedPressure = currentState.smoothedPressure;
    currentState.smoothedPressure = smoothPressure.updateEstimate(currentState.pressure);
    currentState.pressureChangeSpeed = sampled ?
      (currentState.smoothedPressure - previousSmoothedPressure) / elapsedTimeSec : 0.0f;
    sampled = true;
    pressureTimer = millis();
  }
}

static long sensorsReadFlow(float elapsedTimeSec) {
  long pumpClicks = getAndResetClickCounter();
  currentState.pumpClicks = (float) pumpClicks / elapsedTimeSec;

  currentState.pumpFlow = getPumpFlow(currentState.pumpClicks, currentState.smoothedPressure);

  previousSmoothedPumpFlow = currentState.smoothedPumpFlow;
  // Some flow smoothing
  currentState.smoothedPumpFlow = smoothPumpFlow.updateEstimate(currentState.pumpFlow);
  currentState.pumpFlowChangeSpeed = (currentState.smoothedPumpFlow - previousSmoothedPumpFlow) / elapsedTimeSec;
  return pumpClicks;
}

static void calculateWeightAndFlow(void) {
  uint32_t elapsedTime = millis() - flowTimer;

  // Hot-water mode may use the brew switch, but it must not advance shot weight or predictor volume.
  if (brewActive && !currentState.hotWaterSwitchState) {
    // Marking for tare in case smth has gone wrong and it has exited tare already.
    if (currentState.weight < -.3f) currentState.tarePending = true;

    if (elapsedTime > REFRESH_FLOW_EVERY) {
      flowTimer = millis();
      float elapsedTimeSec = elapsedTime / 1000.f;
      long pumpClicks = sensorsReadFlow(elapsedTimeSec);
      float consideredFlow = currentState.smoothedPumpFlow * elapsedTimeSec;
      // Update predictive class with our current phase
      CurrentPhase& phase = phaseProfiler.getCurrentPhase();
      predictiveWeight.update(currentState, phase, runningCfg);

      // Start the predictive weight calculations when conditions are true
      if (predictiveWeight.isOutputFlow() || currentState.weight > 0.4f) {
        float flowPerClick = getPumpFlowPerClick(currentState.smoothedPressure);
        float actualFlow = (consideredFlow > pumpClicks * flowPerClick) ? consideredFlow : pumpClicks * flowPerClick;
        /* Probabilistically the flow is lower if the shot is just started winding up and we're flow profiling,
        once pressure stabilises around the setpoint the flow is either stable or puck restriction is high af. */
        if ((ACTIVE_PROFILE(runningCfg).mfProfileState || ACTIVE_PROFILE(runningCfg).tpType) && currentState.pressureChangeSpeed > 0.15f) {
          if ((currentState.smoothedPressure < ACTIVE_PROFILE(runningCfg).mfProfileStart * 0.9f) 
          || (currentState.smoothedPressure < ACTIVE_PROFILE(runningCfg).tfProfileStart * 0.9f)) {
            actualFlow *= 0.3f;
          }
        }
        #if defined(HAVE_GAGGIA_V2) && defined(EXTRA_PUCK_DATA)
        // Continue the diagnostic from its pre-output seed with exactly the same volume
        // used by predictive shot weight. This makes (final - flow-start) equal predicted dose.
        if (predictiveWeight.isOutputFlow()) currentState.waterPumpedInShot += actualFlow;
        #endif
        currentState.consideredFlow = smoothConsideredFlow.updateEstimate(actualFlow);
        currentState.shotWeight = currentState.scalesPresent ? currentState.shotWeight : currentState.shotWeight + actualFlow;
      }
      currentState.waterPumped += consideredFlow;
    }
  } else {
    currentState.consideredFlow = 0.f;
    currentState.pumpClicks = getAndResetClickCounter();
    flowTimer = millis();
  }
}

static void readTankWaterLevel(void) {
  // Sample at the range sensor's 50 ms cadence on every page. Brewing
  // and descaling use this reading even when Home is not visible.
  constexpr uint32_t sampleIntervalMs = 50;
  const uint32_t now = millis();
  static uint32_t lastSampleAt = now - sampleIntervalMs;
  if (now - lastSampleAt < sampleIntervalMs) return;
  lastSampleAt = now;
  currentState.waterLvl = tof.readLvl();
}

//##############################################################################################################################
//############################################______PAGE_CHANGE_VALUES_REFRESH_____#############################################
//##############################################################################################################################
static void applyLiveSettings(const eepromValues_t &settings) {
  // Change derived controller parameters only after the whole read succeeds.
#ifdef PREDICTIVE_POWER
  if (settings.HPower != runningCfg.HPower) powerprofile.flowCapacity(settings.HPower);
#endif
#ifdef HAVE_PID
  if (settings.PGain != runningCfg.PGain || settings.IGain != runningCfg.IGain) {
    heaterControl.SetTunings(settings.PGain, settings.IGain, 0.0f);
  }
#endif
  runningCfg = settings;
}

static void pageValuesRefresh() {
  pageRefreshPending = true;
}

//#############################################################################################
//############################____OPERATIONAL_MODE_CONTROL____#################################
//#############################################################################################
static void modeSelect(void) {
  if (!systemState.startupInitFinished) return;

  // Physical steam can preempt cleaning even while its page is still active.
  if (currentState.steamSwitchState || selectedOperationalMode != OPERATION_MODES::OPMODE_descale) {
    cancelDescalePulse();
  }

  if (!brewActive || currentState.steamSwitchState ||
      selectedOperationalMode != OPERATION_MODES::OPMODE_manual) {
    // A reply from the previous manual brew must not carry into the next one.
    lcdCancelManualFlowRead();
  }

  if (currentState.steamSwitchState) {
    nonBrewModeActive = true;
    if (currentState.hotWaterSwitchState) {
      setSteamValveRelayOff();
      setSteamBoilerRelayOff();
      lcdTargetState(static_cast<int>(HEATING::MODE_brew));
      hotWaterMode(currentState);
    } else {
      steamCtrl(runningCfg, currentState);
    }
    return;
  }

  switch (selectedOperationalMode) {
    //REPLACE ALL THE BELOW WITH OPMODE_auto_profiling
    case OPERATION_MODES::OPMODE_straight9Bar:
    case OPERATION_MODES::OPMODE_justPreinfusion:
    case OPERATION_MODES::OPMODE_justPressureProfile:
    case OPERATION_MODES::OPMODE_preinfusionAndPressureProfile:
    case OPERATION_MODES::OPMODE_flowPreinfusionStraight9BarProfiling:
    case OPERATION_MODES::OPMODE_justFlowBasedProfiling:
    case OPERATION_MODES::OPMODE_FlowBasedPreinfusionPressureBasedProfiling:
    case OPERATION_MODES::OPMODE_everythingFlowProfiled:
    case OPERATION_MODES::OPMODE_pressureBasedPreinfusionAndFlowProfile:
      nonBrewModeActive = false;
      if (currentState.hotWaterSwitchState) hotWaterMode(currentState);
      else {
        profiling();
        steamTime = millis();
      }
      break;
    case OPERATION_MODES::OPMODE_manual:
      nonBrewModeActive = false;
      if (!currentState.steamSwitchState) steamTime = millis();
      manualFlowControl();
      break;
    case OPERATION_MODES::OPMODE_flush:
      nonBrewModeActive = true;
      if (!currentState.steamSwitchState) steamTime = millis();
      #ifdef HAVE_GAGGIA_V2
      // Flush is unsupported on V2. Make outputs safe before redirecting the display.
      flushDeactivated();
      setSteamValveRelayOff();
      setSteamBoilerRelayOff();
      #ifdef HAVE_PID
      setHeaterPwm(0, runningCfg.hpwr);
      #else
      setBoilerOff();
      #endif
      disableFlush();
      #else
      backFlush(currentState);
      #ifdef HAVE_PID
      // The timer ISR owns the boiler relay, so clear its duty cycle rather than only the pin.
      if(brewActive)
      {
        setHeaterPwm(0, runningCfg.hpwr);
      }
      else
      {
         justDoCoffee(runningCfg, currentState, false);
      }

      #else
      brewActive ? setBoilerOff() : justDoCoffee(runningCfg, currentState, false);
      #endif
      #endif
      break;
    case OPERATION_MODES::OPMODE_descale:
      nonBrewModeActive = true;
      if (!currentState.steamSwitchState) steamTime = millis();
      deScale(runningCfg, currentState);
      break;
    default:
      pageValuesRefresh();
      break;
  }
}

//#############################################################################################
//################################____LCD_REFRESH_CONTROL___###################################
//#############################################################################################

static void lcdRefresh(void) {
  uint16_t tempDecimal;

  const uint32_t now = millis();
  static uint32_t lastRefreshAt = now - REFRESH_SCREEN_EVERY;
  // Measure elapsed time so a refresh due around millis() rollover is not lost.
  if (now - lastRefreshAt >= REFRESH_SCREEN_EVERY) {
    /*LCD pressure output, as a measure to beautify the graphs locking the live pressure read for the LCD alone*/
    #ifdef BEAUTIFY_GRAPH
      lcdSetPressure(currentState.smoothedPressure * 10.f);
    #else
      lcdSetPressure(
        currentState.pressure > 0.f
          ? currentState.pressure * 10.f
          : 0.f
      );
    #endif

    /*LCD temp output*/
    float brewTempSetPoint = ACTIVE_PROFILE(runningCfg).setpoint + runningCfg.offsetTemp; 
    // float liveTempWithOffset = currentState.temperature - runningCfg.offsetTemp;
    
    currentState.waterTemperature = (currentState.temperature > (float)ACTIVE_PROFILE(runningCfg).setpoint && currentState.brewSwitchState)
      ? currentState.temperature / (float)brewTempSetPoint + (float)ACTIVE_PROFILE(runningCfg).setpoint
      : currentState.temperature;
      //displays real temperature
      currentState.waterTemperature=currentState.temperature;
    lcdSetTemperature(std::floor((uint16_t)currentState.waterTemperature));

    // Change color of temperature display based on boiler heater activity 
    switch (lcdCurrentPageId)
    {
    case NextionPage::Home:
    case NextionPage::BrewManual: 
      lcdSetHeater(systemState.heaterState?64171:2016,lcdCurrentPageId); //heating 64171, not heating 2016 (green)
      break;
    case NextionPage::BrewGraph:
      lcdSetHeater(systemState.heaterState?63488:2016,lcdCurrentPageId); //heating 63488, not heating 2016 (green) 
    break; 
    default:
      break;
    }
    

    /*LCD weight & temp & water lvl output*/

    switch (lcdCurrentPageId) {
      case NextionPage::Home:
        // temp decimal handling
        tempDecimal = (currentState.waterTemperature - (uint16_t)currentState.waterTemperature) * 10;
        lcdSetTemperatureDecimal(tempDecimal);
        // water lvl
        lcdSetTankWaterLvl(currentState.waterLvl);
        //weight
        if (homeScreenScalesEnabled) lcdSetWeight(currentState.weight);
        #ifdef ZERO_CROSS_LCD_DIAGNOSTIC
        lcdShowZeroCrossRate();
        #endif
        break;
      case NextionPage::BrewGraph:
            #if defined(EXTRA_PUCK_DATA) && defined(PREDICTIVE_POWER)
            if(flowerror>254)
            {
               lcdSetPuckData(lcdCurrentPageId,currentState);
            }
            else
            { //lcdShowPopup("1");
              lcdWriteVolumeError(flowerror);
            }
            #endif
      case NextionPage::BrewManual: {
        // temp decimal handling
        tempDecimal = (currentState.waterTemperature - (uint16_t)currentState.waterTemperature) * 10;
        lcdSetTemperatureDecimal(tempDecimal);
        // Publish zero after a tare or reset to clear the previous reading.
        // Keep the existing negative-weight indication and display signed zero as 0.0g.
        const float displayedWeight = currentState.shotWeight > -0.8f ? currentState.shotWeight : -0.9f;
        lcdSetWeight(displayedWeight == 0.f ? 0.f : displayedWeight);
        /*LCD flow output*/
        lcdSetFlow( currentState.smoothedPumpFlow * 10.f);
        break;
      }
      default:
        break; // don't push needless data on other pages
    }

  #ifdef DEBUG_ENABLED
    lcdShowDebug(readTempSensor(), getAdsError());
  #endif

    /*LCD timer and warmup*/
    if (brewActive) {
      // Use the same unsigned elapsed time as the brew profiler.
      const uint32_t elapsedMs = now - static_cast<uint32_t>(brewingTimer);
      lcdSetBrewTimer(elapsedMs / 1000U);
      lcdBrewTimerStart(); // nextion timer start
      #ifndef USE_NEXTION_FLAGS
      lcdWarmupStateStop(); // Flagging warmup notification on Nextion needs to stop (if enabled)
      #endif
    } else {
      lcdBrewTimerStop(); // nextion timer stop
    }

    lastRefreshAt = millis();
  }
}
//#############################################################################################
//###################################____SAVE_BUTTON____#######################################
//#############################################################################################
static bool settingsRestartRequired() {
  if (!defaultsRestartPending) return false;
  if (!configurationActionBusy()) lcdShowPopup("Restart to apply defaults");
  return true;
}

static bool eepromActionAllowed() {
  if (settingsRestartRequired()) return false;
  if (systemState.startupInitFinished && !configurationActionBusy()) return true;
  // A popup would navigate away from the active screen.
  LOG_INFO("Nextion EEPROM action rejected while machine is busy");
  return false;
}

static constexpr char settingsSavedMessage[] = "Update successful!";

static bool tryEepromWrite(const eepromValues_t &eepromValues, const char *successMessage) {
  // A switch can change while a settings save is fetching values from Nextion.
  if (!eepromActionAllowed()) return false;
//just fo safety turn boiler off
  #ifdef HAVE_PID
  setHeaterPwm(0, runningCfg.hpwr);
  #else
  setBoilerOff();
  #endif
  // Start the potentially blocking EEPROM emulation write from a full watchdog interval.
  watchdogReload();
  //while (systemState.heaterState);
  //watchdogReload();
  const EepromWriteResult result = eepromWrite(eepromValues);
  watchdogReload(); // reload the watchdog timer on expensive operations
  switch (result) {
    case EepromWriteResult::Saved:
      lcdShowPopup(successMessage);
      return true;
    case EepromWriteResult::InvalidValues:
      lcdShowPopup("Data out of range!");
      break;
    case EepromWriteResult::StorageError:
      lcdShowPopup("EEPROM save failed!");
      break;
  }
  return false;
}

bool lcdSwitchActiveToStoredProfile(const eepromValues_t & storedSettings) {
  if (settingsRestartRequired()) return false;
  if (configurationActionBusy()) {
    LOG_INFO("Nextion profile change rejected while machine is busy");
    return false;
  }
  const int selected = lcdGetSelectedProfile();
  // A physical operation may have been requested while waiting for pId.
  if (selected < 0 || configurationActionBusy()) return false;
  runningCfg.activeProfile = selected;
  ACTIVE_PROFILE(runningCfg) = storedSettings.profiles[runningCfg.activeProfile];
//TODO switch PowerProfile
  updateProfilerPhases();
  lcdUploadProfile(runningCfg);
  return true;
}

// Save the desired temp values to EEPROM
void lcdSaveSettingsTrigger(void) {
  if (settingsJob != SettingsJob::None || !eepromActionAllowed()) return;
  LOG_VERBOSE("Saving values to EEPROM");
  if (!lcdStartSettingsRead(lcdCurrentPageId, runningCfg.activeProfile)) {
    lcdShowPopup("Settings read failed");
    return;
  }
  settingsToSave = eepromGetCurrentValues();
  settingsJob = SettingsJob::SavePage;
}

void lcdSaveProfileTrigger(void) {
  if (settingsJob != SettingsJob::None || !eepromActionAllowed()) return;
  LOG_VERBOSE("Saving profile to EEPROM");
  // The keyboard emits Save before returning to Home. Wait for that page
  // notification before requesting the profile name or the profile fields.
  profileSavePageGeneration = lcdTouchPageGeneration();
  profileSaveRequestedAt = millis();
  settingsJob = SettingsJob::SaveProfileAfterHome;
}

static void serviceSettingsReads() {
  // Sampled and raw switch states can change between any two replies.
  if (configurationActionBusy() || lcdNeedsRestore()) {
    if (settingsJob == SettingsJob::PageChange) pageRefreshPending = true;
    lcdCancelSettingsRead();
    settingsJob = SettingsJob::None;
    return;
  }
  if (settingsJob == SettingsJob::SaveProfileAfterHome) {
    constexpr uint32_t returnTimeoutMs = 1000;
    if (millis() - profileSaveRequestedAt >= returnTimeoutMs) {
      settingsJob = SettingsJob::None;
      lcdShowPopup("Profile read failed");
      return;
    }
    if (lcdPageGeneration() == profileSavePageGeneration) return;
    if (lcdCurrentPageId != NextionPage::Home) {
      settingsJob = SettingsJob::None;
      return;
    }
    if (!lcdStartSettingsRead(NextionPage::Home, runningCfg.activeProfile, true)) return;
    settingsToSave = eepromGetCurrentValues();
    settingsJob = SettingsJob::SaveProfile;
  }
  if (settingsJob == SettingsJob::None) {
    if (!pageRefreshPending && lcdCurrentPageId == lcdLastCurrentPageId) return;
    if (lcdNumberReadBusy()) return;
    // Read the page being left, except when returning from the numeric
    // keyboard or leaving the independently polled LED preview page.
    const NextionPage settingsPage =
        (lcdLastCurrentPageId == NextionPage::KeyboardNumeric || lcdLastCurrentPageId == NextionPage::Led)
            ? lcdCurrentPageId
            : lcdLastCurrentPageId;
    if (!lcdStartSettingsRead(defaultsRestartPending ? NextionPage::Unknown : settingsPage,
                              runningCfg.activeProfile)) return;
    settingsJob = SettingsJob::PageChange;
  }

  if (settingsJob == SettingsJob::PageChange) {
    eepromValues_t candidate = runningCfg;
    LcdPageValues values;
    const LcdSettingsResult result = lcdPollSettingsRead(candidate, &values);
    if (result == LcdSettingsResult::Pending) return;
    settingsJob = SettingsJob::None;
    if (result == LcdSettingsResult::Cancelled || configurationActionBusy()) {
      pageRefreshPending = true;
      return;
    }
    if (result == LcdSettingsResult::Ready) applyLiveSettings(candidate);
    if (values.scalesEnabled >= 0) homeScreenScalesEnabled = values.scalesEnabled != 0;
    modeRefreshPending = !acceptDisplayMode(values.mode);
    updateProfilerPhases();
    lcdLastCurrentPageId = lcdCurrentPageId;
    pageRefreshPending = false;
    return;
  }

  const bool fullProfile = settingsJob == SettingsJob::SaveProfile;
  const LcdSettingsResult result = lcdPollSettingsRead(settingsToSave);
  if (result == LcdSettingsResult::Pending) return;
  settingsJob = SettingsJob::None;
  if (result == LcdSettingsResult::Cancelled || !eepromActionAllowed()) return;
  if (result == LcdSettingsResult::Failed) {
    lcdShowPopup(fullProfile ? "Profile read failed" : "Settings read failed");
    return;
  }
  memcpy(settingsToSave.flowData, runningCfg.flowData, sizeof(settingsToSave.flowData));
  tryEepromWrite(settingsToSave, settingsSavedMessage);
}

void lcdResetSettingsTrigger(void) {
  // Pump calibration, scales, and the boiler estimator load at startup.
  // Keep the live settings together and prevent stale HMI edits from
  // overwriting the verified defaults before that startup.
  if (tryEepromWrite(eepromGetDefaultValues(), "Defaults saved. Restart machine.")) {
    defaultsRestartPending = true;
  }
}

void lcdLoadDefaultProfileTrigger(void) {
  if (lcdSwitchActiveToStoredProfile(eepromGetDefaultValues())) lcdShowPopup("Profile loaded!");
}

void lcdScalesTareTrigger(void) {
  LOG_VERBOSE("Tare scales");
  if (currentState.scalesPresent) currentState.tarePending = true;
}

void lcdHomeScreenScalesTrigger(void) {
  LOG_VERBOSE("Scales enabled or disabled");
  lcdUpdateHomeScreenScalesEnabled(homeScreenScalesEnabled);
}

void lcdBrewGraphScalesTareTrigger(void) {
  LOG_VERBOSE("Predictive scales tare action completed!");
  if (currentState.scalesPresent) {
    currentState.tarePending = true;
  }
  else {
      currentState.shotWeight = 0.f;
      predictiveWeight.setIsForceStarted(true);
}
}

void lcdRefreshElementsTrigger(void) {
  if (settingsRestartRequired()) return;
  if (runningCfg.activeProfile >= MAX_PROFILES) return;
  eepromValues_t eepromCurrentValues = eepromGetCurrentValues();
  // A quick profile switch updates the running selection. Use that slot's
  // stored values when loading the other type, even if EEPROM last saved a
  // different selection.
  eepromCurrentValues.activeProfile = runningCfg.activeProfile;

  // Skip the upload if the selected type could not be read from this page.
  auto &profile = ACTIVE_PROFILE(eepromCurrentValues);
  switch (lcdCurrentPageId) {
    case NextionPage::BrewPreinfusion:
      if (!lcdGetPreinfusionFlowState(profile.preinfusionFlowState)) return;
      break;
    case NextionPage::BrewProfiling:
      if (!lcdGetProfileFlowState(profile.mfProfileState)) return;
      break;
    case NextionPage::BrewTransitionProfile:
      if (!lcdGetTransitionFlowState(profile.tpType)) return;
      break;
    default:
      return;
  }

  // Make the necessary changes
  uploadPageCfg(eepromCurrentValues, systemState);
  // refresh the screen elements
  pageValuesRefresh();
}

void lcdQuickProfileSwitch(void) {
  if (lcdSwitchActiveToStoredProfile(eepromGetCurrentValues())) lcdShowPopup("Profile switched!");
}
#ifdef PREDICTIVE_POWER
void lcdSaveFlowDataTrigger(void)
{
   LOG_VERBOSE("Saving flow profile to EEPROM");
  eepromValues_t eepromCurrentValues = eepromGetCurrentValues();
  memcpy(eepromCurrentValues.flowData,runningCfg.flowData,MAX_PROFILES*FLOWDATA);
  tryEepromWrite(eepromCurrentValues, settingsSavedMessage);

}
#endif

void lcdLedBrightnessTrigger(void) {
//  uint8_t newTankLed = getTankLed();
//  setTankLed(newTankLed);
}

void setTankLed(uint8_t newTankLed) {
 //  analogWrite(ledPin, newTankLed);
}
//#############################################################################################
//###############################____PROFILING_CONTROL____#####################################
//#############################################################################################
static void updateProfilerPhases(void) {
  float shotTarget = -1.f;

  if (ACTIVE_PROFILE(runningCfg).stopOnWeightState) {
    shotTarget = (ACTIVE_PROFILE(runningCfg).shotStopOnCustomWeight < 1.f)
      ? ACTIVE_PROFILE(runningCfg).shotDose * ACTIVE_PROFILE(runningCfg).shotPreset
      : ACTIVE_PROFILE(runningCfg).shotStopOnCustomWeight;
  }

  //update global stop conditions (currently only stopOnWeight is configured in nextion)
  profile.globalStopConditions = GlobalStopConditions{ .weight=shotTarget };

  profile.clear();

  //Setup release pressure + fill@7ml/sec
  if (runningCfg.basketPrefill) {
    #ifdef HAVE_GAGGIA_V2
    addFillBasketPhase(4.f);
    #else
    addFillBasketPhase(7.f);
    #endif
  }

  // Setup pre-infusion if needed
  if (ACTIVE_PROFILE(runningCfg).preinfusionState) {
    addPreinfusionPhases();
  }

  // Setup the soak phase if neecessary
  if (ACTIVE_PROFILE(runningCfg).soakState) {
    addSoakPhase();
  }
  preInfusionFinishedPhaseIdx = profile.phaseCount();

  addMainExtractionPhasesAndRamp();
}

void addPreinfusionPhases() {
  if (ACTIVE_PROFILE(runningCfg).preinfusionFlowState) { // flow based PI enabled
    float isPressureAbove = ACTIVE_PROFILE(runningCfg).preinfusionPressureAbove ? ACTIVE_PROFILE(runningCfg).preinfusionFlowPressureTarget : -1.f;
    float isWeightAbove = ACTIVE_PROFILE(runningCfg).preinfusionWeightAbove > 0.f ? ACTIVE_PROFILE(runningCfg).preinfusionWeightAbove : -1.f;
    float isWaterPumped = ACTIVE_PROFILE(runningCfg).preinfusionFilled > 0.f ? ACTIVE_PROFILE(runningCfg).preinfusionFilled : -1.f;

    addFlowPhase(Transition{ ACTIVE_PROFILE(runningCfg).preinfusionFlowVol }, ACTIVE_PROFILE(runningCfg).preinfusionFlowPressureTarget, ACTIVE_PROFILE(runningCfg).preinfusionFlowTime * 1000, isPressureAbove, -1, isWeightAbove, isWaterPumped);
  }
  else { // pressure based PI enabled
    // For now handling phase switching on restrictions here but as this grow will have to deal with it otherwise.
    float isPressureAbove = ACTIVE_PROFILE(runningCfg).preinfusionPressureAbove ? ACTIVE_PROFILE(runningCfg).preinfusionBar : -1.f;
    float isWeightAbove = ACTIVE_PROFILE(runningCfg).preinfusionWeightAbove > 0.f ? ACTIVE_PROFILE(runningCfg).preinfusionWeightAbove : -1.f;
    float isWaterPumped = ACTIVE_PROFILE(runningCfg).preinfusionFilled > 0.f ? ACTIVE_PROFILE(runningCfg).preinfusionFilled : -1.f;

    addPressurePhase(Transition{ ACTIVE_PROFILE(runningCfg).preinfusionBar }, ACTIVE_PROFILE(runningCfg).preinfusionPressureFlowTarget, ACTIVE_PROFILE(runningCfg).preinfusionSec * 1000, isPressureAbove, -1, isWeightAbove, isWaterPumped);
  }
}

void addSoakPhase() {
    uint16_t phaseSoak = ACTIVE_PROFILE(runningCfg).preinfusionFlowState ? ACTIVE_PROFILE(runningCfg).soakTimeFlow : ACTIVE_PROFILE(runningCfg).soakTimePressure;
    float maintainFlow = ACTIVE_PROFILE(runningCfg).soakKeepFlow > 0.f ? ACTIVE_PROFILE(runningCfg).soakKeepFlow : -1.f;
    float maintainPressure = ACTIVE_PROFILE(runningCfg).soakKeepPressure > 0.f ? ACTIVE_PROFILE(runningCfg).soakKeepPressure : -1.f;
    float isPressureBelow = ACTIVE_PROFILE(runningCfg).soakBelowPressure > 0.f ? ACTIVE_PROFILE(runningCfg).soakBelowPressure : -1.f;
    float isPressureAbove = ACTIVE_PROFILE(runningCfg).soakAbovePressure > 0.f ? ACTIVE_PROFILE(runningCfg).soakAbovePressure : -1.f;
    float isWeightAbove = ACTIVE_PROFILE(runningCfg).soakAboveWeight > 0.f ? ACTIVE_PROFILE(runningCfg).soakAboveWeight : -1.f;

    if (maintainPressure > 0.f)
      addPressurePhase(Transition{maintainPressure}, (maintainFlow > 0.f ? maintainFlow : 2.5f), phaseSoak * 1000, isPressureAbove, isPressureBelow, isWeightAbove, -1);
    else if(maintainFlow > 0.f)
      addFlowPhase(Transition{maintainFlow},  -1, phaseSoak * 1000, isPressureAbove, isPressureBelow, isWeightAbove, -1);
    else
      addPressurePhase(Transition{maintainPressure}, maintainFlow, phaseSoak * 1000, isPressureAbove, isPressureBelow, isWeightAbove, -1);
}

void addMainExtractionPhasesAndRamp() {
  int rampPhaseIndex = -1;

  // Stored durations are in seconds. Use a wide type for milliseconds so
  // holds and ramps above 65 seconds cannot wrap to a shorter phase.
  if (ACTIVE_PROFILE(runningCfg).profilingState) {
    if (ACTIVE_PROFILE(runningCfg).tpState) {
      // ----------------- Transition Profile ----------------- //
      if (ACTIVE_PROFILE(runningCfg).tpType) { // flow based profiling enabled
        /* Setting the phase specific restrictions */
        /* ------------------------------------------ */
        float fpStart = ACTIVE_PROFILE(runningCfg).tfProfileStart;
        float fpEnd = ACTIVE_PROFILE(runningCfg).tfProfileEnd;
        const long fpHold = ACTIVE_PROFILE(runningCfg).tfProfileHold * 1000L;
        float holdLimit = ACTIVE_PROFILE(runningCfg).tfProfileHoldLimit > 0.f ? ACTIVE_PROFILE(runningCfg).tfProfileHoldLimit : -1;
        TransitionCurve curve = (TransitionCurve)ACTIVE_PROFILE(runningCfg).tfProfileSlopeShape;
        const long curveTime = ACTIVE_PROFILE(runningCfg).tfProfileSlope * 1000L;
        /* ------------------------------------------ */

        if (fpStart > 0.f && fpHold > 0) {
          addFlowPhase(Transition{ fpStart }, holdLimit, fpHold, -1, -1, -1, -1);
          if (rampPhaseIndex < 0) rampPhaseIndex = static_cast<int>(profile.phaseCount()) - 1;
        }
        addFlowPhase(Transition{ fpStart, fpEnd, curve, curveTime }, ACTIVE_PROFILE(runningCfg).tfProfilingPressureRestriction, curveTime, -1, -1, -1, -1);
        if (rampPhaseIndex < 0) rampPhaseIndex = static_cast<int>(profile.phaseCount()) - 1;
      }
      else { // pressure based profiling enabled
        /* Setting the phase specific restrictions */
        /* ------------------------------------------ */
        float ppStart = ACTIVE_PROFILE(runningCfg).tpProfilingStart;
        float ppEnd = ACTIVE_PROFILE(runningCfg).tpProfilingFinish;
        const long ppHold = ACTIVE_PROFILE(runningCfg).tpProfilingHold * 1000L;
        float holdLimit = ACTIVE_PROFILE(runningCfg).tpProfilingHoldLimit > 0.f ? ACTIVE_PROFILE(runningCfg).tpProfilingHoldLimit : -1;
        TransitionCurve curve = (TransitionCurve)ACTIVE_PROFILE(runningCfg).tpProfilingSlopeShape;
        const long curveTime = ACTIVE_PROFILE(runningCfg).tpProfilingSlope * 1000L;
        /* ------------------------------------------ */

        if (ppStart > 0.f && ppHold > 0) {
          addPressurePhase(Transition{ ppStart }, holdLimit, ppHold, -1, -1, -1, -1);
          if (rampPhaseIndex < 0) rampPhaseIndex = static_cast<int>(profile.phaseCount()) - 1;
        }
        addPressurePhase(Transition{ ppStart, ppEnd, curve, curveTime }, ACTIVE_PROFILE(runningCfg).tpProfilingFlowRestriction, curveTime, -1, -1, -1, -1);
        if (rampPhaseIndex < 0) rampPhaseIndex = static_cast<int>(profile.phaseCount()) - 1;
      }
    }

    // ----------------- Main Profile ----------------- //
    if (ACTIVE_PROFILE(runningCfg).mfProfileState) { // flow based profiling enabled
      /* Setting the phase specific restrictions */
      /* ------------------------------------------ */
      float fpStart = ACTIVE_PROFILE(runningCfg).mfProfileStart;
      float fpEnd = ACTIVE_PROFILE(runningCfg).mfProfileEnd;
      TransitionCurve curve = (TransitionCurve)ACTIVE_PROFILE(runningCfg).mfProfileSlopeShape;
      const long curveTime = ACTIVE_PROFILE(runningCfg).mfProfileSlope * 1000L;

      /* ------------------------------------------ */
      addFlowPhase(Transition(fpStart, fpEnd, curve, curveTime), ACTIVE_PROFILE(runningCfg).mfProfilingPressureRestriction, -1, -1, -1, -1, -1);
    }
    else { // pressure based profiling enabled
      /* Setting the phase specific restrictions */
      /* ------------------------------------------ */
      float ppStart = ACTIVE_PROFILE(runningCfg).mpProfilingStart;
      float ppEnd = ACTIVE_PROFILE(runningCfg).mpProfilingFinish;
      TransitionCurve curve = (TransitionCurve)ACTIVE_PROFILE(runningCfg).mpProfilingSlopeShape;
      const long curveTime = ACTIVE_PROFILE(runningCfg).mpProfilingSlope * 1000L;
      /* ------------------------------------------ */
      addPressurePhase(Transition(ppStart, ppEnd, curve, curveTime), ACTIVE_PROFILE(runningCfg).mpProfilingFlowRestriction, -1, -1, -1, -1, -1);
    }
  } else { // Shot profiling disabled. Default to 9 bars
    addPressurePhase(Transition(9.f), -1, -1, -1, -1, -1, -1);
  }

  if (rampPhaseIndex < 0) rampPhaseIndex = static_cast<int>(profile.phaseCount()) - 1;
  insertRampPhaseIfNeeded(rampPhaseIndex);
}

// ------------ Insert a ramp phase in the rampPhaseIndex position ------------ //
void insertRampPhaseIfNeeded(int rampPhaseIndex) {
  uint16_t rampTime = ACTIVE_PROFILE(runningCfg).preinfusionRamp;
  TransitionCurve rampCurve = (TransitionCurve)ACTIVE_PROFILE(runningCfg).preinfusionRampSlope;

  // This setting belongs to the soak-to-profile transition. The Nextion preview also
  // omits it when soak is disabled, so a stale ramp value must not create a hidden phase.
  if (!ACTIVE_PROFILE(runningCfg).soakState ||
      rampPhaseIndex < 0 ||
      static_cast<size_t>(rampPhaseIndex) >= profile.phaseCount() ||
      rampTime == 0 ||
      rampCurve == TransitionCurve::INSTANT) {
    return;
  }

  // Get the phase currently in rampPhaseIndex - this is the phase we want to ramp to
  Phase targetPhase = profile.phases[static_cast<size_t>(rampPhaseIndex)];
  float targetValue = targetPhase.target.isInstant() ? targetPhase.target.end : targetPhase.target.start;

  if (targetValue <= 0) { // No ramp needed, next phase will perform a ramp.
    return;
  }

  profile.insertPhase(Phase {
    .type           = targetPhase.type,
    .target         = Transition(targetValue, rampCurve, rampTime * 1000),
    .restriction    = -1,
    .stopConditions = PhaseStopConditions{ .time=rampTime * 1000 }
  }, static_cast<size_t>(rampPhaseIndex));
}

void addFillBasketPhase(float flowRate) {
  #ifndef HAVE_GAGGIA_V2
  addFlowPhase(Transition(flowRate), -1, -1, 0.1f, -1, -1, -1);
  #else //Spring valve opens at 4.5bar
  addFlowPhase(Transition(flowRate), -1, -1, G2VALVE_PRESSURE , -1, -1, -1);
  #endif
}

void addPressurePhase(Transition pressure, float flowRestriction, int timeMs, float pressureAbove, float pressureBelow, float shotWeight, float isWaterPumped) {
  addPhase(PHASE_TYPE::PHASE_TYPE_PRESSURE, pressure, flowRestriction, timeMs, pressureAbove, pressureBelow, shotWeight, isWaterPumped);
}

void addFlowPhase(Transition flow, float pressureRestriction, int timeMs, float pressureAbove, float pressureBelow, float shotWeight, float isWaterPumped) {
  addPhase(PHASE_TYPE::PHASE_TYPE_FLOW, flow, pressureRestriction, timeMs, pressureAbove, pressureBelow, shotWeight, isWaterPumped);
}

void addPhase(PHASE_TYPE type, Transition target, float restriction, int timeMs, float pressureAbove, float pressureBelow, float shotWeight, float isWaterPumped) {
  profile.addPhase(Phase {
    .type           = type,
    .target         = target,
    .restriction    = restriction,
    .stopConditions = PhaseStopConditions{ .time=timeMs, .pressureAbove=pressureAbove, .pressureBelow=pressureBelow, .weight=shotWeight, .waterPumpedInPhase=isWaterPumped }
  });
}

void onProfileReceived(Profile& newProfile) {
}

static void profiling(void) {
  if (brewActive) { //runs this only when brew button activated and pressure profile selected
    uint32_t timeInShot = millis() - brewingTimer;
    phaseProfiler.updatePhase(timeInShot, currentState);
    CurrentPhase& currentPhase = phaseProfiler.getCurrentPhase();
    ShotSnapshot shotSnapshot = buildShotSnapshot(timeInShot, currentState, currentPhase);
    espCommsSendShotData(shotSnapshot, 100);

    if (phaseProfiler.isFinished()) {
      setPumpOff();
      closeValve();
      brewActive = false;
      #ifdef PREDICTIVE_POWER
      if (selectedOperationalMode != OPERATION_MODES::OPMODE_manual)
      {
        powerprofile.brewStop(&runningCfg.flowData, runningCfg.activeProfile);
        flowerror = powerprofile.getflowError();
      }
      #else
      powerprofile.brewStop();
      uint8_t legacyFlowError = powerprofile.getflowError();
      if (legacyFlowError > 8) lcdShowPopupNumber("Flow Error pct:", legacyFlowError);
      #endif
    } else if (currentPhase.getType() == PHASE_TYPE::PHASE_TYPE_PRESSURE) {
      float newBarValue = currentPhase.getTarget();
      float flowRestriction =  currentPhase.getRestriction();
      openValve();
      setPumpPressure(newBarValue, flowRestriction, currentState);
    } else {
      float newFlowValue = currentPhase.getTarget();
      float pressureRestriction =  currentPhase.getRestriction();
      openValve();
      setPumpFlow(newFlowValue, pressureRestriction, currentState);
    }
  } else {
    #if defined(HAVE_GAGGIA_V2) && defined(EXTRA_OPTIONS)
    // preventS PUMP deactivation during pressure maintaining phase
    if (!systemState.auxPumpAction) setPumpOff();
    #else
    setPumpOff();
    #endif
    closeValve();
  }
  // Keep that water at temp
  justDoCoffee(runningCfg, currentState, brewActive);
}

static void manualFlowControl(void) {
  // Check the physical switch before using any cached display command.
  if (brewActive && !brewState()) brewActive = false;
  const int flowTenths = brewActive ? lcdGetManualFlowVol() : -1;

  if (brewActive && flowTenths >= 0) {
    openValve();
    setPumpFlow(flowTenths / 10.0f, 0.f, currentState);
  } else {
    // Missing or invalid flow commands must stop pumping.
    setPumpOff();
    closeValve();
  }
  justDoCoffee(runningCfg, currentState, brewActive);
}

//#############################################################################################
//###################################____BREW DETECT____#######################################
//#############################################################################################

static void brewDetect(void) {
  if (!systemState.startupInitFinished) return;

  static bool paramsReset = true;
  if (currentState.brewSwitchState) {
    if (currentState.waterLvl < MIN_WATER_LVL) {
      // Stop an active brew before sending the warning. Require switch
      // release before a refill can allow another brew or preheat.
      if (brewActive) {
        setPumpOff();
        closeValve();
      }
      brewActive = false;
      paramsReset = true;
      #ifdef PREDICTIVE_POWER
      #ifdef HAVE_PID
      preheatPower = 0.0f;
      #else
      systemState.preheatPhase = false;
      #endif
      #endif
      // Descale reports its own refill instructions after shutting down.
      if (selectedOperationalMode != OPERATION_MODES::OPMODE_descale) {
        lcdShowPopup("Fill the water tank!");
      }
      return;
    }

    if(!paramsReset) {
      lcdWakeUp();
      #ifdef PREDICTIVE_POWER
      if ((!nonBrewModeActive) && (millis() < brewpreheatTimer) && ((ACTIVE_PROFILE(runningCfg).setpoint + 4.0f) >= currentState.smootedTemperature))
      { 
        #ifdef HAVE_PID  
        preheatPower = runningCfg.powerfactor * powerprofile.getFlow(&runningCfg.flowData, runningCfg.activeProfile);
        if ((currentState.smootedTemperature - ACTIVE_PROFILE(runningCfg).setpoint) > 1.0f)
          preheatPower = preheatPower - 10.0f;
        #else
        systemState.preheatPhase = true;
        predictivePower(currentState, ACTIVE_PROFILE(runningCfg).setpoint - currentState.temperature, runningCfg);
        #endif  
        //  lcdShowPopupNumber("Mode:",(uint16_t)selectedOperationalMode );
      lcdWarmupStateStop(); // Flagging warmup notification on Nextion needs to stop (if enabled) 
        int PreheatSec = (int)(brewpreheatTimer - millis()) / 1000;
        if ((PreheatSec >= 2) && (PreheatSec % 2 == 0))
        {
          char tmp[25];
          unsigned int check = snprintf(tmp, sizeof(tmp), "Preheating %2i sec.", PreheatSec);
          if (check > 0 && check <= sizeof(tmp))
          {
            lcdShowPopup(tmp);
          }
        }
        systemHealthTimer = millis() + HEALTHCHECK_EVERY;
        return;
      }
      #ifdef HAVE_PID
      preheatPower = 0.0f;
      #endif
      brewpreheatTimer = millis();
      if (selectedOperationalMode != OPERATION_MODES::OPMODE_manual) { powerprofile.brewStart(); flowerror = 255;}
      #if defined(PREDICTIVE_POWER) and !defined(HAVE_PID)
      systemState.preheatPhase = false;
      #endif
      #endif //PREDICTIVE_POWER
      brewParamsReset();
      paramsReset = true;
      brewActive = true;
    }
    // needs to be here as it creates a locking state soemtimes if not kept up to date during brew
    // mainly when shotWeight restriction kick in.
    systemHealthTimer = millis() + HEALTHCHECK_EVERY;
  } else {
     brewActive = false;
      #ifdef PREDICTIVE_POWER
          #ifdef HAVE_PID
          preheatPower = 0.0f;
          #endif
          brewpreheatTimer = millis();
          if (!nonBrewModeActive)
          {
            if (currentState.waterPumped > 10.0f)
            {
              // A completed profile has already finalized and captured its error. Only
              // finalize here when a shot was stopped outside the profile-completion path.
              if (flowerror == 255 && selectedOperationalMode != OPERATION_MODES::OPMODE_manual)
              {
                powerprofile.brewStop(&runningCfg.flowData, runningCfg.activeProfile);
                flowerror = powerprofile.getflowError();
             // lcdWriteWolumeError(powerprofile.getflowError());
             // if (flowerror > 8) //  lcdShowPopupNumber("Flow Error pct:", flowerror);
             // { 
               // lcdWriteWolumeError(flowerror);
                //char tmp[50];
                //unsigned int check = snprintf(tmp, sizeof(tmp), "Volume error %2u%%.\\rConsider parameters save!", flowerror);
                // if (check > 0 && check <= sizeof(tmp))
                //   {
                //    lcdShowPopup(tmp);
                //  }
              //}
              }
              
            }
            else
              if (selectedOperationalMode != OPERATION_MODES::OPMODE_manual) powerprofile.resetIndex();
          }
      #endif // PREDICTIVE_POWER
     currentState.pumpClicks = getAndResetClickCounter();
     if (paramsReset)
     {
      brewParamsReset();
      paramsReset = false;
    }
  }
}

static void brewParamsReset(void) {
  currentState.tarePending = true;
  currentState.shotWeight  = 0.f;
  currentState.pumpFlow    = 0.f;
  currentState.weight      = 0.f;
  currentState.waterPumped = 0.f;
  brewingTimer             = millis();
  flowTimer                = brewingTimer;
  systemHealthTimer        = brewingTimer + HEALTHCHECK_EVERY;

  weightMeasurements.clear();
  #ifdef EXTRA_PUCK_DATA
  predictiveWeight.reset(currentState);
  #else
  predictiveWeight.reset();
  #endif
  phaseProfiler.reset();
}

static inline void sysHealthCheck(float pressureThreshold) {
  //Reloading the watchdog timer, if this function fails to run MCU is rebooted
  watchdogReload();

  /*Shut down heaters if steam has been ON and unused fpr more than 10 minutes.*/
  while (currentState.isSteamForgottenON) {
    //Reloading the watchdog timer, if this function fails to run MCU is rebooted
    watchdogReload();
    sensorReadSwitches();
    lcdShowPopup("TURN STEAM OFF NOW!");
    setPumpOff();
    #ifdef HAVE_PID
    setHeaterPwm(0, runningCfg.hpwr);
    #else
    setBoilerOff();
    #endif
    setSteamBoilerRelayOff();
    currentState.isSteamForgottenON = currentState.steamSwitchState;
  }

  //Releasing the excess pressure after steaming or brewing if necessary
  #if defined LEGO_VALVE_RELAY || defined SINGLE_BOARD

  // No point going through the whole thing if this first condition isn't met.
  if (currentState.brewSwitchState || currentState.steamSwitchState || currentState.hotWaterSwitchState) {
    systemHealthTimer = millis() + HEALTHCHECK_EVERY;
    return;
  }
  // Should enter the block every "systemHealthTimer" seconds
  if (millis() >= systemHealthTimer) {
    #ifndef HAVE_GAGGIA_V2
    while (currentState.smoothedPressure >= pressureThreshold && currentState.temperature < 100.f)
    {
      //Reloading the watchdog timer, if this function fails to run MCU is rebooted
      watchdogReload();
      switch (lcdCurrentPageId) {
        case NextionPage::BrewManual:
        case NextionPage::BrewGraph:
        case NextionPage::GraphPreview:
          brewDetect();
          lcdRefresh();
          lcdListen();
          sensorsRead();
          if (controlFaultMessage) return;
          justDoCoffee(runningCfg, currentState, brewActive);
          break;
        default:
          sensorsRead();
          if (controlFaultMessage) return;
          lcdShowPopup("Releasing pressure!");
          setPumpOff();
          #ifdef HAVE_PID
          setHeaterPwm(0, runningCfg.hpwr);
          #else
          setBoilerOff();
          #endif
          setSteamValveRelayOff();
          setSteamBoilerRelayOff();
          openValve();
          break;
      }
    }
    closeValve();
    #endif // V2 has a mechanical valve and cannot actively vent trapped pressure.
    #if defined(HAVE_GAGGIA_V2) && defined(EXTRA_OPTIONS)
    if (currentState.smoothedPressure < MAINTAIN_SYS_PRESSURE &&
        !currentState.steamSwitchState && systemState.startupInitFinished) {
      // Retry the pressure check after a cooldown pulse and its off interval.
      if (!startPressureMaintenancePulse(currentState.smootedTemperature < 100.0f ? 50 : 10)) return;
    }
    #else
      //TODO implemet cooling in case of Gaggia Classic
    #endif   

    systemHealthTimer = millis() + HEALTHCHECK_EVERY;
  }
  #ifndef HAVE_GAGGIA_V2
  // Throwing a pressure release countodown.
  if (lcdCurrentPageId == NextionPage::BrewGraph) return;
  if (lcdCurrentPageId == NextionPage::BrewManual) return;

  if (currentState.smoothedPressure >= pressureThreshold && currentState.temperature < 100.f) {
    if (millis() >= systemHealthTimer - 3500ul && millis() <= systemHealthTimer - 500ul) {
      char tmp[30];
      int countdown = (int)(systemHealthTimer-millis())/1000;
      unsigned int check = snprintf(tmp, sizeof(tmp), "Dropping beats in: %i", countdown);
      if (check > 0 && check <= sizeof(tmp)) {
        lcdShowPopup(tmp);
      }
    }
  }
  #endif
  #endif
}

// Function to track time since system has started
static unsigned long getTimeSinceInit(void) {
  static unsigned long startTime = millis();
  return millis() - startTime;
}

static void fillBoiler(void) {
  #if defined LEGO_VALVE_RELAY || defined SINGLE_BOARD

  if (systemState.startupInitFinished) {
    return;
  }

  static bool filling = false;
  static unsigned long fillStartedAt;
  static unsigned long lastFillPressureSample;
  static float fillStartPressure;
  const bool switchOn = currentState.brewSwitchState || currentState.steamSwitchState ||
                        currentState.hotWaterSwitchState;
  const bool home = lcdCurrentPageId == NextionPage::Home;
  bool full = false;

  if (filling) {
    if (!home || switchOn) {
      latchControlFault("FILL INTERRUPTED");
      return;
    }
    const unsigned long elapsed = millis() - fillStartedAt;
    if (elapsed >= BOILER_FILL_TIMEOUT - BOILER_FILL_START_TIME) {
      latchControlFault("BOILER FILL TIMEOUT");
      return;
    }
    if (lastFillPressureSample != pressureTimer) {
      lastFillPressureSample = pressureTimer;
#ifdef HAVE_GAGGIA_V2
      constexpr float maxRise = 0.15f;
      constexpr float maxFall = 0.01f;
#else
      constexpr float maxRise = 0.02f;
      constexpr float maxFall = 0.001f;
#endif
      full = elapsed > 1000UL &&
             boilerFillPressureSettled(fillStartPressure, previousSmoothedPressure,
                                       currentState.smoothedPressure, maxRise, maxFall);
    }
  } else if (currentState.temperature > BOILER_FILL_SKIP_TEMP) {
    full = true; // Preserve the warm-start shortcut.
  } else if (home && getTimeSinceInit() >= BOILER_FILL_START_TIME) {
    if (switchOn) {
      lcdShowPopup("Brew Switch ON!");
      return;
    }
    filling = true;
    fillStartedAt = millis();
    lastFillPressureSample = pressureTimer;
    fillStartPressure = currentState.smoothedPressure;
    lcdShowPopup("Filling boiler!");
    openValve();
    setPumpToRawValue(35);
  }

  if (full) {
    setPumpOff();
    closeValve();
    systemState.startupInitFinished = true;
#ifdef HAVE_PID
    heaterControl.SetMode(1);
    //lcdShowPopupFloat("INitial Temp=",currentState.temperature+runningCfg.offsetTemp);
    //heaterControl.SetInitalConditions(currentState.temperature+runningCfg.offsetTemp);
    heaterControl.SetInitalConditions(0.0f);
#endif
  }
#else
  systemState.startupInitFinished = true;
  #ifdef HAVE_PID
  heaterControl.SetMode(1);
 // heaterControl.SetInitalConditions(currentState.temperature+runningCfg.offsetTemp);
 heaterControl.SetInitalConditions(0.0f);
  #endif
#endif
}

static void updateStartupTimer(void) {
  lcdSetUpTime(getTimeSinceInit() / 1000UL);
}

static void cpsInit(eepromValues_t &eepromValues) {
  int cps = getCPS();
  if (cps > 110) { // double 60 Hz
    eepromValues.powerLineFrequency = 60u;
  } else if (cps > 80) { // double 50 Hz
    eepromValues.powerLineFrequency = 50u;
  } else if (cps > 55) { // 60 Hz
    eepromValues.powerLineFrequency = 60u;
  } else if (cps > 0) { // 50 Hz
    eepromValues.powerLineFrequency = 50u;
  }
}

static void doLed(void) {
  // Keep the selected scene, but make active heater demand immediately visible.
  const bool showDisco = runningCfg.ledDisco && brewActive;
  lcdPollLedPreview(runningCfg, !defaultsRestartPending && !showDisco);
  if (showDisco) {
    switch(lcdCurrentPageId) {
      case NextionPage::BrewGraph:
      case NextionPage::BrewManual:
		//led.setDisco(led.CLASSIC);
        led.setDisco(led.CLASSIC,systemState.heaterState);
        //led.heaterState(systemState.heaterState,runningCfg.ledR,runningCfg.ledG,runningCfg.ledB,runningCfg.ledW);
        break;
      case NextionPage::Flush:
        led.setDisco(led.STROBE,systemState.heaterState);
        break;
      case NextionPage::Descale:
        led.setDisco(led.DESCALE,systemState.heaterState);
        break;
      default:
       // led.setColor(0, 0, 0, 0);
       led.heaterState(systemState.heaterState,runningCfg.ledR,runningCfg.ledG,runningCfg.ledB, runningCfg.ledW);
        break;
    }
  } else {
    led.heaterState(systemState.heaterState, runningCfg.ledR, runningCfg.ledG, runningCfg.ledB, runningCfg.ledW);
  }
}


void lcdShowPopupNumber(const char *msg,uint16_t val) {
  char tmp[30];
          unsigned int check = snprintf(tmp, sizeof(tmp), "%s  %1u",msg,val);
          if (check > 0 && check <= sizeof(tmp)) {
            lcdShowPopup(tmp);
          }}

void lcdShowPopupFloat(const char *msg,float val) {
  char tmp[30];
          unsigned int check = snprintf(tmp, sizeof(tmp), "%s  %3.3f",msg,(double)val);
          if (check > 0 && check <= sizeof(tmp)) {
            lcdShowPopup(tmp);
          }}


#ifdef HAVE_PID
static void dutyUpdate()
{
          if (!systemState.startupInitFinished ||
              #ifdef HAVE_GAGGIA_V2
              (selectedOperationalMode == OPERATION_MODES::OPMODE_flush && !currentState.steamSwitchState)) {
              #else
              (selectedOperationalMode == OPERATION_MODES::OPMODE_flush && brewActive)) {
              #endif
            setHeaterPwm(0, runningCfg.hpwr);
            return;
          }

          // Hot water has an independent limit. Never resume stale PI demand at
          // the cutoff or allow full-power hot water to override steam pressure protection.
          if (currentState.hotWaterSwitchState) {
            const bool heat = currentState.temperature < MAX_WATER_TEMP &&
                              !(currentState.steamSwitchState && currentState.smoothedPressure > steamThreshold_);
            setHeaterPwm(heat ? runningCfg.hpwr : 0, heat ? 0 : runningCfg.hpwr);
#if defined(EXTRA_PUCK_DATA) && defined(PREDICTIVE_POWER)
            currentState.heaterPower = heat ? 100.0f : 0.0f;
#endif
            return;
          }
          float pidOutputCorrected = 0.f;

          if (heaterControl.Compute())
          {
            pidOutputCorrected = pidOutput;
            #ifndef PREDICTIVE_POWER
            // Keep the final duty calculation common to PID builds without preheat support.
            const float preheatPower = 0;
            #endif
           pidOutputCorrected = constrain(pidOutputCorrected + preheatPower, 0, 100);
#ifdef PREDICTIVE_POWER
            // float brewTempSetPoint = ACTIVE_PROFILE(runningCfg).setpoint + runningCfg.offsetTemp;
            //  float sensorTemperature = currentState.temperature + runningCfg.offsetTemp;

    // Hot-water mode has its own full-power path below; do not replay shot flow here.
    if (brewActive && !currentState.hotWaterSwitchState && !nonBrewModeActive && (((ACTIVE_PROFILE(runningCfg).setpoint + 3.0f) >= currentState.smootedTemperature)))
            { // profile.globalStopConditions.time
            #if 0
#ifdef HAVE_GAGGIA_V2
//            const float powerfactor = (100.0f * 340.0f) / 900.0f; // 10 times maps power 0-100 340 go to 400// (100.0f * 340.0f) / 900.0f; // 10 times maps power 0-100 340 go to 400
//  const float tempFactor = 45.0f*(100.0f-((219.0f*100.0f+25.0f)/220.0f)); // 30.0f -- approx 10% more power for every degree difference 1ml water with temperature 25C drops boiler temperature by tempFactor
#else
   //     const float powerfactor = (100.0f * 315.0f) / 1200.0f;                           // 10 times maps power 0-100
   //     const float tempFactor = 30.0f * (100.0f - ((99.0f * 100.0f + 25.0f) / 100.0f)); // 1ml water with temperature 25C drops boiler temperature by tempFactor
#endif
#endif
              // pidOutput=(uint8_t)constrain((currentState.smoothedPumpFlow * powerfactor + tempFactor*delta),0,100);

        //         float tempFactor = mapRange(ACTIVE_PROFILE(runningCfg).setpoint-currentState.smootedTemperature,-5.0f ,3.0f, 100.0f,-50.0f,0,TransitionCurve::EASE_OUT);
        //         pidOutputCorrected = constrain((max(currentState.smoothedPumpFlow,0.2f) * powerfactor + tempFactor + pidOutput), 0, 100);
        // pidOutputCorrected = constrain(powerprofile.getFlow() * powerfactor + 0* tempFactor + pidOutput, 0, 100);
        // Manual brewing has no active trace to replay, so use only PI output.
        if (selectedOperationalMode != OPERATION_MODES::OPMODE_manual)
        {
           pidOutputCorrected = constrain(powerprofile.getFlow(&runningCfg.flowData,runningCfg.activeProfile) * runningCfg.powerfactor + pidOutput, 0, 100);
        }
        else
        {
           pidOutputCorrected = constrain(pidOutput, 0, 100);
        }

            }
#endif      // PREDICTIVE_POWER
/*
char tmp[25];
          unsigned int check = snprintf(tmp, sizeof(tmp), "tEMP  %3.1F",(currentState.smootedTemperature+runningCfg.offsetTemp-pidSetpoint));
          if (check > 0 && check <= sizeof(tmp)) {
            lcdShowPopup(tmp);
          }*/

            if (((currentState.smoothedPressure > steamThreshold_) && currentState.steamSwitchState) || ((currentState.smootedTemperature + runningCfg.offsetTemp - pidSetpoint) >= 4.0f))
            {
        pidOutputCorrected = 0.0f;
        pidOutput = 0.f;
            }
            #if defined(EXTRA_PUCK_DATA) && defined(PREDICTIVE_POWER)
            // The puck overlay shows the final duty after every PID correction and safety override.
            currentState.heaterPower = pidOutputCorrected;
            #endif
            const uint16_t on = (pidOutputCorrected * runningCfg.hpwr) / 100;
            setHeaterPwm(on, runningCfg.hpwr - on);
          }
}

void PidTimer()
{
  // Initialize the PID timer
  _timerP = new HardwareTimer(TIM11);
  _timerChannelP = 1; // set timer channel 1
  if (runningCfg.powerLineFrequency == 50u)
  {
    _timerPeriodP = 5000; // set the timer period to 5000 microseconds (5 millisecond)
  } else
  {
    _timerPeriodP = 4166; // set the timer period to  4166 microseconds (4.16 millisecond)
  }
  _timerP->setMode(_timerChannelP, TIMER_OUTPUT_COMPARE);
  _timerP->setOverflow(_timerPeriodP, MICROSEC_FORMAT);
  _timerP->attachInterrupt(_timerChannelP, heaterBeat);
  _timerP->refresh();
  _timerP->resume();
}

void heaterBeat()
{
  static unsigned long lastSwitchTime = 0;
  const unsigned long now = millis();
  const bool wasOn = systemState.heaterState;
  const bool turnOn = heaterPwmState(wasOn, now - lastSwitchTime, onTime, offTime);
  if (turnOn != wasOn) {
    lastSwitchTime = now;
    if (turnOn) setBoilerOn();
    else setBoilerOff();
  }
}
/*
void modelAdjust()
{ static bool AdjustCancel;
  if (AdjustCancel) return; 
  if (brewActive) AdjustCancel = true; //if brew is activated adjustment functionality is deactivated
  float effectiveGain = currentState.smootedTemperature/ACTIVE_PROFILE(runningCfg).setpoint;
  float gainNew= effectiveGain/(kp*(1-effectiveGain));
  if((millis()/1000)%7==0) lcdShowPopupFloat("GainNew", gainNew );
  // if((millis()/1000)%7==0) lcdShowPopupFloat("PID=", pidOutput  );
  if (fabs(currentState.smootedTemperature-ACTIVE_PROFILE(runningCfg).setpoint)<5.0f)
  {
     if((millis()>steadyState)) //
     {
      if ((fabs(heaterControl.GetPredictor()-runningCfg.offsetTemp)-currentState.smootedTemperature)>5.0f)
      if((millis()/1000)%5==0) lcdShowPopupFloat("Corrected K=", Gain*currentState.smootedTemperature/(heaterControl.GetPredictor()-runningCfg.offsetTemp)  );
     }
  }
  else
  {
    steadyState=millis()+30000;
  }
}
*/
#endif
