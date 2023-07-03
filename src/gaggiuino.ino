/* 09:32 15/03/2023 - change triggering comment */
#pragma GCC optimize ("Ofast")
#if defined(DEBUG_ENABLED)
  #include "dbg.h"
#endif
#include "gaggiuino.h"

SimpleKalmanFilter smoothPressure(0.6f, 0.6f, 0.1f);
SimpleKalmanFilter smoothPumpFlow(1.f, 1.f, 0.04f);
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

bool heating=false;
#ifdef HAVE_PID
#include "functional/smithp.h"
#include "sTune.h"

//#define SHORT
uint32_t settleTimeSec = 180;
#ifdef SHORT
uint32_t testTimeSec = 700u;

const uint16_t samples = 2*testTimeSec;
const float inputSpan = 500;
const float outputSpan = 2500.f;
float outputStart = 0.0f;
float outputStep = 0.06f*outputSpan;
#else
uint32_t testTimeSec = 5000u;

const uint16_t samples = 12000u;
const float inputSpan = 500;
const float outputSpan = 2500.f;
float outputStart = 0.0f;
float outputStep =  0.04f*outputSpan;
#endif
float tempLimit = 100.0f;
float StuneInput, StuneOutput;
#ifdef SHORT
sTune tuner = sTune(&StuneInput, &StuneOutput, tuner.ZN_PI, tuner.directIP, tuner.printOFF);
#else
sTune tuner = sTune(&StuneInput, &StuneOutput, tuner.ZN_PI, tuner.direct5T, tuner.printOFF);
#endif
//uint16_t task;
//SmithPredictor(float, float, float, float,  uint32_t,float*, float*, float*,  float, float, float, QuickPID::Action);  
//SmithPredictor heaterControl(a1,a2,b1,deadTime,sampleTime,&pidInput,&pidOutput,&pidSetpoint,kp,ki,kd,(QuickPID::Action)0);
SmithPredictor heaterControl(Gain,TimeConstant,deadTime,sampleTime,&pidInput,&pidOutput,&pidSetpoint,kp,ki,kd,(QuickPID::Action)0);
#endif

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

  lcdInit();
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
  led.setColor(0, 0, 0); // WHITE
  // Init the tof sensor
  tof.init(currentState);
  //tof.init

  // Initialising the saved values or writing defaults if first start
  eepromInit();
  runningCfg = eepromGetCurrentValues();
  LOG_INFO("EEPROM Init");

  cpsInit(runningCfg);
  LOG_INFO("CPS Init");

  thermocoupleInit();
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

  pageValuesRefresh();
  LOG_INFO("Setup sequence finished");

  // Change LED colour on setup exit.
  //led.heaterState(heating,runningCfg.ledR,runningCfg.ledG,runningCfg.ledB);
  led.setColor(runningCfg.ledR,runningCfg.ledG,runningCfg.ledB); // 64171

#ifdef HAVE_PID
  heaterControl.SetOutputLimits(0,100);
  heaterControl.SetSampleTime(250);
  heaterControl.SetMode((uint8_t)0);
  sensorsReadTemperature();
sensorReadSwitches();
  if (currentState.brewSwitchState&&currentState.steamSwitchState)
  {
for(uint8_t i=0; i<50;i++)
{ 
 sensorsReadTemperature();
  
 lcdSetTemperature(currentState.smootedTemperature);
 //lcdSetTemperatureDecimal(currentState.smootedTemperature);
 
//  lcdRefresh();
  delay(250);
  }
  }
  



//sTune tuner = sTune(&StuneInput, &StuneOutput, tuner.ZN_PID, tuner.directIP, tuner.printALL);
 StuneOutput = 0;
  tuner.Configure(inputSpan, outputSpan, outputStart, outputStep, testTimeSec, settleTimeSec, samples);
  tuner.SetEmergencyStop(tempLimit);
sensorReadSwitches();
delay(50);
float dt,gain,tau,kp,ki,kd,pvMax;
uint8_t done = 0;
  //  float softPwm(const uint8_t relayPin, float input, float output, float setpoint = 0, uint32_t windowSize = 1000, uint8_t debounce = 0);
if (currentState.brewSwitchState&&currentState.steamSwitchState&&(currentState.smootedTemperature>35.0f))
{
   setPumpFullOn();

  while (currentState.smootedTemperature>35.0f)
  { lcdSetTemperature(currentState.smootedTemperature);
  //lcdSetTemperatureDecimal(currentState.smootedTemperature);
  updateStartupTimer();
  lcdRefresh();

  sensorsReadTemperature(); delay(1000);
  }
  setPumpOff();
  lcdShowPopup("Delay 30s");
  delay(30000);
}
sensorReadSwitches();
while(currentState.brewSwitchState&&currentState.steamSwitchState)
{
if (digitalRead(relayPin))
led.setColor(255,0,0);
else led.setColor(0,0,0);
tuner.softPwm(relayPin,StuneInput,StuneOutput,0,outputSpan,0);
if(done) digitalWrite(relayPin,LOW);
  switch (tuner.Run()) {
    case tuner.sample: // active once per sample during test
      if(((millis()/1000)%10)==0)
      {
      // lcdShowPopupFloat("Temp=",currentState.smootedTemperature);
       //lcdShowPopupFloat("outut=",StuneOutput);
        lcdShowPopupFloat("PMax=",tuner.GetpvMax());
       
      }
       if(((millis()/1000)%3)==0)
      {
     // lcdSetTemperatureDecimal((currentState.smootedTemperature-(uint16_t)currentState.smootedTemperature)*10u);
   //   lcdSetTemperature(currentState.waterTemperature);
     
      updateStartupTimer();
     lcdRefresh();
      }
        sensorsReadTemperature();
        sensorReadSwitches();
      StuneInput = currentState.smootedTemperature; // get degC (using 3.3v AREF)
      break;

    case tuner.tunings: // active just once when sTune is done
     done=1;
         StuneOutput = 0;
         tuner.GetAutoTunings(&kp,&ki,&kd);
         pvMax=tuner.GetpvMax();

      /*
      tuner.SetTuningMethod(tuner.TuningMethod::DampedOsc_PID);
      tuner.printTunings();
      tuner.SetTuningMethod(tuner.TuningMethod::NoOvershoot_PID);
      tuner.printTunings();
      tuner.SetTuningMethod(tuner.TuningMethod::CohenCoon_PID);
      tuner.printTunings();
      tuner.SetTuningMethod(tuner.TuningMethod::Mixed_PID);
      tuner.printTunings();
      tuner.SetTuningMethod(tuner.TuningMethod::ZN_PI);
      tuner.printTunings();
      tuner.SetTuningMethod(tuner.TuningMethod::DampedOsc_PI);
      tuner.printTunings();
      tuner.SetTuningMethod(tuner.TuningMethod::NoOvershoot_PI);
      tuner.printTunings();
      tuner.SetTuningMethod(tuner.TuningMethod::CohenCoon_PI);
      tuner.printTunings();
      tuner.SetTuningMethod(tuner.TuningMethod::Mixed_PI);
      tuner.printTunings();
      */
      break;

  }
  if (done)
  {
     lcdShowPopup("Tuner");

      delay(2200);

      lcdShowPopupFloat("Dead Time=", tuner.GetDeadTime());
      delay(2200);
      lcdShowPopupFloat("Gain=", tuner.GetProcessGain());
       delay(2200);
      lcdShowPopupFloat("Tau=", tuner.GetTau());
      delay(2200);
      lcdShowPopupFloat("KP=", kp);
      delay(2200);
       lcdShowPopupFloat("Ki=", ki);
      delay(2200);
       lcdShowPopupFloat("Kd=", kd);
      delay(2200);
       lcdShowPopupFloat("pvMax=", pvMax);
      delay(2200);

  }
}

//init pid timer
  PidTimer();
  #endif
  iwdcInit();
  

}

//##############################################################################################################################
//############################################________________MAIN______________################################################
//##############################################################################################################################


//Main loop where all the logic is continuously run
void loop(void) {  
  fillBoiler();
  if (lcdCurrentPageId != lcdLastCurrentPageId) pageValuesRefresh();
  lcdListen();
  sensorsRead();
  brewDetect();
  modeSelect();
  lcdRefresh();
  #ifdef HAVE_PID
  dutyUpdate();  
 // modelAdjust();  
  #endif
  /*  if (heating)
    led.setColor(255, 0, 0); // RED
  else 
    led.setColor(255, 87, 95); // 64171
*/

  
//https://www.rapidtables.com/web/color/RGB_Color.html
  espCommsSendSensorData(currentState);
 #if defined HAVE_GAGGIA_V2
  systemHealthCheck(6.0f);
#else
  systemHealthCheck(0.7f);
#endif
}

//##############################################################################################################################
//#############################################___________SENSORS_READ________##################################################
//##############################################################################################################################


static void sensorsRead(void) {
  sensorReadSwitches();
  espCommsReadData();
  sensorsReadTemperature();
  sensorsReadWeight();
  sensorsReadPressure();
  calculateWeightAndFlow();
  updateStartupTimer();
  readTankWaterLevel();
  doLed();
}

static void sensorReadSwitches(void) {
  #ifdef BREW_PREHEAT_1
  static bool brewSwitch = false;
  #endif
  
  currentState.brewSwitchState = brewState();
  currentState.steamSwitchState = steamState();
  currentState.hotWaterSwitchState = waterPinState() || (currentState.brewSwitchState && currentState.steamSwitchState); // use either an actual switch, or the GC/GCP switch combo
  #ifdef BREW_PREHEAT_1
  if(currentState.brewSwitchState)
  {
    if (!brewSwitch)
    brewpreheatTimer=millis()+ BREW_PREHEAT_TIME;
  }
  else brewpreheatTimer=0;
  brewSwitch = currentState.brewSwitchState;
  #endif
}

static void sensorsReadTemperature(void) {
  if (millis() > thermoTimer) {
    currentState.temperature = thermocoupleRead() - runningCfg.offsetTemp;
    currentState.smootedTemperature=smoothTemperture.updateEstimate(currentState.temperature);
    currentState.temperature=currentState.smootedTemperature;
    thermoTimer = millis() + GET_KTYPE_READ_EVERY;
  }
}

static void sensorsReadWeight(void) {
  uint32_t elapsedTime = millis() - scalesTimer;
  currentState.scalesPresent = scalesIsPresent();
  if (currentState.scalesPresent && elapsedTime > GET_SCALES_READ_EVERY) {
    if(!tareDone) {
      scalesTare(); //Tare at the start of any weighing cycle
      if (!nonBrewModeActive && (fabsf(scalesGetWeight().value) > 0.3f)) {
        tareDone = false;
    }
      else {
        weightMeasurements.clear();
        tareDone = true;
      }
    }

    weightMeasurements.add(scalesGetWeight());
    currentState.weight = weightMeasurements.latest().value;

    if (brewActive) {
      currentState.shotWeight = tareDone ? currentState.weight : 0.f;
      currentState.weightFlow = fmax(0.f, weightMeasurements.measurementChange().changeSpeed());
      currentState.smoothedWeightFlow = smoothScalesFlow.updateEstimate(currentState.weightFlow);
    }

    scalesTimer = millis();
  }
}

static void sensorsReadPressure(void) {
  uint32_t elapsedTime = millis() - pressureTimer;

  if (elapsedTime > GET_PRESSURE_READ_EVERY) {
    float elapsedTimeSec = elapsedTime / 1000.f;
    currentState.pressure = getPressure();
    previousSmoothedPressure = currentState.smoothedPressure;
    currentState.smoothedPressure = smoothPressure.updateEstimate(currentState.pressure);
    currentState.pressureChangeSpeed = (currentState.smoothedPressure - previousSmoothedPressure) / elapsedTimeSec;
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

  if (brewActive) {
    // Marking for tare in case smth has gone wrong and it has exited tare already.
    if (currentState.weight < -0.3f) tareDone = false;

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
            actualFlow *= 0.6f;
          }
        }
        currentState.consideredFlow = smoothConsideredFlow.updateEstimate(actualFlow);
        currentState.shotWeight = scalesIsPresent() ? currentState.shotWeight : currentState.shotWeight + actualFlow;
      }
      currentState.waterPumped += consideredFlow;
    }
  } else {
    currentState.consideredFlow = 0.f;
    currentState.pumpClicks = getAndResetClickCounter();
    flowTimer = millis();
  }
}

//##############################################################################################################################
//############################################______PAGE_CHANGE_VALUES_REFRESH_____#############################################
//##############################################################################################################################
static void pageValuesRefresh() {
  if (lcdLastCurrentPageId == NextionPage::KeyboardNumeric) {
    // Read the page we're landing in: leaving keyboard page means a value could've changed in it
    lcdFetchPage(runningCfg, lcdCurrentPageId, systemState, runningCfg.activeProfile);
  } else {
    // Read the page we left, as it could've been changed in place (e.g. boolean toggles)
    lcdFetchPage(runningCfg, lcdLastCurrentPageId, systemState, runningCfg.activeProfile);
  }

  homeScreenScalesEnabled = lcdGetHomeScreenScalesEnabled();
  // MODE_SELECT should always be LAST
  selectedOperationalMode = (OPERATION_MODES) lcdGetSelectedOperationalMode();

  updateProfilerPhases();

  lcdLastCurrentPageId = lcdCurrentPageId;
}

//#############################################################################################
//############################____OPERATIONAL_MODE_CONTROL____#################################
//#############################################################################################
static void modeSelect(void) {
  if (!systemState.startupInitFinished) return;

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
      else if (currentState.steamSwitchState) steamCtrl(runningCfg, currentState);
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
      backFlush(currentState);
      brewActive ? setBoilerOff() : justDoCoffee(runningCfg, currentState, false);
      break;
    case OPERATION_MODES::OPMODE_steam:
      nonBrewModeActive = true;
      steamCtrl(runningCfg, currentState);

      if (!currentState.steamSwitchState) {
        brewActive ? flushActivated() : flushDeactivated();
        steamCtrl(runningCfg, currentState);
        pageValuesRefresh();
      }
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

  if (millis() > pageRefreshTimer) {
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
      lcdSetHeater(heating?64171:2016,lcdCurrentPageId); //heating 64171, not heating 2016 (green)
      break;
    case NextionPage::BrewGraph:
      lcdSetHeater(heating?63488:2016,lcdCurrentPageId); //heating 63488, not heating 2016 (green) 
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
        break;
      case NextionPage::BrewGraph:
      case NextionPage::BrewManual:
        // temp decimal handling
        tempDecimal = (currentState.waterTemperature - (uint16_t)currentState.waterTemperature) * 10;
        lcdSetTemperatureDecimal(tempDecimal);

        // If the weight output is a negative value lower than -0.8 you might want to tare again before extraction starts.
        if (currentState.shotWeight) lcdSetWeight(currentState.shotWeight > -0.8f ? currentState.shotWeight : -0.9f);

        /*LCD flow output*/
        lcdSetFlow(fmaxf(currentState.consideredFlow * 100.f, currentState.smoothedPumpFlow * 10.f));
        break;
      default:
        break; // don't push needless data on other pages
    }

  #ifdef DEBUG_ENABLED
    lcdShowDebug(readTempSensor(), getAdsError());
  #endif

    /*LCD timer and warmup*/
    if (brewActive) {
      lcdSetBrewTimer((millis() > brewingTimer) ? (int)((millis() - brewingTimer) / 1000) : 0);
      lcdBrewTimerStart(); // nextion timer start
      lcdWarmupStateStop(); // Flagging warmup notification on Nextion needs to stop (if enabled)
    } else {
      lcdBrewTimerStop(); // nextion timer stop
    }

    pageRefreshTimer = millis() + REFRESH_SCREEN_EVERY;
  }
}
//#############################################################################################
//###################################____SAVE_BUTTON____#######################################
//#############################################################################################
void tryEepromWrite(const eepromValues_t &eepromValues) {
  bool success = eepromWrite(eepromValues);
  watchdogReload(); // reload the watchdog timer on expensive operations
  if (success) {
    lcdShowPopup("Update successful!");
  } else {
    lcdShowPopup("Data out of range!");
  }
}

void lcdSwitchActiveToStoredProfile(const eepromValues_t & storedSettings) {
  runningCfg.activeProfile = lcdGetSelectedProfile();
  ACTIVE_PROFILE(runningCfg) = storedSettings.profiles[runningCfg.activeProfile];
  updateProfilerPhases();
  lcdUploadProfile(runningCfg);
}

// Save the desired temp values to EEPROM
void lcdSaveSettingsTrigger(void) {
  LOG_VERBOSE("Saving values to EEPROM");

  eepromValues_t eepromCurrentValues = eepromGetCurrentValues();
  lcdFetchPage(eepromCurrentValues, lcdCurrentPageId, systemState, runningCfg.activeProfile);
  tryEepromWrite(eepromCurrentValues);
}

void lcdSaveProfileTrigger(void) {
  LOG_VERBOSE("Saving profile to EEPROM");

  eepromValues_t eepromCurrentValues = eepromGetCurrentValues();
  lcdFetchCurrentProfile(eepromCurrentValues);
  tryEepromWrite(eepromCurrentValues);
}

void lcdResetSettingsTrigger(void) {
  tryEepromWrite(eepromGetDefaultValues());
}

void lcdLoadDefaultProfileTrigger(void) {
  lcdSwitchActiveToStoredProfile(eepromGetDefaultValues());

  lcdShowPopup("Profile loaded!");
}

void lcdScalesTareTrigger(void) {
  LOG_VERBOSE("Tare scales");
  if (scalesIsPresent()) scalesTare();
}

void lcdHomeScreenScalesTrigger(void) {
  LOG_VERBOSE("Scales enabled or disabled");
  homeScreenScalesEnabled = lcdGetHomeScreenScalesEnabled();
}

void lcdBrewGraphScalesTareTrigger(void) {
  LOG_VERBOSE("Predictive scales tare action completed!");
  if (!scalesIsPresent()) {
    if (currentState.shotWeight > 0.f) {
      currentState.shotWeight = 0.f;
      predictiveWeight.setIsForceStarted(true);
    } else predictiveWeight.setIsForceStarted(true);
  } else scalesTare();
}

void lcdRefreshElementsTrigger(void) {

  eepromValues_t eepromCurrentValues = eepromGetCurrentValues();

  switch (lcdCurrentPageId) {
    case NextionPage::BrewPreinfusion:
      ACTIVE_PROFILE(eepromCurrentValues).preinfusionFlowState = lcdGetPreinfusionFlowState();
      break;
    case NextionPage::BrewProfiling:
      ACTIVE_PROFILE(eepromCurrentValues).mfProfileState = lcdGetProfileFlowState();
      break;
    case NextionPage::BrewTransitionProfile:
      ACTIVE_PROFILE(eepromCurrentValues).tpType = lcdGetTransitionFlowState();
      break;
    default:
      lcdShowPopup("Nope!");
      break;
  }

  // Make the necessary changes
  uploadPageCfg(eepromCurrentValues, systemState);
  // refresh the screen elements
  pageValuesRefresh();
}

void lcdQuickProfileSwitch(void) {
  lcdSwitchActiveToStoredProfile(eepromGetCurrentValues());
  lcdShowPopup("Profile switched!");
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

  if (ACTIVE_PROFILE(runningCfg).profilingState) {
    if (ACTIVE_PROFILE(runningCfg).tpState) {
      // ----------------- Transition Profile ----------------- //
      if (ACTIVE_PROFILE(runningCfg).tpType) { // flow based profiling enabled
        /* Setting the phase specific restrictions */
        /* ------------------------------------------ */
        float fpStart = ACTIVE_PROFILE(runningCfg).tfProfileStart;
        float fpEnd = ACTIVE_PROFILE(runningCfg).tfProfileEnd;
        uint16_t fpHold = ACTIVE_PROFILE(runningCfg).tfProfileHold * 1000;
        float holdLimit = ACTIVE_PROFILE(runningCfg).tfProfileHoldLimit > 0.f ? ACTIVE_PROFILE(runningCfg).tfProfileHoldLimit : -1;
        TransitionCurve curve = (TransitionCurve)ACTIVE_PROFILE(runningCfg).tfProfileSlopeShape;
        uint16_t curveTime = ACTIVE_PROFILE(runningCfg).tfProfileSlope * 1000;
        /* ------------------------------------------ */

        if (fpStart > 0.f && fpHold > 0) {
          addFlowPhase(Transition{ fpStart }, holdLimit, fpHold, -1, -1, -1, -1);
          rampPhaseIndex = rampPhaseIndex > 0 ? rampPhaseIndex : profile.phaseCount() - 1;
        }
        addFlowPhase(Transition{ fpStart, fpEnd, curve, curveTime }, ACTIVE_PROFILE(runningCfg).tfProfilingPressureRestriction, curveTime, -1, -1, -1, -1);
        rampPhaseIndex = rampPhaseIndex > 0 ? rampPhaseIndex : profile.phaseCount() - 1;
      }
      else { // pressure based profiling enabled
        /* Setting the phase specific restrictions */
        /* ------------------------------------------ */
        float ppStart = ACTIVE_PROFILE(runningCfg).tpProfilingStart;
        float ppEnd = ACTIVE_PROFILE(runningCfg).tpProfilingFinish;
        uint16_t ppHold = ACTIVE_PROFILE(runningCfg).tpProfilingHold * 1000;
        float holdLimit = ACTIVE_PROFILE(runningCfg).tpProfilingHoldLimit > 0.f ? ACTIVE_PROFILE(runningCfg).tpProfilingHoldLimit : -1;
        TransitionCurve curve = (TransitionCurve)ACTIVE_PROFILE(runningCfg).tpProfilingSlopeShape;
        uint16_t curveTime = ACTIVE_PROFILE(runningCfg).tpProfilingSlope * 1000;
        /* ------------------------------------------ */

        if (ppStart > 0.f && ppHold > 0) {
          addPressurePhase(Transition{ ppStart }, holdLimit, ppHold, -1, -1, -1, -1);
          rampPhaseIndex = rampPhaseIndex > 0 ? rampPhaseIndex : profile.phaseCount() - 1;
        }
        addPressurePhase(Transition{ ppStart, ppEnd, curve, curveTime }, ACTIVE_PROFILE(runningCfg).tpProfilingFlowRestriction, curveTime, -1, -1, -1, -1);
        rampPhaseIndex = rampPhaseIndex > 0 ? rampPhaseIndex : profile.phaseCount() - 1;
      }
    }

    // ----------------- Main Profile ----------------- //
    if (ACTIVE_PROFILE(runningCfg).mfProfileState) { // flow based profiling enabled
      /* Setting the phase specific restrictions */
      /* ------------------------------------------ */
      float fpStart = ACTIVE_PROFILE(runningCfg).mfProfileStart;
      float fpEnd = ACTIVE_PROFILE(runningCfg).mfProfileEnd;
      TransitionCurve curve = (TransitionCurve)ACTIVE_PROFILE(runningCfg).mfProfileSlopeShape;
      uint16_t curveTime = ACTIVE_PROFILE(runningCfg).mfProfileSlope * 1000;

      /* ------------------------------------------ */
      addFlowPhase(Transition(fpStart, fpEnd, curve, curveTime), ACTIVE_PROFILE(runningCfg).mfProfilingPressureRestriction, -1, -1, -1, -1, -1);
    }
    else { // pressure based profiling enabled
      /* Setting the phase specific restrictions */
      /* ------------------------------------------ */
      float ppStart = ACTIVE_PROFILE(runningCfg).mpProfilingStart;
      float ppEnd = ACTIVE_PROFILE(runningCfg).mpProfilingFinish;
      TransitionCurve curve = (TransitionCurve)ACTIVE_PROFILE(runningCfg).mpProfilingSlopeShape;
      uint16_t curveTime = ACTIVE_PROFILE(runningCfg).mpProfilingSlope * 1000;
      /* ------------------------------------------ */
      addPressurePhase(Transition(ppStart, ppEnd, curve, curveTime), ACTIVE_PROFILE(runningCfg).mpProfilingFlowRestriction, -1, -1, -1, -1, -1);
    }
  } else { // Shot profiling disabled. Default to 9 bars
    addPressurePhase(Transition(9.f), -1, -1, -1, -1, -1, -1);
  }

  rampPhaseIndex = rampPhaseIndex > 0 ? rampPhaseIndex : profile.phaseCount() - 1;
  insertRampPhaseIfNeeded(rampPhaseIndex);
}

// ------------ Insert a ramp phase in the rampPhaseIndex position ------------ //
void insertRampPhaseIfNeeded(size_t rampPhaseIndex) {
  uint16_t rampTime = ACTIVE_PROFILE(runningCfg).preinfusionRamp;
  TransitionCurve rampCurve = (TransitionCurve)ACTIVE_PROFILE(runningCfg).preinfusionRampSlope;

  if (rampPhaseIndex <= 0 || rampTime <= 0 || rampCurve == TransitionCurve::INSTANT) { // No ramp needed
    return;
  }

  // Get the phase currently in rampPhaseIndex - this is the phase we want to ramp to
  Phase targetPhase = profile.phases[rampPhaseIndex];
  float targetValue = targetPhase.target.isInstant() ? targetPhase.target.end : targetPhase.target.start;

  if (targetValue <= 0) { // No ramp needed, next phase will perform a ramp.
    return;
  }

  profile.insertPhase(Phase {
    .type           = targetPhase.type,
    .target         = Transition(targetValue, rampCurve, rampTime * 1000),
    .restriction    = -1,
    .stopConditions = PhaseStopConditions{ .time=rampTime * 1000 }
  }, rampPhaseIndex);
}

void addFillBasketPhase(float flowRate) {
  addFlowPhase(Transition(flowRate), -1, -1, 0.1f, -1, -1, -1);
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
    setPumpOff();
    closeValve();
  }
  // Keep that water at temp
  justDoCoffee(runningCfg, currentState, brewActive);
}

static void manualFlowControl(void) {
  if (brewActive) {
    openValve();
    float flow_reading = lcdGetManualFlowVol() / 10.f ;
    setPumpFlow(flow_reading, 0.f, currentState);
  } else {
    setPumpOff();
    closeValve();
  }
  justDoCoffee(runningCfg, currentState, brewActive);
}

//#############################################################################################
//###################################____BREW DETECT____#######################################
//#############################################################################################

static void brewDetect(void) {
  // Do not allow brew detection while system hasn't finished it's startup procedures.
  if (!systemState.startupInitFinished) {
    return;
  }
  // If there's not enough water in the tank
  if (currentState.waterLvl < 10) {
    lcdShowPopup("Fill the water tank!");
    return;
  }

  static bool paramsReset = true;

  if (currentState.brewSwitchState) {
    if(!paramsReset) {
      lcdWakeUp();
    #ifdef BREW_PREHEAT  
    if (((ACTIVE_PROFILE(runningCfg).setpoint+2.0f)>=currentState.temperature)&&runningCfg.brewPreheat) //temperature is within 1c tolerance
    {
      char tmp[25];
          unsigned int check = snprintf(tmp, sizeof(tmp), "Preheating %1u sec.",runningCfg.brewPreheat);
          if (check > 0 && check <= sizeof(tmp)) {
            lcdShowPopup(tmp);
          }
           setBoilerOn();
       for(int8_t i=0; i<runningCfg.brewPreheat; i++)
       {
        delay(1000);
        watchdogReload();
       }       
      
    setBoilerOff();
    }
    #endif 
    #ifdef BREW_PREHEAT_1
    if (((OPERATION_MODES::OPMODE_descale!=selectedOperationalMode)||(OPERATION_MODES::OPMODE_flush!=selectedOperationalMode))
          &&(millis() < brewpreheatTimer)&&((ACTIVE_PROFILE(runningCfg).setpoint+2.0f)>=currentState.smootedTemperature)){
      preheatPower=25.0f;
 
    //  lcdShowPopupNumber("Mode:",(uint16_t)selectedOperationalMode );
      int PreheatSec = (int) (brewpreheatTimer-millis())/1000;
      if ((PreheatSec>=2)&&(PreheatSec%2==0))
      {
        char tmp[25];
          unsigned int check = snprintf(tmp, sizeof(tmp), "Preheating %2i sec.", PreheatSec);
          if (check > 0 && check <= sizeof(tmp)) {
            lcdShowPopup(tmp);
          }
      }
      
      systemHealthTimer = millis() + HEALTHCHECK_EVERY;
      return;
    }
    preheatPower = 0.0f;
    brewpreheatTimer=0;
    #endif  
      brewParamsReset();
      paramsReset = true;
      brewActive = true;

    }
    // needs to be here as it creates a locking state soemtimes if not kept up to date during brew
    // mainly when shotWeight restriction kick in.
    systemHealthTimer = millis() + HEALTHCHECK_EVERY;
  } else {
    #ifdef BREW_PREHEAT_1
    preheatPower = 0.0f;
    brewpreheatTimer=0;
    #endif
    brewActive = false;
    currentState.pumpClicks = getAndResetClickCounter();
    if(paramsReset) {
      brewParamsReset();
      paramsReset = false;
    }
  }
}

static void brewParamsReset(void) {
  tareDone                 = false;
  currentState.shotWeight  = 0.f;
  currentState.pumpFlow    = 0.f;
  currentState.weight      = 0.f;
  currentState.waterPumped = 0.f;
  brewingTimer             = millis();
  flowTimer                = brewingTimer;
  systemHealthTimer        = brewingTimer + HEALTHCHECK_EVERY;

  weightMeasurements.clear();
  predictiveWeight.reset();
  phaseProfiler.reset();
}

static inline void systemHealthCheck(float pressureThreshold) {
  //Reloading the watchdog timer, if this function fails to run MCU is rebooted
  watchdogReload();

  /* This *while* is here to prevent situations where the system failed to get a temp reading and temp reads as 0 or -7(cause of the offset)
  If we would use a non blocking function then the system would keep the SSR in HIGH mode which would most definitely cause boiler overheating */
  while (currentState.temperature <= 0.0f || currentState.temperature == NAN || currentState.temperature >= SafetyTemperature) {
    //Reloading the watchdog timer, if this function fails to run MCU is rebooted
    watchdogReload();
    /* In the event of the temp failing to read while the SSR is HIGH
    we force set it to LOW while trying to get a temp reading - IMPORTANT safety feature */
    setPumpOff();
    setBoilerOff();
    setSteamBoilerRelayOff();
    #ifdef HAVE_PID
    heaterControl.SetMode((uint8_t)0); //set Pid to manual
    pidOutput=0.0f;
    #endif
    if (millis() > thermoTimer) {
      LOG_ERROR("Cannot read temp from thermocouple (last read: %.1lf)!", static_cast<double>(currentState.temperature));
      currentState.steamSwitchState ? lcdShowPopup("COOLDOWN") : lcdShowPopup("TEMP READ ERROR"); // writing a LCD message
      currentState.temperature  = thermocoupleRead() - runningCfg.offsetTemp;  // Making sure we're getting a value
      thermoTimer = millis() + GET_KTYPE_READ_EVERY;
    }
  }

  /*Shut down heaters if steam has been ON and unused fpr more than 10 minutes.*/
  while (currentState.isSteamForgottenON) {
    //Reloading the watchdog timer, if this function fails to run MCU is rebooted
    watchdogReload();
    sensorReadSwitches();
    lcdShowPopup("TURN STEAM OFF NOW!");
    setPumpOff();
    setBoilerOff();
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
          justDoCoffee(runningCfg, currentState, brewActive);
          break;
        default:
          sensorsRead();
          lcdShowPopup("Releasing pressure!");
          setPumpOff();
          setBoilerOff();
          setSteamValveRelayOff();
          setSteamBoilerRelayOff();
          openValve();
          break;
      }
    }
    closeValve();
    systemHealthTimer = millis() + HEALTHCHECK_EVERY;
  }
  // Throwing a pressure release countodown.
  if (lcdCurrentPageId == NextionPage::BrewGraph) return;
  if (lcdCurrentPageId == NextionPage::BrewManual) return;

  if (currentState.smoothedPressure >= pressureThreshold && currentState.temperature < 100.f) {
    if (millis() >= systemHealthTimer - 3500ul && millis() <= systemHealthTimer - 500ul) {
      char tmp[25];
      int countdown = (int)(systemHealthTimer-millis())/1000;
      unsigned int check = snprintf(tmp, sizeof(tmp), "Dropping beats in: %i", countdown);
      if (check > 0 && check <= sizeof(tmp)) {
        lcdShowPopup(tmp);
      }
    }
  }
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

  if (currentState.temperature > BOILER_FILL_SKIP_TEMP) {
    systemState.startupInitFinished = true;
    #ifdef HAVE_PID
    heaterControl.SetMode(1);
    //lcdShowPopupFloat("INitial Temp=",currentState.temperature+runningCfg.offsetTemp);
    //heaterControl.SetInitalConditions(currentState.temperature+runningCfg.offsetTemp);
    heaterControl.SetInitalConditions(0.0f);
    #endif
    return;
  }

  if (isBoilerFillPhase(getTimeSinceInit()) && !isSwitchOn()) {
    fillBoilerUntilThreshod(getTimeSinceInit());
  }
  else if (isSwitchOn()) {
    lcdShowPopup("Brew Switch ON!");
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

static bool isBoilerFillPhase(unsigned long elapsedTime) {
  return lcdCurrentPageId == NextionPage::Home && elapsedTime >= BOILER_FILL_START_TIME;
}

static bool isBoilerFull(unsigned long elapsedTime) {
  bool boilerFull = false;
  if (elapsedTime > BOILER_FILL_START_TIME + 1000UL) {
    boilerFull =  (previousSmoothedPressure - currentState.smoothedPressure > -0.02f)
                &&
                  (previousSmoothedPressure - currentState.smoothedPressure < 0.001f);
  }

  return elapsedTime >= BOILER_FILL_TIMEOUT || boilerFull;
}

// Checks if Brew switch is ON
static bool isSwitchOn(void) {
  return currentState.brewSwitchState && lcdCurrentPageId == NextionPage::Home;
}

static void fillBoilerUntilThreshod(unsigned long elapsedTime) {
  if (elapsedTime >= BOILER_FILL_TIMEOUT) {
    systemState.startupInitFinished = true;
    #ifdef HAVE_PID
    heaterControl.SetMode(1);
    //heaterControl.SetInitalConditions(currentState.temperature+runningCfg.offsetTemp);
    heaterControl.SetInitalConditions(0.0f);
    #endif
    return;
  }

  if (isBoilerFull(elapsedTime)) {
    closeValve();
    setPumpOff();
    #ifdef HAVE_PID
    heaterControl.SetMode(1);
    heaterControl.SetInitalConditions(0.0f);
//    heaterControl.SetInitalConditions(currentState.temperature+runningCfg.offsetTemp);
    #endif
    systemState.startupInitFinished = true;
    return;
  }

  lcdShowPopup("Filling boiler!");
  openValve();
  setPumpToRawValue(35);
}

static void updateStartupTimer(void) {
  lcdSetUpTime(getTimeSinceInit() / 1000);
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

// return the reading in mm of the tank water level.
static void readTankWaterLevel(void) {
  currentState.waterLvl = tof.readLvl(currentState);
  }

static void doLed(void) {
  if (brewActive) {
    switch(lcdCurrentPageId) {
      case NextionPage::BrewGraph:
      case NextionPage::BrewManual:
        //led.setDisco(15u);
        led.heaterState(heating,runningCfg.ledR,runningCfg.ledG,runningCfg.ledB);
        break;
      case NextionPage::Flush:
        led.setDisco(100u);
        break;
      case NextionPage::Descale:
        led.setDisco(500u);
        break;
      default:
       // led.setColor(0, 0, 0);
       led.heaterState(heating,runningCfg.ledR,runningCfg.ledG,runningCfg.ledB);
        break;
    }
  } else {
    switch(lcdCurrentPageId) {
      case NextionPage::Led:
        lcdSetLedColour(runningCfg);
        break;
      case NextionPage::Home:
      default:
       // led.setColor(runningCfg.ledR, runningCfg.ledG, runningCfg.ledB);
        led.heaterState(heating,runningCfg.ledR,runningCfg.ledG,runningCfg.ledB);
        break;
  }
}
}


void lcdShowPopupNumber(const char *msg,uint16_t val) {
  char tmp[25];
          unsigned int check = snprintf(tmp, sizeof(tmp), "%s  %1u",msg,val);
          if (check > 0 && check <= sizeof(tmp)) {
            lcdShowPopup(tmp);
          }}

void lcdShowPopupFloat(const char *msg,float val) {
  char tmp[25];
          unsigned int check = snprintf(tmp, sizeof(tmp), "%s  %3.3f",msg,val);
          if (check > 0 && check <= sizeof(tmp)) {
            lcdShowPopup(tmp);
          }}


#ifdef HAVE_PID
static void dutyUpdate()
{ 
  /*      void heaterBeat()
          static byte heaterState = LOW;
          static unsigned long lastSwitchTime = 0;

          static unsigned long onTime = 0;
          static unsigned long offTime = 2*runningCfg.hpwr;

          unsigned long currentTime = millis();
  // void heaterBeat()        
  */ 
          float pidOutputCorrected = 0.f;

          if (heaterControl.Compute())
          { task++;
           pidOutputCorrected=pidOutput;
#ifdef BREW_PREHEAT_1
           pidOutputCorrected = constrain(pidOutputCorrected+preheatPower,0,100);    
#endif      
#ifdef PREDICTIVE_POWER
// float brewTempSetPoint = ACTIVE_PROFILE(runningCfg).setpoint + runningCfg.offsetTemp;
//  float sensorTemperature = currentState.temperature + runningCfg.offsetTemp;  

    if(brewActive&&!nonBrewModeActive&&(((ACTIVE_PROFILE(runningCfg).setpoint+2.0f)>=currentState.smootedTemperature))) 
    { //profile.globalStopConditions.time
#ifdef HAVE_GAGGIA_V2       
            const float powerfactor = (100.0f * 320.0f) / 900.0f; // 10 times maps power 0-100 315 go to 400
        //  const float tempFactor = 45.0f*(100.0f-((219.0f*100.0f+25.0f)/220.0f)); // 30.0f -- approx 10% more power for every degree difference 1ml water with temperature 25C drops boiler temperature by tempFactor
#else
            const float powerfactor = (100.0f * 315.0f) / 1200.0f;                           // 10 times maps power 0-100
            const float tempFactor = 30.0f * (100.0f - ((99.0f * 100.0f + 25.0f) / 100.0f)); // 1ml water with temperature 25C drops boiler temperature by tempFactor
#endif
            // pidOutput=(uint8_t)constrain((currentState.smoothedPumpFlow * powerfactor + tempFactor*delta),0,100);
            pidOutputCorrected = constrain((max(currentState.smoothedPumpFlow,0.1f) * powerfactor + pidOutput), 0, 100);
   }
#endif // PREDICTIVE_POWER
/*
char tmp[25];
          unsigned int check = snprintf(tmp, sizeof(tmp), "tEMP  %3.1F",(currentState.smootedTemperature+runningCfg.offsetTemp-pidSetpoint));
          if (check > 0 && check <= sizeof(tmp)) {
            lcdShowPopup(tmp);
          }*/
           
            if (((currentState.smoothedPressure > steamThreshold_) && currentState.steamSwitchState)||((currentState.smootedTemperature+runningCfg.offsetTemp-pidSetpoint)>=4.0f))
            {
                pidOutputCorrected = 0.0f;
                pidOutput = 0.f;
            }
          
            onTime = (pidOutputCorrected * runningCfg.hpwr) / 100;
            offTime = runningCfg.hpwr - onTime;
          } 
/*
          if (heaterState == HIGH && (currentTime - lastSwitchTime >= onTime))
          {
            lastSwitchTime = currentTime;
            heaterState = LOW;
            setBoilerOff();
          }
          if (heaterState == LOW && (currentTime - lastSwitchTime >= offTime))
          {
            lastSwitchTime = currentTime;
            heaterState = HIGH;
            setBoilerOn();
          }
*/         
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
    _timerPeriodP = 4166; // set the timer period to  4166 microseconds (5 millisecond)
  }
  _timerP->setMode(_timerChannelP, TIMER_OUTPUT_COMPARE);
  _timerP->setOverflow(_timerPeriodP, MICROSEC_FORMAT);
  _timerP->attachInterrupt(_timerChannelP, heaterBeat);
  _timerP->refresh();
  _timerP->resume();
}

void heaterBeat()
{
   static volatile byte heaterState = LOW;
          static volatile unsigned long lastSwitchTime = 0;
          volatile unsigned  long currentTime = millis();
          noInterrupts();
         if (heaterState == HIGH && (currentTime - lastSwitchTime >= onTime))
          {
            lastSwitchTime = currentTime;
            heaterState = LOW;
            setBoilerOff();
          }
          if (heaterState == LOW && (currentTime - lastSwitchTime >= offTime))
          {
            lastSwitchTime = currentTime;
            heaterState = HIGH;
            setBoilerOn();
          }
          interrupts();
}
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
#endif