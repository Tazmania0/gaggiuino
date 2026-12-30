/* 09:32 15/03/2023 - change triggering comment */
#include "just_do_coffee.h"
#include "heater_safety.h"
#include "../lcd/lcd.h"
extern unsigned long steamTime;

#ifdef EXTRA_OPTIONS
namespace {
constexpr uint32_t cooldownPulseMs = 200;
constexpr uint32_t cooldownRestMs = 200;
uint32_t auxPumpStartedAt = 0;
uint32_t auxPumpDurationMs = 0;
uint32_t cooldownStoppedAt = 0;
bool cooldownActive = false;
bool cooldownResting = false;

void startAuxPumpAction(uint32_t now, uint32_t durationMs, bool cooldown) {
  auxPumpStartedAt = now;
  auxPumpDurationMs = durationMs;
  cooldownActive = cooldown;
  systemState.auxPumpAction = true;
}

bool cooldownReady(uint32_t now) {
  if (cooldownResting && now - cooldownStoppedAt < cooldownRestMs) return false;
  cooldownResting = false;
  return true;
}

void requestCooldownPulse(const SensorState &state) {
  if (!systemState.startupInitFinished || state.brewSwitchState ||
      state.steamSwitchState || state.hotWaterSwitchState) return;

  if (!systemState.auxPumpAction) {
    const uint32_t now = millis();
    // Let the pump stay off between pulses even if the boiler is still hot.
    if (!cooldownReady(now)) return;
    startAuxPumpAction(now, cooldownPulseMs, true);
  }
  if (!cooldownActive) return; // Pressure maintenance owns the current pulse.

  // Idle mode handlers may clear pump or valve outputs before this call.
  // Reassert the cooldown outputs without moving the pulse deadline.
  setPumpToRawValue(5);
  openValve();
}
}

void serviceAuxPumpAction(bool interrupted) {
  if (!systemState.auxPumpAction) return;
  const uint32_t now = millis();
  // Unsigned elapsed time also expires the pulse across millis() rollover.
  if (!interrupted && now - auxPumpStartedAt < auxPumpDurationMs) return;

  if (cooldownActive) {
    cooldownStoppedAt = now;
    cooldownResting = true;
  }
  cooldownActive = false;
  systemState.auxPumpAction = false;
  setPumpOff();
  closeValve();
}

bool startPressureMaintenancePulse(uint8_t rawPumpValue) {
  if (systemState.auxPumpAction) return false;
  const uint32_t now = millis();
  if (!cooldownReady(now)) return false;
  startAuxPumpAction(now, 500, false);
  setPumpToRawValue(rawPumpValue);
  return true;
}
#endif

// inline static float TEMP_DELTA(float d) { return (d*DELTA_RANGE); }
#ifndef HAVE_GAGGIA_V2 //Gaggia classic boiler is 100ml, 0.75 C temperature drop on every ml added
inline static float TEMP_DELTA(float d, const SensorState &currentState) {
  return (
    d * (currentState.pumpFlow < 1.f
      ? currentState.pumpFlow / 90.f  //temp delta 1ml/sec in case of 100ml boiler
      : currentState.pumpFlow / 100.f
    )
  );
}
#else //Gaggia V2 classic boiler is 220ml, 0.35C temperature drop on every ml added 
inline static float TEMP_DELTA(float d, const SensorState &currentState) {
  return (
    d * (currentState.pumpFlow < 1.f
      ? currentState.pumpFlow / 180.f  ///temp delta 1ml/sec in case of 200ml boiler
      : currentState.pumpFlow / 200.f
    )
  );
}
#endif

void justDoCoffee(const eepromValues_t &runningCfg, const SensorState &currentState, const bool brewActive) {
  controlBoilerAtTarget(runningCfg, currentState, brewActive, ACTIVE_PROFILE(runningCfg).setpoint);
}

void controlBoilerAtTarget(const eepromValues_t &runningCfg, const SensorState &currentState,
                           bool brewActive, uint16_t targetCelsius) {
  lcdTargetState((int)HEATING::MODE_brew); // setting the target mode to "brew temp"
  float brewTempSetPoint = targetCelsius + runningCfg.offsetTemp;
  float sensorTemperature = currentState.temperature + runningCfg.offsetTemp;  
  #ifdef HAVE_PID
  pidSetpoint=brewTempSetPoint;
  pidInput=sensorTemperature;
  #endif
  if (brewActive) { //if brewState == true
    #ifdef HAVE_PID
      float deltaOffset = 0.0f;
      if (runningCfg.brewDeltaState) {
        float tempDelta = TEMP_DELTA(brewTempSetPoint, currentState);
        float BREW_TEMP_DELTA = mapRange(sensorTemperature, brewTempSetPoint, brewTempSetPoint + tempDelta, tempDelta, 0, 0);
        deltaOffset = constrain(BREW_TEMP_DELTA, 0, tempDelta);
        pidSetpoint += deltaOffset;
      }
    #else //HAVE_PID
    if(sensorTemperature <= brewTempSetPoint - 5.f) {
      setBoilerOn();
    } else {
      float deltaOffset = 0.0f;
      if (runningCfg.brewDeltaState) {
        float tempDelta = TEMP_DELTA(brewTempSetPoint, currentState);
        float BREW_TEMP_DELTA = mapRange(sensorTemperature, brewTempSetPoint, brewTempSetPoint + tempDelta, tempDelta, 0, 0);
        deltaOffset = constrain(BREW_TEMP_DELTA, 0, tempDelta);
      }
          #ifdef PREDICTIVE_POWER
        if (sensorTemperature <= brewTempSetPoint + deltaOffset+5.0f) {           
           predictivePower(currentState, brewTempSetPoint + deltaOffset-sensorTemperature, runningCfg);
          #else
        if (sensorTemperature <= brewTempSetPoint + deltaOffset+5.0f) {
            pulseHeaters(runningCfg.hpwr, runningCfg.mainDivider, runningCfg.brewDivider, brewActive);
          #endif //PREDICTIVE_POWER
      } else {
        setBoilerOff();
      }
    }
    #endif //have PID
  } else { //if brewState == false
    #ifndef HAVE_PID    
    #ifdef HAVE_GAGGIA_V2
    if (sensorTemperature <= ((float)brewTempSetPoint - 15.f)) {
    #else
    if (sensorTemperature <= ((float)brewTempSetPoint - 10.f)) {
    #endif  
      setBoilerOn();
    } else {
      #ifdef PREDICTIVE_POWER //switch to proportional control during preheat phase
      if(!systemState.preheatPhase)
      {
      #endif  
      int HPWR_LOW = runningCfg.hpwr / runningCfg.mainDivider;
      // Calculating the boiler heating power range based on the below input values
      #ifdef HAVE_GAGGIA_V2 
      int HPWR_OUT = mapRange(sensorTemperature, brewTempSetPoint - 15, brewTempSetPoint, runningCfg.hpwr, HPWR_LOW, 0);
      #else
      int HPWR_OUT = mapRange(sensorTemperature, brewTempSetPoint - 10, brewTempSetPoint, runningCfg.hpwr, HPWR_LOW, 0);
      #endif
      HPWR_OUT = constrain(HPWR_OUT, HPWR_LOW, runningCfg.hpwr);  // limits range of sensor values to HPWR_LOW and HPWR

      if (sensorTemperature <= ((float)brewTempSetPoint - 5.f)) {
        pulseHeaters(HPWR_OUT, 1, runningCfg.mainDivider, brewActive);
      } else if (sensorTemperature < ((float)brewTempSetPoint)) {
        pulseHeaters(HPWR_OUT,  runningCfg.brewDivider, runningCfg.brewDivider, brewActive);
      } else { 
        #if defined(PREDICTIVE_POWER) && defined(EXTRA_OPTIONS)
          if (runningCfg.CoolingDown && sensorTemperature > brewTempSetPoint + 4.0f &&
              brewTempSetPoint > 40.0f) {
            requestCooldownPulse(currentState);
          }
        #endif   
        setBoilerOff();
      }
    #ifdef PREDICTIVE_POWER  
    } //if(!systemState.preheatPhase)
    #endif
    }
    #else //HAVE_PID 
      #ifdef EXTRA_OPTIONS
      if (runningCfg.CoolingDown && sensorTemperature > brewTempSetPoint + 4.0f &&
          brewTempSetPoint > 40.0f) {
        requestCooldownPulse(currentState);
      }
      #endif
       
  #endif //HAVE_PID  

  }
  if (brewActive || !currentState.brewSwitchState) { // keep steam boiler supply valve open while steaming/descale only
    setSteamValveRelayOff();
  }
  setSteamBoilerRelayOff();
}
#ifndef HAVE_PID
void pulseHeaters(const uint32_t pulseLength, const int factor_1, const int factor_2, const bool brewActive) {
  static uint32_t heaterWave;
  static bool heaterState;
  if (!heaterState && ((millis() - heaterWave) > (pulseLength * factor_1))) {
    brewActive ? setBoilerOff() : setBoilerOn();
    heaterState=!heaterState;
    heaterWave=millis();
  } else if (heaterState && ((millis() - heaterWave) > (pulseLength / factor_2))) {
    brewActive ? setBoilerOn() : setBoilerOff();
    heaterState=!heaterState;
    heaterWave=millis();
  }
}
#endif
//#############################################################################################
//################################____STEAM_POWER_CONTROL____##################################
//#############################################################################################
void steamCtrl(const eepromValues_t &runningCfg, SensorState &currentState) {
  if (!currentState.steamSwitchState) return;
  lcdTargetState(static_cast<int>(HEATING::MODE_steam));
  // steam temp control, needs to be aggressive to keep steam pressure acceptable
  float steamTempSetPoint = runningCfg.steamSetPoint + runningCfg.offsetTemp;
  float sensorTemperature = currentState.temperature + runningCfg.offsetTemp;
  #ifdef HAVE_PID
    pidSetpoint=steamTempSetPoint;
    pidInput=sensorTemperature;
  #endif
 // #ifdef HAVE_PID
  if (currentState.smoothedPressure > steamThreshold_ || sensorTemperature > steamTempSetPoint) {
    #ifndef HAVE_PID
    setBoilerOff();
    #endif
    setSteamBoilerRelayOff();
    setSteamValveRelayOff();
    setPumpOff();
  } else { //else
    #ifndef HAVE_PID
    if (sensorTemperature < steamTempSetPoint) {
      setBoilerOn();
    } else {
      setBoilerOff();
    }
    #endif
    setSteamValveRelayOn();
    setSteamBoilerRelayOn();
    #ifdef DREAMSTEAM_GUI
    if ( runningCfg.dreamSteamEnabled &&  currentState.smoothedPressure < activeSteamPressure_) {
    #else
    if (currentState.smoothedPressure < activeSteamPressure_) {
    #endif
      setPumpToRawValue(3);
    } else {
      setPumpOff();
    }
  } //else 

  /*In case steam is forgotten ON for more than 15 min*/
  if (currentState.smoothedPressure > passiveSteamPressure_) {
    currentState.isSteamForgottenON = millis() - steamTime >= STEAM_TIMEOUT;
  } else steamTime = millis();
}

/*Water mode and all that*/
void hotWaterMode(const SensorState &currentState) {
  closeValve();
  #ifndef HAVE_GAGGIA_V2 
  setPumpToRawValue(80);
  #else
  setPumpToRawValue(50);
  #endif
  #ifndef HAVE_PID
  if (currentState.temperature < MAX_WATER_TEMP) setBoilerOn();
  else setBoilerOff();
  #endif
}

//#############################################################################################
//################################____PREDICTIVE_POWER_CONTROL____#############################
//#############################################################################################
#ifdef PREDICTIVE_POWER
  void predictivePower(const SensorState& currentState, float delta, const eepromValues_t& eepromvalues) {
  //void predictivePower(const SensorState& currentState, float delta, int* factor1, int* factor2, bool* brewSet) {  
  // https://www.engineeringtoolbox.com/water-flow-rates-heating-systems-d_659.html
  // h - heater power for 1 ml/s
  // h(kW) = 1ml/s*4.2*(100-25) == 315W for 1ml/s 
  // Gaggia Classics V2 boiler heater is 900W
  // Gaggia Classics V1 and V3 boiler heater is approx 1200W

#ifdef HAVE_GAGGIA_V2
 // const float powerfactor = (100.0f * 380.0f) / 900.0f; //10 times maps power 0-100 315 go to 400
  const float tempFactor = 30.0f*(100.0f-((219.0f*100.0f+20.0f)/220.0f)); // 30.0f -- approx 10% more power for every degree difference 1ml water with temperature 20C drops boiler temperature by tempFactor 
#else
//  const float powerfactor = (100.0f * 315.0f) / 1200.0f; //10 times maps power 0-100
  const float tempFactor = 30.0f*(100.0f-((99.0f*100.0f+20.0f)/100.0f)); // 1ml water with temperature 20C drops boiler temperature by tempFactor 
#endif

  static bool heaterState = LOW;
  static uint32_t lastSwitchTime = 0;
  uint8_t dutyCycle=0;

  if(delta<-3.0f) delta=-3.0f;
  dutyCycle=(uint8_t)constrain((powerprofile.getFlow(&eepromvalues.flowData,eepromvalues.activeProfile) * eepromvalues.powerfactor + tempFactor*delta),0,100);


  uint32_t onTime = (dutyCycle * eepromvalues.hpwr) / 100;
  uint32_t offTime = eepromvalues.hpwr - onTime;

  uint32_t currentTime = millis();


  //if((currentState.smoothedPumpFlow<0.5f) && (delta>=2.0f) )
 // {
  //  *factor1 = 1; *factor2 = 1; *brewSet = false;
   // return;
  //}
  

 // switch ((uint8_t)constrain(ceil((currentState.smoothedPumpFlow + delta/tempFactor) * powerfactor),-10,255))
 // if(delta<-2.0f) delta=-2.0f;

  //switch ((uint8_t)ceil((currentState.smoothedPumpFlow) * powerfactor)+(int)delta) //07.06
  /*
  switch ((int)ceil(currentState.smoothedPumpFlow * powerfactor + tempFactor*delta)) 
  {
  //case -10 ... -3: *factor1 = 4; *factor2 = 4; *brewSet = false; //minimum power just to avoid temperature drop
  //  break;
  case  -10 ... -1: *factor1 = 3; *factor2 = 3; *brewSet = false;
    break;
  case  0 ... 1: *factor1 = 2; *factor2 = 3; *brewSet = false;
    break;
  case 2 ... 3: *factor1 = 1; *factor2 = 2; *brewSet = false;
    break;
  case 4 ... 5: *factor1 = 1; *factor2 = 1; *brewSet = false;
    break;
  case 6 ... 7: *factor1 = 1; *factor2 = 3; *brewSet = true;
  case 8 ... 9: *factor1 = 1; *factor2 = 7; *brewSet = true;
    break;
  case 10 ... 255: *factor1 = 1; *factor2 = 255;
  default:
    break;
  }
  */
  const bool turnOn = heaterPwmState(heaterState, currentTime - lastSwitchTime, onTime, offTime);
  const bool changed = turnOn != heaterState;
  if (changed) lastSwitchTime = currentTime;
  heaterState = turnOn;
  // Other non-PID modes also drive the relay. Always enforce PWM endpoints
  // even when the predictive controller's local state already matches.
  if (changed || onTime == 0 || offTime == 0) {
    if (turnOn) setBoilerOn();
    else setBoilerOff();
  }
}
#endif //PREDICTIVE_POWER
