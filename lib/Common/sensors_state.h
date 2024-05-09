/* 09:32 15/03/2023 - change triggering comment */
#ifndef SENSORS_STATE_H
#define SENSORS_STATE_H

#ifdef EXTRA_PUCK_DATA
enum  flowstart 
{ noflow = 0u,
  Normal = 1u,
  PressureTarget = 2u,        //pressure target reached after PI
  WaterInShot = 3u,           //enought water have been filled in basket
  PressureChangeSpeed = 4u,   //pressure rising fast enought 
  forced = 6u                 // output flow started no other conditions  met
};
#endif

struct SensorState {
  bool brewSwitchState;
  bool steamSwitchState;
  bool hotWaterSwitchState;
  bool isSteamForgottenON;
  bool scalesPresent;
  bool tarePending;
  float temperature;          // °C
  /* calculated water temperature as wanted but not guaranteed
  due to boiler having a hard limit of 4ml/s heat capacity */
  float waterTemperature;     // °C
  float pressure;             // bar
  float pressureChangeSpeed;  // bar/s
  float pumpFlow;             // ml/s
  float pumpFlowChangeSpeed;  // ml/s^2
  float waterPumped;
  float weightFlow;
  float weight;
  float shotWeight;
  float smoothedPressure;
  float smoothedPumpFlow;
  float smoothedWeightFlow;
  float consideredFlow;
  long pumpClicks;
  uint16_t waterLvl;
  bool tofReady;
  uint16_t tofReading; 
  float smootedTemperature;
  bool heaterState;
  #ifdef  EXTRA_PUCK_DATA
  float puckResistance;
  float truePuckResistance;
  flowstart flowstartCondition = flowstart::noflow;
  #endif
};

struct SensorStateSnapshot {
  bool brewActive;
  bool steamActive;
  bool scalesPresent;
  float temperature;
  float pressure;
  float pumpFlow;
  float weightFlow;
  float weight;
  uint16_t waterLvl;
};

#endif
