/* 09:32 15/03/2023 - change triggering comment */
#ifndef GAGGIUINO_H
#define GAGGIUINO_H

#include <Arduino.h>
#include <SimpleKalmanFilter.h>

#include "log.h"
#include "eeprom_data/eeprom_data.h"
#include "lcd/lcd.h"
#include "peripherals/internal_watchdog.h"
#include "peripherals/pump.h"
#include "peripherals/pressure_sensor.h"
#include "peripherals/scales.h"
#include "peripherals/peripherals.h"
#include "peripherals/thermocouple.h"
#include "sensors_state.h"
#include "system_state.h"
#include "functional/descale.h"
#include "functional/just_do_coffee.h"
#include "functional/predictive_weight.h"
#include "profiling_phases.h"
#include "peripherals/esp_comms.h"
#include "peripherals/led.h"
#include "peripherals/tof.h"

// Define some const values
#if defined SINGLE_BOARD
    #define GET_KTYPE_READ_EVERY    70 // max31855 amp module data read interval not recommended to be changed to lower than 70 (ms)
#else
    #define GET_KTYPE_READ_EVERY    250 // max6675 amp module data read interval not recommended to be changed to lower than 250 (ms)
#endif
#define GET_PRESSURE_READ_EVERY 10 // Pressure refresh interval (ms)
#define GET_SCALES_READ_EVERY   100 // Scales refresh interval (ms)
#define REFRESH_SCREEN_EVERY    150 // Screen refresh interval (ms)
#define REFRESH_FLOW_EVERY      50 // Flow refresh interval (ms)
#define HEALTHCHECK_EVERY       30000 // System checks happen every 30sec
#define BOILER_FILL_START_TIME  3000UL // Boiler fill start time - 3 sec since system init.
#define BOILER_FILL_TIMEOUT     8000UL // Boiler fill timeout - 8sec since system init.
#define BOILER_FILL_SKIP_TEMP   85.f // Boiler fill skip temperature threshold

enum class OPERATION_MODES {
  OPMODE_straight9Bar,
  OPMODE_justPreinfusion,
  OPMODE_justPressureProfile,
  OPMODE_manual,
  OPMODE_preinfusionAndPressureProfile,
  OPMODE_flush,
  OPMODE_descale,
  OPMODE_flowPreinfusionStraight9BarProfiling,
  OPMODE_justFlowBasedProfiling,
  OPMODE_steam,
  OPMODE_FlowBasedPreinfusionPressureBasedProfiling,
  OPMODE_everythingFlowProfiled,
  OPMODE_pressureBasedPreinfusionAndFlowProfile
} ;

//Some consts
#ifndef LEGO_VALVE_RELAY
const float calibrationPressure = 2.f;
#else
const float calibrationPressure = 0.65f;
#endif
const float SafetyTemperature=165.0f; // Gaggia v2 thermal fuse is 168.0f set value lower than that

//Timers
unsigned long systemHealthTimer;
unsigned long pageRefreshTimer;
unsigned long pressureTimer;
unsigned long brewingTimer;
unsigned long thermoTimer;
unsigned long scalesTimer;
unsigned long flowTimer;
unsigned long steamTime;
#ifdef BREW_PREHEAT_1
unsigned long brewpreheatTimer;
#define BREW_PREHEAT_TIME 12000
float preheatPower = 0.0f;
#endif
//scales vars
Measurements weightMeasurements(4);
bool tareDone         = false;

// brew detection vars
bool brewActive = false;
bool nonBrewModeActive = false;

//PP&PI variables
int preInfusionFinishedPhaseIdx = 3;
bool homeScreenScalesEnabled = false;

// Other util vars
float previousSmoothedPressure;
float previousSmoothedPumpFlow;

static void systemHealthCheck(float pressureThreshold);
#ifdef HAVE_PID

HardwareTimer* _timerP;
uint8_t _timerChannelP;
uint16_t _timerPeriodP;
volatile unsigned long onTime = 0;
volatile unsigned long offTime = 1000;
//0*(0.0032137+0.0032137*z
//-0.9996429+z
//400
//0.0056232 +0.0056232z  
//   ---------------------  
//       -0.9993752 +z   

//gain 10 t 700
//0.0017854 +0.0017854z  
//   ---------------------  
//       -0.9996429 +z    


// gain 12 t 700
//0.0021425 +0.0021425z  
//   ---------------------  
//       -0.9996429 +z      

//gain 12 t 500
// 0.0029993 +0.0029993z  
//   ---------------------  
//       -0.9995001 +z    

//gain 12 t 800
// 0.0018747 +0.0018747z  
//   ---------------------  
//       -0.9996875 +z     

//gain 11 t 800 
//0.0017185 +0.0017185z  
//   ---------------------  
//       -0.9996875 +z   
//GAIN 11 T 850
//0.0016174 +0.0016174z  
//   ---------------------  
//       -0.9997059 +z     
//gain 11 T 950
//0.0014472 +0.0014472z  
//  ---------------------  
//       -0.9997369 +z   

//gain 12 T 950
//0.0015787+0.0015787*z 
//  ---------------------  
//       -0.9997369 +z   

uint16_t task=0;
uint32_t taskmillis=0;

//const float a1=0.0032137,a2=0.0032137,b1=-0.9996429;
//const float a1=0.0056232f ,a2=0.0056232f,b1=-0.9993752f;
//const float a1=0.0017854 ,a2=0.0017854f,b1=-0.9996429f;
//const float a1=0.0021425f ,a2=0.0021425f,b1=-0.9996429f;
//const float a1=0.0029993f ,a2=0.0029993f,b1=-0.9995001f;
//const float a1=0.0018747f ,a2=0.0018747f,b1=-0.9996875f;
//const float a1=0.0017185f ,a2=0.0017185f,b1=-0.9996875f;
//const float a1=0.0016174f ,a2=0.0016174f,b1=-0.9997059f;
//const float a1=(GAIN*GET_KTYPE_READ_EVERY)/(TIMECONST*2000.0f);
//const float a2=(GAIN*GET_KTYPE_READ_EVERY)/(TIMECONST*2000.0f);
//const float b1=-(1.0f-GET_KTYPE_READ_EVERY/(1000*TIMECONST));
//const float a1=GAIN*(1.0f - exp(-GET_KTYPE_READ_EVERY/(1000.0f*TIMECONST)))/2.0f;
//const float a2=a1;
//const float b1=-exp(-GET_KTYPE_READ_EVERY/(1000.0f*TIMECONST));

//const float Gain = 12.5f;
//const float Gain = 6.f;
//const float TimeConstant = 750.0f; //Boiler Time Constant

const float deadTime = 20000.0f; // Heater dead time ms
const uint32_t sampleTime = 250; // Sample time 
//const float kp=18.0f,ki=0.005f,kd=0.0f;
//const float kp=35.0f,ki=0.02f,kd=0.000f;
const float kp=40.0f,ki=0.0002f,kd=0.000f;
//const float kp=1.0f,ki=0.000f,kd=0.000f;
float pidInput,pidOutput,pidSetpoint;
//uint32_t PIDlastMillis = 0;
uint32_t steadyState;
//calculated time and gain constant 
const float TimeConstant = 3200.0f; //Boiler Time Constant
//calculated gain around 30-32
const float Gain = 32.0f;

#endif

#endif
