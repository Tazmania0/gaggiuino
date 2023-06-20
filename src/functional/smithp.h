#ifndef smithp_h
#define smithp_h

#include "Arduino.h"
#include <QuickPID.h>

#define EXACT_EXP 

class SmithPredictor : public QuickPID {
public:
  SmithPredictor();



  // Constructor. Predictor parameters in Z domain: a1, a2, b1, dead time, sample time, Links the PID to Input, Output, Setpoint, initial tuning parameters and control modes. 
  SmithPredictor(float, float, float, float, uint32_t,                      // Smith predictor related parameters a1,a2, b1, deadtime, sample time
    float*, float*, float*, float, float, float,                            // float *Input, float *Output, float *Setpoint, float Kp, float Ki, float Kd,
    QuickPID::pMode, QuickPID::dMode, QuickPID::iAwMode, QuickPID::Action); //pMode pMode, dMode dMode, iAwMode iAwMode, Action Action);


  // Constructor. Predictor parameters - gain, time constant, dead time and sample time, Links the PID to Input, Output, Setpoint, initial tuning parameters and control modes. 
  SmithPredictor(float, float, float, uint32_t,                             // Smith predictor related parameters gain, time constant, deadtime, sample time
    float*, float*, float*, float, float, float,                            // float *Input, float *Output, float *Setpoint, float Kp, float Ki, float Kd,
    QuickPID::pMode, QuickPID::dMode, QuickPID::iAwMode, QuickPID::Action); //pMode pMode, dMode dMode, iAwMode iAwMode, Action Action);


  // Overload constructor links the PID to Input, Output, Setpoint, tuning parameters and control Action.
  // Uses defaults for remaining parameters.
  SmithPredictor(float, float, float, float, uint32_t,                   // Smith predictor related parameters a1,a2, b1, deadtime, sample time
    float*, float*, float*, float, float, float, QuickPID::Action);      // float *Input, float *Output, float *Setpoint, float Kp, float Ki, float Kd, Action Action);

  // Overload constructor links the PID to Input, Output, Setpoint, tuning parameters and control Action.
  // Uses defaults for remaining parameters.
  SmithPredictor(float, float, float, uint32_t,                          // Smith predictor related parameters gain, time constant, deadtime, sample time
    float*, float*, float*, float, float, float, QuickPID::Action);      // float *Input, float *Output, float *Setpoint, float Kp, float Ki, float Kd, Action Action);





  void setEstimatorParameter(float a1, float a2, float b1, float deadTime);
  void setEstimatorParameter(float gain, float TimeConstant, float deadTime);

  void SetSampleTime(uint32_t SampleTime);

  bool Compute();

  bool SetInitalConditions(float);
  void SetMode(uint8_t Mode);
  void SetMode(Control Mode);
  float GetPredictor();

private:
  ///

  float* Input;     // Pointers to the Input, Output, and Setpoint variables. This creates a
  float* Output;    // hard link between the variables and the PID, freeing the user from having
  float* Setpoint;  // to constantly tell us what these values are. With pointers we'll just know.
  float pidInput;   // Computed corrected with predictor value of pid
  
  QuickPID::Control mode = Control::manual;
  QuickPID::Action action = Action::direct;
  QuickPID::pMode pmode = pMode::pOnError;
  QuickPID::dMode dmode = dMode::dOnMeas;
  QuickPID::iAwMode iawmode = iAwMode::iAwCondition;


 
  // Predictor variable
  float a1 = 0.0f, a2 = 0.0f, b1 = 0.0f, deadTime = 0.0f;
  float lastPredictorOutput;
  float lastPredictorInput;
  float predictorOutput;
 
  uint32_t SampleTime = 100; //defaut sample time in ms
  float* buffer;             // pointer to model delay data 
  uint16_t buffer_size =0;   //buffer size  
  float bufer_fill = 0;      //buffer initaila value 
  uint16_t index = 0;        //buffer current position 
  

  unsigned long lastTime;

  float predictor(float);

  float delayData(float);

};

#endif
