#include "smithp.h"

/*Constructor (...)*********************************************************
 *    The parameters specified here are those for for which we can't set up
 *    reliable defaults, so we need to have the user set them.
 ***************************************************************************/



SmithPredictor::SmithPredictor() {
  // SmithPredictor( _a1,  _a1,  _b1,  _deadTime,  _SampleTime,  Input,  Output,  Setpoint,  Kp,  Ki,  Kd,  POn,  _ControllerDirection);
}


// Constructor. Predictor parameters, Links the PID to Input, Output, Setpoint, initial tuning parameters and control modes. 
SmithPredictor::SmithPredictor(float _a1, float _a2, float _b1, float _deadTime, uint32_t _SampleTime,
  float* _Input, float* _Output, float* _Setpoint, float Kp, float Ki, float Kd,
  QuickPID::pMode pmode /*=pMode::pOnError */,
  QuickPID::dMode dmode /*=dMode::dOnMeas */,
  QuickPID::iAwMode iawmode /* = iAwMode::iAwCondition */,
  QuickPID::Action action /*=Action::direct*/) : QuickPID(&pidInput, _Output, _Setpoint, Kp, Ki, Kd, pmode, dmode, iawmode, action) {

  a1 = _a1;
  a2 = _a2;
  b1 = _b1;
  deadTime = _deadTime;
  SampleTime = _SampleTime;						//default Controller Sample Time is 0.1 seconds
  Input = _Input;
  Output = _Output;
  Setpoint = _Setpoint;

  buffer_size = deadTime / _SampleTime;
  buffer = (float*)calloc(buffer_size, sizeof(float));
  if ((buffer == NULL))
  {
    buffer_size = 0;
  }

  QuickPID::SetOutputLimits(0, 255);		//default output limit corresponds to
                                        //the arduino pwm limits

  QuickPID::SetSampleTimeUs(_SampleTime * 1000);

  // QuickPID::SetControllerDirection(action);
  // QuickPID::SetTunings(Kp, Ki, Kd);

  lastTime = millis() - _SampleTime;

}

// Constructor. // Constructor. Predictor parameters - gain, time constant, dead time and sample time, Links the PID to Input, Output, Setpoint, initial tuning parameters and control modes. 
SmithPredictor::SmithPredictor(float gain, float TimeConstant, float _deadTime, uint32_t _SampleTime,
  float* _Input, float* _Output, float* _Setpoint, float Kp, float Ki, float Kd,
  QuickPID::pMode pmode /*=pMode::pOnError*/,
  QuickPID::dMode dmode /*=dMode::dOnMeas */,
  QuickPID::iAwMode iawmode /*= iAwMode::iAwCondition*/,
  QuickPID::Action action /*=Action::direct*/) : QuickPID(&pidInput, _Output, _Setpoint, Kp, Ki, Kd, pmode, dmode, iawmode, action) {
  if (TimeConstant < 0) TimeConstant = -TimeConstant;

#ifdef EXACT_EXP
  b1 = -exp(-(float)_SampleTime / (1000.0f * TimeConstant));
#else
  b1 = -(1.0f - _SampleTime / (1000 * TimeConstant));
#endif
  a1 = gain * (1.0f + b1) / 2.0f;
  a2 = a1;

  deadTime = _deadTime;
  SampleTime = _SampleTime;						//default Controller Sample Time is 0.1 seconds
  Input = _Input;
  Output = _Output;
  Setpoint = _Setpoint;

  buffer_size = deadTime / _SampleTime;
  buffer = (float*)calloc(buffer_size, sizeof(float));
  if ((buffer == NULL))
  {
    buffer_size = 0;
  }

  //QuickPID(&pidInput, _Output, _Setpoint,  Kp, Ki,  Kd, action);
  QuickPID::SetOutputLimits(0, 255);		//default output limit corresponds to
  //the arduino pwm limits
  QuickPID::SetSampleTimeUs(_SampleTime * 1000);

  // QuickPID::SetControllerDirection(action);
  // QuickPID::SetTunings(Kp, Ki, Kd);

  lastTime = millis() - _SampleTime;

}


// Overload constructor links the PID to Input, Output, Setpoint, tuning parameters and control Action.
SmithPredictor::SmithPredictor(float gain, float TimeConstant, float _deadTime, uint32_t _SampleTime,
  float* _Input, float* _Output, float* _Setpoint, float Kp, float Ki, float Kd, QuickPID::Action action) : QuickPID(&pidInput, _Output, _Setpoint, Kp, Ki, Kd, action) {
  if (TimeConstant < 0) TimeConstant = -TimeConstant;
#ifdef EXACT_EXP
  b1 = -exp(-(float)_SampleTime / (1000.0f * TimeConstant));
#else
  b1 = -(1.0f - _SampleTime / (1000 * TimeConstant));
#endif
  a1 = gain * (1.0f + b1) / 2.0f;
  a2 = a1;

  deadTime = _deadTime;
  SampleTime = _SampleTime;						//default Controller Sample Time is 0.1 seconds
  Input = _Input;
  Output = _Output;
  Setpoint = _Setpoint;

  buffer_size = deadTime / _SampleTime;
  buffer = (float*)calloc(buffer_size, sizeof(float));
  if ((buffer == NULL))
  {
    buffer_size = 0;
  }

  //QuickPID(&pidInput, _Output, _Setpoint,  Kp, Ki,  Kd, action);
  QuickPID::SetOutputLimits(0, 255);		//default output limit corresponds to
  //the arduino pwm limits
  QuickPID::SetSampleTimeUs(_SampleTime * 1000);

  // QuickPID::SetControllerDirection(action);
  // QuickPID::SetTunings(Kp, Ki, Kd);

  lastTime = millis() - _SampleTime;
}

// Overload constructor links the PID to Input, Output, Setpoint, tuning parameters and control Action.
SmithPredictor::SmithPredictor(float _a1, float _a2, float _b1, float _deadTime, uint32_t _SampleTime,
  float* _Input, float* _Output, float* _Setpoint, float Kp, float Ki, float Kd, QuickPID::Action action) : QuickPID(&pidInput, _Output, _Setpoint, Kp, Ki, Kd, action) {
  a1 = _a1;
  a2 = _a2;
  b1 = _b1;
  deadTime = _deadTime;
  SampleTime = _SampleTime;						//default Controller Sample Time is 0.1 seconds
  Input = _Input;
  Output = _Output;
  Setpoint = _Setpoint;

  buffer_size = deadTime / SampleTime;
  buffer = (float*)calloc(buffer_size, sizeof(float));
  if ((buffer == NULL))
  {
    buffer_size = 0;
  }
  QuickPID::SetOutputLimits(0, 255);				//default output limit corresponds to
  //the arduino pwm limits
  SampleTime = _SampleTime;						    	//default Controller Sample Time is 0.1 seconds

  QuickPID::SetSampleTimeUs(_SampleTime * 1000);

  QuickPID::SetControllerDirection(action);
  QuickPID::SetTunings(Kp, Ki, Kd);

  lastTime = millis() - SampleTime;

}



void SmithPredictor::setEstimatorParameter(float _a1, float _a2, float _b1, float _deadTime) {
  if (_deadTime < 0) return;
  a1 = _a1;
  a2 = _a2;
  b1 = _b1;
  deadTime = _deadTime;
}

void SmithPredictor::setEstimatorParameter(float gain, float TimeConstant, float _deadTime) {
  if (TimeConstant < 0) TimeConstant = -TimeConstant;
  if (_deadTime < 0) return;
#ifdef EXACT_EXP
  b1 = -exp(-(float)SampleTime / (1000.0f * TimeConstant));
#else
  b1 = -(1.0f - SampleTime / (1000 * TimeConstant));
#endif
  a1 = gain * (1.0f + b1) / 2.0f;
  a2 = a1;
  deadTime = _deadTime;
}


float SmithPredictor::predictor(float Input) {
  predictorOutput = a2 * Input + a1 * lastPredictorInput - b1 * lastPredictorOutput;
  lastPredictorInput = Input;
  lastPredictorOutput = predictorOutput;
  return predictorOutput;
}
void SmithPredictor::SetSampleTime(uint32_t _SampleTime) {
  if (_SampleTime < 0) return;
  SampleTime = _SampleTime;
  QuickPID::SetSampleTimeUs(SampleTime * 1000);
}

bool SmithPredictor::Compute() {

  if (mode == Control::manual) return false;
  //if (!QuickPID::GetMode()) return false;
  uint32_t now = millis();
  uint32_t timeChange = (now - lastTime);
  if (mode == Control::timer || timeChange >= SampleTime)
 // if (timeChange >= SampleTime)
  {
    if (buffer_size != 0)
    {
      float buf = predictor(*Output);
      pidInput = *Input - delayData(buf) + buf;
    }
    else pidInput = *Input;

    QuickPID::Compute();
    lastTime = now;
    return true;
  }
  else return false;
  //   return false;

}

bool SmithPredictor::SetInitalConditions(float initialValue) {
  int i = 0;
  while (i < buffer_size)
  {
    *(buffer + i) = initialValue;
    i++;
  }
  lastPredictorOutput = initialValue;
  return i ? true : false;

}
/*delayData() *****************************************************************
Get predictor value deadTime seconds ago and sets current predictor value
returns input value in case of unsuccsefull buffer allocation
******************************************************************************/
float SmithPredictor::delayData(float input) {
  float result = 0.0f;
  if (buffer_size == 0) return input;

  result = *(buffer + index);

  if (index > 0) {
    *(buffer + index - 1) = input;
  }
  else
  {
    *(buffer + buffer_size - 1) = input;
  }
  index++;
  if (index > (buffer_size - 1))
  {
    index = 0;
  }
  return result;
}

/* SetMode(.)*****************************************************************
  Sets the controller mode to manual (0), automatic (1) or timer (2)
  when the transition from manual to automatic or timer occurs, the
  controller is automatically initialized.
  Set QuickPid in timer mode
******************************************************************************/

void SmithPredictor::SetMode(uint8_t Mode) {
  if (mode == Control::manual && Mode != 0) { // just went from manual to automatic or timer
    SmithPredictor::SetInitalConditions(*Input);
  }
  if (Mode == 3) { // toggle
    QuickPID::SetMode((mode == Control::manual) ? Control::timer : Control::manual);
    mode = (mode == Control::manual) ? Control::automatic : Control::manual;
  }
  else
  {
    QuickPID::SetMode((Mode) ? Control::timer : Control::manual);
    mode = (Control)Mode;
   
  }
}

void SmithPredictor::SetMode(Control Mode) {

  if (mode == Control::manual && Mode != Control::manual) { // just went from manual to automatic, timer or toggle
    SmithPredictor::SetInitalConditions(*Input);
  }
  if (Mode == Control::toggle) {
    QuickPID::SetMode((mode == Control::manual) ? Control::timer : Control::manual);
    mode = (mode == Control::manual) ? Control::automatic : Control::manual; 
  }
  else
  {
    QuickPID::SetMode(((Mode== Control::automatic)||(Mode == Control::timer) ) ? Control::timer : Control::manual);
    mode = Mode;
   
  }
}
/* GetPredictor()*************************************************************
  Get predictor model computed value
******************************************************************************/
float SmithPredictor::GetPredictor() {
  return lastPredictorOutput;
}
