#include "smithp.h"

/*Constructor (...)*********************************************************
 *    The parameters specified here are those for for which we can't set up
 *    reliable defaults, so we need to have the user set them.
 ***************************************************************************/



SmithPredictor::SmithPredictor() {
  // SmithPredictor( _a1,  _a1,  _b1,  _deadTime,  _sampleTime,  Input,  Output,  Setpoint,  Kp,  Ki,  Kd,  POn,  _ControllerDirection);
}


// Constructor. Predictor parameters, Links the PID to Input, Output, Setpoint, initial tuning parameters and control modes.
SmithPredictor::SmithPredictor(float _a1, float _a2, float _b1, float _deadTime, uint32_t _sampleTime,
  float* _input, float* _output, float* _setpoint, float Kp, float Ki, float Kd,
  QuickPID::pMode pmode /*=pMode::pOnError */,
  QuickPID::dMode dmode /*=dMode::dOnMeas */,
  QuickPID::iAwMode iawmode /* = iAwMode::iAwCondition */,
  QuickPID::Action action /*=Action::direct*/) : QuickPID(&pidinput, _output, _setpoint, Kp, Ki, Kd, pmode, dmode, iawmode, action) {

  a1 = _a1;
  a2 = _a2;
  b1 = _b1;
  deadTime = _deadTime > 0 ? _deadTime : deadTime;
  SampleTime = _sampleTime;						//default Controller Sample Time is 0.1 seconds
  Input = _input;
  Output = _output;
  Setpoint = _setpoint;

  SmithPredictor::setBuffer();

  QuickPID::SetOutputLimits(0, 255);		//default output limit corresponds to
  //the arduino pwm limits

  QuickPID::SetSampleTimeUs(_sampleTime * 1000);

  // QuickPID::SetControllerDirection(action);
  // QuickPID::SetTunings(Kp, Ki, Kd);

  lastTime = millis() - _sampleTime;

}

// Constructor. // Constructor. Predictor parameters - gain, time constant, dead time and sample time, Links the PID to Input, Output, Setpoint, initial tuning parameters and control modes.
SmithPredictor::SmithPredictor(float gain, float TimeConstant, float _deadTime, uint32_t _sampleTime,
  float* _input, float* _output, float* _setpoint, float Kp, float Ki, float Kd,
  QuickPID::pMode pmode /*=pMode::pOnError*/,
  QuickPID::dMode dmode /*=dMode::dOnMeas */,
  QuickPID::iAwMode iawmode /*= iAwMode::iAwCondition*/,
  QuickPID::Action action /*=Action::direct*/) : QuickPID(&pidinput, _output, _setpoint, Kp, Ki, Kd, pmode, dmode, iawmode, action) {
  if (TimeConstant < 0) TimeConstant = -TimeConstant;

#ifdef EXACT_EXP
  b1 = -exp(-(float)_sampleTime / (1000.0f * TimeConstant));
#else
  b1 = -(1.0f - _sampleTime / (1000 * TimeConstant));
#endif
  a1 = gain * (1.0f + b1) / 2.0f;
  a2 = a1;

  deadTime = _deadTime > 0 ? _deadTime : deadTime;
  SampleTime = _sampleTime;
  Input = _input;
  Output = _output;
  Setpoint = _setpoint;

  SmithPredictor::setBuffer();

  //QuickPID(&pidInput, _output, _setpoint,  Kp, Ki,  Kd, action);
  QuickPID::SetOutputLimits(0, 255);		//default output limit corresponds to
  //the arduino pwm limits
  QuickPID::SetSampleTimeUs(_sampleTime * 1000);

  // QuickPID::SetControllerDirection(action);
  // QuickPID::SetTunings(Kp, Ki, Kd);

  lastTime = millis() - _sampleTime;

}


// Overload constructor links the PID to Input, Output, Setpoint, tuning parameters and control Action.
SmithPredictor::SmithPredictor(float gain, float TimeConstant, float _deadTime, uint32_t _sampleTime,
  float* _input, float* _output, float* _setpoint, float Kp, float Ki, float Kd, QuickPID::Action action) : QuickPID(&pidinput, _output, _setpoint, Kp, Ki, Kd, action) {
  if (TimeConstant < 0) TimeConstant = -TimeConstant;
#ifdef EXACT_EXP
  b1 = -exp(-(float)_sampleTime / (1000.0f * TimeConstant));
#else
  b1 = -(1.0f - _sampleTime / (1000 * TimeConstant));
#endif
  a1 = gain * (1.0f + b1) / 2.0f;
  a2 = a1;

  deadTime = _deadTime > 0 ? _deadTime : deadTime;
  SampleTime = _sampleTime;
  Input = _input;
  Output = _output;
  Setpoint = _setpoint;

  SmithPredictor::setBuffer();

  //QuickPID(&pidInput, _output, _setpoint,  Kp, Ki,  Kd, action);
  QuickPID::SetOutputLimits(0, 255);		//default output limit corresponds to
  //the arduino pwm limits
  QuickPID::SetSampleTimeUs(_sampleTime * 1000);

  // QuickPID::SetControllerDirection(action);
  // QuickPID::SetTunings(Kp, Ki, Kd);

  lastTime = millis() - _sampleTime;
}

// Overload constructor links the PID to Input, Output, Setpoint, tuning parameters and control Action.
SmithPredictor::SmithPredictor(float _a1, float _a2, float _b1, float _deadTime, uint32_t _sampleTime,
  float* _input, float* _output, float* _setpoint, float Kp, float Ki, float Kd, QuickPID::Action action) : QuickPID(&pidinput, _output, _setpoint, Kp, Ki, Kd, action) {
  a1 = _a1;
  a2 = _a2;
  b1 = _b1;
  deadTime = _deadTime > 0 ? _deadTime : deadTime;
  SampleTime = _sampleTime;
  Input = _input;
  Output = _output;
  Setpoint = _setpoint;

  SmithPredictor::setBuffer();

  QuickPID::SetOutputLimits(0, 255);				//default output limit corresponds to
  //the arduino pwm limits
  SampleTime = _sampleTime;						    	//default Controller Sample Time is 0.1 seconds

  QuickPID::SetSampleTimeUs(_sampleTime * 1000);

  QuickPID::SetControllerDirection(action);
  QuickPID::SetTunings(Kp, Ki, Kd);

  lastTime = millis() - SampleTime;

}

// Overload constructor links the PID to Input, Output, Setpoint, tuning parameters and control Action.
SmithPredictor::SmithPredictor(
  float* _input, float* _output, float* _setpoint, float Kp, float Ki, float Kd, QuickPID::Action action) : QuickPID(&pidinput, _output, _setpoint, Kp, Ki, Kd, action) {

  //default Controller Sample Time is 0.1 seconds
  Input = _input;
  Output = _output;
  Setpoint = _setpoint;


  QuickPID::SetOutputLimits(0, 255);				//default output limit corresponds to
  //the arduino pwm limits
  SampleTime = 100;						    	//default Controller Sample Time is 0.1 seconds

  QuickPID::SetSampleTimeUs(SampleTime * 1000);

  QuickPID::SetControllerDirection(action);
  QuickPID::SetTunings(Kp, Ki, Kd);

  lastTime = millis() - SampleTime;

}

bool SmithPredictor::setBuffer() {
  bool result = true;

  if (buffer == NULL) //buffer not initalized
  {
    buffer_size = deadTime / SampleTime;
    //buffer = buffer_size ? (float*)calloc(buffer_size, sizeof(float)) : NULL;
    buffer = buffer_size ? static_cast<float*>(calloc(buffer_size, sizeof(float))) : NULL;
  }
  else //buffer initalized
  {
    free(buffer); //freeup buffer momory
    buffer_size = deadTime / SampleTime;
   // buffer = buffer_size ? (float*)calloc(buffer_size, sizeof(float)) : NULL;
    buffer = buffer_size ? static_cast<float*>(calloc(buffer_size, sizeof(float))) : NULL;
    index = 0; //rewind index
  }
  if ((buffer == NULL))
  {
    buffer_size = 0;
    result = false;
  }
  return result;

}
void SmithPredictor::setEstimatorParameter(float _a1, float _a2, float _b1, float _deadTime) {
  if (_deadTime < 0) return;
  a1 = _a1;
  a2 = _a2;
  b1 = _b1;
  if (deadTime != _deadTime)
  {
    deadTime = _deadTime > 0 ? _deadTime : deadTime;
    SmithPredictor::setBuffer();
  }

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
  //update buffer if deadtime changes
  if (deadTime != _deadTime)
  {
    deadTime = _deadTime > 0 ? _deadTime : deadTime;
    SmithPredictor::setBuffer();
  }
}

void SmithPredictor::setEstimatorParameter(float gain, float TimeConstant, float _deadTime, uint32_t _sampleTime) {
  if (TimeConstant < 0.0f) TimeConstant = -TimeConstant;
  if (_deadTime < 0.0f) return;
  // Coefficients and the rebuilt delay buffer must use the same requested sample interval.
#ifdef EXACT_EXP
  b1 = -exp(-(float)_sampleTime / (1000.0f * TimeConstant));
#else
  b1 = -(1.0f - _sampleTime / (1000 * TimeConstant));
#endif
  a1 = gain * (1.0f + b1) / 2.0f;
  a2 = a1;

  //if dead time or sample time changes update buffer
  if (deadTime != _deadTime || SampleTime != _sampleTime)
  {
    deadTime = _deadTime > 0 ? _deadTime : deadTime;
    SampleTime = _sampleTime;
    SmithPredictor::setBuffer();
  }

  QuickPID::SetSampleTimeUs(_sampleTime * 1000);

}
/*predictor() *****************************************************************
Compute predictor(model) output value
******************************************************************************/

float SmithPredictor::predictor(float Input) {
  predictorOutput = a2 * Input + a1 * lastPredictorInput - b1 * lastPredictorOutput;
  lastPredictorInput = Input;
  lastPredictorOutput = predictorOutput;
  return predictorOutput;
}

/*SetSampleTime() *****************************************************************
Set model and PID sample time. Initialize buffer if it is not initialized
******************************************************************************/
void SmithPredictor::SetSampleTime(uint32_t _sampleTime) {

  if (SampleTime != _sampleTime)
  {
    SampleTime = _sampleTime;
    if (buffer != NULL)  SmithPredictor::setBuffer();
  }
  QuickPID::SetSampleTimeUs(SampleTime * 1000);
}

/*Compute() *****************************************************************
Compute predictor model output and PID control
******************************************************************************/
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
      pidinput = *Input - delayData(buf) + buf;
    }
    else pidinput = *Input;

    QuickPID::Compute();
    lastTime = now;
    return true;
  }
  else return false;

}

bool SmithPredictor::SetInitalConditions(float initialValue) {
  uint16_t i = 0;
  while (i < buffer_size)
  {
    *(buffer + i) = initialValue;
    i++;
  }
  lastPredictorOutput = initialValue;
  return i ? true : false;

}

/*delayData() *****************************************************************
Get predictor value deadTime seconds ago and sets current predictor value.
Implements a circular FIFO buffer (ring buffer) to maintain time delays.

Ring buffer operation:
- index points to the position to read (oldest value)
- Write new value at the previous position (wrapping around)
- Advance index to next position for next call
- Uses modulo operator (%) for efficient circular wrapping

The buffer is a circular queue where:
  write_index = (read_index - 1 + buffer_size) % buffer_size

Returns input value in case of unsuccessful buffer allocation
******************************************************************************/
float SmithPredictor::delayData(float input) {
  if (buffer_size == 0) return input;

  // Read oldest value from current index position
  float result = buffer[index];

  // Calculate write position: the previous position in buffer (wrapping)
  // Using (index - 1 + buffer_size) % buffer_size to handle negative modulo correctly
  uint16_t write_index = (index + buffer_size - 1) % buffer_size;

  // Write new input value to write position
  buffer[write_index] = input;

  // Advance read pointer to next position (circular wrap via modulo)
  index = (index + 1) % buffer_size;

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
    QuickPID::SetMode(((Mode == Control::automatic) || (Mode == Control::timer)) ? Control::timer : Control::manual);
    mode = Mode;

  }
}
/* GetPredictor()*************************************************************
  Get predictor model computed value
******************************************************************************/
float SmithPredictor::GetPredictor() {
  return lastPredictorOutput;
}

/* ResetPredictor()*************************************************************
  Reset predictor and time delay buffer
******************************************************************************/
void SmithPredictor::ResetPredictor()
{
 lastPredictorInput = 0.0f;
 lastPredictorOutput = 0.0f;
 /* and sets buffer data to 0.0f */
 SetInitalConditions(0.0f);
}

/* Delay data Buffer allocation  check*/
bool SmithPredictor::isBufferAllocated()
{
  return buffer_size ? true : false;
}

/* Destructor */
SmithPredictor::~SmithPredictor()
{
  /* Free buffer*/
  if(buffer != NULL) free(buffer);
}
