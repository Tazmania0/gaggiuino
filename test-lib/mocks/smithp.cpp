// Mock implementation of SmithPredictor for native testing
#include "smithp.h"
#include <cmath>

SmithPredictor::SmithPredictor() : bufferValid(true) {
}

SmithPredictor::SmithPredictor(float _a1, float _a2, float _b1, float _deadTime, uint32_t _sampleTime,
  float* _input, float* _output, float* _setpoint, float Kp, float Ki, float Kd,
  QuickPID::pMode pmode,
  QuickPID::dMode dmode,
  QuickPID::iAwMode iawmode,
  QuickPID::Action action)
  : QuickPID(_input, _output, _setpoint, Kp, Ki, Kd, pmode, dmode, iawmode, action),
    a1(_a1), a2(_a2), b1(_b1), deadTime(_deadTime), SampleTime(_sampleTime),
    Input(_input), Output(_output), Setpoint(_setpoint), bufferValid(true) {
}

SmithPredictor::SmithPredictor(float gain, float TimeConstant, float _deadTime, uint32_t _sampleTime,
  float* _input, float* _output, float* _setpoint, float Kp, float Ki, float Kd,
  QuickPID::pMode pmode,
  QuickPID::dMode dmode,
  QuickPID::iAwMode iawmode,
  QuickPID::Action action)
  : QuickPID(_input, _output, _setpoint, Kp, Ki, Kd, pmode, dmode, iawmode, action),
    deadTime(_deadTime), SampleTime(_sampleTime),
    Input(_input), Output(_output), Setpoint(_setpoint), bufferValid(true) {

  if (TimeConstant < 0) TimeConstant = -TimeConstant;

  // Approximation of exp(): b1 = -(1.0f - sampleTime / (1000 * timeConstant))
  b1 = -(1.0f - _sampleTime / (1000.0f * TimeConstant));
  a1 = gain * (1.0f + b1) / 2.0f;
  a2 = a1;
}

SmithPredictor::SmithPredictor(float gain, float TimeConstant, float _deadTime, uint32_t _sampleTime,
  float* _input, float* _output, float* _setpoint, float Kp, float Ki, float Kd, QuickPID::Action action)
  : QuickPID(_input, _output, _setpoint, Kp, Ki, Kd, action),
    deadTime(_deadTime), SampleTime(_sampleTime),
    Input(_input), Output(_output), Setpoint(_setpoint), bufferValid(true) {

  if (TimeConstant < 0) TimeConstant = -TimeConstant;

  b1 = -(1.0f - _sampleTime / (1000.0f * TimeConstant));
  a1 = gain * (1.0f + b1) / 2.0f;
  a2 = a1;
}

SmithPredictor::SmithPredictor(float _a1, float _a2, float _b1, float _deadTime, uint32_t _sampleTime,
  float* _input, float* _output, float* _setpoint, float Kp, float Ki, float Kd, QuickPID::Action action)
  : QuickPID(_input, _output, _setpoint, Kp, Ki, Kd, action),
    a1(_a1), a2(_a2), b1(_b1), deadTime(_deadTime), SampleTime(_sampleTime),
    Input(_input), Output(_output), Setpoint(_setpoint), bufferValid(true) {
}

SmithPredictor::SmithPredictor(float* _input, float* _output, float* _setpoint, float Kp, float Ki, float Kd, QuickPID::Action action)
  : QuickPID(_input, _output, _setpoint, Kp, Ki, Kd, action),
    Input(_input), Output(_output), Setpoint(_setpoint), bufferValid(true) {
}

SmithPredictor::~SmithPredictor() {
}

void SmithPredictor::setEstimatorParameter(float a1_new, float a2_new, float b1_new, float deadTime_new) {
  a1 = a1_new;
  a2 = a2_new;
  b1 = b1_new;
  deadTime = deadTime_new;
}

void SmithPredictor::setEstimatorParameter(float gain, float TimeConstant, float deadTime_new) {
  deadTime = deadTime_new;

  if (TimeConstant < 0) TimeConstant = -TimeConstant;

  b1 = -(1.0f - SampleTime / (1000.0f * TimeConstant));
  a1 = gain * (1.0f + b1) / 2.0f;
  a2 = a1;
}

void SmithPredictor::setEstimatorParameter(float gain, float TimeConstant, float deadTime_new, uint32_t sampleTime_new) {
  SampleTime = sampleTime_new;
  deadTime = deadTime_new;

  if (TimeConstant < 0) TimeConstant = -TimeConstant;

  b1 = -(1.0f - SampleTime / (1000.0f * TimeConstant));
  a1 = gain * (1.0f + b1) / 2.0f;
  a2 = a1;
}

void SmithPredictor::SetSampleTime(uint32_t sampleTime) {
  SampleTime = sampleTime;
  QuickPID::SetSampleTime(sampleTime);
}

bool SmithPredictor::Compute() {
  if (Input) {
    pidinput = *Input;
  }
  predictorOutput = a1 * pidinput + a2 * pidinput + b1 * predictorOutput;
  return QuickPID::Compute();
}

bool SmithPredictor::SetInitalConditions(float initialValue) {
  predictorOutput = initialValue;
  return true;
}

void SmithPredictor::SetMode(uint8_t Mode) {
  QuickPID::SetMode(Mode);
}

void SmithPredictor::SetMode(QuickPID::Control Mode) {
  QuickPID::SetMode(Mode);
}

float SmithPredictor::GetPredictor() {
  return predictorOutput;
}

void SmithPredictor::ResetPredictor() {
  predictorOutput = 0.0f;
}

bool SmithPredictor::isBufferAllocated() {
  // No buffer needed if deadTime is 0
  if (deadTime <= 0.0f) {
    return false;
  }
  return bufferValid && Input != nullptr && Output != nullptr && Setpoint != nullptr;
}
