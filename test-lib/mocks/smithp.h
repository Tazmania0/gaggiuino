#ifndef smithp_h_mock
#define smithp_h_mock

#include <cstdint>
#include "QuickPID.h"

// Mock implementation of SmithPredictor for native testing

class SmithPredictor : public QuickPID {
public:
  SmithPredictor();

  // Constructor with Z domain coefficients
  SmithPredictor(float _a1, float _a2, float _b1, float _deadTime, uint32_t _sampleTime,
    float* _input, float* _output, float* _setpoint, float Kp, float Ki, float Kd,
    QuickPID::pMode pmode,
    QuickPID::dMode dmode,
    QuickPID::iAwMode iawmode,
    QuickPID::Action action);

  // Constructor with S domain parameters (gain, time constant)
  SmithPredictor(float gain, float TimeConstant, float _deadTime, uint32_t _sampleTime,
    float* _input, float* _output, float* _setpoint, float Kp, float Ki, float Kd,
    QuickPID::pMode pmode,
    QuickPID::dMode dmode,
    QuickPID::iAwMode iawmode,
    QuickPID::Action action);

  // Overload with Action only
  SmithPredictor(float gain, float TimeConstant, float _deadTime, uint32_t _sampleTime,
    float* _input, float* _output, float* _setpoint, float Kp, float Ki, float Kd, QuickPID::Action action);

  // Overload with Z domain and Action only
  SmithPredictor(float _a1, float _a2, float _b1, float _deadTime, uint32_t _sampleTime,
    float* _input, float* _output, float* _setpoint, float Kp, float Ki, float Kd, QuickPID::Action action);

  // Minimal constructor
  SmithPredictor(float* _input, float* _output, float* _setpoint, float Kp, float Ki, float Kd, QuickPID::Action action);

  ~SmithPredictor();

  void setEstimatorParameter(float a1, float a2, float b1, float deadTime);
  void setEstimatorParameter(float gain, float TimeConstant, float deadTime);
  void setEstimatorParameter(float gain, float TimeConstant, float deadTime, uint32_t SampleTime);

  void SetSampleTime(uint32_t SampleTime) override;

  bool Compute() override;

  bool SetInitalConditions(float initialValue);

  void SetMode(uint8_t Mode) override;
  void SetMode(QuickPID::Control Mode) override;

  float GetPredictor();

  void ResetPredictor();

  bool isBufferAllocated();

private:
  float a1 = 0.0f;
  float a2 = 0.0f;
  float b1 = 0.0f;
  float deadTime = 0.0f;
  uint32_t SampleTime = 0;
  float* Input = nullptr;
  float* Output = nullptr;
  float* Setpoint = nullptr;
  float pidinput = 0.0f;
  float predictorOutput = 0.0f;
  bool bufferValid = false;
  uint32_t lastTime = 0;
};

#endif // smithp_h_mock
