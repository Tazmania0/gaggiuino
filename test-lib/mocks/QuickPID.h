#ifndef QuickPID_h
#define QuickPID_h

#include <cstdint>

// Mock for QuickPID library - provides minimal interface for native testing

class QuickPID {
public:
    enum class pMode {
        pOnError,
        pOnMeas
    };

    enum class dMode {
        dOnError,
        dOnMeas
    };

    enum class iAwMode {
        iAwOff,
        iAwCondition,
        iAwClamp
    };

    enum class Action {
        direct,
        reverse
    };

    enum Control {
        automatic = 1,
        manual = 0,
        timer = 2,
        toggle = 3
    };

    // Minimal mock implementation
    QuickPID() = default;

    QuickPID(float* input, float* output, float* setpoint, float Kp, float Ki, float Kd,
             pMode pmode, dMode dmode, iAwMode iawmode, Action action) {}

    QuickPID(float* input, float* output, float* setpoint, float Kp, float Ki, float Kd,
             Action action) {}

    virtual ~QuickPID() = default;

    virtual void SetSampleTime(uint32_t SampleTime) {}
    virtual void SetSampleTimeUs(uint32_t SampleTimeUs) {}
    virtual void SetMode(uint8_t Mode) {}
    virtual void SetMode(Control Mode) {}
    virtual void SetOutputLimits(float min, float max) {}
    virtual void SetControllerDirection(Action action) {}
    virtual void SetTunings(float Kp, float Ki, float Kd) {}
    virtual bool Compute() { return true; }
    virtual float GetKp() const { return 0.0f; }
    virtual float GetKi() const { return 0.0f; }
    virtual float GetKd() const { return 0.0f; }
};

#endif // QuickPID_h
