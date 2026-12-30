#include <gaggia_v2_valve.h>

namespace {
constexpr bool valvePressureNear(float flow, float expected) {
    const float actual = gaggiaV2ValvePressure(flow);
    return actual >= expected - 0.0001f && actual <= expected + 0.0001f;
}

// These compile-time checks exercise the production function on both host and ARM.
static_assert(valvePressureNear(-1.0f, 4.8f), "Negative flow must keep the zero-flow anchor");
static_assert(valvePressureNear(0.0f, 4.8f), "Preserve the unmeasured zero-flow anchor");
static_assert(valvePressureNear(0.1f, 5.0f), "Empty-group measurement at 0.1 ml/s");
static_assert(valvePressureNear(0.2f, 5.4f), "Empty-group measurement at 0.2 ml/s");
static_assert(valvePressureNear(0.3f, 5.6f), "Empty-group measurement at 0.3 ml/s");
static_assert(valvePressureNear(0.5f, 5.7f), "Empty-group measurement at 0.5 ml/s");
static_assert(valvePressureNear(1.0f, 5.9f), "Empty-group measurement at 1 ml/s");
static_assert(valvePressureNear(2.0f, 6.2f), "Empty-group measurement at 2 ml/s");
static_assert(valvePressureNear(3.0f, 6.3f), "Empty-group measurement at 3 ml/s");
static_assert(valvePressureNear(4.0f, 6.5f), "Empty-group measurement at 4 ml/s");
static_assert(valvePressureNear(1.5f, 6.05f), "Interpolate between measurement points");
static_assert(valvePressureNear(5.0f, 6.65f), "Midpoint of the observed 6.6..6.7 bar range");
static_assert(valvePressureNear(5.5f, 6.675f), "Approach the high-flow cap continuously");
static_assert(valvePressureNear(6.0f, 6.7f), "Reach the cap at 6 ml/s");
static_assert(valvePressureNear(8.0f, 6.7f), "Do not extrapolate above the 6.7 bar cap");
static_assert(valvePressureNear(100.0f, 6.7f), "Keep the cap for any higher input flow");

constexpr bool valveCurveIsMonotonic() {
    for (int i = 1; i <= 1500; ++i) {
        if (gaggiaV2ValvePressure(i * 0.01f) < gaggiaV2ValvePressure((i - 1) * 0.01f)) return false;
    }
    return true;
}
static_assert(valveCurveIsMonotonic(), "Baseline must not turn down at high flow");
}
