#include <unity.h>
#include <cstdlib>
#include <cstdio>
#include "./tests/test_pressure_profiler.cpp"
#include "./tests/test_pressure_profiler_advanced.cpp"
#include "./tests/test_pump.cpp"
#include "./tests/test_profile_serializer.cpp"
#include "./tests/test_smith_predictor.cpp"
#include "./tests/test_smith_predictor_advanced.cpp"
#include "./tests/test_predictive_weight.cpp"
#include "./tests/test_gaggia_v2_valve.cpp"
#include "./tests/test_gaggiuino_pid.cpp"
#include "./tests/test_predictive_preheat.cpp"

int main(int argc, char **argv) {
    UNITY_BEGIN();
    runAllPressureProfilerTests();
    runAllPressureProfilerAdvancedTests();
    runAllPumpTests();
    runAllSmithPredictorTests();
    runAllSmithPredictorAdvancedTests();
    runAllPredictiveWeightTests();
    runAllGaggiuinoPIDTests();
    runAllPredictivePreheatTests();
    runAllProfileSerializerTests();

    const int result = UNITY_END();
    fflush(stdout);

    // Skip C++ cleanup, which has crashed on Windows, but preserve Unity's result.
    std::_Exit(result);
}
