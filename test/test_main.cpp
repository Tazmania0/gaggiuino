#include <unity.h>
#include "./tests/test_pressure_profiler.cpp"
#include "./tests/test_pump.cpp"
#include "./tests/test_profile_serializer.cpp"
#include "./tests/test_smith_predictor.cpp"
#include "./tests/test_smith_predictor_advanced.cpp"

int main(int argc, char **argv) {
    UNITY_BEGIN();
    runAllPressureProfilerTests();
    runAllPumpTests();
    runAllSmithPredictorTests();
    runAllSmithPredictorAdvancedTests();
    runAllProfileSerializerTests();
    UNITY_END();
}
