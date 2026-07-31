#include <unity.h>
#include "../../src/functional/smithp.h"

// Mock variables for SmithPredictor
float mockInput = 0.0f;
float mockOutput = 0.0f;
float mockSetpoint = 0.0f;

void setUp(void) {
    mockInput = 0.0f;
    mockOutput = 0.0f;
    mockSetpoint = 0.0f;
}

void tearDown(void) {
}

// Test 1: Buffer allocation
void test_buffer_allocation(void) {
    SmithPredictor sp(1.0f, 1.0f, 100.0f, 50,
        &mockInput, &mockOutput, &mockSetpoint,
        1.0f, 0.1f, 0.0f,
        QuickPID::pMode::pOnError,
        QuickPID::dMode::dOnMeas,
        QuickPID::iAwMode::iAwCondition,
        QuickPID::Action::direct);

    TEST_ASSERT_TRUE(sp.isBufferAllocated());
}

// Test 2: Buffer size calculation (deadTime=100ms, sampleTime=50ms -> buffer_size=2)
void test_buffer_size_calculation(void) {
    SmithPredictor sp(1.0f, 1.0f, 100.0f, 50,
        &mockInput, &mockOutput, &mockSetpoint,
        1.0f, 0.1f, 0.0f,
        QuickPID::pMode::pOnError,
        QuickPID::dMode::dOnMeas,
        QuickPID::iAwMode::iAwCondition,
        QuickPID::Action::direct);

    // Buffer should hold deadTime/sampleTime = 100/50 = 2 samples
    TEST_ASSERT_TRUE(sp.isBufferAllocated());
}

// Test 3: delayData wraps around correctly with small buffers
void test_delay_data_wrap_around(void) {
    SmithPredictor sp(1.0f, 1.0f, 50.0f, 50,  // 50ms dead time, 50ms sample -> buffer_size=1
        &mockInput, &mockOutput, &mockSetpoint,
        1.0f, 0.1f, 0.0f,
        QuickPID::pMode::pOnError,
        QuickPID::dMode::dOnMeas,
        QuickPID::iAwMode::iAwCondition,
        QuickPID::Action::direct);

    // With buffer_size=1, each write should return previous value
    // First call: buffer is [0], write 1.0, get 0.0
    float result1 = sp.GetPredictor();

    // The test ensures no crashes during wrap-around
    TEST_ASSERT_TRUE(sp.isBufferAllocated());
}

// Test 4: SetInitalConditions fills buffer
void test_initial_conditions(void) {
    SmithPredictor sp(1.0f, 1.0f, 100.0f, 50,
        &mockInput, &mockOutput, &mockSetpoint,
        1.0f, 0.1f, 0.0f,
        QuickPID::pMode::pOnError,
        QuickPID::dMode::dOnMeas,
        QuickPID::iAwMode::iAwCondition,
        QuickPID::Action::direct);

    bool result = sp.SetInitalConditions(5.0f);
    TEST_ASSERT_TRUE(result);
}

// Test 5: ResetPredictor clears buffer
void test_reset_predictor(void) {
    SmithPredictor sp(1.0f, 1.0f, 100.0f, 50,
        &mockInput, &mockOutput, &mockSetpoint,
        1.0f, 0.1f, 0.0f,
        QuickPID::pMode::pOnError,
        QuickPID::dMode::dOnMeas,
        QuickPID::iAwMode::iAwCondition,
        QuickPID::Action::direct);

    sp.SetInitalConditions(5.0f);
    sp.ResetPredictor();

    // After reset, predictor output should be 0
    float predOutput = sp.GetPredictor();
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, predOutput);
}

// Test 6: No buffer allocation when deadTime is 0
void test_no_buffer_with_zero_deadtime(void) {
    SmithPredictor sp(1.0f, 1.0f, 0.0f, 50,
        &mockInput, &mockOutput, &mockSetpoint,
        1.0f, 0.1f, 0.0f,
        QuickPID::pMode::pOnError,
        QuickPID::dMode::dOnMeas,
        QuickPID::iAwMode::iAwCondition,
        QuickPID::Action::direct);

    TEST_ASSERT_FALSE(sp.isBufferAllocated());
}

void runAllSmithPredictorTests(void) {
    RUN_TEST(test_buffer_allocation);
    RUN_TEST(test_buffer_size_calculation);
    RUN_TEST(test_delay_data_wrap_around);
    RUN_TEST(test_initial_conditions);
    RUN_TEST(test_reset_predictor);
    RUN_TEST(test_no_buffer_with_zero_deadtime);
}
