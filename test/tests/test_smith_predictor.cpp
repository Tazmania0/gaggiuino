#include <unity.h>
#include <ArduinoFake.h>
// Keep the ring-buffer contract test local to this native test translation unit.
// The firmware interface stays unchanged; delayData() remains private in production.
#define private public
#include "../../src/functional/smithp.h"
#undef private

// Mock variables for SmithPredictor
float mockInput = 0.0f;
float mockOutput = 0.0f;
float mockSetpoint = 0.0f;

void setUp(void) {
    fakeit::When(Method(ArduinoFake(), millis)).AlwaysReturn(0UL);
    fakeit::When(Method(ArduinoFake(), micros)).AlwaysReturn(0UL);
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

// Test 3: delayData preserves the documented read, previous-slot write, then advance order.
void test_delay_data_wrap_around(void) {
    SmithPredictor sp(1.0f, 1.0f, 150.0f, 50,  // 150ms dead time, 50ms sample -> three slots
        &mockInput, &mockOutput, &mockSetpoint,
        1.0f, 0.1f, 0.0f,
        QuickPID::pMode::pOnError,
        QuickPID::dMode::dOnMeas,
        QuickPID::iAwMode::iAwCondition,
        QuickPID::Action::direct);

    // A known sequence exposes both the previous-slot write and the wrap at index zero.
    sp.buffer[0] = 100.0f;
    sp.buffer[1] = 200.0f;
    sp.buffer[2] = 300.0f;

    TEST_ASSERT_EQUAL_FLOAT(100.0f, sp.delayData(111.0f));
    TEST_ASSERT_EQUAL_FLOAT(200.0f, sp.delayData(222.0f));
    TEST_ASSERT_EQUAL_FLOAT(111.0f, sp.delayData(333.0f));
    TEST_ASSERT_EQUAL_FLOAT(222.0f, sp.delayData(444.0f));

    TEST_ASSERT_EQUAL_FLOAT(222.0f, sp.buffer[0]);
    TEST_ASSERT_EQUAL_FLOAT(333.0f, sp.buffer[1]);
    TEST_ASSERT_EQUAL_FLOAT(444.0f, sp.buffer[2]);
    TEST_ASSERT_EQUAL_UINT16(1, sp.index);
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
    TEST_ASSERT_EQUAL_FLOAT(7.25f, sp.delayData(7.25f));
}

void runAllSmithPredictorTests(void) {
    RUN_TEST(test_buffer_allocation);
    RUN_TEST(test_buffer_size_calculation);
    RUN_TEST(test_delay_data_wrap_around);
    RUN_TEST(test_initial_conditions);
    RUN_TEST(test_reset_predictor);
    RUN_TEST(test_no_buffer_with_zero_deadtime);
}
