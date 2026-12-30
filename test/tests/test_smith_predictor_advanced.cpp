#include <unity.h>
#include "../../src/functional/smithp.h"
#include "../utils/test-utils.h"

// Mock variables
float mockInput2 = 0.0f;
float mockOutput2 = 0.0f;
float mockSetpoint2 = 0.0f;

void test_smith_predictor_compute_with_valid_inputs(void) {
    SmithPredictor sp(1.0f, 1.0f, 50.0f, 50,
        &mockInput2, &mockOutput2, &mockSetpoint2,
        1.0f, 0.1f, 0.0f,
        QuickPID::pMode::pOnError,
        QuickPID::dMode::dOnMeas,
        QuickPID::iAwMode::iAwCondition,
        QuickPID::Action::direct);

    mockInput2 = 5.0f;
    mockSetpoint2 = 10.0f;

    sp.SetMode(QuickPID::Control::timer);
    bool result = sp.Compute();
    TEST_ASSERT_TRUE(result);
}

void test_smith_predictor_get_predictor_returns_value(void) {
    SmithPredictor sp(1.0f, 1.0f, 100.0f, 50,
        &mockInput2, &mockOutput2, &mockSetpoint2,
        1.0f, 0.1f, 0.0f,
        QuickPID::pMode::pOnError,
        QuickPID::dMode::dOnMeas,
        QuickPID::iAwMode::iAwCondition,
        QuickPID::Action::direct);

    sp.SetInitalConditions(5.5f);
    float pred = sp.GetPredictor();
    TEST_ASSERT_EQUAL_FLOAT(5.5f, pred);
}

void test_smith_predictor_set_sample_time(void) {
    SmithPredictor sp(1.0f, 1.0f, 100.0f, 50,
        &mockInput2, &mockOutput2, &mockSetpoint2,
        1.0f, 0.1f, 0.0f,
        QuickPID::pMode::pOnError,
        QuickPID::dMode::dOnMeas,
        QuickPID::iAwMode::iAwCondition,
        QuickPID::Action::direct);

    // Should not crash
    sp.SetSampleTime(100);
    TEST_ASSERT_TRUE(true);
}

void test_smith_predictor_reset_clears_predictor(void) {
    SmithPredictor sp(1.0f, 1.0f, 100.0f, 50,
        &mockInput2, &mockOutput2, &mockSetpoint2,
        1.0f, 0.1f, 0.0f,
        QuickPID::pMode::pOnError,
        QuickPID::dMode::dOnMeas,
        QuickPID::iAwMode::iAwCondition,
        QuickPID::Action::direct);

    sp.SetInitalConditions(7.5f);
    sp.ResetPredictor();

    float pred = sp.GetPredictor();
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pred);
}

void test_smith_predictor_multiple_computes(void) {
    SmithPredictor sp(1.0f, 1.0f, 50.0f, 50,
        &mockInput2, &mockOutput2, &mockSetpoint2,
        0.5f, 0.05f, 0.01f,
        QuickPID::pMode::pOnError,
        QuickPID::dMode::dOnMeas,
        QuickPID::iAwMode::iAwCondition,
        QuickPID::Action::direct);

    mockInput2 = 5.0f;
    mockSetpoint2 = 10.0f;

    sp.SetMode(QuickPID::Control::timer);
    // Should be able to call Compute multiple times
    for (int i = 0; i < 10; i++) {
        bool result = sp.Compute();
        TEST_ASSERT_TRUE(result);
    }
}

void test_smith_predictor_with_s_domain_params(void) {
    SmithPredictor sp(2.0f, 0.5f, 100.0f, 50,
        &mockInput2, &mockOutput2, &mockSetpoint2,
        1.0f, 0.1f, 0.0f,
        QuickPID::pMode::pOnError,
        QuickPID::dMode::dOnMeas,
        QuickPID::iAwMode::iAwCondition,
        QuickPID::Action::direct);

    TEST_ASSERT_TRUE(sp.isBufferAllocated());
}

void test_smith_predictor_estimator_parameters_z_domain(void) {
    SmithPredictor sp(1.0f, 1.0f, 100.0f, 50,
        &mockInput2, &mockOutput2, &mockSetpoint2,
        1.0f, 0.1f, 0.0f,
        QuickPID::pMode::pOnError,
        QuickPID::dMode::dOnMeas,
        QuickPID::iAwMode::iAwCondition,
        QuickPID::Action::direct);

    // Update parameters
    sp.setEstimatorParameter(0.5f, 0.8f, 0.6f, 100.0f);
    TEST_ASSERT_TRUE(sp.isBufferAllocated());
}

void test_smith_predictor_estimator_parameters_s_domain(void) {
    SmithPredictor sp(1.0f, 1.0f, 100.0f, 50,
        &mockInput2, &mockOutput2, &mockSetpoint2,
        1.0f, 0.1f, 0.0f,
        QuickPID::pMode::pOnError,
        QuickPID::dMode::dOnMeas,
        QuickPID::iAwMode::iAwCondition,
        QuickPID::Action::direct);

    // Update parameters
    sp.setEstimatorParameter(1.5f, 0.8f, 100.0f);
    TEST_ASSERT_TRUE(sp.isBufferAllocated());
}

void test_smith_predictor_large_deadtime(void) {
    SmithPredictor sp(1.0f, 1.0f, 500.0f, 50,
        &mockInput2, &mockOutput2, &mockSetpoint2,
        1.0f, 0.1f, 0.0f,
        QuickPID::pMode::pOnError,
        QuickPID::dMode::dOnMeas,
        QuickPID::iAwMode::iAwCondition,
        QuickPID::Action::direct);

    TEST_ASSERT_TRUE(sp.isBufferAllocated());
    sp.SetMode(QuickPID::Control::timer);
    TEST_ASSERT_TRUE(sp.Compute());
}

void runAllSmithPredictorAdvancedTests(void) {
    RUN_TEST(test_smith_predictor_compute_with_valid_inputs);
    RUN_TEST(test_smith_predictor_get_predictor_returns_value);
    RUN_TEST(test_smith_predictor_set_sample_time);
    RUN_TEST(test_smith_predictor_reset_clears_predictor);
    RUN_TEST(test_smith_predictor_multiple_computes);
    RUN_TEST(test_smith_predictor_with_s_domain_params);
    RUN_TEST(test_smith_predictor_estimator_parameters_z_domain);
    RUN_TEST(test_smith_predictor_estimator_parameters_s_domain);
    RUN_TEST(test_smith_predictor_large_deadtime);
}
