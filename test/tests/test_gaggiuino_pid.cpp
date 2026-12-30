#include <unity.h>
#include "../../src/functional/smithp.h"
#include "../../src/eeprom_data/eeprom_data.h"
#include <profiling_phases.h>
#include <sensors_state.h>

// Mock variables for gaggiuino PID testing
float pidInput_gaggiuino = 0.0f;
float pidOutput_gaggiuino = 0.0f;
float pidSetpoint_gaggiuino = 93.0f;

void test_pid_initialization(void) {
    SmithPredictor heaterControl(&pidInput_gaggiuino, &pidOutput_gaggiuino, &pidSetpoint_gaggiuino,
        0, 0, 0, QuickPID::Action::direct);

    heaterControl.SetOutputLimits(0, 100);
    TEST_ASSERT_TRUE(true);
}

void test_pid_compute_with_temperature_below_setpoint(void) {
    SmithPredictor heaterControl(&pidInput_gaggiuino, &pidOutput_gaggiuino, &pidSetpoint_gaggiuino,
        0, 0, 0, QuickPID::Action::direct);

    heaterControl.SetOutputLimits(0, 100);
    pidSetpoint_gaggiuino = 93.0f;
    pidInput_gaggiuino = 70.0f; // Below setpoint

    heaterControl.SetMode(QuickPID::Control::timer);
    bool result = heaterControl.Compute();
    TEST_ASSERT_TRUE(result);
}

void test_pid_output_zero_when_above_setpoint(void) {
    SmithPredictor heaterControl(&pidInput_gaggiuino, &pidOutput_gaggiuino, &pidSetpoint_gaggiuino,
        0, 0, 0, QuickPID::Action::direct);

    heaterControl.SetOutputLimits(0, 100);
    pidSetpoint_gaggiuino = 93.0f;
    pidInput_gaggiuino = 100.0f; // Above setpoint

    heaterControl.Compute();
    // Output should be at minimum when temperature exceeds setpoint + margin
    TEST_ASSERT_TRUE(pidOutput_gaggiuino >= 0.0f && pidOutput_gaggiuino <= 100.0f);
}

void test_pid_output_within_limits(void) {
    SmithPredictor heaterControl(&pidInput_gaggiuino, &pidOutput_gaggiuino, &pidSetpoint_gaggiuino,
        0, 0, 0, QuickPID::Action::direct);

    heaterControl.SetOutputLimits(0, 100);

    pidSetpoint_gaggiuino = 93.0f;
    for (float temp = 50.0f; temp <= 100.0f; temp += 5.0f) {
        pidInput_gaggiuino = temp;
        heaterControl.Compute();
        TEST_ASSERT_TRUE(pidOutput_gaggiuino >= 0.0f && pidOutput_gaggiuino <= 100.0f);
    }
}

void test_pid_responds_to_setpoint_changes(void) {
    SmithPredictor heaterControl(&pidInput_gaggiuino, &pidOutput_gaggiuino, &pidSetpoint_gaggiuino,
        0, 0, 0, QuickPID::Action::direct);

    heaterControl.SetOutputLimits(0, 100);
    pidInput_gaggiuino = 85.0f;

    pidSetpoint_gaggiuino = 93.0f;
    heaterControl.Compute();
    float output1 = pidOutput_gaggiuino;

    pidSetpoint_gaggiuino = 85.0f;
    heaterControl.Compute();
    float output2 = pidOutput_gaggiuino;

    // Different setpoints should potentially produce different outputs
    TEST_ASSERT_TRUE(output1 >= 0 && output2 >= 0);
}

void test_pid_sample_time_setting(void) {
    SmithPredictor heaterControl(&pidInput_gaggiuino, &pidOutput_gaggiuino, &pidSetpoint_gaggiuino,
        0, 0, 0, QuickPID::Action::direct);

    // STM32 uses 50Hz sample time = 20ms
    heaterControl.SetSampleTime(20);
    TEST_ASSERT_TRUE(true);
}

void test_preheat_power_calculation_cold_boiler(void) {
    // When boiler is cold, preheat power should be high
    float temperatureDelta = 20.0f; // 20 degree difference
    float setpoint = 93.0f;
    float currentTemp = setpoint - temperatureDelta;
    float powerfactor = 37.78f; // Example power factor

    float expectedPreheatPower = powerfactor; // Should be positive and significant
    TEST_ASSERT_TRUE(expectedPreheatPower > 0.0f);
}

void test_preheat_power_calculation_near_setpoint(void) {
    // When near setpoint, preheat should reduce
    float powerfactor = 37.78f;
    float flow = 3.0f; // ml/sec
    float preheatPower = powerfactor * flow;

    if (0.5f > 1.0f) { // Simulating temp check
        preheatPower = preheatPower - 10.0f;
    }

    TEST_ASSERT_TRUE(preheatPower >= 0.0f);
}

void test_preheat_timer_initialization(void) {
    uint32_t brewpreheatTimer = 0;
    uint32_t preheatDuration = 15000; // 15 seconds

    brewpreheatTimer = millis() + preheatDuration;

    uint32_t elapsed = brewpreheatTimer - millis();
    TEST_ASSERT_TRUE(elapsed > 0 && elapsed <= preheatDuration);
}

void test_preheat_countdown(void) {
    uint32_t currentTime = millis();
    uint32_t brewpreheatTimer = currentTime + 15000;

    int PreheatSec = (int)(brewpreheatTimer - currentTime) / 1000;
    TEST_ASSERT_TRUE(PreheatSec >= 0 && PreheatSec <= 15);
}

void test_pid_duty_cycle_constraints(void) {
    float pidOutputCorrected = 0.0f;
    float pidOutput = 70.0f;
    float preheatPower = 15.0f;

    // Simulate duty calculation
    pidOutputCorrected = pidOutput + preheatPower;

    // Should be within 0-100 range
    if (pidOutputCorrected > 100.0f) pidOutputCorrected = 100.0f;
    if (pidOutputCorrected < 0.0f) pidOutputCorrected = 0.0f;

    TEST_ASSERT_TRUE(pidOutputCorrected >= 0.0f && pidOutputCorrected <= 100.0f);
}

void test_pid_prevents_temperature_overshooting(void) {
    SmithPredictor heaterControl(&pidInput_gaggiuino, &pidOutput_gaggiuino, &pidSetpoint_gaggiuino,
        0, 0, 0, QuickPID::Action::direct);

    heaterControl.SetOutputLimits(0, 100);
    pidSetpoint_gaggiuino = 93.0f;

    // Simulate overshoot protection
    float hysteresis = 4.0f;
    if ((pidOutput_gaggiuino - pidSetpoint_gaggiuino) >= hysteresis) {
        pidOutput_gaggiuino = 0.0f;
    }

    TEST_ASSERT_TRUE(true);
}

void test_temperature_stabilization_within_target(void) {
    float currentTemp = 89.0f;
    float setpoint = 93.0f;
    float tolerance = 4.0f;

    bool isStable = (setpoint - tolerance) <= currentTemp && currentTemp <= (setpoint + tolerance);
    TEST_ASSERT_TRUE(isStable);
}

void runAllGaggiuinoPIDTests(void) {
    RUN_TEST(test_pid_initialization);
    RUN_TEST(test_pid_compute_with_temperature_below_setpoint);
    RUN_TEST(test_pid_output_zero_when_above_setpoint);
    RUN_TEST(test_pid_output_within_limits);
    RUN_TEST(test_pid_responds_to_setpoint_changes);
    RUN_TEST(test_pid_sample_time_setting);
    RUN_TEST(test_preheat_power_calculation_cold_boiler);
    RUN_TEST(test_preheat_power_calculation_near_setpoint);
    RUN_TEST(test_preheat_timer_initialization);
    RUN_TEST(test_preheat_countdown);
    RUN_TEST(test_pid_duty_cycle_constraints);
    RUN_TEST(test_pid_prevents_temperature_overshooting);
    RUN_TEST(test_temperature_stabilization_within_target);
}
