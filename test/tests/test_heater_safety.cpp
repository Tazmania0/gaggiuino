#include <unity.h>
#include <limits>
#include "../../src/functional/heater_safety.h"

void test_heater_pwm_endpoints() {
    TEST_ASSERT_FALSE(heaterPwmState(false, 5000, 0, 1000));
    TEST_ASSERT_FALSE(heaterPwmState(true, 0, 0, 1000));
    TEST_ASSERT_FALSE(heaterPwmState(false, 5000, 0, 0));
    TEST_ASSERT_TRUE(heaterPwmState(false, 0, 1000, 0));
    TEST_ASSERT_TRUE(heaterPwmState(true, 5000, 1000, 0));
}

void test_heater_pwm_normal_transitions() {
    TEST_ASSERT_FALSE(heaterPwmState(false, 749, 250, 750));
    TEST_ASSERT_TRUE(heaterPwmState(false, 750, 250, 750));
    TEST_ASSERT_TRUE(heaterPwmState(true, 249, 250, 750));
    TEST_ASSERT_FALSE(heaterPwmState(true, 250, 250, 750));
}

void test_temperature_rejects_nonfinite_encodings() {
    TEST_ASSERT_TRUE(validTemperatureEncoding(95.0f));
    TEST_ASSERT_FALSE(validTemperatureEncoding(std::numeric_limits<float>::quiet_NaN()));
    TEST_ASSERT_FALSE(validTemperatureEncoding(std::numeric_limits<float>::infinity()));
    TEST_ASSERT_FALSE(validTemperatureEncoding(-std::numeric_limits<float>::infinity()));
}

void test_v2_fill_requires_elevated_settled_pressure() {
    constexpr float maxRise = 0.15f;
    constexpr float maxFall = 0.01f;
    TEST_ASSERT_FALSE(boilerFillPressureSettled(2.0f, 2.0f, 2.0f, maxRise, maxFall));
    TEST_ASSERT_FALSE(boilerFillPressureSettled(2.0f, 2.2f, 2.4f, maxRise, maxFall));
    TEST_ASSERT_FALSE(boilerFillPressureSettled(2.0f, 2.001f, 2.001f, maxRise, maxFall));
    TEST_ASSERT_TRUE(boilerFillPressureSettled(2.0f, 2.39f, 2.4f, maxRise, maxFall));
}
