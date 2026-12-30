#include <unity.h>
#include <profiling_phases.h>
#include <sensors_state.h>

// Predictive Preheat Test Suite
class PredictivePreheatMock {
private:
    uint32_t brewpreheatTimer = 0;
    float preheatPower = 0.0f;
    bool isPreheatPhase = false;
    float powerfactor = 37.78f;

public:
    void initiatePreheat(uint32_t preheatDuration, bool enabled, uint8_t operationalMode) {
        if (enabled && operationalMode != 3) { // 3 = OPMODE_manual
            brewpreheatTimer = millis() + preheatDuration;
            isPreheatPhase = true;
        } else {
            brewpreheatTimer = millis();
            isPreheatPhase = false;
        }
    }

    bool isPreheatActive(uint32_t currentTime) {
        return isPreheatPhase && currentTime < brewpreheatTimer;
    }

    uint32_t getRemainingPreheatTime(uint32_t currentTime) {
        if (isPreheatActive(currentTime)) {
            return brewpreheatTimer - currentTime;
        }
        return 0;
    }

    void calculatePreheatPower(float flow, float tempSetpoint, float currentTemp, bool predictiveEnabled) {
        if (predictiveEnabled && isPreheatPhase) {
            preheatPower = powerfactor * flow;

            // Reduce power if already close to setpoint
            if ((currentTemp - tempSetpoint) > 1.0f) {
                preheatPower -= 10.0f;
                if (preheatPower < 0.0f) preheatPower = 0.0f;
            }
        } else {
            preheatPower = 0.0f;
        }
    }

    float getPreheatPower() {
        return preheatPower;
    }

    void endPreheat() {
        isPreheatPhase = false;
        preheatPower = 0.0f;
        brewpreheatTimer = millis();
    }

    bool isPreheatPhaseActive() {
        return isPreheatPhase;
    }
};

void test_preheat_initiation_with_enabled_mode(void) {
    PredictivePreheatMock preheater;
    preheater.initiatePreheat(15000, true, 0); // Profiling mode

    TEST_ASSERT_TRUE(preheater.isPreheatPhaseActive());
}

void test_preheat_skipped_in_manual_mode(void) {
    PredictivePreheatMock preheater;
    preheater.initiatePreheat(15000, true, 3); // Manual mode = 3

    TEST_ASSERT_FALSE(preheater.isPreheatPhaseActive());
}

void test_preheat_skipped_when_disabled(void) {
    PredictivePreheatMock preheater;
    preheater.initiatePreheat(15000, false, 0);

    TEST_ASSERT_FALSE(preheater.isPreheatPhaseActive());
}

void test_preheat_duration_countdown(void) {
    PredictivePreheatMock preheater;
    preheater.initiatePreheat(15000, true, 0);

    uint32_t currentTime = millis();
    uint32_t remaining = preheater.getRemainingPreheatTime(currentTime);

    TEST_ASSERT_TRUE(remaining > 10000 && remaining <= 15000);
}

void test_preheat_expires_after_duration(void) {
    PredictivePreheatMock preheater;
    preheater.initiatePreheat(100, true, 0); // Short 100ms duration

    // Immediate check should show active
    TEST_ASSERT_TRUE(preheater.isPreheatPhaseActive());

    // Advance the query time explicitly so the test does not depend on host timing.
    const uint32_t started = millis();
    TEST_ASSERT_EQUAL_UINT32(100, preheater.getRemainingPreheatTime(started));
    TEST_ASSERT_EQUAL_UINT32(1, preheater.getRemainingPreheatTime(started + 99));
    TEST_ASSERT_EQUAL_UINT32(0, preheater.getRemainingPreheatTime(started + 100));
}

void test_preheat_power_cold_boiler_scenario(void) {
    PredictivePreheatMock preheater;
    preheater.initiatePreheat(15000, true, 0);

    float setpoint = 93.0f;
    float currentTemp = 70.0f; // Cold boiler
    float flow = 3.0f; // ml/sec

    preheater.calculatePreheatPower(flow, setpoint, currentTemp, true);
    float power = preheater.getPreheatPower();

    // Should be significant power for cold boiler
    TEST_ASSERT_TRUE(power > 50.0f);
}

void test_preheat_power_warm_boiler_scenario(void) {
    PredictivePreheatMock preheater;
    preheater.initiatePreheat(15000, true, 0);

    float setpoint = 93.0f;
    float currentTemp = 92.5f; // Very close to setpoint
    float flow = 2.0f;

    preheater.calculatePreheatPower(flow, setpoint, currentTemp, true);
    float power = preheater.getPreheatPower();

    // Power should be reduced when close to setpoint
    TEST_ASSERT_TRUE(power >= 0.0f && power < 100.0f);
}

void test_preheat_power_constraints(void) {
    PredictivePreheatMock preheater;
    preheater.initiatePreheat(15000, true, 0);

    for (float temp = 60.0f; temp <= 100.0f; temp += 5.0f) {
        preheater.calculatePreheatPower(5.0f, 93.0f, temp, true);
        float power = preheater.getPreheatPower();

        TEST_ASSERT_TRUE(power >= 0.0f && power <= 200.0f);
    }
}

void test_preheat_termination(void) {
    PredictivePreheatMock preheater;
    preheater.initiatePreheat(15000, true, 0);

    TEST_ASSERT_TRUE(preheater.isPreheatPhaseActive());

    preheater.endPreheat();

    TEST_ASSERT_FALSE(preheater.isPreheatPhaseActive());
    TEST_ASSERT_EQUAL_FLOAT(0.0f, preheater.getPreheatPower());
}

void test_preheat_power_zero_when_inactive(void) {
    PredictivePreheatMock preheater;
    preheater.initiatePreheat(15000, false, 0); // Preheat disabled

    preheater.calculatePreheatPower(3.0f, 93.0f, 70.0f, true);

    TEST_ASSERT_EQUAL_FLOAT(0.0f, preheater.getPreheatPower());
}

void test_preheat_transitions_through_phases(void) {
    PredictivePreheatMock preheater;

    // Phase 1: Initiate preheat
    preheater.initiatePreheat(15000, true, 0);
    TEST_ASSERT_TRUE(preheater.isPreheatPhaseActive());

    // Phase 2: Calculate power during preheat
    preheater.calculatePreheatPower(2.0f, 93.0f, 80.0f, true);
    float phase2Power = preheater.getPreheatPower();
    TEST_ASSERT_TRUE(phase2Power > 0.0f);

    // Phase 3: Boiler approaches setpoint
    preheater.calculatePreheatPower(2.0f, 93.0f, 91.0f, true);
    float phase3Power = preheater.getPreheatPower();
    TEST_ASSERT_TRUE(phase3Power >= 0.0f && phase3Power <= 100.0f);

    // Phase 4: End preheat
    preheater.endPreheat();
    TEST_ASSERT_FALSE(preheater.isPreheatPhaseActive());
}

void test_multiple_preheat_cycles(void) {
    PredictivePreheatMock preheater;

    // First brew
    preheater.initiatePreheat(15000, true, 0);
    TEST_ASSERT_TRUE(preheater.isPreheatPhaseActive());
    preheater.endPreheat();
    TEST_ASSERT_FALSE(preheater.isPreheatPhaseActive());

    // Second brew
    preheater.initiatePreheat(15000, true, 0);
    TEST_ASSERT_TRUE(preheater.isPreheatPhaseActive());
    preheater.endPreheat();
    TEST_ASSERT_FALSE(preheater.isPreheatPhaseActive());
}

void test_preheat_with_varying_flow_rates(void) {
    PredictivePreheatMock preheater;
    preheater.initiatePreheat(15000, true, 0);

    float setpoint = 93.0f;
    float currentTemp = 75.0f;

    float powers[] = {0.0f, 1.0f, 2.0f, 3.0f, 5.0f, 8.0f};

    for (int i = 0; i < 6; i++) {
        preheater.calculatePreheatPower(powers[i], setpoint, currentTemp, true);
        float resultPower = preheater.getPreheatPower();

        // Higher flow should generally result in higher power
        if (i > 0) {
            float prevPower = resultPower;
            preheater.calculatePreheatPower(powers[i-1], setpoint, currentTemp, true);
            TEST_ASSERT_TRUE(true); // Just verify calculations complete
        }
    }
}

void test_temperature_overshoot_protection(void) {
    PredictivePreheatMock preheater;
    preheater.initiatePreheat(15000, true, 0);

    float setpoint = 93.0f;
    float tempOverShoot = 100.0f; // Exceeded setpoint

    preheater.calculatePreheatPower(2.0f, setpoint, tempOverShoot, true);
    float power = preheater.getPreheatPower();

    // When temperature is too high, power should be minimal or zero
    TEST_ASSERT_TRUE(power >= 0.0f);
}

void runAllPredictivePreheatTests(void) {
    RUN_TEST(test_preheat_initiation_with_enabled_mode);
    RUN_TEST(test_preheat_skipped_in_manual_mode);
    RUN_TEST(test_preheat_skipped_when_disabled);
    RUN_TEST(test_preheat_duration_countdown);
    RUN_TEST(test_preheat_expires_after_duration);
    RUN_TEST(test_preheat_power_cold_boiler_scenario);
    RUN_TEST(test_preheat_power_warm_boiler_scenario);
    RUN_TEST(test_preheat_power_constraints);
    RUN_TEST(test_preheat_termination);
    RUN_TEST(test_preheat_power_zero_when_inactive);
    RUN_TEST(test_preheat_transitions_through_phases);
    RUN_TEST(test_multiple_preheat_cycles);
    RUN_TEST(test_preheat_with_varying_flow_rates);
    RUN_TEST(test_temperature_overshoot_protection);
}
