#include <unity.h>
#include <cmath>
#include <profiling_phases.h>
#include <sensors_state.h>
#include <gaggia_v2_pressure_rise.h>
#include <gaggia_v2_valve.h>

constexpr float gaggiaV2CrossSectionalArea = 0.0026f;
constexpr float gaggiaV2DynamicViscosity = 0.0002964f;
constexpr float gaggiaV2TruePuckResistanceMin = -0.030f;
constexpr float gaggiaV2TruePuckResistanceMax = -0.012f;
constexpr uint8_t gaggiaV2ResistanceStableSamples = 6u;
constexpr float gaggiaV2MechanicalValvePressure = 4.5f;

enum GaggiaV2FlowStart {
    GaggiaV2NoFlow = 0,
    GaggiaV2Normal = 1,
    GaggiaV2WaterInShot = 3,
    GaggiaV2Forced = 6
};

struct GaggiaV2PredictiveSample {
    float smoothedPressure = 0.0f;
    float smoothedPumpFlow = 0.0f;
    float pressureChangeSpeed = 0.0f;
    float waterPumped = 0.0f;
};

class GaggiaV2PredictiveHarness {
private:
    bool outputFlowStarted = false;
    bool predictiveWeightStarted = false;
    bool isForceStarted = false;
    bool initialFillupFinished = false;
    float waterPumpedOffset = 0.0f;
    uint8_t resistanceStableSamples = 0u;

public:
    float valvePressure = 0.0f;
    float puckPressure = 0.0f;
    float waterPumpedInShot = 0.0f;
    float flowStartWaterPumped = 0.0f;
    float puckResistance = 0.0f;
    float truePuckResistance = 0.0f;
    GaggiaV2FlowStart flowstartCondition = GaggiaV2NoFlow;

    static float valvePressureCurve(float flow) {
        return gaggiaV2ValvePressure(flow);
    }

    static float calculateTruePuckResistance(float flow, float pressureDrop) {
        return -(gaggiaV2DynamicViscosity * flow) / (gaggiaV2CrossSectionalArea * pressureDrop);
    }

    bool isOutputFlow() {
        return predictiveWeightStarted;
    }

    bool hasPhysicalOutputFlow() {
        return outputFlowStarted;
    }

    void setIsForceStarted(bool value) {
        isForceStarted = value;
    }

    void update(const GaggiaV2PredictiveSample& sample, float shotDose, bool advancedTransitionWouldReturn = false) {
        if (isForceStarted || sample.waterPumped >= 65.0f) {
            const float waterPumpedIntoGroup = fmaxf(sample.waterPumped - waterPumpedOffset, 0.0f);
            if (!outputFlowStarted) {
                flowstartCondition = GaggiaV2Forced;
                flowStartWaterPumped = waterPumpedIntoGroup;
            }
            if (!predictiveWeightStarted) waterPumpedInShot = waterPumpedIntoGroup;
            outputFlowStarted = true;
            predictiveWeightStarted = true;
            return;
        }

        if (outputFlowStarted) {
            const float waterPumpedIntoGroup = fmaxf(sample.waterPumped - waterPumpedOffset, 0.0f);
            if (!predictiveWeightStarted) waterPumpedInShot = waterPumpedIntoGroup;
            if (waterPumpedIntoGroup > shotDose + 5.0f) predictiveWeightStarted = true;
            return;
        }

        if ((sample.smoothedPressure < 4.8f) && !initialFillupFinished) {
            waterPumpedOffset = sample.waterPumped;
        } else {
            initialFillupFinished = true;
        }

        valvePressure = valvePressureCurve(sample.smoothedPumpFlow);
        const bool valveOpen = sample.smoothedPressure > (valvePressure + 0.1f);
        const bool mechanicalValveOpen = sample.smoothedPressure > (gaggiaV2MechanicalValvePressure + 0.1f);
        puckPressure = fmaxf(sample.smoothedPressure - valvePressure, 0.0f);
        waterPumpedInShot = fmaxf(sample.waterPumped - waterPumpedOffset, 0.0f);
        const float volumeFlowStart = shotDose + 7.0f;
        const float resistanceStartVolume = fmaxf(shotDose * 0.5f, 5.0f);

        const bool validHydraulicSample = valveOpen
                                       && sample.smoothedPumpFlow > 0.5f
                                       && waterPumpedInShot >= 5.0f
                                       && fabsf(sample.pressureChangeSpeed) <= 5.0f;

        if (validHydraulicSample) {
            puckResistance = 1000.0f * puckPressure / sample.smoothedPumpFlow;
            truePuckResistance = calculateTruePuckResistance(sample.smoothedPumpFlow, fmaxf(puckPressure * 10.0f, 1.0f));
        } else {
            puckResistance = 0.0f;
            truePuckResistance = 0.0f;
        }

        const bool resistanceStartEligible = validHydraulicSample
                                         && waterPumpedInShot >= resistanceStartVolume
                                         && puckResistance >= 450.0f;
        const bool trueResistanceInWindow = truePuckResistance >= gaggiaV2TruePuckResistanceMin &&
                                            truePuckResistance <= gaggiaV2TruePuckResistanceMax;
        if (!resistanceStartEligible || !trueResistanceInWindow) resistanceStableSamples = 0u;

        if (mechanicalValveOpen && waterPumpedInShot > volumeFlowStart) {
            flowstartCondition = GaggiaV2WaterInShot;
            flowStartWaterPumped = waterPumpedInShot;
            outputFlowStarted = true;
            predictiveWeightStarted = true;
            return;
        }

        // Models the pressure-target/soak early return. The production fallback must run
        // before this phase-specific gate so advanced transitions cannot delay status 3.
        if (advancedTransitionWouldReturn) return;

        if (!valveOpen) return;

        if (!resistanceStartEligible) return;
        if (!trueResistanceInWindow) return;
        if (++resistanceStableSamples < gaggiaV2ResistanceStableSamples) return;

        flowstartCondition = GaggiaV2Normal;
        flowStartWaterPumped = waterPumpedInShot;
        outputFlowStarted = true;
        // Status 1 has observed the fill-to-extraction transition. The volume fallback
        // is only for cases where this hydraulic observation never becomes valid.
        predictiveWeightStarted = true;
    }

    void advancePredictedFlow(float volume) {
        if (predictiveWeightStarted) waterPumpedInShot += volume;
    }
};

// Mock PredictiveWeight class for testing (simplified version)
class PredictiveWeightMock {
private:
    bool outputFlowStarted = false;
    float puckResistance = 0.0f;
    float truePuckResistance = 0.0f;
    float pressureDrop = 0.0f;
    bool preinfusionFinished = false;
    
public:
    PredictiveWeightMock() {}
    
    bool isOutputFlow() {
        return outputFlowStarted;
    }
    
    void setOutputFlow(bool started) {
        outputFlowStarted = started;
    }
    
    inline float calculatePuckResistance(float waterFlowRate, float crossSectionalArea, 
                                         float dynamicViscosity, float pressureDrop) {
        if (pressureDrop == 0.0f) return 0.0f;
        float resistance = -(dynamicViscosity * waterFlowRate) / (crossSectionalArea * pressureDrop);
        return resistance;
    }
    
    void setPuckResistance(float resistance) {
        puckResistance = resistance;
    }
    
    float getPuckResistance() {
        return puckResistance;
    }
    
    void setPressureDrop(float drop) {
        pressureDrop = drop;
    }
    
    float getPressureDrop() {
        return pressureDrop;
    }
    
    void setPreinfusionFinished(bool finished) {
        preinfusionFinished = finished;
    }
    
    bool isPreinfusionFinished() {
        return preinfusionFinished;
    }
};

void test_predictive_weight_output_flow_detection(void) {
    PredictiveWeightMock pw;
    TEST_ASSERT_FALSE(pw.isOutputFlow());
    
    pw.setOutputFlow(true);
    TEST_ASSERT_TRUE(pw.isOutputFlow());
}

void test_predictive_weight_puck_resistance_calculation(void) {
    PredictiveWeightMock pw;
    
    float crossSectionalArea = 0.0026f;  // avg puck cross-sectional area
    float dynamicViscosity = 0.0002964f; // avg water dynamic viscosity at 90-95 celsius
    
    // Test case: flow = 3 ml/sec, pressure drop = 2 bar
    float resistance = pw.calculatePuckResistance(3.0f, crossSectionalArea, dynamicViscosity, 2.0f);
    
    // Resistance should be positive and non-zero for normal conditions
    TEST_ASSERT_TRUE(resistance < 0.0f);
}

void test_predictive_weight_puck_resistance_zero_pressure(void) {
    PredictiveWeightMock pw;
    
    float crossSectionalArea = 0.0026f;
    float dynamicViscosity = 0.0002964f;
    
    // Test case: zero pressure drop should return zero
    float resistance = pw.calculatePuckResistance(3.0f, crossSectionalArea, dynamicViscosity, 0.0f);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, resistance);
}

void test_predictive_weight_puck_resistance_zero_flow(void) {
    PredictiveWeightMock pw;
    
    float crossSectionalArea = 0.0026f;
    float dynamicViscosity = 0.0002964f;
    
    // Test case: zero flow should give zero resistance
    float resistance = pw.calculatePuckResistance(0.0f, crossSectionalArea, dynamicViscosity, 2.0f);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, resistance);
}

void test_predictive_weight_stores_puck_resistance(void) {
    PredictiveWeightMock pw;
    
    float testResistance = 5.5f;
    pw.setPuckResistance(testResistance);
    
    TEST_ASSERT_EQUAL_FLOAT(testResistance, pw.getPuckResistance());
}

void test_predictive_weight_preinfusion_finished_tracking(void) {
    PredictiveWeightMock pw;
    
    TEST_ASSERT_FALSE(pw.isPreinfusionFinished());
    
    pw.setPreinfusionFinished(true);
    TEST_ASSERT_TRUE(pw.isPreinfusionFinished());
}

void test_predictive_weight_pressure_drop_tracking(void) {
    PredictiveWeightMock pw;
    
    pw.setPressureDrop(0.0f);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pw.getPressureDrop());
    
    pw.setPressureDrop(1.5f);
    TEST_ASSERT_EQUAL_FLOAT(1.5f, pw.getPressureDrop());
}

void test_predictive_weight_multiple_resistance_calculations(void) {
    PredictiveWeightMock pw;
    
    float crossSectionalArea = 0.0026f;
    float dynamicViscosity = 0.0002964f;
    
    // Multiple flow rates should give different resistances
    float res1 = pw.calculatePuckResistance(2.0f, crossSectionalArea, dynamicViscosity, 2.0f);
    float res2 = pw.calculatePuckResistance(4.0f, crossSectionalArea, dynamicViscosity, 2.0f);
    
    // Different flows should give different resistance values
    TEST_ASSERT_TRUE(res1 != res2);
}

void test_predictive_weight_high_flow_scenario(void) {
    PredictiveWeightMock pw;
    
    float crossSectionalArea = 0.0026f;
    float dynamicViscosity = 0.0002964f;
    
    // High flow, high pressure scenario
    float resistance = pw.calculatePuckResistance(8.0f, crossSectionalArea, dynamicViscosity, 5.0f);
    
    // Should produce a valid resistance value
    TEST_ASSERT_FALSE(isnan(resistance));
    TEST_ASSERT_FALSE(isinf(resistance));
}

void test_predictive_weight_state_transitions(void) {
    PredictiveWeightMock pw;
    
    // Test state machine transitions
    TEST_ASSERT_FALSE(pw.isOutputFlow());
    TEST_ASSERT_FALSE(pw.isPreinfusionFinished());
    
    pw.setOutputFlow(true);
    pw.setPreinfusionFinished(true);
    
    TEST_ASSERT_TRUE(pw.isOutputFlow());
    TEST_ASSERT_TRUE(pw.isPreinfusionFinished());
    
    // Transition back
    pw.setOutputFlow(false);
    pw.setPreinfusionFinished(false);
    
    TEST_ASSERT_FALSE(pw.isOutputFlow());
    TEST_ASSERT_FALSE(pw.isPreinfusionFinished());
}

void test_gaggia_v2_predictive_weight_stays_off_below_valve_pressure(void) {
    GaggiaV2PredictiveHarness pw;

    pw.update(GaggiaV2PredictiveSample{4.6f, 1.0f, 0.0f, 12.0f}, 18.0f);

    TEST_ASSERT_FALSE(pw.isOutputFlow());
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pw.puckResistance);
    TEST_ASSERT_EQUAL(GaggiaV2NoFlow, pw.flowstartCondition);
}

void test_gaggia_v2_predictive_weight_rejects_invalid_low_flow_sample(void) {
    GaggiaV2PredictiveHarness pw;

    pw.update(GaggiaV2PredictiveSample{8.0f, 0.2f, 0.0f, 10.0f}, 18.0f);

    TEST_ASSERT_FALSE(pw.isOutputFlow());
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pw.puckResistance);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pw.truePuckResistance);
}

void test_gaggia_v2_predictive_weight_starts_on_true_resistance_window(void) {
    GaggiaV2PredictiveHarness pw;

    // At 2 ml/s the baseline is 6.2 bar. R425 is inside the true window,
    // but even six stable samples must not qualify below the R450 floor.
    for (uint8_t i = 0; i < gaggiaV2ResistanceStableSamples; ++i) {
        pw.update(GaggiaV2PredictiveSample{7.05f, 2.0f, 0.0f, 6.1f}, 7.0f);
    }
    TEST_ASSERT_FALSE(pw.hasPhysicalOutputFlow());

    // A 7.2 bar sample leaves 1.0 bar across the puck: R500, above the
    // new floor but below the old R600 floor, and inside the true window.
    for (uint8_t i = 0; i < gaggiaV2ResistanceStableSamples; ++i) {
        pw.update(GaggiaV2PredictiveSample{7.2f, 2.0f, 0.0f, 6.1f}, 7.0f);
    }

    TEST_ASSERT_TRUE(pw.hasPhysicalOutputFlow());
    TEST_ASSERT_TRUE(pw.isOutputFlow());
    TEST_ASSERT_EQUAL(GaggiaV2Normal, pw.flowstartCondition);
    TEST_ASSERT_EQUAL_FLOAT_ACCURACY(6.1f, pw.flowStartWaterPumped, 0.001f);
    TEST_ASSERT_TRUE(pw.truePuckResistance >= gaggiaV2TruePuckResistanceMin);
    TEST_ASSERT_TRUE(pw.truePuckResistance <= gaggiaV2TruePuckResistanceMax);

    // Filling reached 6 ml when status 1 was observed. The following 36 ml are the
    // extraction volume, so the diagnostic total is about 42 ml rather than dose + 5 + 36.
    pw.advancePredictedFlow(36.0f);
    TEST_ASSERT_EQUAL_FLOAT_ACCURACY(42.1f, pw.waterPumpedInShot, 0.001f);
}

void test_gaggia_v2_predictive_weight_starts_at_resistance_transition_after_boiler_fill(void) {
    GaggiaV2PredictiveHarness pw;

    pw.update(GaggiaV2PredictiveSample{4.7f, 1.0f, 0.0f, 4.0f}, 18.0f);
    pw.update(GaggiaV2PredictiveSample{7.5f, 2.0f, 0.0f, 13.0f}, 18.0f);

    TEST_ASSERT_FALSE(pw.isOutputFlow());
    TEST_ASSERT_EQUAL_FLOAT_ACCURACY(9.0f, pw.waterPumpedInShot, 0.001f);
    TEST_ASSERT_EQUAL(GaggiaV2NoFlow, pw.flowstartCondition);

    for (uint8_t i = 0; i < gaggiaV2ResistanceStableSamples; ++i) {
        pw.update(GaggiaV2PredictiveSample{7.5f, 2.0f, 0.0f, 13.1f}, 18.0f);
    }

    TEST_ASSERT_TRUE(pw.hasPhysicalOutputFlow());
    TEST_ASSERT_TRUE(pw.isOutputFlow());
    TEST_ASSERT_EQUAL(GaggiaV2Normal, pw.flowstartCondition);
    TEST_ASSERT_EQUAL_FLOAT_ACCURACY(9.1f, pw.flowStartWaterPumped, 0.001f);
}

void test_gaggia_v2_predictive_weight_rejects_tightened_resistance_window_edge(void) {
    GaggiaV2PredictiveHarness pw;

    // With the 6.2 bar baseline, 8.3 bar at 2 ml/s gives R1050 and true
    // resistance about -0.01086, outside the retained -0.030..-0.012 window.
    for (uint8_t i = 0; i < gaggiaV2ResistanceStableSamples; ++i) {
        pw.update(GaggiaV2PredictiveSample{8.3f, 2.0f, 0.0f, 6.1f}, 7.0f);
    }

    TEST_ASSERT_FALSE(pw.isOutputFlow());
    TEST_ASSERT_TRUE(pw.truePuckResistance > gaggiaV2TruePuckResistanceMax);
    TEST_ASSERT_TRUE(pw.truePuckResistance <= -0.010f);
}

void test_gaggia_v2_predictive_weight_waits_when_resistance_outside_window(void) {
    GaggiaV2PredictiveHarness pw;

    pw.update(GaggiaV2PredictiveSample{12.0f, 1.0f, 0.0f, 10.0f}, 18.0f);

    TEST_ASSERT_FALSE(pw.isOutputFlow());
    TEST_ASSERT_EQUAL(GaggiaV2NoFlow, pw.flowstartCondition);
    TEST_ASSERT_TRUE(pw.truePuckResistance > -0.005f);
}

void test_gaggia_v2_predictive_weight_starts_on_water_volume_fallback(void) {
    GaggiaV2PredictiveHarness pw;

    pw.update(GaggiaV2PredictiveSample{8.0f, 1.0f, 8.0f, 26.0f}, 18.0f);

    TEST_ASSERT_TRUE(pw.isOutputFlow());
    TEST_ASSERT_EQUAL(GaggiaV2WaterInShot, pw.flowstartCondition);
}

void test_gaggia_v2_advanced_transition_reports_post_mushroom_volume(void) {
    GaggiaV2PredictiveHarness pw;

    // Boiler fill consumes eight ml. Even if an advanced transition would otherwise return
    // while waiting for its pressure target, condition 3 must see the accumulated group water.
    pw.update(GaggiaV2PredictiveSample{4.7f, 2.0f, 0.0f, 8.0f}, 11.0f, true);
    // At 4 ml/s the empty-group curve predicts 6.5 bar, above the measured 6 bar.
    // Condition 3 must still use the configured mechanical opening threshold.
    pw.update(GaggiaV2PredictiveSample{6.0f, 4.0f, 8.0f, 26.1f}, 11.0f, true);

    TEST_ASSERT_TRUE(pw.isOutputFlow());
    TEST_ASSERT_EQUAL(GaggiaV2WaterInShot, pw.flowstartCondition);
    TEST_ASSERT_EQUAL_FLOAT_ACCURACY(18.1f, pw.flowStartWaterPumped, 0.001f);
    TEST_ASSERT_EQUAL_FLOAT_ACCURACY(18.1f, pw.waterPumpedInShot, 0.001f);
    TEST_ASSERT_TRUE(pw.valvePressure > 6.0f);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pw.truePuckResistance);

    pw.advancePredictedFlow(36.0f);
    TEST_ASSERT_EQUAL_FLOAT_ACCURACY(54.1f, pw.waterPumpedInShot, 0.001f);
}

void test_gaggia_v2_volume_fallback_stays_off_below_mechanical_valve(void) {
    GaggiaV2PredictiveHarness pw;

    pw.update(GaggiaV2PredictiveSample{4.7f, 2.0f, 0.0f, 8.0f}, 11.0f);
    pw.update(GaggiaV2PredictiveSample{5.0f, 2.0f, 0.0f, 8.1f}, 11.0f);
    pw.update(GaggiaV2PredictiveSample{4.5f, 2.0f, 0.0f, 30.0f}, 11.0f);

    TEST_ASSERT_FALSE(pw.isOutputFlow());
    TEST_ASSERT_EQUAL(GaggiaV2NoFlow, pw.flowstartCondition);
}

void test_gaggia_v2_forced_starts_report_post_mushroom_volume(void) {
    GaggiaV2PredictiveHarness forced;
    forced.update(GaggiaV2PredictiveSample{4.7f, 1.0f, 0.0f, 8.0f}, 11.0f);
    forced.setIsForceStarted(true);
    forced.update(GaggiaV2PredictiveSample{7.0f, 2.0f, 0.0f, 20.0f}, 11.0f);

    TEST_ASSERT_TRUE(forced.isOutputFlow());
    TEST_ASSERT_EQUAL(GaggiaV2Forced, forced.flowstartCondition);
    TEST_ASSERT_EQUAL_FLOAT_ACCURACY(12.0f, forced.flowStartWaterPumped, 0.001f);
    TEST_ASSERT_EQUAL_FLOAT_ACCURACY(12.0f, forced.waterPumpedInShot, 0.001f);

    GaggiaV2PredictiveHarness volumeEscape;
    volumeEscape.update(GaggiaV2PredictiveSample{4.7f, 1.0f, 0.0f, 8.0f}, 11.0f);
    volumeEscape.update(GaggiaV2PredictiveSample{7.0f, 2.0f, 0.0f, 65.0f}, 11.0f);

    TEST_ASSERT_TRUE(volumeEscape.isOutputFlow());
    TEST_ASSERT_EQUAL(GaggiaV2Forced, volumeEscape.flowstartCondition);
    TEST_ASSERT_EQUAL_FLOAT_ACCURACY(57.0f, volumeEscape.flowStartWaterPumped, 0.001f);
    TEST_ASSERT_EQUAL_FLOAT_ACCURACY(57.0f, volumeEscape.waterPumpedInShot, 0.001f);
}

void test_gaggia_v2_predictive_weight_tracks_compact_extra_puck_values(void) {
    GaggiaV2PredictiveHarness pw;

    for (uint8_t i = 0; i < gaggiaV2ResistanceStableSamples; ++i) {
        pw.update(GaggiaV2PredictiveSample{7.5f, 2.0f, 0.0f, 9.1f}, 18.0f);
    }

    TEST_ASSERT_EQUAL_FLOAT_ACCURACY(6.2f, pw.valvePressure, 0.001f);
    TEST_ASSERT_EQUAL_FLOAT_ACCURACY(1.3f, pw.puckPressure, 0.001f);
    TEST_ASSERT_EQUAL_FLOAT_ACCURACY(9.1f, pw.waterPumpedInShot, 0.001f);
    pw.update(GaggiaV2PredictiveSample{7.5f, 2.0f, 0.0f, 14.1f}, 18.0f);
    TEST_ASSERT_EQUAL_FLOAT_ACCURACY(14.1f, pw.waterPumpedInShot, 0.001f);
    TEST_ASSERT_TRUE((int)roundf(fabsf(pw.truePuckResistance) * 1000.0f) >= 10);
    TEST_ASSERT_TRUE((int)roundf(fabsf(pw.truePuckResistance) * 1000.0f) <= 30);
}

void test_gaggia_v2_pressure_rise_starts_after_six_intervals(void) {
    GaggiaV2PressureRise detector;
    const float flow = 1.6f;
    const float valveDrop = gaggiaV2ValvePressure(flow);
    for (int i = 0; i < 6; ++i) {
        TEST_ASSERT_FALSE(detector.update(true, 6.4f + 0.03f * i, flow, valveDrop));
    }
    TEST_ASSERT_TRUE(detector.update(true, 6.58f, flow, valveDrop));
}

void test_gaggia_v2_pressure_rise_rejects_flow_changes(void) {
    GaggiaV2PressureRise detector;
    for (int i = 0; i < 8; ++i) {
        const float flow = 1.0f + 0.1f * i;
        const float valveDrop = gaggiaV2ValvePressure(flow);
        TEST_ASSERT_FALSE(detector.update(true, valveDrop + 0.5f * flow, flow, valveDrop));
    }
    detector.reset();
    for (int i = 0; i < 8; ++i) {
        const float flow = 2.0f - 0.1f * i;
        TEST_ASSERT_FALSE(detector.update(true, 7.0f, flow, gaggiaV2ValvePressure(flow)));
    }
}

void test_gaggia_v2_pressure_rise_requires_uninterrupted_samples(void) {
    GaggiaV2PressureRise detector;
    const float flow = 2.0f;
    const float valveDrop = gaggiaV2ValvePressure(flow);
    TEST_ASSERT_FALSE(detector.update(true, 6.5f, flow, valveDrop));
    TEST_ASSERT_FALSE(detector.update(true, 6.7f, flow, valveDrop));
    TEST_ASSERT_FALSE(detector.update(true, 6.7f, flow, valveDrop));
    for (int i = 1; i <= 5; ++i) {
        TEST_ASSERT_FALSE(detector.update(true, 6.7f + 0.03f * i, flow, valveDrop));
    }
    TEST_ASSERT_FALSE(detector.update(false, 6.88f, flow, valveDrop));
    TEST_ASSERT_FALSE(detector.update(true, 6.91f, flow, valveDrop));
}

void runAllPredictiveWeightTests(void) {
    RUN_TEST(test_gaggia_v2_pressure_rise_starts_after_six_intervals);
    RUN_TEST(test_gaggia_v2_pressure_rise_rejects_flow_changes);
    RUN_TEST(test_gaggia_v2_pressure_rise_requires_uninterrupted_samples);
    RUN_TEST(test_predictive_weight_output_flow_detection);
    RUN_TEST(test_predictive_weight_puck_resistance_calculation);
    RUN_TEST(test_predictive_weight_puck_resistance_zero_pressure);
    RUN_TEST(test_predictive_weight_puck_resistance_zero_flow);
    RUN_TEST(test_predictive_weight_stores_puck_resistance);
    RUN_TEST(test_predictive_weight_preinfusion_finished_tracking);
    RUN_TEST(test_predictive_weight_pressure_drop_tracking);
    RUN_TEST(test_predictive_weight_multiple_resistance_calculations);
    RUN_TEST(test_predictive_weight_high_flow_scenario);
    RUN_TEST(test_predictive_weight_state_transitions);
    RUN_TEST(test_gaggia_v2_predictive_weight_stays_off_below_valve_pressure);
    RUN_TEST(test_gaggia_v2_predictive_weight_rejects_invalid_low_flow_sample);
    RUN_TEST(test_gaggia_v2_predictive_weight_starts_on_true_resistance_window);
    RUN_TEST(test_gaggia_v2_predictive_weight_starts_at_resistance_transition_after_boiler_fill);
    RUN_TEST(test_gaggia_v2_predictive_weight_rejects_tightened_resistance_window_edge);
    RUN_TEST(test_gaggia_v2_predictive_weight_waits_when_resistance_outside_window);
    RUN_TEST(test_gaggia_v2_predictive_weight_starts_on_water_volume_fallback);
    RUN_TEST(test_gaggia_v2_advanced_transition_reports_post_mushroom_volume);
    RUN_TEST(test_gaggia_v2_volume_fallback_stays_off_below_mechanical_valve);
    RUN_TEST(test_gaggia_v2_forced_starts_report_post_mushroom_volume);
    RUN_TEST(test_gaggia_v2_predictive_weight_tracks_compact_extra_puck_values);
}
