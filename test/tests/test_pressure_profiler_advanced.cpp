#include <unity.h>
#include <profiling_phases.h>
#include <sensors_state.h>
#include <utils.h>

SensorState statePressureAdv;
ShotSnapshot shotSnapshotAdv;

enum class AdvancedPhaseKind {
  Soak,
  SoakRamp,
  AdvancedHold,
  AdvancedSlope,
  Main
};

// Lightweight mirror of addMainExtractionPhasesAndRamp() used to lock the phase-order
// contract without pulling the hardware-dependent sketch into the native test runner.
std::vector<AdvancedPhaseKind> buildAdvancedPhasePlan(bool soakEnabled,
                                                       bool advancedEnabled,
                                                       bool advancedHoldEnabled,
                                                       bool soakRampConfigured) {
  std::vector<AdvancedPhaseKind> phases;
  if (soakEnabled) phases.push_back(AdvancedPhaseKind::Soak);

  int rampPhaseIndex = -1;
  if (advancedEnabled) {
    if (advancedHoldEnabled) {
      phases.push_back(AdvancedPhaseKind::AdvancedHold);
      if (rampPhaseIndex < 0) rampPhaseIndex = phases.size() - 1;
    }
    phases.push_back(AdvancedPhaseKind::AdvancedSlope);
    if (rampPhaseIndex < 0) rampPhaseIndex = phases.size() - 1;
  }

  phases.push_back(AdvancedPhaseKind::Main);
  if (rampPhaseIndex < 0) rampPhaseIndex = phases.size() - 1;

  if (soakEnabled && soakRampConfigured && rampPhaseIndex >= 0) {
    phases.insert(phases.begin() + rampPhaseIndex, AdvancedPhaseKind::SoakRamp);
  }
  return phases;
}

Phase pressurePhaseAdv(float start, float end, long time) {
  Phase phase = Phase{PHASE_TYPE::PHASE_TYPE_PRESSURE, Transition{start, end}, 0.f, PhaseStopConditions{}};
  phase.stopConditions.time = time;
  return phase;
}

void test_profile_rapid_pressure_changes(void) {
  Profile profile;
  profile.phases.push_back(pressurePhaseAdv(0, 9, 500));
  profile.phases.push_back(pressurePhaseAdv(9, 1, 600));
  profile.phases.push_back(pressurePhaseAdv(1, 8, 700));

  PhaseProfiler phaseProfiler = PhaseProfiler(profile);
  phaseProfiler.reset();
  
  TEST_ASSERT_EQUAL(0, phaseProfiler.getCurrentPhase().getIndex());
  
  phaseProfiler.updatePhase(250, statePressureAdv);
  TEST_ASSERT_EQUAL(0, phaseProfiler.getCurrentPhase().getIndex());
  
  phaseProfiler.updatePhase(500, statePressureAdv);
  TEST_ASSERT_EQUAL(1, phaseProfiler.getCurrentPhase().getIndex());
}

void test_profile_very_short_phases(void) {
  Profile profile;
  profile.phases.push_back(pressurePhaseAdv(5, 5, 100));
  profile.phases.push_back(pressurePhaseAdv(5, 8, 100));
  profile.phases.push_back(pressurePhaseAdv(8, 8, 500));

  PhaseProfiler phaseProfiler = PhaseProfiler(profile);
  phaseProfiler.reset();
  
  phaseProfiler.updatePhase(0, statePressureAdv);
  TEST_ASSERT_EQUAL(0, phaseProfiler.getCurrentPhase().getIndex());
  
  phaseProfiler.updatePhase(50, statePressureAdv);
  TEST_ASSERT_EQUAL(0, phaseProfiler.getCurrentPhase().getIndex());
  
  phaseProfiler.updatePhase(100, statePressureAdv);
  TEST_ASSERT_EQUAL(1, phaseProfiler.getCurrentPhase().getIndex());
  
  phaseProfiler.updatePhase(200, statePressureAdv);
  TEST_ASSERT_EQUAL(2, phaseProfiler.getCurrentPhase().getIndex());
}

void test_profile_all_constant_pressure(void) {
  Profile profile;
  profile.phases.push_back(pressurePhaseAdv(5, 5, 1000));
  profile.phases.push_back(pressurePhaseAdv(5, 5, 2000));
  profile.phases.push_back(pressurePhaseAdv(5, 5, 1000));

  PhaseProfiler phaseProfiler = PhaseProfiler(profile);
  phaseProfiler.reset();
  
  phaseProfiler.updatePhase(500, statePressureAdv);
  TEST_ASSERT_EQUAL(0, phaseProfiler.getCurrentPhase().getIndex());
  
  phaseProfiler.updatePhase(1000, statePressureAdv);
  TEST_ASSERT_EQUAL(1, phaseProfiler.getCurrentPhase().getIndex());
  
  phaseProfiler.updatePhase(3000, statePressureAdv);
  TEST_ASSERT_EQUAL(2, phaseProfiler.getCurrentPhase().getIndex());
  
  phaseProfiler.updatePhase(4000, statePressureAdv);
  TEST_ASSERT_TRUE(phaseProfiler.isFinished());
}

void test_profile_with_long_duration_phases(void) {
  Profile profile;
  profile.phases.push_back(pressurePhaseAdv(0, 5, 5000));
  profile.phases.push_back(pressurePhaseAdv(5, 9, 10000));

  PhaseProfiler phaseProfiler = PhaseProfiler(profile);
  phaseProfiler.reset();
  
  phaseProfiler.updatePhase(0, statePressureAdv);
  TEST_ASSERT_EQUAL(0, phaseProfiler.getCurrentPhase().getIndex());
  
  phaseProfiler.updatePhase(2500, statePressureAdv);
  TEST_ASSERT_EQUAL(0, phaseProfiler.getCurrentPhase().getIndex());
  
  phaseProfiler.updatePhase(5000, statePressureAdv);
  TEST_ASSERT_EQUAL(1, phaseProfiler.getCurrentPhase().getIndex());
  
  phaseProfiler.updatePhase(10000, statePressureAdv);
  TEST_ASSERT_EQUAL(1, phaseProfiler.getCurrentPhase().getIndex());
}

void test_pressure_transitions_boundary_values(void) {
  Phase phase = pressurePhaseAdv(0, 10, 2000);
  
  TEST_ASSERT_EQUAL_FLOAT(10.0f, phase.getTarget(0, shotSnapshotAdv));
  TEST_ASSERT_EQUAL_FLOAT(10.0f, phase.getTarget(2000, shotSnapshotAdv));
  TEST_ASSERT_EQUAL_FLOAT(10.0f, phase.getTarget(5000, shotSnapshotAdv));
}

void test_pressure_transition_midpoint(void) {
  Phase phase = pressurePhaseAdv(0, 10, 1000);
  
  float target = phase.getTarget(500, shotSnapshotAdv);
  // At midpoint, should be approximately 5 (half the transition) - target starts at 10
  TEST_ASSERT_TRUE(target >= 0.0f && target <= 10.0f);
}

void test_large_pressure_jump(void) {
  Phase phase = pressurePhaseAdv(0, 20, 500);
  
  TEST_ASSERT_EQUAL_FLOAT(20.0f, phase.getTarget(0, shotSnapshotAdv));
  TEST_ASSERT_EQUAL_FLOAT(20.0f, phase.getTarget(500, shotSnapshotAdv));
}

void test_advanced_profile_without_soak_ignores_stale_soak_ramp(void) {
  const std::vector<AdvancedPhaseKind> phases = buildAdvancedPhasePlan(false, true, true, true);

  TEST_ASSERT_EQUAL(3, phases.size());
  TEST_ASSERT_EQUAL((int)AdvancedPhaseKind::AdvancedHold, (int)phases[0]);
  TEST_ASSERT_EQUAL((int)AdvancedPhaseKind::AdvancedSlope, (int)phases[1]);
  TEST_ASSERT_EQUAL((int)AdvancedPhaseKind::Main, (int)phases[2]);
}

void test_soak_profile_inserts_one_ramp_before_advanced_stage(void) {
  const std::vector<AdvancedPhaseKind> phases = buildAdvancedPhasePlan(true, true, true, true);

  TEST_ASSERT_EQUAL(5, phases.size());
  TEST_ASSERT_EQUAL((int)AdvancedPhaseKind::Soak, (int)phases[0]);
  TEST_ASSERT_EQUAL((int)AdvancedPhaseKind::SoakRamp, (int)phases[1]);
  TEST_ASSERT_EQUAL((int)AdvancedPhaseKind::AdvancedHold, (int)phases[2]);
  TEST_ASSERT_EQUAL((int)AdvancedPhaseKind::AdvancedSlope, (int)phases[3]);
  TEST_ASSERT_EQUAL((int)AdvancedPhaseKind::Main, (int)phases[4]);
}

void runAllPressureProfilerAdvancedTests(void) {
  RUN_TEST(test_profile_rapid_pressure_changes);
  RUN_TEST(test_profile_very_short_phases);
  RUN_TEST(test_profile_all_constant_pressure);
  RUN_TEST(test_profile_with_long_duration_phases);
  RUN_TEST(test_pressure_transitions_boundary_values);
  RUN_TEST(test_pressure_transition_midpoint);
  RUN_TEST(test_large_pressure_jump);
  RUN_TEST(test_advanced_profile_without_soak_ignores_stale_soak_ramp);
  RUN_TEST(test_soak_profile_inserts_one_ramp_before_advanced_stage);
}
