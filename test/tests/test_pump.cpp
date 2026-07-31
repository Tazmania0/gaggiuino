#include "mock.h"
#include "../src/peripherals/pump.cpp"
#include "utils/test-utils.h"

constexpr float defaultPumpFlowPerClickAtZeroBar = 0.2225f;
constexpr float nominalE5PumpFlowAtZero = 650.f / (60.f * 50.f);

void assertPumpFlowCcPerMin(float pressure, float expectedCcPerMin) {
  TEST_ASSERT_EQUAL_FLOAT_ACCURACY(expectedCcPerMin, getPumpFlow(50.f, pressure) * 60.f, 0.5f);
}

void test_pump_clicks_for_flow_correct_binary_search(void) {
  pumpInit(50, defaultPumpFlowPerClickAtZeroBar);

  TEST_ASSERT_EQUAL_FLOAT_ACCURACY(28, getClicksPerSecondForFlow(5, 2), 1);
  TEST_ASSERT_EQUAL_FLOAT_ACCURACY(50, getClicksPerSecondForFlow(10, 9), 0);
  TEST_ASSERT_EQUAL_FLOAT_ACCURACY(0, getClicksPerSecondForFlow(0, 0), 0);
}

void test_pump_get_flow(void) {
  pumpInit(50, defaultPumpFlowPerClickAtZeroBar);

  TEST_ASSERT_EQUAL_FLOAT_ACCURACY(5.f, getPumpFlow(getClicksPerSecondForFlow(5, 2), 2), 1);
  TEST_ASSERT_EQUAL_FLOAT_ACCURACY(4.5f, getPumpFlow(getClicksPerSecondForFlow(4.5, 5), 5), 1);
}

void test_pump_flow_per_click_follows_e5_curve_fit(void) {
  pumpInit(50, defaultPumpFlowPerClickAtZeroBar);

  TEST_ASSERT_EQUAL_FLOAT_ACCURACY(0.2225f, getPumpFlowPerClick(0.f), 0.0001f);
  TEST_ASSERT_EQUAL_FLOAT_ACCURACY(0.1780f, getPumpFlowPerClick(2.f), 0.0001f);
  TEST_ASSERT_EQUAL_FLOAT_ACCURACY(0.1438f, getPumpFlowPerClick(4.f), 0.0001f);
  TEST_ASSERT_EQUAL_FLOAT_ACCURACY(0.1198f, getPumpFlowPerClick(6.f), 0.0001f);
  TEST_ASSERT_EQUAL_FLOAT_ACCURACY(0.1027f, getPumpFlowPerClick(8.f), 0.0001f);
  TEST_ASSERT_EQUAL_FLOAT_ACCURACY(0.0719f, getPumpFlowPerClick(10.f), 0.0001f);
  TEST_ASSERT_EQUAL_FLOAT_ACCURACY(0.0479f, getPumpFlowPerClick(12.f), 0.0001f);
  TEST_ASSERT_EQUAL_FLOAT_ACCURACY(0.0205f, getPumpFlowPerClick(14.f), 0.0001f);
}

void test_pump_flow_per_click_is_bounded_above_10_bar(void) {
  pumpInit(50, defaultPumpFlowPerClickAtZeroBar);

  TEST_ASSERT_TRUE(getPumpFlowPerClick(11.f) > 0.f);
  TEST_ASSERT_TRUE(getPumpFlowPerClick(12.f) > 0.f);
  TEST_ASSERT_TRUE(getPumpFlowPerClick(14.f) > 0.f);
  TEST_ASSERT_EQUAL_FLOAT(0.f, getPumpFlowPerClick(15.f));
  TEST_ASSERT_EQUAL_FLOAT(0.f, getPumpFlowPerClick(16.f));
}

void test_pump_flow_matches_e5_datasheet_at_full_pump(void) {
  pumpInit(50, nominalE5PumpFlowAtZero);

  assertPumpFlowCcPerMin(0.f, 650.f);
  assertPumpFlowCcPerMin(2.f, 520.f);
  assertPumpFlowCcPerMin(4.f, 420.f);
  assertPumpFlowCcPerMin(6.f, 350.f);
  assertPumpFlowCcPerMin(7.f, 330.f);
  assertPumpFlowCcPerMin(8.f, 300.f);
  assertPumpFlowCcPerMin(10.f, 210.f);
  assertPumpFlowCcPerMin(12.f, 140.f);
  assertPumpFlowCcPerMin(14.f, 60.f);
  assertPumpFlowCcPerMin(15.f, 0.f);
}

void test_pump_flow_per_click_matches_e5_datasheet_at_10_bar(void) {
  pumpInit(50, nominalE5PumpFlowAtZero);

  TEST_ASSERT_EQUAL_FLOAT_ACCURACY(650.f / 60.f / 50.f, getPumpFlowPerClick(0.f), 0.0001f);
  TEST_ASSERT_EQUAL_FLOAT_ACCURACY(210.f / 60.f / 50.f, getPumpFlowPerClick(10.f), 0.0001f);
  TEST_ASSERT_EQUAL_FLOAT_ACCURACY(3.5f, getPumpFlow(50.f, 10.f), 0.01f);
}

void test_pump_frequency_changes_output_not_flow_per_click(void) {
  pumpInit(50, nominalE5PumpFlowAtZero);
  const float flowPerClickAt50Hz = getPumpFlowPerClick(6.f);
  const float flowAt50Hz = getPumpFlow(50.f, 6.f);

  pumpInit(60, nominalE5PumpFlowAtZero);
  TEST_ASSERT_EQUAL_FLOAT_ACCURACY(flowPerClickAt50Hz, getPumpFlowPerClick(6.f), 0.0001f);
  TEST_ASSERT_EQUAL_FLOAT_ACCURACY(flowAt50Hz * 1.2f, getPumpFlow(60.f, 6.f), 0.01f);
  TEST_ASSERT_EQUAL_FLOAT_ACCURACY(7.f, getPumpFlow(60.f, 6.f), 0.01f);
}

void test_pump_clicks_for_flow_saturates_at_dead_head_pressure(void) {
  pumpInit(50, defaultPumpFlowPerClickAtZeroBar);

  TEST_ASSERT_EQUAL_FLOAT_ACCURACY(50, getClicksPerSecondForFlow(1.f, 15.f), 0);
}

void runAllPumpTests() {
  RUN_TEST(test_pump_clicks_for_flow_correct_binary_search);
  RUN_TEST(test_pump_get_flow);
  RUN_TEST(test_pump_flow_per_click_follows_e5_curve_fit);
  RUN_TEST(test_pump_flow_per_click_is_bounded_above_10_bar);
  RUN_TEST(test_pump_flow_matches_e5_datasheet_at_full_pump);
  RUN_TEST(test_pump_flow_per_click_matches_e5_datasheet_at_10_bar);
  RUN_TEST(test_pump_frequency_changes_output_not_flow_per_click);
  RUN_TEST(test_pump_clicks_for_flow_saturates_at_dead_head_pressure);
}
