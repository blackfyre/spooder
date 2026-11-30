#include <unity.h>
#include "protection/protection.h"

using namespace protection;

// Representative limits (design D6 example for a regulated 6.0 V supply).
static const Limits LIMITS = {
    9.0f,  // tripCurrentA
    60,    // tripPersistMs
    13.0f, // ceilingCurrentA
    6.0f,  // sustainedCurrentA
    2000,  // sustainedWindowMs
    5.2f,  // minV
    200,   // undervoltDebounceMs
    4.8f,  // brownoutV
    6.8f,  // maxV
};

static State s;
static uint32_t now;
static Result last;

static void reset()
{
  init(s, LIMITS);
  now = 1000;
  last = step(s, Reading{0, 0}, now, false, false);
}

// Feeds the same reading every 20 ms for @p durationMs.
static void feed(float currentA, float voltageV, uint32_t durationMs, bool clear = false, bool estop = false,
                 bool simulationSupply = false)
{
  for (uint32_t t = 0; t < durationMs; t += 20)
  {
    now += 20;
    last = step(s, Reading{currentA, voltageV}, now, clear, estop, simulationSupply);
  }
}

// Supply valid long enough for the gate to open.
static void powerUp()
{
  reset();
  feed(0.2f, 6.0f, 600);
  TEST_ASSERT_TRUE(last.allowOutput);
}

void setUp() {}
void tearDown() {}

// --- 2.1 power-on gate ------------------------------------------------------

void test_usb_only_keeps_output_off_without_faults()
{
  reset();
  feed(0, 0.02f, 5000);
  TEST_ASSERT_FALSE(last.allowOutput);
  TEST_ASSERT_FALSE(last.supplyValid);
  TEST_ASSERT_EQUAL_UINT16(NONE, last.faults);
  TEST_ASSERT_FALSE(last.forceSleep);
}

void test_gate_opens_after_500ms_of_valid_supply()
{
  reset();
  feed(0.1f, 6.0f, 480);
  TEST_ASSERT_FALSE(last.allowOutput);
  feed(0.1f, 6.0f, 40);
  TEST_ASSERT_TRUE(last.allowOutput);
}

void test_gate_needs_continuous_validity()
{
  reset();
  feed(0.1f, 6.0f, 400);
  feed(0.1f, 3.0f, 20); // supply wobbles while connecting
  feed(0.1f, 6.0f, 400);
  TEST_ASSERT_FALSE(last.allowOutput);
  feed(0.1f, 6.0f, 120);
  TEST_ASSERT_TRUE(last.allowOutput);
}

// --- 2.2 trips --------------------------------------------------------------

void test_current_above_the_ceiling_inhibits_on_the_same_step()
{
  powerUp();
  now += 20;
  last = step(s, Reading{13.5f, 6.0f}, now, false, false);
  TEST_ASSERT_FALSE(last.allowOutput);
  TEST_ASSERT_TRUE(last.forceSleep);
  TEST_ASSERT_EQUAL_UINT16(OVERCURRENT, last.faults);
  TEST_ASSERT_EQUAL_UINT16(OVERCURRENT, last.newlyLatched);
  // Reported once: not newly latched again on the next step.
  now += 20;
  last = step(s, Reading{13.5f, 6.0f}, now, false, false);
  TEST_ASSERT_EQUAL_UINT16(NONE, last.newlyLatched);
}

void test_one_reading_above_the_trip_current_is_tolerated()
{
  // The bench stand surge: all 18 servos starting together read 11.8 A once.
  powerUp();
  feed(11.8f, 6.0f, 20);
  TEST_ASSERT_EQUAL_UINT16(NONE, last.faults);
  TEST_ASSERT_TRUE(last.allowOutput);
  feed(3.0f, 6.0f, 200);
  TEST_ASSERT_EQUAL_UINT16(NONE, last.faults);
  TEST_ASSERT_TRUE(last.allowOutput);
}

void test_a_dip_restarts_the_persistence_time()
{
  powerUp();
  for (int i = 0; i < 5; i++)
  {
    feed(12.0f, 6.0f, 60); // three readings: 40 ms of the run, short of 60 ms
    feed(8.9f, 6.0f, 20);  // one reading at or below the trip current ends it
  }
  TEST_ASSERT_EQUAL_UINT16(NONE, last.faults);
  TEST_ASSERT_TRUE(last.allowOutput);
}

void test_current_above_the_trip_current_for_the_persistence_time_inhibits()
{
  powerUp();
  // Readings at 0, 20 and 40 ms of the run: not yet.
  feed(9.5f, 6.0f, 60);
  TEST_ASSERT_EQUAL_UINT16(NONE, last.faults);
  TEST_ASSERT_TRUE(last.allowOutput);
  // The reading 60 ms after the first latches, on that step.
  feed(9.5f, 6.0f, 20);
  TEST_ASSERT_EQUAL_UINT16(OVERCURRENT, last.faults);
  TEST_ASSERT_EQUAL_UINT16(OVERCURRENT, last.newlyLatched);
  TEST_ASSERT_FALSE(last.allowOutput);
}

void test_persistence_is_measured_in_time_not_readings()
{
  // At 50 ms ticks the second reading of the run is already 50 ms in, the
  // third 100 ms: the third latches.
  powerUp();
  now += 50;
  last = step(s, Reading{9.5f, 6.0f}, now, false, false);
  now += 50;
  last = step(s, Reading{9.5f, 6.0f}, now, false, false);
  TEST_ASSERT_EQUAL_UINT16(NONE, last.faults);
  now += 50;
  last = step(s, Reading{9.5f, 6.0f}, now, false, false);
  TEST_ASSERT_EQUAL_UINT16(OVERCURRENT, last.faults);
}

void test_clear_refused_while_above_the_trip_current()
{
  powerUp();
  feed(9.5f, 6.0f, 80);
  TEST_ASSERT_EQUAL_UINT16(OVERCURRENT, last.faults);
  feed(0.2f, 6.0f, 20);       // the run ends, not cleared
  feed(9.5f, 6.0f, 20, true); // a fresh run, far short of the persistence time
  TEST_ASSERT_EQUAL_UINT16(OVERCURRENT, last.faults);
  TEST_ASSERT_EQUAL_UINT16(NONE, last.newlyLatched); // kept, not cleared and re-latched
  feed(0.2f, 6.0f, 20, true);
  TEST_ASSERT_EQUAL_UINT16(NONE, last.faults);
}

void test_sustained_current_puts_body_to_sleep()
{
  powerUp();
  feed(7.0f, 6.0f, 2100);
  TEST_ASSERT_TRUE(last.faults & SUSTAINED_CURRENT);
  TEST_ASSERT_TRUE(last.forceSleep);
  TEST_ASSERT_TRUE(last.allowOutput); // Sleep folds the legs before output goes off
}

void test_short_peak_does_not_trip()
{
  powerUp();
  feed(1.0f, 6.0f, 2000);
  feed(8.5f, 6.0f, 400); // below the trip current, well above sustained
  feed(1.0f, 6.0f, 2000);
  TEST_ASSERT_EQUAL_UINT16(NONE, last.faults);
}

void test_sustained_threshold_uses_exactly_the_window()
{
  // After a long idle, a pulse whose true 2 s average is just below 6 A must
  // not trip, and one just above must.
  powerUp();
  feed(0, 6.0f, 3000);
  feed(8.5f, 6.0f, 1400); // 2 s average 5.95 A
  TEST_ASSERT_EQUAL_UINT16(NONE, last.faults);
  TEST_ASSERT_FLOAT_WITHIN(0.02f, 5.95f, last.averageCurrentA);

  powerUp();
  feed(0, 6.0f, 3000);
  feed(8.5f, 6.0f, 1440); // 2 s average 6.12 A
  TEST_ASSERT_TRUE(last.faults & SUSTAINED_CURRENT);
}

void test_sustained_window_must_fill_before_tripping()
{
  powerUp(); // 600 ms of low current so far
  feed(7.0f, 6.0f, 1000);
  TEST_ASSERT_EQUAL_UINT16(NONE, last.faults); // window not yet representative of 7 A
}

void test_undervoltage_debounced()
{
  powerUp();
  feed(0.5f, 5.0f, 180);
  TEST_ASSERT_EQUAL_UINT16(NONE, last.faults);
  feed(0.5f, 5.0f, 40);
  TEST_ASSERT_EQUAL_UINT16(UNDERVOLTAGE, last.faults);
  TEST_ASSERT_TRUE(last.forceSleep);
  TEST_ASSERT_TRUE(last.allowOutput);
}

void test_transient_sag_tolerated()
{
  powerUp();
  for (int i = 0; i < 10; i++)
  {
    feed(0.5f, 5.0f, 100); // shorter than the 200 ms debounce
    feed(0.5f, 6.0f, 100);
  }
  TEST_ASSERT_EQUAL_UINT16(NONE, last.faults);
  TEST_ASSERT_TRUE(last.allowOutput);
}

void test_brownout_inhibits_immediately()
{
  powerUp();
  now += 20;
  last = step(s, Reading{0.5f, 4.5f}, now, false, false);
  TEST_ASSERT_TRUE(last.faults & BROWNOUT);
  TEST_ASSERT_FALSE(last.allowOutput);
}

void test_overvoltage_inhibits_immediately_even_before_gate()
{
  reset();
  now += 20;
  last = step(s, Reading{0, 7.2f}, now, false, false);
  TEST_ASSERT_EQUAL_UINT16(OVERVOLTAGE, last.faults);
  TEST_ASSERT_FALSE(last.allowOutput);
}

// --- 2.3 clearing -----------------------------------------------------------

void test_clear_while_condition_persists_keeps_fault()
{
  powerUp();
  feed(0.5f, 5.0f, 300);
  TEST_ASSERT_EQUAL_UINT16(UNDERVOLTAGE, last.faults);
  feed(0.5f, 5.0f, 20, true);
  TEST_ASSERT_EQUAL_UINT16(UNDERVOLTAGE, last.faults);
  TEST_ASSERT_TRUE(last.forceSleep);
}

void test_clear_after_recovery()
{
  powerUp();
  feed(0.5f, 5.0f, 300);
  feed(0.5f, 6.0f, 100);
  TEST_ASSERT_EQUAL_UINT16(UNDERVOLTAGE, last.faults); // latched until cleared
  TEST_ASSERT_TRUE(last.forceSleep);
  feed(0.5f, 6.0f, 20, true);
  TEST_ASSERT_EQUAL_UINT16(NONE, last.faults);
  TEST_ASSERT_FALSE(last.forceSleep);
  TEST_ASSERT_TRUE(last.allowOutput); // undervoltage never closed the gate
}

void test_inhibiting_fault_needs_fresh_settle_after_clear()
{
  powerUp();
  now += 20;
  last = step(s, Reading{14.0f, 6.0f}, now, false, false);
  TEST_ASSERT_FALSE(last.allowOutput);
  feed(0.2f, 6.0f, 20, true); // cleared: current back to normal
  TEST_ASSERT_EQUAL_UINT16(NONE, last.faults);
  TEST_ASSERT_FALSE(last.allowOutput);
  feed(0.2f, 6.0f, 520);
  TEST_ASSERT_TRUE(last.allowOutput);
}

void test_clear_is_selective()
{
  powerUp();
  feed(0.5f, 5.0f, 300); // undervoltage latches
  now += 20;
  last = step(s, Reading{13.5f, 5.0f}, now, false, false); // and a spike above the ceiling
  TEST_ASSERT_EQUAL_UINT16(UNDERVOLTAGE | OVERCURRENT, last.faults);
  feed(0.5f, 5.0f, 20, true); // current recovered, voltage did not
  TEST_ASSERT_EQUAL_UINT16(UNDERVOLTAGE, last.faults);
}

// --- emergency stop ---------------------------------------------------------

void test_emergency_stop_inhibits_on_the_same_step()
{
  powerUp();
  now += 20;
  last = step(s, Reading{0.2f, 6.0f}, now, false, true);
  TEST_ASSERT_FALSE(last.allowOutput);
  TEST_ASSERT_TRUE(last.forceSleep);
  TEST_ASSERT_EQUAL_UINT16(EMERGENCY_STOP, last.faults);
  TEST_ASSERT_EQUAL_UINT16(EMERGENCY_STOP, last.newlyLatched);
}

void test_emergency_stop_latches_before_the_supply_settles()
{
  reset();
  feed(0.2f, 6.0f, 100, false, true);
  TEST_ASSERT_EQUAL_UINT16(EMERGENCY_STOP, last.faults);
  feed(0.2f, 6.0f, 1000);
  TEST_ASSERT_FALSE(last.allowOutput);
}

void test_emergency_stop_release_without_clear_keeps_output_off()
{
  powerUp();
  feed(0.2f, 6.0f, 40, false, true);
  feed(0.2f, 6.0f, 2000); // released, no clear
  TEST_ASSERT_FALSE(last.allowOutput);
  TEST_ASSERT_EQUAL_UINT16(EMERGENCY_STOP, last.faults);
}

void test_clear_while_emergency_stop_held_keeps_fault()
{
  powerUp();
  feed(0.2f, 6.0f, 40, false, true);
  feed(0.2f, 6.0f, 200, true, true); // clear requested while still held
  TEST_ASSERT_EQUAL_UINT16(EMERGENCY_STOP, last.faults);
  TEST_ASSERT_FALSE(last.allowOutput);
}

void test_clear_after_release_restores_output_after_settling()
{
  powerUp();
  feed(0.2f, 6.0f, 40, false, true);
  feed(0.2f, 6.0f, 40);       // released
  feed(0.2f, 6.0f, 20, true); // one clear request
  TEST_ASSERT_EQUAL_UINT16(NONE, last.faults);
  TEST_ASSERT_FALSE(last.allowOutput); // the gate needs a fresh settle
  feed(0.2f, 6.0f, SUPPLY_SETTLE_MS + 20);
  TEST_ASSERT_TRUE(last.allowOutput);
}

// --- simulation supply ------------------------------------------------------

void test_simulation_supply_latches_at_once_and_inhibits()
{
  TEST_ASSERT_TRUE((INHIBITING_FAULTS & SIMULATION_SUPPLY) != 0);
  powerUp();
  feed(0.2f, 6.0f, 20, false, false, true);
  TEST_ASSERT_FALSE(last.allowOutput);
  TEST_ASSERT_TRUE(last.forceSleep);
  TEST_ASSERT_EQUAL_UINT16(SIMULATION_SUPPLY, last.faults);
  TEST_ASSERT_EQUAL_UINT16(SIMULATION_SUPPLY, last.newlyLatched);
}

void test_simulation_supply_latches_before_the_supply_settles()
{
  reset();
  feed(0.2f, 6.0f, 20, false, false, true);
  TEST_ASSERT_EQUAL_UINT16(SIMULATION_SUPPLY, last.faults);
}

void test_clear_keeps_simulation_supply_while_present()
{
  powerUp();
  feed(0.2f, 6.0f, 40, false, false, true);
  feed(0.2f, 6.0f, 1000, true, false, true); // clears while the condition is held
  TEST_ASSERT_EQUAL_UINT16(SIMULATION_SUPPLY, last.faults);
  TEST_ASSERT_EQUAL_UINT16(NONE, last.newlyLatched);
  TEST_ASSERT_FALSE(last.allowOutput);
}

void test_simulation_supply_clears_after_the_condition_goes_and_a_clear()
{
  powerUp();
  feed(0.2f, 6.0f, 40, false, false, true);
  feed(0.2f, 6.0f, 1000); // condition gone, no clear
  TEST_ASSERT_EQUAL_UINT16(SIMULATION_SUPPLY, last.faults);
  TEST_ASSERT_FALSE(last.allowOutput);
  feed(0.2f, 6.0f, 20, true);
  TEST_ASSERT_EQUAL_UINT16(NONE, last.faults);
  TEST_ASSERT_FALSE(last.allowOutput); // the gate needs a fresh settle
  feed(0.2f, 6.0f, SUPPLY_SETTLE_MS + 20);
  TEST_ASSERT_TRUE(last.allowOutput);
}

// --- low battery ------------------------------------------------------------

// Feeds the same supply reading every 20 ms with the battery guard's verdict.
static void feedBattery(float currentA, float voltageV, uint32_t durationMs, bool clear, bool lowBattery,
                        bool lowBatteryPresent)
{
  for (uint32_t t = 0; t < durationMs; t += 20)
  {
    now += 20;
    last = step(s, Reading{currentA, voltageV}, now, clear, false, false, lowBattery, lowBatteryPresent);
  }
}

void test_low_battery_latches_sleep_and_leaves_output_allowed()
{
  TEST_ASSERT_EQUAL_UINT16(0, INHIBITING_FAULTS & LOW_BATTERY);
  powerUp();
  feedBattery(0.2f, 6.0f, 20, false, true, true);
  TEST_ASSERT_EQUAL_UINT16(LOW_BATTERY, last.faults);
  TEST_ASSERT_EQUAL_UINT16(LOW_BATTERY, last.newlyLatched);
  TEST_ASSERT_TRUE(last.forceSleep);
  TEST_ASSERT_TRUE(last.allowOutput);
  feedBattery(0.2f, 6.0f, 1000, false, false, true);
  TEST_ASSERT_EQUAL_UINT16(LOW_BATTERY, last.faults);
  TEST_ASSERT_TRUE(last.allowOutput);
}

void test_low_battery_latches_before_the_supply_settles()
{
  reset();
  feedBattery(0, 0.02f, 20, false, true, true); // USB only: the gate has not opened
  TEST_ASSERT_EQUAL_UINT16(LOW_BATTERY, last.faults);
  TEST_ASSERT_TRUE(last.forceSleep);
  TEST_ASSERT_FALSE(last.allowOutput); // unchanged: the supply has not settled
  feedBattery(0.2f, 6.0f, SUPPLY_SETTLE_MS + 20, false, false, true);
  TEST_ASSERT_TRUE(last.allowOutput); // the fault does not hold the supply gate
  TEST_ASSERT_EQUAL_UINT16(LOW_BATTERY, last.faults);
}

void test_clear_keeps_low_battery_while_below_restore()
{
  powerUp();
  feedBattery(0.2f, 6.0f, 20, false, true, true);
  feedBattery(0.2f, 6.0f, 200, true, false, true);
  TEST_ASSERT_EQUAL_UINT16(LOW_BATTERY, last.faults);
  feedBattery(0.2f, 6.0f, 20, true, false, false);
  TEST_ASSERT_EQUAL_UINT16(NONE, last.faults);
  TEST_ASSERT_FALSE(last.forceSleep);
  TEST_ASSERT_TRUE(last.allowOutput);
}

void test_shutdown_request_with_a_clear_keeps_the_fault()
{
  powerUp();
  feedBattery(0.2f, 6.0f, 20, false, true, true);
  // The guard's request alone counts as the condition: a clear on the same
  // tick neither removes the fault nor reports it newly latched again.
  feedBattery(0.2f, 6.0f, 20, true, true, false);
  TEST_ASSERT_EQUAL_UINT16(LOW_BATTERY, last.faults);
  TEST_ASSERT_EQUAL_UINT16(NONE, last.newlyLatched);
}

void test_low_battery_beside_undervoltage_and_brownout_clears_on_its_own()
{
  // Undervoltage (Sleep) beside the low-battery fault.
  powerUp();
  feedBattery(0.2f, 5.0f, 400, false, true, true);
  TEST_ASSERT_EQUAL_UINT16(LOW_BATTERY | UNDERVOLTAGE, last.faults);
  feedBattery(0.2f, 6.0f, 20, true, false, true); // supply back, pack still low
  TEST_ASSERT_EQUAL_UINT16(LOW_BATTERY, last.faults);
  feedBattery(0.2f, 6.0f, 20, false, false, false); // pack restored, no clear
  TEST_ASSERT_EQUAL_UINT16(LOW_BATTERY, last.faults);
  feedBattery(0.2f, 6.0f, 20, true, false, false);
  TEST_ASSERT_EQUAL_UINT16(NONE, last.faults);

  // Brown-out (output cut) beside the low-battery fault, cleared the other way round.
  powerUp();
  feedBattery(0.2f, 4.0f, 20, false, true, true);
  TEST_ASSERT_EQUAL_UINT16(LOW_BATTERY | BROWNOUT, last.faults);
  TEST_ASSERT_FALSE(last.allowOutput);
  feedBattery(0.2f, 4.0f, 20, true, false, false); // pack restored, supply still low
  TEST_ASSERT_EQUAL_UINT16(BROWNOUT, last.faults);
  feedBattery(0.2f, 6.0f, 20, true, false, false);
  TEST_ASSERT_EQUAL_UINT16(NONE, last.faults);
}

// Without the parameter, the other faults behave exactly as with it false,
// and the simulation supply fault never latches.
void test_other_faults_unchanged_without_the_parameter()
{
  static State withDefault;
  static State withFalse;
  init(withDefault, LIMITS);
  init(withFalse, LIMITS);
  struct Sample
  {
    float currentA;
    float voltageV;
    uint32_t ms;
    bool clear;
    bool estop;
  };
  const Sample samples[] = {
      {0, 0, 1000, false, false},     {0.2f, 6.0f, 600, false, false},  {14.0f, 6.0f, 20, false, false},
      {0.2f, 6.0f, 20, true, false},  {0.2f, 6.0f, 600, false, false},  {0.2f, 4.5f, 20, false, false},
      {0.2f, 6.0f, 20, true, false},  {0.2f, 7.2f, 20, false, false},   {0.2f, 6.0f, 20, false, true},
      {0.2f, 6.0f, 600, true, false}, {7.0f, 6.0f, 3000, false, false}, {0.2f, 5.0f, 400, false, false},
  };
  uint32_t t = 0;
  uint16_t seen = 0;
  for (const Sample &sample : samples)
    for (uint32_t elapsed = 0; elapsed < sample.ms; elapsed += 20)
    {
      t += 20;
      Reading r = {sample.currentA, sample.voltageV};
      Result a = step(withDefault, r, t, sample.clear, sample.estop);
      Result b = step(withFalse, r, t, sample.clear, sample.estop, false);
      TEST_ASSERT_EQUAL(b.allowOutput, a.allowOutput);
      TEST_ASSERT_EQUAL(b.forceSleep, a.forceSleep);
      TEST_ASSERT_EQUAL(b.supplyValid, a.supplyValid);
      TEST_ASSERT_EQUAL_UINT16(b.faults, a.faults);
      TEST_ASSERT_EQUAL_UINT16(b.newlyLatched, a.newlyLatched);
      TEST_ASSERT_EQUAL_FLOAT(b.averageCurrentA, a.averageCurrentA);
      TEST_ASSERT_EQUAL_UINT16(0, a.faults & SIMULATION_SUPPLY);
      seen |= a.faults;
    }
  // The sequence exercises every other fault.
  TEST_ASSERT_EQUAL_UINT16(OVERCURRENT | SUSTAINED_CURRENT | UNDERVOLTAGE | BROWNOUT | OVERVOLTAGE | EMERGENCY_STOP,
                           seen);
}

int main()
{
  UNITY_BEGIN();
  RUN_TEST(test_usb_only_keeps_output_off_without_faults);
  RUN_TEST(test_gate_opens_after_500ms_of_valid_supply);
  RUN_TEST(test_gate_needs_continuous_validity);
  RUN_TEST(test_current_above_the_ceiling_inhibits_on_the_same_step);
  RUN_TEST(test_one_reading_above_the_trip_current_is_tolerated);
  RUN_TEST(test_a_dip_restarts_the_persistence_time);
  RUN_TEST(test_current_above_the_trip_current_for_the_persistence_time_inhibits);
  RUN_TEST(test_persistence_is_measured_in_time_not_readings);
  RUN_TEST(test_clear_refused_while_above_the_trip_current);
  RUN_TEST(test_sustained_current_puts_body_to_sleep);
  RUN_TEST(test_short_peak_does_not_trip);
  RUN_TEST(test_sustained_threshold_uses_exactly_the_window);
  RUN_TEST(test_sustained_window_must_fill_before_tripping);
  RUN_TEST(test_undervoltage_debounced);
  RUN_TEST(test_transient_sag_tolerated);
  RUN_TEST(test_brownout_inhibits_immediately);
  RUN_TEST(test_overvoltage_inhibits_immediately_even_before_gate);
  RUN_TEST(test_clear_while_condition_persists_keeps_fault);
  RUN_TEST(test_clear_after_recovery);
  RUN_TEST(test_inhibiting_fault_needs_fresh_settle_after_clear);
  RUN_TEST(test_clear_is_selective);
  RUN_TEST(test_emergency_stop_inhibits_on_the_same_step);
  RUN_TEST(test_emergency_stop_latches_before_the_supply_settles);
  RUN_TEST(test_emergency_stop_release_without_clear_keeps_output_off);
  RUN_TEST(test_clear_while_emergency_stop_held_keeps_fault);
  RUN_TEST(test_clear_after_release_restores_output_after_settling);
  RUN_TEST(test_simulation_supply_latches_at_once_and_inhibits);
  RUN_TEST(test_simulation_supply_latches_before_the_supply_settles);
  RUN_TEST(test_clear_keeps_simulation_supply_while_present);
  RUN_TEST(test_simulation_supply_clears_after_the_condition_goes_and_a_clear);
  RUN_TEST(test_other_faults_unchanged_without_the_parameter);
  RUN_TEST(test_low_battery_latches_sleep_and_leaves_output_allowed);
  RUN_TEST(test_low_battery_latches_before_the_supply_settles);
  RUN_TEST(test_clear_keeps_low_battery_while_below_restore);
  RUN_TEST(test_shutdown_request_with_a_clear_keeps_the_fault);
  RUN_TEST(test_low_battery_beside_undervoltage_and_brownout_clears_on_its_own);
  return UNITY_END();
}
