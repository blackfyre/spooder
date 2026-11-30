#include <unity.h>
#include "protection/battery_guard.h"

using namespace protection;

// The defaults for Spooder's 2S LiPo (design D1, D6).
static const BatteryLimits LIMITS_2S = {true, 2, 3.60f, 3.50f, 3.80f, 5000};
static constexpr uint32_t TICK_MS = 20;
static constexpr int WINDOW_TICKS = (int)(BATTERY_WINDOW_MS / TICK_MS);

static BatteryGuard g;
static uint32_t now;
static BatteryStep last;
static bool latched; // LOW_BATTERY after this tick's protection::step

static void reset(const BatteryLimits &limits = LIMITS_2S)
{
  init(g, limits);
  now = 1000;
  latched = false;
}

static BatteryStatus st()
{
  return status(g, latched);
}

// One reading, 20 ms after the previous one.
static void tick(float volts, bool running, bool present = true)
{
  now += TICK_MS;
  last = step(g, BatteryReading{present, volts}, now, running);
}

static void feed(float volts, uint32_t durationMs, bool running, bool present = true)
{
  for (uint32_t t = 0; t < durationMs; t += TICK_MS)
    tick(volts, running, present);
}

void setUp()
{
  reset();
}
void tearDown() {}

void test_off_never_warns_or_shuts_down()
{
  reset(NO_BATTERY_LIMITS);
  feed(6.0f, 20000, true);
  feed(6.0f, 20000, false);
  feed(0.0f, 2000, false, false);
  TEST_ASSERT_FALSE(last.shutdown);
  TEST_ASSERT_FALSE(last.belowRestore);
  BatteryStatus s = st();
  TEST_ASSERT_FALSE(s.warning);
  TEST_ASSERT_TRUE(s.state == BatteryState::Off);
  TEST_ASSERT_TRUE(s.gate == StartGate::Open);
}

void test_usb_only_reads_no_battery_with_the_gate_open()
{
  feed(0.05f, 10000, false);
  BatteryStatus s = st();
  TEST_ASSERT_TRUE(s.state == BatteryState::NoBattery);
  TEST_ASSERT_TRUE(s.gate == StartGate::Open);
  TEST_ASSERT_FALSE(s.warning);
  TEST_ASSERT_FALSE(last.shutdown);
}

void test_unavailable_reading_reads_off_with_the_gate_open()
{
  feed(0.0f, 2000, false, false);
  BatteryStatus s = st();
  TEST_ASSERT_TRUE(s.state == BatteryState::Off);
  TEST_ASSERT_TRUE(s.gate == StartGate::Open);
  TEST_ASSERT_FALSE(s.warning);
}

void test_no_battery_restarts_and_keeps_warning_and_below_restore()
{
  feed(6.9f, 3000, false); // warning at once at rest, shutdown debounce running
  TEST_ASSERT_TRUE(st().warning);
  TEST_ASSERT_TRUE(last.belowRestore);
  TEST_ASSERT_FALSE(last.shutdown);
  feed(3.9f, 10000, false); // below 2.0 V per cell: no battery
  BatteryStatus s = st();
  TEST_ASSERT_TRUE(s.warning);
  TEST_ASSERT_TRUE(s.state == BatteryState::Low);
  TEST_ASSERT_TRUE(last.belowRestore);
  TEST_ASSERT_FALSE(last.shutdown);
  TEST_ASSERT_FALSE(s.averageValid);
  TEST_ASSERT_TRUE(s.gate == StartGate::Open);
  // The window and the debounce restarted: 1 s to fill, then 5 s again.
  for (int i = 0; i < WINDOW_TICKS - 1; i++)
  {
    tick(6.9f, false);
    TEST_ASSERT_TRUE(st().gate == StartGate::Pending);
    TEST_ASSERT_FALSE(st().averageValid);
  }
  tick(6.9f, false);
  TEST_ASSERT_TRUE(st().averageValid);
  for (uint32_t t = 0; t < 5000; t += TICK_MS)
  {
    TEST_ASSERT_FALSE(last.shutdown);
    tick(6.9f, false);
  }
  TEST_ASSERT_TRUE(last.shutdown);
}

void test_pack_connected_after_usb_only_starts_a_fresh_window()
{
  feed(0.0f, 2000, false);
  for (int i = 0; i < WINDOW_TICKS - 1; i++)
  {
    tick(8.2f, false);
    TEST_ASSERT_FALSE(st().warning);
    TEST_ASSERT_TRUE(st().gate == StartGate::Pending);
    TEST_ASSERT_TRUE(st().state == BatteryState::Ok);
  }
  tick(8.2f, false);
  BatteryStatus s = st();
  TEST_ASSERT_FALSE(s.warning);
  TEST_ASSERT_TRUE(s.gate == StartGate::Open);
  TEST_ASSERT_TRUE(s.averageValid);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 8.2f, s.averageV);
}

void test_stop_under_load_does_not_raise_the_warning()
{
  feed(7.4f, 2000, true);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 7.40f, st().averageV);
  // The input steps down until the average has been below 7.20 V for 4.9 s;
  // it is below 7.00 V for less than that.
  bool below = false;
  uint32_t belowSince = 0;
  for (;;)
  {
    tick(6.9f, true);
    TEST_ASSERT_FALSE(st().warning);
    TEST_ASSERT_FALSE(last.shutdown);
    if (!below && st().averageV < 7.20f)
    {
      below = true;
      belowSince = now;
    }
    if (below && now - belowSince >= 4900)
      break;
  }
  TEST_ASSERT_TRUE(st().averageV < 7.00f);
  // The body stops; the pack rests at 7.45 V.
  for (int i = 0; i < WINDOW_TICKS; i++)
  {
    tick(7.45f, false);
    TEST_ASSERT_FALSE(st().warning);
    TEST_ASSERT_FALSE(last.shutdown);
    TEST_ASSERT_TRUE(st().gate == StartGate::Pending);
  }
  tick(7.45f, false); // 1 s after the stop
  TEST_ASSERT_TRUE(st().gate == StartGate::Open);
  TEST_ASSERT_FALSE(st().warning);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 7.45f, st().averageV);
  for (int i = 0; i < 500; i++)
  {
    tick(7.45f, false);
    TEST_ASSERT_FALSE(st().warning);
    TEST_ASSERT_FALSE(last.shutdown);
  }
}

void test_latched_fault_keeps_its_state_through_a_stop()
{
  feed(6.9f, 1000 + 5000 + 100, true); // the window, the debounce and a margin
  TEST_ASSERT_TRUE(last.shutdown);
  latched = true;
  for (int i = 0; i < WINDOW_TICKS + 25; i++)
  {
    tick(6.9f, false);
    TEST_ASSERT_TRUE(last.belowRestore);
    TEST_ASSERT_TRUE(st().warning);
    TEST_ASSERT_TRUE(st().state == BatteryState::Flat);
    // The guard's own latched warning survives the stop too.
    TEST_ASSERT_TRUE(status(g, false).warning);
    TEST_ASSERT_TRUE(status(g, false).state == BatteryState::Low);
  }
}

// Returns the time the window filled, running at @p volts from power-up.
static uint32_t fillRunning(float volts)
{
  while (!st().averageValid)
    tick(volts, true);
  return now;
}

void test_warning_debounce_is_exactly_five_seconds_while_running()
{
  uint32_t filled = fillRunning(7.1f);
  while (now - filled < 4980)
  {
    tick(7.1f, true);
    TEST_ASSERT_FALSE(st().warning);
  }
  tick(7.1f, true); // 5 s
  TEST_ASSERT_TRUE(st().warning);
  TEST_ASSERT_TRUE(st().state == BatteryState::Low);
  TEST_ASSERT_FALSE(last.shutdown);
}

void test_load_peaks_do_not_shut_down()
{
  // 100 ms dips to 6.0 V every 500 ms on a 7.35 V pack: the 1 s average is
  // about 7.08 V.
  for (int cycle = 0; cycle < 60; cycle++)
    for (uint32_t t = 0; t < 500; t += TICK_MS)
    {
      tick(t < 400 ? 7.35f : 6.0f, true);
      TEST_ASSERT_FALSE(last.shutdown);
      if (st().averageValid)
        TEST_ASSERT_TRUE(st().averageV >= 7.00f);
    }
}

void test_shutdown_is_judged_on_the_average_not_the_readings()
{
  // 600 ms at 6.9 V then 400 ms at 7.3 V: the readings spend over 5 s in all
  // below 7.00 V, the 1 s average stays at 7.06 V.
  for (int cycle = 0; cycle < 20; cycle++)
    for (uint32_t t = 0; t < 1000; t += TICK_MS)
    {
      tick(t < 600 ? 6.9f : 7.3f, true);
      TEST_ASSERT_FALSE(last.shutdown);
      if (st().averageValid)
        TEST_ASSERT_TRUE(st().averageV >= 7.00f);
    }
}

void test_one_reading_after_a_stall_does_not_fill_the_window()
{
  feed(0.0f, 200, false); // no pack
  now += 2000;            // the loop stalls
  last = step(g, BatteryReading{true, 8.2f}, now, false);
  TEST_ASSERT_FALSE(st().averageValid);
  TEST_ASSERT_TRUE(st().gate == StartGate::Pending);
}

void test_heavy_load_shorter_than_the_debounce_does_not_shut_down()
{
  // 4 s with the average below 7.00 V, a recovery above it, then a second
  // dip: the debounce restarts, so neither run reaches 5 s on its own.
  uint32_t filled = fillRunning(6.9f);
  while (now - filled < 4000)
  {
    tick(6.9f, true);
    TEST_ASSERT_FALSE(last.shutdown);
  }
  while (st().averageV < 7.00f)
  {
    tick(7.4f, true);
    TEST_ASSERT_FALSE(last.shutdown);
  }
  feed(7.4f, 200, true);
  TEST_ASSERT_FALSE(last.shutdown);
  while (st().averageV >= 7.00f)
  {
    tick(6.9f, true);
    TEST_ASSERT_FALSE(last.shutdown);
  }
  uint32_t belowAgain = now;
  while (now - belowAgain < 4980)
  {
    tick(6.9f, true);
    TEST_ASSERT_FALSE(last.shutdown);
  }
  tick(6.9f, true); // 5 s after the second dip began
  TEST_ASSERT_TRUE(last.shutdown);
}

void test_shutdown_recovery_and_restore()
{
  uint32_t filled = fillRunning(6.9f);
  while (now - filled < 4980)
  {
    tick(6.9f, true);
    TEST_ASSERT_FALSE(last.shutdown);
  }
  tick(6.9f, true);
  TEST_ASSERT_TRUE(last.shutdown);
  TEST_ASSERT_TRUE(st().warning);
  TEST_ASSERT_TRUE(last.belowRestore);
  // Recovery to 7.5 V: the warning and belowRestore stay.
  feed(7.5f, 3000, true);
  TEST_ASSERT_FALSE(last.shutdown);
  TEST_ASSERT_TRUE(last.belowRestore);
  TEST_ASSERT_TRUE(st().warning);
  TEST_ASSERT_TRUE(st().state == BatteryState::Low);
  // 7.6 V: belowRestore ends, and the warning with it unless LOW_BATTERY is latched.
  feed(7.6f, 1200, true);
  TEST_ASSERT_FALSE(last.belowRestore);
  latched = true;
  TEST_ASSERT_TRUE(st().warning);
  TEST_ASSERT_TRUE(st().state == BatteryState::Flat);
  latched = false;
  TEST_ASSERT_FALSE(st().warning);
  TEST_ASSERT_TRUE(st().state == BatteryState::Ok);
}

void test_at_rest_the_warning_is_raised_on_the_tick_the_window_fills()
{
  for (int i = 0; i < WINDOW_TICKS; i++)
  {
    tick(7.1f, false);
    TEST_ASSERT_FALSE(st().warning);
    TEST_ASSERT_TRUE(st().gate == StartGate::Pending);
  }
  tick(7.1f, false);
  TEST_ASSERT_TRUE(st().averageValid);
  TEST_ASSERT_TRUE(st().warning);
  TEST_ASSERT_TRUE(st().gate == StartGate::Refused);
  TEST_ASSERT_FALSE(last.shutdown);
}

void test_gate_opens_at_the_warning_voltage_then_needs_restore()
{
  // 7.40 V: open once the window has filled.
  for (int i = 0; i < WINDOW_TICKS; i++)
  {
    tick(7.4f, false);
    TEST_ASSERT_TRUE(st().gate == StartGate::Pending);
  }
  tick(7.4f, false);
  TEST_ASSERT_TRUE(st().gate == StartGate::Open);
  // Below 7.20 V at rest: the warning, refused.
  feed(7.1f, 1200, false);
  TEST_ASSERT_TRUE(st().warning);
  TEST_ASSERT_TRUE(st().gate == StartGate::Refused);
  // 7.30 V and 7.50 V: still refused (the warning stays to 7.60 V).
  feed(7.3f, 2000, false);
  TEST_ASSERT_TRUE(st().gate == StartGate::Refused);
  feed(7.5f, 2000, false);
  TEST_ASSERT_TRUE(st().gate == StartGate::Refused);
  feed(7.6f, 1200, false);
  TEST_ASSERT_FALSE(st().warning);
  TEST_ASSERT_TRUE(st().gate == StartGate::Open);
}

int main()
{
  UNITY_BEGIN();
  RUN_TEST(test_off_never_warns_or_shuts_down);
  RUN_TEST(test_usb_only_reads_no_battery_with_the_gate_open);
  RUN_TEST(test_unavailable_reading_reads_off_with_the_gate_open);
  RUN_TEST(test_no_battery_restarts_and_keeps_warning_and_below_restore);
  RUN_TEST(test_pack_connected_after_usb_only_starts_a_fresh_window);
  RUN_TEST(test_stop_under_load_does_not_raise_the_warning);
  RUN_TEST(test_latched_fault_keeps_its_state_through_a_stop);
  RUN_TEST(test_warning_debounce_is_exactly_five_seconds_while_running);
  RUN_TEST(test_load_peaks_do_not_shut_down);
  RUN_TEST(test_shutdown_is_judged_on_the_average_not_the_readings);
  RUN_TEST(test_one_reading_after_a_stall_does_not_fill_the_window);
  RUN_TEST(test_heavy_load_shorter_than_the_debounce_does_not_shut_down);
  RUN_TEST(test_shutdown_recovery_and_restore);
  RUN_TEST(test_at_rest_the_warning_is_raised_on_the_tick_the_window_fills);
  RUN_TEST(test_gate_opens_at_the_warning_voltage_then_needs_restore);
  return UNITY_END();
}
