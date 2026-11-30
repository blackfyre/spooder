#include <unity.h>
#include "status/peak_hold.h"
#include "status/window_extremes.h"

using namespace peak_hold;

static Hold h;

void setUp()
{
  h = Hold();
}
void tearDown() {}

// Feeds @p reading every 20 ms from @p fromMs to before @p toMs.
static void feed(Extreme e, float rate, uint32_t fromMs, uint32_t toMs, float reading)
{
  float margin = e == Extreme::Max ? CURRENT_WARN_MARGIN_MA : VOLTAGE_WARN_MARGIN_MV;
  for (uint32_t t = fromMs; t < toMs; t += 20)
    update(h, e, rate, margin, t, true, reading);
}

// The spec's stand-surge scenario.
void test_current_peak_holds_then_falls()
{
  update(h, Extreme::Max, CURRENT_FALL_MA_PER_S, CURRENT_WARN_MARGIN_MA, 0, true, 4300);
  feed(Extreme::Max, CURRENT_FALL_MA_PER_S, 20, 3000, 400);
  TEST_ASSERT_EQUAL_FLOAT(4300, h.value); // held for 3 s
  feed(Extreme::Max, CURRENT_FALL_MA_PER_S, 3000, 4020, 400);
  TEST_ASSERT_FLOAT_WITHIN(1, 2300, h.value); // one second of 2 A/s
  feed(Extreme::Max, CURRENT_FALL_MA_PER_S, 4020, 6000, 400);
  TEST_ASSERT_EQUAL_FLOAT(400, h.value); // met the reading
}

// The spec's supply-sag scenario.
void test_voltage_low_holds_then_rises()
{
  feed(Extreme::Min, VOLTAGE_RISE_MV_PER_S, 0, 100, 6000);
  update(h, Extreme::Min, VOLTAGE_RISE_MV_PER_S, VOLTAGE_WARN_MARGIN_MV, 100, true, 5500);
  feed(Extreme::Min, VOLTAGE_RISE_MV_PER_S, 120, 3100, 6000);
  TEST_ASSERT_EQUAL_FLOAT(5500, h.value);
  feed(Extreme::Min, VOLTAGE_RISE_MV_PER_S, 3100, 4120, 6000);
  TEST_ASSERT_EQUAL_FLOAT(6000, h.value); // 0.5 V in a second
}

void test_new_extreme_moves_at_once_and_restarts_the_hold()
{
  update(h, Extreme::Max, CURRENT_FALL_MA_PER_S, CURRENT_WARN_MARGIN_MA, 0, true, 3000);
  feed(Extreme::Max, CURRENT_FALL_MA_PER_S, 20, 3500, 500); // falling by now
  TEST_ASSERT_TRUE(h.value < 3000);
  update(h, Extreme::Max, CURRENT_FALL_MA_PER_S, CURRENT_WARN_MARGIN_MA, 3500, true, 5000);
  TEST_ASSERT_EQUAL_FLOAT(5000, h.value);
  feed(Extreme::Max, CURRENT_FALL_MA_PER_S, 3520, 6500, 500);
  TEST_ASSERT_EQUAL_FLOAT(5000, h.value); // the new hold
}

void test_lost_link_clears_and_restarts()
{
  update(h, Extreme::Max, CURRENT_FALL_MA_PER_S, CURRENT_WARN_MARGIN_MA, 0, true, 4000);
  update(h, Extreme::Max, CURRENT_FALL_MA_PER_S, CURRENT_WARN_MARGIN_MA, 100, false, 0);
  TEST_ASSERT_FALSE(h.present);
  update(h, Extreme::Max, CURRENT_FALL_MA_PER_S, CURRENT_WARN_MARGIN_MA, 2000, true, 300);
  TEST_ASSERT_TRUE(h.present);
  TEST_ASSERT_EQUAL_FLOAT(300, h.value);
}

void test_sparse_updates_fall_by_elapsed_time()
{
  update(h, Extreme::Max, CURRENT_FALL_MA_PER_S, CURRENT_WARN_MARGIN_MA, 0, true, 4300);
  update(h, Extreme::Max, CURRENT_FALL_MA_PER_S, CURRENT_WARN_MARGIN_MA, 4000, true,
         400); // one call, 1 s past the hold
  TEST_ASSERT_FLOAT_WITHIN(1, 2300, h.value);
}

// The spec's warning scenarios.
void test_new_high_current_warns_for_a_second()
{
  feed(Extreme::Max, CURRENT_FALL_MA_PER_S, 0, 1000, 400);
  TEST_ASSERT_FALSE(h.warning); // steady: no new extreme
  update(h, Extreme::Max, CURRENT_FALL_MA_PER_S, CURRENT_WARN_MARGIN_MA, 1000, true, 4300);
  TEST_ASSERT_TRUE(h.warning);
  feed(Extreme::Max, CURRENT_FALL_MA_PER_S, 1020, 1980, 400);
  TEST_ASSERT_TRUE(h.warning);
  feed(Extreme::Max, CURRENT_FALL_MA_PER_S, 1980, 2100, 400);
  TEST_ASSERT_FALSE(h.warning); // a second after the last new high
}

void test_noise_within_the_margin_does_not_warn()
{
  // The held value has eased back to the reading; wobbles of 50 mA follow.
  for (uint32_t t = 0; t < 10000; t += 20)
  {
    update(h, Extreme::Max, CURRENT_FALL_MA_PER_S, CURRENT_WARN_MARGIN_MA, t, true, 400 + (t / 20 % 2) * 50);
    TEST_ASSERT_FALSE(h.warning);
  }
}

void test_rising_current_keeps_warning()
{
  feed(Extreme::Max, CURRENT_FALL_MA_PER_S, 0, 500, 400);
  uint32_t t = 500;
  for (float ma = 600; ma <= 3000; ma += 30, t += 100) // past the margin, then 30 mA a frame
  {
    update(h, Extreme::Max, CURRENT_FALL_MA_PER_S, CURRENT_WARN_MARGIN_MA, t, true, ma);
    TEST_ASSERT_TRUE(h.warning);
  }
}

void test_deeper_sag_warns_and_the_link_loss_clears_it()
{
  feed(Extreme::Min, VOLTAGE_RISE_MV_PER_S, 0, 500, 6000);
  update(h, Extreme::Min, VOLTAGE_RISE_MV_PER_S, VOLTAGE_WARN_MARGIN_MV, 500, true, 5960); // 40 mV: noise
  TEST_ASSERT_FALSE(h.warning);
  update(h, Extreme::Min, VOLTAGE_RISE_MV_PER_S, VOLTAGE_WARN_MARGIN_MV, 520, true, 5600);
  TEST_ASSERT_TRUE(h.warning);
  update(h, Extreme::Min, VOLTAGE_RISE_MV_PER_S, VOLTAGE_WARN_MARGIN_MV, 540, false, 0);
  TEST_ASSERT_FALSE(h.warning);
}

void test_millisecond_counter_wrap()
{
  uint32_t t0 = 0xFFFFFFFFu - 1000;
  update(h, Extreme::Max, CURRENT_FALL_MA_PER_S, CURRENT_WARN_MARGIN_MA, t0, true, 4300);
  update(h, Extreme::Max, CURRENT_FALL_MA_PER_S, CURRENT_WARN_MARGIN_MA, t0 + 2000, true, 400);
  TEST_ASSERT_EQUAL_FLOAT(4300, h.value);
  update(h, Extreme::Max, CURRENT_FALL_MA_PER_S, CURRENT_WARN_MARGIN_MA, t0 + 4000, true, 400);
  TEST_ASSERT_FLOAT_WITHIN(1, 2300, h.value);
}

// --- updates with an empty take (design D7) ------------------------------------

static const window_extremes::Take EMPTY = {false, 0, 0, 0, 0, 0, 0};

static window_extremes::Take takeOf(uint16_t mv, uint16_t ma)
{
  return {true, mv, ma, mv, ma, mv, ma}; // one frame
}

// The spec's no-frame-between-screen-updates scenario: a 4.3 A frame, then
// 0.9 s of screen updates (every 20 ms) with no frame while the link is up,
// then frames at 0.4 A. The mark falls back 3 s after the 4.3 A frame.
void test_empty_takes_do_not_rearm_the_hold()
{
  updateCurrent(h, 0, true, takeOf(6000, 4300), 4300);
  uint32_t t = 20;
  for (; t < 900; t += 20)
    updateCurrent(h, t, true, EMPTY, 4300); // the newest frame is still the 4.3 A one
  for (; t < 3000; t += 40)
    updateCurrent(h, t, true, takeOf(6000, 400), 400);
  TEST_ASSERT_EQUAL_FLOAT(4300, h.value); // held until 3 s
  for (; t < 3500; t += 40)
    updateCurrent(h, t, true, takeOf(6000, 400), 400);
  // 3.46 s: falling since 3 s at 2 A/s (it would still be held until 3.9 s
  // had the empty updates re-armed it).
  TEST_ASSERT_FLOAT_WITHIN(1, 4300 - 2000 * 0.46f, h.value);
}

// A mark already falling keeps falling through empty takes at its rate.
void test_empty_takes_keep_a_falling_mark_falling()
{
  updateCurrent(h, 0, true, takeOf(6000, 4300), 4300);
  for (uint32_t t = 20; t <= 3500; t += 20)
    updateCurrent(h, t, true, takeOf(6000, 400), 400);
  float before = h.value; // 0.5 s into the fall
  TEST_ASSERT_FLOAT_WITHIN(1, 3300, before);
  for (uint32_t t = 3520; t <= 4000; t += 20)
    updateCurrent(h, t, true, EMPTY, 400);
  TEST_ASSERT_FLOAT_WITHIN(1, 2300, h.value); // another 0.5 s at 2 A/s
}

// A warning set before a pause of empty takes ends 1 s after it was set, and
// empty takes do not keep it.
void test_empty_takes_end_an_expired_warning()
{
  for (uint32_t t = 0; t < 500; t += 40)
    updateVoltage(h, t, true, takeOf(6000, 400), 6000);
  updateVoltage(h, 500, true, takeOf(5600, 400), 5600);
  TEST_ASSERT_TRUE(h.warning);
  uint32_t t = 520;
  for (; t < 1500; t += 20)
  {
    updateVoltage(h, t, true, EMPTY, 5600);
    TEST_ASSERT_TRUE(h.warning);
  }
  updateVoltage(h, t, true, EMPTY, 5600);
  TEST_ASSERT_FALSE(h.warning); // 1 s after the 5.6 V frame
}

// An empty take neither starts a hold nor moves to an old extreme beyond it.
void test_empty_take_starts_nothing()
{
  updateCurrent(h, 0, true, EMPTY, 4300);
  TEST_ASSERT_FALSE(h.present);
  updateCurrent(h, 20, true, takeOf(6000, 400), 400);
  updateCurrent(h, 40, true, EMPTY, 4300);
  TEST_ASSERT_EQUAL_FLOAT(400, h.value);
  TEST_ASSERT_FALSE(h.warning);
  updateCurrent(h, 60, false, EMPTY, 0); // lost: cleared, as for a reading
  TEST_ASSERT_FALSE(h.present);
}

// The spec: frames within the margin start no warning, judged frame by frame
// also when several come in one take.
void test_frames_within_the_margin_in_one_take_do_not_warn()
{
  updateCurrent(h, 0, true, takeOf(6000, 400), 400);
  window_extremes::Accumulator a;
  window_extremes::fold(a, 6000, 460); // 60 mA over the held 0.40 A
  window_extremes::fold(a, 5970, 520); // 60 mA over that frame
  updateCurrent(h, 40, true, window_extremes::take(a), 520);
  TEST_ASSERT_EQUAL_FLOAT(520, h.value);
  TEST_ASSERT_FALSE(h.warning);

  Hold v;
  updateVoltage(v, 0, true, takeOf(6000, 400), 6000);
  window_extremes::fold(a, 5970, 400); // 30 mV below the held 6.00 V
  window_extremes::fold(a, 5940, 400); // 30 mV below that frame
  updateVoltage(v, 40, true, window_extremes::take(a), 5940);
  TEST_ASSERT_EQUAL_FLOAT(5940, v.value);
  TEST_ASSERT_FALSE(v.warning);
}

// A frame past the margin in a take of several warns, wherever it comes.
void test_a_frame_past_the_margin_in_one_take_warns()
{
  updateCurrent(h, 0, true, takeOf(6000, 400), 400);
  window_extremes::Accumulator a;
  window_extremes::fold(a, 6000, 420);
  window_extremes::fold(a, 6000, 600); // 180 mA over the frame before
  window_extremes::fold(a, 6000, 500);
  updateCurrent(h, 40, true, window_extremes::take(a), 500);
  TEST_ASSERT_EQUAL_FLOAT(600, h.value);
  TEST_ASSERT_TRUE(h.warning);
  // The take's first frame against the held value: 0.6 A, then 0.75 A.
  setUp();
  updateCurrent(h, 0, true, takeOf(6000, 600), 600);
  window_extremes::fold(a, 6000, 750);
  window_extremes::fold(a, 6000, 800); // within the margin of the frame before
  updateCurrent(h, 40, true, window_extremes::take(a), 800);
  TEST_ASSERT_TRUE(h.warning);
}

// With nothing held (at boot, or after a link loss), holding starts from the
// take's first frame, so a later frame of the same take past the margin warns.
void test_take_starting_the_hold_judges_its_later_frames()
{
  window_extremes::Accumulator a;
  window_extremes::fold(a, 6000, 400);
  window_extremes::fold(a, 5500, 4300);
  window_extremes::Take t = window_extremes::take(a);
  updateCurrent(h, 0, true, t, 4300);
  TEST_ASSERT_EQUAL_FLOAT(4300, h.value);
  TEST_ASSERT_TRUE(h.warning);
  Hold v;
  updateVoltage(v, 0, true, t, 5500);
  TEST_ASSERT_EQUAL_FLOAT(5500, v.value);
  TEST_ASSERT_TRUE(v.warning);
  // A single frame starts the hold without a warning.
  setUp();
  updateCurrent(h, 0, true, takeOf(5500, 4300), 4300);
  TEST_ASSERT_FALSE(h.warning);
}

int main()
{
  UNITY_BEGIN();
  RUN_TEST(test_current_peak_holds_then_falls);
  RUN_TEST(test_voltage_low_holds_then_rises);
  RUN_TEST(test_new_extreme_moves_at_once_and_restarts_the_hold);
  RUN_TEST(test_lost_link_clears_and_restarts);
  RUN_TEST(test_sparse_updates_fall_by_elapsed_time);
  RUN_TEST(test_new_high_current_warns_for_a_second);
  RUN_TEST(test_noise_within_the_margin_does_not_warn);
  RUN_TEST(test_rising_current_keeps_warning);
  RUN_TEST(test_deeper_sag_warns_and_the_link_loss_clears_it);
  RUN_TEST(test_millisecond_counter_wrap);
  RUN_TEST(test_empty_takes_do_not_rearm_the_hold);
  RUN_TEST(test_empty_takes_keep_a_falling_mark_falling);
  RUN_TEST(test_empty_takes_end_an_expired_warning);
  RUN_TEST(test_empty_take_starts_nothing);
  RUN_TEST(test_frames_within_the_margin_in_one_take_do_not_warn);
  RUN_TEST(test_a_frame_past_the_margin_in_one_take_warns);
  RUN_TEST(test_take_starting_the_hold_judges_its_later_frames);
  return UNITY_END();
}
