#include <unity.h>
#include "status/power_history.h"
#include "status/window_extremes.h"

using namespace power_history;

static History h;

// One call with one frame's window extremes taken (none while not fresh),
// that frame being the newest.
static void rec(uint32_t nowMs, bool fresh, uint16_t mv, uint16_t ma)
{
  uint16_t v = fresh ? mv : (uint16_t)0, a = fresh ? ma : (uint16_t)0;
  window_extremes::Take take = {fresh, v, a, v, a, v, a};
  record(h, nowMs, fresh, take, mv, ma);
}

static const window_extremes::Take EMPTY = {false, 0, 0, 0, 0, 0, 0};

void setUp()
{
  h = History();
}
void tearDown() {}

// Feeds one reading per 20 ms tick for @p ms, starting at @p fromMs.
static uint32_t feed(uint32_t fromMs, uint32_t ms, bool fresh, uint16_t mv, uint16_t ma)
{
  for (uint32_t done = 0; done < ms; done += 20)
    rec(fromMs + done, fresh, mv, ma);
  return fromMs + ms;
}

void test_one_sample_per_100_ms()
{
  feed(0, 1000, true, 6000, 500);
  TEST_ASSERT_EQUAL_INT(10, h.count);
  Sample s;
  TEST_ASSERT_TRUE(newest(h, s));
  TEST_ASSERT_EQUAL_UINT16(6000, s.voltageMv);
  TEST_ASSERT_EQUAL_UINT16(500, s.currentMa);
}

void test_empty_history_has_nothing()
{
  Sample s;
  uint16_t v, vMax, a;
  TEST_ASSERT_FALSE(newest(h, s));
  TEST_ASSERT_FALSE(extremes(h, v, vMax, a));
}

// The spec's supply-sag scenario: a sag twenty seconds ago is the window's
// lowest voltage and highest current.
void test_extremes_of_the_window()
{
  uint32_t t = feed(0, 10000, true, 6050, 400);
  t = feed(t, 200, true, 5650, 4300);
  feed(t, 20000, true, 6050, 400);
  uint16_t v = 0, vMax = 0, a = 0;
  TEST_ASSERT_TRUE(extremes(h, v, vMax, a));
  TEST_ASSERT_EQUAL_UINT16(5650, v);
  TEST_ASSERT_EQUAL_UINT16(6050, vMax);
  TEST_ASSERT_EQUAL_UINT16(4300, a);
}

void test_old_samples_leave_the_window()
{
  uint32_t t = feed(0, 200, true, 5000, 9000);
  feed(t, WINDOW_MS + 1000, true, 6000, 300);
  uint16_t v = 0, vMax = 0, a = 0;
  TEST_ASSERT_TRUE(extremes(h, v, vMax, a));
  TEST_ASSERT_EQUAL_UINT16(6000, v);
  TEST_ASSERT_EQUAL_UINT16(300, a);
  TEST_ASSERT_EQUAL_INT(SAMPLE_COUNT, h.count);
}

// The spec's link-lost scenario: ten seconds without a link show as a gap.
void test_lost_link_is_a_gap()
{
  uint32_t t = feed(0, 20000, true, 6000, 500);
  t = feed(t, 10000, false, 0, 0);
  feed(t, 20000, true, 6000, 500);
  Column cols[60]; // one column per second
  columns(h, 60, cols);
  // 50 s recorded: columns 0-9 unrecorded, 10-29 present, 30-39 lost,
  // 40-59 present.
  int gaps = 0, present = 0;
  for (const Column &c : cols)
    (c.present ? present : gaps)++;
  TEST_ASSERT_EQUAL_INT(10 + 10, gaps); // 10 s unrecorded + 10 s lost
  TEST_ASSERT_EQUAL_INT(40, present);
  TEST_ASSERT_FALSE(cols[0].present);  // before the first sample
  TEST_ASSERT_TRUE(cols[59].present);  // the newest
  TEST_ASSERT_FALSE(cols[35].present); // inside the lost 10 s
  TEST_ASSERT_TRUE(cols[25].present);
}

void test_newest_sample_while_lost_is_a_gap()
{
  uint32_t t = feed(0, 1000, true, 6000, 500);
  feed(t, 200, false, 0, 0);
  Sample s;
  TEST_ASSERT_FALSE(newest(h, s));
  uint16_t v, vMax, a;
  TEST_ASSERT_TRUE(extremes(h, v, vMax, a)); // the earlier samples still count
}

void test_columns_hold_the_range_they_cover()
{
  feed(0, WINDOW_MS, true, 6000, 500);
  rec(WINDOW_MS, true, 5200, 7000); // the newest sample
  Column cols[120];
  columns(h, 120, cols);
  TEST_ASSERT_TRUE(cols[119].present);
  TEST_ASSERT_EQUAL_UINT16(5200, cols[119].minVoltageMv);
  TEST_ASSERT_EQUAL_UINT16(6000, cols[119].maxVoltageMv);
  TEST_ASSERT_EQUAL_UINT16(500, cols[119].minCurrentMa);
  TEST_ASSERT_EQUAL_UINT16(7000, cols[119].maxCurrentMa);
  TEST_ASSERT_EQUAL_UINT16(500, cols[118].maxCurrentMa); // only the last column has it
}

void test_late_call_fills_the_missed_samples()
{
  rec(0, true, 6000, 500);
  rec(450, true, 6100, 600); // 100, 200, 300, 400 were due
  TEST_ASSERT_EQUAL_INT(5, h.count);
  Sample s;
  TEST_ASSERT_TRUE(newest(h, s));
  TEST_ASSERT_EQUAL_UINT16(6100, s.voltageMv);
}

// A long stall does not invent readings: the missed time is a gap, the
// newest samples take the reading.
void test_long_pause_is_a_gap_not_a_reading()
{
  rec(0, true, 6000, 500);
  rec(2000, true, 5000, 9000); // 20 samples due: 100..2000 ms
  TEST_ASSERT_EQUAL_INT(21, h.count);
  static Column cols[SAMPLE_COUNT]; // one column per sample
  columns(h, SAMPLE_COUNT, cols);
  int present = 0;
  for (const Column &c : cols)
    present += c.present;
  TEST_ASSERT_EQUAL_INT(1 + BACKFILL_SAMPLES, present); // the first, and 1600..2000 ms
  TEST_ASSERT_FALSE(cols[SAMPLE_COUNT - 1 - BACKFILL_SAMPLES].present);
  TEST_ASSERT_TRUE(cols[SAMPLE_COUNT - 1].present);
}

void test_pause_longer_than_the_window_fills_it_once()
{
  rec(0, true, 6000, 500);
  rec(10 * WINDOW_MS, false, 0, 0);
  TEST_ASSERT_EQUAL_INT(SAMPLE_COUNT, h.count);
  uint16_t v, vMax, a;
  TEST_ASSERT_FALSE(extremes(h, v, vMax, a));
  rec(10 * WINDOW_MS + SAMPLE_MS, true, 6000, 500);
  Sample s;
  TEST_ASSERT_TRUE(newest(h, s));
}

void test_millisecond_counter_wrap()
{
  uint32_t start = 0xFFFFFFFFu - 250;
  feed(start, 1000, true, 6000, 500);
  TEST_ASSERT_EQUAL_INT(10, h.count);
}

// --- the window-extremes accumulator (design D7) ------------------------------

// The spec's frames-while-the-screen-is-busy scenario: three frames between
// two takes, the first with the lowest voltage, the second the highest current.
void test_accumulator_take_holds_every_frames_extremes()
{
  window_extremes::Accumulator a;
  window_extremes::fold(a, 5570, 2100);
  window_extremes::fold(a, 6050, 9890);
  window_extremes::fold(a, 6000, 1000);
  window_extremes::Take t = window_extremes::take(a);
  TEST_ASSERT_TRUE(t.any);
  TEST_ASSERT_EQUAL_UINT16(5570, t.minVoltageMv);
  TEST_ASSERT_EQUAL_UINT16(9890, t.maxCurrentMa);
}

void test_accumulator_take_resets_it()
{
  window_extremes::Accumulator a;
  window_extremes::fold(a, 5000, 9000);
  window_extremes::take(a);
  protocol::Telemetry later = {};
  later.windowMinVoltageMv = 6100;
  later.windowMaxCurrentMa = 400;
  window_extremes::fold(a, later); // from a frame
  window_extremes::Take t = window_extremes::take(a);
  TEST_ASSERT_TRUE(t.any);
  TEST_ASSERT_EQUAL_UINT16(6100, t.minVoltageMv); // only the later frame
  TEST_ASSERT_EQUAL_UINT16(400, t.maxCurrentMa);
}

void test_accumulator_empty_take_has_no_extremes()
{
  window_extremes::Accumulator a;
  window_extremes::Take t = window_extremes::take(a);
  TEST_ASSERT_FALSE(t.any);
  TEST_ASSERT_EQUAL_UINT16(0, t.minVoltageMv);
  TEST_ASSERT_EQUAL_UINT16(0, t.maxCurrentMa);
  window_extremes::fold(a, 6000, 500);
  window_extremes::take(a);
  TEST_ASSERT_FALSE(window_extremes::take(a).any); // empty again after a take
}

// A take keeps the warn values peak_hold judges frame by frame, also when
// folded into another accumulator (the history's pending extremes).
void test_accumulator_warn_values_follow_frame_order()
{
  window_extremes::Accumulator a;
  window_extremes::fold(a, 6000, 460);
  window_extremes::fold(a, 5970, 520); // within the margins of the frame before
  window_extremes::Take t = window_extremes::take(a);
  TEST_ASSERT_EQUAL_UINT16(460, t.warnCurrentMa); // the first frame
  TEST_ASSERT_EQUAL_UINT16(6000, t.warnVoltageMv);
  window_extremes::fold(a, 6000, 420);
  window_extremes::fold(a, 5900, 600); // past both margins
  t = window_extremes::take(a);
  TEST_ASSERT_EQUAL_UINT16(600, t.warnCurrentMa);
  TEST_ASSERT_EQUAL_UINT16(5900, t.warnVoltageMv);
  // Folded after a frame it does not beat by the margin, it does not count.
  window_extremes::fold(a, 5880, 550);
  window_extremes::fold(a, t);
  window_extremes::Take merged = window_extremes::take(a);
  TEST_ASSERT_EQUAL_UINT16(550, merged.warnCurrentMa);
  TEST_ASSERT_EQUAL_UINT16(5880, merged.warnVoltageMv);
  TEST_ASSERT_EQUAL_UINT16(600, merged.maxCurrentMa);
  TEST_ASSERT_EQUAL_UINT16(5880, merged.minVoltageMv);
}

// --- samples of window extremes (status-display, Power history page) ----------

// The spec's peak-between-frames scenario: a 9.89 A window extreme on a
// 2.10 A frame between two samples is the sample's current, and the window's.
void test_sample_holds_the_window_extremes()
{
  rec(0, true, 6050, 400);
  record(h, 50, true, {true, 5570, 9890, 5570, 9890, 5570, 9890}, 5570, 9890);
  record(h, 100, true, EMPTY, 5570, 9890); // due: nothing more pending
  Sample s;
  TEST_ASSERT_TRUE(newest(h, s));
  TEST_ASSERT_EQUAL_UINT16(5570, s.voltageMv);
  TEST_ASSERT_EQUAL_UINT16(9890, s.currentMa);
  uint16_t v, vMax, a;
  TEST_ASSERT_TRUE(extremes(h, v, vMax, a));
  TEST_ASSERT_EQUAL_UINT16(9890, a);
  TEST_ASSERT_EQUAL_UINT16(5570, v);
}

// Three frames between two samples count in one sample, whichever held the
// extremes.
void test_three_frames_count_in_one_sample()
{
  rec(0, true, 6000, 500);
  record(h, 40, true, {true, 5600, 1000, 5600, 1000, 5600, 1000}, 5600, 1000);
  record(h, 60, true, {true, 6000, 6000, 6000, 6000, 6000, 6000}, 6000, 6000);
  record(h, 100, true, {true, 6050, 300, 6050, 300, 6050, 300}, 6050, 300); // due now, with the third
  TEST_ASSERT_EQUAL_INT(2, h.count);
  Sample s;
  TEST_ASSERT_TRUE(newest(h, s));
  TEST_ASSERT_EQUAL_UINT16(5600, s.voltageMv);
  TEST_ASSERT_EQUAL_UINT16(6000, s.currentMa);
}

// The spec's no-frame-since-the-previous-sample scenario: the newest frame's
// window extremes again, and the window's extremes unchanged.
void test_sample_with_nothing_pending_repeats_the_newest_frames_extremes()
{
  rec(0, true, 6200, 300);
  record(h, 60, true, {true, 5900, 1200, 5900, 1200, 5900, 1200}, 5900, 1200);
  record(h, 100, true, EMPTY, 5900, 1200);
  uint16_t v0, vMax0, a0;
  TEST_ASSERT_TRUE(extremes(h, v0, vMax0, a0));
  record(h, 200, true, EMPTY, 5900, 1200); // no frame since the last sample
  Sample s;
  TEST_ASSERT_TRUE(newest(h, s));
  TEST_ASSERT_EQUAL_UINT16(5900, s.voltageMv);
  TEST_ASSERT_EQUAL_UINT16(1200, s.currentMa);
  uint16_t v, vMax, a;
  TEST_ASSERT_TRUE(extremes(h, v, vMax, a));
  TEST_ASSERT_EQUAL_UINT16(v0, v);
  TEST_ASSERT_EQUAL_UINT16(a0, a);
}

// Design D7, where the choice is made: a take given on a call with no sample
// due is never lost, and a later smaller one does not replace it.
void test_take_with_no_sample_due_counts_in_the_next()
{
  rec(0, true, 6000, 500);
  record(h, 30, true, {true, 5570, 9890, 5570, 9890, 5570, 9890}, 5570, 9890); // no sample due
  record(h, 70, true, {true, 6000, 1000, 6000, 1000, 6000, 1000}, 6000, 1000); // nor now
  TEST_ASSERT_EQUAL_INT(1, h.count);
  record(h, 100, true, EMPTY, 6000, 1000);
  Sample s;
  TEST_ASSERT_TRUE(newest(h, s));
  TEST_ASSERT_EQUAL_UINT16(9890, s.currentMa);
  TEST_ASSERT_EQUAL_UINT16(5570, s.voltageMv);
  record(h, 200, true, EMPTY, 6000, 1000); // pending was cleared by the sample
  TEST_ASSERT_TRUE(newest(h, s));
  TEST_ASSERT_EQUAL_UINT16(1000, s.currentMa);
}

int main()
{
  UNITY_BEGIN();
  RUN_TEST(test_one_sample_per_100_ms);
  RUN_TEST(test_empty_history_has_nothing);
  RUN_TEST(test_extremes_of_the_window);
  RUN_TEST(test_old_samples_leave_the_window);
  RUN_TEST(test_lost_link_is_a_gap);
  RUN_TEST(test_newest_sample_while_lost_is_a_gap);
  RUN_TEST(test_columns_hold_the_range_they_cover);
  RUN_TEST(test_late_call_fills_the_missed_samples);
  RUN_TEST(test_long_pause_is_a_gap_not_a_reading);
  RUN_TEST(test_pause_longer_than_the_window_fills_it_once);
  RUN_TEST(test_millisecond_counter_wrap);
  RUN_TEST(test_accumulator_take_holds_every_frames_extremes);
  RUN_TEST(test_accumulator_take_resets_it);
  RUN_TEST(test_accumulator_empty_take_has_no_extremes);
  RUN_TEST(test_accumulator_warn_values_follow_frame_order);
  RUN_TEST(test_sample_holds_the_window_extremes);
  RUN_TEST(test_three_frames_count_in_one_sample);
  RUN_TEST(test_sample_with_nothing_pending_repeats_the_newest_frames_extremes);
  RUN_TEST(test_take_with_no_sample_due_counts_in_the_next);
  return UNITY_END();
}
