// The TCA9554 output register's shared value (core/board/expander_output):
// the candidate, and the commit only on the transport's success.
#include <unity.h>
#include "board/expander_output.h"

using expander_output::State;

void setUp() {}
void tearDown() {}

// Status codes the bridge's transport returns (esp_err_t values).
constexpr int ESP_FAIL_CODE = -1;
constexpr int ESP_ERR_TIMEOUT_CODE = 0x107;

// A transport that records what it was asked to send and returns a fixed status.
struct Fake
{
  int status = expander_output::OK;
  int calls = 0;
  uint8_t sent = 0;
};

static int transmit(void *ctx, uint8_t value)
{
  Fake *f = static_cast<Fake *>(ctx);
  f->calls++;
  f->sent = value;
  return f->status;
}

void test_seed_sets_the_value()
{
  State s;
  s.seed(0xA5);
  TEST_ASSERT_EQUAL_HEX8(0xA5, s.value());
}

void test_candidate_changes_only_the_masked_bits()
{
  State s;
  s.seed(0xF0);
  TEST_ASSERT_EQUAL_HEX8(0xF2, s.candidate(0x03, 0xFE));
  TEST_ASSERT_EQUAL_HEX8(0xE0, s.candidate(0x10, 0x00));
  TEST_ASSERT_EQUAL_HEX8(0xF0, s.candidate(0x00, 0xFF));
}

void test_succeeding_write_commits_the_candidate()
{
  State s;
  s.seed(0x81);
  Fake f;
  TEST_ASSERT_EQUAL_INT(expander_output::OK, s.write(0x06, 0x02, transmit, &f));
  TEST_ASSERT_EQUAL_INT(1, f.calls);
  TEST_ASSERT_EQUAL_HEX8(0x83, s.value());
}

void test_two_owners_keep_both_levels()
{
  State s;
  s.seed(0x00);
  Fake f;
  s.write(expander_output::EXIO_LCD_RESET, expander_output::EXIO_LCD_RESET, transmit, &f);
  s.write(0x40, 0x40, transmit, &f); // another owner's pin
  TEST_ASSERT_EQUAL_HEX8(expander_output::EXIO_LCD_RESET | 0x40, s.value());
  s.write(expander_output::EXIO_LCD_RESET, 0, transmit, &f);
  TEST_ASSERT_EQUAL_HEX8(0x40, s.value());
}

void test_recorded_byte_is_the_candidate()
{
  State s;
  s.seed(0x5A);
  Fake f;
  uint8_t expected = s.candidate(0x0F, 0x03);
  s.write(0x0F, 0x03, transmit, &f);
  TEST_ASSERT_EQUAL_HEX8(expected, f.sent);
  TEST_ASSERT_EQUAL_HEX8(0x53, f.sent);
}

static void checkFailureLeavesValue(int status)
{
  State s;
  s.seed(0x10);
  Fake f;
  f.status = status;
  TEST_ASSERT_EQUAL_INT(status, s.write(0x03, 0x03, transmit, &f));
  TEST_ASSERT_EQUAL_HEX8(0x13, f.sent); // it was asked to send the candidate
  TEST_ASSERT_EQUAL_HEX8(0x10, s.value());
}

void test_failing_transport_leaves_the_value_and_returns_its_status()
{
  checkFailureLeavesValue(ESP_FAIL_CODE);
  checkFailureLeavesValue(ESP_ERR_TIMEOUT_CODE);
  // A helper that took non-zero for success would commit here.
  checkFailureLeavesValue(1);
}

void test_write_after_a_failure_starts_from_the_old_value()
{
  State s;
  s.seed(0x00);
  Fake f;
  f.status = ESP_ERR_TIMEOUT_CODE;
  s.write(0x01, 0x01, transmit, &f); // refused: bit 0 must not carry over
  f.status = expander_output::OK;
  s.write(0x02, 0x02, transmit, &f);
  TEST_ASSERT_EQUAL_HEX8(0x02, f.sent);
  TEST_ASSERT_EQUAL_HEX8(0x02, s.value());
}

void test_owned_masks_are_single_pins_that_do_not_overlap()
{
  TEST_ASSERT_EQUAL_HEX8(0x02, expander_output::EXIO_LCD_RESET);
  TEST_ASSERT_EQUAL_HEX8(0x08, expander_output::EXIO_SD_DETECT);
  TEST_ASSERT_EQUAL_HEX8(0, expander_output::OUTPUT_PINS & expander_output::INPUT_PINS);
  TEST_ASSERT_TRUE(expander_output::OUTPUT_PINS & expander_output::EXIO_LCD_RESET);
  TEST_ASSERT_TRUE(expander_output::INPUT_PINS & expander_output::EXIO_SD_DETECT);
}

int main()
{
  UNITY_BEGIN();
  RUN_TEST(test_seed_sets_the_value);
  RUN_TEST(test_candidate_changes_only_the_masked_bits);
  RUN_TEST(test_succeeding_write_commits_the_candidate);
  RUN_TEST(test_two_owners_keep_both_levels);
  RUN_TEST(test_recorded_byte_is_the_candidate);
  RUN_TEST(test_failing_transport_leaves_the_value_and_returns_its_status);
  RUN_TEST(test_write_after_a_failure_starts_from_the_old_value);
  RUN_TEST(test_owned_masks_are_single_pins_that_do_not_overlap);
  return UNITY_END();
}
