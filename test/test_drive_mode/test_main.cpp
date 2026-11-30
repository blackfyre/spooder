// The boot mode: the boot decision.
#include <unity.h>
#include "wifi_drive/drive_mode.h"

using drive_mode::Mode;

void setUp() {}
void tearDown() {}

void test_boot_decision()
{
  TEST_ASSERT_TRUE(drive_mode::select(false) == Mode::Wifi);
  TEST_ASSERT_TRUE(drive_mode::select(true) == Mode::Setup);
}

void test_zero_value_is_wifi_drive()
{
  Mode m = {};
  TEST_ASSERT_TRUE(m == Mode::Wifi);
}

int main()
{
  UNITY_BEGIN();
  RUN_TEST(test_boot_decision);
  RUN_TEST(test_zero_value_is_wifi_drive);
  return UNITY_END();
}
