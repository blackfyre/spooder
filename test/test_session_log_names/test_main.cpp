// The bridge log's file names (core/session_log/names): bridge-NNNNNN.splog,
// the next number the highest plus one, every other name ignored.
#include <unity.h>
#include "session_log/names.h"

using namespace session_log;

void setUp() {}
void tearDown() {}

static NameScan scan(const char *const *names, int count)
{
  NameScan s;
  for (int i = 0; i < count; i++)
    s.add(names[i]);
  return s;
}

void test_next_session_is_the_highest_plus_one()
{
  const char *names[] = {"bridge-000003.splog", "bridge-000012.splog"};
  NameScan s = scan(names, 2);
  TEST_ASSERT_FALSE(s.usedUp());
  TEST_ASSERT_EQUAL_UINT32(13, s.next());
}

void test_an_empty_folder_starts_at_one()
{
  NameScan s;
  TEST_ASSERT_EQUAL_UINT32(1, s.next());
  char name[NAME_SIZE];
  formatName(s.next(), name);
  TEST_ASSERT_EQUAL_STRING("bridge-000001.splog", name);
}

void test_card_from_another_bridge()
{
  const char *names[] = {"bridge-000040.splog", "bridge-000001.splog", "bridge-000039.splog"};
  TEST_ASSERT_EQUAL_UINT32(41, scan(names, 3).next());
}

void test_other_files_are_not_counted()
{
  const char *names[] = {"handheld-000050.splog", "bridge-000007.splog", "notes.txt", "bridge.splog", ".", ".."};
  TEST_ASSERT_EQUAL_UINT32(8, scan(names, 6).next());
}

void test_names_that_nearly_match_are_ignored()
{
  const char *names[] = {"bridge-00013.splog",
                         "bridge-0000013.splog",
                         "bridge-00001a.splog",
                         "bridge-000013.splog.tmp",
                         "xbridge-000013.splog",
                         "bridge-000013.splo",
                         "bridge-000013splog",
                         "bridge_000013.splog",
                         "",
                         "bridge-"};
  NameScan s = scan(names, 10);
  TEST_ASSERT_EQUAL_UINT32(0, s.highest);
  TEST_ASSERT_EQUAL_UINT32(1, s.next());
}

void test_upper_case_names_are_counted()
{
  const char *names[] = {"BRIDGE-000013.SPLOG", "Bridge-000002.Splog"};
  TEST_ASSERT_EQUAL_UINT32(14, scan(names, 2).next());
  uint32_t n = 0;
  TEST_ASSERT_TRUE(parseName("BRIDGE-000013.SPLOG", n));
  TEST_ASSERT_EQUAL_UINT32(13, n);
}

void test_names_used_up_once_999999_is_taken()
{
  const char *last[] = {"bridge-999998.splog"};
  NameScan s = scan(last, 1);
  TEST_ASSERT_FALSE(s.usedUp());
  TEST_ASSERT_EQUAL_UINT32(999999, s.next());
  s.add("bridge-999999.splog");
  TEST_ASSERT_TRUE(s.usedUp());
}

void test_format_and_parse_round_trip()
{
  const uint32_t values[] = {1, 13, 41, 123456, 999999};
  for (uint32_t v : values)
  {
    char name[NAME_SIZE];
    formatName(v, name);
    uint32_t n = 0;
    TEST_ASSERT_TRUE(parseName(name, n));
    TEST_ASSERT_EQUAL_UINT32(v, n);
  }
  char name[NAME_SIZE];
  formatName(13, name);
  TEST_ASSERT_EQUAL_STRING("bridge-000013.splog", name);
}

int main()
{
  UNITY_BEGIN();
  RUN_TEST(test_next_session_is_the_highest_plus_one);
  RUN_TEST(test_an_empty_folder_starts_at_one);
  RUN_TEST(test_card_from_another_bridge);
  RUN_TEST(test_other_files_are_not_counted);
  RUN_TEST(test_names_that_nearly_match_are_ignored);
  RUN_TEST(test_upper_case_names_are_counted);
  RUN_TEST(test_names_used_up_once_999999_is_taken);
  RUN_TEST(test_format_and_parse_round_trip);
  return UNITY_END();
}
