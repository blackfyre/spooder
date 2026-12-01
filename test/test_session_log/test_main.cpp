// The bridge log's encoder (core/session_log/splog) against the fixtures:
// the common primitives reproduce every header and record item of
// test/golden/session_log_common.txt from its fields and opaque payload, and
// the bridge's encoders write test/golden/session_log_bridge.txt byte for
// byte. SPOODER_SESSION_LOG_GOLDEN_DIR names another directory holding the
// fixtures (as for the desktop's Go tests); session_log_handheld.txt is the
// handheld's alone and is not read here.
#include <unity.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <map>
#include <string>
#include <vector>
#include "session_log/splog.h"
#include "../golden_frames.h"

using namespace session_log;

void setUp() {}
void tearDown() {}

struct Item
{
  std::string tag, name, hex;
  std::vector<uint8_t> bytes;
  std::map<std::string, std::string> fields;
};

static std::string goldenDir()
{
  const char *dir = getenv("SPOODER_SESSION_LOG_GOLDEN_DIR");
  if (dir && *dir)
    return dir;
  const char *file = __FILE__;
  const char *cut = strstr(file, "test/test_session_log/");
  int prefix = cut ? (int)(cut - file) : 0;
  return std::string(file, prefix) + "test/golden";
}

static bool fromHex(const std::string &hex, std::vector<uint8_t> &out)
{
  if (hex.size() % 2)
    return false;
  out.clear();
  for (size_t i = 0; i < hex.size(); i += 2)
  {
    int hi = golden_frames::hexDigit(hex[i]), lo = golden_frames::hexDigit(hex[i + 1]);
    if (hi < 0 || lo < 0)
      return false;
    out.push_back((uint8_t)(hi << 4 | lo));
  }
  return true;
}

// Reads a fixture's header, record and rejected items (every line names its
// item); false when the file is missing or a line does not parse.
static bool loadItems(const std::string &path, std::vector<Item> &items)
{
  FILE *f = fopen(path.c_str(), "rb");
  if (!f)
    return false;
  items.clear();
  static char line[16384];
  bool ok = true;
  while (ok && fgets(line, sizeof(line), f))
  {
    if (line[0] == '#' || line[0] == '\n')
      continue;
    Item it;
    char *save = nullptr;
    char *tag = strtok_r(line, " \n", &save);
    char *name = strtok_r(nullptr, " \n", &save);
    char *hex = strtok_r(nullptr, " \n", &save);
    if (!tag || !name || !hex)
    {
      ok = false;
      break;
    }
    it.tag = tag;
    it.name = name;
    it.hex = hex;
    if (!fromHex(it.hex, it.bytes))
      ok = false;
    for (char *kv = strtok_r(nullptr, " \n", &save); kv; kv = strtok_r(nullptr, " \n", &save))
    {
      char *eq = strchr(kv, '=');
      if (!eq)
      {
        ok = false;
        break;
      }
      it.fields[std::string(kv, eq - kv)] = eq + 1;
    }
    items.push_back(it);
  }
  fclose(f);
  return ok && !items.empty();
}

static unsigned long long num(const Item &it, const char *field)
{
  auto f = it.fields.find(field);
  return f == it.fields.end() ? 0ULL : strtoull(f->second.c_str(), nullptr, 10);
}

static std::string text(const Item &it, const char *field)
{
  auto f = it.fields.find(field);
  return f == it.fields.end() ? std::string() : f->second;
}

static bool same(const uint8_t *a, int n, const std::vector<uint8_t> &b)
{
  return n > 0 && (size_t)n == b.size() && memcmp(a, b.data(), n) == 0;
}

// Encodes every header and record item of the common fixture from its
// fields. Returns the number of items that differ (-1: unreadable), and the
// number checked in @p checked.
static int checkCommon(const std::string &dir, int &checked)
{
  std::vector<Item> items;
  checked = 0;
  if (!loadItems(dir + "/session_log_common.txt", items))
    return -1;
  int bad = 0;
  for (const Item &it : items)
  {
    uint8_t out[MAX_RECORD_SIZE];
    int n = 0;
    if (it.tag == "header")
    {
      std::string id = text(it, "identity");
      Header h = {(uint8_t)num(it, "writer"),     (uint8_t)num(it, "protocolVersion"), (uint32_t)num(it, "counter"),
                  num(it, "wallClockKnown") != 0, (uint64_t)num(it, "wallClockMs"),    id.c_str()};
      n = encodeHeader(h, out);
    }
    else if (it.tag == "record")
    {
      std::vector<uint8_t> payload;
      std::string p = text(it, "payload");
      if (p != "-" && !fromHex(p, payload))
      {
        bad++;
        continue;
      }
      n = encodeRecord((uint8_t)num(it, "kind"), (uint32_t)num(it, "timeMs"), payload.data(), (int)payload.size(), out);
    }
    else
      continue; // rejected files are the readers' to refuse
    checked++;
    if (!same(out, n, it.bytes))
      bad++;
  }
  return bad;
}

static const golden_frames::Frame *goldenFrame(const golden_frames::Set &s, const std::string &name)
{
  for (int i = 0; i < s.count; i++)
    if (name == s.frames[i].name)
      return &s.frames[i];
  return nullptr;
}

struct BridgeCheck
{
  int checked = 0;
  int bad = 0;
  std::vector<uint8_t> log;      // the encoder's whole log
  std::vector<uint8_t> expected; // the fixture's
  std::vector<uint8_t> eventCodes;
  std::vector<int> frameTypes[3]; // by kind (1 robot, 2 sent)
  std::vector<std::string> order; // kind or event name, in file order
};

// Writes every item of the bridge fixture with the bridge's encoders.
static bool checkBridge(const std::string &dir, BridgeCheck &c)
{
  static golden_frames::Set frames;
  if (!golden_frames::load(__FILE__, frames))
    return false;
  std::vector<Item> items;
  if (!loadItems(dir + "/session_log_bridge.txt", items))
    return false;
  for (const Item &it : items)
  {
    uint8_t out[MAX_RECORD_SIZE];
    int n = 0;
    uint32_t t = (uint32_t)num(it, "timeMs");
    std::string kind = text(it, "kind");
    if (it.tag == "header")
    {
      bool fields = num(it, "writer") == WRITER_BRIDGE && num(it, "protocolVersion") == protocol::VERSION &&
                    num(it, "wallClockKnown") == 0 && num(it, "wallClockMs") == 0;
      std::string id = text(it, "identity");
      n = fields ? encodeBridgeHeader((uint32_t)num(it, "counter"), id.c_str(), out) : 0;
      c.order.push_back("header");
    }
    else if (kind == "robot_frame" || kind == "sent_frame")
    {
      const golden_frames::Frame *g = goldenFrame(frames, text(it, "golden"));
      uint8_t k = kind == "robot_frame" ? KIND_ROBOT_FRAME : KIND_SENT_FRAME;
      if (g)
      {
        n = encodeRecord(k, t, g->bytes, g->length, out);
        c.frameTypes[k].push_back(g->bytes[2]);
      }
      c.order.push_back(kind);
    }
    else if (kind == "bridge_link_counts")
    {
      n = encodeBridgeLinkCounts(t, (uint32_t)num(it, "accepted"), (uint32_t)num(it, "rejected"), out);
      c.order.push_back(kind);
    }
    else if (kind == "event")
    {
      std::string code = text(it, "code");
      std::string mode = text(it, "mode");
      if (code == "bridge_log_started" && (mode == "wifi_drive" || mode == "setup"))
        n = encodeBridgeLogStarted(t, mode == "setup" ? BootMode::Setup : BootMode::WifiDrive,
                                   (uint32_t)num(it, "uptimeMs"), out);
      else if (code == "records_dropped")
        n = encodeRecordsDropped(t, (uint32_t)num(it, "count"), out);
      else if (code == "log_end")
        n = encodeLogEnd(t, out);
      if (n > 0)
        c.eventCodes.push_back(out[RECORD_HEADER_SIZE]);
      c.order.push_back(code);
    }
    c.checked++;
    if (!same(out, n, it.bytes))
      c.bad++;
    if (n > 0)
      c.log.insert(c.log.end(), out, out + n);
    c.expected.insert(c.expected.end(), it.bytes.begin(), it.bytes.end());
  }
  return true;
}

void test_primitives_reproduce_every_common_header_and_record()
{
  int checked = 0;
  int bad = checkCommon(goldenDir(), checked);
  TEST_ASSERT_EQUAL_INT_MESSAGE(0, bad, "session_log_common.txt: items differ (or the file is unreadable)");
  TEST_ASSERT_EQUAL_INT(8, checked); // four headers, four records
}

void test_bridge_encoder_writes_the_bridge_fixture_byte_for_byte()
{
  BridgeCheck c;
  TEST_ASSERT_TRUE_MESSAGE(checkBridge(goldenDir(), c), "cannot read session_log_bridge.txt or protocol_v5.txt");
  TEST_ASSERT_EQUAL_INT(0, c.bad);
  TEST_ASSERT_EQUAL_INT(10, c.checked);
  TEST_ASSERT_EQUAL_size_t(c.expected.size(), c.log.size());
  TEST_ASSERT_EQUAL_MEMORY(c.expected.data(), c.log.data(), c.log.size());

  // The fixture holds what the task names, in file order: a header, the
  // bridge log started event first, received telemetry, pose and
  // diagnostics, a sent command and calibration set, the link counts, a
  // records dropped event and the log end last.
  const char *order[] = {"header",     "bridge_log_started", "robot_frame",        "robot_frame",     "robot_frame",
                         "sent_frame", "sent_frame",         "bridge_link_counts", "records_dropped", "log_end"};
  TEST_ASSERT_EQUAL_size_t(10, c.order.size());
  for (int i = 0; i < 10; i++)
    TEST_ASSERT_EQUAL_STRING(order[i], c.order[i].c_str());
  const std::vector<int> robot = {(int)protocol::FrameType::Telemetry, (int)protocol::FrameType::Pose,
                                  (int)protocol::FrameType::Diagnostics};
  const std::vector<int> sent = {(int)protocol::FrameType::Command, (int)protocol::FrameType::CalibrationSet};
  TEST_ASSERT_TRUE(c.frameTypes[KIND_ROBOT_FRAME] == robot);
  TEST_ASSERT_TRUE(c.frameTypes[KIND_SENT_FRAME] == sent);
}

void test_bridge_writes_no_event_code_below_128_but_8_and_9()
{
  BridgeCheck c;
  TEST_ASSERT_TRUE(checkBridge(goldenDir(), c));
  TEST_ASSERT_EQUAL_size_t(3, c.eventCodes.size());
  for (uint8_t code : c.eventCodes)
    TEST_ASSERT_TRUE(code >= 128 || code == EVENT_RECORDS_DROPPED || code == EVENT_LOG_END);
  // Every event encoder the bridge has.
  uint8_t out[MAX_RECORD_SIZE];
  encodeBridgeLogStarted(0, BootMode::Setup, 1, out);
  TEST_ASSERT_EQUAL_UINT8(EVENT_BRIDGE_LOG_STARTED, out[RECORD_HEADER_SIZE]);
  TEST_ASSERT_TRUE(out[RECORD_HEADER_SIZE] >= 128);
  encodeRecordsDropped(0, 1, out);
  TEST_ASSERT_EQUAL_UINT8(8, out[RECORD_HEADER_SIZE]);
  encodeLogEnd(0, out);
  TEST_ASSERT_EQUAL_UINT8(9, out[RECORD_HEADER_SIZE]);
}

void test_encoders_refuse_bad_input()
{
  uint8_t out[MAX_RECORD_SIZE];
  uint8_t payload[MAX_PAYLOAD + 1] = {};
  TEST_ASSERT_EQUAL_INT(0, encodeRecord(1, 0, payload, MAX_PAYLOAD + 1, out));
  TEST_ASSERT_EQUAL_INT(MAX_RECORD_SIZE, encodeRecord(1, 0, payload, MAX_PAYLOAD, out));
  char longId[MAX_IDENTITY + 2];
  memset(longId, 'x', sizeof(longId) - 1);
  longId[MAX_IDENTITY + 1] = '\0';
  TEST_ASSERT_EQUAL_INT(0, encodeBridgeHeader(1, longId, out));
  longId[MAX_IDENTITY] = '\0';
  TEST_ASSERT_EQUAL_INT(MAX_HEADER_SIZE, encodeBridgeHeader(1, longId, out));
  TEST_ASSERT_EQUAL_INT(0, encodeBridgeHeader(1, "tab\there", out));
  TEST_ASSERT_EQUAL_INT(HEADER_FIXED_SIZE + protocol::CRC_SIZE, encodeBridgeHeader(1, nullptr, out));
}

// A scratch directory holding a copy of @p fixture with one byte of item
// @p index changed; returns false when there are no more items.
static bool mutatedCopy(const std::string &fixture, int index, std::string &dir)
{
  std::string src = goldenDir() + "/" + fixture;
  FILE *in = fopen(src.c_str(), "rb");
  if (!in)
    return false;
  std::vector<std::string> lines;
  static char line[16384];
  while (fgets(line, sizeof(line), in))
    lines.push_back(line);
  fclose(in);
  int seen = 0;
  bool changed = false;
  for (std::string &l : lines)
  {
    bool item = l.rfind("header ", 0) == 0 || l.rfind("record ", 0) == 0;
    if (!item || seen++ != index)
      continue;
    // The bytes field is the third; flip the low bit of its middle byte.
    size_t a = l.find(' ');
    size_t b = l.find(' ', a + 1);
    size_t e = l.find(' ', b + 1);
    size_t at = b + 1 + ((e - b - 1) / 4) * 2 + 1;
    int v = golden_frames::hexDigit(l[at]) ^ 1;
    l[at] = "0123456789abcdef"[v];
    changed = true;
  }
  if (!changed)
    return false;
  const char *tmp = getenv("TMPDIR");
  char path[512];
  snprintf(path, sizeof(path), "%s/spooder_session_log_XXXXXX", tmp && *tmp ? tmp : "/tmp");
  if (!mkdtemp(path))
    return false;
  dir = path;
  FILE *out = fopen((dir + "/" + fixture).c_str(), "wb");
  if (!out)
    return false;
  for (const std::string &l : lines)
    fputs(l.c_str(), out);
  fclose(out);
  return true;
}

static void removeCopy(const std::string &dir, const std::string &fixture)
{
  remove((dir + "/" + fixture).c_str());
  rmdir(dir.c_str());
}

void test_each_check_fails_against_a_fixture_with_one_byte_changed()
{
  int mutated = 0;
  std::string dir;
  for (int i = 0; mutatedCopy("session_log_common.txt", i, dir); i++, mutated++)
  {
    int checked = 0;
    int bad = checkCommon(dir, checked);
    removeCopy(dir, "session_log_common.txt");
    TEST_ASSERT_EQUAL_INT_MESSAGE(1, bad, "a changed common item went unnoticed");
  }
  TEST_ASSERT_EQUAL_INT(8, mutated);
  mutated = 0;
  for (int i = 0; mutatedCopy("session_log_bridge.txt", i, dir); i++, mutated++)
  {
    BridgeCheck c;
    bool read = checkBridge(dir, c);
    removeCopy(dir, "session_log_bridge.txt");
    TEST_ASSERT_TRUE(read);
    TEST_ASSERT_EQUAL_INT_MESSAGE(1, c.bad, "a changed bridge item went unnoticed");
  }
  TEST_ASSERT_EQUAL_INT(10, mutated);
}

int main()
{
  UNITY_BEGIN();
  RUN_TEST(test_primitives_reproduce_every_common_header_and_record);
  RUN_TEST(test_bridge_encoder_writes_the_bridge_fixture_byte_for_byte);
  RUN_TEST(test_bridge_writes_no_event_code_below_128_but_8_and_9);
  RUN_TEST(test_encoders_refuse_bad_input);
  RUN_TEST(test_each_check_fails_against_a_fixture_with_one_byte_changed);
  return UNITY_END();
}
