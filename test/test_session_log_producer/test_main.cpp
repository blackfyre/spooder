// The bridge log's producer and decoder count sampler
// (core/session_log/producer): the gate on an open file, record times
// against the file's start, the roll's boundary, drops counted and written
// in place, at most two sends per record, and the counts sampled on change
// at most once a second.
#include <unity.h>
#include <string.h>
#include <vector>
#include "session_log/producer.h"
#include "../golden_frames.h"

using namespace session_log;

struct Message
{
  std::vector<uint8_t> bytes;
  uint8_t kind() const { return bytes[0]; }
  uint32_t timeMs() const { return getU32(bytes.data() + 3); }
  const uint8_t *payload() const { return bytes.data() + RECORD_HEADER_SIZE; }
  int payloadLength() const { return (int)bytes.size() - RECORD_OVERHEAD; }
  bool isBoundary() const
  {
    Boundary b;
    return parseBoundary(bytes.data(), (int)bytes.size(), b);
  }
  Boundary boundary() const
  {
    Boundary b = {};
    parseBoundary(bytes.data(), (int)bytes.size(), b);
    return b;
  }
  bool isDrop() const { return kind() == KIND_EVENT && payload()[0] == EVENT_RECORDS_DROPPED; }
  uint32_t dropCount() const { return getU32(payload() + 1); }
};

// A sink that accepts unless told to refuse, and keeps what it accepted.
struct FakeSink : Sink
{
  std::vector<Message> sent;
  int calls = 0;
  int refuseNext = 0; // refuse this many calls
  bool refuseAll = false;
  bool lastAccepted = true;
  bool send(const uint8_t *message, int length) override
  {
    calls++;
    if (refuseAll || refuseNext > 0)
    {
      if (refuseNext > 0)
        refuseNext--;
      lastAccepted = false;
      return false;
    }
    // A record's CRC is right.
    if (message[0] != BOUNDARY_TAG)
    {
      int body = length - protocol::CRC_SIZE;
      uint16_t crc = (uint16_t)(message[body] | message[body + 1] << 8);
      TEST_ASSERT_EQUAL_HEX16(protocol::crc16(message, body), crc);
    }
    sent.push_back({std::vector<uint8_t>(message, message + length)});
    lastAccepted = true;
    return true;
  }
};

struct FakeGate : Gate
{
  Publication pub = {false, 0, 0, 0};
  Publication read() override { return pub; }
  void open(uint32_t fileId, uint32_t startMs)
  {
    pub.open = true;
    pub.fileId = fileId;
    pub.startMs = startMs;
  }
};

static FakeSink sink;
static FakeGate gate;

void setUp()
{
  sink = FakeSink();
  gate = FakeGate();
}
void tearDown() {}

static const uint8_t FRAME[] = {0xA5, 0x05, 0x01, 0x00, 0x0E, 0x02, 0x00, 0x32, 0x00, 0x32, 0x2C,
                                0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x74, 0x29};

static bool offer(Producer &p, uint32_t nowMs, uint8_t tag = 0)
{
  uint8_t f[sizeof(FRAME)];
  memcpy(f, FRAME, sizeof(f));
  f[3] = tag; // the sequence byte tells records apart
  return p.offerFrame(KIND_SENT_FRAME, f, sizeof(f), nowMs);
}

void test_nothing_is_encoded_sent_or_counted_while_no_file_is_open()
{
  Producer p(sink, gate);
  for (uint32_t t = 0; t < 1000; t += 20)
    TEST_ASSERT_FALSE(offer(p, t));
  TEST_ASSERT_FALSE(p.offerCounts(1, 2, 1000));
  TEST_ASSERT_EQUAL_INT(0, sink.calls);
  TEST_ASSERT_EQUAL_UINT32(0, p.pendingDrops());
  TEST_ASSERT_EQUAL_UINT32(0, p.droppedTotal());

  // The first frame offered after the file opens is its first record, as
  // offered, and timed from the start.
  gate.open(1, 1000);
  TEST_ASSERT_TRUE(offer(p, 1020, 7));
  TEST_ASSERT_EQUAL_INT(1, (int)sink.sent.size());
  const Message &m = sink.sent[0];
  TEST_ASSERT_EQUAL_UINT8(KIND_SENT_FRAME, m.kind());
  TEST_ASSERT_EQUAL_UINT32(20, m.timeMs());
  TEST_ASSERT_EQUAL_INT((int)sizeof(FRAME), m.payloadLength());
  TEST_ASSERT_EQUAL_UINT8(7, m.payload()[3]);

  // Closed again: nothing, and drops refused while closed are not counted.
  gate.pub.open = false;
  sink.refuseAll = true;
  TEST_ASSERT_FALSE(offer(p, 1040));
  TEST_ASSERT_EQUAL_INT(1, sink.calls);
  TEST_ASSERT_EQUAL_UINT32(0, p.pendingDrops());
}

void test_records_are_timed_from_the_published_start()
{
  Producer p(sink, gate);
  gate.open(1, 5000);
  TEST_ASSERT_TRUE(offer(p, 6234));
  TEST_ASSERT_TRUE(offer(p, 4000)); // before the start: 0
  TEST_ASSERT_EQUAL_UINT32(1234, sink.sent[0].timeMs());
  TEST_ASSERT_EQUAL_UINT32(0, sink.sent[1].timeMs());
  // Across the clock's wrap.
  gate.open(2, 0xFFFFFF00u);
  TEST_ASSERT_TRUE(offer(p, 0x00000100u));
  TEST_ASSERT_EQUAL_UINT32(0x200, sink.sent[2].timeMs());
}

void test_a_roll_sends_the_boundary_then_times_records_from_it()
{
  Producer p(sink, gate);
  gate.open(1, 1000);
  TEST_ASSERT_TRUE(offer(p, 2000, 1));
  gate.pub.rollCount++;
  TEST_ASSERT_TRUE(offer(p, 3000, 2));
  TEST_ASSERT_TRUE(offer(p, 3020, 3));
  TEST_ASSERT_EQUAL_INT(4, (int)sink.sent.size());
  TEST_ASSERT_EQUAL_UINT32(1000, sink.sent[0].timeMs()); // before: the earlier start
  TEST_ASSERT_TRUE(sink.sent[1].isBoundary());
  TEST_ASSERT_EQUAL_UINT32(3000, sink.sent[1].boundary().startMs);
  TEST_ASSERT_EQUAL_UINT32(0, sink.sent[1].boundary().drops);
  TEST_ASSERT_EQUAL_UINT32(0, sink.sent[2].timeMs());
  TEST_ASSERT_EQUAL_UINT8(2, sink.sent[2].payload()[3]);
  TEST_ASSERT_EQUAL_UINT32(20, sink.sent[3].timeMs());
  TEST_ASSERT_EQUAL_UINT32(3000, p.startMs());
}

void test_a_refused_boundary_keeps_the_start_and_is_sent_again()
{
  Producer p(sink, gate);
  gate.open(1, 1000);
  TEST_ASSERT_TRUE(offer(p, 1500, 0));
  gate.pub.rollCount++;
  sink.refuseNext = 1;
  TEST_ASSERT_FALSE(offer(p, 2000, 1));
  TEST_ASSERT_EQUAL_INT(2, sink.calls); // no record after the refused boundary
  TEST_ASSERT_EQUAL_UINT32(1000, p.startMs());
  TEST_ASSERT_EQUAL_UINT32(1, p.pendingDrops());
  TEST_ASSERT_TRUE(offer(p, 2020, 2));
  TEST_ASSERT_EQUAL_INT(3, (int)sink.sent.size());
  TEST_ASSERT_TRUE(sink.sent[1].isBoundary());
  TEST_ASSERT_EQUAL_UINT32(2020, sink.sent[1].boundary().startMs);
  TEST_ASSERT_EQUAL_UINT32(1, sink.sent[1].boundary().drops);
  TEST_ASSERT_FALSE(sink.sent[2].isDrop());
  TEST_ASSERT_EQUAL_UINT32(0, sink.sent[2].timeMs());
  TEST_ASSERT_EQUAL_UINT32(0, p.pendingDrops());
}

void test_pending_drops_ride_on_the_boundary_with_two_sends()
{
  Producer p(sink, gate);
  gate.open(1, 0);
  sink.refuseNext = 3;
  for (int i = 0; i < 3; i++)
    TEST_ASSERT_FALSE(offer(p, 20u * i));
  TEST_ASSERT_EQUAL_UINT32(3, p.pendingDrops());
  gate.pub.rollCount++;
  int before = sink.calls;
  TEST_ASSERT_TRUE(offer(p, 100, 9));
  TEST_ASSERT_EQUAL_INT(2, sink.calls - before);
  TEST_ASSERT_EQUAL_INT(2, (int)sink.sent.size());
  TEST_ASSERT_TRUE(sink.sent[0].isBoundary());
  TEST_ASSERT_EQUAL_UINT32(3, sink.sent[0].boundary().drops);
  TEST_ASSERT_EQUAL_UINT32(3, sink.sent[0].boundary().droppedTotal);
  TEST_ASSERT_EQUAL_UINT32(3, p.droppedTotal()); // kept across the roll
  TEST_ASSERT_FALSE(sink.sent[1].isDrop());
  TEST_ASSERT_EQUAL_UINT8(9, sink.sent[1].payload()[3]);
  TEST_ASSERT_EQUAL_UINT32(0, p.pendingDrops());
  TEST_ASSERT_TRUE(offer(p, 120));
  TEST_ASSERT_EQUAL_INT(3, (int)sink.sent.size());
  TEST_ASSERT_FALSE(sink.sent[2].isDrop());
}

void test_accepted_records_come_out_in_order_with_no_drop_record()
{
  Producer p(sink, gate);
  gate.open(1, 0);
  for (int i = 0; i < 100; i++)
    TEST_ASSERT_TRUE(offer(p, 20u * i, (uint8_t)i));
  TEST_ASSERT_EQUAL_INT(100, (int)sink.sent.size());
  for (int i = 0; i < 100; i++)
  {
    TEST_ASSERT_FALSE(sink.sent[i].isDrop());
    TEST_ASSERT_EQUAL_UINT8(i, sink.sent[i].payload()[3]);
    TEST_ASSERT_EQUAL_UINT32(20u * i, sink.sent[i].timeMs());
  }
}

void test_one_drop_record_with_the_count_precedes_the_next_record()
{
  Producer p(sink, gate);
  gate.open(1, 0);
  TEST_ASSERT_TRUE(offer(p, 0, 0));
  sink.refuseNext = 17;
  for (int i = 1; i <= 17; i++)
    TEST_ASSERT_FALSE(offer(p, 20u * i, (uint8_t)i));
  TEST_ASSERT_EQUAL_UINT32(17, p.droppedTotal());
  TEST_ASSERT_TRUE(offer(p, 400, 18));
  TEST_ASSERT_TRUE(offer(p, 420, 19));
  TEST_ASSERT_EQUAL_INT(4, (int)sink.sent.size());
  TEST_ASSERT_TRUE(sink.sent[1].isDrop());
  TEST_ASSERT_EQUAL_UINT32(17, sink.sent[1].dropCount());
  TEST_ASSERT_EQUAL_UINT32(400, sink.sent[1].timeMs());
  TEST_ASSERT_EQUAL_UINT8(18, sink.sent[2].payload()[3]);
  TEST_ASSERT_FALSE(sink.sent[3].isDrop());
  TEST_ASSERT_EQUAL_UINT32(0, p.pendingDrops());
  TEST_ASSERT_EQUAL_UINT32(17, p.droppedTotal()); // the total stays for the screen
}

void test_a_refused_drop_record_keeps_the_count_rising()
{
  Producer p(sink, gate);
  gate.open(1, 0);
  sink.refuseNext = 5;
  for (int i = 0; i < 5; i++)
    TEST_ASSERT_FALSE(offer(p, 20u * i));
  // The drop record itself refused: one send, the count rises.
  sink.refuseNext = 1;
  int before = sink.calls;
  TEST_ASSERT_FALSE(offer(p, 100));
  TEST_ASSERT_EQUAL_INT(1, sink.calls - before);
  TEST_ASSERT_EQUAL_UINT32(6, p.pendingDrops());
  // Accepted: the drop record with the full count, then the record.
  TEST_ASSERT_TRUE(offer(p, 120));
  TEST_ASSERT_EQUAL_INT(2, (int)sink.sent.size());
  TEST_ASSERT_TRUE(sink.sent[0].isDrop());
  TEST_ASSERT_EQUAL_UINT32(6, sink.sent[0].dropCount());
  TEST_ASSERT_FALSE(sink.sent[1].isDrop());
}

void test_saturation_never_retries_and_counts_every_drop()
{
  Producer p(sink, gate);
  gate.open(1, 0);
  sink.refuseAll = true;
  for (uint32_t i = 0; i < 10000; i++)
  {
    int before = sink.calls;
    if (i == 5000)
      gate.pub.rollCount++; // a roll requested in the middle of it
    TEST_ASSERT_FALSE(offer(p, 20 * i));
    int calls = sink.calls - before;
    // At most two sends, and none after a refusal: with every send refused,
    // exactly one.
    TEST_ASSERT_TRUE(calls >= 1 && calls <= 2);
    TEST_ASSERT_EQUAL_INT(1, calls);
  }
  TEST_ASSERT_EQUAL_UINT32(10000, p.pendingDrops());
  TEST_ASSERT_EQUAL_UINT32(10000, p.droppedTotal());
  TEST_ASSERT_EQUAL_INT(0, (int)sink.sent.size());
}

void test_every_offer_makes_at_most_two_sends_whatever_they_return()
{
  // A sink refusing every third call, with drops pending, a roll and
  // counts: never more than two sends per offer, none after a refusal.
  struct ThirdSink : Sink
  {
    int calls = 0;
    int refusedAt = -1;
    bool send(const uint8_t *, int) override
    {
      calls++;
      if (calls % 3 == 0)
      {
        refusedAt = calls;
        return false;
      }
      return true;
    }
  } third;
  Producer p(third, gate);
  gate.open(1, 0);
  for (uint32_t i = 0; i < 3000; i++)
  {
    if (i % 500 == 0)
      gate.pub.rollCount++;
    int before = third.calls;
    third.refusedAt = -1;
    if (i % 7 == 0)
      p.offerCounts(i, i / 2, 20 * i);
    else
      offer(p, 20 * i);
    int calls = third.calls - before;
    TEST_ASSERT_TRUE(calls <= 2);
    if (third.refusedAt >= 0)
      TEST_ASSERT_EQUAL_INT(third.calls, third.refusedAt); // the refusal was the last send
  }
}

// --- the decoder count sampler ---

static std::vector<Message> counts()
{
  std::vector<Message> out;
  for (const Message &m : sink.sent)
    if (m.kind() == KIND_BRIDGE_LINK_COUNTS)
      out.push_back(m);
  return out;
}

void test_sampler_writes_the_first_offer_after_a_file_starts()
{
  Producer p(sink, gate);
  CountSampler s;
  TEST_ASSERT_FALSE(s.offer(p, 5, 1, 0)); // no file
  gate.open(1, 100);
  TEST_ASSERT_TRUE(s.offer(p, 5, 1, 120));
  std::vector<Message> c = counts();
  TEST_ASSERT_EQUAL_INT(1, (int)c.size());
  TEST_ASSERT_EQUAL_INT(BRIDGE_LINK_COUNTS_SIZE, c[0].payloadLength());
  TEST_ASSERT_EQUAL_UINT32(5, getU32(c[0].payload()));
  TEST_ASSERT_EQUAL_UINT32(1, getU32(c[0].payload() + 4));
  TEST_ASSERT_EQUAL_UINT32(20, c[0].timeMs());
}

void test_sampler_writes_nothing_for_unchanged_counts()
{
  Producer p(sink, gate);
  CountSampler s;
  gate.open(1, 0);
  TEST_ASSERT_TRUE(s.offer(p, 10, 2, 0));
  for (uint32_t t = 20; t <= 10000; t += 20)
    TEST_ASSERT_FALSE(s.offer(p, 10, 2, t));
  TEST_ASSERT_EQUAL_INT(1, (int)counts().size());
}

void test_sampler_writes_changes_at_most_once_a_second()
{
  Producer p(sink, gate);
  CountSampler s;
  gate.open(1, 0);
  TEST_ASSERT_TRUE(s.offer(p, 0, 0, 1000));
  // Changing at every 20 ms offer for 3 s, just after that record.
  for (uint32_t t = 1020; t <= 4000; t += 20)
    s.offer(p, t, t / 100, t);
  std::vector<Message> c = counts();
  TEST_ASSERT_EQUAL_INT(4, (int)c.size());
  for (int i = 1; i <= 3; i++)
  {
    uint32_t at = 1000 + 1000u * i;
    TEST_ASSERT_EQUAL_UINT32(at, c[i].timeMs());
    TEST_ASSERT_EQUAL_UINT32(at, getU32(c[i].payload()));           // that offer's counts
    TEST_ASSERT_EQUAL_UINT32(at / 100, getU32(c[i].payload() + 4)); // that offer's counts
  }
}

void test_sampler_writes_a_change_at_the_first_offer_a_second_on()
{
  Producer p(sink, gate);
  CountSampler s;
  gate.open(1, 0);
  TEST_ASSERT_TRUE(s.offer(p, 1, 0, 500));
  TEST_ASSERT_FALSE(s.offer(p, 2, 0, 1499)); // 999 ms after
  TEST_ASSERT_FALSE(s.offer(p, 2, 0, 1499));
  TEST_ASSERT_TRUE(s.offer(p, 2, 0, 1500));
  TEST_ASSERT_EQUAL_INT(2, (int)counts().size());
}

void test_sampler_restarts_its_baseline_in_a_new_file()
{
  Producer p(sink, gate);
  CountSampler s;
  gate.open(1, 0);
  TEST_ASSERT_TRUE(s.offer(p, 3, 1, 0));
  TEST_ASSERT_FALSE(s.offer(p, 3, 1, 100));
  // The card pulled and another file opened: the same counts are written.
  gate.pub.open = false;
  TEST_ASSERT_FALSE(s.offer(p, 3, 1, 200));
  gate.open(2, 300);
  TEST_ASSERT_TRUE(s.offer(p, 3, 1, 320));
  // A roll: the next file's baseline too.
  gate.pub.rollCount++;
  TEST_ASSERT_TRUE(offer(p, 400)); // the boundary goes with this frame
  TEST_ASSERT_TRUE(s.offer(p, 3, 1, 420));
  std::vector<Message> c = counts();
  TEST_ASSERT_EQUAL_INT(3, (int)c.size());
  TEST_ASSERT_EQUAL_UINT32(20, c[1].timeMs());
  TEST_ASSERT_EQUAL_UINT32(20, c[2].timeMs()); // from the boundary's start, 400
}

void test_a_bad_crc_frame_through_the_real_decoder_is_not_recorded()
{
  static golden_frames::Set golden;
  TEST_ASSERT_TRUE(golden_frames::load(__FILE__, golden));
  const golden_frames::Frame *good = nullptr;
  for (int i = 0; i < golden.count; i++)
    if (strcmp(golden.frames[i].name, "telemetry_calibrate_usb") == 0)
      good = &golden.frames[i];
  TEST_ASSERT_NOT_NULL(good);
  uint8_t bad[protocol::MAX_FRAME_SIZE];
  memcpy(bad, good->bytes, good->length);
  bad[good->length - 1] ^= 0xFF; // one CRC byte changed

  Producer p(sink, gate);
  CountSampler s;
  protocol::Decoder d;
  gate.open(1, 0);
  protocol::Frame f;
  uint32_t now = 0;
  // A poll: push its bytes, record every frame the decoder accepts, then
  // offer the counts.
  auto poll = [&](const uint8_t *bytes, int n)
  {
    for (int i = 0; i < n; i++)
    {
      d.push(bytes[i]);
      while (d.next(f))
        p.offerFrame(KIND_ROBOT_FRAME, d.frameBytes(), d.frameLength(), now);
    }
    s.offer(p, d.validFrames(), d.discardedFrames(), now);
    now += 20;
  };
  poll(nullptr, 0); // the baseline
  poll(good->bytes, good->length);
  poll(bad, good->length);
  poll(good->bytes, good->length);
  while (now <= 1000)
    poll(nullptr, 0);

  TEST_ASSERT_EQUAL_INT(4, (int)sink.sent.size());
  TEST_ASSERT_EQUAL_UINT8(KIND_BRIDGE_LINK_COUNTS, sink.sent[0].kind());
  TEST_ASSERT_EQUAL_UINT32(0, getU32(sink.sent[0].payload() + 4));
  for (int i = 1; i <= 2; i++)
  {
    TEST_ASSERT_EQUAL_UINT8(KIND_ROBOT_FRAME, sink.sent[i].kind());
    TEST_ASSERT_EQUAL_INT(good->length, sink.sent[i].payloadLength());
    TEST_ASSERT_EQUAL_MEMORY(good->bytes, sink.sent[i].payload(), good->length);
  }
  TEST_ASSERT_EQUAL_UINT8(KIND_BRIDGE_LINK_COUNTS, sink.sent[3].kind());
  TEST_ASSERT_EQUAL_UINT32(2, getU32(sink.sent[3].payload()));
  TEST_ASSERT_EQUAL_UINT32(1, getU32(sink.sent[3].payload() + 4)); // one higher
}

// The board's SD_LOG_CORRUPT_TEST injects only copies the decoder rejects
// exactly once, leaving no partial candidate behind.
void test_a_corrupted_copy_is_rejected_once_or_not_offered()
{
  static golden_frames::Set golden;
  TEST_ASSERT_TRUE(golden_frames::load(__FILE__, golden));
  int injected = 0;
  for (int i = 0; i < golden.count; i++)
  {
    const golden_frames::Frame &g = golden.frames[i];
    uint8_t bad[protocol::MAX_FRAME_SIZE];
    bool ok = corruptedCopy(g.bytes, g.length, bad);
    bool marker = false;
    uint8_t copy[protocol::MAX_FRAME_SIZE];
    memcpy(copy, g.bytes, g.length);
    copy[g.length - 1] ^= 0xFF;
    for (int k = 1; k < g.length; k++)
      marker = marker || copy[k] == protocol::START;
    TEST_ASSERT_EQUAL(!marker, ok);
    if (!ok)
      continue;
    TEST_ASSERT_EQUAL_MEMORY(copy, bad, g.length);
    protocol::Decoder d;
    protocol::Frame f;
    for (int k = 0; k < g.length; k++)
    {
      d.push(bad[k]);
      while (d.next(f))
        TEST_FAIL_MESSAGE("a corrupted copy was accepted");
    }
    TEST_ASSERT_EQUAL_UINT32(1, d.discardedFrames());
    TEST_ASSERT_EQUAL_INT(0, d.pending());
    injected++;
  }
  TEST_ASSERT_TRUE(injected > 0);

  // A start marker in the payload: not offered.
  const golden_frames::Frame &g = golden.frames[0];
  TEST_ASSERT_TRUE(g.length > protocol::HEADER_SIZE + protocol::CRC_SIZE);
  uint8_t withMarker[protocol::MAX_FRAME_SIZE];
  memcpy(withMarker, g.bytes, g.length);
  withMarker[protocol::HEADER_SIZE] = protocol::START;
  uint8_t out[protocol::MAX_FRAME_SIZE];
  TEST_ASSERT_FALSE(corruptedCopy(withMarker, g.length, out));
  TEST_ASSERT_FALSE(corruptedCopy(g.bytes, 0, out));
}

int main()
{
  UNITY_BEGIN();
  RUN_TEST(test_nothing_is_encoded_sent_or_counted_while_no_file_is_open);
  RUN_TEST(test_records_are_timed_from_the_published_start);
  RUN_TEST(test_a_roll_sends_the_boundary_then_times_records_from_it);
  RUN_TEST(test_a_refused_boundary_keeps_the_start_and_is_sent_again);
  RUN_TEST(test_pending_drops_ride_on_the_boundary_with_two_sends);
  RUN_TEST(test_accepted_records_come_out_in_order_with_no_drop_record);
  RUN_TEST(test_one_drop_record_with_the_count_precedes_the_next_record);
  RUN_TEST(test_a_refused_drop_record_keeps_the_count_rising);
  RUN_TEST(test_saturation_never_retries_and_counts_every_drop);
  RUN_TEST(test_every_offer_makes_at_most_two_sends_whatever_they_return);
  RUN_TEST(test_sampler_writes_the_first_offer_after_a_file_starts);
  RUN_TEST(test_sampler_writes_nothing_for_unchanged_counts);
  RUN_TEST(test_sampler_writes_changes_at_most_once_a_second);
  RUN_TEST(test_sampler_writes_a_change_at_the_first_offer_a_second_on);
  RUN_TEST(test_sampler_restarts_its_baseline_in_a_new_file);
  RUN_TEST(test_a_bad_crc_frame_through_the_real_decoder_is_not_recorded);
  RUN_TEST(test_a_corrupted_copy_is_rejected_once_or_not_offered);
  return UNITY_END();
}
