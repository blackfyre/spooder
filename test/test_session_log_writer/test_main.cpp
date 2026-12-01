// The bridge log's writer (core/session_log/writer): its states (design D7)
// with a fake card and clock, the write and sync timing, card detect, the
// failures starting a file, and the size limit's split at the producer's
// boundary, driven with the real producer through a fake message buffer.
#include <unity.h>
#include <string.h>
#include <deque>
#include <map>
#include <string>
#include <vector>
#include "session_log/producer.h"
#include "session_log/writer.h"

using namespace session_log;

// --- fakes ---

struct FakeCard : Card
{
  MountResult mountResult = MountResult::Mounted;
  bool present = true; // answers()
  IoResult folderResult = IoResult::Ok;
  IoResult listResult = IoResult::Ok;
  IoResult createResult = IoResult::Ok;
  IoResult writeResult = IoResult::Ok;
  IoResult syncResult = IoResult::Ok;
  uint32_t stallMs = 0;            // the next write holds the writer this long
  uint32_t *clock = nullptr;       // advanced by a stall
  std::vector<std::string> folder; // names already in Spooder/logs
  std::map<std::string, std::vector<uint8_t>> files;
  std::vector<std::string> created; // in order
  std::string current;
  bool mounted = false;
  bool open = false;
  int mounts = 0, unmounts = 0, answered = 0, writes = 0, syncs = 0, closes = 0;
  std::vector<uint32_t> writeTimes, syncTimes;

  MountResult mount() override
  {
    mounts++;
    mounted = mountResult == MountResult::Mounted;
    return mountResult;
  }
  void unmount() override
  {
    unmounts++;
    mounted = false;
  }
  bool answers() override
  {
    answered++;
    return present;
  }
  IoResult makeFolder() override { return folderResult; }
  IoResult list(NameScan &scan) override
  {
    if (listResult != IoResult::Ok)
      return listResult;
    for (const std::string &n : folder)
      scan.add(n.c_str());
    return IoResult::Ok;
  }
  IoResult createNew(const char *name) override
  {
    TEST_ASSERT_TRUE(mounted);
    if (createResult != IoResult::Ok)
      return createResult;
    for (const std::string &n : folder)
      TEST_ASSERT_TRUE_MESSAGE(n != name, "an existing file was opened");
    folder.push_back(name);
    created.push_back(name);
    current = name;
    files[name];
    open = true;
    return IoResult::Ok;
  }
  IoResult write(const uint8_t *data, int length) override
  {
    TEST_ASSERT_TRUE(open);
    writes++;
    if (clock)
    {
      writeTimes.push_back(*clock);
      *clock += stallMs;
    }
    stallMs = 0;
    if (writeResult != IoResult::Ok)
      return writeResult;
    files[current].insert(files[current].end(), data, data + length);
    return IoResult::Ok;
  }
  IoResult sync() override
  {
    syncs++;
    if (clock)
      syncTimes.push_back(*clock);
    return syncResult;
  }
  void close() override
  {
    closes++;
    open = false;
  }
};

// The writer's publication, the producer's gate and the message buffer
// (FreeRTOS counts each message with a 4-byte length).
struct Shared : Gate, Publisher, Sink
{
  Publication pub = {false, 0, 0, 0};
  std::deque<std::vector<uint8_t>> queue;
  int capacity = 32 * 1024;
  int used = 0;
  int opens = 0, closes = 0, rolls = 0;

  Publication read() override { return pub; }
  void publishOpen(uint32_t fileId, uint32_t startMs) override
  {
    queue.clear();
    used = 0;
    pub.open = true;
    pub.fileId = fileId;
    pub.startMs = startMs;
    opens++;
  }
  void publishClosed() override
  {
    pub.open = false;
    closes++;
  }
  void requestRoll() override
  {
    pub.rollCount++;
    rolls++;
  }
  bool send(const uint8_t *message, int length) override
  {
    if (used + length + 4 > capacity)
      return false;
    queue.emplace_back(message, message + length);
    used += length + 4;
    return true;
  }
  bool pop(std::vector<uint8_t> &out)
  {
    if (queue.empty())
      return false;
    out = queue.front();
    queue.pop_front();
    used -= (int)out.size() + 4;
    return true;
  }
};

struct Rig
{
  FakeCard card;
  Shared shared;
  uint8_t staging[STAGING_SIZE];
  Writer writer;
  Producer producer;
  uint32_t now = 0;
  CardDetect detect = CardDetect::Unknown;

  Rig(BootMode mode = BootMode::WifiDrive)
      : writer(card, shared, Config{mode, "v1.2.3-test", staging}), producer(shared, shared)
  {
    card.clock = &now;
  }
  void drain()
  {
    std::vector<uint8_t> m;
    while (shared.pop(m))
      writer.take(m.data(), (int)m.size(), now);
  }
  void poll() { writer.poll(now, detect); }
  // One 20 ms period: the writer's poll and drain.
  void step()
  {
    poll();
    drain();
    now += 20;
  }
  void runFor(uint32_t ms)
  {
    uint32_t end = now + ms;
    while (now < end)
      step();
  }
};

// --- a reader for the files the fake card holds ---

struct Rec
{
  uint8_t kind;
  uint32_t timeMs;
  std::vector<uint8_t> payload;
  bool isEvent(uint8_t code) const { return kind == KIND_EVENT && !payload.empty() && payload[0] == code; }
};

struct Parsed
{
  bool headerOk = false;
  uint8_t writer = 0;
  uint32_t counter = 0;
  std::vector<Rec> records;
  bool clean = false; // every byte read as whole records
};

static uint16_t le16(const uint8_t *p)
{
  return (uint16_t)(p[0] | p[1] << 8);
}

static Parsed parse(const std::vector<uint8_t> &b)
{
  Parsed out;
  if (b.size() < (size_t)HEADER_FIXED_SIZE + 2 || memcmp(b.data(), "SPLG", 4) != 0)
    return out;
  size_t h = HEADER_FIXED_SIZE + b[20];
  if (b.size() < h + 2 || le16(&b[h]) != protocol::crc16(b.data(), (int)h))
    return out;
  out.headerOk = true;
  out.writer = b[5];
  out.counter = getU32(&b[8]);
  size_t at = h + 2;
  while (at + RECORD_OVERHEAD <= b.size())
  {
    int n = le16(&b[at + 1]);
    if (at + RECORD_OVERHEAD + n > b.size())
      break;
    size_t body = at + RECORD_HEADER_SIZE + n;
    if (le16(&b[body]) != protocol::crc16(&b[at], (int)(body - at)))
      break;
    Rec r;
    r.kind = b[at];
    r.timeMs = getU32(&b[at + 3]);
    r.payload.assign(b.begin() + at + RECORD_HEADER_SIZE, b.begin() + body);
    out.records.push_back(r);
    at = body + 2;
  }
  out.clean = at == b.size();
  return out;
}

// A test frame: 21 bytes with a 32-bit tag at [4..8].
static bool offerTagged(Rig &r, uint32_t tag)
{
  uint8_t f[21] = {0xA5, 0x05, 0x01};
  putU32(f + 4, tag);
  return r.producer.offerFrame(KIND_SENT_FRAME, f, sizeof(f), r.now);
}

static uint32_t tagOf(const Rec &rec)
{
  return getU32(rec.payload.data() + 4);
}

void setUp() {}
void tearDown() {}

// --- NoCard and probing ---

void test_no_card_probes_at_once_then_every_second()
{
  Rig r;
  r.card.mountResult = MountResult::NoCard;
  r.runFor(3000);
  TEST_ASSERT_EQUAL_INT(3, r.card.mounts); // 0, 1000, 2000
  TEST_ASSERT_TRUE(r.writer.state() == State::NoCard);
  TEST_ASSERT_EQUAL_INT(0, r.shared.opens);
  // Frames offered without a card are neither sent nor counted.
  for (int i = 0; i < 10; i++)
    TEST_ASSERT_FALSE(offerTagged(r, i));
  TEST_ASSERT_EQUAL_UINT32(0, r.producer.droppedTotal());
  TEST_ASSERT_TRUE(r.shared.queue.empty());
}

void test_a_card_starts_the_next_numbered_file_with_header_and_event_128()
{
  Rig r(BootMode::Setup);
  r.card.folder = {"bridge-000003.splog", "bridge-000012.splog", "handheld-000050.splog"};
  r.now = 12500;
  r.step();
  TEST_ASSERT_TRUE(r.writer.state() == State::Recording);
  TEST_ASSERT_EQUAL_STRING("bridge-000013.splog", r.card.current.c_str());
  TEST_ASSERT_EQUAL_UINT32(13, r.writer.view(DropCounts{}).session);
  TEST_ASSERT_EQUAL_INT(1, r.shared.opens);
  TEST_ASSERT_EQUAL_UINT32(12500, r.shared.pub.startMs);
  TEST_ASSERT_TRUE(r.card.syncs >= 1);
  Parsed p = parse(r.card.files["bridge-000013.splog"]);
  TEST_ASSERT_TRUE(p.headerOk && p.clean);
  TEST_ASSERT_EQUAL_UINT8(WRITER_BRIDGE, p.writer);
  TEST_ASSERT_EQUAL_UINT32(13, p.counter);
  TEST_ASSERT_EQUAL_INT(1, (int)p.records.size());
  const Rec &e = p.records[0];
  TEST_ASSERT_TRUE(e.isEvent(EVENT_BRIDGE_LOG_STARTED));
  TEST_ASSERT_EQUAL_UINT32(0, e.timeMs);
  TEST_ASSERT_EQUAL_UINT8((uint8_t)BootMode::Setup, e.payload[1]);
  TEST_ASSERT_EQUAL_UINT32(12500, getU32(&e.payload[2]));
  TEST_ASSERT_EQUAL_UINT32((uint32_t)r.card.files["bridge-000013.splog"].size(), r.writer.view(DropCounts{}).fileBytes);
}

void test_command_frames_recorded_after_event_128_every_20ms()
{
  Rig r;
  r.step(); // the file opens
  // 500 command frames, one per 20 ms period, the first offered after the
  // file opened.
  for (uint32_t i = 0; i < 500; i++)
  {
    TEST_ASSERT_TRUE(offerTagged(r, i));
    r.step();
  }
  r.runFor(2100); // written and synced
  Parsed p = parse(r.card.files["bridge-000001.splog"]);
  TEST_ASSERT_TRUE(p.headerOk && p.clean);
  TEST_ASSERT_EQUAL_INT(501, (int)p.records.size());
  TEST_ASSERT_TRUE(p.records[0].isEvent(EVENT_BRIDGE_LOG_STARTED));
  for (uint32_t i = 0; i < 500; i++)
  {
    const Rec &rec = p.records[1 + i];
    TEST_ASSERT_EQUAL_UINT8(KIND_SENT_FRAME, rec.kind);
    TEST_ASSERT_EQUAL_UINT32(i, tagOf(rec));
    TEST_ASSERT_EQUAL_UINT32(20 + 20 * i, rec.timeMs);
  }
}

void test_unusable_card_is_an_error_and_never_mounted_again_until_gone()
{
  Rig r;
  r.card.mountResult = MountResult::Unusable;
  r.step();
  TEST_ASSERT_TRUE(r.writer.state() == State::CardError);
  r.runFor(10000);
  TEST_ASSERT_EQUAL_INT(1, r.card.mounts);
  TEST_ASSERT_TRUE(r.card.answered >= 9); // asked every second
  // Removed: the next probe a second later.
  r.card.present = false;
  r.card.mountResult = MountResult::Mounted;
  r.runFor(1000);
  TEST_ASSERT_TRUE(r.writer.state() == State::NoCard);
  r.card.present = true;
  r.runFor(1100);
  TEST_ASSERT_TRUE(r.writer.state() == State::Recording);
  TEST_ASSERT_EQUAL_INT(2, r.card.mounts);
}

void test_names_used_up_never_starts_a_file()
{
  Rig r;
  r.card.folder = {"bridge-999999.splog"};
  r.runFor(5000);
  TEST_ASSERT_TRUE(r.writer.state() == State::NamesUsedUp);
  TEST_ASSERT_EQUAL_INT(1, r.card.mounts);
  TEST_ASSERT_TRUE(r.card.created.empty());
  TEST_ASSERT_FALSE(r.card.mounted);
  r.card.present = false;
  r.runFor(1000);
  TEST_ASSERT_TRUE(r.writer.state() == State::NoCard);
}

// --- failures starting a file ---

enum class Step
{
  Folder,
  List,
  Create,
  Header,
  Sync,
};

static State startFailure(Step step, IoResult result, bool present, int &mounts, int &creates)
{
  Rig r;
  r.card.present = present;
  switch (step)
  {
  case Step::Folder:
    r.card.folderResult = result;
    break;
  case Step::List:
    r.card.listResult = result;
    break;
  case Step::Create:
    r.card.createResult = result;
    break;
  case Step::Header:
    r.card.writeResult = result;
    break;
  case Step::Sync:
    r.card.syncResult = result;
    break;
  }
  r.step();
  State s = r.writer.state();
  TEST_ASSERT_FALSE(r.card.mounted);
  TEST_ASSERT_FALSE(r.card.open);
  TEST_ASSERT_FALSE(r.shared.pub.open);
  // While the card answers, it is not retried.
  r.runFor(10000);
  mounts = r.card.mounts;
  creates = (int)r.card.created.size();
  return s;
}

void test_a_file_that_cannot_be_started()
{
  const Step steps[] = {Step::Folder, Step::List, Step::Create, Step::Header, Step::Sync};
  for (Step st : steps)
  {
    int mounts = 0, creates = 0;
    TEST_ASSERT_TRUE(startFailure(st, IoResult::NoSpace, true, mounts, creates) == State::Full);
    TEST_ASSERT_EQUAL_INT(1, mounts);
    // Full whether or not the card still answers; once it no longer does,
    // it is probed again.
    TEST_ASSERT_TRUE(startFailure(st, IoResult::NoSpace, false, mounts, creates) == State::Full);
    TEST_ASSERT_TRUE(mounts > 1);
    TEST_ASSERT_TRUE(startFailure(st, IoResult::Failed, true, mounts, creates) == State::CardError);
    TEST_ASSERT_EQUAL_INT(1, mounts);
    TEST_ASSERT_TRUE(creates <= 1);
    // The card gone: NoCard, probing again every second.
    TEST_ASSERT_TRUE(startFailure(st, IoResult::Failed, false, mounts, creates) == State::NoCard);
    TEST_ASSERT_TRUE(mounts >= 10);
  }
}

// --- Recording ---

void test_writes_at_a_full_block_or_a_second_and_syncs_every_two_seconds()
{
  Rig r;
  r.step();
  int writes = r.card.writes;
  // A few records: nothing written before a second has passed.
  for (int i = 0; i < 10; i++)
  {
    offerTagged(r, i);
    r.step();
  }
  TEST_ASSERT_EQUAL_INT(writes, r.card.writes);
  r.runFor(1000);
  TEST_ASSERT_EQUAL_INT(writes + 1, r.card.writes);
  // A full block is written at once.
  writes = r.card.writes;
  for (int i = 0; i < STAGING_SIZE / 30 + 1; i++)
    offerTagged(r, i);
  r.drain();
  TEST_ASSERT_EQUAL_INT(writes + 1, r.card.writes);
  // Steady records for 20 s: no gap between writes over 1 s, between syncs
  // over 2 s.
  r.card.writeTimes.clear();
  r.card.syncTimes.clear();
  for (int i = 0; i < 1000; i++)
  {
    offerTagged(r, i);
    r.step();
  }
  for (size_t i = 1; i < r.card.writeTimes.size(); i++)
    TEST_ASSERT_TRUE(r.card.writeTimes[i] - r.card.writeTimes[i - 1] <= WRITE_INTERVAL_MS);
  TEST_ASSERT_TRUE(r.card.syncTimes.size() >= 9);
  for (size_t i = 1; i < r.card.syncTimes.size(); i++)
    TEST_ASSERT_TRUE(r.card.syncTimes[i] - r.card.syncTimes[i - 1] <= SYNC_INTERVAL_MS);
}

void test_a_one_second_stall_drops_nothing_and_keeps_the_timing()
{
  Rig r;
  r.step();
  uint32_t tag = 0;
  uint32_t stallAt = 0;
  // Records as the link makes them (about 126 a second: here six per
  // period); the writer drains between periods unless the card holds it.
  for (int period = 0; period < 500; period++)
  {
    for (int k = 0; k < 6; k++)
      TEST_ASSERT_TRUE(offerTagged(r, tag++));
    if (period == 200)
    {
      r.card.stallMs = 1000; // the next write holds the writer for 1 s
      stallAt = r.now;
    }
    uint32_t before = r.now;
    r.poll();
    r.drain();
    if (r.now != before)
    {
      // The writer was held: the link went on offering every 20 ms.
      uint32_t after = r.now;
      for (uint32_t t = before + 20; t < after; t += 20)
      {
        r.now = t;
        for (int k = 0; k < 6; k++)
          TEST_ASSERT_TRUE(offerTagged(r, tag++));
      }
      r.now = after;
      r.drain();
    }
    r.now += 20;
  }
  r.runFor(2100);
  TEST_ASSERT_TRUE(stallAt > 0);
  TEST_ASSERT_EQUAL_UINT32(0, r.producer.droppedTotal());
  Parsed p = parse(r.card.files["bridge-000001.splog"]);
  TEST_ASSERT_TRUE(p.clean);
  TEST_ASSERT_EQUAL_INT((int)tag + 1, (int)p.records.size());
  for (uint32_t i = 0; i < tag; i++)
    TEST_ASSERT_EQUAL_UINT32(i, tagOf(p.records[1 + i]));
  // After the stall the cadence is kept: write gaps within 1 s and sync gaps
  // within 2 s, the stall itself aside.
  for (size_t i = 1; i < r.card.writeTimes.size(); i++)
    if (r.card.writeTimes[i - 1] > stallAt + 1000)
      TEST_ASSERT_TRUE(r.card.writeTimes[i] - r.card.writeTimes[i - 1] <= WRITE_INTERVAL_MS);
  for (size_t i = 1; i < r.card.syncTimes.size(); i++)
    if (r.card.syncTimes[i - 1] > stallAt + 1000)
      TEST_ASSERT_TRUE(r.card.syncTimes[i] - r.card.syncTimes[i - 1] <= SYNC_INTERVAL_MS);
}

void test_a_short_write_syncs_closes_and_shows_full()
{
  Rig r;
  r.step();
  for (int i = 0; i < 50; i++)
  {
    offerTagged(r, i);
    r.step();
  }
  r.runFor(1000);
  size_t kept = r.card.files["bridge-000001.splog"].size();
  int syncs = r.card.syncs;
  r.card.writeResult = IoResult::NoSpace;
  offerTagged(r, 99);
  r.runFor(1100);
  TEST_ASSERT_TRUE(r.writer.state() == State::Full);
  TEST_ASSERT_EQUAL_INT(syncs + 1, r.card.syncs); // what was written made durable
  TEST_ASSERT_FALSE(r.card.open);
  TEST_ASSERT_FALSE(r.card.mounted);
  TEST_ASSERT_FALSE(r.shared.pub.open);
  TEST_ASSERT_EQUAL_size_t(kept, r.card.files["bridge-000001.splog"].size());
  TEST_ASSERT_TRUE(parse(r.card.files["bridge-000001.splog"]).clean);
  // Never mounted again while it answers; removal returns to NoCard.
  int mounts = r.card.mounts;
  r.runFor(10000);
  TEST_ASSERT_EQUAL_INT(mounts, r.card.mounts);
  r.card.present = false;
  r.runFor(1000);
  TEST_ASSERT_TRUE(r.writer.state() == State::NoCard);
}

static State afterFailure(bool syncFails, bool present)
{
  Rig r;
  r.step();
  offerTagged(r, 1);
  r.step();
  r.card.present = present;
  if (syncFails)
    r.card.syncResult = IoResult::Failed;
  else
    r.card.writeResult = IoResult::Failed;
  r.runFor(2100);
  TEST_ASSERT_FALSE(r.card.open);
  TEST_ASSERT_FALSE(r.card.mounted);
  TEST_ASSERT_FALSE(r.shared.pub.open);
  TEST_ASSERT_FALSE(offerTagged(r, 2)); // nothing queued once closed
  return r.writer.state();
}

void test_a_failed_write_or_sync_with_the_card_answering_or_not()
{
  TEST_ASSERT_TRUE(afterFailure(false, true) == State::CardError);
  TEST_ASSERT_TRUE(afterFailure(false, false) == State::NoCard);
  TEST_ASSERT_TRUE(afterFailure(true, true) == State::CardError);
  TEST_ASSERT_TRUE(afterFailure(true, false) == State::NoCard);
}

void test_a_card_put_back_gets_the_next_number()
{
  Rig r;
  r.step();
  offerTagged(r, 1);
  r.step();
  r.card.present = false;
  r.card.writeResult = IoResult::Failed;
  r.card.mountResult = MountResult::NoCard;
  r.runFor(3000);
  TEST_ASSERT_TRUE(r.writer.state() == State::NoCard);
  r.card.present = true;
  r.card.writeResult = IoResult::Ok;
  r.card.mountResult = MountResult::Mounted;
  r.runFor(1100);
  TEST_ASSERT_TRUE(r.writer.state() == State::Recording);
  TEST_ASSERT_EQUAL_STRING("bridge-000002.splog", r.card.current.c_str());
  TEST_ASSERT_EQUAL_INT(2, r.shared.opens);
  TEST_ASSERT_NOT_EQUAL(1, (int)r.shared.pub.fileId);
  // The first frame after the new file opened is timed from its start.
  uint32_t at = r.now;
  TEST_ASSERT_TRUE(offerTagged(r, 7));
  r.drain();
  r.runFor(1100);
  Parsed p = parse(r.card.files["bridge-000002.splog"]);
  TEST_ASSERT_EQUAL_INT(2, (int)p.records.size());
  TEST_ASSERT_EQUAL_UINT32(at - r.shared.pub.startMs, p.records[1].timeMs);
  TEST_ASSERT_TRUE(p.records[1].timeMs < 1000);
}

void test_the_view_shows_the_producers_drops_while_recording()
{
  Rig r;
  r.step();
  r.shared.capacity = 0; // the buffer refuses everything
  for (int i = 0; i < 25; i++)
    TEST_ASSERT_FALSE(offerTagged(r, i));
  View v = r.writer.view(r.producer.dropCounts());
  TEST_ASSERT_TRUE(v.state == State::Recording);
  TEST_ASSERT_EQUAL_UINT32(1, v.session);
  TEST_ASSERT_EQUAL_UINT32(25, v.drops);
  r.card.present = false;
  r.card.writeResult = IoResult::Failed;
  r.card.mountResult = MountResult::NoCard;
  r.shared.capacity = 32 * 1024;
  offerTagged(r, 99);
  r.runFor(1100);
  TEST_ASSERT_TRUE(r.writer.state() == State::NoCard);
  TEST_ASSERT_EQUAL_UINT32(0, r.writer.view(r.producer.dropCounts()).drops);
}

void test_the_view_keeps_drops_with_the_file_across_a_roll()
{
  Rig r;
  r.step();
  // Three drops in the first file, then a roll requested.
  r.shared.capacity = 0;
  for (int i = 0; i < 3; i++)
    TEST_ASSERT_FALSE(offerTagged(r, i));
  r.shared.capacity = 32 * 1024;
  r.shared.requestRoll();
  TEST_ASSERT_TRUE(offerTagged(r, 10)); // the boundary goes first
  // Not yet read by the writer: the view is still the first file's.
  View v = r.writer.view(r.producer.dropCounts());
  TEST_ASSERT_EQUAL_UINT32(1, v.session);
  TEST_ASSERT_EQUAL_UINT32(3, v.drops);
  // A record of the next file refused before the writer reads the
  // boundary: not counted against the first file.
  int capacity = r.shared.capacity;
  r.shared.capacity = 0;
  TEST_ASSERT_FALSE(offerTagged(r, 11));
  r.shared.capacity = capacity;
  v = r.writer.view(r.producer.dropCounts());
  TEST_ASSERT_EQUAL_UINT32(1, v.session);
  TEST_ASSERT_EQUAL_UINT32(3, v.drops);
  // Read: the second file, with only its own drop.
  r.drain();
  v = r.writer.view(r.producer.dropCounts());
  TEST_ASSERT_EQUAL_UINT32(2, v.session);
  TEST_ASSERT_EQUAL_UINT32(1, v.drops);
  r.shared.capacity = 0;
  TEST_ASSERT_FALSE(offerTagged(r, 12));
  TEST_ASSERT_EQUAL_UINT32(2, r.writer.view(r.producer.dropCounts()).drops);
}

// --- card detect ---

void test_card_detect_insertion_probes_at_once_and_absence_stops_probing()
{
  Rig r;
  r.detect = CardDetect::Absent;
  r.runFor(5000);
  TEST_ASSERT_EQUAL_INT(0, r.card.mounts);
  r.now += 130; // between whole seconds
  r.detect = CardDetect::Present;
  r.step();
  TEST_ASSERT_EQUAL_INT(1, r.card.mounts);
  TEST_ASSERT_TRUE(r.writer.state() == State::Recording);
}

void test_card_detect_removal_ends_the_file_at_once()
{
  Rig r;
  r.detect = CardDetect::Present;
  r.step();
  offerTagged(r, 1);
  r.step();
  int writes = r.card.writes;
  r.detect = CardDetect::Absent;
  r.step();
  TEST_ASSERT_TRUE(r.writer.state() == State::NoCard);
  TEST_ASSERT_FALSE(r.card.open);
  TEST_ASSERT_FALSE(r.card.mounted);
  TEST_ASSERT_FALSE(r.shared.pub.open);
  TEST_ASSERT_EQUAL_INT(writes, r.card.writes); // no write to a card that is gone
  r.runFor(5000);
  TEST_ASSERT_EQUAL_INT(1, r.card.mounts);
}

void test_card_detect_unknown_falls_back_to_probing()
{
  Rig r;
  r.card.mountResult = MountResult::NoCard;
  r.detect = CardDetect::Absent;
  r.runFor(2000);
  TEST_ASSERT_EQUAL_INT(0, r.card.mounts);
  r.detect = CardDetect::Unknown; // a failed read
  r.runFor(3000);
  TEST_ASSERT_EQUAL_INT(3, r.card.mounts);
}

void test_card_detect_present_keeps_a_full_card_unmounted_and_absent_frees_it()
{
  Rig r;
  r.detect = CardDetect::Present;
  r.card.folderResult = IoResult::NoSpace;
  r.step();
  TEST_ASSERT_TRUE(r.writer.state() == State::Full);
  r.runFor(5000);
  TEST_ASSERT_EQUAL_INT(1, r.card.mounts);
  r.detect = CardDetect::Absent;
  r.step();
  TEST_ASSERT_TRUE(r.writer.state() == State::NoCard);
  r.card.folderResult = IoResult::Ok;
  r.detect = CardDetect::Present;
  r.step();
  TEST_ASSERT_EQUAL_INT(2, r.card.mounts);
  TEST_ASSERT_TRUE(r.writer.state() == State::Recording);
}

void test_card_detect_disabled_inserted_card_starts_at_the_next_probe()
{
  Rig r; // card detect disabled: always Unknown
  r.card.mountResult = MountResult::NoCard;
  r.runFor(2500); // probes at 0, 1000 and 2000
  TEST_ASSERT_EQUAL_INT(3, r.card.mounts);
  r.card.mountResult = MountResult::Mounted; // inserted at 2500
  while (r.writer.state() != State::Recording && r.now < 5000)
    r.step();
  TEST_ASSERT_EQUAL_INT(4, r.card.mounts);
  TEST_ASSERT_EQUAL_UINT32(3000 + 20, r.now); // the probe at 3000, not at once
}

// --- the size limit ---

void test_the_size_limit_splits_at_the_boundary_with_nothing_lost()
{
  static Rig r; // large: the staging block and a 64 MiB file
  r.now = 7000;
  r.step();
  TEST_ASSERT_TRUE(r.writer.state() == State::Recording);
  uint32_t start1 = r.shared.pub.startMs;

  // Fill the file directly to just under the roll threshold, the staging
  // block nearly full, with large records the writer takes as they come.
  static uint8_t filler[MAX_RECORD_SIZE];
  static uint8_t payload[MAX_PAYLOAD];
  // First to THRESHOLD - 4056, written out by a 1 s partial write, so that
  // the staging block then fills from empty and holds about 4 KiB when the
  // threshold is crossed (the worst case the reserve is for).
  auto fillTo = [&](uint32_t target)
  {
    while (target - r.writer.view(DropCounts{}).fileBytes > 2u * MAX_RECORD_SIZE)
      r.writer.take(filler, encodeRecord(200, 0, payload, MAX_PAYLOAD, filler), r.now);
    int remaining = (int)(target - r.writer.view(DropCounts{}).fileBytes);
    if (remaining > MAX_RECORD_SIZE)
    {
      int a = remaining / 2 - RECORD_OVERHEAD;
      r.writer.take(filler, encodeRecord(200, 0, payload, a, filler), r.now);
      remaining -= a + RECORD_OVERHEAD;
    }
    r.writer.take(filler, encodeRecord(200, 0, payload, remaining - RECORD_OVERHEAD, filler), r.now);
    TEST_ASSERT_EQUAL_UINT32(target, r.writer.view(DropCounts{}).fileBytes);
  };
  fillTo(ROLL_THRESHOLD - 4056);
  r.now += WRITE_INTERVAL_MS;
  r.poll(); // the partial write
  TEST_ASSERT_EQUAL_size_t(ROLL_THRESHOLD - 4056, r.card.files["bridge-000001.splog"].size());
  fillTo(ROLL_THRESHOLD - 60);
  TEST_ASSERT_EQUAL_INT(0, r.shared.rolls);
  TEST_ASSERT_TRUE(r.writer.view(DropCounts{}).fileBytes < ROLL_THRESHOLD);

  // The link fills the message buffer while the writer is held: the last
  // offers are refused and counted.
  uint32_t tag = 0;
  std::vector<uint32_t> accepted;
  // (A drop record may still fit where a frame record does not, so the
  // pending count can fall back before it settles.)
  for (int i = 0; i < 5000 && r.producer.pendingDrops() < 3; i++)
  {
    if (offerTagged(r, tag))
      accepted.push_back(tag);
    tag++;
    r.now += 1;
  }
  TEST_ASSERT_EQUAL_UINT32(3, r.producer.pendingDrops());
  // The writer takes the first queued records: the roll is requested with
  // the buffer still full and the staging block part full.
  std::vector<uint8_t> m;
  for (int i = 0; i < 4 && r.shared.rolls == 0 && r.shared.pop(m); i++)
    r.writer.take(m.data(), (int)m.size(), r.now);
  TEST_ASSERT_EQUAL_INT(1, r.shared.rolls);
  TEST_ASSERT_TRUE(r.shared.used > 32 * 1024 - 4 * 40);
  uint32_t staged = r.writer.view(DropCounts{}).fileBytes - (uint32_t)r.card.files["bridge-000001.splog"].size();
  TEST_ASSERT_TRUE(staged > STAGING_SIZE - 64);

  // The next record carries the boundary (with the 3 drops); then normal
  // running until well into the next file.
  r.now += 20;
  uint32_t boundaryAt = r.now;
  TEST_ASSERT_TRUE(offerTagged(r, tag));
  accepted.push_back(tag++);
  TEST_ASSERT_EQUAL_UINT32(boundaryAt, r.producer.startMs());
  TEST_ASSERT_EQUAL_UINT32(0, r.producer.pendingDrops());
  std::vector<uint32_t> offeredAt(tag + 200, 0);
  offeredAt[tag - 1] = boundaryAt;
  for (int i = 0; i < 200; i++)
  {
    r.step();
    offeredAt[tag] = r.now;
    TEST_ASSERT_TRUE(offerTagged(r, tag));
    accepted.push_back(tag++);
  }
  r.runFor(2100);

  TEST_ASSERT_EQUAL_INT(2, (int)r.card.created.size());
  TEST_ASSERT_EQUAL_STRING("bridge-000001.splog", r.card.created[0].c_str());
  TEST_ASSERT_EQUAL_STRING("bridge-000002.splog", r.card.created[1].c_str());
  const std::vector<uint8_t> &f1 = r.card.files["bridge-000001.splog"];
  const std::vector<uint8_t> &f2 = r.card.files["bridge-000002.splog"];
  TEST_ASSERT_TRUE(f1.size() <= MAX_FILE_BYTES);
  Parsed p1 = parse(f1), p2 = parse(f2);
  TEST_ASSERT_TRUE(p1.headerOk && p1.clean && p2.headerOk && p2.clean);
  TEST_ASSERT_EQUAL_UINT32(1, p1.counter);
  TEST_ASSERT_EQUAL_UINT32(2, p2.counter);

  // The first file: every record queued before the boundary, then the drops
  // and the log end at the boundary's time on its clock.
  std::vector<uint32_t> tags1, tags2;
  for (const Rec &rec : p1.records)
    if (rec.kind == KIND_SENT_FRAME)
      tags1.push_back(tagOf(rec));
  size_t n1 = p1.records.size();
  TEST_ASSERT_TRUE(p1.records[n1 - 2].isEvent(EVENT_RECORDS_DROPPED));
  TEST_ASSERT_EQUAL_UINT32(3, getU32(&p1.records[n1 - 2].payload[1]));
  TEST_ASSERT_TRUE(p1.records[n1 - 1].isEvent(EVENT_LOG_END));
  TEST_ASSERT_EQUAL_UINT32(boundaryAt - start1, p1.records[n1 - 2].timeMs);
  TEST_ASSERT_EQUAL_UINT32(boundaryAt - start1, p1.records[n1 - 1].timeMs);
  TEST_ASSERT_EQUAL_UINT32(start1 + p1.records[n1 - 1].timeMs, boundaryAt);

  // The second file: event 128 at 0 carrying the boundary's start, no drop
  // record, records timed from that start.
  TEST_ASSERT_TRUE(p2.records[0].isEvent(EVENT_BRIDGE_LOG_STARTED));
  TEST_ASSERT_EQUAL_UINT32(0, p2.records[0].timeMs);
  TEST_ASSERT_EQUAL_UINT32(boundaryAt, getU32(&p2.records[0].payload[2]));
  for (const Rec &rec : p2.records)
  {
    TEST_ASSERT_FALSE(rec.isEvent(EVENT_RECORDS_DROPPED));
    if (rec.kind == KIND_SENT_FRAME)
    {
      tags2.push_back(tagOf(rec));
      TEST_ASSERT_EQUAL_UINT32(offeredAt[tagOf(rec)] - boundaryAt, rec.timeMs);
    }
  }
  // Together: every accepted record once, in order, split at the boundary.
  std::vector<uint32_t> all(tags1);
  all.insert(all.end(), tags2.begin(), tags2.end());
  TEST_ASSERT_TRUE(all == accepted);
  TEST_ASSERT_EQUAL_UINT32(accepted[accepted.size() - 201], tags2.front());
}

// Robot frames at full rate (spec: bridge-sd-log "Robot frames at full
// rate"): 60 s of telemetry, pose and diagnostics sized frames, about 75 a
// second, beside a command frame every 20 ms; every robot frame is in the
// file once, in order, byte for byte, timed when it was offered.
void test_robot_frames_at_full_rate_for_60_seconds_byte_for_byte()
{
  Rig r;
  r.step(); // the file opens at 0
  const int sizes[] = {62, 41, protocol::MAX_FRAME_SIZE};
  std::vector<std::vector<uint8_t>> offered;
  std::vector<uint32_t> offeredAt;
  uint32_t seed = 12345;
  for (int period = 0; period < 3000; period++)
  {
    int count = period % 2 == 0 ? 1 : 2; // 75 a second
    for (int k = 0; k < count; k++)
    {
      std::vector<uint8_t> f((size_t)sizes[offered.size() % 3]);
      for (uint8_t &b : f)
      {
        seed = seed * 1103515245u + 12345u;
        b = (uint8_t)(seed >> 16);
      }
      TEST_ASSERT_TRUE(r.producer.offerFrame(KIND_ROBOT_FRAME, f.data(), (int)f.size(), r.now));
      offered.push_back(f);
      offeredAt.push_back(r.now);
    }
    TEST_ASSERT_TRUE(offerTagged(r, (uint32_t)period));
    r.step();
  }
  r.runFor(2100); // written and synced
  TEST_ASSERT_EQUAL_UINT32(0, r.producer.droppedTotal());
  Parsed p = parse(r.card.files["bridge-000001.splog"]);
  TEST_ASSERT_TRUE(p.headerOk && p.clean);
  size_t next = 0;
  for (const Rec &rec : p.records)
  {
    TEST_ASSERT_FALSE(rec.isEvent(EVENT_RECORDS_DROPPED));
    if (rec.kind != KIND_ROBOT_FRAME)
      continue;
    TEST_ASSERT_TRUE(next < offered.size());
    TEST_ASSERT_TRUE_MESSAGE(rec.payload == offered[next], "a robot frame differs from the one offered");
    TEST_ASSERT_EQUAL_UINT32(offeredAt[next], rec.timeMs);
    next++;
  }
  TEST_ASSERT_EQUAL_UINT32(4500, (uint32_t)next);
  TEST_ASSERT_EQUAL_UINT32((uint32_t)offered.size(), (uint32_t)next);
}

// Before a deliberate restart: what was queued goes in, then the log end,
// written, synced, closed and unmounted; nothing without an open file.
void test_finish_ends_the_file_in_order_before_a_restart()
{
  Rig r;
  r.now = 5000;
  r.step(); // the file opens at 5000
  for (uint32_t i = 0; i < 10; i++)
  {
    TEST_ASSERT_TRUE(offerTagged(r, i));
    r.step();
  }
  TEST_ASSERT_TRUE(offerTagged(r, 10)); // still queued
  r.drain();
  int syncs = r.card.syncs;
  r.writer.finish(r.now);
  TEST_ASSERT_TRUE(r.writer.state() == State::NoCard);
  TEST_ASSERT_FALSE(r.card.open);
  TEST_ASSERT_FALSE(r.card.mounted);
  TEST_ASSERT_TRUE(r.card.syncs > syncs);
  TEST_ASSERT_FALSE(r.shared.pub.open);
  Parsed p = parse(r.card.files["bridge-000001.splog"]);
  TEST_ASSERT_TRUE(p.headerOk && p.clean);
  TEST_ASSERT_EQUAL_INT(1 + 11 + 1, (int)p.records.size());
  for (uint32_t i = 0; i < 11; i++)
    TEST_ASSERT_EQUAL_UINT32(i, tagOf(p.records[1 + i]));
  const Rec &end = p.records.back();
  TEST_ASSERT_TRUE(end.isEvent(EVENT_LOG_END));
  TEST_ASSERT_EQUAL_UINT32(r.now - 5000, end.timeMs);
  // Without an open file it does nothing.
  int mounts = r.card.mounts, writes = r.card.writes;
  r.writer.finish(r.now);
  TEST_ASSERT_EQUAL_INT(mounts, r.card.mounts);
  TEST_ASSERT_EQUAL_INT(writes, r.card.writes);
  Rig empty;
  empty.card.mountResult = MountResult::NoCard;
  empty.step();
  empty.writer.finish(empty.now);
  TEST_ASSERT_EQUAL_INT(0, empty.card.writes);
  TEST_ASSERT_TRUE(empty.writer.state() == State::NoCard);
}

// A file ended for a restart after records were refused at the size limit:
// the refused count comes just before the log end, both at the end's time.
void test_finish_reports_the_records_refused_at_the_size_limit()
{
  static Rig r; // large: a 64 MiB file
  r.now = 3000;
  r.step();
  TEST_ASSERT_TRUE(r.writer.state() == State::Recording);
  static uint8_t filler[MAX_RECORD_SIZE];
  static uint8_t payload[MAX_PAYLOAD];
  // Straight to the writer, so no boundary follows the roll request: fill to
  // 10 bytes short of the room the closing records keep.
  uint32_t target = MAX_FILE_BYTES - (uint32_t)CLOSING_BYTES - 10;
  while (target - r.writer.view(DropCounts{}).fileBytes > 2u * MAX_RECORD_SIZE)
    r.writer.take(filler, encodeRecord(200, 0, payload, MAX_PAYLOAD, filler), r.now);
  int remaining = (int)(target - r.writer.view(DropCounts{}).fileBytes);
  int a = remaining / 2 - RECORD_OVERHEAD;
  r.writer.take(filler, encodeRecord(200, 0, payload, a, filler), r.now);
  remaining -= a + RECORD_OVERHEAD;
  r.writer.take(filler, encodeRecord(200, 0, payload, remaining - RECORD_OVERHEAD, filler), r.now);
  TEST_ASSERT_EQUAL_UINT32(target, r.writer.view(DropCounts{}).fileBytes);
  // Two command frames no longer fit: refused and counted.
  uint8_t f[21] = {0xA5, 0x05, 0x01};
  uint8_t rec[MAX_BRIDGE_RECORD_SIZE];
  for (int i = 0; i < 2; i++)
    r.writer.take(rec, encodeRecord(KIND_SENT_FRAME, 0, f, sizeof(f), rec), r.now);
  TEST_ASSERT_EQUAL_UINT32(target, r.writer.view(DropCounts{}).fileBytes);
  r.now += 400;
  r.writer.finish(r.now);
  TEST_ASSERT_TRUE(r.writer.state() == State::NoCard);
  const std::vector<uint8_t> &file = r.card.files["bridge-000001.splog"];
  TEST_ASSERT_TRUE(file.size() <= MAX_FILE_BYTES);
  Parsed p = parse(file);
  TEST_ASSERT_TRUE(p.headerOk && p.clean);
  size_t n = p.records.size();
  TEST_ASSERT_TRUE(n >= 3);
  const Rec &dropped = p.records[n - 2];
  const Rec &end = p.records[n - 1];
  TEST_ASSERT_TRUE(dropped.isEvent(EVENT_RECORDS_DROPPED));
  TEST_ASSERT_EQUAL_UINT32(2, getU32(&dropped.payload[1]));
  TEST_ASSERT_TRUE(end.isEvent(EVENT_LOG_END));
  TEST_ASSERT_EQUAL_UINT32(r.now - 3000, dropped.timeMs);
  TEST_ASSERT_EQUAL_UINT32(r.now - 3000, end.timeMs);
}

int main()
{
  UNITY_BEGIN();
  RUN_TEST(test_no_card_probes_at_once_then_every_second);
  RUN_TEST(test_a_card_starts_the_next_numbered_file_with_header_and_event_128);
  RUN_TEST(test_command_frames_recorded_after_event_128_every_20ms);
  RUN_TEST(test_unusable_card_is_an_error_and_never_mounted_again_until_gone);
  RUN_TEST(test_names_used_up_never_starts_a_file);
  RUN_TEST(test_a_file_that_cannot_be_started);
  RUN_TEST(test_writes_at_a_full_block_or_a_second_and_syncs_every_two_seconds);
  RUN_TEST(test_a_one_second_stall_drops_nothing_and_keeps_the_timing);
  RUN_TEST(test_a_short_write_syncs_closes_and_shows_full);
  RUN_TEST(test_a_failed_write_or_sync_with_the_card_answering_or_not);
  RUN_TEST(test_a_card_put_back_gets_the_next_number);
  RUN_TEST(test_card_detect_insertion_probes_at_once_and_absence_stops_probing);
  RUN_TEST(test_card_detect_removal_ends_the_file_at_once);
  RUN_TEST(test_card_detect_unknown_falls_back_to_probing);
  RUN_TEST(test_card_detect_present_keeps_a_full_card_unmounted_and_absent_frees_it);
  RUN_TEST(test_the_view_keeps_drops_with_the_file_across_a_roll);
  RUN_TEST(test_card_detect_disabled_inserted_card_starts_at_the_next_probe);
  RUN_TEST(test_the_view_shows_the_producers_drops_while_recording);
  RUN_TEST(test_the_size_limit_splits_at_the_boundary_with_nothing_lost);
  RUN_TEST(test_robot_frames_at_full_rate_for_60_seconds_byte_for_byte);
  RUN_TEST(test_finish_ends_the_file_in_order_before_a_restart);
  RUN_TEST(test_finish_reports_the_records_refused_at_the_size_limit);
  return UNITY_END();
}
