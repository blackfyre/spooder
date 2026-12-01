#include "session_log/producer.h"

namespace session_log
{

bool parseBoundary(const uint8_t *message, int length, Boundary &out)
{
  if (length != BOUNDARY_SIZE || message[0] != BOUNDARY_TAG)
    return false;
  out.startMs = getU32(message + 1);
  out.drops = getU32(message + 5);
  out.droppedTotal = getU32(message + 9);
  return true;
}

uint32_t Producer::refresh()
{
  Publication pub = gate_.read();
  if (!pub.open)
  {
    open_ = false;
    total_ = 0; // so no earlier count shows before the next file is adopted
    boundaries_ = 0;
    atBoundary_ = 0;
    return 0;
  }
  if (!open_ || pub.fileId != fileId_)
  {
    // A file opened after none was: its start, nothing pending from before.
    fileId_ = pub.fileId;
    start_ = pub.startMs;
    pending_ = 0;
    total_ = 0;
    boundaries_ = 0;
    atBoundary_ = 0;
    answeredRoll_ = pub.rollCount;
    if (++generation_ == 0)
      generation_ = 1;
  }
  open_ = true;
  rollCount_ = pub.rollCount;
  return generation_;
}

uint32_t Producer::timeOf(uint32_t nowMs) const
{
  uint32_t d = nowMs - start_; // modulo 2^32: the clock may wrap
  return d > 0x7FFFFFFFu ? 0 : d;
}

void Producer::refused()
{
  pending_++;
  total_++;
}

bool Producer::offer(uint8_t kind, const uint8_t *payload, int length, uint32_t nowMs)
{
  if (rollCount_ != answeredRoll_)
  {
    uint8_t b[BOUNDARY_SIZE];
    b[0] = BOUNDARY_TAG;
    putU32(b + 1, nowMs);
    putU32(b + 5, pending_);
    putU32(b + 9, total_);
    if (!sink_.send(b, sizeof(b)))
    {
      refused();
      return false;
    }
    start_ = nowMs;
    pending_ = 0;
    boundaries_++;
    atBoundary_ = total_;
    answeredRoll_ = rollCount_;
    if (++generation_ == 0)
      generation_ = 1;
  }
  else if (pending_ > 0)
  {
    uint8_t d[RECORD_OVERHEAD + RECORDS_DROPPED_SIZE];
    int n = encodeRecordsDropped(timeOf(nowMs), pending_, d);
    if (!sink_.send(d, n))
    {
      refused();
      return false;
    }
    pending_ = 0;
  }
  // Timed against the start in force now (the new one after a boundary).
  uint8_t msg[MAX_BRIDGE_RECORD_SIZE];
  int n = encodeRecord(kind, timeOf(nowMs), payload, length, msg);
  if (!sink_.send(msg, n))
  {
    refused();
    return false;
  }
  return true;
}

bool Producer::offerFrame(uint8_t kind, const uint8_t *frame, int length, uint32_t nowMs)
{
  if (length < 1 || length > protocol::MAX_FRAME_SIZE)
    return false;
  if (refresh() == 0)
    return false;
  return offer(kind, frame, length, nowMs);
}

bool Producer::offerCounts(uint32_t accepted, uint32_t rejected, uint32_t nowMs)
{
  if (refresh() == 0)
    return false;
  uint8_t payload[BRIDGE_LINK_COUNTS_SIZE];
  putU32(payload, accepted);
  putU32(payload + 4, rejected);
  return offer(KIND_BRIDGE_LINK_COUNTS, payload, sizeof(payload), nowMs);
}

bool CountSampler::offer(Producer &p, uint32_t accepted, uint32_t rejected, uint32_t nowMs)
{
  uint32_t gen = p.refresh();
  if (gen == 0)
    return false;
  if (gen == generation_)
  {
    bool changed = accepted != accepted_ || rejected != rejected_;
    if (!changed || nowMs - lastMs_ < SAMPLE_INTERVAL_MS)
      return false;
  }
  if (!p.offerCounts(accepted, rejected, nowMs))
    return false;
  // The record went to the file the producer times records for now (a roll
  // inside offerCounts moves it to the next file, of which it is the
  // baseline).
  generation_ = p.refresh();
  accepted_ = accepted;
  rejected_ = rejected;
  lastMs_ = nowMs;
  return true;
}

bool corruptedCopy(const uint8_t *frame, int length, uint8_t *out)
{
  if (length < 1 || length > protocol::MAX_FRAME_SIZE)
    return false;
  for (int i = 0; i < length; i++)
    out[i] = frame[i];
  out[length - 1] ^= 0xFF;
  for (int i = 1; i < length; i++)
    if (out[i] == protocol::START)
      return false;
  return true;
}

} // namespace session_log
