#ifndef SESSION_LOG_PRODUCER_H
#define SESSION_LOG_PRODUCER_H

// The bridge log's producer (openspec bridge-sd-log, design D1, D2, D2a,
// D2b): the link task's side. It turns each frame the link sends or accepts,
// and the decoder's counts, into splog records and hands each to the writer
// task through a Sink that never waits (the firmware's message buffer, sent
// with a zero timeout).
// - Nothing is encoded, sent or counted while no file is open: the producer
//   reads the writer's publication (Gate) itself at every offer.
// - Each record is timed against the file's start, 0 for a time before it.
// - A refused record is counted as dropped; before the next record a
//   records dropped event carries the pending count, cleared only once that
//   event is accepted.
// - At most two sends per record, never a retry within a record.
// - A roll request (the writer's file nears its size limit) is answered at
//   the next record: the producer takes that record's time as the next
//   file's start, sends a boundary message carrying it and the pending
//   drops, and only once it is accepted times records against the new start.
// Hardware-free: the firmware implements Sink and Gate; host tests drive
// refusals and the publication directly.
#include <stdint.h>
#include "session_log/splog.h"

namespace session_log
{

// Where records go (the message buffer). send() never waits.
struct Sink
{
  virtual bool send(const uint8_t *message, int length) = 0;

protected:
  ~Sink() = default;
};

// What the writer task publishes for the producer, read as one consistent
// snapshot.
struct Publication
{
  bool open;          // a file is open: records are wanted
  uint32_t fileId;    // changes at every file opened after none was open
  uint32_t startMs;   // that file's start, on the bridge's millisecond clock
  uint32_t rollCount; // rises at every roll request
};

struct Gate
{
  virtual Publication read() = 0;

protected:
  ~Gate() = default;
};

// The boundary message: an internal message of the buffer, never written to
// a file. Its first byte, 0, is no record kind.
constexpr uint8_t BOUNDARY_TAG = 0;
// tag, start (32 bits), pending drops (32 bits), the producer's dropped total
// at the boundary (32 bits, the pending ones included)
constexpr int BOUNDARY_SIZE = 13;

struct Boundary
{
  uint32_t startMs;
  uint32_t drops;
  uint32_t droppedTotal;
};

/**
 * @brief Reads a boundary message.
 * @return false when @p message is not one (a record)
 */
bool parseBoundary(const uint8_t *message, int length, Boundary &out);

// The producer's drop counts for the screen, which the firmware publishes
// from the link task for Writer::view.
struct DropCounts
{
  uint32_t total;      // refused since the card's file was opened, across rolls
  uint32_t boundaries; // boundaries sent since then
  uint32_t atBoundary; // the total when the last of them was sent
};

class Producer
{
public:
  Producer(Sink &sink, Gate &gate) : sink_(sink), gate_(gate) {}

  /**
   * @brief Records one link frame (KIND_ROBOT_FRAME or KIND_SENT_FRAME) of
   * @p length bytes (1..protocol::MAX_FRAME_SIZE) taken at @p nowMs.
   * @return true when the record was handed over
   */
  bool offerFrame(uint8_t kind, const uint8_t *frame, int length, uint32_t nowMs);

  /**
   * @brief Records the decoder's counts (KIND_BRIDGE_LINK_COUNTS).
   */
  bool offerCounts(uint32_t accepted, uint32_t rejected, uint32_t nowMs);

  /**
   * @brief Reads the publication and follows it (a newly opened file resets
   * the start, the drops and the roll).
   * @return the producer's file generation, which changes at every file it
   * times records for (a newly opened one, or the next one after a roll), or
   * 0 while no file is open
   */
  uint32_t refresh();

  // Records refused since the card's file was opened, across rolls.
  uint32_t droppedTotal() const { return total_; }
  // The counts for the screen (Writer::view).
  DropCounts dropCounts() const { return {total_, boundaries_, atBoundary_}; }
  // Refused records not yet reported in the file.
  uint32_t pendingDrops() const { return pending_; }
  // The start records are timed against.
  uint32_t startMs() const { return start_; }

private:
  bool offer(uint8_t kind, const uint8_t *payload, int length, uint32_t nowMs);
  uint32_t timeOf(uint32_t nowMs) const;
  void refused();

  Sink &sink_;
  Gate &gate_;
  bool open_ = false;
  uint32_t fileId_ = 0;
  uint32_t start_ = 0;
  uint32_t answeredRoll_ = 0;
  uint32_t rollCount_ = 0;
  uint32_t generation_ = 0;
  uint32_t pending_ = 0;
  uint32_t total_ = 0;
  uint32_t boundaries_ = 0;
  uint32_t atBoundary_ = 0;
};

// The decoder count sampler (design D2a): offered the counts at every link
// poll, it records the first offer of each file (the file's baseline), and
// afterwards an offer only when the counts differ from the last recorded
// ones and at least SAMPLE_INTERVAL_MS have passed since that record.
constexpr uint32_t SAMPLE_INTERVAL_MS = 1000;

class CountSampler
{
public:
  /**
   * @brief Offers the counts of the poll at @p nowMs.
   * @return true when a record was handed over
   */
  bool offer(Producer &p, uint32_t accepted, uint32_t rejected, uint32_t nowMs);

private:
  uint32_t generation_ = 0; // the file the last record went to (0: none)
  uint32_t accepted_ = 0;
  uint32_t rejected_ = 0;
  uint32_t lastMs_ = 0;
};

/**
 * @brief For the bridge's test-only SD_LOG_CORRUPT_TEST build: copies the
 * accepted link frame @p frame (@p length bytes, 1..protocol::MAX_FRAME_SIZE)
 * into @p out with its CRC's last byte inverted, for injection into the
 * link's decoder, which must then reject it exactly once.
 * @return false (nothing to inject) when the copy holds a start marker after
 * its first byte: the decoder resumes its search there and could count it as
 * a second rejected candidate
 */
bool corruptedCopy(const uint8_t *frame, int length, uint8_t *out);

} // namespace session_log

#endif // SESSION_LOG_PRODUCER_H
