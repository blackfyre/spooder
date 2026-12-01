#ifndef SESSION_LOG_WRITER_H
#define SESSION_LOG_WRITER_H

// The bridge log's writer (openspec bridge-sd-log, design D1, D3, D5, D7):
// the writer task's side. It decides; the firmware does the card calls
// through Card and publishes for the producer through Publisher.
//
// States: NoCard, Recording, Full, CardError, NamesUsedUp.
// - NoCard: probe (initialise and mount the card) every PROBE_INTERVAL_MS,
//   and at once at the first poll. With card detect: no probes while it
//   says no card, a probe at once when it turns to card; unknown (a failed
//   read, or card detect disabled) probes as without it.
// - A probe that mounts starts a file: the folder, its listing, the next
//   name, create-new, the header and event 128, written and synced. No
//   space is Full; another failure unmounts and asks the card once: CardError
//   when it answers, NoCard when not; no number left is NamesUsedUp.
// - Recording: records are staged in a block (the firmware's DMA-capable
//   memory), written when full or WRITE_INTERVAL_MS after the last write, and
//   the file synced at least every SYNC_INTERVAL_MS. A short write (no space)
//   syncs and closes: Full. A failed write or sync closes and asks the card:
//   CardError or NoCard. Card detect saying no card ends the file at once.
// - At ROLL_THRESHOLD bytes the writer requests a roll; at the producer's
//   boundary it ends the file (records dropped, if the boundary carries
//   drops, then log end, both at the boundary's time on this file's clock),
//   closes it and starts the next one with the boundary's start.
// - Full, CardError, NamesUsedUp: never mounted again; ask the card every
//   PROBE_INTERVAL_MS (or follow card detect) and return to NoCard once it
//   no longer answers.
#include <stdint.h>
#include "session_log/names.h"
#include "session_log/producer.h"
#include "session_log/splog.h"

namespace session_log
{

constexpr uint32_t PROBE_INTERVAL_MS = 1000;
constexpr uint32_t WRITE_INTERVAL_MS = 1000;
constexpr uint32_t SYNC_INTERVAL_MS = 2000;
constexpr uint32_t MAX_FILE_BYTES = 64u * 1024u * 1024u;
// More than the message buffer (32 KiB) and the staging block (4 KiB) hold.
constexpr uint32_t ROLL_RESERVE_BYTES = 64u * 1024u;
constexpr uint32_t ROLL_THRESHOLD = MAX_FILE_BYTES - ROLL_RESERVE_BYTES;
constexpr int STAGING_SIZE = 4096;
// What ending a file adds: a records dropped event and the log end event.
constexpr int CLOSING_BYTES = RECORD_OVERHEAD + RECORDS_DROPPED_SIZE + RECORD_OVERHEAD + LOG_END_SIZE;

enum class State : uint8_t
{
  NoCard,
  Recording,
  Full,
  CardError,
  NamesUsedUp,
};

// The card detect input, as the firmware read it (Unknown when disabled or
// when the read failed).
enum class CardDetect : uint8_t
{
  Unknown,
  Absent,
  Present,
};

enum class MountResult : uint8_t
{
  Mounted,
  NoCard,   // the card did not answer
  Unusable, // it answered, but holds no FAT16/FAT32 volume
};

enum class IoResult : uint8_t
{
  Ok,
  NoSpace, // the card is full (a short write)
  Failed,
};

// The card, as the firmware drives it. None of these may format, rename,
// delete or overwrite anything.
struct Card
{
  virtual MountResult mount() = 0;
  virtual void unmount() = 0;
  // The card still answers a status command (it was not removed).
  virtual bool answers() = 0;
  // Creates Spooder/logs when missing (Ok when it exists).
  virtual IoResult makeFolder() = 0;
  // Adds every name in Spooder/logs to @p scan.
  virtual IoResult list(NameScan &scan) = 0;
  // Opens Spooder/logs/<name> for writing, failing when it exists.
  virtual IoResult createNew(const char *name) = 0;
  virtual IoResult write(const uint8_t *data, int length) = 0;
  virtual IoResult sync() = 0;
  virtual void close() = 0;

protected:
  ~Card() = default;
};

// The writer's publication for the producer (the firmware's Gate).
struct Publisher
{
  // Discards every message still queued for the writer, then publishes an
  // open file with its id and start.
  virtual void publishOpen(uint32_t fileId, uint32_t startMs) = 0;
  virtual void publishClosed() = 0;
  virtual void requestRoll() = 0;

protected:
  ~Publisher() = default;
};

struct View
{
  State state;
  uint32_t session;   // the file's session number (0 before the first)
  uint32_t fileBytes; // its size, written and staged
  uint32_t drops;     // records dropped since the file started (0 unless Recording)
};

struct Config
{
  BootMode mode;
  const char *identity; // the build identity; non-printable bytes become '?', cut at MAX_IDENTITY
  uint8_t *staging;     // STAGING_SIZE bytes
};

class Writer
{
public:
  Writer(Card &card, Publisher &publisher, const Config &config);

  /**
   * @brief The timers and the card detect input, at @p nowMs.
   */
  void poll(uint32_t nowMs, CardDetect detect);

  /**
   * @brief One message from the producer (a record or a boundary), taken
   * at @p nowMs. Ignored unless Recording.
   */
  void take(const uint8_t *message, int length, uint32_t nowMs);

  /**
   * @brief Ends the open file in order before a deliberate restart, at
   * @p nowMs: the records dropped at the size limit (if any) and the log
   * end, then written, synced, closed and unmounted (NoCard). Does nothing
   * unless Recording. The caller takes every queued message first and polls
   * no more afterwards (a later poll would probe the card again).
   */
  void finish(uint32_t nowMs);

  State state() const { return state_; }
  /**
   * @brief The screen's view; @p drops is the producer's dropCounts(), which
   * the firmware publishes from the link task. The drops shown are this
   * file's: while a boundary the writer has not read yet is queued, those up
   * to that boundary, less what this file's own boundary carried (0 for a
   * file opened fresh).
   */
  View view(const DropCounts &drops) const
  {
    uint32_t upTo = drops.boundaries == boundaries_ ? drops.total : drops.atBoundary;
    uint32_t d = upTo - dropsBase_; // modulo 2^32, as the counts run
    return {state_, session_, fileBytes_, state_ == State::Recording && d <= upTo ? d : 0};
  }

private:
  void probe(uint32_t nowMs);
  bool startFile(uint32_t nowMs, uint32_t startMs);
  void startFailed(IoResult r, bool fileOpen, uint32_t nowMs);
  void failRecording(IoResult r, uint32_t nowMs);
  void leave(State next, uint32_t nowMs);
  void endAtOnce(uint32_t nowMs);
  bool append(const uint8_t *data, int length, uint32_t nowMs);
  bool writeStaged(uint32_t nowMs);
  bool syncFile(uint32_t nowMs);
  void roll(const Boundary &b, uint32_t nowMs);

  Card &card_;
  Publisher &publisher_;
  BootMode mode_;
  char identity_[MAX_IDENTITY + 1];
  uint8_t *staging_;

  State state_ = State::NoCard;
  CardDetect lastDetect_ = CardDetect::Unknown;
  bool probed_ = false;
  bool published_ = false;
  bool rollRequested_ = false;
  bool unsynced_ = false;
  uint32_t lastProbeMs_ = 0;
  uint32_t lastWriteMs_ = 0;
  uint32_t lastSyncMs_ = 0;
  uint32_t fileStartMs_ = 0;
  uint32_t fileId_ = 0;
  uint32_t session_ = 0;
  uint32_t fileBytes_ = 0;
  uint32_t dropsBase_ = 0;  // the producer's dropped total at this file's boundary
  uint32_t boundaries_ = 0; // boundaries read since the card's file was opened
  uint32_t lost_ = 0;       // records refused at the size limit, reported at the boundary
  int staged_ = 0;
};

} // namespace session_log

#endif // SESSION_LOG_WRITER_H
