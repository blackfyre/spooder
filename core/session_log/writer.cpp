#include "session_log/writer.h"

namespace session_log
{

Writer::Writer(Card &card, Publisher &publisher, const Config &config)
    : card_(card), publisher_(publisher), mode_(config.mode), identity_{}, staging_(config.staging)
{
  int i = 0;
  if (config.identity)
    for (; i < MAX_IDENTITY && config.identity[i]; i++)
    {
      char c = config.identity[i];
      identity_[i] = (c < 0x20 || c > 0x7E) ? '?' : c;
    }
  identity_[i] = '\0';
}

void Writer::poll(uint32_t nowMs, CardDetect detect)
{
  bool inserted = detect == CardDetect::Present && lastDetect_ != CardDetect::Present;
  lastDetect_ = detect;
  switch (state_)
  {
  case State::NoCard:
    if (detect == CardDetect::Absent)
      return;
    if (!probed_ || inserted || nowMs - lastProbeMs_ >= PROBE_INTERVAL_MS)
      probe(nowMs);
    return;
  case State::Recording:
    if (detect == CardDetect::Absent)
    {
      endAtOnce(nowMs);
      return;
    }
    if (staged_ > 0 && nowMs - lastWriteMs_ >= WRITE_INTERVAL_MS && !writeStaged(nowMs))
      return;
    if (unsynced_ && nowMs - lastSyncMs_ >= SYNC_INTERVAL_MS)
      syncFile(nowMs);
    return;
  case State::Full:
  case State::CardError:
  case State::NamesUsedUp:
    if (detect == CardDetect::Absent)
    {
      state_ = State::NoCard;
      lastProbeMs_ = nowMs;
    }
    else if (detect == CardDetect::Unknown && nowMs - lastProbeMs_ >= PROBE_INTERVAL_MS)
    {
      lastProbeMs_ = nowMs;
      if (!card_.answers())
        state_ = State::NoCard; // removed: probing resumes PROBE_INTERVAL_MS from now
    }
    return;
  }
}

void Writer::probe(uint32_t nowMs)
{
  probed_ = true;
  lastProbeMs_ = nowMs;
  switch (card_.mount())
  {
  case MountResult::NoCard:
    return;
  case MountResult::Unusable:
    state_ = State::CardError;
    return;
  case MountResult::Mounted:
    startFile(nowMs, 0);
    return;
  }
}

// Starts a file on the mounted card. A fresh file (none open before) takes
// its start now and is published; the next file after a roll takes the
// boundary's @p startMs, which the producer already times records against.
bool Writer::startFile(uint32_t nowMs, uint32_t startMs)
{
  bool fresh = !published_;
  IoResult r = card_.makeFolder();
  if (r != IoResult::Ok)
  {
    startFailed(r, false, nowMs);
    return false;
  }
  NameScan scan;
  r = card_.list(scan);
  if (r != IoResult::Ok)
  {
    startFailed(r, false, nowMs);
    return false;
  }
  if (scan.usedUp())
  {
    card_.unmount();
    leave(State::NamesUsedUp, nowMs);
    return false;
  }
  char name[NAME_SIZE];
  formatName(scan.next(), name);
  r = card_.createNew(name);
  if (r != IoResult::Ok)
  {
    startFailed(r, false, nowMs);
    return false;
  }
  if (fresh)
  {
    startMs = nowMs;
    dropsBase_ = 0;
    boundaries_ = 0;
  }
  session_ = scan.next();
  fileStartMs_ = startMs;
  fileBytes_ = 0;
  staged_ = 0;
  lost_ = 0;
  rollRequested_ = false;
  uint8_t head[MAX_HEADER_SIZE];
  int n = encodeBridgeHeader(session_, identity_, head);
  uint8_t started[RECORD_OVERHEAD + BRIDGE_LOG_STARTED_SIZE];
  int m = encodeBridgeLogStarted(0, mode_, startMs, started);
  // The staging block is empty here and holds both (at most 109 bytes).
  static_assert(MAX_HEADER_SIZE + RECORD_OVERHEAD + BRIDGE_LOG_STARTED_SIZE <= STAGING_SIZE, "staging block");
  for (int i = 0; i < n; i++)
    staging_[staged_++] = head[i];
  for (int i = 0; i < m; i++)
    staging_[staged_++] = started[i];
  fileBytes_ = (uint32_t)staged_; // at most STAGING_SIZE
  r = card_.write(staging_, staged_);
  if (r == IoResult::Ok)
    r = card_.sync();
  if (r != IoResult::Ok)
  {
    staged_ = 0;
    startFailed(r, true, nowMs);
    return false;
  }
  staged_ = 0;
  state_ = State::Recording;
  lastWriteMs_ = nowMs;
  lastSyncMs_ = nowMs;
  unsynced_ = false;
  if (fresh)
  {
    published_ = true;
    publisher_.publishOpen(++fileId_, startMs);
  }
  return true;
}

void Writer::leave(State next, uint32_t nowMs)
{
  state_ = next;
  staged_ = 0;
  lastProbeMs_ = nowMs;
  if (published_)
  {
    published_ = false;
    publisher_.publishClosed();
  }
}

void Writer::startFailed(IoResult r, bool fileOpen, uint32_t nowMs)
{
  if (fileOpen)
    card_.close();
  card_.unmount();
  if (r == IoResult::NoSpace)
    leave(State::Full, nowMs);
  else
    leave(card_.answers() ? State::CardError : State::NoCard, nowMs);
}

void Writer::failRecording(IoResult r, uint32_t nowMs)
{
  if (r == IoResult::NoSpace)
  {
    // Keep what was written: make it durable, then stop on this card.
    card_.sync();
    card_.close();
    card_.unmount();
    leave(State::Full, nowMs);
    return;
  }
  card_.close();
  card_.unmount();
  leave(card_.answers() ? State::CardError : State::NoCard, nowMs);
}

void Writer::endAtOnce(uint32_t nowMs)
{
  card_.close();
  card_.unmount();
  leave(State::NoCard, nowMs);
}

bool Writer::writeStaged(uint32_t nowMs)
{
  lastWriteMs_ = nowMs;
  IoResult r = card_.write(staging_, staged_);
  if (r != IoResult::Ok)
  {
    failRecording(r, nowMs);
    return false;
  }
  staged_ = 0;
  unsynced_ = true;
  return true;
}

bool Writer::syncFile(uint32_t nowMs)
{
  lastSyncMs_ = nowMs;
  IoResult r = card_.sync();
  if (r != IoResult::Ok)
  {
    failRecording(r, nowMs);
    return false;
  }
  unsynced_ = false;
  return true;
}

// Stages @p length bytes, writing every block that fills.
bool Writer::append(const uint8_t *data, int length, uint32_t nowMs)
{
  for (int i = 0; i < length; i++)
  {
    staging_[staged_++] = data[i];
    if (staged_ == STAGING_SIZE && !writeStaged(nowMs))
      return false;
  }
  fileBytes_ += (uint32_t)length; // a message of at most MAX_RECORD_SIZE bytes
  return true;
}

void Writer::take(const uint8_t *message, int length, uint32_t nowMs)
{
  if (state_ != State::Recording || length <= 0)
    return;
  Boundary b;
  if (parseBoundary(message, length, b))
  {
    roll(b, nowMs);
    return;
  }
  // The reserve keeps the file under the limit; a record that would still
  // pass it (keeping room to end the file) is not written but counted, and
  // reported before the end record.
  if (fileBytes_ + (uint32_t)length + CLOSING_BYTES > MAX_FILE_BYTES)
  {
    lost_++;
    return;
  }
  if (!append(message, length, nowMs))
    return;
  if (!rollRequested_ && fileBytes_ >= ROLL_THRESHOLD)
  {
    rollRequested_ = true;
    publisher_.requestRoll();
  }
}

void Writer::roll(const Boundary &b, uint32_t nowMs)
{
  uint32_t d = b.startMs - fileStartMs_; // modulo 2^32, as the producer times records
  uint32_t t = d > 0x7FFFFFFFu ? 0 : d;
  uint32_t drops = b.drops + lost_;
  uint8_t rec[CLOSING_BYTES];
  int n = 0;
  if (drops > 0)
    n += encodeRecordsDropped(t, drops, rec);
  n += encodeLogEnd(t, rec + n);
  if (!append(rec, n, nowMs))
    return;
  if (staged_ > 0 && !writeStaged(nowMs))
    return;
  if (!syncFile(nowMs))
    return;
  card_.close();
  dropsBase_ = b.droppedTotal;
  boundaries_++;
  startFile(nowMs, b.startMs);
}

void Writer::finish(uint32_t nowMs)
{
  if (state_ != State::Recording)
    return;
  uint32_t d = nowMs - fileStartMs_; // modulo 2^32, as the producer times records
  uint32_t t = d > 0x7FFFFFFFu ? 0 : d;
  uint8_t rec[CLOSING_BYTES];
  int n = 0;
  if (lost_ > 0)
    n += encodeRecordsDropped(t, lost_, rec);
  n += encodeLogEnd(t, rec + n);
  // The size limit's reserve keeps room for these.
  if (!append(rec, n, nowMs))
    return;
  if (staged_ > 0 && !writeStaged(nowMs))
    return;
  if (!syncFile(nowMs))
    return;
  endAtOnce(nowMs);
}

} // namespace session_log
