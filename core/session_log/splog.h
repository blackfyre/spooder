#ifndef SESSION_LOG_SPLOG_H
#define SESSION_LOG_SPLOG_H

// The session log file format, splog version 1 (openspec session-log, with
// bridge-sd-log's bridge records), as the bridge writes it. Two layers:
// - the common primitives, a header from its fields and a record from its
//   kind, time and opaque payload, which every writer encodes identically
//   (pinned by test/golden/session_log_common.txt);
// - the bridge's payloads (bridge link counts, kind 6; the events bridge log
//   started, 128, records dropped, 8, and log end, 9), pinned with the
//   bridge's whole record sequence by test/golden/session_log_bridge.txt.
// All multi-byte integers are little-endian; the CRC is the link protocol's
// (protocol::crc16). The Go reader is desktop/internal/sessionlog.
//
// Header:
//   0    "SPLG"
//   4    format version (1)
//   5    writer (1 handheld, 2 bridge)
//   6    the writer's link protocol version
//   7    flags (bit 0: the wall-clock start is known)
//   8    session counter, 32 bits
//   12   wall-clock start, ms since the Unix epoch, 64 bits (0 when unknown)
//   20   build identity length L (0..64)
//   21   build identity, L printable ASCII bytes
//   21+L CRC-16 over bytes 0..20+L
// Record:
//   0    kind
//   1    payload length N (0..1024), 16 bits
//   3    time, ms since the log's start, 32 bits
//   7    payload, N bytes
//   7+N  CRC-16 over bytes 0..6+N
#include <stdint.h>
#include "protocol/protocol.h"

namespace session_log
{

constexpr uint8_t FORMAT_VERSION = 1;
constexpr int MAX_IDENTITY = 64;
constexpr int MAX_PAYLOAD = 1024;
constexpr int HEADER_FIXED_SIZE = 21; // up to and including the identity length
constexpr int MAX_HEADER_SIZE = HEADER_FIXED_SIZE + MAX_IDENTITY + protocol::CRC_SIZE;
constexpr int RECORD_HEADER_SIZE = 7; // kind, length, time
constexpr int RECORD_OVERHEAD = RECORD_HEADER_SIZE + protocol::CRC_SIZE;
constexpr int MAX_RECORD_SIZE = RECORD_OVERHEAD + MAX_PAYLOAD;
// The largest record the bridge writes: a link frame with its framing.
constexpr int MAX_BRIDGE_RECORD_SIZE = RECORD_OVERHEAD + protocol::MAX_FRAME_SIZE;

constexpr uint8_t WRITER_HANDHELD = 1;
constexpr uint8_t WRITER_BRIDGE = 2;

// Record kinds (allocated by the session-log capability only).
constexpr uint8_t KIND_ROBOT_FRAME = 1;        // a link frame as received
constexpr uint8_t KIND_SENT_FRAME = 2;         // a link frame as sent
constexpr uint8_t KIND_EVENT = 4;              // an event code and its detail
constexpr uint8_t KIND_BRIDGE_LINK_COUNTS = 6; // the bridge decoder's counts

// Event codes: 8 and 9 every writer's, 128 to 255 the bridge's. The bridge
// writes no other code.
constexpr uint8_t EVENT_RECORDS_DROPPED = 8;
constexpr uint8_t EVENT_LOG_END = 9;
constexpr uint8_t EVENT_BRIDGE_LOG_STARTED = 128;

// Bridge payload sizes (the event code included for events).
constexpr int BRIDGE_LINK_COUNTS_SIZE = 8;
constexpr int RECORDS_DROPPED_SIZE = 5;
constexpr int LOG_END_SIZE = 1;
constexpr int BRIDGE_LOG_STARTED_SIZE = 6;

// The boot mode in the bridge log started event.
enum class BootMode : uint8_t
{
  WifiDrive = 1,
  Setup = 2,
};

struct Header
{
  uint8_t writer;
  uint8_t protocolVersion;
  uint32_t counter;
  bool wallClockKnown;
  uint64_t wallClockMs; // written as 0 unless wallClockKnown
  const char *identity; // printable ASCII, at most MAX_IDENTITY bytes; null for none
};

/**
 * @brief Writes a header (at most MAX_HEADER_SIZE bytes) into @p out.
 * @return its length, or 0 when the identity is too long or not printable
 */
int encodeHeader(const Header &h, uint8_t *out);

/**
 * @brief Writes one record of @p length payload bytes (0..MAX_PAYLOAD) into
 * @p out (at least RECORD_OVERHEAD + length bytes).
 * @return its length, or 0 when the length is out of range
 */
int encodeRecord(uint8_t kind, uint32_t timeMs, const uint8_t *payload, int length, uint8_t *out);

// The bridge's records: each writes a whole record into @p out and returns
// its length.
int encodeBridgeLinkCounts(uint32_t timeMs, uint32_t accepted, uint32_t rejected, uint8_t *out);
int encodeBridgeLogStarted(uint32_t timeMs, BootMode mode, uint32_t uptimeMs, uint8_t *out);
int encodeRecordsDropped(uint32_t timeMs, uint32_t count, uint8_t *out);
int encodeLogEnd(uint32_t timeMs, uint8_t *out);

/**
 * @brief The bridge's header: writer 2, the link protocol version, the
 * session number, the wall-clock start not known, and @p identity (null or
 * printable ASCII of at most MAX_IDENTITY bytes).
 */
int encodeBridgeHeader(uint32_t session, const char *identity, uint8_t *out);

// Little-endian helpers.
void putU16(uint8_t *p, uint16_t v);
void putU32(uint8_t *p, uint32_t v);
uint32_t getU32(const uint8_t *p);

} // namespace session_log

#endif // SESSION_LOG_SPLOG_H
