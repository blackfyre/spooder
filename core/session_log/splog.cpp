#include "session_log/splog.h"

namespace session_log
{

void putU16(uint8_t *p, uint16_t v)
{
  p[0] = (uint8_t)(v & 0xFF);
  p[1] = (uint8_t)(v >> 8);
}

void putU32(uint8_t *p, uint32_t v)
{
  for (int i = 0; i < 4; i++)
    p[i] = (uint8_t)((v >> (8 * i)) & 0xFF);
}

static void putU64(uint8_t *p, uint64_t v)
{
  for (int i = 0; i < 8; i++)
    p[i] = (uint8_t)((v >> (8 * i)) & 0xFF);
}

uint32_t getU32(const uint8_t *p)
{
  return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

int encodeHeader(const Header &h, uint8_t *out)
{
  int idLength = 0;
  if (h.identity)
    for (; h.identity[idLength]; idLength++)
    {
      char c = h.identity[idLength];
      if (idLength == MAX_IDENTITY || c < 0x20 || c > 0x7E)
        return 0;
    }
  out[0] = 'S';
  out[1] = 'P';
  out[2] = 'L';
  out[3] = 'G';
  out[4] = FORMAT_VERSION;
  out[5] = h.writer;
  out[6] = h.protocolVersion;
  out[7] = h.wallClockKnown ? 1 : 0;
  putU32(out + 8, h.counter);
  putU64(out + 12, h.wallClockKnown ? h.wallClockMs : 0);
  out[20] = (uint8_t)idLength; // at most MAX_IDENTITY, checked above
  for (int i = 0; i < idLength; i++)
    out[HEADER_FIXED_SIZE + i] = (uint8_t)h.identity[i];
  int n = HEADER_FIXED_SIZE + idLength;
  putU16(out + n, protocol::crc16(out, n));
  return n + protocol::CRC_SIZE;
}

int encodeRecord(uint8_t kind, uint32_t timeMs, const uint8_t *payload, int length, uint8_t *out)
{
  if (length < 0 || length > MAX_PAYLOAD)
    return 0;
  out[0] = kind;
  putU16(out + 1, (uint16_t)length); // at most MAX_PAYLOAD, checked above
  putU32(out + 3, timeMs);
  for (int i = 0; i < length; i++)
    out[RECORD_HEADER_SIZE + i] = payload[i];
  int n = RECORD_HEADER_SIZE + length;
  putU16(out + n, protocol::crc16(out, n));
  return n + protocol::CRC_SIZE;
}

int encodeBridgeLinkCounts(uint32_t timeMs, uint32_t accepted, uint32_t rejected, uint8_t *out)
{
  uint8_t p[BRIDGE_LINK_COUNTS_SIZE];
  putU32(p, accepted);
  putU32(p + 4, rejected);
  return encodeRecord(KIND_BRIDGE_LINK_COUNTS, timeMs, p, sizeof(p), out);
}

int encodeBridgeLogStarted(uint32_t timeMs, BootMode mode, uint32_t uptimeMs, uint8_t *out)
{
  uint8_t p[BRIDGE_LOG_STARTED_SIZE];
  p[0] = EVENT_BRIDGE_LOG_STARTED;
  p[1] = (uint8_t)mode;
  putU32(p + 2, uptimeMs);
  return encodeRecord(KIND_EVENT, timeMs, p, sizeof(p), out);
}

int encodeRecordsDropped(uint32_t timeMs, uint32_t count, uint8_t *out)
{
  uint8_t p[RECORDS_DROPPED_SIZE];
  p[0] = EVENT_RECORDS_DROPPED;
  putU32(p + 1, count);
  return encodeRecord(KIND_EVENT, timeMs, p, sizeof(p), out);
}

int encodeLogEnd(uint32_t timeMs, uint8_t *out)
{
  uint8_t p[LOG_END_SIZE] = {EVENT_LOG_END};
  return encodeRecord(KIND_EVENT, timeMs, p, sizeof(p), out);
}

int encodeBridgeHeader(uint32_t session, const char *identity, uint8_t *out)
{
  Header h = {WRITER_BRIDGE, protocol::VERSION, session, false, 0, identity};
  return encodeHeader(h, out);
}

} // namespace session_log
