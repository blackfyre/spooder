#include "session_log/names.h"

namespace session_log
{

static const char PREFIX[] = "bridge-";
static const char SUFFIX[] = ".splog";
constexpr int DIGITS = 6;

static char lower(char c)
{
  return (c >= 'A' && c <= 'Z') ? (char)(c - 'A' + 'a') : c;
}

// Matches @p literal (lower case) at @p at, case ignored; advances @p at.
static bool match(const char *&at, const char *literal)
{
  for (; *literal; literal++, at++)
    if (lower(*at) != *literal)
      return false;
  return true;
}

bool parseName(const char *name, uint32_t &session)
{
  const char *at = name;
  if (!match(at, PREFIX))
    return false;
  uint32_t n = 0;
  for (int i = 0; i < DIGITS; i++, at++)
  {
    if (*at < '0' || *at > '9')
      return false;
    n = n * 10 + (uint32_t)(*at - '0');
  }
  if (!match(at, SUFFIX) || *at != '\0')
    return false;
  session = n;
  return true;
}

void formatName(uint32_t session, char *out)
{
  int i = 0;
  for (const char *p = PREFIX; *p; p++)
    out[i++] = *p;
  for (int d = DIGITS - 1; d >= 0; d--)
  {
    out[i + d] = (char)('0' + session % 10);
    session /= 10;
  }
  i += DIGITS;
  for (const char *p = SUFFIX; *p; p++)
    out[i++] = *p;
  out[i] = '\0';
}

void NameScan::add(const char *name)
{
  uint32_t n;
  if (parseName(name, n) && n > highest)
    highest = n;
}

} // namespace session_log
