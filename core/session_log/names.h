#ifndef SESSION_LOG_NAMES_H
#define SESSION_LOG_NAMES_H

// The bridge log's file names (openspec bridge-sd-log, design D8):
// bridge-NNNNNN.splog in Spooder/logs/, NNNNNN the session number in six
// decimal digits. A new file takes the highest number among the folder's
// names that match exactly (case ignored, as FAT matches names) plus one, 1
// for none; every other name is ignored. Once 999999 is taken, the card's
// names are used up. Hardware-free: the firmware lists the folder into a
// NameScan.
#include <stdint.h>

namespace session_log
{

constexpr uint32_t MAX_SESSION = 999999;
constexpr int NAME_SIZE = 20; // "bridge-NNNNNN.splog" and its terminator

/**
 * @brief Parses a directory entry's name as a bridge log's.
 * @return true, with its number in @p session, when it matches
 * bridge-NNNNNN.splog (exactly six digits, case ignored)
 */
bool parseName(const char *name, uint32_t &session);

/**
 * @brief Writes the name of session @p session (1..MAX_SESSION) into @p out
 * (NAME_SIZE bytes, terminated).
 */
void formatName(uint32_t session, char *out);

// The folder's listing, one name at a time.
struct NameScan
{
  uint32_t highest = 0; // 0: no bridge log seen

  void add(const char *name);
  bool usedUp() const { return highest >= MAX_SESSION; }
  // The next session number; meaningful only while !usedUp().
  uint32_t next() const { return highest + 1; }
};

} // namespace session_log

#endif // SESSION_LOG_NAMES_H
