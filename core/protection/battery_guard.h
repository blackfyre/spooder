#ifndef BATTERY_GUARD_H
#define BATTERY_GUARD_H

// Hardware-free battery (pack) protection: averages the pack voltage over the
// last 1 s, raises a latched low-battery warning, asks protection to latch the
// low-battery fault, and gates the body's start. Compiled for the board, the
// virtual robot and the host tests.
//
// Each tick: step() with the battery reading, before protection::step (its
// result feeds the lowBattery and lowBatteryPresent inputs); then status() with
// whether LOW_BATTERY is latched after that step, for the start gate, the
// warning, the state and the average.
#include <stdint.h>
#include "protection/protection.h"

namespace protection
{

// Below this per cell, no pack is connected: the check is idle.
constexpr float NO_BATTERY_CELL_V = 2.0f;
// The averaging window, time-weighted, and its resolution.
constexpr uint32_t BATTERY_WINDOW_MS = 1000;
constexpr uint32_t BATTERY_BUCKET_MS = 50;
constexpr int BATTERY_BUCKETS = (int)(BATTERY_WINDOW_MS / BATTERY_BUCKET_MS); // 20

struct BatteryLimits
{
  bool enabled; // false: no battery measurement configured, protection off
  uint8_t cells;
  float warnCellV;     // average below this for the debounce (at once at rest): warning
  float shutdownCellV; // average below this for the debounce: low-battery fault
  float restoreCellV;  // the warning ends and the fault may clear only at or above this
  uint32_t debounceMs;
};

// Protection off (no battery measurement).
constexpr BatteryLimits NO_BATTERY_LIMITS = {false, 0, 0.0f, 0.0f, 0.0f, 0};

enum class BatteryState : uint8_t
{
  Off,       // no measurement configured, or the measurement reports it unavailable
  NoBattery, // the reading is below the no-battery level
  Ok,
  Low,  // the warning is raised
  Flat, // LOW_BATTERY is latched
};

enum class StartGate : uint8_t
{
  Open,
  Pending, // the 1 s window is filling: a start is deferred
  Refused, // a full average below the warning voltage, or the warning raised
};

// What the latest reading said about the pack.
enum class BatteryInput : uint8_t
{
  Unavailable, // the measurement reports no reading (protection off for this reading)
  NoBattery,   // below the no-battery level
  Connected,
};

struct BatteryGuard
{
  BatteryLimits limits;
  // Pack thresholds in mV (cells times the per-cell voltage).
  int32_t noBatteryMv;
  int32_t warnMv;
  int32_t shutdownMv;
  int32_t restoreMv;

  bool started;
  uint32_t lastMs;
  bool wasRunning;
  BatteryInput input;

  // Window: per-bucket integral of the voltage over time (mV·ms). One slot
  // more than the window's buckets: the oldest full bucket is still partly
  // inside the window while the current one fills.
  int64_t bucketCharge[BATTERY_BUCKETS + 1];
  int bucketIndex;
  uint32_t bucketFillMs;
  uint32_t windowFillMs; // time covered since the last restart, capped at the window
  int32_t averageMv;     // meaningful only once the window has filled

  // Debounces of the full average.
  bool belowWarn;
  uint32_t belowWarnSinceMs;
  bool belowShutdown;
  uint32_t belowShutdownSinceMs;

  // Kept through window restarts.
  bool warning;      // latched until the average reaches the restore voltage
  bool belowRestore; // the low-battery fault's condition, for clearing
};

struct BatteryStep
{
  bool shutdown;     // the shutdown debounce has completed: latch LOW_BATTERY
  bool belowRestore; // LOW_BATTERY's condition is present (clearing keeps it)
};

struct BatteryStatus
{
  StartGate gate;
  bool warning; // raised, or LOW_BATTERY latched
  BatteryState state;
  bool averageValid; // the 1 s window has filled since its last restart
  float averageV;    // the pack's 1 s average, meaningful only while averageValid
};

/**
 * @brief Resets the guard with the given limits (NO_BATTERY_LIMITS: off).
 */
void init(BatteryGuard &g, const BatteryLimits &limits);

/**
 * @brief Folds one battery reading taken at @p nowMs into the guard.
 *
 * @param bodyRunning the body is running (the supervisor's run state): while
 *        it is not, a full average below the warning voltage raises the
 *        warning at once; the tick it stops restarts the window and the
 *        debounces. An unavailable reading or one below the no-battery level
 *        also restarts them. The warning and belowRestore keep their values.
 */
BatteryStep step(BatteryGuard &g, const BatteryReading &reading, uint32_t nowMs, bool bodyRunning);

/**
 * @brief The start gate, warning, state and average after this tick's
 *        protection::step, given whether LOW_BATTERY is latched then.
 */
BatteryStatus status(const BatteryGuard &g, bool lowBatteryLatched);

} // namespace protection

#endif // BATTERY_GUARD_H
