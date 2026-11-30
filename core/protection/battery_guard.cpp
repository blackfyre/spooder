#include "battery_guard.h"
#include <math.h>

namespace protection
{

// Readings are clamped to this before conversion to mV: far above any pack
// the divider can measure, and it keeps the integer window in range.
static constexpr float MAX_READING_V = 60.0f;

static int32_t toMv(float volts)
{
  if (!(volts > 0.0f)) // also NaN
    return 0;
  if (volts > MAX_READING_V)
    volts = MAX_READING_V;
  // Bounded to [0, 60000] by the clamp above.
  return (int32_t)lroundf(volts * 1000.0f);
}

static int32_t packMv(const BatteryLimits &l, float cellV)
{
  return toMv((float)l.cells * cellV);
}

void init(BatteryGuard &g, const BatteryLimits &limits)
{
  g = BatteryGuard();
  g.limits = limits;
  g.noBatteryMv = packMv(limits, NO_BATTERY_CELL_V);
  g.warnMv = packMv(limits, limits.warnCellV);
  g.shutdownMv = packMv(limits, limits.shutdownCellV);
  g.restoreMv = packMv(limits, limits.restoreCellV);
  g.input = limits.enabled ? BatteryInput::NoBattery : BatteryInput::Unavailable;
}

static bool windowFull(const BatteryGuard &g)
{
  return g.windowFillMs >= BATTERY_WINDOW_MS;
}

// Empties the window and stops both debounces. The warning and belowRestore
// keep their values.
static void restart(BatteryGuard &g)
{
  for (int64_t &charge : g.bucketCharge)
    charge = 0;
  g.bucketIndex = 0;
  g.bucketFillMs = 0;
  g.windowFillMs = 0;
  g.averageMv = 0;
  g.belowWarn = false;
  g.belowShutdown = false;
}

// Adds voltage·dt to the window (time-weighted) and recomputes the average
// once it has filled, as protection's sustained-current window does.
static void accumulate(BatteryGuard &g, int32_t mv, uint32_t dtMs)
{
  constexpr int slots = BATTERY_BUCKETS + 1;
  // One reading stands for at most one bucket (the tick is 20 ms): after a
  // stall, a single reading cannot fill the window on its own.
  if (dtMs > BATTERY_BUCKET_MS)
    dtMs = BATTERY_BUCKET_MS;
  while (dtMs > 0)
  {
    uint32_t room = BATTERY_BUCKET_MS - g.bucketFillMs;
    uint32_t h = dtMs < room ? dtMs : room;
    g.bucketCharge[g.bucketIndex] += (int64_t)mv * (int64_t)h;
    g.bucketFillMs += h;
    dtMs -= h;
    if (g.windowFillMs < BATTERY_WINDOW_MS)
      g.windowFillMs += h;
    if (g.bucketFillMs >= BATTERY_BUCKET_MS)
    {
      g.bucketIndex = (g.bucketIndex + 1) % slots;
      g.bucketCharge[g.bucketIndex] = 0; // reuses the slot that just left the window
      g.bucketFillMs = 0;
    }
  }
  if (!windowFull(g))
    return;
  // The current partial bucket, the BATTERY_BUCKETS - 1 full ones before it,
  // and the share of the oldest full bucket still inside the window.
  int64_t charge = 0;
  for (int k = 0; k < BATTERY_BUCKETS; k++)
    charge += g.bucketCharge[(g.bucketIndex - k + slots) % slots];
  int oldest = (g.bucketIndex - BATTERY_BUCKETS + slots) % slots;
  int64_t scaled = charge * (int64_t)BATTERY_BUCKET_MS +
                   g.bucketCharge[oldest] * (int64_t)(BATTERY_BUCKET_MS - g.bucketFillMs);
  constexpr int64_t divisor = (int64_t)BATTERY_WINDOW_MS * (int64_t)BATTERY_BUCKET_MS;
  // At most MAX_READING_V in mV: the window holds no reading above it.
  g.averageMv = (int32_t)((scaled + divisor / 2) / divisor);
}

// Tracks an unbroken run of full averages below a threshold.
static bool debounced(bool below, bool &running, uint32_t &sinceMs, uint32_t nowMs, uint32_t debounceMs)
{
  if (!below)
  {
    running = false;
    return false;
  }
  if (!running)
  {
    running = true;
    sinceMs = nowMs;
  }
  return nowMs - sinceMs >= debounceMs;
}

BatteryStep step(BatteryGuard &g, const BatteryReading &reading, uint32_t nowMs, bool bodyRunning)
{
  uint32_t dtMs = g.started ? nowMs - g.lastMs : 0;
  g.started = true;
  g.lastMs = nowMs;
  bool stopped = g.wasRunning && !bodyRunning;
  g.wasRunning = bodyRunning;

  if (!g.limits.enabled)
    return BatteryStep{false, false};

  BatteryStep res = {false, g.belowRestore};
  if (!reading.present)
  {
    g.input = BatteryInput::Unavailable;
    restart(g);
    return res;
  }
  int32_t mv = toMv(reading.voltageV);
  if (mv < g.noBatteryMv)
  {
    // No pack (yet): its first average must hold only the pack's readings.
    g.input = BatteryInput::NoBattery;
    restart(g);
    return res;
  }
  g.input = BatteryInput::Connected;
  if (stopped)
  {
    // Readings taken under load must not reach the rested judgement.
    restart(g);
    return res;
  }

  accumulate(g, mv, dtMs);
  if (!windowFull(g))
    return res;

  int32_t avg = g.averageMv;
  g.belowRestore = avg < g.restoreMv;
  if (!g.belowRestore)
    g.warning = false;
  bool warnDone = debounced(avg < g.warnMv, g.belowWarn, g.belowWarnSinceMs, nowMs, g.limits.debounceMs);
  bool shutdownDone = debounced(avg < g.shutdownMv, g.belowShutdown, g.belowShutdownSinceMs, nowMs,
                                g.limits.debounceMs);
  // At rest the pack carries no servo load: nothing to ride out.
  if (avg < g.warnMv && (warnDone || !bodyRunning))
    g.warning = true;
  if (shutdownDone)
  {
    g.warning = true;
    res.shutdown = true;
  }
  res.belowRestore = g.belowRestore;
  return res;
}

BatteryStatus status(const BatteryGuard &g, bool lowBatteryLatched)
{
  BatteryStatus st = {StartGate::Open, false, BatteryState::Off, false, 0.0f};
  if (!g.limits.enabled)
    return st;

  st.warning = g.warning || lowBatteryLatched;
  st.averageValid = windowFull(g);
  // averageMv is at most 60000 (the readings' clamp): exact in a float.
  st.averageV = st.averageValid ? (float)g.averageMv / 1000.0f : 0.0f;

  switch (g.input)
  {
  case BatteryInput::Unavailable:
    st.state = BatteryState::Off; // no reading: nothing to judge, the gate stays open
    break;
  case BatteryInput::NoBattery:
    st.state = BatteryState::NoBattery; // no pack: the gate stays open
    break;
  case BatteryInput::Connected:
    st.state = BatteryState::Ok;
    if (!st.averageValid)
      st.gate = StartGate::Pending;
    else if (g.averageMv < g.warnMv || st.warning)
      st.gate = StartGate::Refused;
    break;
  }
  // The warning and the latched fault outrank the input.
  if (lowBatteryLatched)
    st.state = BatteryState::Flat;
  else if (g.warning)
    st.state = BatteryState::Low;
  return st;
}

} // namespace protection
