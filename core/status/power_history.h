#ifndef POWER_HISTORY_H
#define POWER_HISTORY_H

// The robot's supply voltage and current over the last minute, as the bridge
// saw them in telemetry: one sample every SAMPLE_MS while the link is up, a
// gap while it is lost. Each sample holds the lowest voltage and the highest
// current of the telemetry frames' window extremes since the previous sample
// (window_extremes takes). The bridge's power page draws it.
// Hardware-free: the bridge feeds it from loop(); host tests drive it.
#include <stdint.h>
#include "status/window_extremes.h"

namespace power_history
{

constexpr uint32_t SAMPLE_MS = 100;
constexpr int SAMPLE_COUNT = 600; // 60 s
constexpr uint32_t WINDOW_MS = SAMPLE_MS * SAMPLE_COUNT;
// A late call fills up to this many missed samples with its extremes (a
// redraw can delay loop() that long); longer delays are gaps.
constexpr int BACKFILL_SAMPLES = 5;

struct Sample
{
  bool present;       // false: a gap (the link was lost)
  uint16_t voltageMv; // the lowest voltage over the sample
  uint16_t currentMa; // the highest current over the sample
};

struct History
{
  Sample samples[SAMPLE_COUNT] = {};
  int next = 0;  // where the next sample goes
  int count = 0; // samples recorded, at most SAMPLE_COUNT
  bool started = false;
  uint32_t dueMs = 0; // when the next sample is due
  // The takes given since the last sample written, for the next one due.
  window_extremes::Accumulator pending;
};

// One column of a trace: the range of the samples it covers.
struct Column
{
  bool present; // false when every sample it covers is a gap or unrecorded
  uint16_t minVoltageMv, maxVoltageMv;
  uint16_t minCurrentMa, maxCurrentMa;
};

/**
 * @brief Folds @p take (the window extremes of the frames received since the
 * previous call; empty when none) into the pending extremes, then records the
 * samples due by @p nowMs. While @p fresh a sample holds the pending
 * extremes, or, with nothing pending, the newest frame's window extremes
 * (@p newestMinVoltageMv, @p newestMaxCurrentMa) again; otherwise it is a
 * gap. Writing samples clears the pending extremes, so a take given when no
 * sample is due counts in the next one. A late call gives its sample to the
 * newest BACKFILL_SAMPLES due, and gaps to any older ones; a pause longer
 * than the window fills it once.
 */
void record(History &h, uint32_t nowMs, bool fresh, const window_extremes::Take &take, uint16_t newestMinVoltageMv,
            uint16_t newestMaxCurrentMa);

/**
 * @brief The newest sample (the extremes of its SAMPLE_MS, not a point
 * reading: the power page shows the telemetry's point values instead);
 * false when there is none or it is a gap.
 */
bool newest(const History &h, Sample &out);

/**
 * @brief The window's lowest and highest sample voltage (each sample's lowest)
 * and highest current; false when it holds no sample.
 */
bool extremes(const History &h, uint16_t &minVoltageMv, uint16_t &maxVoltageMv, uint16_t &maxCurrentMa);

/**
 * @brief The window as @p width columns, oldest on the left, the newest
 * sample in the last column. Columns before the first recorded sample are
 * absent.
 */
void columns(const History &h, int width, Column out[]);

} // namespace power_history

#endif // POWER_HISTORY_H
