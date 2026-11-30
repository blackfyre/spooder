#include "peak_hold.h"

#include "status/window_extremes.h"

namespace peak_hold
{

// Returns the held value towards @p reading at @p ratePerS, only for the time
// past the hold.
static void returnTowards(Hold &h, Extreme extreme, float ratePerS, uint32_t nowMs, float reading)
{
  uint32_t holdEnd = h.reachedMs + HOLD_MS;
  uint32_t from = (int32_t)(h.lastMs - holdEnd) > 0 ? h.lastMs : holdEnd;
  h.lastMs = nowMs;
  if ((int32_t)(nowMs - from) <= 0)
    return;
  float step = ratePerS * (float)(nowMs - from) / 1000.0f;
  if (extreme == Extreme::Max)
    h.value = h.value - step > reading ? h.value - step : reading;
  else
    h.value = h.value + step < reading ? h.value + step : reading;
}

// update(), with the warning's margin judged on @p warnReading (at most as
// far out as @p reading): the warn value of a take of several frames. With
// nothing held, the hold starts from @p first (the take's first frame) for
// the warning, and ends at @p reading.
static void apply(Hold &h, Extreme extreme, float ratePerS, float warnMargin, uint32_t nowMs, bool fresh, float reading,
                  float warnReading, float first)
{
  if (!fresh)
  {
    h.present = false;
    h.warning = false;
    return;
  }
  if (h.warning && (int32_t)(nowMs - h.warnUntilMs) >= 0)
    h.warning = false;
  if (!h.present)
  {
    // Holding starts from the first frame; a later one in the same take may
    // already beat it past the margin.
    h.value = first;
    h.warning = false;
    h.present = true;
    h.reachedMs = nowMs;
    h.lastMs = nowMs;
  }
  bool beyond = extreme == Extreme::Max ? reading >= h.value : reading <= h.value;
  if (beyond)
  {
    float by = extreme == Extreme::Max ? reading - h.value : h.value - reading;
    float warnBy = extreme == Extreme::Max ? warnReading - h.value : h.value - warnReading;
    // A new extreme past the margin starts the warning; while warning, any
    // new extreme keeps it.
    if (warnBy > warnMargin || (h.warning && by > 0))
    {
      h.warning = true;
      h.warnUntilMs = nowMs + WARN_MS;
    }
  }
  if (beyond)
  {
    h.value = reading;
    h.reachedMs = nowMs;
    h.lastMs = nowMs;
    return;
  }
  returnTowards(h, extreme, ratePerS, nowMs, reading);
}

void update(Hold &h, Extreme extreme, float ratePerS, float warnMargin, uint32_t nowMs, bool fresh, float reading)
{
  apply(h, extreme, ratePerS, warnMargin, nowMs, fresh, reading, reading, reading);
}

void updateWithoutReading(Hold &h, Extreme extreme, float ratePerS, uint32_t nowMs, bool fresh, float newest)
{
  if (!fresh)
  {
    h.present = false;
    h.warning = false;
    return;
  }
  if (h.warning && (int32_t)(nowMs - h.warnUntilMs) >= 0)
    h.warning = false;
  if (!h.present)
    return; // nothing held: only a reading starts a hold
  bool beyond = extreme == Extreme::Max ? newest > h.value : newest < h.value;
  if (beyond)
  {
    // Never moves to an old frame's extreme beyond the held value: that
    // would re-arm it without restarting its hold.
    h.lastMs = nowMs;
    return;
  }
  returnTowards(h, extreme, ratePerS, nowMs, newest);
}

void updateCurrent(Hold &h, uint32_t nowMs, bool fresh, const window_extremes::Take &take, uint16_t newestMaxCurrentMa)
{
  if (take.any)
    apply(h, Extreme::Max, CURRENT_FALL_MA_PER_S, CURRENT_WARN_MARGIN_MA, nowMs, fresh, take.maxCurrentMa,
          take.warnCurrentMa, take.firstCurrentMa);
  else
    updateWithoutReading(h, Extreme::Max, CURRENT_FALL_MA_PER_S, nowMs, fresh, newestMaxCurrentMa);
}

void updateVoltage(Hold &h, uint32_t nowMs, bool fresh, const window_extremes::Take &take, uint16_t newestMinVoltageMv)
{
  if (take.any)
    apply(h, Extreme::Min, VOLTAGE_RISE_MV_PER_S, VOLTAGE_WARN_MARGIN_MV, nowMs, fresh, take.minVoltageMv,
          take.warnVoltageMv, take.firstVoltageMv);
  else
    updateWithoutReading(h, Extreme::Min, VOLTAGE_RISE_MV_PER_S, nowMs, fresh, newestMinVoltageMv);
}

} // namespace peak_hold
