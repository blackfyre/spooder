#include "window_extremes.h"

#include "status/peak_hold.h"

namespace window_extremes
{

// Folds frames (one, or an earlier take's) whose extremes, warn values and
// first frame are @p t's, after those already folded.
static void foldAfter(Take &f, const Take &t)
{
  const uint16_t minVoltageMv = t.minVoltageMv, maxCurrentMa = t.maxCurrentMa;
  const uint16_t warnVoltageMv = t.warnVoltageMv, warnCurrentMa = t.warnCurrentMa;
  if (!f.any)
  {
    f.firstVoltageMv = t.firstVoltageMv;
    f.firstCurrentMa = t.firstCurrentMa;
  }
  // A warn value counts only if it also beats every frame folded before by
  // more than the margin; one that does not is the largest of its take, so
  // no other of that take could.
  if (!f.any || (float)f.minVoltageMv - (float)warnVoltageMv > peak_hold::VOLTAGE_WARN_MARGIN_MV)
    f.warnVoltageMv = warnVoltageMv;
  if (!f.any || (float)warnCurrentMa - (float)f.maxCurrentMa > peak_hold::CURRENT_WARN_MARGIN_MA)
    f.warnCurrentMa = warnCurrentMa;
  if (!f.any || minVoltageMv < f.minVoltageMv)
    f.minVoltageMv = minVoltageMv;
  if (!f.any || maxCurrentMa > f.maxCurrentMa)
    f.maxCurrentMa = maxCurrentMa;
  f.any = true;
}

void fold(Accumulator &a, uint16_t minVoltageMv, uint16_t maxCurrentMa)
{
  const Take frame = {true, minVoltageMv, maxCurrentMa, minVoltageMv, maxCurrentMa, minVoltageMv, maxCurrentMa};
  foldAfter(a.folded, frame);
}

void fold(Accumulator &a, const protocol::Telemetry &t)
{
  fold(a, t.windowMinVoltageMv, t.windowMaxCurrentMa);
}

void fold(Accumulator &a, const Take &t)
{
  if (t.any)
    foldAfter(a.folded, t);
}

Take take(Accumulator &a)
{
  Take t = a.folded;
  a.folded = {false, 0, 0, 0, 0, 0, 0};
  return t;
}

} // namespace window_extremes
