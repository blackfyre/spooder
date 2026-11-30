#ifndef WINDOW_EXTREMES_H
#define WINDOW_EXTREMES_H

// The bridge's accumulator of telemetry window extremes: every telemetry
// frame received folds in its window's lowest supply voltage and highest
// supply current, and a take hands over the extremes folded since the
// previous take, then starts again. The link task folds; the screen takes,
// however late it runs, so no frame's extremes are lost between two screen
// updates. An empty take (no frame folded) has no extremes, never a sentinel.
// A take also keeps what peak_hold needs to judge its warning frame by frame,
// as if each frame had come on its own update.
// Hardware-free: the bridge holds it under its link lock; host tests drive it.
#include <stdint.h>
#include "protocol/protocol.h"

namespace window_extremes
{

struct Take
{
  bool any; // false: no frame folded since the previous take (fields zero)
  uint16_t minVoltageMv;
  uint16_t maxCurrentMa;
  // For peak_hold's warning: the lowest voltage among the frames whose window
  // lowest voltage was below every earlier frame's of the take by more than
  // peak_hold::VOLTAGE_WARN_MARGIN_MV (the first frame included), and the
  // highest current likewise with peak_hold::CURRENT_WARN_MARGIN_MA. A frame
  // beats a held extreme by more than the margin, judged after the frames
  // before it, exactly when the take's warn value beats it by more than the
  // margin.
  uint16_t warnVoltageMv;
  uint16_t warnCurrentMa;
  // The take's first frame's window extremes: with nothing held, the hold
  // starts from it, and a later frame is judged against it.
  uint16_t firstVoltageMv;
  uint16_t firstCurrentMa;
};

struct Accumulator
{
  Take folded = {false, 0, 0, 0, 0, 0, 0};
};

/**
 * @brief Folds in one window's lowest voltage and highest current.
 */
void fold(Accumulator &a, uint16_t minVoltageMv, uint16_t maxCurrentMa);

/**
 * @brief Folds in a telemetry frame's window extremes.
 */
void fold(Accumulator &a, const protocol::Telemetry &t);

/**
 * @brief Folds in an earlier take, as if its frames came after those already
 * folded; an empty one changes nothing.
 */
void fold(Accumulator &a, const Take &t);

/**
 * @brief The extremes folded since the previous take, and whether any frame
 * was folded; resets the accumulator.
 */
Take take(Accumulator &a);

} // namespace window_extremes

#endif // WINDOW_EXTREMES_H
