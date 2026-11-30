#ifndef BOARD_EXPANDER_OUTPUT_H
#define BOARD_EXPANDER_OUTPUT_H

// The bridge board's TCA9554 output register as shared state: the last value
// the expander accepted, and the one rule for changing it. Several owners
// drive different pins of the same register (the panel reset now, others
// later), so every change is a read-modify-write of that value, made here
// and nowhere else: the candidate keeps every bit outside the caller's mask,
// is handed to the transport, and becomes the new value only when the
// transport reports success. After a failed write the next write is computed
// from the last value the expander accepted.
//
// Hardware-free: the bridge's board_i2c adapter holds one State and passes a
// transport around its I2C transfer; host tests pass fakes.
#include <stdint.h>

namespace expander_output
{

// The transport's success status. Any other value is a failure, returned
// unchanged to the caller (on the bridge, an esp_err_t: OK equals ESP_OK,
// which board_i2c.cpp asserts).
constexpr int OK = 0;

// Sends @p value to the output register; returns OK or a failure status.
using Transmit = int (*)(void *ctx, uint8_t value);

// The expander's pins by owner, one bit each (EXIOn is bit n).
constexpr uint8_t EXIO_LCD_RESET = 1u << 1; // output: the panel and touch reset (board bring-up)
constexpr uint8_t EXIO_SD_DETECT = 1u << 3; // input: the TF card-detect contact (bridge-sd-log)
// EXIO3 is the TF card detect (SD_CD) on V2 boards only; the V1 schematic
// wires it to the card's SD_CS. bridge-sd-log handles both revisions.
// Every pin an owner drives, and every pin an owner reads. A pin given to two
// owners, or named both ways, fails the build here.
constexpr uint8_t OUTPUT_PINS = EXIO_LCD_RESET;
constexpr uint8_t INPUT_PINS = EXIO_SD_DETECT;
static_assert((OUTPUT_PINS & INPUT_PINS) == 0, "an expander pin is both an output and an input");

class State
{
public:
  /**
   * @brief Takes @p readBack, the output register as read from the expander,
   * as the value.
   */
  void seed(uint8_t readBack);

  /**
   * @brief The last value the expander accepted (or the seed).
   */
  uint8_t value() const;

  /**
   * @brief The value with the bits in @p mask set to those of @p levels and
   * every other bit kept.
   */
  uint8_t candidate(uint8_t mask, uint8_t levels) const;

  /**
   * @brief Sends the candidate through @p transmit and takes it as the value
   * only when @p transmit returns OK.
   * @return what @p transmit returned, unchanged
   */
  int write(uint8_t mask, uint8_t levels, Transmit transmit, void *ctx);

private:
  uint8_t value_ = 0;
};

} // namespace expander_output

#endif // BOARD_EXPANDER_OUTPUT_H
