#ifndef BRIDGE_BOARD_POWER_H
#define BRIDGE_BOARD_POWER_H

// The board bring-up adapter (spec bridge-board: board bring-up at start-up):
// starts the board's I2C adapter (board_i2c), then runs
// core/board/power_bringup's steps on it (the AXP2101's DCDC1, VBUS limits
// and camera rails, each read back; EXIO1 an output and the panel reset
// pulse). Each boot path calls start() right after robot_link::start, so
// command frames already flow (the link task never touches I2C), and before
// the display and WiFi. A failed step is printed on the console and queued
// for the start-up log (setup mode shows that log before its setup screen
// only when a step failed); the boot path carries on either way.

namespace board_power
{

/**
 * @brief Brings the board up, printing each failed step. Once, from the boot
 * path's task.
 */
void start();

/**
 * @brief Adds the bring-up's outcome to the start-up log (display::
 * bootMessage): one line when every step succeeded, otherwise one line per
 * failed step. In WiFi drive, call after display::setup, so the lines follow
 * `Build` and `Boot`.
 */
void showInStartupLog();

/**
 * @brief True when the I2C adapter started and every step succeeded.
 */
bool ok();

} // namespace board_power

#endif // BRIDGE_BOARD_POWER_H
