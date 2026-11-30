#ifndef BRIDGE_DISPLAY_H
#define BRIDGE_DISPLAY_H

// Status screen on the Waveshare board's ST7796 (320×480, used landscape at
// 480×320, the layout of screen_draw.h).
// The panel's reset is the TCA9554's EXIO1, pulsed by board_power::start(),
// which the boot path runs before setup() or setupStart().
// At power-up: the Spooder logo, then a start-up log, then the status screen
// (an active emergency stop skips straight to it). The status screen has
// three pages (core/status/status_screen) in the Blackfyre dark palette;
// update() redraws at most every REFRESH_MS, and only the regions (header,
// body, status strip, page marker) whose content changed, each drawn off
// screen in one reusable sprite.
// In setup mode there is no logo: setupStart() draws the joining QR code on
// the right, and setupUpdate() keeps the text on the left current.
#include <stdint.h>
#include "gamepad_mapping/gamepad_mapping.h"
#include "link.h"
#include "status/page_button.h"
#include "wifi_drive/handheld_controller.h"

namespace display
{

constexpr uint32_t REFRESH_MS = 250;
constexpr uint32_t LOGO_MS = 1500;
constexpr uint32_t BOOT_LOG_MS = 1500; // after the logo

/**
 * @brief Starts the panel and shows the logo. The start-up log begins with
 * `Build <buildId>`, the identity fitted to the line (build_identity::fit),
 * then `Boot`.
 */
void setup(const char *buildId);

/**
 * @brief Adds `Build <buildId>` to the start-up log, the identity fitted to
 * the line (build_identity::fit). setup() calls it; setup mode, which has no
 * logo, calls it before its own start-up log lines.
 */
void bootBuildMessage(const char *buildId);

/**
 * @brief Adds a line to the start-up log (shown after the logo).
 */
void bootMessage(const char *text, bool ok = true);

// WiFi drive's part of the status screen.
struct Drive
{
  handheld_controller::State handheld;
  const char *network;  // the access point's network name
  const char *password; // its password
};

/**
 * @brief Records the power history and link rates, and redraws @p page when
 * due. Call on every pass of WiFi drive's screen task, with @p linkStatus
 * from robot_link::status(true), whose window-extremes takes feed the history
 * and the held extremes.
 */
void update(uint32_t nowMs, page_button::Page page, const gamepad_mapping::Desired &desired,
            const robot_link::Status &linkStatus, const Drive &drive);

/**
 * @brief True once the status screen is shown (the start-up sequence is over):
 * from then on the BOOT button switches pages.
 */
bool statusShown();

/**
 * @brief True while the boot logo is shown (the setup-mode button counts
 * only then).
 */
bool showingLogo();

/**
 * @brief Keeps the logo up while @p hold (the setup-mode button is down), so
 * a hold that starts late in the logo can still complete.
 */
void holdLogo(bool hold);

// --- setup mode ---------------------------------------------------------------

/**
 * @brief Setup mode, before setupStart(): starts the panel and shows the
 * start-up log's queued lines for BOOT_LOG_MS, blocking. Setup mode has no
 * logo; its boot path calls this only when the board bring-up named a failed
 * step, so that step is shown in the start-up log there too.
 */
void setupShowStartupLog();

/**
 * @brief Starts the panel for setup mode (no logo) and draws the joining QR
 * code for @p joinCode on the right.
 */
void setupStart(const char *joinCode);

/**
 * @brief Redraws the setup screen's text (at most every REFRESH_MS, changed
 * lines only).
 */
void setupUpdate(uint32_t nowMs, const char *ssid, const char *password, bool portalConnected,
                 const robot_link::Status &linkStatus);

} // namespace display

#endif // BRIDGE_DISPLAY_H
