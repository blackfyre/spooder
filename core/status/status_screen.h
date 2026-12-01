#ifndef STATUS_SCREEN_H
#define STATUS_SCREEN_H

// The bridge's status screen: what each page shows (the drive, power and
// link pages, and the status strip on all of them), and the setup-mode
// screen's text lines.
// Hardware-free: the bridge lays the content out; host tests check it.
#include <stdint.h>
#include "gamepad_mapping/gamepad_mapping.h"
#include "protocol/protocol.h"
#include "session_log/writer.h"
#include "status/page_button.h"
#include "status/peak_hold.h"
#include "status/power_history.h"
#include "status/supply_band.h"
#include "wifi_drive/handheld_controller.h"

namespace status_screen
{

// The setup screen's lines: the setup text and the SD log's line.
constexpr int LINE_COUNT = 9;
// A start-up log or setup line: the log's 38 characters of 12 px (mono20)
// fill the 480 px panel less its margins (firmware/bridge/main/screen_draw).
constexpr int LINE_CHARS = 38;

enum class Tone : uint8_t
{
  Normal,
  Good,
  Warn,
  Bad,
  Muted, // labels and absent values
};

struct Line
{
  char text[LINE_CHARS + 1];
  Tone tone;
};

constexpr int TEXT_CHARS = 28; // one field of a page: 336 px at 12 px (mono20)
// The drive page's sensor line: 456 px at 12 px (mono20), the page's width
// inside its padding, for the widest line "BAT 65.53V TOF 65535MM P-327.6 R-327.6".
constexpr int SENSOR_LINE_CHARS = 38;
// The status strip: 444 px at its 12 px font (mono20), the strip's text field.
constexpr int STRIP_LINE_CHARS = 37;
constexpr int STRIP_LINES = 2;
// The header's controller field (the handheld's state) holds at most this
// many characters, so the mode chip keeps its room.
constexpr int HEADER_CONTROLLER_CHARS = 8;

struct Text
{
  char text[TEXT_CHARS + 1];
  Tone tone;
};

struct SensorLine
{
  char text[SENSOR_LINE_CHARS + 1];
  Tone tone;
};

struct Bar
{
  bool present;       // false: no value to show (link lost)
  float fraction;     // 0..1 of the bar's fixed scale
  bool held;          // a held extreme to mark
  float heldFraction; // where, on the same scale
};

// Fixed bar scales.
constexpr uint16_t BAR_MIN_MV = 4500, BAR_MAX_MV = 7500;
constexpr uint16_t BAR_MAX_MA = 15000; // the board's measurable range
// Power page traces: the current from 0 to at least this, the voltage over at
// least this span.
constexpr uint16_t TRACE_MIN_MA = 2000;
constexpr uint16_t TRACE_MIN_SPAN_MV = 500;

// Frame rates over about a second, from the counters' differences.
struct Rates
{
  bool robotValid; // the robot's counts need fresh telemetry at both ends
  uint16_t robotAccepted, robotRejected;
  bool bridgeValid;
  uint16_t bridgeAccepted, bridgeRejected;
};

struct RateMeter
{
  bool started = false;
  uint32_t atMs = 0;
  bool robotKnown = false;
  uint16_t robotAccepted = 0, robotRejected = 0;
  uint32_t bridgeAccepted = 0, bridgeRejected = 0;
  Rates rates = {};
};

constexpr uint32_t RATE_PERIOD_MS = 1000;

/**
 * @brief Updates the rates once RATE_PERIOD_MS has passed since the last
 * update: the robot's decoder counts on the bridge link (from telemetry,
 * 16-bit, wrapping) and the bridge's own decoder counts.
 */
void updateRates(RateMeter &m, uint32_t nowMs, bool telemetryFresh, const protocol::Telemetry &t,
                 uint32_t bridgeAccepted, uint32_t bridgeRejected);

struct Inputs
{
  bool emergencyStop; // the stop the command frames carry (handheld_controller::commandStop)
  gamepad_mapping::Desired desired;
  bool telemetryFresh; // robot values are current only while fresh
  protocol::Telemetry telemetry;
  uint32_t telemetryAgeMs;
  Rates rates;
  const power_history::History *history; // may be null: no history yet
  peak_hold::Hold currentPeak;           // the held highest current, mA
  peak_hold::Hold voltageLow;            // the held lowest voltage, mV
  // The robot's protection limits from its diagnostics, for the supply
  // values' bands; zero (not valid: no bands) until reported.
  supply_band::Limits supplyLimits;
  // The handheld, and the network to join.
  handheld_controller::State handheld;
  const char *network;  // may be null
  const char *password; // may be null
  // The SD log (sd_log::view(); NoCard when zero).
  session_log::View log;
};

struct Header
{
  Text mode;      // body mode and gait, the gesture playing, or STOPPED
  Text gamepad;   // the controller: the handheld's state
  Text link;      // link state
  bool recording; // the recording mark: a log file is being written
};

struct Strip
{
  char lines[STRIP_LINES][STRIP_LINE_CHARS + 1]; // the second often empty
  Tone tone;                                     // Bad and Warn fill the strip
};

struct DriveBody
{
  Text voltage, current;
  Bar voltageBar, currentBar;
  Text height, speed;
  Bar heightBar, speedBar;
  Text modes;  // the stride mode (command frames carry no stick mode)
  Text output; // servo output on or off
  // The battery first (BATT OFF without a measurement), then the reported
  // sensors; empty while the link is lost.
  SensorLine sensors;
};

struct PowerBody
{
  Text voltage, minVoltage; // newest, and the window's lowest
  Text current, maxCurrent; // newest, and the window's highest
  Text note;
  // The traces' scales.
  uint16_t traceLowMv, traceHighMv, traceHighMa;
};

struct LinkBody
{
  Text robot;  // the robot's decoder, accepted and rejected per second
  Text bridge; // the bridge's decoder
  Text age;    // of the newest telemetry
  Text source; // which operator source the robot follows
  // Whether or not the link is up.
  Text network;  // the network name
  Text password; // its password
  Text handheld; // the handheld's state
  Text log;      // the SD log's line (logLine), drawn on the age's row
};

struct View
{
  page_button::Page page;
  Header header;
  Strip strip;
  DriveBody drive; // filled on the drive page
  PowerBody power; // on the power page
  LinkBody link;   // on the link page
};

/**
 * @brief Composes @p page: the header and status strip, as on every page,
 * and that page's body.
 */
void composePage(const Inputs &in, page_button::Page page, View &out);

// The setup-mode screen: text on the left, the joining QR code (222 px) on
// the right. Lines hold at most SETUP_LINE_CHARS characters and must fit
// SETUP_TEXT_WIDTH_PX at the screen font (mono24, 14 px a character).
constexpr int SETUP_LINE_CHARS = 17;
constexpr int SETUP_TEXT_WIDTH_PX = 242; // left of the 222 px QR code

/**
 * @brief The SD log's line (design D9 of bridge-sd-log), the same on the
 * link page and the setup screen, at most SETUP_LINE_CHARS characters:
 * SD NONE (muted) with no card; SD <session> <size in MiB> (good) while
 * recording; SD <session> DROP <n> (warning) while recording with records
 * dropped, SD DROP <n> above 99 (no room for the session); SD FULL, SD ERROR, SD NAMES USED (warning).
 */
void logLine(const session_log::View &log, char text[SETUP_LINE_CHARS + 1], Tone &tone);

struct SetupInputs
{
  const char *ssid; // the access point's network name
  const char *password;
  const char *address;  // the portal's address
  bool portalConnected; // a portal page polled within the last second
  bool telemetryFresh;
  protocol::Telemetry telemetry;
  session_log::View log; // the SD log (NoCard when zero)
};

/**
 * @brief The setup screen: SETUP MODE, network name, password, address,
 * portal client, link state, e-stop (the robot's latched emergency-stop
 * fault in fresh telemetry; the bridge has no stop of its own), while the
 * link is up the body mode (Stopped while the body is not running), and
 * last the SD log's line (logLine), as on the link page.
 */
void composeSetup(const SetupInputs &in, Line out[LINE_COUNT]);

/**
 * @brief Short name of one protection fault bit, or nullptr if unknown.
 */
const char *faultName(uint16_t bit);

} // namespace status_screen

#endif // STATUS_SCREEN_H
