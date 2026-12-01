#ifndef BRIDGE_SCREEN_DRAW_H
#define BRIDGE_SCREEN_DRAW_H

// Draws the status screen's regions (core/status/status_screen's View) in the
// Blackfyre dark palette onto any LovyanGFX surface: the bridge's region
// sprite, or a whole-screen sprite in the host screenshot tool
// (tools/bridge-screenshots). Each function fills its region's ground at
// y0 and draws within it.
#include <stdint.h>
#include "lovyangfx_include.h"

#include "setup/access_point.h"
#include "status/page_button.h"
#include "status/power_history.h"
#include "status/status_screen.h"

namespace screen_draw
{

// The Blackfyre design system's dark app palette (RGB888).
namespace bf
{
constexpr uint32_t INK = 0x1b1b19;
constexpr uint32_t INK_RAISED = 0x2c2c29;
constexpr uint32_t INK_CARD_HOVER = 0x383834;
constexpr uint32_t INK_CODE = 0x121211;
constexpr uint32_t SURFACE = 0xf3f2ee;
constexpr uint32_t INK_SUBTLE = 0xa19e96;
constexpr uint32_t ACCENT = 0xe2551d;
constexpr uint32_t ACCENT_ON_DARK = 0xff8a4c;
constexpr uint32_t OK = 0x7fd88a;
constexpr uint32_t WARN = 0xe0af68;
constexpr uint32_t SERIES_1_DARK = 0x3987e5; // voltage
constexpr uint32_t SERIES_2 = 0xd55181;      // current
} // namespace bf

// The screen's regions, top to bottom, on the 480x320 panel in landscape.
struct Region
{
  int y, h;
};
constexpr Region HEADER = {0, 44};
constexpr Region BODY = {44, 200};
constexpr Region STRIP = {244, 56};
constexpr Region MARKER = {300, 20};
constexpr int WIDTH = 480;
constexpr int PAD = 12;
static_assert(HEADER.y == 0 && BODY.y == HEADER.y + HEADER.h && STRIP.y == BODY.y + BODY.h &&
                  MARKER.y == STRIP.y + STRIP.h && MARKER.y + MARKER.h == 320,
              "regions fill the screen");
constexpr int HEIGHT = 320;

// The smooth fonts, loaded once and shared by the panel and the sprite.
struct Font
{
  lgfx::PointerWrapper data;
  lgfx::VLWfont font;
  bool loaded = false;

  void load(const uint8_t *array, size_t size)
  {
    data.set(array, size);
    loaded = font.loadFont(&data);
  }
};
// JetBrains Mono at 20 and 24 px, Archivo SemiBold at 28 and 44 px
// (scripts/make_fonts.py).
extern Font mono20, mono24, sans28, sans44;

/**
 * @brief Loads the four fonts from their generated data, once (later calls
 * do nothing).
 */
void loadFonts();

void useFont(lgfx::LovyanGFX &g, Font &f);
uint32_t toneColour(status_screen::Tone t);

// The header's recording mark: a dot in the good tone, right of the link
// text, in the room the right padding and the header's spare width leave
// (the widest mode text keeps its field; tools/bridge-screenshots --check).
constexpr int REC_MARK_D = 10;   // diameter
constexpr int REC_MARK_EDGE = 4; // from the screen's right edge
constexpr int REC_MARK_GAP = 6;  // between the link text and the dot
// How far the header's texts move left while the mark shows.
constexpr int REC_MARK_ROOM = REC_MARK_EDGE + REC_MARK_D + REC_MARK_GAP - PAD;
static_assert(REC_MARK_ROOM >= 0, "the mark needs more room than the padding");

void drawHeader(lgfx::LovyanGFX &g, int y0, const status_screen::Header &hd);
void drawStrip(lgfx::LovyanGFX &g, int y0, const status_screen::Strip &s);
void drawMarker(lgfx::LovyanGFX &g, int y0, page_button::Page page);
void drawDrive(lgfx::LovyanGFX &g, int y0, const status_screen::DriveBody &d);
void drawPower(lgfx::LovyanGFX &g, int y0, const status_screen::PowerBody &p, const power_history::History *h);
void drawLink(lgfx::LovyanGFX &g, int y0, const status_screen::LinkBody &l);

// The text-fit check (tools/bridge-screenshots --check). When set, every text
// drawn is reported (and the recording mark, as a text of its own): its left and top edges and its width and height (the
// font's cell) on the surface, the width of the field it must fit, and the
// surface's height. The bridge never sets it.
using TextFitHook = void (*)(const char *text, int left, int top, int width, int height, int fieldWidth,
                             int surfaceHeight);
extern TextFitHook textFitHook;

// The start-up log: up to LOG_LINES lines of status_screen::LINE_CHARS in
// mono20, LOG_LINE_HEIGHT apart from MARGIN_Y, starting at MARGIN_X. The
// font's cell (MONO20_CELL) is taller than the spacing, but its ink (rows
// MONO20_INK_TOP up to, not including, MONO20_INK_BOTTOM of the cell, over
// every glyph; tools/bridge-screenshots --check measures them) is not,
// so the lines are drawn on a cleared screen, without a ground of their own.
constexpr int MONO20_CELL = 27; // ascent 21 + descent 6 (--check compares fontHeight())
constexpr int MONO20_INK_TOP = 4, MONO20_INK_BOTTOM = 25;
constexpr int MARGIN_X = 8;
constexpr int MARGIN_Y = 6;
constexpr int LOG_LINES = 14;
constexpr int LOG_LINE_HEIGHT = 22;
static_assert(MARGIN_Y + (LOG_LINES - 1) * LOG_LINE_HEIGHT + MONO20_CELL <= HEIGHT, "the start-up log fits the screen");
static_assert(MONO20_INK_BOTTOM - MONO20_INK_TOP <= LOG_LINE_HEIGHT, "the log lines' ink does not overlap");

/**
 * @brief Draws start-up log line @p i on a ground already filled with
 * bf::INK.
 */
void drawLogLine(lgfx::LovyanGFX &g, int i, const status_screen::Line &l);

// The setup screen: the joining QR code on the right, vertically centred;
// the text keeps to the left of it (status_screen::SETUP_TEXT_WIDTH_PX). The
// join code is at most 46 bytes (access_point::JOIN_CODE_SIZE with WiFi
// drive's longer network name; setup mode's is 40), so version 3 (29
// modules, 53 bytes at low error correction) holds it; at 6 px per module
// with a quiet zone of 4 modules on each side the code is 222 px square, and
// drawSetupLine clears only left of that.
constexpr uint8_t SETUP_QR_VERSION = 3;
constexpr int SETUP_QR_MODULE_PX = 6;
constexpr int SETUP_QR_QUIET_MODULES = 4;
constexpr int SETUP_QR_SIZE = (17 + 4 * SETUP_QR_VERSION + 2 * SETUP_QR_QUIET_MODULES) * SETUP_QR_MODULE_PX;
constexpr int SETUP_QR_VERSION_BYTES = 53; // version 3's byte-mode capacity at low error correction
static_assert(access_point::JOIN_CODE_SIZE - 1 <= SETUP_QR_VERSION_BYTES, "every join code fits version 3");
// Nine lines (the setup text and the SD log's line), each holding its whole
// mono24 cell.
constexpr int SETUP_LINE_HEIGHT = 34;
constexpr int MONO24_CELL = 33; // ascent 25 + descent 8
constexpr int SETUP_MARGIN_Y = (HEIGHT - status_screen::LINE_COUNT * SETUP_LINE_HEIGHT) / 2;
static_assert(MONO24_CELL <= SETUP_LINE_HEIGHT && SETUP_MARGIN_Y >= 0, "the setup lines fit the screen, apart");
static_assert(MARGIN_X + status_screen::SETUP_TEXT_WIDTH_PX + MARGIN_X <= WIDTH - SETUP_QR_SIZE,
              "the setup text stays left of the QR code");
static_assert(SETUP_QR_SIZE <= HEIGHT, "the QR code fits the screen height");

// Where the QR code was drawn, its quiet zone included: a square of @c size
// at (@c x, @c y); @c size is 0 when the join code could not be encoded.
struct QrBounds
{
  int x, y, size;
};

/**
 * @brief Draws the setup screen's joining QR code for @p joinCode on the
 * right of @p g: dark modules on white, SETUP_QR_MODULE_PX each, with the
 * quiet zone. Returns its bounds.
 */
QrBounds drawSetupQr(lgfx::LovyanGFX &g, const char *joinCode);

/**
 * @brief Draws setup screen line @p i (status_screen::composeSetup) left of
 * the QR code, on the status screen's ground.
 */
void drawSetupLine(lgfx::LovyanGFX &g, int i, const status_screen::Line &l);

} // namespace screen_draw

#endif // BRIDGE_SCREEN_DRAW_H
