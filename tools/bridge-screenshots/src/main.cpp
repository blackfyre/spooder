// Renders the bridge's status screen pages in WiFi drive, in chosen states,
// and the setup screen to PNGs: the bridge's drawing code (screen_draw) and
// content (status_screen) into a 480×320 sprite, optionally scaled up
// without smoothing so the pixels stay those of the panel.
//
// With --check it renders nothing and runs the text-fit check instead
// (status-display: screen layout on the 3.5-inch panel): every page and the
// setup screen are composed with the longest texts each field can hold, each
// region drawn into a sprite of its own height as the bridge draws it, and
// the check fails when a text is wider than its field, leaves its region or
// overlaps another text there, or when the setup screen's QR code with its quiet zone is under 200 px
// square or reaches into the setup text.
//
//   bridge-screenshots <output directory> [scale]
//   bridge-screenshots --check
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <vector>

#include "protection/protection.h"
#include "setup/access_point.h"
#include "screen_draw.h"
#include "status/window_extremes.h"

using namespace screen_draw;
using page_button::Page;

struct Shot
{
  const char *name;
  Page page;
  status_screen::Inputs in;
};

// The SD log's states the screen shows, for the check: no card, recording
// with the longest size and the longest drops, and each stopped state.
static session_log::View logState(session_log::State state, uint32_t session, uint32_t fileBytes, uint32_t drops)
{
  session_log::View v = {};
  v.state = state;
  v.session = session;
  v.fileBytes = fileBytes;
  v.drops = drops;
  return v;
}
static const session_log::View LOG_STATES[] = {
    logState(session_log::State::NoCard, 0, 0, 0),
    logState(session_log::State::Recording, 13, 64u * 1024u * 1024u, 0), // SD 000013 64.0M
    logState(session_log::State::Recording, 999999, session_log::MAX_FILE_BYTES - 1, 0),
    logState(session_log::State::Recording, 13, 1024, 25),             // SD 000013 DROP 25
    logState(session_log::State::Recording, 999999, 1024, UINT32_MAX), // SD DROP 999999999
    logState(session_log::State::Full, 13, 0, 0),
    logState(session_log::State::CardError, 13, 0, 0),
    logState(session_log::State::NamesUsedUp, 999999, 0, 0), // SD NAMES USED
};

// WiFi drive with the handheld in control.
static status_screen::Inputs healthy()
{
  status_screen::Inputs in = {};
  in.handheld = handheld_controller::State::InControl;
  in.network = "spooder-drive-3f2a";
  in.password = "k7m2qw9xhe";
  in.desired.height = 60;
  in.desired.speed = 44;
  in.desired.stride = StrideMode::Dynamic;
  in.telemetryFresh = true;
  in.telemetryAgeMs = 40;
  in.telemetry.bodyMode = 2; // Walk
  in.telemetry.gait = 0;     // Tri
  in.telemetry.outputsOn = true;
  in.telemetry.voltageMv = 6080;
  in.telemetry.currentMa = 1840;
  in.telemetry.sensorsAvailable = protocol::SENSOR_BATTERY;
  in.telemetry.batteryMv = 7400;
  // 50 command frames a second; telemetry, pose and diagnostics at 25 Hz.
  in.rates = {true, 50, 0, true, 75, 0};
  // A stand a moment ago: the surge and the sag still held.
  in.currentPeak = {true, 4300, 0, 0};
  in.voltageLow = {true, 5540, 0, 0};
  // The robot's limits from its diagnostics: power_limits.example.h's.
  in.supplyLimits = {4800, 5200, 6800, 6000, 9000};
  return in;
}

// A minute on the bench: idle, a stand from Sleep (the surge and its sag),
// standing, then walking; the supply sags 0.125 Ω with the current. The
// robot's 20 ms ticks go out as telemetry at 25 Hz, each frame with its
// two-tick window's extremes, folded into an accumulator that the screen
// loop takes and records on every 20 ms pass, as the bridge does.
static void benchMinute(power_history::History &h)
{
  uint32_t t = 0;
  window_extremes::Accumulator received;
  protocol::Telemetry newest = {};
  bool haveFrame = false; // fresh from the first frame, as on the bridge
  uint16_t windowMinMv = UINT16_MAX, windowMaxMa = 0;
  auto at = [&](uint32_t untilMs, auto currentMa)
  {
    for (; t < untilMs; t += 20)
    {
      uint16_t ma = (uint16_t)currentMa(t);
      uint16_t mv = (uint16_t)(6080 - ma / 8); // 0.125 Ω
      windowMinMv = mv < windowMinMv ? mv : windowMinMv;
      windowMaxMa = ma > windowMaxMa ? ma : windowMaxMa;
      if (t / 20 % 2 == 1) // a telemetry tick: the frame, and a new window
      {
        newest.voltageMv = mv;
        newest.currentMa = ma;
        newest.windowMinVoltageMv = windowMinMv;
        newest.windowMaxCurrentMa = windowMaxMa;
        window_extremes::fold(received, newest);
        haveFrame = true;
        windowMinMv = UINT16_MAX;
        windowMaxMa = 0;
      }
      power_history::record(h, t, haveFrame, window_extremes::take(received), newest.windowMinVoltageMv,
                            newest.windowMaxCurrentMa);
    }
  };
  at(10000, [](uint32_t) { return 60; });
  at(10300, [](uint32_t) { return 4300; });
  at(11000, [](uint32_t ms) { return 4300 - (ms - 10300) * 5; });
  at(25000, [](uint32_t ms) { return 450 + (ms / 20 % 7) * 10; });
  at(60000, [](uint32_t ms) { return 1150 + (int)(900 * ((ms / 20) % 25) / 25) + (ms / 20 % 3) * 120; });
}

// Draws @p view's regions onto @p screen at their places.
static void drawPage(lgfx::LovyanGFX &screen, const status_screen::View &view, const power_history::History *h)
{
  drawHeader(screen, HEADER.y, view.header);
  switch (view.page)
  {
  case Page::Drive:
    drawDrive(screen, BODY.y, view.drive);
    break;
  case Page::Power:
    drawPower(screen, BODY.y, view.power, h);
    break;
  case Page::Link:
    drawLink(screen, BODY.y, view.link);
    break;
  }
  drawStrip(screen, STRIP.y, view.strip);
  drawMarker(screen, MARKER.y, view.page);
}

// Scales @p screen into @p scaled without smoothing and writes it to @p path.
static bool writePng(LGFX_Sprite &screen, LGFX_Sprite &scaled, int scale, const std::string &path)
{
  for (int y = 0; y < HEIGHT; y++)
    for (int x = 0; x < WIDTH; x++)
      scaled.fillRect(x * scale, y * scale, scale, scale, screen.readPixel(x, y));
  size_t length = 0;
  void *png = scaled.createPng(&length, 0, 0, scaled.width(), scaled.height());
  if (!png)
    fprintf(stderr, "createPng failed (%dx%d)\n", (int)scaled.width(), (int)scaled.height());
  FILE *f = png ? fopen(path.c_str(), "wb") : nullptr;
  bool written = f && fwrite(png, 1, length, f) == length;
  if (f)
    fclose(f);
  free(png);
  if (!written)
  {
    fprintf(stderr, "could not write %s\n", path.c_str());
    return false;
  }
  printf("%s\n", path.c_str());
  return true;
}

// --- the text-fit check ------------------------------------------------------------

static const char *checkContext = "";
static int textsChecked, failures;

// The texts drawn so far on one surface (a region, a start-up log line or
// the setup screen's lines): none may overlap another.
struct DrawnText
{
  std::string text;
  int left, top, width, height;
};
static std::vector<DrawnText> drawn;

static void beginSurface()
{
  drawn.clear();
}

static void fail(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void fail(const char *fmt, ...)
{
  va_list args;
  va_start(args, fmt);
  fprintf(stderr, "text-fit check: %s: ", checkContext);
  vfprintf(stderr, fmt, args);
  fprintf(stderr, "\n");
  va_end(args);
  failures++;
}

static void onText(const char *text, int left, int top, int width, int height, int fieldWidth, int surfaceHeight)
{
  textsChecked++;
  if (width > fieldWidth)
    fail("\"%s\" is %d px wide, its field %d px", text, width, fieldWidth);
  if (left < 0 || left + width > WIDTH)
    fail("\"%s\" spans x %d to %d, off the %d px screen", text, left, left + width, WIDTH);
  if (top < 0 || top + height > surfaceHeight)
    fail("\"%s\" spans y %d to %d, outside its %d px region", text, top, top + height, surfaceHeight);
  for (const DrawnText &d : drawn)
    if (left < d.left + d.width && d.left < left + width && top < d.top + d.height && d.top < top + height)
      fail("\"%s\" (%d, %d, %dx%d) overlaps \"%s\" (%d, %d, %dx%d)", text, left, top, width, height, d.text.c_str(),
           d.left, d.top, d.width, d.height);
  drawn.push_back({text, left, top, width, height});
}

// One sprite per region, of the region's height: the bridge draws each
// region through such a sprite, so a text leaving it would be cut.
struct RegionSprites
{
  LGFX_Sprite header, body, strip, marker;

  bool create()
  {
    LGFX_Sprite *all[] = {&header, &body, &strip, &marker};
    const Region regions[] = {HEADER, BODY, STRIP, MARKER};
    for (int i = 0; i < 4; i++)
    {
      all[i]->setColorDepth(16);
      if (!all[i]->createSprite(WIDTH, regions[i].h))
        return false;
    }
    return true;
  }
};

static void checkPage(RegionSprites &r, const status_screen::Inputs &in, Page page, const char *context)
{
  checkContext = context;
  static status_screen::View view;
  status_screen::composePage(in, page, view);
  beginSurface();
  drawHeader(r.header, 0, view.header);
  beginSurface();
  drawStrip(r.strip, 0, view.strip);
  beginSurface();
  drawMarker(r.marker, 0, view.page);
  beginSurface();
  switch (page)
  {
  case Page::Drive:
    drawDrive(r.body, 0, view.drive);
    break;
  case Page::Power:
    drawPower(r.body, 0, view.power, in.history);
    break;
  case Page::Link:
    drawLink(r.body, 0, view.link);
    break;
  }
}

static void checkAllPages(RegionSprites &r, const status_screen::Inputs &in, const char *context)
{
  for (Page p : {Page::Drive, Page::Power, Page::Link})
    checkPage(r, in, p, context);
}

// A string of @p n copies of @p c (the mono fonts' glyphs are all as wide).
static std::string repeat(char c, int n)
{
  return std::string((size_t)n, c);
}

// The font metrics screen_draw.h lays out by: mono20's and mono24's cell
// heights, and the rows of mono20's cell that hold ink over every glyph
// (the start-up log's spacing rests on them), measured by drawing each one.
static void checkFontMetrics()
{
  checkContext = "font metrics";
  LGFX_Sprite cell;
  cell.setColorDepth(16);
  useFont(cell, mono20);
  if (cell.fontHeight() != MONO20_CELL)
    fail("mono20's cell is %d px, screen_draw.h says %d", (int)cell.fontHeight(), MONO20_CELL);
  useFont(cell, mono24);
  if (cell.fontHeight() != MONO24_CELL)
    fail("mono24's cell is %d px, screen_draw.h says %d", (int)cell.fontHeight(), MONO24_CELL);
  if (!cell.createSprite(40, MONO20_CELL))
  {
    fail("no memory for the glyph sprite");
    return;
  }
  useFont(cell, mono20);
  cell.setTextDatum(lgfx::top_left);
  int top = MONO20_CELL, bottom = 0; // bottom: one past the last row with ink
  std::vector<std::string> glyphs;
  for (char c = 0x21; c < 0x7f; c++)
    glyphs.push_back(std::string(1, c));
  glyphs.push_back("\xc2\xb7"); // the middle dot
  for (const std::string &glyph : glyphs)
  {
    cell.fillScreen(0);
    cell.setTextColor(0xffff, 0);
    cell.drawString(glyph.c_str(), 0, 0);
    for (int y = 0; y < MONO20_CELL; y++)
      for (int x = 0; x < cell.width(); x++)
        if (cell.readPixel(x, y) != 0)
        {
          if (y < top)
            top = y;
          if (y + 1 > bottom)
            bottom = y + 1;
        }
  }
  if (top < MONO20_INK_TOP || bottom > MONO20_INK_BOTTOM)
    fail("mono20's ink spans rows %d to %d, screen_draw.h says %d to %d", top, bottom, MONO20_INK_TOP,
         MONO20_INK_BOTTOM);
}

static int runCheck()
{
  checkFontMetrics();
  textFitHook = onText;
  RegionSprites r;
  LGFX_Sprite screen;
  screen.setColorDepth(16);
  if (!r.create() || !screen.createSprite(WIDTH, HEIGHT))
  {
    fprintf(stderr, "no memory for the sprites\n");
    return 1;
  }

  static power_history::History bench, widest;
  benchMinute(bench);
  power_history::record(widest, 0, true, {true, 65535, 65535, 65535, 65535, 65535, 65535}, 65535, 65535);

  // The header: every body mode with every gait, every gesture, stopped,
  // and the link lost, each with every handheld state and link state.
  const handheld_controller::State handhelds[] = {handheld_controller::State::None, handheld_controller::State::Idle,
                                                  handheld_controller::State::InControl};
  const uint8_t linkFlags[] = {0, protocol::TELEMETRY_SOURCE_CONFLICT, protocol::TELEMETRY_USB_IN_CONTROL,
                               protocol::TELEMETRY_BODY_STOPPED};
  // Each with the SD log's recording mark and without it.
  for (int rec = 0; rec < 2; rec++)
    for (handheld_controller::State hh : handhelds)
      for (uint8_t flags : linkFlags)
      {
        session_log::View log = rec ? LOG_STATES[1] : LOG_STATES[0];
        for (int m = 0; m < 6; m++)
          for (int g = 0; g < 6; g++)
          {
            status_screen::Inputs in = healthy();
            in.handheld = hh;
            in.telemetry.flags = flags;
            in.telemetry.bodyMode = (uint8_t)m;
            in.telemetry.gait = (uint8_t)g;
            in.log = log;
            checkPage(r, in, Page::Drive, "mode and gait");
          }
        for (int gesture = 1; gesture < 6; gesture++)
        {
          status_screen::Inputs in = healthy();
          in.handheld = hh;
          in.telemetry.flags = flags;
          in.telemetry.bodyMode = 5;
          in.telemetry.gesture = (uint8_t)gesture;
          in.log = log;
          checkPage(r, in, Page::Drive, "gesture");
        }
        status_screen::Inputs in = healthy();
        in.handheld = hh;
        in.telemetryFresh = false;
        in.log = log;
        checkAllPages(r, in, "link lost");
      }

  // The strip: every fault bit, the e-stop, each source state and the
  // simulation (more than it holds: the words that fit, whole, then "+N"),
  // and each fault alone.
  for (uint8_t flags : linkFlags)
  {
    status_screen::Inputs in = healthy();
    in.emergencyStop = true;
    in.telemetry.faults = 0xFFFF;
    in.telemetry.flags = (uint8_t)(flags | protocol::TELEMETRY_SIMULATED);
    in.telemetry.outputsOn = true;
    checkAllPages(r, in, "every fault");
  }
  for (uint16_t bit = 1; bit != 0; bit <<= 1)
  {
    status_screen::Inputs in = healthy();
    in.telemetry.faults = bit;
    checkPage(r, in, Page::Drive, "one fault");
  }
  // The e-stop, the flat battery, four supply faults and a source conflict:
  // one word too many, so the strip ends with "+1".
  {
    status_screen::Inputs in = healthy();
    in.emergencyStop = true;
    in.telemetry.faults = protection::EMERGENCY_STOP | protection::LOW_BATTERY | protection::OVERCURRENT |
                          protection::SUSTAINED_CURRENT | protection::UNDERVOLTAGE | protection::BROWNOUT;
    in.telemetry.flags = protocol::TELEMETRY_SOURCE_CONFLICT;
    checkAllPages(r, in, "hidden faults");
  }
  // The battery: the warning alone and beside the e-stop with every other
  // fault (the fault itself is among every fault bit above), and battery
  // protection off on the widest sensor line.
  for (uint16_t faults : {(uint16_t)0, (uint16_t)(0xFFFF & ~protection::LOW_BATTERY)})
  {
    status_screen::Inputs in = healthy();
    in.emergencyStop = faults != 0;
    in.telemetry.faults = faults;
    in.telemetry.flags = (uint8_t)(protocol::TELEMETRY_BATTERY_LOW | protocol::TELEMETRY_SOURCE_CONFLICT |
                                   protocol::TELEMETRY_SIMULATED);
    checkAllPages(r, in, "battery warning");
  }
  {
    status_screen::Inputs in = healthy();
    in.telemetry.sensorsAvailable = protocol::SENSOR_TOF | protocol::SENSOR_ATTITUDE;
    in.telemetry.batteryMv = 0;
    in.telemetry.tofMm = 65535;
    in.telemetry.pitchCentideg = -32768;
    in.telemetry.rollCentideg = -32768;
    checkPage(r, in, Page::Drive, "battery protection off");
  }

  // The values: voltage and current with every digit in every place (as
  // milli-units, up to the 16-bit limit), against each band, with held
  // extremes; the desired height and speed; the sensors at their widest.
  std::vector<uint16_t> values = {0, 65535, 60000, 59999};
  for (unsigned d = 0; d <= 9; d++)
  {
    values.push_back((uint16_t)(d * 1111));
    if (d * 11111 <= 65535)
      values.push_back((uint16_t)(d * 11111));
  }
  for (uint16_t v : values)
  {
    static power_history::History h;
    h = power_history::History();
    power_history::record(h, 0, true, {true, v, v, v, v, v, v}, v, v);
    status_screen::Inputs in = healthy();
    in.telemetry.voltageMv = v;
    in.telemetry.currentMa = v;
    in.voltageLow = {true, (float)v, 0, 0, true, 0};
    in.currentPeak = {true, (float)v, 0, 0, true, 0};
    in.history = &h;
    in.desired.height = (uint8_t)(v % 101);
    in.desired.speed = (uint8_t)(v % 101);
    checkPage(r, in, Page::Drive, "values");
    checkPage(r, in, Page::Power, "values");
  }
  for (uint8_t level : {0, 8, 88, 100})
  {
    status_screen::Inputs in = healthy();
    in.desired.height = level;
    in.desired.speed = level;
    in.desired.stride = StrideMode::Fixed;
    checkPage(r, in, Page::Drive, "height and speed");
  }
  for (int16_t angle : {(int16_t)-32768, (int16_t)-32767, (int16_t)32767, (int16_t)-1})
  {
    status_screen::Inputs in = healthy();
    in.telemetry.sensorsAvailable = protocol::SENSOR_BATTERY | protocol::SENSOR_TOF | protocol::SENSOR_ATTITUDE;
    in.telemetry.batteryMv = 65535;
    in.telemetry.tofMm = 65535;
    in.telemetry.pitchCentideg = angle;
    in.telemetry.rollCentideg = angle;
    in.telemetry.flags = protocol::TELEMETRY_SIMULATED;
    checkPage(r, in, Page::Drive, "sensors");
  }
  {
    status_screen::Inputs in = healthy();
    in.history = &bench;
    checkPage(r, in, Page::Power, "bench minute");
    in.history = &widest;
    checkPage(r, in, Page::Power, "widest history");
    in.history = nullptr;
    checkPage(r, in, Page::Power, "no history");
  }

  // The link page: every rate at its limit, the oldest telemetry, each
  // source state, the longest network name and password, and network texts
  // longer than a field holds (cut at status_screen::TEXT_CHARS).
  // Each with every SD log state, its longest texts among them, beside the
  // oldest telemetry's age.
  std::string longText = repeat('W', status_screen::TEXT_CHARS + 4);
  for (const session_log::View &log : LOG_STATES)
    for (uint8_t flags : linkFlags)
      for (handheld_controller::State hh : handhelds)
      {
        status_screen::Inputs in = healthy();
        in.handheld = hh;
        in.rates = {true, 65535, 65535, true, 65535, 65535};
        in.telemetryAgeMs = UINT32_MAX;
        in.telemetry.flags = flags;
        in.network = "spooder-drive-ffff";
        in.password = "wwwwwwwwww";
        in.log = log;
        checkPage(r, in, Page::Link, "link page");
        in.network = longText.c_str();
        in.password = longText.c_str();
        checkPage(r, in, Page::Link, "link page, longest field texts");
      }

  // The start-up log: every line at status_screen::LINE_CHARS, on the
  // whole screen. Its lines' cells overlap by design and their ink does not
  // (static_assert in screen_draw.h), so each line is a surface of its own.
  checkContext = "start-up log";
  screen.fillScreen(0);
  for (int i = 0; i < LOG_LINES; i++)
  {
    status_screen::Line l = {};
    snprintf(l.text, sizeof(l.text), "%s", repeat('W', status_screen::LINE_CHARS).c_str());
    beginSurface();
    drawLogLine(screen, i, l);
  }

  // The setup screen: the longest network name the bridge makes, every link
  // state, e-stop and body mode, lines at status_screen::SETUP_LINE_CHARS,
  // and every SD log state with its longest texts.
  checkContext = "setup screen";
  std::string longSetup = repeat('W', status_screen::SETUP_LINE_CHARS + 4);
  for (const session_log::View &log : LOG_STATES)
    for (int variant = 0; variant < 2; variant++)
      for (uint8_t flags : linkFlags)
        for (int m = 0; m < 6; m++)
          for (int fresh = 0; fresh < 2; fresh++)
          {
            status_screen::SetupInputs in = {};
            in.ssid = variant ? longSetup.c_str() : "spooder-ffff";
            in.password = variant ? longSetup.c_str() : "wwwwwwwwww";
            in.address = variant ? longSetup.c_str() : "192.168.4.1";
            in.portalConnected = m % 2 == 0;
            in.telemetryFresh = fresh != 0;
            in.telemetry.flags = flags;
            in.telemetry.bodyMode = (uint8_t)m;
            in.telemetry.faults = m % 2 ? protection::EMERGENCY_STOP : 0;
            in.log = log;
            status_screen::Line lines[status_screen::LINE_COUNT];
            status_screen::composeSetup(in, lines);
            beginSurface();
            for (int i = 0; i < status_screen::LINE_COUNT; i++)
              drawSetupLine(screen, i, lines[i]);
          }
  // Its QR code, for the longest join code: the longest network name (WiFi
  // drive's, longer than setup mode's) and a password.
  char joinCode[access_point::JOIN_CODE_SIZE];
  access_point::joinCode("spooder-drive-ffff", "wwwwwwwwww", joinCode, sizeof(joinCode));
  QrBounds qr = drawSetupQr(screen, joinCode);
  constexpr int QR_MIN_PX = 200;
  if (qr.size < QR_MIN_PX)
    fail("the QR code with its quiet zone is %d px square, under %d px", qr.size, QR_MIN_PX);
  if (qr.x < MARGIN_X + status_screen::SETUP_TEXT_WIDTH_PX + MARGIN_X)
    fail("the QR code starts at x %d, inside the setup text (to x %d)", qr.x,
         MARGIN_X + status_screen::SETUP_TEXT_WIDTH_PX + MARGIN_X);
  if (qr.x + qr.size > WIDTH || qr.y < 0 || qr.y + qr.size > HEIGHT)
    fail("the QR code (%d, %d, %d px) leaves the screen", qr.x, qr.y, qr.size);

  textFitHook = nullptr;
  if (failures)
  {
    fprintf(stderr, "text-fit check: %d failure(s) in %d texts\n", failures, textsChecked);
    return 1;
  }
  printf("text-fit check: %d texts fit their fields; QR code %d px square with its quiet zone\n", textsChecked,
         qr.size);
  return 0;
}

int main(int argc, char **argv)
{
  if (argc < 2)
  {
    fprintf(stderr, "usage: %s <output directory> [scale] | --check\n", argv[0]);
    return 2;
  }
  loadFonts();
  if (strcmp(argv[1], "--check") == 0)
    return runCheck();

  std::string dir = argv[1];
  int scale = argc > 2 ? atoi(argv[2]) : 1;
  if (scale < 1)
    scale = 1;

  static power_history::History history;
  benchMinute(history);

  Shot shots[10];
  shots[0] = {"bridge-wifi-drive", Page::Drive, healthy()};
  shots[1] = {"bridge-power", Page::Power, healthy()};
  shots[1].in.history = &history;
  shots[1].in.telemetry.currentMa = 1840;
  // The link page before a handheld joins.
  shots[2] = {"bridge-wifi-link", Page::Link, healthy()};
  shots[2].in.handheld = handheld_controller::State::None;
  shots[2].in.telemetry.bodyMode = 3; // Sleep: no handheld, no controller
  shots[2].in.telemetry.outputsOn = false;
  shots[3] = {"bridge-fault", Page::Drive, healthy()};
  shots[3].in.telemetry.bodyMode = 3; // Sleep
  shots[3].in.telemetry.outputsOn = false;
  shots[3].in.telemetry.faults = protection::UNDERVOLTAGE | protection::BROWNOUT;
  shots[3].in.telemetry.voltageMv = 4620;
  shots[3].in.telemetry.currentMa = 30;
  shots[3].in.voltageLow.value = 4480; // the dip that browned out
  shots[4] = {"bridge-estop", Page::Power, healthy()};
  shots[4].in.history = &history;
  shots[4].in.emergencyStop = true;
  shots[4].in.telemetry.bodyMode = 3; // Sleep
  shots[4].in.telemetry.faults = protection::EMERGENCY_STOP;
  shots[4].in.telemetry.outputsOn = false;
  shots[5] = {"bridge-lost", Page::Drive, healthy()};
  shots[5].in.telemetryFresh = false;
  // The moment of a stand surge: a new high current and a deeper sag, both
  // beyond their held extremes, in the warning colour.
  shots[6] = {"bridge-surge", Page::Drive, healthy()};
  shots[6].in.telemetry.bodyMode = 1; // Stand
  shots[6].in.telemetry.currentMa = 4300;
  shots[6].in.telemetry.voltageMv = 5540;
  shots[6].in.currentPeak = {true, 4300, 0, 0, true, 0};
  shots[6].in.voltageLow = {true, 5540, 0, 0, true, 0};
  // The SD log: recording (the header's mark, and the link page's line),
  // and a full card.
  shots[7] = {"bridge-sd-recording", Page::Drive, healthy()};
  shots[7].in.log = logState(session_log::State::Recording, 13, 2516583, 0); // 2.4 MiB
  shots[8] = {"bridge-sd-recording-link", Page::Link, healthy()};
  shots[8].in.log = shots[7].in.log;
  shots[9] = {"bridge-sd-full", Page::Link, healthy()};
  shots[9].in.log = logState(session_log::State::Full, 13, 0, 0);

  LGFX_Sprite screen;
  screen.setColorDepth(16);
  LGFX_Sprite scaled;
  scaled.setColorDepth(24);
  if (!screen.createSprite(WIDTH, HEIGHT) || !scaled.createSprite(WIDTH * scale, HEIGHT * scale))
  {
    fprintf(stderr, "no memory for the sprites\n");
    return 1;
  }

  static status_screen::View view;
  // The widest sensor line and the power page's note must fit their rows,
  // which they have to themselves: fail the render otherwise.
  {
    status_screen::Inputs widest = healthy();
    widest.telemetry.sensorsAvailable = protocol::SENSOR_BATTERY | protocol::SENSOR_TOF | protocol::SENSOR_ATTITUDE;
    widest.telemetry.batteryMv = 65535;
    widest.telemetry.tofMm = 65535;
    widest.telemetry.pitchCentideg = -32768;
    widest.telemetry.rollCentideg = -32768;
    status_screen::composePage(widest, Page::Drive, view);
    useFont(screen, mono20);
    std::string sensors = view.drive.sensors.text;
    int sensorsW = screen.textWidth(sensors.c_str());
    status_screen::composePage(widest, Page::Power, view);
    int noteW = screen.textWidth(view.power.note.text);
    printf("widest sensor line \"%s\": %d px; power note \"%s\": %d px; room: %d px\n", sensors.c_str(), sensorsW,
           view.power.note.text, noteW, WIDTH - 2 * PAD);
    if (sensorsW > WIDTH - 2 * PAD || noteW > WIDTH - 2 * PAD)
    {
      fprintf(stderr, "a line does not fit the screen's width\n");
      return 1;
    }
  }
  for (const Shot &shot : shots)
  {
    status_screen::composePage(shot.in, shot.page, view);
    drawPage(screen, view, shot.in.history);
    if (!writePng(screen, scaled, scale, dir + "/" + shot.name + ".png"))
      return 1;
  }

  // The setup screen: a phone on the portal, the robot in Calibrate.
  status_screen::SetupInputs setup = {};
  setup.ssid = "spooder-3f2a";
  setup.password = "h4n8vq2tzr";
  setup.address = "192.168.4.1";
  setup.portalConnected = true;
  setup.telemetryFresh = true;
  setup.telemetry.bodyMode = 4; // Calibrate
  setup.telemetry.outputsOn = true;
  setup.telemetry.voltageMv = 6080;
  status_screen::Line lines[status_screen::LINE_COUNT];
  status_screen::composeSetup(setup, lines);
  screen.fillScreen(screen.color888(bf::INK >> 16, (bf::INK >> 8) & 0xff, bf::INK & 0xff));
  char joinCode[access_point::JOIN_CODE_SIZE];
  access_point::joinCode(setup.ssid, setup.password, joinCode, sizeof(joinCode));
  drawSetupQr(screen, joinCode);
  for (int i = 0; i < status_screen::LINE_COUNT; i++)
    drawSetupLine(screen, i, lines[i]);
  if (!writePng(screen, scaled, scale, dir + "/bridge-setup.png"))
    return 1;

  // The setup screen while the SD log records.
  setup.log = logState(session_log::State::Recording, 13, 2516583, 0);
  status_screen::composeSetup(setup, lines);
  screen.fillScreen(screen.color888(bf::INK >> 16, (bf::INK >> 8) & 0xff, bf::INK & 0xff));
  drawSetupQr(screen, joinCode);
  for (int i = 0; i < status_screen::LINE_COUNT; i++)
    drawSetupLine(screen, i, lines[i]);
  if (!writePng(screen, scaled, scale, dir + "/bridge-setup-sd.png"))
    return 1;
  return 0;
}
