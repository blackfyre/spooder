#include "display.h"

#include <stdio.h>
#include <string.h>
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lovyangfx_include.h"

#include "identity/build_identity.h"
#include "logo.h"
#include "screen_draw.h"
#include "sd_log.h"
#include "status/power_history.h"
#include "status/status_screen.h"

namespace display
{

// Waveshare ESP32-S3-Touch-LCD-3.5: ST7796, 320×480 native, on SPI2 with the
// backlight on GPIO6 (PWM, active high). Its CS is tied low and its reset is
// the TCA9554's EXIO1, pulsed by board_power before setup() runs, so the
// panel has neither pin here. MISO (GPIO2) is wired but the panel is not
// read. Pins and colour inversion as in Waveshare's example
// (08_gfx_helloworld); orientation, colours and the write clock are checked
// on the board.
constexpr int SPI_SCLK_PIN = 5;
constexpr int SPI_MOSI_PIN = 1;
constexpr int LCD_DC_PIN = 3;
constexpr int BACKLIGHT_PIN = 6;

class Panel : public lgfx::LGFX_Device
{
public:
  Panel()
  {
    {
      auto cfg = bus_.config();
      cfg.spi_host = SPI2_HOST;
      cfg.spi_mode = 0;
      cfg.freq_write = 40000000;
      cfg.pin_sclk = SPI_SCLK_PIN;
      cfg.pin_mosi = SPI_MOSI_PIN;
      cfg.pin_miso = -1; // not read
      cfg.pin_dc = LCD_DC_PIN;
      bus_.config(cfg);
      panel_.setBus(&bus_);
    }
    {
      auto cfg = panel_.config();
      cfg.pin_cs = -1;  // tied low on the board
      cfg.pin_rst = -1; // the TCA9554's EXIO1 (board_power)
      cfg.pin_busy = -1;
      cfg.panel_width = 320;
      cfg.panel_height = 480;
      cfg.offset_x = 0;
      cfg.offset_y = 0;
      cfg.readable = false;
      cfg.invert = true;
      cfg.rgb_order = false;
      cfg.bus_shared = false;
      panel_.config(cfg);
    }
    {
      auto cfg = light_.config();
      cfg.pin_bl = BACKLIGHT_PIN;
      cfg.invert = false;
      cfg.freq = 12000;
      cfg.pwm_channel = 7;
      light_.config(cfg);
      panel_.setLight(&light_);
    }
    setPanel(&panel_);
  }

private:
  lgfx::Bus_SPI bus_;
  lgfx::Panel_ST7796 panel_;
  lgfx::Light_PWM light_;
};

static Panel lcd;

using namespace screen_draw;

// One region at a time is drawn into this sprite, then pushed: no flicker,
// and the fonts blend against the right ground. Without it (allocation
// failed), regions are drawn straight to the panel.
static LGFX_Sprite canvas(&lcd);
static bool haveCanvas;

enum class Phase
{
  Logo,
  BootLog,
  Status,
};
static Phase phase = Phase::Logo;
static uint32_t phaseSinceMs;
static bool logoHeld;

// The boot path's lines (eight in WiFi drive) and up to one per failed
// board bring-up step (board_power), LOG_LINE_HEIGHT apart: 14 lines fill
// the 320 px panel.
constexpr int BOOT_LINES = LOG_LINES;
static status_screen::Line bootLines[BOOT_LINES];
static int bootLineCount;

static status_screen::Line shown[status_screen::LINE_COUNT]; // setup mode
static bool firstDraw = true;
static uint32_t lastDrawMs;

static uint32_t rgb(uint32_t c)
{
  return lcd.color888(c >> 16, (c >> 8) & 0xff, c & 0xff);
}

// The logo's drawn area, centred, at the largest whole scale that keeps it
// within 90 % of the panel's width and height (5x on the 480x320 panel: the
// 51x56 px drawing becomes 255x280 px). The bitmap is the original robot's,
// with no larger source, so it is scaled here rather than regenerated.
static void drawLogo()
{
  int minX = logo::WIDTH, maxX = -1, minY = logo::HEIGHT, maxY = -1;
  for (int y = 0; y < logo::HEIGHT; y++)
    for (int x = 0; x < logo::WIDTH; x++)
      if (logo::pixel(x, y))
      {
        if (x < minX)
          minX = x;
        if (x > maxX)
          maxX = x;
        if (y < minY)
          minY = y;
        if (y > maxY)
          maxY = y;
      }
  lcd.fillScreen(TFT_BLACK);
  if (maxX < 0)
    return;
  int w = maxX - minX + 1, h = maxY - minY + 1;
  int scale = lcd.width() * 9 / 10 / w;
  if (lcd.height() * 9 / 10 / h < scale)
    scale = lcd.height() * 9 / 10 / h;
  if (scale < 1)
    scale = 1;
  int ox = (lcd.width() - w * scale) / 2;
  int oy = (lcd.height() - h * scale) / 2;
  lcd.startWrite();
  for (int y = minY; y <= maxY; y++)
    for (int x = minX; x <= maxX; x++)
      if (logo::pixel(x, y))
        lcd.fillRect(ox + (x - minX) * scale, oy + (y - minY) * scale, scale, scale, TFT_WHITE);
  lcd.endWrite();
}

static void drawBootLog()
{
  lcd.fillScreen(rgb(bf::INK));
  for (int i = 0; i < bootLineCount; i++)
    drawLogLine(lcd, i, bootLines[i]);
}

// Once per boot (setup mode may show its start-up log before the setup screen).
static void initPanel()
{
  static bool started;
  if (started)
    return;
  started = true;
  lcd.init();
  lcd.setRotation(1); // landscape, 480×320 (which way up is checked on the board)
  lcd.setBrightness(160);
  lcd.setFont(&fonts::Font2);
  lcd.setTextWrap(false);
}

// The region sprite holds the largest region (the body: 480x200 at 16 bits,
// 192000 bytes). Internal RAM while it fits with INTERNAL_RESERVE left for
// WiFi, which starts later; otherwise PSRAM; otherwise none (regions are
// drawn straight to the panel). Called before WiFi starts.
constexpr size_t CANVAS_BYTES = (size_t)WIDTH * BODY.h * 2;
constexpr size_t INTERNAL_RESERVE = 128 * 1024;

static void createCanvas()
{
  canvas.setColorDepth(16);
  const char *where = "internal RAM";
  size_t internalFree = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  size_t largestDma = heap_caps_get_largest_free_block(MALLOC_CAP_DMA);
  haveCanvas = false;
  if (internalFree >= CANVAS_BYTES + INTERNAL_RESERVE && largestDma >= CANVAS_BYTES)
  {
    canvas.setPsram(false);
    haveCanvas = canvas.createSprite(WIDTH, BODY.h) != nullptr;
  }
  if (!haveCanvas)
  {
    where = "PSRAM";
    canvas.setPsram(true);
    haveCanvas = canvas.createSprite(WIDTH, BODY.h) != nullptr;
  }
  if (haveCanvas)
    printf("display: region sprite in %s (%u bytes; internal RAM free %u)\n", where, (unsigned)CANVAS_BYTES,
           (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
  else
    printf("display: no memory for the region sprite; drawing straight to the panel\n");
}

void setup(const char *buildId)
{
  initPanel();
  loadFonts();
  createCanvas();
  drawLogo();
  phase = Phase::Logo;
  phaseSinceMs = millis();
  bootBuildMessage(buildId);
  bootMessage("Boot");
}

void bootBuildMessage(const char *buildId)
{
  static const char BUILD_PREFIX[] = "Build ";
  constexpr int PREFIX_CHARS = sizeof(BUILD_PREFIX) - 1;
  char build[status_screen::LINE_CHARS + 1];
  memcpy(build, BUILD_PREFIX, PREFIX_CHARS);
  build_identity::fit(build + PREFIX_CHARS, status_screen::LINE_CHARS - PREFIX_CHARS, buildId);
  bootMessage(build);
}

void bootMessage(const char *text, bool ok)
{
  if (bootLineCount >= BOOT_LINES)
    return;
  status_screen::Line &l = bootLines[bootLineCount++];
  snprintf(l.text, sizeof(l.text), "%s", text);
  l.tone = ok ? status_screen::Tone::Normal : status_screen::Tone::Bad;
}

// Advances the start-up sequence; returns true once the status screen is due.
static bool startupDone(uint32_t nowMs, bool emergencyStop)
{
  if (phase != Phase::Status && emergencyStop)
  {
    phase = Phase::Status; // never hide an emergency stop behind the logo
    return true;
  }
  if (phase == Phase::Logo && nowMs - phaseSinceMs >= LOGO_MS && !logoHeld)
  {
    phase = Phase::BootLog;
    phaseSinceMs = nowMs;
    drawBootLog();
  }
  else if (phase == Phase::BootLog && nowMs - phaseSinceMs >= BOOT_LOG_MS)
  {
    phase = Phase::Status;
  }
  return phase == Phase::Status;
}

// The surface to draw region @p r on (screen_draw fills its ground).
static lgfx::LovyanGFX &begin(const Region &r)
{
  if (haveCanvas)
    return canvas;
  lcd.setClipRect(0, r.y, WIDTH, r.h);
  return lcd;
}

static void end(const Region &r)
{
  if (haveCanvas) // the region's rows are the sprite's first ones
    lcd.pushImage(0, r.y, WIDTH, r.h, (const lgfx::swap565_t *)canvas.getBuffer());
  else
    lcd.clearClipRect();
}

// The y offset of a region's own coordinates on the drawing surface.
static int top(const Region &r)
{
  return haveCanvas ? 0 : r.y;
}

// Draws one region through the sprite (or straight to the panel).
template <typename Draw> static void drawRegion(const Region &r, Draw draw)
{
  draw(begin(r));
  end(r);
}

// --- what changed --------------------------------------------------------------

static bool same(const status_screen::Text &a, const status_screen::Text &b)
{
  return a.tone == b.tone && strcmp(a.text, b.text) == 0;
}

static bool same(const status_screen::SensorLine &a, const status_screen::SensorLine &b)
{
  return a.tone == b.tone && strcmp(a.text, b.text) == 0;
}

static bool same(const status_screen::Bar &a, const status_screen::Bar &b)
{
  return a.present == b.present && (!a.present || (int)(a.fraction * 1000) == (int)(b.fraction * 1000)) &&
         a.held == b.held && (!a.held || (int)(a.heldFraction * 1000) == (int)(b.heldFraction * 1000));
}

static bool same(const status_screen::Header &a, const status_screen::Header &b)
{
  return same(a.mode, b.mode) && same(a.gamepad, b.gamepad) && same(a.link, b.link) && a.recording == b.recording;
}

static bool same(const status_screen::Strip &a, const status_screen::Strip &b)
{
  return a.tone == b.tone && strcmp(a.lines[0], b.lines[0]) == 0 && strcmp(a.lines[1], b.lines[1]) == 0;
}

static bool same(const status_screen::DriveBody &a, const status_screen::DriveBody &b)
{
  return same(a.voltage, b.voltage) && same(a.current, b.current) && same(a.voltageBar, b.voltageBar) &&
         same(a.currentBar, b.currentBar) && same(a.height, b.height) && same(a.speed, b.speed) &&
         same(a.heightBar, b.heightBar) && same(a.speedBar, b.speedBar) && same(a.modes, b.modes) &&
         same(a.output, b.output) && same(a.sensors, b.sensors);
}

static bool same(const status_screen::LinkBody &a, const status_screen::LinkBody &b)
{
  return same(a.robot, b.robot) && same(a.bridge, b.bridge) && same(a.age, b.age) && same(a.source, b.source) &&
         same(a.network, b.network) && same(a.password, b.password) && same(a.handheld, b.handheld) &&
         same(a.log, b.log);
}

static power_history::History history;
static status_screen::RateMeter rates;
static peak_hold::Hold currentPeak, voltageLow;
static status_screen::View shownView;
static uint32_t historyMarkShown; // count + next: changes with every sample

void update(uint32_t nowMs, page_button::Page page, const gamepad_mapping::Desired &desired,
            const robot_link::Status &linkStatus, const Drive &drive)
{
  // The history and rates run whatever is shown. The history and the held
  // extremes take every frame's window extremes since the previous pass
  // (linkStatus' takes), with the newest frame's for an empty take.
  const protocol::Telemetry &t = linkStatus.telemetry;
  power_history::record(history, nowMs, linkStatus.telemetryFresh, linkStatus.historyTake, t.windowMinVoltageMv,
                        t.windowMaxCurrentMa);
  status_screen::updateRates(rates, nowMs, linkStatus.telemetryFresh, t, linkStatus.validFrames,
                             linkStatus.discardedFrames);
  peak_hold::updateCurrent(currentPeak, nowMs, linkStatus.telemetryFresh, linkStatus.peakTake, t.windowMaxCurrentMa);
  peak_hold::updateVoltage(voltageLow, nowMs, linkStatus.telemetryFresh, linkStatus.peakTake, t.windowMinVoltageMv);

  if (!startupDone(nowMs, linkStatus.emergencyStop))
    return;
  if (!firstDraw && nowMs - lastDrawMs < REFRESH_MS)
    return;
  lastDrawMs = nowMs;

  status_screen::Inputs in = {};
  in.emergencyStop = linkStatus.emergencyStop;
  in.desired = desired;
  in.telemetryFresh = linkStatus.telemetryFresh;
  in.telemetry = linkStatus.telemetry;
  in.telemetryAgeMs = linkStatus.telemetryAgeMs;
  in.rates = rates.rates;
  in.history = &history;
  in.currentPeak = currentPeak;
  in.voltageLow = voltageLow;
  in.supplyLimits = linkStatus.supplyLimits;
  in.handheld = drive.handheld;
  in.network = drive.network;
  in.password = drive.password;
  in.log = sd_log::view();
  static status_screen::View view; // too large for the screen task's stack
  status_screen::composePage(in, page, view);

  bool pageChanged = firstDraw || view.page != shownView.page;
  if (firstDraw)
    lcd.fillScreen(lcd.color888(bf::INK >> 16, (bf::INK >> 8) & 0xff, bf::INK & 0xff));
  if (pageChanged || !same(view.header, shownView.header))
    drawRegion(HEADER, [&](lgfx::LovyanGFX &g) { drawHeader(g, top(HEADER), view.header); });
  if (pageChanged || !same(view.strip, shownView.strip))
    drawRegion(STRIP, [&](lgfx::LovyanGFX &g) { drawStrip(g, top(STRIP), view.strip); });
  if (pageChanged)
    drawRegion(MARKER, [&](lgfx::LovyanGFX &g) { drawMarker(g, top(MARKER), view.page); });
  switch (view.page)
  {
  case page_button::Page::Drive:
    if (pageChanged || !same(view.drive, shownView.drive))
      drawRegion(BODY, [&](lgfx::LovyanGFX &g) { drawDrive(g, top(BODY), view.drive); });
    break;
  case page_button::Page::Power:
    // The traces move with every new sample.
    if (pageChanged || (uint32_t)history.count + (uint32_t)history.next != historyMarkShown ||
        !same(view.power.voltage, shownView.power.voltage) || !same(view.power.current, shownView.power.current))
      drawRegion(BODY, [&](lgfx::LovyanGFX &g) { drawPower(g, top(BODY), view.power, &history); });
    historyMarkShown = (uint32_t)history.count + (uint32_t)history.next;
    break;
  case page_button::Page::Link:
    if (pageChanged || !same(view.link, shownView.link))
      drawRegion(BODY, [&](lgfx::LovyanGFX &g) { drawLink(g, top(BODY), view.link); });
    break;
  }
  shownView = view;
  firstDraw = false;
}

bool statusShown()
{
  return phase == Phase::Status;
}

bool showingLogo()
{
  return phase == Phase::Logo;
}

void holdLogo(bool hold)
{
  logoHeld = hold;
}

// --- setup mode ---------------------------------------------------------------

// The setup screen's drawing is screen_draw's (drawSetupQr, drawSetupLine),
// shared with the host screenshot tool.

void setupShowStartupLog()
{
  initPanel();
  loadFonts();
  drawBootLog();
  vTaskDelay(pdMS_TO_TICKS(BOOT_LOG_MS));
}

void setupStart(const char *joinCode)
{
  initPanel();
  loadFonts();
  lcd.fillScreen(rgb(bf::INK));
  drawSetupQr(lcd, joinCode);
  phase = Phase::Status;
  firstDraw = true;
}

void setupUpdate(uint32_t nowMs, const char *ssid, const char *password, bool portalConnected,
                 const robot_link::Status &linkStatus)
{
  if (!firstDraw && nowMs - lastDrawMs < REFRESH_MS)
    return;
  lastDrawMs = nowMs;

  status_screen::SetupInputs in = {};
  in.ssid = ssid;
  in.password = password;
  in.address = "192.168.4.1";
  in.portalConnected = portalConnected;
  in.telemetryFresh = linkStatus.telemetryFresh;
  in.telemetry = linkStatus.telemetry;
  in.log = sd_log::view();
  status_screen::Line lines[status_screen::LINE_COUNT];
  status_screen::composeSetup(in, lines);

  for (int i = 0; i < status_screen::LINE_COUNT; i++)
  {
    if (firstDraw || strcmp(lines[i].text, shown[i].text) != 0 || lines[i].tone != shown[i].tone)
    {
      drawSetupLine(lcd, i, lines[i]);
      shown[i] = lines[i];
    }
  }
  firstDraw = false;
}

} // namespace display
