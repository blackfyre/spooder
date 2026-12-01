#include "screen_draw.h"

#include "fonts/mono_20.h"
#include "fonts/mono_24.h"
#include "fonts/sans_28.h"
#include "fonts/sans_44.h"
#include "lgfx/utility/lgfx_qrcode.h"
// lgfx_qrcode.h defines generic macro names; drop them, as LovyanGFX does.
#undef MODE_NUMERIC
#undef MODE_ALPHANUMERIC
#undef MODE_BYTE
#undef ECC_LOW
#undef ECC_MEDIUM
#undef ECC_QUARTILE
#undef ECC_HIGH
#undef LOCK_VERSION

namespace screen_draw
{

// Text in a tone, on the dark grounds.
uint32_t toneColour(status_screen::Tone t)
{
  switch (t)
  {
  case status_screen::Tone::Good:
    return bf::OK;
  case status_screen::Tone::Warn:
    return bf::WARN;
  case status_screen::Tone::Bad:
    return bf::ACCENT_ON_DARK;
  case status_screen::Tone::Muted:
    return bf::INK_SUBTLE;
  default:
    return bf::SURFACE;
  }
}

Font mono20, mono24, sans28, sans44;
TextFitHook textFitHook = nullptr;

void useFont(lgfx::LovyanGFX &g, Font &f)
{
  if (f.loaded)
    g.setFont(&f.font);
  else
    g.setFont(&fonts::Font4); // still legible if a font failed to load
}

void loadFonts()
{
  static bool loaded; // once: setup mode may show the start-up log and then the setup screen
  if (loaded)
    return;
  loaded = true;
  mono20.load(fonts::MONO_20, sizeof(fonts::MONO_20));
  mono24.load(fonts::MONO_24, sizeof(fonts::MONO_24));
  sans28.load(fonts::SANS_28, sizeof(fonts::SANS_28));
  sans44.load(fonts::SANS_44, sizeof(fonts::SANS_44));
}

// A region's ground.
static void ground(lgfx::LovyanGFX &g, const Region &r, int y0)
{
  g.fillRect(0, y0, WIDTH, r.h, g.color888(bf::INK >> 16, (bf::INK >> 8) & 0xff, bf::INK & 0xff));
}

static uint32_t c565(lgfx::LovyanGFX &g, uint32_t rgb)
{
  return g.color888(rgb >> 16, (rgb >> 8) & 0xff, rgb & 0xff);
}

// Reports a text about to be drawn at (@p x, @p y) with @p datum in the
// current font to the text-fit check, if set.
static void reportFit(lgfx::LovyanGFX &g, const char *s, int x, int y, lgfx::textdatum_t datum, int field)
{
  if (!textFitHook)
    return;
  int w = g.textWidth(s), h = g.fontHeight();
  // The datum's low two bits: left, centre, right; the next two: top,
  // middle, bottom (the baseline datums are not used here).
  int left = x, top = y;
  if ((datum & 3) == 1)
    left = x - w / 2;
  else if ((datum & 3) == 2)
    left = x - w;
  if ((datum & 12) == 4)
    top = y - h / 2;
  else if ((datum & 12) == 8)
    top = y - h;
  textFitHook(s, left, top, w, h, field, g.height());
}

// Draws @p s in a field @p field px wide (the text-fit check's limit).
static void text(lgfx::LovyanGFX &g, Font &f, const char *s, uint32_t colour, uint32_t ground, int x, int y, int field,
                 lgfx::textdatum_t datum = lgfx::top_left)
{
  useFont(g, f);
  reportFit(g, s, x, y, datum, field);
  g.setTextDatum(datum);
  g.setTextColor(c565(g, colour), c565(g, ground));
  g.drawString(s, x, y);
}

static void bar(lgfx::LovyanGFX &g, const status_screen::Bar &b, uint32_t fill, int x, int y, int w, int h)
{
  g.fillRoundRect(x, y, w, h, h / 2, c565(g, bf::INK_RAISED));
  if (b.present && b.fraction > 0)
  {
    int fw = (int)(b.fraction * w + 0.5f);
    if (fw < h)
      fw = h; // keep the rounded end visible
    g.fillRoundRect(x, y, fw, h, h / 2, c565(g, fill));
  }
  if (b.present && b.held)
  {
    // The held extreme: a tick across the bar.
    int tx = x + (int)(b.heldFraction * (w - 2) + 0.5f);
    g.fillRect(tx, y - 2, 2, h + 4, c565(g, bf::SURFACE));
  }
}

void drawHeader(lgfx::LovyanGFX &g, int y0, const status_screen::Header &hd)
{
  ground(g, HEADER, y0);
  const int mid = y0 + HEADER.h / 2;
  // Right: the controller (the handheld) and the link, right-aligned, each
  // in a field as wide as itself; the chip's field ends before them.
  useFont(g, mono20);
  int linkW = g.textWidth(hd.link.text);
  int padW = g.textWidth(hd.gamepad.text);
  int right = WIDTH - PAD;
  if (hd.recording)
  {
    // The recording mark at the right, the texts moved left to make room.
    constexpr int R = REC_MARK_D / 2;
    const int cx = WIDTH - REC_MARK_EDGE - R;
    if (textFitHook)
      textFitHook("(recording mark)", cx - R, mid - R, REC_MARK_D, REC_MARK_D, REC_MARK_D, g.height());
    g.fillCircle(cx, mid, R, c565(g, toneColour(status_screen::Tone::Good)));
    right -= REC_MARK_ROOM;
  }
  text(g, mono20, hd.link.text, toneColour(hd.link.tone), bf::INK, right, mid, linkW, lgfx::middle_right);
  right -= linkW + 12;
  text(g, mono20, hd.gamepad.text, toneColour(hd.gamepad.tone), bf::INK, right, mid, padW, lgfx::middle_right);
  right -= padW + 12;
  // Left: the mode chip, in the larger font when it fits. The widest case
  // (INITIALISE · RIPPLE, WF CTRL, CONFLICT) fits in the larger one.
  // The chip's box holds the text's whole cell (the text's ground is the
  // chip's colour, filled over the cell), centred on the header.
  constexpr int CHIP_X = 8, CHIP_PAD = 10, CHIP_Y = 5, CHIP_H = HEADER.h - 2 * CHIP_Y;
  static_assert(HEADER.h / 2 - MONO24_CELL / 2 >= CHIP_Y &&
                    HEADER.h / 2 - MONO24_CELL / 2 + MONO24_CELL <= CHIP_Y + CHIP_H,
                "the chip holds its text's cell");
  const int chipField = right - CHIP_X - 2 * CHIP_PAD;
  Font *f = &mono24;
  useFont(g, *f);
  if (g.textWidth(hd.mode.text) > chipField)
    f = &mono20;
  useFont(g, *f);
  int chipW = g.textWidth(hd.mode.text) + 2 * CHIP_PAD;
  g.fillRoundRect(CHIP_X, y0 + CHIP_Y, chipW, CHIP_H, 6, c565(g, bf::INK_RAISED));
  text(g, *f, hd.mode.text, toneColour(hd.mode.tone), bf::INK_RAISED, CHIP_X + CHIP_PAD, mid, chipField,
       lgfx::middle_left);
}

void drawStrip(lgfx::LovyanGFX &g, int y0, const status_screen::Strip &s)
{
  ground(g, STRIP, y0);
  uint32_t fill = bf::INK_RAISED, ink = toneColour(s.tone);
  if (s.tone == status_screen::Tone::Bad)
  {
    fill = bf::ACCENT;
    ink = bf::INK;
  }
  else if (s.tone == status_screen::Tone::Warn)
  {
    fill = bf::WARN;
    ink = bf::INK;
  }
  // The text field: STRIP_LINE_CHARS characters of mono20 (12 px each).
  // The box holds each line's whole cell (the lines' ground is the box's
  // colour, filled over the cell); the two lines' cells do not overlap.
  constexpr int BOX_X = 8, BOX_Y = 1, BOX_H = STRIP.h - BOX_Y, LINE0_Y = 14, LINE1_Y = 42;
  static_assert(LINE0_Y - MONO20_CELL / 2 >= BOX_Y && LINE1_Y - MONO20_CELL / 2 + MONO20_CELL <= BOX_Y + BOX_H &&
                    LINE0_Y - MONO20_CELL / 2 + MONO20_CELL <= LINE1_Y - MONO20_CELL / 2,
                "the strip's box holds both lines");
  constexpr int TEXT_X = 18, FIELD = WIDTH - 2 * TEXT_X;
  static_assert(FIELD == status_screen::STRIP_LINE_CHARS * 12, "the strip's field holds a line");
  g.fillRoundRect(BOX_X, y0 + BOX_Y, WIDTH - 2 * BOX_X, BOX_H, 6, c565(g, fill));
  if (s.lines[1][0] == '\0')
  {
    text(g, mono20, s.lines[0], ink, fill, TEXT_X, y0 + STRIP.h / 2, FIELD, lgfx::middle_left);
  }
  else
  {
    text(g, mono20, s.lines[0], ink, fill, TEXT_X, y0 + LINE0_Y, FIELD, lgfx::middle_left);
    text(g, mono20, s.lines[1], ink, fill, TEXT_X, y0 + LINE1_Y, FIELD, lgfx::middle_left);
  }
}

void drawMarker(lgfx::LovyanGFX &g, int y0, page_button::Page page)
{
  ground(g, MARKER, y0);
  int y = y0 + MARKER.h / 2 - 2;
  for (int i = 0; i < page_button::PAGE_COUNT; i++)
  {
    int x = WIDTH / 2 + (i - 1) * 20;
    bool shown = i == (int)page;
    g.fillCircle(x, y, 4, c565(g, shown ? bf::ACCENT_ON_DARK : bf::INK_CARD_HOVER));
  }
}

void drawDrive(lgfx::LovyanGFX &g, int y0, const status_screen::DriveBody &d)
{
  ground(g, BODY, y0);
  constexpr int COL = WIDTH / 2; // second column
  constexpr int COL_W = COL - 2 * PAD;
  constexpr int BAR_W = COL - 2 * PAD - 4;
  // The small bars start after their labels' widest text (H 100, SPD 100).
  constexpr int HEIGHT_BAR_X = 100, SPEED_BAR_X = 130, GAP = 8;
  if (d.sensors.text[0])
    text(g, mono20, d.sensors.text, toneColour(d.sensors.tone), bf::INK, PAD, y0 + 0, WIDTH - 2 * PAD);
  text(g, sans44, d.voltage.text, toneColour(d.voltage.tone), bf::INK, PAD, y0 + 28, COL_W);
  text(g, sans44, d.current.text, toneColour(d.current.tone), bf::INK, COL + PAD, y0 + 28, COL_W);
  bar(g, d.voltageBar, bf::SERIES_1_DARK, PAD, y0 + 86, BAR_W, 10);
  bar(g, d.currentBar, bf::SERIES_2, COL + PAD, y0 + 86, BAR_W, 10);
  text(g, sans28, d.height.text, toneColour(d.height.tone), bf::INK, PAD, y0 + 106, HEIGHT_BAR_X - GAP);
  text(g, sans28, d.speed.text, toneColour(d.speed.tone), bf::INK, COL + PAD, y0 + 106, SPEED_BAR_X - GAP);
  bar(g, d.heightBar, bf::INK_SUBTLE, PAD + HEIGHT_BAR_X, y0 + 118, BAR_W - HEIGHT_BAR_X, 8);
  bar(g, d.speedBar, bf::INK_SUBTLE, COL + PAD + SPEED_BAR_X, y0 + 118, BAR_W - SPEED_BAR_X, 8);
  text(g, mono20, d.modes.text, toneColour(d.modes.tone), bf::INK, PAD, y0 + 160, COL_W);
  text(g, mono20, d.output.text, toneColour(d.output.tone), bf::INK, WIDTH - PAD, y0 + 160, COL_W, lgfx::top_right);
}

// Draws one trace of the power history into a well.
static void trace(lgfx::LovyanGFX &g, const power_history::History *h, bool current, uint16_t low, uint16_t high,
                  uint32_t colour, int x, int y, int w, int ht)
{
  g.fillRoundRect(x, y, w, ht, 4, c565(g, bf::INK_CODE));
  if (!h || high <= low)
    return;
  constexpr int MAX_W = WIDTH;
  static power_history::Column cols[MAX_W];
  int cw = w - 4 < MAX_W ? w - 4 : MAX_W;
  power_history::columns(*h, cw, cols);
  int inner = ht - 4;
  // A value's row, clamped to the well; higher values higher up.
  auto rowOf = [&](uint16_t v)
  {
    int r = v <= low ? 0 : (int)((long)(v - low) * (inner - 1) / (high - low));
    if (r > inner - 1)
      r = inner - 1;
    return y + 2 + (inner - 1 - r);
  };
  uint32_t c = c565(g, colour);
  for (int i = 0; i < cw; i++)
  {
    const power_history::Column &col = cols[i];
    if (!col.present)
      continue;
    uint16_t lo = current ? col.minCurrentMa : col.minVoltageMv;
    uint16_t hi = current ? col.maxCurrentMa : col.maxVoltageMv;
    int top = rowOf(hi), bottom = rowOf(lo);
    g.drawFastVLine(x + 2 + i, top, bottom - top + 1, c);
  }
}

void drawPower(lgfx::LovyanGFX &g, int y0, const status_screen::PowerBody &p, const power_history::History *h)
{
  ground(g, BODY, y0);
  constexpr int TEXT_W = 148;
  constexpr int FIELD = TEXT_W - 8;
  constexpr int WELL_X = PAD + TEXT_W;
  constexpr int WELL_W = WIDTH - PAD - WELL_X;
  constexpr int WELL_H = 72;
  text(g, sans28, p.voltage.text, toneColour(p.voltage.tone), bf::INK, PAD, y0 + 0, FIELD);
  text(g, mono20, p.minVoltage.text, toneColour(p.minVoltage.tone), bf::INK, PAD, y0 + 36, FIELD);
  trace(g, h, false, p.traceLowMv, p.traceHighMv, bf::SERIES_1_DARK, WELL_X, y0 + 0, WELL_W, WELL_H);
  text(g, sans28, p.current.text, toneColour(p.current.tone), bf::INK, PAD, y0 + 80, FIELD);
  text(g, mono20, p.maxCurrent.text, toneColour(p.maxCurrent.tone), bf::INK, PAD, y0 + 116, FIELD);
  trace(g, h, true, 0, p.traceHighMa, bf::SERIES_2, WELL_X, y0 + 80, WELL_W, WELL_H);
  text(g, mono20, p.note.text, toneColour(p.note.tone), bf::INK, WIDTH - PAD, y0 + 164, WIDTH - 2 * PAD,
       lgfx::top_right);
}

void drawLink(lgfx::LovyanGFX &g, int y0, const status_screen::LinkBody &l)
{
  ground(g, BODY, y0);
  // Seven rows in the smaller font: the decoders, the telemetry age with the
  // SD log's line right-aligned beside it, the source, and the handheld's
  // network, password and state. The age and the log share their row in two
  // fields, each wide enough for its longest text (AGE 4294967295 MS, and
  // SETUP_LINE_CHARS for the log).
  constexpr int ROWS = 7, ROW_H = 27, AGE_ROW = 2, FIELD = WIDTH - 2 * PAD;
  constexpr int HALF_GAP = 12, HALF = (FIELD - HALF_GAP) / 2;
  static_assert(status_screen::SETUP_LINE_CHARS * 12 <= HALF, "the log line fits its half of the row");
  const status_screen::Text *rows[ROWS] = {&l.robot,   &l.bridge,   &l.age,     &l.source,
                                           &l.network, &l.password, &l.handheld};
  for (int i = 0; i < ROWS; i++)
    text(g, mono20, rows[i]->text, toneColour(rows[i]->tone), bf::INK, PAD, y0 + 4 + i * ROW_H,
         i == AGE_ROW ? HALF : FIELD);
  text(g, mono20, l.log.text, toneColour(l.log.tone), bf::INK, WIDTH - PAD, y0 + 4 + AGE_ROW * ROW_H, HALF,
       lgfx::top_right);
}

void drawLogLine(lgfx::LovyanGFX &g, int i, const status_screen::Line &l)
{
  useFont(g, mono20);
  int y = MARGIN_Y + i * LOG_LINE_HEIGHT;
  reportFit(g, l.text, MARGIN_X, y, lgfx::top_left, WIDTH - 2 * MARGIN_X);
  g.setTextDatum(lgfx::top_left);
  // No ground (see LOG_LINE_HEIGHT): the glyphs' edges blend against the
  // base colour on a surface that cannot be read back, as the panel.
  g.setBaseColor(c565(g, bf::INK));
  g.setTextColor(c565(g, toneColour(l.tone)));
  g.drawString(l.text, MARGIN_X, y);
}

// The largest version whose code, with its quiet zone, fits the screen
// height, and the module buffer that version needs (lgfx_qrcode_getBufferSize).
constexpr uint8_t SETUP_QR_MAX_VERSION = (HEIGHT / SETUP_QR_MODULE_PX - 2 * SETUP_QR_QUIET_MODULES - 17) / 4;
constexpr int QR_MAX_MODULES = 17 + 4 * SETUP_QR_MAX_VERSION;
constexpr int QR_BUFFER_BYTES = (QR_MAX_MODULES * QR_MAX_MODULES + 7) / 8;
static_assert(SETUP_QR_MAX_VERSION >= SETUP_QR_VERSION, "the planned version fits");

QrBounds drawSetupQr(lgfx::LovyanGFX &g, const char *joinCode)
{
  // The smallest version from SETUP_QR_VERSION that holds the code, as
  // LovyanGFX's own qrcode() picks it, at a fixed module size, up to the
  // largest that fits the screen height.
  for (uint8_t version = SETUP_QR_VERSION; version <= SETUP_QR_MAX_VERSION; version++)
  {
    QRCode qr;
    uint8_t data[QR_BUFFER_BYTES];
    if (lgfx_qrcode_initText(&qr, data, version, 0, joinCode) != 0)
      continue;
    QrBounds b;
    b.size = (qr.size + 2 * SETUP_QR_QUIET_MODULES) * SETUP_QR_MODULE_PX;
    b.x = g.width() - b.size;
    b.y = (g.height() - b.size) / 2;
    int origin = SETUP_QR_QUIET_MODULES * SETUP_QR_MODULE_PX;
    g.startWrite();
    g.fillRect(b.x, b.y, b.size, b.size, c565(g, 0xffffff));
    uint32_t dark = c565(g, 0x000000);
    for (int my = 0; my < qr.size; my++)
      for (int mx = 0; mx < qr.size; mx++)
        if (lgfx_qrcode_getModule(&qr, mx, my))
          g.fillRect(b.x + origin + mx * SETUP_QR_MODULE_PX, b.y + origin + my * SETUP_QR_MODULE_PX, SETUP_QR_MODULE_PX,
                     SETUP_QR_MODULE_PX, dark);
    g.endWrite();
    return b;
  }
  return {g.width(), 0, 0};
}

void drawSetupLine(lgfx::LovyanGFX &g, int i, const status_screen::Line &l)
{
  int y = SETUP_MARGIN_Y + i * SETUP_LINE_HEIGHT;
  g.fillRect(0, y, g.width() - SETUP_QR_SIZE, SETUP_LINE_HEIGHT, c565(g, bf::INK));
  text(g, mono24, l.text, toneColour(l.tone), bf::INK, MARGIN_X, y + (SETUP_LINE_HEIGHT - MONO24_CELL) / 2,
       status_screen::SETUP_TEXT_WIDTH_PX);
}

} // namespace screen_draw
