#include "status_screen.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "protection/protection.h"

namespace status_screen
{

static const char *const BODY_MODES[] = {"Initialise", "Stand", "Walk", "Sleep", "Calibrate", "Perform"};

const char *faultName(uint16_t bit)
{
  switch (bit)
  {
  case protection::OVERCURRENT:
    return "overcurrent";
  case protection::SUSTAINED_CURRENT:
    return "overload";
  case protection::UNDERVOLTAGE:
    return "low V";
  case protection::BROWNOUT:
    return "brown-out";
  case protection::OVERVOLTAGE:
    return "high V";
  case protection::EMERGENCY_STOP:
    return "e-stop";
  case protection::SIMULATION_SUPPLY:
    return "sim supply";
  case protection::LOW_BATTERY:
    return "flat batt";
  default:
    return nullptr;
  }
}

static void set(Line &l, Tone tone, const char *text)
{
  snprintf(l.text, sizeof(l.text), "%s", text);
  l.tone = tone;
}

static const char *name(const char *const *names, int count, int i)
{
  return i >= 0 && i < count ? names[i] : "?";
}

// Centidegrees as degrees with one decimal, keeping the sign of -0.x.
static int formatTenths(char *buf, int size, int16_t centideg)
{
  int v = centideg < 0 ? -(int)centideg : centideg;
  return snprintf(buf, size, "%s%d.%d", centideg < 0 ? "-" : "", v / 100, v % 100 / 10);
}

static const char *const BODY_MODE_LABELS[] = {"INITIALISE", "STAND", "WALK", "SLEEP", "CALIBRATE", "PERFORM"};
static const char *const GESTURE_LABELS[] = {"NONE", "SAY HI", "WIGGLE", "DANCE", "ATTACK", "BALL"};
static const char *const GAIT_LABELS[] = {"TRI", "WAVE", "RIPPLE", "BI", "QUAD", "HOP"};
// The middle dot, in UTF-8: the screen's fonts carry it.
#define DOT "\xc2\xb7"

// The battery's words on the status strip: the low-battery fault, and the
// warning while the fault is not latched.
static const char BATTERY_FLAT[] = "BATTERY FLAT - UNPLUG";
static const char BATTERY_LOW[] = "LOW BATT - CHARGE";

// A fault's name on the status strip.
static const char *stripName(uint16_t bit)
{
  switch (bit)
  {
  case protection::OVERCURRENT:
    return "OVERCURRENT";
  case protection::SUSTAINED_CURRENT:
    return "OVERLOAD";
  case protection::UNDERVOLTAGE:
    return "LOW V";
  case protection::BROWNOUT:
    return "BROWN-OUT";
  case protection::OVERVOLTAGE:
    return "HIGH V";
  case protection::EMERGENCY_STOP:
    return "E-STOP";
  case protection::SIMULATION_SUPPLY:
    return "SIM SUPPLY";
  case protection::LOW_BATTERY:
    return BATTERY_FLAT;
  default:
    return nullptr;
  }
}

static void text(Text &t, Tone tone, const char *fmt, ...) __attribute__((format(printf, 3, 4)));
static void text(Text &t, Tone tone, const char *fmt, ...)
{
  va_list args;
  va_start(args, fmt);
  vsnprintf(t.text, sizeof(t.text), fmt, args);
  va_end(args);
  t.tone = tone;
}

// An absent value: "--" after the label.
static void none(Text &t, const char *label)
{
  text(t, Tone::Muted, "%s%s--", label, *label ? " " : "");
}

static float fraction(float value, float low, float high)
{
  float f = (value - low) / (high - low);
  return f < 0 ? 0 : (f > 1 ? 1 : f);
}

// Volts or amps with two decimals, from milli-units.
static void milli(Text &t, Tone tone, const char *prefix, uint16_t value, const char *unit)
{
  text(t, tone, "%s%u.%02u %s", prefix, value / 1000, (value % 1000) / 10, unit);
}

// A supply value's tone for its band (design D3 of handheld-observations):
// Bad at or past a fault level, Warn in the warning band, Good when ok
// (Warn when @p otherwise warns: the held-extreme warning), and
// @p otherwise without a band.
static Tone bandTone(supply_band::Band band, Tone otherwise)
{
  switch (band)
  {
  case supply_band::Band::Fault:
    return Tone::Bad;
  case supply_band::Band::Warning:
    return Tone::Warn;
  case supply_band::Band::Ok:
    return otherwise == Tone::Warn ? Tone::Warn : Tone::Good;
  default:
    return otherwise;
  }
}

// The strip's words, in priority order, before they are laid out.
struct StripWords
{
  static constexpr int MAX = 24; // the e-stop, the battery, 16 fault bits, source, SIM, NO FAULTS, "+N"
  const char *word[MAX];
  char unknown[16][8]; // "0x0100": fault bits without a name
  char hidden[12];     // "+N": how many words are left out (sized for any int)
  int count;
};

static void wordAdd(StripWords &w, const char *word)
{
  if (w.count < StripWords::MAX)
    w.word[w.count++] = word;
}

// The characters a line of @p word[0..n) takes where @p onFirst picks the
// words on the first line (bit i for word i), or the second's with @p first
// false; words are two spaces apart.
static int lineLength(const StripWords &w, uint32_t onFirst, bool first)
{
  int used = 0;
  for (int i = 0; i < w.count; i++)
    if (((onFirst >> i) & 1u) == (first ? 1u : 0u))
      used += (used ? 2 : 0) + (int)strlen(w.word[i]);
  return used;
}

// The greedy layout: each word on the current line while it fits, then on
// the next, never back. The bits of the words on the first line, or -1 if a
// word fits neither line whole.
static int64_t greedyLayout(const StripWords &w)
{
  uint32_t onFirst = 0;
  int line = 0, used = 0;
  for (int i = 0; i < w.count; i++)
  {
    int len = (int)strlen(w.word[i]);
    if (used && used + 2 + len > STRIP_LINE_CHARS && line == 0)
    {
      line = 1;
      used = 0;
    }
    int need = used ? used + 2 + len : len;
    if (need > STRIP_LINE_CHARS)
      return -1;
    used = need;
    if (line == 0)
      onFirst |= 1u << i;
  }
  return onFirst;
}

// The largest word count searched for a layout: 2^11 first-line choices.
constexpr int STRIP_SEARCH_WORDS = 12;

// True if the last word ends the strip under @p onFirst: on the second line,
// or on the first with the second empty.
static bool lastEnds(const StripWords &w, uint32_t onFirst)
{
  uint32_t all = (1u << w.count) - 1;
  return ((onFirst >> (w.count - 1)) & 1u) == 0 || onFirst == all;
}

// A layout with every word whole: the greedy one if it fits, otherwise the
// first split of the words between the two lines, each keeping their order
// and the first word on the first line, that fits. With @p lastLast, the last
// word (the "+N") must also end the strip. -1 if none does.
static int64_t wholeLayout(const StripWords &w, bool lastLast)
{
  int64_t greedy = greedyLayout(w);
  if (greedy >= 0 && (!lastLast || lastEnds(w, (uint32_t)greedy)))
    return greedy;
  if (w.count > STRIP_SEARCH_WORDS)
    return -1;
  for (uint32_t onFirst = 1; onFirst < (1u << w.count); onFirst += 2)
    if (lineLength(w, onFirst, true) <= STRIP_LINE_CHARS && lineLength(w, onFirst, false) <= STRIP_LINE_CHARS &&
        (!lastLast || lastEnds(w, onFirst)))
      return onFirst;
  return -1;
}

// Writes the words to the strip's two lines, the first line's words given by
// @p onFirst.
static void writeLayout(const StripWords &w, uint32_t onFirst, Strip &s)
{
  for (int i = 0; i < w.count; i++)
  {
    char *l = s.lines[((onFirst >> i) & 1u) ? 0 : 1];
    int used = (int)strlen(l);
    snprintf(l + used, STRIP_LINE_CHARS + 1 - used, "%s%s", used ? "  " : "", w.word[i]);
  }
}

// Lays the words out whole. When no layout holds them all, the last words
// (the lowest in priority) are left out, one at a time, and "+N" ends the
// strip with how many are, so no word is ever cut: the first words (the
// e-stop and the battery) and "+N" always fit.
static void layOut(StripWords &w, Strip &s)
{
  const int all = w.count;
  int64_t layout = wholeLayout(w, false);
  for (int hidden = 1; layout < 0 && hidden < all; hidden++)
  {
    w.count = all - hidden;
    snprintf(w.hidden, sizeof(w.hidden), "+%d", hidden);
    w.word[w.count++] = w.hidden;
    layout = wholeLayout(w, true);
  }
  if (layout >= 0)
    writeLayout(w, (uint32_t)layout, s);
}

static void composeStrip(const Inputs &in, Strip &s)
{
  StripWords w;
  w.count = 0;
  int unknowns = 0;
  bool bad = false, warn = false;
  const protocol::Telemetry &t = in.telemetry;
  if (in.emergencyStop || (in.telemetryFresh && (t.faults & protection::EMERGENCY_STOP)))
  {
    wordAdd(w, "E-STOP");
    bad = true;
  }
  if (in.telemetryFresh)
  {
    // The battery next, so its instruction is never the word cut: unplug a
    // flat pack, or charge a low one (the warning, only without the fault).
    if (t.faults & protection::LOW_BATTERY)
    {
      wordAdd(w, BATTERY_FLAT);
      bad = true;
    }
    else if (t.flags & protocol::TELEMETRY_BATTERY_LOW)
    {
      wordAdd(w, BATTERY_LOW);
      warn = true;
    }
    for (uint16_t bit = 1; bit != 0; bit <<= 1)
    {
      if (!(t.faults & bit) || bit == protection::EMERGENCY_STOP || bit == protection::LOW_BATTERY)
        continue;
      const char *n = stripName(bit);
      if (!n)
      {
        char *u = w.unknown[unknowns++];
        snprintf(u, sizeof(w.unknown[0]), "0x%04X", bit);
        n = u;
      }
      wordAdd(w, n);
      bad = true;
    }
    if (t.flags & protocol::TELEMETRY_SOURCE_CONFLICT)
    {
      wordAdd(w, "SOURCE CONFLICT");
      bad = true;
    }
    else if (t.flags & protocol::TELEMETRY_USB_IN_CONTROL)
    {
      wordAdd(w, "USB IN CONTROL");
      warn = true;
    }
    // Bench simulation: no servo moves, whatever the output reports.
    if (t.flags & protocol::TELEMETRY_SIMULATED)
    {
      wordAdd(w, "SIM");
      warn = true;
    }
  }
  else
  {
    wordAdd(w, "LINK LOST");
    bad = true;
  }
  if (!bad && !warn)
    wordAdd(w, "NO FAULTS");
  layOut(w, s);
  s.tone = bad ? Tone::Bad : (warn ? Tone::Warn : Tone::Good);
}

static void composeHeader(const Inputs &in, Header &h)
{
  const protocol::Telemetry &t = in.telemetry;
  if (!in.telemetryFresh)
    none(h.mode, "");
  else if (t.flags & protocol::TELEMETRY_BODY_STOPPED)
    text(h.mode, Tone::Normal, "STOPPED"); // the mode and gait are the last ones: hidden
  else if (t.gesture != 0)
    text(h.mode, Tone::Normal, "PERFORM " DOT " %s", name(GESTURE_LABELS, 6, t.gesture));
  else
    text(h.mode, Tone::Normal, "%s " DOT " %s", name(BODY_MODE_LABELS, 6, t.bodyMode), name(GAIT_LABELS, 6, t.gait));

  switch (in.handheld)
  {
  case handheld_controller::State::InControl:
    text(h.gamepad, Tone::Good, "WF CTRL");
    break;
  case handheld_controller::State::Idle:
    text(h.gamepad, Tone::Warn, "WF IDLE");
    break;
  default:
    text(h.gamepad, Tone::Warn, "WF NONE");
    break;
  }

  if (!in.telemetryFresh)
    text(h.link, Tone::Bad, "LOST");
  else if (t.flags & protocol::TELEMETRY_SOURCE_CONFLICT)
    text(h.link, Tone::Bad, "CONFLICT");
  else if (t.flags & protocol::TELEMETRY_USB_IN_CONTROL)
    text(h.link, Tone::Warn, "USB");
  else
    text(h.link, Tone::Good, "LINK");

  h.recording = in.log.state == session_log::State::Recording;
}

static void composeDrive(const Inputs &in, DriveBody &d)
{
  const gamepad_mapping::Desired &want = in.desired;
  text(d.height, Tone::Normal, "H %u", want.height);
  d.heightBar = {true, fraction(want.height, 0, 100), false, 0.0f};
  text(d.speed, Tone::Normal, "SPD %u", want.speed);
  d.speedBar = {true, fraction(want.speed, 0, 100), false, 0.0f};
  // Command frames carry no stick mode: the stride mode alone.
  text(d.modes, Tone::Muted, "%s", want.stride == StrideMode::Fixed ? "FIXED" : "DYNAMIC");

  if (!in.telemetryFresh)
  {
    none(d.voltage, "");
    none(d.current, "");
    none(d.output, "OUT");
    return; // bars absent
  }
  const protocol::Telemetry &t = in.telemetry;
  if (!t.outputsOn)
    text(d.output, Tone::Muted, "OUT OFF");
  else if (t.flags & protocol::TELEMETRY_SIMULATED)
    text(d.output, Tone::Warn, "OUT SIM"); // the modelled output: no servo moves
  else
    text(d.output, Tone::Good, "OUT ON");
  // By band against the robot's limits, and amber in the ok band too while
  // setting a new low or high beyond the held one.
  milli(d.voltage,
        bandTone(supply_band::voltage(in.supplyLimits, t.voltageMv),
                 in.voltageLow.present && in.voltageLow.warning ? Tone::Warn : Tone::Normal),
        "", t.voltageMv, "V");
  milli(d.current,
        bandTone(supply_band::current(in.supplyLimits, t.currentMa),
                 in.currentPeak.present && in.currentPeak.warning ? Tone::Warn : Tone::Normal),
        "", t.currentMa, "A");
  d.voltageBar = {true, fraction(t.voltageMv, BAR_MIN_MV, BAR_MAX_MV), in.voltageLow.present,
                  fraction(in.voltageLow.value, BAR_MIN_MV, BAR_MAX_MV)};
  d.currentBar = {true, fraction(t.currentMa, 0, BAR_MAX_MA), in.currentPeak.present,
                  fraction(in.currentPeak.value, 0, BAR_MAX_MA)};

  // The battery first (or BATT OFF), then ToF and attitude. Compact, so the
  // widest values still fit: "BAT 65.53V TOF 65535MM P-327.6 R-327.6"
  // (SENSOR_LINE_CHARS).
  char *buf = d.sensors.text;
  constexpr int SIZE = (int)sizeof(d.sensors.text);
  int used = 0; // at most 38 of the 39 bytes, so SIZE - used stays positive
  if (t.sensorsAvailable & protocol::SENSOR_BATTERY)
    used += snprintf(buf + used, SIZE - used, "BAT %u.%02uV ", t.batteryMv / 1000, (t.batteryMv % 1000) / 10);
  else
    used += snprintf(buf + used, SIZE - used, "BATT OFF "); // no measurement: battery protection off
  if (t.sensorsAvailable & protocol::SENSOR_TOF)
    used += snprintf(buf + used, SIZE - used, "TOF %uMM ", t.tofMm);
  if (t.sensorsAvailable & protocol::SENSOR_ATTITUDE)
  {
    used += snprintf(buf + used, SIZE - used, "P");
    used += formatTenths(buf + used, SIZE - used, t.pitchCentideg);
    used += snprintf(buf + used, SIZE - used, " R");
    used += formatTenths(buf + used, SIZE - used, t.rollCentideg);
  }
  if (used > 0 && buf[used - 1] == ' ')
    buf[used - 1] = '\0'; // no trailing space after the last reading
  d.sensors.tone = Tone::Normal;
}

static void composePower(const Inputs &in, PowerBody &p)
{
  text(p.note, Tone::Muted, "100 MS EXTREMES " DOT " 60 S");
  none(p.voltage, "");
  none(p.current, "");
  none(p.minVoltage, "MIN");
  none(p.maxCurrent, "MAX");
  p.traceLowMv = BAR_MIN_MV;
  p.traceHighMv = BAR_MAX_MV;
  p.traceHighMa = TRACE_MIN_MA;
  if (!in.history)
    return;
  // The newest telemetry's point values, only while the link is up (the
  // history records the loss at its next sample); the samples are extremes.
  if (in.telemetryFresh)
  {
    const protocol::Telemetry &t = in.telemetry;
    milli(p.voltage, bandTone(supply_band::voltage(in.supplyLimits, t.voltageMv), Tone::Normal), "", t.voltageMv, "V");
    milli(p.current, bandTone(supply_band::current(in.supplyLimits, t.currentMa), Tone::Normal), "", t.currentMa, "A");
  }
  uint16_t minMv, maxMv, maxMa;
  if (!power_history::extremes(*in.history, minMv, maxMv, maxMa))
    return;
  milli(p.minVoltage, bandTone(supply_band::voltage(in.supplyLimits, minMv), Tone::Normal), "MIN ", minMv, "V");
  milli(p.maxCurrent, bandTone(supply_band::current(in.supplyLimits, maxMa), Tone::Normal), "MAX ", maxMa, "A");
  int low = minMv, high = maxMv;
  if (high - low < TRACE_MIN_SPAN_MV)
  {
    // Widen about the middle, kept within the 16-bit range.
    int mid = (low + high) / 2;
    low = mid - TRACE_MIN_SPAN_MV / 2;
    if (low < 0)
      low = 0;
    if (low > UINT16_MAX - TRACE_MIN_SPAN_MV)
      low = UINT16_MAX - TRACE_MIN_SPAN_MV;
    high = low + TRACE_MIN_SPAN_MV;
  }
  p.traceLowMv = (uint16_t)low;
  p.traceHighMv = (uint16_t)high;
  p.traceHighMa = maxMa > TRACE_MIN_MA ? maxMa : TRACE_MIN_MA;
}

static void composeLink(const Inputs &in, LinkBody &l)
{
  const Rates &r = in.rates;
  if (in.telemetryFresh && r.robotValid)
    text(l.robot, r.robotRejected ? Tone::Warn : Tone::Normal, "ROBOT %u/S REJ %u/S", r.robotAccepted, r.robotRejected);
  else
    none(l.robot, "ROBOT");
  if (r.bridgeValid)
    text(l.bridge, r.bridgeRejected ? Tone::Warn : Tone::Normal, "BRIDGE %u/S REJ %u/S", r.bridgeAccepted,
         r.bridgeRejected);
  else
    none(l.bridge, "BRIDGE");

  const protocol::Telemetry &t = in.telemetry;
  if (!in.telemetryFresh)
  {
    none(l.age, "AGE");
    none(l.source, "SOURCE");
  }
  else
  {
    text(l.age, Tone::Normal, "AGE %lu MS", (unsigned long)in.telemetryAgeMs);
    if (t.flags & protocol::TELEMETRY_SOURCE_CONFLICT)
      text(l.source, Tone::Bad, "SOURCE CONFLICT");
    else if (t.flags & protocol::TELEMETRY_USB_IN_CONTROL)
      text(l.source, Tone::Warn, "SOURCE USB");
    else
      text(l.source, Tone::Good, "SOURCE BRIDGE");
  }

  if (in.network)
    text(l.network, Tone::Normal, "NET %s", in.network);
  else
    none(l.network, "NET");
  if (in.password)
    text(l.password, Tone::Normal, "PASS %s", in.password);
  else
    none(l.password, "PASS");
  switch (in.handheld)
  {
  case handheld_controller::State::InControl:
    text(l.handheld, Tone::Good, "HANDHELD IN CONTROL");
    break;
  case handheld_controller::State::Idle:
    text(l.handheld, Tone::Warn, "HANDHELD IDLE");
    break;
  default:
    text(l.handheld, Tone::Warn, "HANDHELD NONE");
    break;
  }

  char log[SETUP_LINE_CHARS + 1];
  Tone logTone;
  logLine(in.log, log, logTone);
  text(l.log, logTone, "%s", log);
}

// The most drops the log line shows beside the session number: "SD 000013
// DROP 99" fills SETUP_LINE_CHARS; more show without it ("SD DROP 600"), up
// to LOG_DROPS_MAX ("SD DROP 999999999" fills the line: 92 days of drops at
// the design's rate).
constexpr uint32_t LOG_DROPS_SHOWN = 99;
constexpr uint32_t LOG_DROPS_MAX = 999999999;
constexpr uint32_t MIB = 1024u * 1024u;
// The largest size shown, in tenths of a MiB (a file stays under 64 MiB).
constexpr uint32_t LOG_TENTHS_SHOWN = 999;

void logLine(const session_log::View &log, char text[SETUP_LINE_CHARS + 1], Tone &tone)
{
  constexpr int SIZE = SETUP_LINE_CHARS + 1;
  // The session number as in the file's name (six digits, at most MAX_SESSION).
  unsigned session = log.session < session_log::MAX_SESSION ? log.session : session_log::MAX_SESSION;
  switch (log.state)
  {
  case session_log::State::Recording:
    if (log.drops > LOG_DROPS_SHOWN)
    {
      snprintf(text, SIZE, "SD DROP %u", (unsigned)(log.drops < LOG_DROPS_MAX ? log.drops : LOG_DROPS_MAX));
      tone = Tone::Warn;
    }
    else if (log.drops > 0)
    {
      // drops is 1 to 99 here; the modulo bounds it for the compiler's
      // truncation check.
      snprintf(text, SIZE, "SD %06u DROP %u", session, (unsigned)(log.drops % (LOG_DROPS_SHOWN + 1)));
      tone = Tone::Warn;
    }
    else
    {
      // MiB with one decimal, cut: at most 63.9M for a file under 64 MiB.
      uint64_t tenths64 = (uint64_t)log.fileBytes * 10u / MIB;
      unsigned tenths = tenths64 < LOG_TENTHS_SHOWN ? (unsigned)tenths64 : LOG_TENTHS_SHOWN;
      snprintf(text, SIZE, "SD %06u %u.%uM", session, tenths / 10 % 100, tenths % 10);
      tone = Tone::Good;
    }
    return;
  case session_log::State::Full:
    snprintf(text, SIZE, "SD FULL");
    tone = Tone::Warn;
    return;
  case session_log::State::CardError:
    snprintf(text, SIZE, "SD ERROR");
    tone = Tone::Warn;
    return;
  case session_log::State::NamesUsedUp:
    snprintf(text, SIZE, "SD NAMES USED");
    tone = Tone::Warn;
    return;
  case session_log::State::NoCard:
    snprintf(text, SIZE, "SD NONE");
    tone = Tone::Muted;
    return;
  }
  // Not a State (every one is named above): shown as an error, never as no
  // card.
  snprintf(text, SIZE, "SD ERROR");
  tone = Tone::Warn;
}

void composePage(const Inputs &in, page_button::Page page, View &out)
{
  out = View();
  out.page = page;
  composeHeader(in, out.header);
  composeStrip(in, out.strip);
  switch (page)
  {
  case page_button::Page::Drive:
    composeDrive(in, out.drive);
    break;
  case page_button::Page::Power:
    composePower(in, out.power);
    break;
  case page_button::Page::Link:
    composeLink(in, out.link);
    break;
  }
}

void updateRates(RateMeter &m, uint32_t nowMs, bool telemetryFresh, const protocol::Telemetry &t,
                 uint32_t bridgeAccepted, uint32_t bridgeRejected)
{
  if (m.started)
  {
    uint32_t elapsed = nowMs - m.atMs;
    if (elapsed < RATE_PERIOD_MS)
      return;
    m.rates.bridgeValid = true;
    m.rates.bridgeAccepted = (uint16_t)((bridgeAccepted - m.bridgeAccepted) * 1000u / elapsed);
    m.rates.bridgeRejected = (uint16_t)((bridgeRejected - m.bridgeRejected) * 1000u / elapsed);
    // The robot's counters are 16-bit and wrap.
    m.rates.robotValid = telemetryFresh && m.robotKnown;
    if (m.rates.robotValid)
    {
      m.rates.robotAccepted = (uint16_t)((uint16_t)(t.validFrames - m.robotAccepted) * 1000u / elapsed);
      m.rates.robotRejected = (uint16_t)((uint16_t)(t.discardedFrames - m.robotRejected) * 1000u / elapsed);
    }
  }
  m.started = true;
  m.atMs = nowMs;
  m.bridgeAccepted = bridgeAccepted;
  m.bridgeRejected = bridgeRejected;
  m.robotKnown = telemetryFresh;
  m.robotAccepted = t.validFrames;
  m.robotRejected = t.discardedFrames;
}

// Like set(), but cut to SETUP_LINE_CHARS.
static void setShort(Line &l, Tone tone, const char *text)
{
  snprintf(l.text, sizeof(l.text), "%.*s", SETUP_LINE_CHARS, text ? text : "");
  l.tone = tone;
}

void composeSetup(const SetupInputs &in, Line out[LINE_COUNT])
{
  for (int i = 0; i < LINE_COUNT; i++)
    set(out[i], Tone::Normal, "");

  setShort(out[0], Tone::Warn, "SETUP MODE");
  setShort(out[1], Tone::Normal, in.ssid);
  setShort(out[2], Tone::Normal, in.password);
  setShort(out[3], Tone::Normal, in.address);
  setShort(out[4], in.portalConnected ? Tone::Good : Tone::Warn, in.portalConnected ? "Portal: yes" : "Portal: no");

  if (!in.telemetryFresh)
    setShort(out[5], Tone::Bad, "Link: LOST");
  else if (in.telemetry.flags & protocol::TELEMETRY_SOURCE_CONFLICT)
    setShort(out[5], Tone::Bad, "Link: CONFLICT");
  else if (in.telemetry.flags & protocol::TELEMETRY_USB_IN_CONTROL)
    setShort(out[5], Tone::Warn, "Link: USB");
  else
    setShort(out[5], Tone::Good, "Link: ok");

  // The bridge has no stop of its own (its frames carry none in setup mode):
  // the line shows the robot's latched emergency-stop fault, unknown while
  // the link is down.
  if (!in.telemetryFresh)
    setShort(out[6], Tone::Muted, "E-stop: --");
  else if (in.telemetry.faults & protection::EMERGENCY_STOP)
    setShort(out[6], Tone::Bad, "E-STOP");
  else
    setShort(out[6], Tone::Normal, "E-stop: off");

  // The body mode, or Stopped while the body is not running, red while any
  // fault is latched; nothing while the link is down, as on the normal screen.
  if (in.telemetryFresh)
    setShort(out[7], in.telemetry.faults ? Tone::Bad : Tone::Normal,
             (in.telemetry.flags & protocol::TELEMETRY_BODY_STOPPED) ? "Stopped"
                                                                     : name(BODY_MODES, 6, in.telemetry.bodyMode));

  // The SD log's line, as on the link page.
  char log[SETUP_LINE_CHARS + 1];
  Tone logTone;
  logLine(in.log, log, logTone);
  setShort(out[8], logTone, log);
}

} // namespace status_screen
