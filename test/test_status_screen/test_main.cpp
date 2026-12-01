#include <unity.h>
#include <initializer_list>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "status/status_screen.h"
#include "status/window_extremes.h"
#include "protection/protection.h"

using namespace status_screen;
using page_button::Page;

static Line out[LINE_COUNT];
static View view;

static Inputs healthy()
{
  Inputs in = {};
  in.desired.height = 40;
  in.desired.speed = 44;
  in.desired.stride = StrideMode::Dynamic;
  in.telemetryFresh = true;
  in.telemetryAgeMs = 40;
  in.telemetry.bodyMode = 2;
  in.telemetry.gait = 1;
  in.telemetry.outputsOn = true;
  in.telemetry.voltageMv = 6020;
  in.telemetry.currentMa = 1234;
  return in;
}

// One history call with one frame's window extremes taken, that frame being
// the newest.
static void recordFrame(power_history::History &h, uint32_t nowMs, uint16_t mv, uint16_t ma)
{
  power_history::record(h, nowMs, true, {true, mv, ma, mv, ma, mv, ma}, mv, ma);
}

static bool stripHas(const char *word)
{
  for (const auto &l : view.strip.lines)
    if (strstr(l, word))
      return true;
  return false;
}

static void assertStripFits()
{
  for (const auto &l : view.strip.lines)
    TEST_ASSERT_TRUE_MESSAGE(strlen(l) <= (size_t)STRIP_LINE_CHARS, l);
}

// The most words a strip of two lines can show.
constexpr int StripWordsMax = 2 * (STRIP_LINE_CHARS + 2) / 3;

// The strip's words in reading order (the first line, then the second),
// returning how many.
static int stripWords(char out[][STRIP_LINE_CHARS + 1])
{
  int n = 0;
  for (const auto &l : view.strip.lines)
    for (const char *at = l; *at;)
    {
      const char *end = strstr(at, "  ");
      size_t len = end ? (size_t)(end - at) : strlen(at);
      snprintf(out[n++], STRIP_LINE_CHARS + 1, "%.*s", (int)len, at);
      if (!end)
        break;
      at = end + 2;
    }
  return n;
}

void setUp() {}
void tearDown() {}

// --- header and status strip, on every page ---------------------------------------

void test_healthy_header_and_strip()
{
  composePage(healthy(), Page::Drive, view);
  TEST_ASSERT_EQUAL_STRING("WALK \xc2\xb7 WAVE", view.header.mode.text);
  TEST_ASSERT_EQUAL_STRING("OUT ON", view.drive.output.text);
  TEST_ASSERT_TRUE(view.drive.output.tone == Tone::Good);
  TEST_ASSERT_EQUAL_STRING("WF NONE", view.header.gamepad.text);
  TEST_ASSERT_EQUAL_STRING("LINK", view.header.link.text);
  TEST_ASSERT_TRUE(view.header.link.tone == Tone::Good);
  TEST_ASSERT_EQUAL_STRING("NO FAULTS", view.strip.lines[0]);
  TEST_ASSERT_TRUE(view.strip.tone == Tone::Good);
}

void test_playing_gesture_replaces_the_gait()
{
  Inputs in = healthy();
  in.telemetry.bodyMode = 5;
  in.telemetry.gesture = protocol::GESTURE_SAY_HI;
  composePage(in, Page::Drive, view);
  TEST_ASSERT_EQUAL_STRING("PERFORM \xc2\xb7 SAY HI", view.header.mode.text);
}

void test_every_mode_and_gait_fits_the_header()
{
  for (int m = 0; m < 6; m++)
    for (int g = 0; g < 6; g++)
    {
      Inputs in = healthy();
      in.telemetry.bodyMode = (uint8_t)m;
      in.telemetry.gait = (uint8_t)g;
      composePage(in, Page::Drive, view);
      TEST_ASSERT_TRUE(strlen(view.header.mode.text) < (size_t)TEXT_CHARS);
      TEST_ASSERT_TRUE(strstr(view.header.mode.text, "?") == nullptr);
    }
  Inputs in = healthy();
  in.telemetry.bodyMode = 200;
  in.telemetry.gait = 99;
  composePage(in, Page::Drive, view);
  TEST_ASSERT_EQUAL_STRING("? \xc2\xb7 ?", view.header.mode.text);
}

// The spec's fault scenario: the strip names it on every page.
void test_undervoltage_is_named_on_every_page()
{
  Inputs in = healthy();
  in.telemetry.faults = protection::UNDERVOLTAGE;
  in.telemetry.voltageMv = 4950;
  for (Page p : {Page::Drive, Page::Power, Page::Link})
  {
    composePage(in, p, view);
    TEST_ASSERT_TRUE(stripHas("LOW V"));
    TEST_ASSERT_TRUE(view.strip.tone == Tone::Bad);
  }
  composePage(in, Page::Drive, view);
  TEST_ASSERT_EQUAL_STRING("4.95 V", view.drive.voltage.text);
}

// The spec's e-stop scenario.
void test_emergency_stop_on_another_page()
{
  Inputs in = healthy();
  in.emergencyStop = true;
  composePage(in, Page::Power, view);
  TEST_ASSERT_TRUE(view.page == Page::Power);
  TEST_ASSERT_EQUAL_STRING("E-STOP", view.strip.lines[0]);
  TEST_ASSERT_TRUE(view.strip.tone == Tone::Bad);
}

void test_robot_e_stop_fault_is_named_once()
{
  Inputs in = healthy();
  in.emergencyStop = true;
  in.telemetry.faults = protection::EMERGENCY_STOP;
  composePage(in, Page::Drive, view);
  TEST_ASSERT_EQUAL_STRING("E-STOP", view.strip.lines[0]);
  TEST_ASSERT_EQUAL_STRING("", view.strip.lines[1]);
}

void test_every_fault_and_source_combination_is_named_and_fits()
{
  const uint16_t bits[] = {protection::OVERCURRENT, protection::SUSTAINED_CURRENT, protection::UNDERVOLTAGE,
                           protection::BROWNOUT,    protection::OVERVOLTAGE,       protection::EMERGENCY_STOP};
  const char *names[] = {"OVERCURRENT", "OVERLOAD", "LOW V", "BROWN-OUT", "HIGH V", "E-STOP"};
  const uint8_t flags[] = {0, protocol::TELEMETRY_SOURCE_CONFLICT, protocol::TELEMETRY_USB_IN_CONTROL};
  for (uint8_t f : flags)
    for (uint16_t combo = 0; combo < 64; combo++)
    {
      Inputs in = healthy();
      in.telemetry.flags = f;
      for (int i = 0; i < 6; i++)
        if (combo & (1u << i))
          in.telemetry.faults |= bits[i];
      composePage(in, Page::Drive, view);
      assertStripFits();
      for (int i = 0; i < 6; i++)
        if (combo & (1u << i))
          TEST_ASSERT_TRUE_MESSAGE(stripHas(names[i]), names[i]);
      if (f == protocol::TELEMETRY_SOURCE_CONFLICT)
        TEST_ASSERT_TRUE(stripHas("SOURCE CONFLICT"));
      if (f == protocol::TELEMETRY_USB_IN_CONTROL)
        TEST_ASSERT_TRUE(stripHas("USB IN CONTROL"));
      TEST_ASSERT_EQUAL(combo == 0 && f == 0, stripHas("NO FAULTS"));
    }
}

void test_usb_in_control_warns_and_conflict_is_bad()
{
  Inputs in = healthy();
  in.telemetry.flags = protocol::TELEMETRY_USB_IN_CONTROL;
  composePage(in, Page::Drive, view);
  TEST_ASSERT_EQUAL_STRING("USB IN CONTROL", view.strip.lines[0]);
  TEST_ASSERT_TRUE(view.strip.tone == Tone::Warn);
  TEST_ASSERT_EQUAL_STRING("USB", view.header.link.text);
  in.telemetry.flags = protocol::TELEMETRY_SOURCE_CONFLICT;
  composePage(in, Page::Drive, view);
  TEST_ASSERT_TRUE(view.strip.tone == Tone::Bad);
  TEST_ASSERT_EQUAL_STRING("CONFLICT", view.header.link.text);
  in.telemetry.flags = protocol::TELEMETRY_BRIDGE_IN_CONTROL;
  composePage(in, Page::Drive, view);
  TEST_ASSERT_EQUAL_STRING("NO FAULTS", view.strip.lines[0]);
}

// The spec's link-loss scenario: lost on every page, no robot values.
void test_link_lost_on_every_page_hides_robot_values()
{
  Inputs in = healthy();
  in.telemetryFresh = false;
  in.telemetry.faults = protection::OVERCURRENT;
  for (Page p : {Page::Drive, Page::Power, Page::Link})
  {
    composePage(in, p, view);
    TEST_ASSERT_TRUE(stripHas("LINK LOST"));
    TEST_ASSERT_FALSE(stripHas("OVERCURRENT")); // stale
    TEST_ASSERT_EQUAL_STRING("LOST", view.header.link.text);
    TEST_ASSERT_EQUAL_STRING("--", view.header.mode.text);
  }
  composePage(in, Page::Drive, view);
  TEST_ASSERT_EQUAL_STRING("--", view.drive.voltage.text);
  TEST_ASSERT_FALSE(view.drive.voltageBar.present);
  TEST_ASSERT_FALSE(view.drive.currentBar.present);
  TEST_ASSERT_EQUAL_STRING("OUT --", view.drive.output.text);
  TEST_ASSERT_EQUAL_STRING("SPD 44", view.drive.speed.text); // the bridge's own settings stay
  composePage(in, Page::Link, view);
  TEST_ASSERT_EQUAL_STRING("AGE --", view.link.age.text);
  TEST_ASSERT_EQUAL_STRING("SOURCE --", view.link.source.text);
}

// --- drive page -----------------------------------------------------------------

void test_drive_page_values_and_bars()
{
  Inputs in = healthy();
  in.telemetry.voltageMv = 6000;
  in.telemetry.currentMa = 7500;
  in.desired.stickMode = gamepad_mapping::StickMode::Crab;
  in.desired.stride = StrideMode::Fixed;
  composePage(in, Page::Drive, view);
  TEST_ASSERT_EQUAL_STRING("6.00 V", view.drive.voltage.text);
  TEST_ASSERT_EQUAL_STRING("7.50 A", view.drive.current.text);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.5f, view.drive.voltageBar.fraction); // 4.5..7.5 V
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.5f, view.drive.currentBar.fraction); // 0..15 A
  TEST_ASSERT_EQUAL_STRING("H 40", view.drive.height.text);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.4f, view.drive.heightBar.fraction);
  TEST_ASSERT_EQUAL_STRING("SPD 44", view.drive.speed.text);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.44f, view.drive.speedBar.fraction);
  TEST_ASSERT_EQUAL_STRING("FIXED", view.drive.modes.text); // no stick mode
}

void test_held_extremes_mark_the_bars()
{
  Inputs in = healthy();
  composePage(in, Page::Drive, view);
  TEST_ASSERT_FALSE(view.drive.currentBar.held);
  TEST_ASSERT_FALSE(view.drive.voltageBar.held);
  in.currentPeak.present = true;
  in.currentPeak.value = 4500;
  in.voltageLow.present = true;
  in.voltageLow.value = 5250;
  composePage(in, Page::Drive, view);
  TEST_ASSERT_TRUE(view.drive.currentBar.held);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.3f, view.drive.currentBar.heldFraction); // 4.5 of 15 A
  TEST_ASSERT_TRUE(view.drive.voltageBar.held);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.25f, view.drive.voltageBar.heldFraction); // 5.25 V on 4.5..7.5
  TEST_ASSERT_TRUE(view.drive.current.tone == Tone::Normal);
  in.currentPeak.warning = true; // a new high beyond the held peak
  in.voltageLow.warning = true;  // a deeper sag
  composePage(in, Page::Drive, view);
  TEST_ASSERT_TRUE(view.drive.current.tone == Tone::Warn);
  TEST_ASSERT_TRUE(view.drive.voltage.tone == Tone::Warn);
  in.telemetryFresh = false; // lost: no bars, no marks
  composePage(in, Page::Drive, view);
  TEST_ASSERT_FALSE(view.drive.currentBar.held);
}

void test_bars_clamp_to_their_scale()
{
  Inputs in = healthy();
  in.telemetry.voltageMv = 3000;
  in.telemetry.currentMa = 65535;
  composePage(in, Page::Drive, view);
  TEST_ASSERT_EQUAL_FLOAT(0, view.drive.voltageBar.fraction);
  TEST_ASSERT_EQUAL_FLOAT(1, view.drive.currentBar.fraction);
  TEST_ASSERT_EQUAL_STRING("65.53 A", view.drive.current.text);
}

void test_sensors_shown_only_when_available()
{
  Inputs in = healthy();
  in.telemetry.tofMm = 123;
  in.telemetry.pitchCentideg = -50;
  in.telemetry.rollCentideg = 1234;
  composePage(in, Page::Drive, view);
  TEST_ASSERT_EQUAL_STRING("BATT OFF", view.drive.sensors.text);
  in.telemetry.sensorsAvailable = protocol::SENSOR_TOF | protocol::SENSOR_ATTITUDE;
  composePage(in, Page::Drive, view);
  TEST_ASSERT_EQUAL_STRING("BATT OFF TOF 123MM P-0.5 R12.3", view.drive.sensors.text);
  in.telemetry.tofMm = 65535;
  in.telemetry.pitchCentideg = -32768;
  in.telemetry.rollCentideg = -32768;
  composePage(in, Page::Drive, view);
  TEST_ASSERT_EQUAL_STRING("BATT OFF TOF 65535MM P-327.6 R-327.6", view.drive.sensors.text);
}

// The battery, first on the sensor line, with its voltage only with
// SENSOR_BATTERY (telemetry-v5 design D5), and BATT OFF without it
// (low-battery-shutdown design D8); nothing while the link is lost.
void test_battery_shown_first_on_the_sensor_line()
{
  Inputs in = healthy();
  in.telemetry.batteryMv = 7400;
  composePage(in, Page::Drive, view);
  TEST_ASSERT_EQUAL_STRING("BATT OFF", view.drive.sensors.text); // the bit clear
  in.telemetryFresh = false;
  composePage(in, Page::Drive, view);
  TEST_ASSERT_EQUAL_STRING("", view.drive.sensors.text);
  in.telemetryFresh = true;
  in.telemetry.sensorsAvailable = protocol::SENSOR_BATTERY;
  composePage(in, Page::Drive, view);
  TEST_ASSERT_EQUAL_STRING("BAT 7.40V", view.drive.sensors.text);
  in.telemetry.batteryMv = 0; // measured, and zero
  composePage(in, Page::Drive, view);
  TEST_ASSERT_EQUAL_STRING("BAT 0.00V", view.drive.sensors.text);
  // The widest line, whole: the bridge-screenshots render checks its width.
  in.telemetry.sensorsAvailable = protocol::SENSOR_BATTERY | protocol::SENSOR_TOF | protocol::SENSOR_ATTITUDE;
  in.telemetry.batteryMv = 65535;
  in.telemetry.tofMm = 65535;
  in.telemetry.pitchCentideg = -32768;
  in.telemetry.rollCentideg = -32768;
  composePage(in, Page::Drive, view);
  TEST_ASSERT_EQUAL_STRING("BAT 65.53V TOF 65535MM P-327.6 R-327.6", view.drive.sensors.text);
  TEST_ASSERT_EQUAL_INT(SENSOR_LINE_CHARS, (int)strlen(view.drive.sensors.text));
}

// --- power page -----------------------------------------------------------------

// The spec's supply-sag scenario, through the page.
void test_power_page_shows_the_windows_extremes()
{
  power_history::History h;
  uint32_t t = 0;
  for (; t < 10000; t += 20)
    recordFrame(h, t, 6050, 400);
  for (uint32_t end = t + 200; t < end; t += 20)
    recordFrame(h, t, 5650, 4300);
  for (uint32_t end = t + 20000; t < end; t += 20)
    recordFrame(h, t, 6050, 400);
  Inputs in = healthy();
  in.history = &h;
  in.telemetry.voltageMv = 6050; // the newest point values
  in.telemetry.currentMa = 400;
  composePage(in, Page::Power, view);
  TEST_ASSERT_EQUAL_STRING("6.05 V", view.power.voltage.text);
  TEST_ASSERT_EQUAL_STRING("0.40 A", view.power.current.text);
  TEST_ASSERT_EQUAL_STRING("MIN 5.65 V", view.power.minVoltage.text);
  TEST_ASSERT_EQUAL_STRING("MAX 4.30 A", view.power.maxCurrent.text);
  // 5.65-6.05 V is under the minimum span: widened about its middle.
  TEST_ASSERT_EQUAL_UINT16(5600, view.power.traceLowMv);
  TEST_ASSERT_EQUAL_UINT16(6100, view.power.traceHighMv);
  TEST_ASSERT_EQUAL_UINT16(4300, view.power.traceHighMa);
  TEST_ASSERT_EQUAL_STRING("100 MS EXTREMES \xc2\xb7 60 S", view.power.note.text);
}

void test_power_trace_scales_have_a_minimum()
{
  power_history::History h;
  for (uint32_t t = 0; t < 2000; t += 20)
    recordFrame(h, t, 6000, 300);
  Inputs in = healthy();
  in.history = &h;
  composePage(in, Page::Power, view);
  TEST_ASSERT_EQUAL_UINT16(5750, view.power.traceLowMv);
  TEST_ASSERT_EQUAL_UINT16(6250, view.power.traceHighMv);
  TEST_ASSERT_EQUAL_UINT16(TRACE_MIN_MA, view.power.traceHighMa);
}

void test_power_trace_span_stays_within_range()
{
  for (uint16_t mv : {(uint16_t)0, (uint16_t)100, (uint16_t)65535, (uint16_t)65400})
  {
    power_history::History h;
    recordFrame(h, 0, mv, 0);
    Inputs in = healthy();
    in.history = &h;
    composePage(in, Page::Power, view);
    TEST_ASSERT_TRUE(view.power.traceLowMv < view.power.traceHighMv);
    TEST_ASSERT_EQUAL_INT(TRACE_MIN_SPAN_MV, view.power.traceHighMv - view.power.traceLowMv);
    TEST_ASSERT_TRUE(view.power.traceLowMv <= mv && mv <= view.power.traceHighMv);
  }
}

// Lost, but the history has not recorded the gap yet: no current values,
// the window's extremes stay.
void test_power_page_hides_newest_values_once_the_link_is_lost()
{
  power_history::History h;
  for (uint32_t t = 0; t < 1000; t += 20)
    recordFrame(h, t, 6000, 500);
  Inputs in = healthy();
  in.history = &h;
  in.telemetryFresh = false;
  composePage(in, Page::Power, view);
  TEST_ASSERT_EQUAL_STRING("--", view.power.voltage.text);
  TEST_ASSERT_EQUAL_STRING("--", view.power.current.text);
  TEST_ASSERT_EQUAL_STRING("MIN 6.00 V", view.power.minVoltage.text);
}

void test_power_page_without_history()
{
  Inputs in = healthy();
  composePage(in, Page::Power, view);
  TEST_ASSERT_EQUAL_STRING("--", view.power.voltage.text);
  TEST_ASSERT_EQUAL_STRING("MIN --", view.power.minVoltage.text);
  TEST_ASSERT_EQUAL_STRING("MAX --", view.power.maxCurrent.text);
}

// --- link page and rates --------------------------------------------------------

// The spec's healthy-link scenario: counters fed as the link would advance
// them, one call per 20 ms.
void test_healthy_link_rates()
{
  RateMeter m;
  protocol::Telemetry t = {};
  t.validFrames = 65500; // wraps during the run
  uint32_t bridgeOk = 0;
  for (uint32_t now = 0; now <= 3000; now += 20)
  {
    t.validFrames++; // 50 command frames per second
    // Telemetry, pose and diagnostics at 25 Hz each: telemetry and then
    // diagnostics on tick 0 of every two, the pose on tick 1: 75 frames per
    // second.
    bridgeOk += now % 40 == 0 ? 2 : 1;
    updateRates(m, now, true, t, bridgeOk, 0);
  }
  TEST_ASSERT_TRUE(m.rates.robotValid);
  TEST_ASSERT_UINT16_WITHIN(1, 50, m.rates.robotAccepted);
  TEST_ASSERT_EQUAL_UINT16(0, m.rates.robotRejected);
  TEST_ASSERT_TRUE(m.rates.bridgeValid);
  TEST_ASSERT_UINT16_WITHIN(2, 75, m.rates.bridgeAccepted);
  TEST_ASSERT_EQUAL_UINT16(0, m.rates.bridgeRejected);

  Inputs in = healthy();
  in.rates = m.rates;
  composePage(in, Page::Link, view);
  char expected[32];
  snprintf(expected, sizeof(expected), "ROBOT %u/S REJ 0/S", m.rates.robotAccepted);
  TEST_ASSERT_EQUAL_STRING(expected, view.link.robot.text);
  TEST_ASSERT_TRUE(view.link.robot.tone == Tone::Normal);
  snprintf(expected, sizeof(expected), "BRIDGE %u/S REJ 0/S", m.rates.bridgeAccepted);
  TEST_ASSERT_EQUAL_STRING(expected, view.link.bridge.text);
  TEST_ASSERT_TRUE(view.link.bridge.tone == Tone::Normal);
  TEST_ASSERT_EQUAL_STRING("AGE 40 MS", view.link.age.text);
  TEST_ASSERT_EQUAL_STRING("SOURCE BRIDGE", view.link.source.text);
  TEST_ASSERT_EQUAL_STRING("HANDHELD NONE", view.link.handheld.text);
}

void test_rejected_frames_warn()
{
  Inputs in = healthy();
  in.rates = {true, 45, 5, true, 10, 1};
  composePage(in, Page::Link, view);
  TEST_ASSERT_EQUAL_STRING("ROBOT 45/S REJ 5/S", view.link.robot.text);
  TEST_ASSERT_TRUE(view.link.robot.tone == Tone::Warn);
  TEST_ASSERT_EQUAL_STRING("BRIDGE 10/S REJ 1/S", view.link.bridge.text);
  TEST_ASSERT_TRUE(view.link.bridge.tone == Tone::Warn);
}

void test_robot_rates_need_fresh_telemetry_at_both_ends()
{
  RateMeter m;
  protocol::Telemetry t = {};
  updateRates(m, 0, false, t, 0, 0);
  t.validFrames = 50;
  updateRates(m, 1000, true, t, 10, 0);
  TEST_ASSERT_FALSE(m.rates.robotValid);
  TEST_ASSERT_TRUE(m.rates.bridgeValid);
  t.validFrames = 100;
  updateRates(m, 1500, true, t, 10, 0); // not a period yet
  TEST_ASSERT_FALSE(m.rates.robotValid);
  updateRates(m, 2000, true, t, 20, 0);
  TEST_ASSERT_TRUE(m.rates.robotValid);
  TEST_ASSERT_EQUAL_UINT16(50, m.rates.robotAccepted);
}

// --- setup screen --------------------------------------------------------------

// The setup screen's font, JetBrains Mono at 24 px (firmware/bridge/main
// screen_draw, scripts/make_fonts.py), advances 14 px for every glyph.
constexpr int SETUP_ADVANCE_PX = 14;

static int textWidthPx(const char *text)
{
  return (int)strlen(text) * SETUP_ADVANCE_PX;
}

static SetupInputs setupHealthy()
{
  SetupInputs in = {};
  in.ssid = "spooder-ab0f";
  in.password = "abcdefgh23";
  in.address = "192.168.4.1";
  in.portalConnected = true;
  in.telemetryFresh = true;
  in.telemetry.bodyMode = 4;
  in.telemetry.outputsOn = true;
  in.telemetry.voltageMv = 6020;
  return in;
}

static void assertSetupLinesFit()
{
  for (int l = 0; l < LINE_COUNT; l++)
  {
    TEST_ASSERT_TRUE_MESSAGE(strlen(out[l].text) <= (size_t)SETUP_LINE_CHARS, out[l].text);
    TEST_ASSERT_TRUE_MESSAGE(textWidthPx(out[l].text) <= SETUP_TEXT_WIDTH_PX, out[l].text);
  }
}

void test_setup_screen_shows_every_item()
{
  composeSetup(setupHealthy(), out);
  TEST_ASSERT_EQUAL_STRING("SETUP MODE", out[0].text);
  TEST_ASSERT_EQUAL_STRING("spooder-ab0f", out[1].text);
  TEST_ASSERT_EQUAL_STRING("abcdefgh23", out[2].text);
  TEST_ASSERT_EQUAL_STRING("192.168.4.1", out[3].text);
  TEST_ASSERT_EQUAL_STRING("Portal: yes", out[4].text);
  TEST_ASSERT_TRUE(out[4].tone == Tone::Good);
  TEST_ASSERT_EQUAL_STRING("Link: ok", out[5].text);
  TEST_ASSERT_TRUE(out[5].tone == Tone::Good);
  TEST_ASSERT_EQUAL_STRING("E-stop: off", out[6].text);
  TEST_ASSERT_EQUAL_STRING("Calibrate", out[7].text);
  assertSetupLinesFit();
}

void test_setup_screen_states()
{
  SetupInputs in = setupHealthy();
  in.portalConnected = false;
  in.telemetry.faults = protection::EMERGENCY_STOP;
  composeSetup(in, out);
  TEST_ASSERT_EQUAL_STRING("Portal: no", out[4].text);
  TEST_ASSERT_TRUE(out[4].tone == Tone::Warn);
  TEST_ASSERT_EQUAL_STRING("E-STOP", out[6].text);
  TEST_ASSERT_TRUE(out[6].tone == Tone::Bad);

  in.telemetry.flags = protocol::TELEMETRY_SOURCE_CONFLICT;
  composeSetup(in, out);
  TEST_ASSERT_EQUAL_STRING("Link: CONFLICT", out[5].text);
  TEST_ASSERT_TRUE(out[5].tone == Tone::Bad);
  in.telemetry.flags = protocol::TELEMETRY_USB_IN_CONTROL;
  composeSetup(in, out);
  TEST_ASSERT_EQUAL_STRING("Link: USB", out[5].text);
  TEST_ASSERT_TRUE(out[5].tone == Tone::Warn);

  in.telemetry.faults = protection::OVERCURRENT;
  composeSetup(in, out);
  TEST_ASSERT_TRUE(out[7].tone == Tone::Bad);

  in.telemetryFresh = false;
  composeSetup(in, out);
  TEST_ASSERT_EQUAL_STRING("Link: LOST", out[5].text);
  TEST_ASSERT_TRUE(out[5].tone == Tone::Bad);
  TEST_ASSERT_EQUAL_STRING("", out[7].text); // no robot values while lost
  // The credentials stay on screen whatever the link does.
  TEST_ASSERT_EQUAL_STRING("spooder-ab0f", out[1].text);
  TEST_ASSERT_EQUAL_STRING("abcdefgh23", out[2].text);
  assertSetupLinesFit();
}

void test_every_setup_line_fits_at_the_widest()
{
  // The widest password and network name the bridge can produce, every link
  // state and every body mode.
  SetupInputs in = setupHealthy();
  in.ssid = "spooder-ffff";
  in.password = "wwwwwwwwww";
  const uint8_t flags[] = {0, protocol::TELEMETRY_SOURCE_CONFLICT, protocol::TELEMETRY_USB_IN_CONTROL};
  for (int f = 0; f < 3; f++)
    for (int m = 0; m < 6; m++)
      for (int e = 0; e < 2; e++)
      {
        in.telemetry.flags = flags[f];
        in.telemetry.bodyMode = (uint8_t)(m == 5 ? 200 : m);
        in.telemetry.faults = e ? protection::EMERGENCY_STOP : 0;
        in.portalConnected = e == 0;
        composeSetup(in, out);
        assertSetupLinesFit();
        in.telemetryFresh = false;
        composeSetup(in, out);
        assertSetupLinesFit();
        in.telemetryFresh = true;
      }
}

// The setup screen's e-stop line: the bridge has no stop of its own, so the
// line shows the robot's latched emergency-stop fault in fresh telemetry.
void test_setup_e_stop_line_from_the_robots_fault()
{
  SetupInputs in = setupHealthy();
  composeSetup(in, out);
  TEST_ASSERT_EQUAL_STRING("E-stop: off", out[6].text);
  TEST_ASSERT_TRUE(out[6].tone == Tone::Normal);
  in.telemetry.faults = protection::UNDERVOLTAGE; // another fault: no e-stop
  composeSetup(in, out);
  TEST_ASSERT_EQUAL_STRING("E-stop: off", out[6].text);
  in.telemetry.faults = protection::EMERGENCY_STOP | protection::UNDERVOLTAGE;
  composeSetup(in, out);
  TEST_ASSERT_EQUAL_STRING("E-STOP", out[6].text);
  TEST_ASSERT_TRUE(out[6].tone == Tone::Bad);
  // Stale telemetry: the fault is not known, neither shown nor denied.
  in.telemetryFresh = false;
  composeSetup(in, out);
  TEST_ASSERT_EQUAL_STRING("E-stop: --", out[6].text);
  TEST_ASSERT_TRUE(out[6].tone == Tone::Muted);
  assertSetupLinesFit();
}

void test_setup_screen_cuts_overlong_text()
{
  SetupInputs in = setupHealthy();
  in.ssid = "a-network-name-far-too-long";
  in.password = nullptr;
  composeSetup(in, out);
  TEST_ASSERT_EQUAL_INT(SETUP_LINE_CHARS, (int)strlen(out[1].text));
  TEST_ASSERT_EQUAL_STRING("", out[2].text);
}

// --- the handheld ---------------------------------------------------------------

using handheld_controller::State;

static Inputs wifi(State handheld)
{
  Inputs in = healthy();
  in.handheld = handheld;
  in.network = "spooder-drive-ab0f";
  in.password = "abcdefgh23";
  in.desired.stride = StrideMode::Fixed;
  in.desired.stickMode = gamepad_mapping::StickMode::Crab; // never shown
  return in;
}

// The spec's handheld scenarios, and the three states.
void test_wifi_drive_header_names_the_handheld_state()
{
  const State states[] = {State::None, State::Idle, State::InControl};
  const char *header[] = {"WF NONE", "WF IDLE", "WF CTRL"};
  const char *link[] = {"HANDHELD NONE", "HANDHELD IDLE", "HANDHELD IN CONTROL"};
  const Tone tones[] = {Tone::Warn, Tone::Warn, Tone::Good};
  for (int i = 0; i < 3; i++)
  {
    Inputs in = wifi(states[i]);
    composePage(in, Page::Drive, view);
    TEST_ASSERT_EQUAL_STRING(header[i], view.header.gamepad.text);
    TEST_ASSERT_TRUE(view.header.gamepad.tone == tones[i]);
    TEST_ASSERT_LESS_OR_EQUAL_INT(HEADER_CONTROLLER_CHARS, (int)strlen(view.header.gamepad.text));
    TEST_ASSERT_NULL(strchr(view.header.gamepad.text, '%')); // no gamepad battery
    TEST_ASSERT_NULL(strstr(view.header.gamepad.text, "PAD"));
    composePage(in, Page::Link, view);
    TEST_ASSERT_EQUAL_STRING(link[i], view.link.handheld.text);
    TEST_ASSERT_TRUE(view.link.handheld.tone == tones[i]);
  }
}

void test_wifi_drive_shows_no_stick_mode()
{
  composePage(wifi(State::InControl), Page::Drive, view);
  TEST_ASSERT_EQUAL_STRING("FIXED", view.drive.modes.text);
  Inputs in = wifi(State::InControl);
  in.desired.stickMode = gamepad_mapping::StickMode::Steer;
  composePage(in, Page::Drive, view);
  TEST_ASSERT_EQUAL_STRING("FIXED", view.drive.modes.text);
  in.desired.stride = StrideMode::Dynamic;
  composePage(in, Page::Drive, view);
  TEST_ASSERT_EQUAL_STRING("DYNAMIC", view.drive.modes.text);
}

// The spec's joining scenario, with the link up and lost.
void test_wifi_drive_link_page_shows_the_network_to_join()
{
  for (int fresh = 0; fresh < 2; fresh++)
  {
    Inputs in = wifi(State::None);
    in.telemetryFresh = fresh != 0;
    composePage(in, Page::Link, view);
    TEST_ASSERT_EQUAL_STRING("NET spooder-drive-ab0f", view.link.network.text);
    TEST_ASSERT_EQUAL_STRING("PASS abcdefgh23", view.link.password.text);
    TEST_ASSERT_EQUAL_STRING("HANDHELD NONE", view.link.handheld.text);
  }
  Inputs in = wifi(State::None);
  in.network = nullptr;
  in.password = nullptr;
  composePage(in, Page::Link, view);
  TEST_ASSERT_EQUAL_STRING("NET --", view.link.network.text);
  TEST_ASSERT_EQUAL_STRING("PASS --", view.link.password.text);
}

void test_every_wifi_drive_line_fits_its_field()
{
  // The widest network name and password the bridge makes, and every state.
  const State states[] = {State::None, State::Idle, State::InControl};
  for (State st : states)
  {
    Inputs in = wifi(st);
    in.network = "spooder-drive-ffff";
    in.password = "wwwwwwwwww";
    for (Page p : {Page::Drive, Page::Power, Page::Link})
    {
      composePage(in, p, view);
      TEST_ASSERT_LESS_OR_EQUAL_INT(HEADER_CONTROLLER_CHARS, (int)strlen(view.header.gamepad.text));
      assertStripFits();
    }
    composePage(in, Page::Link, view);
    // Whole, not cut by the field's buffer.
    TEST_ASSERT_EQUAL_STRING("NET spooder-drive-ffff", view.link.network.text);
    TEST_ASSERT_EQUAL_STRING("PASS wwwwwwwwww", view.link.password.text);
    for (const Text *t : {&view.link.network, &view.link.password, &view.link.handheld})
      TEST_ASSERT_LESS_THAN_INT(TEXT_CHARS, (int)strlen(t->text));
  }
}

// The 480x320 layout's limits (design D9 of waveshare-bridge): the longest
// strip, header and link texts reach them whole, or cut exactly at them.
void test_longest_texts_reach_their_limits()
{
  // Every fault bit, the source conflict and the simulation: more words than
  // two strip lines hold, so the strip shows the first whole and ends with
  // "+N", how many are left out.
  Inputs in = wifi(State::InControl);
  in.emergencyStop = true;
  in.telemetry.faults = 0xFFFF;
  in.telemetry.flags = protocol::TELEMETRY_SOURCE_CONFLICT | protocol::TELEMETRY_SIMULATED;
  composePage(in, Page::Drive, view);
  assertStripFits();
  {
    // E-STOP, the battery, the 14 other fault bits, the source conflict and
    // SIM.
    const int total = 18;
    char words[StripWordsMax][STRIP_LINE_CHARS + 1];
    int n = stripWords(words);
    TEST_ASSERT_EQUAL_STRING("E-STOP", words[0]);
    TEST_ASSERT_EQUAL_STRING("BATTERY FLAT - UNPLUG", words[1]);
    TEST_ASSERT_EQUAL_CHAR('+', words[n - 1][0]);
    TEST_ASSERT_EQUAL_INT(total - (n - 1), atoi(words[n - 1] + 1));
  }
  TEST_ASSERT_EQUAL_STRING("CONFLICT", view.header.link.text);

  // The widest link page: every rate at its 16-bit limit, the oldest
  // telemetry age, the conflict, and the longest network name.
  in = wifi(State::InControl);
  in.network = "spooder-drive-ffff";
  in.password = "wwwwwwwwww";
  in.rates = {true, 65535, 65535, true, 65535, 65535};
  in.telemetryAgeMs = UINT32_MAX;
  in.telemetry.flags = protocol::TELEMETRY_SOURCE_CONFLICT;
  composePage(in, Page::Link, view);
  TEST_ASSERT_EQUAL_STRING("ROBOT 65535/S REJ 65535/S", view.link.robot.text);
  TEST_ASSERT_EQUAL_STRING("BRIDGE 65535/S REJ 65535/S", view.link.bridge.text);
  TEST_ASSERT_EQUAL_STRING("AGE 4294967295 MS", view.link.age.text);
  TEST_ASSERT_EQUAL_STRING("SOURCE CONFLICT", view.link.source.text);
  TEST_ASSERT_EQUAL_STRING("HANDHELD IN CONTROL", view.link.handheld.text);
  for (const Text *t : {&view.link.robot, &view.link.bridge, &view.link.age, &view.link.source, &view.link.network,
                        &view.link.password, &view.link.handheld})
    TEST_ASSERT_LESS_THAN_INT(TEXT_CHARS, (int)strlen(t->text));

  // The widest header: the longest mode and gait, and every handheld state.
  for (State st : {State::None, State::Idle, State::InControl})
  {
    in = wifi(st);
    in.telemetry.bodyMode = 0; // INITIALISE
    in.telemetry.gait = 2;     // RIPPLE
    composePage(in, Page::Drive, view);
    TEST_ASSERT_EQUAL_STRING("INITIALISE \xc2\xb7 RIPPLE", view.header.mode.text);
    TEST_ASSERT_LESS_OR_EQUAL_INT(HEADER_CONTROLLER_CHARS, (int)strlen(view.header.gamepad.text));
  }

  // The widest power values, whole.
  static power_history::History h;
  h = power_history::History();
  recordFrame(h, 0, 65535, 65535);
  in = wifi(State::InControl);
  in.history = &h;
  composePage(in, Page::Power, view);
  TEST_ASSERT_EQUAL_STRING("MIN 65.53 V", view.power.minVoltage.text);
  TEST_ASSERT_EQUAL_STRING("MAX 65.53 A", view.power.maxCurrent.text);
}

// --- bench simulation ------------------------------------------------------------

static Inputs simulating()
{
  Inputs in = healthy();
  in.telemetry.flags = protocol::TELEMETRY_SIMULATED;
  return in;
}

// True if @p word stands whole in the strip: strip words are two spaces apart
// and may hold single spaces, so "SIM" is not found in "SIM SUPPLY".
static bool stripHasWord(const char *word)
{
  size_t n = strlen(word);
  for (const auto &l : view.strip.lines)
    for (const char *at = l; *at;)
    {
      const char *end = strstr(at, "  ");
      size_t len = end ? (size_t)(end - at) : strlen(at);
      if (len == n && strncmp(at, word, n) == 0)
        return true;
      if (!end)
        break;
      at = end + 2;
    }
  return false;
}

// The delta's simulation scenario: SIM on every page, in the warning tone;
// the drive page's output as simulated.
void test_simulation_is_named_on_every_page()
{
  Inputs in = simulating();
  for (Page p : {Page::Drive, Page::Power, Page::Link})
  {
    composePage(in, p, view);
    TEST_ASSERT_EQUAL_STRING("SIM", view.strip.lines[0]);
    TEST_ASSERT_EQUAL_STRING("", view.strip.lines[1]);
    TEST_ASSERT_TRUE(view.strip.tone == Tone::Warn);
    TEST_ASSERT_FALSE(stripHas("NO FAULTS"));
  }
  composePage(in, Page::Drive, view);
  TEST_ASSERT_EQUAL_STRING("OUT SIM", view.drive.output.text);
  TEST_ASSERT_TRUE(view.drive.output.tone == Tone::Warn);
  in.telemetry.outputsOn = false;
  composePage(in, Page::Drive, view);
  TEST_ASSERT_EQUAL_STRING("OUT OFF", view.drive.output.text);
  TEST_ASSERT_TRUE(view.drive.output.tone == Tone::Muted);
}

void test_simulation_needs_fresh_telemetry()
{
  Inputs in = simulating();
  in.telemetryFresh = false;
  composePage(in, Page::Drive, view);
  TEST_ASSERT_FALSE(stripHasWord("SIM"));
  TEST_ASSERT_EQUAL_STRING("OUT --", view.drive.output.text);
}

// The delta's supply scenario: the fault named in the fault tone, beside SIM.
void test_simulation_supply_fault_is_named_beside_sim()
{
  Inputs in = simulating();
  in.telemetry.faults = protection::SIMULATION_SUPPLY;
  composePage(in, Page::Drive, view);
  TEST_ASSERT_EQUAL_STRING("SIM SUPPLY  SIM", view.strip.lines[0]);
  TEST_ASSERT_TRUE(view.strip.tone == Tone::Bad);
  TEST_ASSERT_EQUAL_STRING("sim supply", faultName(protection::SIMULATION_SUPPLY));
  TEST_ASSERT_EQUAL_STRING("flat batt", faultName(protection::LOW_BATTERY));
  TEST_ASSERT_NULL(faultName(1u << 8));
}

// The strip's names of fault bits 0 to 6.
static const char *const FAULT_STRIP_NAMES[] = {"OVERCURRENT", "OVERLOAD", "LOW V",     "BROWN-OUT",
                                                "HIGH V",      "E-STOP",   "SIM SUPPLY"};

// SIM beside each named fault, and beside the source states, the reachable
// combination in simulation (an e-stop and the supply fault with a source
// conflict) included: every word whole and every line within its field.
void test_sim_beside_each_fault_and_source_state_fits()
{
  const uint16_t bits[] = {protection::OVERCURRENT,       protection::SUSTAINED_CURRENT,
                           protection::UNDERVOLTAGE,      protection::BROWNOUT,
                           protection::OVERVOLTAGE,       protection::EMERGENCY_STOP,
                           protection::SIMULATION_SUPPLY, protection::EMERGENCY_STOP | protection::SIMULATION_SUPPLY};
  const uint8_t sources[] = {0, protocol::TELEMETRY_SOURCE_CONFLICT, protocol::TELEMETRY_USB_IN_CONTROL};
  for (uint8_t source : sources)
    for (uint16_t faults : bits)
      for (Page p : {Page::Drive, Page::Power, Page::Link})
      {
        Inputs in = simulating();
        in.telemetry.flags |= source;
        in.telemetry.faults = faults;
        composePage(in, p, view);
        assertStripFits();
        TEST_ASSERT_TRUE(stripHasWord("SIM"));
        for (uint16_t bit = 1; bit < (1u << 7); bit <<= 1)
          if (faults & bit)
          {
            TEST_ASSERT_NOT_NULL(faultName(bit));
            const char *n = FAULT_STRIP_NAMES[__builtin_ctz(bit)];
            TEST_ASSERT_TRUE_MESSAGE(stripHasWord(n), n);
          }
        if (source == protocol::TELEMETRY_SOURCE_CONFLICT)
          TEST_ASSERT_TRUE(stripHasWord("SOURCE CONFLICT"));
        if (source == protocol::TELEMETRY_USB_IN_CONTROL)
          TEST_ASSERT_TRUE(stripHasWord("USB IN CONTROL"));
        TEST_ASSERT_TRUE(view.strip.tone ==
                         (faults || source == protocol::TELEMETRY_SOURCE_CONFLICT ? Tone::Bad : Tone::Warn));
        if (p == Page::Drive)
          TEST_ASSERT_TRUE(view.drive.output.text[0] != '\0' && strlen(view.drive.output.text) <= (size_t)TEXT_CHARS);
      }
}

// Without the flag every page is as before: composing with the flag cleared
// gives the same view as the other bits alone, and differs from simulation
// only in the strip and the drive page's output.
void test_pages_without_the_simulation_flag_are_unchanged()
{
  for (Page p : {Page::Drive, Page::Power, Page::Link})
  {
    Inputs in = healthy();
    in.telemetry.flags = protocol::TELEMETRY_BRIDGE_IN_CONTROL | protocol::TELEMETRY_BRIDGE_LINK_UP;
    composePage(in, p, view);
    View plain = view;
    TEST_ASSERT_EQUAL_STRING("NO FAULTS", plain.strip.lines[0]);
    TEST_ASSERT_FALSE(stripHasWord("SIM"));
    if (p == Page::Drive)
      TEST_ASSERT_EQUAL_STRING("OUT ON", plain.drive.output.text);

    in.telemetry.flags |= protocol::TELEMETRY_SIMULATED;
    composePage(in, p, view);
    TEST_ASSERT_EQUAL_MEMORY(&plain.header, &view.header, sizeof(Header));
    TEST_ASSERT_EQUAL_MEMORY(&plain.power, &view.power, sizeof(PowerBody));
    TEST_ASSERT_EQUAL_MEMORY(&plain.link, &view.link, sizeof(LinkBody));
    // Field by field: Bar has padding.
    for (const Text DriveBody::*t :
         {&DriveBody::voltage, &DriveBody::current, &DriveBody::height, &DriveBody::speed, &DriveBody::modes})
    {
      TEST_ASSERT_EQUAL_STRING((plain.drive.*t).text, (view.drive.*t).text);
      TEST_ASSERT_TRUE((plain.drive.*t).tone == (view.drive.*t).tone);
    }
    TEST_ASSERT_EQUAL_STRING(plain.drive.sensors.text, view.drive.sensors.text);
    TEST_ASSERT_TRUE(plain.drive.sensors.tone == view.drive.sensors.tone);
    for (const Bar DriveBody::*b :
         {&DriveBody::voltageBar, &DriveBody::currentBar, &DriveBody::heightBar, &DriveBody::speedBar})
    {
      TEST_ASSERT_EQUAL((plain.drive.*b).present, (view.drive.*b).present);
      TEST_ASSERT_EQUAL_FLOAT((plain.drive.*b).fraction, (view.drive.*b).fraction);
      TEST_ASSERT_EQUAL((plain.drive.*b).held, (view.drive.*b).held);
      TEST_ASSERT_EQUAL_FLOAT((plain.drive.*b).heldFraction, (view.drive.*b).heldFraction);
    }
  }
}

// The status-display delta's stopped body: an emergency stop while walking
// leaves bodyMode Walk with the flag set; the header and the setup screen's
// body cell show the body stopped, not Walk, and show Walk again once the
// flag clears (the body restarted).
static Inputs stoppedWalking()
{
  Inputs in = healthy();
  in.telemetry.outputsOn = false;
  in.telemetry.flags = protocol::TELEMETRY_BRIDGE_IN_CONTROL | protocol::TELEMETRY_BRIDGE_LINK_UP |
                       protocol::TELEMETRY_BODY_STOPPED;
  return in;
}

void test_stopped_body_hides_the_mode_in_the_header()
{
  for (Page p : {Page::Drive, Page::Power, Page::Link})
  {
    Inputs in = stoppedWalking();
    composePage(in, p, view);
    TEST_ASSERT_EQUAL_STRING("STOPPED", view.header.mode.text);
    TEST_ASSERT_TRUE(view.header.mode.tone == Tone::Normal);
    TEST_ASSERT_NULL(strstr(view.header.mode.text, "WALK"));

    in.telemetry.flags &= (uint8_t)~protocol::TELEMETRY_BODY_STOPPED;
    composePage(in, p, view);
    TEST_ASSERT_EQUAL_STRING("WALK \xc2\xb7 WAVE", view.header.mode.text);
  }
}

void test_stopped_body_hides_a_gesture_and_needs_fresh_telemetry()
{
  // A stopped body plays no gesture (the robot sends 0), but the flag wins
  // whatever the frame says.
  Inputs in = stoppedWalking();
  in.telemetry.bodyMode = 5;
  in.telemetry.gesture = protocol::GESTURE_SAY_HI;
  composePage(in, Page::Drive, view);
  TEST_ASSERT_EQUAL_STRING("STOPPED", view.header.mode.text);
  // With the link lost, the placeholder, as for any robot value.
  in.telemetryFresh = false;
  composePage(in, Page::Drive, view);
  TEST_ASSERT_EQUAL_STRING("--", view.header.mode.text);
}

// The bridge redraws a region only when a field's text or tone changes
// (display.cpp compares them as here); the same flagged telemetry composes
// the same header and setup lines, so a second refresh redraws nothing.
static void assertSameText(const Text &a, const Text &b)
{
  TEST_ASSERT_EQUAL_STRING(a.text, b.text);
  TEST_ASSERT_TRUE(a.tone == b.tone);
}

void test_same_stopped_telemetry_composes_the_same_view()
{
  Inputs in = stoppedWalking();
  composePage(in, Page::Drive, view);
  Header first = view.header;
  composePage(in, Page::Drive, view);
  assertSameText(first.mode, view.header.mode);
  assertSameText(first.gamepad, view.header.gamepad);
  assertSameText(first.link, view.header.link);

  SetupInputs s = setupHealthy();
  s.telemetry.flags = protocol::TELEMETRY_BODY_STOPPED;
  Line again[LINE_COUNT];
  composeSetup(s, out);
  composeSetup(s, again);
  for (int i = 0; i < LINE_COUNT; i++)
  {
    TEST_ASSERT_EQUAL_STRING(out[i].text, again[i].text);
    TEST_ASSERT_TRUE(out[i].tone == again[i].tone);
  }
}

void test_setup_screen_shows_a_stopped_body()
{
  SetupInputs in = setupHealthy();
  in.telemetry.bodyMode = 2;
  in.telemetry.flags = protocol::TELEMETRY_BODY_STOPPED;
  composeSetup(in, out);
  TEST_ASSERT_EQUAL_STRING("Stopped", out[7].text);
  TEST_ASSERT_TRUE(out[7].tone == Tone::Normal);
  in.telemetry.faults = protection::EMERGENCY_STOP;
  composeSetup(in, out);
  TEST_ASSERT_EQUAL_STRING("Stopped", out[7].text);
  TEST_ASSERT_TRUE(out[7].tone == Tone::Bad); // red while a fault is latched
  in.telemetry.faults = 0;
  in.telemetry.flags = 0;
  composeSetup(in, out);
  TEST_ASSERT_EQUAL_STRING("Walk", out[7].text);
  in.telemetryFresh = false;
  in.telemetry.flags = protocol::TELEMETRY_BODY_STOPPED;
  composeSetup(in, out);
  TEST_ASSERT_EQUAL_STRING("", out[7].text);
  assertSetupLinesFit();
}

// The example power limits (power_limits.example.h), as diagnostics report
// them.
static const supply_band::Limits EXAMPLE_LIMITS = {4800, 5200, 6800, 6000, 9000};

// The drive page's supply values take their band's tone once the robot has
// reported its limits (design D3 of handheld-observations); without limits
// they keep the tones they had.
void test_supply_values_by_band()
{
  Inputs in = healthy(); // 6.02 V, 1.23 A
  composePage(in, Page::Drive, view);
  TEST_ASSERT_TRUE(view.drive.voltage.tone == Tone::Normal);
  TEST_ASSERT_TRUE(view.drive.current.tone == Tone::Normal);

  in.supplyLimits = EXAMPLE_LIMITS;
  composePage(in, Page::Drive, view);
  TEST_ASSERT_TRUE(view.drive.voltage.tone == Tone::Good);
  TEST_ASSERT_TRUE(view.drive.current.tone == Tone::Good);
  TEST_ASSERT_EQUAL_STRING("6.02 V", view.drive.voltage.text);

  in.telemetry.voltageMv = 5400;
  in.telemetry.currentMa = 6500;
  composePage(in, Page::Drive, view);
  TEST_ASSERT_TRUE(view.drive.voltage.tone == Tone::Warn);
  TEST_ASSERT_TRUE(view.drive.current.tone == Tone::Warn);
  TEST_ASSERT_EQUAL_STRING("5.40 V", view.drive.voltage.text);

  in.telemetry.voltageMv = 5100;
  in.telemetry.currentMa = 9000;
  composePage(in, Page::Drive, view);
  TEST_ASSERT_TRUE(view.drive.voltage.tone == Tone::Bad);
  TEST_ASSERT_TRUE(view.drive.current.tone == Tone::Bad);
  TEST_ASSERT_EQUAL_STRING("9.00 A", view.drive.current.text);

  // In the ok band, a held-extreme warning still turns the value amber.
  in.telemetry.voltageMv = 6000;
  in.telemetry.currentMa = 2000;
  in.voltageLow = {true, 6100, 0, 0, true, 0};
  in.currentPeak = {true, 1800, 0, 0, true, 0};
  composePage(in, Page::Drive, view);
  TEST_ASSERT_TRUE(view.drive.voltage.tone == Tone::Warn);
  TEST_ASSERT_TRUE(view.drive.current.tone == Tone::Warn);
}

// The power page's newest values and the window's extremes by band.
void test_power_values_by_band()
{
  Inputs in = healthy();
  power_history::History h;
  uint32_t t = 0;
  for (; t < 1000; t += 100)
    recordFrame(h, t, 6050, 400);
  for (; t < 1300; t += 100)
    recordFrame(h, t, 5100, 9500);
  for (; t < 2000; t += 100)
    recordFrame(h, t, 5500, 6500);
  in.history = &h;
  in.telemetry.voltageMv = 5500; // the newest point values
  in.telemetry.currentMa = 6500;
  composePage(in, Page::Power, view);
  TEST_ASSERT_TRUE(view.power.voltage.tone == Tone::Normal);
  TEST_ASSERT_TRUE(view.power.minVoltage.tone == Tone::Normal);

  in.supplyLimits = EXAMPLE_LIMITS;
  composePage(in, Page::Power, view);
  TEST_ASSERT_TRUE(view.power.voltage.tone == Tone::Warn);
  TEST_ASSERT_TRUE(view.power.current.tone == Tone::Warn);
  TEST_ASSERT_TRUE(view.power.minVoltage.tone == Tone::Bad);
  TEST_ASSERT_TRUE(view.power.maxCurrent.tone == Tone::Bad);
  TEST_ASSERT_EQUAL_STRING("MIN 5.10 V", view.power.minVoltage.text);
}

// --- window extremes, through the bridge's path (design D7) ---------------------

// The bridge's path for the window extremes, as display.cpp runs it: the link
// folds each telemetry frame into two accumulators, and each screen pass takes
// them into the history and the held extremes, with the newest frame's.
struct BridgeScreen
{
  window_extremes::Accumulator historyExtremes, peakExtremes;
  power_history::History history;
  Inputs in = healthy();

  void frame(uint16_t mv, uint16_t ma, uint16_t windowMinMv, uint16_t windowMaxMa)
  {
    in.telemetry.voltageMv = mv;
    in.telemetry.currentMa = ma;
    in.telemetry.windowMinVoltageMv = windowMinMv;
    in.telemetry.windowMaxCurrentMa = windowMaxMa;
    window_extremes::fold(historyExtremes, in.telemetry);
    window_extremes::fold(peakExtremes, in.telemetry);
  }

  void pass(uint32_t nowMs)
  {
    const protocol::Telemetry &t = in.telemetry;
    power_history::record(history, nowMs, true, window_extremes::take(historyExtremes), t.windowMinVoltageMv,
                          t.windowMaxCurrentMa);
    window_extremes::Take peaks = window_extremes::take(peakExtremes);
    peak_hold::updateCurrent(in.currentPeak, nowMs, true, peaks, t.windowMaxCurrentMa);
    peak_hold::updateVoltage(in.voltageLow, nowMs, true, peaks, t.windowMinVoltageMv);
    in.history = &history;
  }
};

// The spec's peak-between-frames scenario: a 2.10 A frame whose window
// reached 9.89 A, between two samples, is the power page's MAX and reaches
// the trace; the newest values stay the point values.
void test_window_peak_shows_as_max_and_in_the_trace()
{
  static BridgeScreen b;
  b = BridgeScreen();
  uint32_t t = 0;
  for (; t < 2000; t += 40)
  {
    b.frame(6050, 400, 6040, 420);
    b.pass(t);
  }
  b.frame(6050, 2100, 5570, 9890);
  b.pass(t - 10); // 1990 ms, after the 1960 ms pass: no sample due
  for (; t < 4000; t += 40)
  {
    b.frame(6050, 400, 6040, 420);
    b.pass(t);
  }
  composePage(b.in, Page::Power, view);
  TEST_ASSERT_EQUAL_STRING("MAX 9.89 A", view.power.maxCurrent.text);
  TEST_ASSERT_EQUAL_STRING("MIN 5.57 V", view.power.minVoltage.text);
  TEST_ASSERT_EQUAL_STRING("0.40 A", view.power.current.text); // the newest point value
  TEST_ASSERT_EQUAL_UINT16(9890, view.power.traceHighMa);
  static power_history::Column cols[power_history::SAMPLE_COUNT];
  power_history::columns(b.history, power_history::SAMPLE_COUNT, cols);
  uint16_t highest = 0;
  for (const power_history::Column &c : cols)
    if (c.present && c.maxCurrentMa > highest)
      highest = c.maxCurrentMa;
  TEST_ASSERT_EQUAL_UINT16(9890, highest);
}

// Three frames between two screen updates count in one sample.
void test_three_frames_between_updates_count_in_one_sample()
{
  static BridgeScreen b;
  b = BridgeScreen();
  b.frame(6000, 500, 6000, 500);
  b.pass(0);
  b.frame(6000, 500, 5600, 600); // only this one holds the lowest voltage
  b.frame(6000, 500, 6000, 4000);
  b.frame(6000, 500, 6000, 700);
  b.pass(100);
  power_history::Sample s;
  TEST_ASSERT_TRUE(power_history::newest(b.history, s));
  TEST_ASSERT_EQUAL_UINT16(5600, s.voltageMv);
  TEST_ASSERT_EQUAL_UINT16(4000, s.currentMa);
  composePage(b.in, Page::Power, view);
  TEST_ASSERT_EQUAL_STRING("MIN 5.60 V", view.power.minVoltage.text);
  TEST_ASSERT_EQUAL_STRING("MAX 4.00 A", view.power.maxCurrent.text);
}

// The spec's peak-between-screen-updates scenario: a 6.0 A window extreme
// that arrived with a later 1.0 A frame marks the current bar; the bar's
// value is the newest point value.
void test_drive_bar_mark_takes_an_extreme_between_updates()
{
  static BridgeScreen b;
  b = BridgeScreen();
  b.frame(6000, 400, 6000, 400);
  b.pass(0);
  b.frame(6000, 900, 5800, 6000);
  b.frame(6000, 1000, 5950, 1000);
  b.pass(250);
  composePage(b.in, Page::Drive, view);
  TEST_ASSERT_TRUE(view.drive.currentBar.held);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 6000.0f / BAR_MAX_MA, view.drive.currentBar.heldFraction);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 1000.0f / BAR_MAX_MA, view.drive.currentBar.fraction);
  TEST_ASSERT_EQUAL_STRING("1.00 A", view.drive.current.text);
  TEST_ASSERT_TRUE(view.drive.current.tone == Tone::Warn); // a new high beyond the held 0.4 A
  TEST_ASSERT_FLOAT_WITHIN(0.001f, (5800.0f - BAR_MIN_MV) / (BAR_MAX_MV - BAR_MIN_MV),
                           view.drive.voltageBar.heldFraction);
}

// --- the battery (low-battery-shutdown design D8) ---------------------------------

static const char BATTERY_FLAT[] = "BATTERY FLAT - UNPLUG";
static const char BATTERY_LOW[] = "LOW BATT - CHARGE";

// The delta's shutdown and warning scenarios: each named with its
// instruction, in its tone, on every page; the warning not while the fault
// is latched; neither from stale telemetry.
void test_battery_flat_and_low_are_named_on_every_page_in_their_tones()
{
  for (Page p : {Page::Drive, Page::Power, Page::Link})
  {
    Inputs in = healthy();
    in.telemetry.flags = protocol::TELEMETRY_BATTERY_LOW;
    composePage(in, p, view);
    TEST_ASSERT_EQUAL_STRING(BATTERY_LOW, view.strip.lines[0]);
    TEST_ASSERT_FALSE(stripHasWord(BATTERY_FLAT));
    TEST_ASSERT_FALSE(stripHas("NO FAULTS"));
    TEST_ASSERT_TRUE(view.strip.tone == Tone::Warn);

    in.telemetry.faults = protection::LOW_BATTERY; // the flag stays set with the fault
    composePage(in, p, view);
    TEST_ASSERT_EQUAL_STRING(BATTERY_FLAT, view.strip.lines[0]);
    TEST_ASSERT_FALSE(stripHas("LOW BATT"));
    TEST_ASSERT_TRUE(view.strip.tone == Tone::Bad);
    in.telemetry.flags = 0; // the fault alone
    composePage(in, p, view);
    TEST_ASSERT_EQUAL_STRING(BATTERY_FLAT, view.strip.lines[0]);
    TEST_ASSERT_TRUE(view.strip.tone == Tone::Bad);

    in.telemetry.flags = protocol::TELEMETRY_BATTERY_LOW;
    in.telemetryFresh = false; // stale: the link lost, not the battery
    composePage(in, p, view);
    TEST_ASSERT_FALSE(stripHas("BATT"));
    TEST_ASSERT_TRUE(stripHas("LINK LOST"));
  }
  TEST_ASSERT_EQUAL_STRING("flat batt", faultName(protection::LOW_BATTERY));
}

// The delta's no-divider scenario: battery protection shown as off on the
// sensor line, and the strip does not name it.
void test_no_battery_measurement_shows_batt_off_and_no_strip_word()
{
  Inputs in = healthy();
  composePage(in, Page::Drive, view);
  TEST_ASSERT_EQUAL_STRING("BATT OFF", view.drive.sensors.text);
  TEST_ASSERT_EQUAL_STRING("NO FAULTS", view.strip.lines[0]);
  in.telemetry.sensorsAvailable = protocol::SENSOR_BATTERY;
  in.telemetry.batteryMv = 6980;
  composePage(in, Page::Drive, view);
  TEST_ASSERT_EQUAL_STRING("BAT 6.98V", view.drive.sensors.text);
}

// Both names whole beside the e-stop, on the first line.
void test_battery_names_fit_beside_the_e_stop()
{
  Inputs in = healthy();
  in.emergencyStop = true;
  in.telemetry.faults = protection::EMERGENCY_STOP | protection::LOW_BATTERY;
  in.telemetry.flags = protocol::TELEMETRY_BATTERY_LOW;
  composePage(in, Page::Drive, view);
  TEST_ASSERT_EQUAL_STRING("E-STOP  BATTERY FLAT - UNPLUG", view.strip.lines[0]);
  in.telemetry.faults = protection::EMERGENCY_STOP;
  composePage(in, Page::Drive, view);
  TEST_ASSERT_EQUAL_STRING("E-STOP  LOW BATT - CHARGE", view.strip.lines[0]);
  TEST_ASSERT_TRUE(view.strip.tone == Tone::Bad);
}

// True if @p words fit the strip's two lines whole in some split between
// them (words two spaces apart), found by trying every split.
static bool someLayoutFits(const char *const *words, int n)
{
  for (uint32_t onFirst = 0; onFirst < (1u << n); onFirst++)
  {
    int used[2] = {0, 0};
    for (int i = 0; i < n; i++)
    {
      int &u = used[(onFirst >> i) & 1u];
      u += (u ? 2 : 0) + (int)strlen(words[i]);
    }
    if (used[0] <= STRIP_LINE_CHARS && used[1] <= STRIP_LINE_CHARS)
      return true;
  }
  return false;
}

// Every combination of the eight fault bits, the battery flag, the source
// states and SIM: the e-stop and the battery's word always whole, every line
// within its field, and every word whole whenever some layout fits them all
// (Codex review of group 4: a long battery word must not cut another fault).
void test_battery_word_is_never_cut()
{
  static const char *const FAULT_NAMES[] = {"OVERCURRENT", "OVERLOAD", "LOW V",      "BROWN-OUT",
                                            "HIGH V",      "E-STOP",   "SIM SUPPLY", BATTERY_FLAT};
  const uint8_t sources[] = {0, protocol::TELEMETRY_SOURCE_CONFLICT, protocol::TELEMETRY_USB_IN_CONTROL};
  int allWhole = 0, hiddenCases = 0;
  for (uint8_t source : sources)
    for (uint8_t sim : {(uint8_t)0, protocol::TELEMETRY_SIMULATED})
      for (uint8_t low : {(uint8_t)0, protocol::TELEMETRY_BATTERY_LOW})
        for (uint16_t faults = 0; faults < 256; faults++)
        {
          Inputs in = healthy();
          in.emergencyStop = (faults & protection::EMERGENCY_STOP) != 0;
          in.telemetry.flags = source | sim | low;
          in.telemetry.faults = faults;
          composePage(in, Page::Drive, view);
          assertStripFits();
          bool flat = (faults & protection::LOW_BATTERY) != 0;
          TEST_ASSERT_EQUAL(flat, stripHasWord(BATTERY_FLAT));
          TEST_ASSERT_EQUAL(!flat && low, stripHasWord(BATTERY_LOW));
          TEST_ASSERT_EQUAL(in.emergencyStop, stripHasWord("E-STOP"));
          if (flat || low)
            TEST_ASSERT_FALSE(stripHas("NO FAULTS"));

          const char *words[12];
          int n = 0;
          for (int i = 0; i < 8; i++)
            if (faults & (1u << i))
              words[n++] = FAULT_NAMES[i];
          if (!flat && low)
            words[n++] = BATTERY_LOW;
          if (source == protocol::TELEMETRY_SOURCE_CONFLICT)
            words[n++] = "SOURCE CONFLICT";
          if (source == protocol::TELEMETRY_USB_IN_CONTROL)
            words[n++] = "USB IN CONTROL";
          if (sim)
            words[n++] = "SIM";
          if (!someLayoutFits(words, n))
          {
            // Too many to show whole: the first in the strip's order (the
            // e-stop, the battery, the other faults by bit, the source,
            // SIM) whole, and "+N" ending the strip, N the number left out.
            hiddenCases++;
            const char *ordered[12];
            int m = 0;
            if (in.emergencyStop)
              ordered[m++] = "E-STOP";
            if (flat)
              ordered[m++] = BATTERY_FLAT;
            for (int i = 0; i < n; i++)
              if (strcmp(words[i], "E-STOP") != 0 && strcmp(words[i], BATTERY_FLAT) != 0 && !(words[i] == BATTERY_LOW))
                ordered[m++] = words[i];
            if (!flat && low)
            {
              // The warning goes right after the e-stop.
              int at = in.emergencyStop ? 1 : 0;
              for (int i = m; i > at; i--)
                ordered[i] = ordered[i - 1];
              ordered[at] = BATTERY_LOW;
              m++;
            }
            TEST_ASSERT_EQUAL_INT(n, m);
            char shown[StripWordsMax][STRIP_LINE_CHARS + 1];
            int k = stripWords(shown);
            TEST_ASSERT_EQUAL_CHAR('+', shown[k - 1][0]);
            TEST_ASSERT_EQUAL_INT(n - (k - 1), atoi(shown[k - 1] + 1));
            for (int i = 0; i < k - 1; i++)
              TEST_ASSERT_TRUE_MESSAGE(stripHasWord(ordered[i]), ordered[i]);
            continue;
          }
          allWhole++;
          for (int i = 0; i < n; i++)
            TEST_ASSERT_TRUE_MESSAGE(stripHasWord(words[i]), words[i]);
        }
  TEST_ASSERT_TRUE(allWhole > 2000); // most combinations fit whole
  TEST_ASSERT_TRUE(hiddenCases > 0);
}

// The e-stop, the flat battery and four supply faults with SIM still fit
// whole; with a source conflict instead they cannot, so the strip shows what
// fits whole and ends with "+1".
void test_strip_ends_with_the_count_of_hidden_words()
{
  Inputs in = healthy();
  in.emergencyStop = true;
  in.telemetry.faults = protection::EMERGENCY_STOP | protection::LOW_BATTERY | protection::OVERCURRENT |
                        protection::SUSTAINED_CURRENT | protection::UNDERVOLTAGE | protection::BROWNOUT;
  in.telemetry.flags = protocol::TELEMETRY_SIMULATED;
  composePage(in, Page::Drive, view);
  assertStripFits();
  for (const char *wd : {"E-STOP", BATTERY_FLAT, "OVERCURRENT", "OVERLOAD", "LOW V", "BROWN-OUT", "SIM"})
    TEST_ASSERT_TRUE_MESSAGE(stripHasWord(wd), wd);
  TEST_ASSERT_FALSE(stripHas("+"));

  in.telemetry.flags = protocol::TELEMETRY_SOURCE_CONFLICT;
  composePage(in, Page::Drive, view);
  assertStripFits();
  TEST_ASSERT_EQUAL_STRING("E-STOP  BATTERY FLAT - UNPLUG  LOW V", view.strip.lines[0]);
  TEST_ASSERT_EQUAL_STRING("OVERCURRENT  OVERLOAD  BROWN-OUT  +1", view.strip.lines[1]);
  TEST_ASSERT_FALSE(stripHasWord("SOURCE CONFLICT"));
  TEST_ASSERT_TRUE(view.strip.tone == Tone::Bad);
}

// The finding's case: the e-stop, the battery and four supply faults, all
// whole, which the greedy layout alone would cut (BROWN-OUT).
void test_battery_beside_four_faults_keeps_every_word_whole()
{
  Inputs in = healthy();
  in.emergencyStop = true;
  in.telemetry.faults = protection::EMERGENCY_STOP | protection::LOW_BATTERY | protection::OVERCURRENT |
                        protection::SUSTAINED_CURRENT | protection::UNDERVOLTAGE | protection::BROWNOUT;
  composePage(in, Page::Drive, view);
  assertStripFits();
  for (const char *wd : {"E-STOP", BATTERY_FLAT, "OVERCURRENT", "OVERLOAD", "LOW V", "BROWN-OUT"})
    TEST_ASSERT_TRUE_MESSAGE(stripHasWord(wd), wd);
  TEST_ASSERT_EQUAL_STRING("E-STOP  BATTERY FLAT - UNPLUG  LOW V", view.strip.lines[0]);
  TEST_ASSERT_EQUAL_STRING("OVERCURRENT  OVERLOAD  BROWN-OUT", view.strip.lines[1]);
}

// The bridge redraws a region only when its text or tone changes: the same
// battery telemetry composes the same strip and sensor line.
void test_same_battery_telemetry_composes_the_same_view()
{
  const uint8_t flags[] = {protocol::TELEMETRY_BATTERY_LOW, protocol::TELEMETRY_BATTERY_LOW, 0};
  const uint16_t faults[] = {0, protection::LOW_BATTERY, 0};
  for (int i = 0; i < 3; i++)
  {
    Inputs in = healthy();
    in.telemetry.flags = flags[i];
    in.telemetry.faults = faults[i];
    composePage(in, Page::Drive, view);
    Strip strip = view.strip;
    SensorLine sensors = view.drive.sensors;
    composePage(in, Page::Drive, view);
    for (int l = 0; l < STRIP_LINES; l++)
      TEST_ASSERT_EQUAL_STRING(strip.lines[l], view.strip.lines[l]);
    TEST_ASSERT_TRUE(strip.tone == view.strip.tone);
    TEST_ASSERT_EQUAL_STRING(sensors.text, view.drive.sensors.text);
    TEST_ASSERT_TRUE(sensors.tone == view.drive.sensors.tone);
  }
}

// --- the SD log (bridge-sd-log, status-display: SD log shown) -------------------------

using LogState = session_log::State;

static session_log::View logView(LogState state, uint32_t session = 0, uint32_t fileBytes = 0, uint32_t drops = 0)
{
  session_log::View v = {};
  v.state = state;
  v.session = session;
  v.fileBytes = fileBytes;
  v.drops = drops;
  return v;
}

// 2.4 MiB, rounded up to a whole byte.
constexpr uint32_t TWO_POINT_FOUR_MIB = (uint32_t)(24ull * 1024 * 1024 / 10) + 1;

// Every page's header mark and the link page's line for @p log.
static void assertLog(const session_log::View &log, bool mark, const char *line, Tone tone)
{
  Inputs in = healthy();
  in.log = log;
  for (Page p : {Page::Drive, Page::Power, Page::Link})
  {
    composePage(in, p, view);
    TEST_ASSERT_EQUAL(mark, view.header.recording);
  }
  composePage(in, Page::Link, view);
  TEST_ASSERT_EQUAL_STRING(line, view.link.log.text);
  TEST_ASSERT_TRUE(view.link.log.tone == tone);
}

// The strip of @p in on @p page, without the log and with @p log.
static void assertStripUnchanged(Inputs in, const session_log::View &log)
{
  for (Page p : {Page::Drive, Page::Power, Page::Link})
  {
    in.log = logView(LogState::NoCard);
    composePage(in, p, view);
    Strip without = view.strip;
    in.log = log;
    composePage(in, p, view);
    TEST_ASSERT_TRUE(view.strip.tone == without.tone);
    for (int i = 0; i < STRIP_LINES; i++)
      TEST_ASSERT_EQUAL_STRING(without.lines[i], view.strip.lines[i]);
  }
}

static session_log::View everyLogState(int i)
{
  switch (i)
  {
  case 0:
    return logView(LogState::NoCard);
  case 1:
    return logView(LogState::Recording, 13, TWO_POINT_FOUR_MIB, 0);
  case 2:
    return logView(LogState::Recording, 13, TWO_POINT_FOUR_MIB, 25);
  case 3:
    return logView(LogState::Full, 13, 0, 0);
  case 4:
    return logView(LogState::CardError, 13, 0, 0);
  default:
    return logView(LogState::NamesUsedUp, 999999, 0, 0);
  }
}
constexpr int LOG_STATES = 6;

void test_sd_log_no_card()
{
  assertLog(logView(LogState::NoCard), false, "SD NONE", Tone::Muted);
  assertStripUnchanged(healthy(), logView(LogState::NoCard));
  // Nothing in the warning or fault tone because of the log: the healthy
  // strip still says so.
  Inputs in = healthy();
  composePage(in, Page::Link, view);
  TEST_ASSERT_TRUE(stripHas("NO FAULTS"));
  TEST_ASSERT_TRUE(view.strip.tone == Tone::Good);
}

void test_sd_log_recording()
{
  assertLog(logView(LogState::Recording, 13, TWO_POINT_FOUR_MIB, 0), true, "SD 000013 2.4M", Tone::Good);
  assertStripUnchanged(healthy(), logView(LogState::Recording, 13, TWO_POINT_FOUR_MIB, 0));
  // The size in MiB with one decimal, cut, from an empty file to the limit.
  assertLog(logView(LogState::Recording, 1, 0, 0), true, "SD 000001 0.0M", Tone::Good);
  assertLog(logView(LogState::Recording, 999999, session_log::MAX_FILE_BYTES - 1, 0), true, "SD 999999 63.9M",
            Tone::Good);
}

void test_sd_log_full_card()
{
  assertLog(logView(LogState::Full, 13), false, "SD FULL", Tone::Warn);
  assertStripUnchanged(healthy(), logView(LogState::Full, 13));
}

void test_sd_log_records_dropped()
{
  assertLog(logView(LogState::Recording, 13, TWO_POINT_FOUR_MIB, 25), true, "SD 000013 DROP 25", Tone::Warn);
  assertLog(logView(LogState::Recording, 13, TWO_POINT_FOUR_MIB, 1), true, "SD 000013 DROP 1", Tone::Warn);
  assertLog(logView(LogState::Recording, 13, TWO_POINT_FOUR_MIB, 99), true, "SD 000013 DROP 99", Tone::Warn);
  // More than fit beside the session number: the number alone, every digit
  // up to the line's 999999999.
  assertLog(logView(LogState::Recording, 13, TWO_POINT_FOUR_MIB, 100), true, "SD DROP 100", Tone::Warn);
  assertLog(logView(LogState::Recording, 13, TWO_POINT_FOUR_MIB, 612), true, "SD DROP 612", Tone::Warn);
  assertLog(logView(LogState::Recording, 999999, TWO_POINT_FOUR_MIB, 999999999), true, "SD DROP 999999999", Tone::Warn);
  assertLog(logView(LogState::Recording, 13, TWO_POINT_FOUR_MIB, UINT32_MAX), true, "SD DROP 999999999", Tone::Warn);
  assertStripUnchanged(healthy(), logView(LogState::Recording, 13, TWO_POINT_FOUR_MIB, 25));
}

void test_sd_log_card_error_and_names_used_up()
{
  assertLog(logView(LogState::CardError, 13), false, "SD ERROR", Tone::Warn);
  assertStripUnchanged(healthy(), logView(LogState::CardError, 13));
  assertLog(logView(LogState::NamesUsedUp, 999999), false, "SD NAMES USED", Tone::Warn);
  assertStripUnchanged(healthy(), logView(LogState::NamesUsedUp, 999999));
}

// A strip full of faults (every fault, the e-stop, the battery, the source
// conflict and the simulation, more than it holds, so it ends with +N) is the
// same in every log state: the log never takes a fault's place in it.
void test_sd_log_never_changes_a_full_strip()
{
  Inputs in = healthy();
  in.emergencyStop = true;
  in.telemetry.faults = 0xFFFF;
  in.telemetry.flags = protocol::TELEMETRY_SOURCE_CONFLICT | protocol::TELEMETRY_SIMULATED;
  composePage(in, Page::Drive, view);
  TEST_ASSERT_EQUAL_STRING("E-STOP  BATTERY FLAT - UNPLUG  LOW V", view.strip.lines[0]);
  TEST_ASSERT_EQUAL_STRING("OVERCURRENT  OVERLOAD  BROWN-OUT  +12", view.strip.lines[1]);
  for (int i = 0; i < LOG_STATES; i++)
    assertStripUnchanged(in, everyLogState(i));
  in.telemetryFresh = false;
  for (int i = 0; i < LOG_STATES; i++)
    assertStripUnchanged(in, everyLogState(i));
}

// The setup screen's log line is the link page's, in text and tone, in every
// log state, and the other setup lines are as without logging.
void test_sd_log_on_the_setup_screen()
{
  Line without[LINE_COUNT];
  composeSetup(setupHealthy(), without);
  TEST_ASSERT_EQUAL_STRING("SD NONE", without[LINE_COUNT - 1].text);
  for (int i = 0; i < LOG_STATES; i++)
  {
    session_log::View log = everyLogState(i);
    SetupInputs s = setupHealthy();
    s.log = log;
    composeSetup(s, out);
    Inputs in = healthy();
    in.log = log;
    composePage(in, Page::Link, view);
    TEST_ASSERT_EQUAL_STRING(view.link.log.text, out[LINE_COUNT - 1].text);
    TEST_ASSERT_TRUE(view.link.log.tone == out[LINE_COUNT - 1].tone);
    for (int l = 0; l < LINE_COUNT - 1; l++)
    {
      TEST_ASSERT_EQUAL_STRING(without[l].text, out[l].text);
      TEST_ASSERT_TRUE(without[l].tone == out[l].tone);
    }
    assertSetupLinesFit();
  }
}

// The log line's longest texts fill, and never pass, a setup line.
void test_sd_log_longest_lines_fit()
{
  const session_log::View widest[] = {
      logView(LogState::Recording, 999999, session_log::MAX_FILE_BYTES - 1, 0),
      logView(LogState::Recording, 999999, UINT32_MAX, 0), // beyond any file: still cut to the line
      logView(LogState::Recording, 999999, 0, 99),
      logView(LogState::Recording, 999999, 0, UINT32_MAX),
      logView(LogState::Recording, UINT32_MAX, UINT32_MAX, UINT32_MAX),
      logView(LogState::NamesUsedUp, 999999),
  };
  for (const session_log::View &log : widest)
  {
    char text[SETUP_LINE_CHARS + 1];
    Tone tone;
    logLine(log, text, tone);
    TEST_ASSERT_TRUE_MESSAGE(strlen(text) <= (size_t)SETUP_LINE_CHARS, text);
    TEST_ASSERT_TRUE_MESSAGE(textWidthPx(text) <= SETUP_TEXT_WIDTH_PX, text);
    TEST_ASSERT_TRUE_MESSAGE(strlen(text) <= (size_t)TEXT_CHARS, text);
  }
  char text[SETUP_LINE_CHARS + 1];
  Tone tone;
  logLine(logView(LogState::Recording, 13, 0, 25), text, tone);
  TEST_ASSERT_EQUAL_INT(SETUP_LINE_CHARS, (int)strlen(text));
}

int main()
{
  UNITY_BEGIN();
  RUN_TEST(test_healthy_header_and_strip);
  RUN_TEST(test_playing_gesture_replaces_the_gait);
  RUN_TEST(test_every_mode_and_gait_fits_the_header);
  RUN_TEST(test_undervoltage_is_named_on_every_page);
  RUN_TEST(test_emergency_stop_on_another_page);
  RUN_TEST(test_robot_e_stop_fault_is_named_once);
  RUN_TEST(test_every_fault_and_source_combination_is_named_and_fits);
  RUN_TEST(test_usb_in_control_warns_and_conflict_is_bad);
  RUN_TEST(test_link_lost_on_every_page_hides_robot_values);
  RUN_TEST(test_drive_page_values_and_bars);
  RUN_TEST(test_held_extremes_mark_the_bars);
  RUN_TEST(test_bars_clamp_to_their_scale);
  RUN_TEST(test_sensors_shown_only_when_available);
  RUN_TEST(test_power_page_shows_the_windows_extremes);
  RUN_TEST(test_power_trace_scales_have_a_minimum);
  RUN_TEST(test_power_trace_span_stays_within_range);
  RUN_TEST(test_power_page_hides_newest_values_once_the_link_is_lost);
  RUN_TEST(test_power_page_without_history);
  RUN_TEST(test_healthy_link_rates);
  RUN_TEST(test_rejected_frames_warn);
  RUN_TEST(test_robot_rates_need_fresh_telemetry_at_both_ends);
  RUN_TEST(test_setup_screen_shows_every_item);
  RUN_TEST(test_setup_screen_states);
  RUN_TEST(test_every_setup_line_fits_at_the_widest);
  RUN_TEST(test_setup_e_stop_line_from_the_robots_fault);
  RUN_TEST(test_setup_screen_cuts_overlong_text);
  RUN_TEST(test_wifi_drive_header_names_the_handheld_state);
  RUN_TEST(test_wifi_drive_shows_no_stick_mode);
  RUN_TEST(test_wifi_drive_link_page_shows_the_network_to_join);
  RUN_TEST(test_every_wifi_drive_line_fits_its_field);
  RUN_TEST(test_longest_texts_reach_their_limits);
  RUN_TEST(test_simulation_is_named_on_every_page);
  RUN_TEST(test_simulation_needs_fresh_telemetry);
  RUN_TEST(test_simulation_supply_fault_is_named_beside_sim);
  RUN_TEST(test_sim_beside_each_fault_and_source_state_fits);
  RUN_TEST(test_pages_without_the_simulation_flag_are_unchanged);
  RUN_TEST(test_stopped_body_hides_the_mode_in_the_header);
  RUN_TEST(test_stopped_body_hides_a_gesture_and_needs_fresh_telemetry);
  RUN_TEST(test_same_stopped_telemetry_composes_the_same_view);
  RUN_TEST(test_setup_screen_shows_a_stopped_body);
  RUN_TEST(test_supply_values_by_band);
  RUN_TEST(test_power_values_by_band);
  RUN_TEST(test_battery_shown_first_on_the_sensor_line);
  RUN_TEST(test_window_peak_shows_as_max_and_in_the_trace);
  RUN_TEST(test_three_frames_between_updates_count_in_one_sample);
  RUN_TEST(test_drive_bar_mark_takes_an_extreme_between_updates);
  RUN_TEST(test_battery_flat_and_low_are_named_on_every_page_in_their_tones);
  RUN_TEST(test_no_battery_measurement_shows_batt_off_and_no_strip_word);
  RUN_TEST(test_battery_names_fit_beside_the_e_stop);
  RUN_TEST(test_battery_word_is_never_cut);
  RUN_TEST(test_battery_beside_four_faults_keeps_every_word_whole);
  RUN_TEST(test_strip_ends_with_the_count_of_hidden_words);
  RUN_TEST(test_same_battery_telemetry_composes_the_same_view);
  RUN_TEST(test_sd_log_no_card);
  RUN_TEST(test_sd_log_recording);
  RUN_TEST(test_sd_log_full_card);
  RUN_TEST(test_sd_log_records_dropped);
  RUN_TEST(test_sd_log_card_error_and_names_used_up);
  RUN_TEST(test_sd_log_never_changes_a_full_strip);
  RUN_TEST(test_sd_log_on_the_setup_screen);
  RUN_TEST(test_sd_log_longest_lines_fit);
  return UNITY_END();
}
