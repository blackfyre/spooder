#include "link.h"

#include <Arduino.h>
#include <driver/gpio.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sd_log.h"
#include "session_log/producer.h"
#include "setup/portal_controller.h"
#include "wifi_drive/relay_queue.h"

namespace robot_link
{

constexpr uint32_t BAUD = 115200;
// The robot sends whole frames back to back, so a gap this long in received
// bytes never falls inside a frame: an incomplete candidate is a false start.
constexpr uint32_t RX_IDLE_MS = 10;
// More than one command period of bytes at full line rate (about 230 bytes
// per 20 ms), with room for a late link task.
constexpr int RX_BUFFER_SIZE = 1024;

// Test-only build setting (bridge-sd-log, design: Assumptions recorded after
// review): every CORRUPT_TEST_PERIOD_MS, at a poll where the decoder holds no
// partial frame, push a copy of the last suitable accepted frame with one CRC
// byte inverted (session_log::corruptedCopy) into the decoder before draining
// the UART, so the SD log's rejected count must rise by one and no frame may
// be logged twice.
#ifndef SD_LOG_CORRUPT_TEST
#define SD_LOG_CORRUPT_TEST 0
#endif
#if SD_LOG_CORRUPT_TEST
constexpr uint32_t CORRUPT_TEST_PERIOD_MS = 10000;
static uint8_t corrupted[protocol::MAX_FRAME_SIZE];
static int corruptedLength;
static uint32_t lastInjectionMs;
#endif

static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
// Shared with the boot path's tasks, guarded by lock.
static gamepad_mapping::Desired desired;
static protocol::Telemetry telemetry;
static bool haveTelemetry;
static uint32_t telemetryAtMs;
static uint32_t validFrames;
static uint32_t discardedFrames;
static bool haveReport;
static uint32_t reportAtMs;
static protocol::CalibrationReport report;
static supply_band::Limits supplyLimits;
// Every telemetry frame's window extremes, until status(true) takes them: for
// the power history and for the drive bars' held extremes.
static window_extremes::Accumulator historyExtremes;
static window_extremes::Accumulator peakExtremes;
// The longest interval between consecutive command frames since the last
// takeLongestCommandIntervalMs(), in ticks.
static TickType_t longestInterval;
// The boot mode: set by start() before the task starts and never changed
// afterwards, so it needs no lock.
static drive_mode::Mode mode;
// Setup mode only.
static portal_controller::Controller portal;
static calibration_sync::Sync calibration;
// WiFi drive only.
static handheld_controller::Controller handheld;
static relay_queue::Queue relay;

// Owned by the link task.
static protocol::Decoder decoder;
static protocol::RxGap rxGap;
static bool haveLastSend;
static TickType_t lastSend;

// WiFi drive relays every frame the link decodes to the handheld.
static bool relays()
{
  switch (mode)
  {
  case drive_mode::Mode::Setup:
    return false;
  case drive_mode::Mode::Wifi:
    return true;
  }
  abort(); // unreachable: every mode is named above; no fallback mode
}

// Setup mode sends the portal's calibration edits and follows the reports.
static bool syncsCalibration()
{
  switch (mode)
  {
  case drive_mode::Mode::Wifi:
    return false;
  case drive_mode::Mode::Setup:
    return true;
  }
  abort(); // unreachable: every mode is named above; no fallback mode
}

// The emergency stop the command frames carry (handheld_controller::
// commandStop). The one place the link computes it, for the frames and for
// status(), so both read the same rule. Call with the lock held.
static bool commandedStop()
{
  return handheld_controller::commandStop(mode, handheld);
}

static void initialDesired()
{
  desired = {};
  desired.mode = RequestedMode::Sleep;
  desired.speed = START_SPEED;
  desired.gait = gamepad_mapping::START_GAIT;
  desired.controllerConnected = false;
}

static void sendCommand(uint8_t seq)
{
  portENTER_CRITICAL(&lock);
  // In setup mode the portal's heartbeat is judged here, every period, so a
  // stalled web server cannot keep the controller connected; in WiFi drive
  // the handheld's liveness, so a stalled UDP task cannot either. The time
  // is taken inside the lock, so no poll or datagram can be stamped after it.
  switch (mode)
  {
  case drive_mode::Mode::Setup:
    desired = portal_controller::desired(portal, millis());
    break;
  case drive_mode::Mode::Wifi:
    desired = handheld_controller::desired(handheld, millis());
    break;
  }
  protocol::Command c = gamepad_mapping::toCommand(desired, commandedStop());
  portEXIT_CRITICAL(&lock);
  uint8_t frame[protocol::MAX_FRAME_SIZE];
  int n = protocol::encodeCommand(c, seq, frame);
  // The TX buffer holds many frames, so this never waits.
  Serial1.write(frame, n);
  // The send's tick, once the frame is in the UART's hands, so a delay
  // anywhere before (the lock, encoding, the write) counts: the interval
  // between consecutive command frames, on the clock xTaskDelayUntil
  // schedules them by.
  TickType_t sentAt = xTaskGetTickCount();
  if (haveLastSend)
  {
    portENTER_CRITICAL(&lock);
    if (sentAt - lastSend > longestInterval)
      longestInterval = sentAt - lastSend;
    portEXIT_CRITICAL(&lock);
  }
  haveLastSend = true;
  lastSend = sentAt;
  // The bytes just written, to the SD log (never waits; nothing while no
  // file is open).
  sd_log::offerSent(frame, n, millis());
}

// Setup mode: at most one calibration set per period, after the command.
static void sendCalibration(uint8_t seq, uint32_t now)
{
  protocol::CalibrationSet set;
  portENTER_CRITICAL(&lock);
  bool due = calibration_sync::next(calibration, now, set);
  portEXIT_CRITICAL(&lock);
  if (!due)
    return;
  uint8_t frame[protocol::MAX_FRAME_SIZE];
  int n = protocol::encodeCalibrationSet(set, seq, frame);
  Serial1.write(frame, n);
  sd_log::offerSent(frame, n, millis());
}

// Hands every complete frame in the decoder to the other tasks' side of the lock.
static void takeFrames(uint32_t now)
{
  protocol::Frame f;
  while (decoder.next(f))
  {
    // Every accepted frame, with the poll's time, to the SD log (never
    // waits; outside the lock).
    sd_log::offerReceived(decoder.frameBytes(), decoder.frameLength(), now);
#if SD_LOG_CORRUPT_TEST
    // Only a copy the decoder rejects exactly once (no start marker inside).
    uint8_t copy[protocol::MAX_FRAME_SIZE];
    if (session_log::corruptedCopy(decoder.frameBytes(), decoder.frameLength(), copy))
    {
      for (int i = 0; i < decoder.frameLength(); i++)
        corrupted[i] = copy[i];
      corruptedLength = decoder.frameLength();
    }
#endif
    if (relays())
    {
      // Every valid frame, byte for byte, while a session is live. A full
      // relay drops the frame (counted): this never waits.
      portENTER_CRITICAL(&lock);
      relay_queue::relayFor(relay, handheld, millis(), decoder.frameBytes(), decoder.frameLength());
      portEXIT_CRITICAL(&lock);
    }
    if (f.type == protocol::FrameType::Telemetry)
    {
      portENTER_CRITICAL(&lock);
      telemetry = f.telemetry;
      haveTelemetry = true;
      telemetryAtMs = now;
      window_extremes::fold(historyExtremes, f.telemetry);
      window_extremes::fold(peakExtremes, f.telemetry);
      portEXIT_CRITICAL(&lock);
    }
    else if (f.type == protocol::FrameType::CalibrationReport)
    {
      portENTER_CRITICAL(&lock);
      report = f.calibrationReport;
      haveReport = true;
      reportAtMs = now;
      if (syncsCalibration())
        calibration_sync::onReport(calibration, f.calibrationReport);
      portEXIT_CRITICAL(&lock);
    }
    else if (f.type == protocol::FrameType::Diagnostics)
    {
      // Only its protection limits, for the supply bands.
      portENTER_CRITICAL(&lock);
      supplyLimits = supply_band::fromDiagnostics(f.diagnostics);
      portEXIT_CRITICAL(&lock);
    }
    // Pose frames arrive too (the robot sends them on every link); the
    // decoder counts them as accepted. In WiFi drive the relay above
    // forwards them with every other frame; otherwise they are ignored.
  }
}

static void receive()
{
  uint32_t now = millis();
  if (relays())
  {
    // Before the drain: the bytes waiting arrived since the previous poll.
    portENTER_CRITICAL(&lock);
    relay_queue::beginPoll(relay, handheld, millis());
    portEXIT_CRITICAL(&lock);
  }
#if SD_LOG_CORRUPT_TEST
  if (corruptedLength > 0 && decoder.pending() == 0 && now - lastInjectionMs >= CORRUPT_TEST_PERIOD_MS)
  {
    lastInjectionMs = now;
    int n = corruptedLength; // takeFrames below may replace the copy
    uint8_t bad[protocol::MAX_FRAME_SIZE];
    for (int i = 0; i < n; i++)
      bad[i] = corrupted[i];
    for (int i = 0; i < n; i++)
    {
      decoder.push(bad[i]);
      takeFrames(now);
    }
  }
#endif
  int avail = Serial1.available();
  bool idle = protocol::update(rxGap, avail > 0, now, RX_IDLE_MS);
  // Decode after every byte: the decoder holds one frame at most, and a poll
  // can bring a telemetry frame and a calibration report together.
  while (avail-- > 0)
  {
    decoder.push((uint8_t)Serial1.read());
    takeFrames(now);
  }
  if (idle)
  {
    decoder.idle();
    takeFrames(now);
  }

  portENTER_CRITICAL(&lock);
  if (relays())
    relay_queue::endPoll(relay, decoder.pending() == 0);
  validFrames = decoder.validFrames();
  discardedFrames = decoder.discardedFrames();
  portEXIT_CRITICAL(&lock);
  // At every poll; the sampler records them on change, at most once a second.
  sd_log::offerCounts(decoder.validFrames(), decoder.discardedFrames(), now);
}

static void linkTask(void *)
{
  uint8_t seq = 0;
  TickType_t wake = xTaskGetTickCount();
  for (;;)
  {
    sendCommand(seq++);
    if (syncsCalibration())
      sendCalibration(seq++, millis());
    receive();
    // Fixed-rate: a late wake-up does not shift later frames.
    xTaskDelayUntil(&wake, pdMS_TO_TICKS(COMMAND_PERIOD_MS));
  }
}

static void startTask()
{
  initialDesired();
  Serial1.setTxBufferSize(256);
  Serial1.setRxBufferSize(RX_BUFFER_SIZE);
  Serial1.begin(BAUD, SERIAL_8N1, RX_PIN, TX_PIN);
  // An unconnected or unpowered robot leaves RX floating: the pull-up keeps
  // it idle (high) instead of decoding noise. The Arduino core (3.3) already
  // enables it in begin(); set here with ESP-IDF's call so it does not rest on
  // that default. Never pinMode(): it would detach the pin from the UART.
  gpio_pullup_en((gpio_num_t)RX_PIN);
  // Above the screen task (priority 1) and the UDP task (priority 2), so
  // neither redraws nor datagrams can delay frames; pinned to their core,
  // leaving core 0 to WiFi and lwIP.
  xTaskCreatePinnedToCore(linkTask, "link", 4096, nullptr, 5, nullptr, ARDUINO_RUNNING_CORE);
}

void start(drive_mode::Mode bootMode)
{
  mode = bootMode;
  startTask();
}

uint32_t takeLongestCommandIntervalMs()
{
  portENTER_CRITICAL(&lock);
  TickType_t longest = longestInterval;
  longestInterval = 0;
  portEXIT_CRITICAL(&lock);
  return (uint32_t)pdTICKS_TO_MS(longest);
}

Status status(bool takeExtremes)
{
  Status s = {};
  portENTER_CRITICAL(&lock);
  uint32_t nowMs = millis();
  s.telemetryFresh = haveTelemetry && nowMs - telemetryAtMs <= TELEMETRY_TIMEOUT_MS;
  s.telemetryAgeMs = haveTelemetry ? nowMs - telemetryAtMs : 0;
  s.telemetry = telemetry;
  s.emergencyStop = commandedStop();
  s.validFrames = validFrames;
  s.discardedFrames = discardedFrames;
  s.haveReport = haveReport;
  s.reportAtMs = reportAtMs;
  s.report = report;
  s.supplyLimits = supplyLimits;
  if (takeExtremes)
  {
    s.historyTake = window_extremes::take(historyExtremes);
    s.peakTake = window_extremes::take(peakExtremes);
  }
  portEXIT_CRITICAL(&lock);
  return s;
}

void portalPoll()
{
  portENTER_CRITICAL(&lock);
  portal_controller::poll(portal, millis());
  portEXIT_CRITICAL(&lock);
}

bool portalRequestMode(RequestedMode requested)
{
  portENTER_CRITICAL(&lock);
  bool taken = portal_controller::requestMode(portal, requested, millis());
  portEXIT_CRITICAL(&lock);
  return taken;
}

void portalRequestClear()
{
  portENTER_CRITICAL(&lock);
  portal_controller::requestClear(portal, millis());
  portEXIT_CRITICAL(&lock);
}

bool portalChange(int joint, calibration_sync::Field field, int32_t value, bool relative)
{
  portENTER_CRITICAL(&lock);
  // Like the mode buttons, an edit comes from an open page: it counts as a
  // poll.
  portal_controller::poll(portal, millis());
  bool changed = calibration_sync::change(calibration, joint, field, value, relative);
  portEXIT_CRITICAL(&lock);
  return changed;
}

void portalView(PortalView &out)
{
  portENTER_CRITICAL(&lock);
  uint32_t nowMs = millis();
  // Judged on a copy, so a view has no effect on the frames.
  portal_controller::Controller c = portal;
  out.connected = portal_controller::connected(c, nowMs);
  out.desired = portal_controller::desired(c, nowMs);
  out.sync = calibration;
  portEXIT_CRITICAL(&lock);
}

// --- WiFi drive ----------------------------------------------------------------

handheld_controller::Outcome handheldAccept(const uint8_t *datagram, int length, handheld_controller::Sender sender)
{
  portENTER_CRITICAL(&lock);
  // Stamped inside the lock, where the link task judges liveness against a
  // time it also takes there: a stamp taken before the lock could be older
  // than a judgement made in between, and end a session the datagram keeps
  // live. The UDP task calls this as soon as recvfrom returns.
  handheld_controller::Outcome o = handheld_controller::accept(handheld, datagram, length, sender, millis());
  portEXIT_CRITICAL(&lock);
  return o;
}

uint32_t handheldReadDelayMs(uint32_t nowMs)
{
  portENTER_CRITICAL(&lock);
  uint32_t delayMs = handheld_controller::readDelayMs(handheld, nowMs);
  portEXIT_CRITICAL(&lock);
  return delayMs;
}

int handheldTakeRelay(uint8_t *out, handheld_controller::Sender &to)
{
  portENTER_CRITICAL(&lock);
  int n = relay_queue::takeFor(relay, handheld, millis(), out, to);
  portEXIT_CRITICAL(&lock);
  return n;
}

void handheldView(HandheldView &out)
{
  portENTER_CRITICAL(&lock);
  uint32_t nowMs = millis();
  // Judged on a copy, so a view has no effect on the frames or the relay.
  handheld_controller::Controller c = handheld;
  out.state = handheld_controller::state(c, nowMs);
  out.desired = handheld_controller::desired(c, nowMs);
  for (int i = 0; i < handheld_controller::OUTCOME_COUNT; i++)
    out.counts[i] = handheld_controller::count(c, (handheld_controller::Outcome)i);
  out.relayDropped = relay_queue::dropped(relay);
  portEXIT_CRITICAL(&lock);
}

} // namespace robot_link
