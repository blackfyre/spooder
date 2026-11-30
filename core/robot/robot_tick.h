#ifndef ROBOT_TICK_H
#define ROBOT_TICK_H

// One tick of the robot's 20 ms control loop, shared by the Servo 2040
// firmware and the virtual robot (tools/virtual-robot). Hardware-free:
// compiled for the board and for host tests.
//
// Per tick, in this order:
//   decode the bytes each link received, arbitrate (or take the serial keys)
//   the power reading folded into the supply window (restarted on entering
//   bench simulation)
//   the battery guard step with the battery reading and the previous tick's
//   run state
//   protection step with the power reading and the guard's result; inhibit
//   output unless allowed; the guard's warning, state and start gate read
//   with this step's faults
//   the stale rule, then the supervisor (with the battery start gate): stop
//   or (re)start the body
//   calibration sets from both links (only in Calibrate with output allowed)
//   applied calibration follows the requested table at the rate limit
//   body step with the applied offsets; servo output
//   status LEDs
//   every second tick: telemetry and then the diagnostics, on both links; on
//   the tick between, the pose, on both links; calibration reports when due
//   once a second (or on request in --serial builds): the status line
// Battery protection logs its configuration on the first tick, the low-battery
// fault with the averaged pack voltage, the warning's start and end, and a
// start the gate refuses (at most once a second); telemetry carries the
// warning as TELEMETRY_BATTERY_LOW.
// Bench simulation (Inputs::bench) sets the telemetry flag, feeds protection's
// simulation supply fault, overlays LED 5, names itself on the status line and
// logs its entry or refusal; on entry, the body waits for a new request.
// Before all of it, on the first tick and on each tick that sees a USB host
// connect: the build banner, `spooder robot: build <identity>`.
//
// The adapter (firmware main.cpp, the virtual robot) reads the link bytes and
// the power reading, calls tick(), and implements Hardware: the tick calls it
// where the loop drives servo output, the LEDs, the links and debug text.
#include <float.h>
#include <stdint.h>
#include "movement/body.h"
#include "movement/joint_calibration.h"
#include "movement/movement_command.h"
#include "protection/battery_guard.h"
#include "protection/protection.h"
#include "protection/supervisor.h"
#include "protocol/link_receiver.h"
#include "protocol/protocol.h"
#include "status/led_pattern.h"

namespace robot_tick
{

// Control loop period. Movement advances by elapsed time, so this is a target,
// not a hard deadline.
constexpr uint32_t LOOP_PERIOD_MS = 20;
// The status line, at most this often (unless asked for).
constexpr uint32_t STATUS_PERIOD_MS = 1000;
// Telemetry, then the diagnostics, on every link on tick 0 of this round; the
// pose on every link on tick 1, so it never shares a tick's transmit buffer
// with them.
constexpr int TELEMETRY_EVERY_TICKS = 2; // 40 ms
// Legs switched on per tick once servo output switches on, so the servos'
// start surges do not coincide: legs 1-2, then 3-4, then 5-6.
constexpr int SWITCH_ON_LEGS_PER_TICK = 2;
// Longest debug text line, including the newline.
constexpr int MAX_LOG_LINE = 192;
// A start the battery gate refuses is reported at most this often.
constexpr uint32_t BATTERY_REFUSAL_REPORT_MS = 1000;

enum class Link : uint8_t
{
  Bridge, // UART1, the gamepad bridge
  Usb,    // a computer on the USB port, sharing it with the debug text
};
constexpr int LINK_COUNT = 2;

// Where the operator's input comes from: the links (default builds), or the
// USB serial console keys (--serial bring-up builds; no frames at all).
enum class InputMode : uint8_t
{
  Links,
  Serial,
};

// The serial keys' input for one tick (see serial_commands).
struct SerialInput
{
  MovementCommand command; // stamped with the time it was read
  uint32_t requestSeq;     // advances on every mode key
  bool clearFaults;
  bool printReadings;
};

// A bench simulation transition, reported once by bench_sim on the tick it
// happens; the tick logs it.
enum class BenchEvent : uint8_t
{
  None,
  Entered,
  RefusedSupply, // a servo supply was measured since start-up
  RefusedUsb,    // no USB host enumerated the board, or it suspended it
};

// The bench simulation's state for one tick (core/robot/bench_sim); all zero
// outside it (the virtual robot, live mode).
struct BenchInputs
{
  bool simulated;   // TELEMETRY_SIMULATED in every telemetry frame
  bool supplyFault; // a real servo supply measured in simulation: latches SIMULATION_SUPPLY
  led_pattern::Bench indication;
  BenchEvent event;
};

struct Inputs
{
  // InputMode::Links: the bytes each link received since the previous tick,
  // in arrival order. None means the line was quiet for a whole tick.
  const uint8_t *bytes[LINK_COUNT];
  int byteCount[LINK_COUNT];
  // InputMode::Serial.
  SerialInput serial;
  protection::Reading power;
  // The battery (pack) voltage, the measured one in bench simulation too;
  // absent when the build measures no battery.
  protection::BatteryReading battery;
  // The working time of the previous tick() call, in microseconds, as the
  // caller measured it (0 when not measured).
  uint32_t previousTickUs;
  // A host has the USB console open (sampled once per tick): the build
  // banner is logged again on each tick that sees it connect.
  bool usbConnected;
  // Bench simulation; in simulation, power is the modelled supply's reading.
  BenchInputs bench;
};

// What the tick drives. Every call happens from inside tick().
class Hardware
{
public:
  // While inhibited (protection), no output may produce a pulse.
  virtual void setInhibited(bool inhibited) = 0;
  // Output off immediately: the body has stopped.
  virtual void stopServos() = 0;
  // One movement step: every joint the body has set, through the applied table.
  // Only legs below @p legsOn may produce pulses (switch-on in groups).
  virtual void applyServos(const body::BodyState &body, const joint_calibration::Table &applied, int legsOn) = 0;
  virtual bool servosOn() = 0;
  // The last pulse set per output, in µs (servo output order; 0 = never set).
  virtual const uint16_t *servoPulses() = 0;
  virtual void showLeds(const led_pattern::State &state) = 0;
  // Sends a frame whole or not at all, without waiting.
  // @return whether it was sent (the sequence number and report schedule
  // advance only then)
  virtual bool sendFrame(Link link, const uint8_t *frame, int length) = 0;
  // One line of debug text, printable ASCII ending in '\n'.
  virtual void log(const char *line) = 0;

protected:
  ~Hardware() = default;
};

// One link's protocol endpoint: decoder, receiver and transmit sequence.
struct LinkEndpoint
{
  protocol::Decoder decoder;
  link_receiver::Receiver receiver;
  uint8_t txSeq = 0;
  link_receiver::ReportSchedule reports;
};

struct RobotState
{
  InputMode inputMode = InputMode::Links;
  float tripCurrentA = 0; // for the LED load bar
  float sustainedCurrentA = 0;

  body::BodyState body = {};
  protection::State protection = {};
  protection::Supervisor supervisor;
  // Battery (pack) protection; init() sets its limits.
  protection::BatteryGuard battery = {};
  bool batteryWarning = false;       // the warning as last reported (raised or ended)
  bool batteryRefusalLogged = false; // a refused start has been reported since init
  uint32_t batteryRefusalLogMs = 0;  // when the last refused start was reported
  // Requested: the latest accepted calibration (what reports show). Applied:
  // what the IK and servo output use, following requested at a bounded rate.
  // Both start from the compiled defaults; live changes last until restart.
  joint_calibration::Table requested = {};
  joint_calibration::Table applied = {};

  LinkEndpoint links[LINK_COUNT];
  link_receiver::Arbiter arbiter;
  link_receiver::Source lastSource = link_receiver::Source::None;
  // The bridge link's state for telemetry (TELEMETRY_BRIDGE_* flags).
  uint8_t bridgeFlags = 0;

  // The servo profile's joint speed budget, which movement keeps to, and its
  // rated no-load speed, which the output rate backstop never exceeds.
  // init() sets both from the build's profile.
  float jointBudgetDegPerS = 0;
  float backstopDegPerS = 0;
  bool profileAnnounced = false; // the start-up line naming the profile
  // The build identity the banner names (init() sets it), and whether the
  // previous tick saw a USB host connected.
  const char *buildId = "unknown";
  bool usbConnected = false;

  // Output rate backstop: the angles last handed to the servos, per leg
  // whether that is known since output switched on, and how often (ticks)
  // a joint was held back, with the joint furthest behind since the last
  // report.
  kinematics::JointAngles outputAngles[kinematics::LEG_COUNT] = {};
  bool outputKnown[kinematics::LEG_COUNT] = {};
  // Legs released since servo output switched on (SWITCH_ON_LEGS_PER_TICK
  // more per tick).
  int legsOn = 0;
  uint32_t backstopTicks = 0;
  uint32_t backstopReported = 0;
  float backstopWorstDeg = 0;
  int backstopWorstJoint = -1; // servo output order

  // Diagnostics over the current telemetry window: the smallest motion
  // share, and the tick working times. A tick's working time is known only
  // in the next tick, so each tick adds the previous tick's time and motion
  // share together, and a window covers the same two ticks for both.
  float previousMotionShare = 1;
  float windowMotionShare = 1;
  uint32_t windowTickMaxUs = 0;
  uint32_t windowTickSumUs = 0;
  uint32_t windowTicks = 0;
  // The supply window: the lowest voltage and the highest current of the
  // power readings since the previous telemetry tick, that tick's included.
  // Every tick folds its reading in, and each telemetry tick encodes the
  // window and restarts it, whether or not a link took the frame.
  float windowMinVoltageV = FLT_MAX;
  float windowMaxCurrentA = -FLT_MAX;

  int telemetryTick = 0;
  uint32_t lastStatusMs = 0;
  uint32_t lastTickMs = 0;
};

/**
 * @brief Prepares a default-constructed @p s (call once): protection with
 * @p limits, battery protection with @p batteryLimits (NO_BATTERY_LIMITS:
 * off), both calibration tables from the compiled defaults, the joint speed
 * budget and backstop speed from the build's servo profile, @p nowMs as the
 * previous tick's time, and @p buildId as the identity the build banner
 * names (see core/identity/build_identity.h).
 */
void init(RobotState &s, InputMode mode, const protection::Limits &limits,
          const protection::BatteryLimits &batteryLimits, uint32_t nowMs, const char *buildId = "unknown");

/**
 * @brief Whether the next tick(), given @p usbConnected, logs the build
 * banner: on the first tick, and when a host connects after a tick without
 * one. An adapter that prints text of its own before tick() (the serial-keys
 * build's command echo) holds that text back on such a tick, so the banner
 * stays the tick's first line.
 */
bool bannerDue(const RobotState &s, bool usbConnected);

/**
 * @brief Runs one tick at @p nowMs (see the header comment).
 */
void tick(RobotState &s, const Inputs &in, uint32_t nowMs, Hardware &hw);

} // namespace robot_tick

#endif // ROBOT_TICK_H
