// The shared control tick (core/robot/robot_tick): the loop rules that were
// checked only on the board while they lived in the firmware's main.cpp.
#include <unity.h>
#include <string>
#include <vector>
#include "robot/bench_sim.h"
#include "robot/robot_tick.h"
#include <math.h>
#include <stdio.h>

using namespace robot_tick;

static const protection::Limits LIMITS = {9.0f, 60, 13.0f, 6.0f, 2000, 5.2f, 200, 4.8f, 6.8f};

// --- a recording board -------------------------------------------------------------

struct SentFrame
{
  int tick;
  protocol::Frame frame;
};

// The servo calls go through bench_sim::BenchBoard, as on the board: the
// hooks below are the real port, and after enterSimulation() the model.
class FakeBoard final : public bench_sim::BenchBoard
{
public:
  int tickNo = 0;
  bool inhibited = true;
  bool on = false;
  bool refuse[LINK_COUNT] = {};
  int applies = 0;
  std::vector<std::string> events; // this tick's calls, in order
  std::vector<std::string> logs;
  std::vector<SentFrame> frames[LINK_COUNT];
  protocol::Decoder decoders[LINK_COUNT];
  led_pattern::State leds = {};

  int forceOffs = 0;
  void realForceOff() override
  {
    on = false;
    forceOffs++;
    events.push_back("forceOff");
  }
  void realSetInhibited(bool v) override
  {
    inhibited = v;
    events.push_back(v ? "inhibit" : "allow");
  }
  void realStop() override
  {
    on = false;
    events.push_back("stop");
  }
  kinematics::JointAngles out[kinematics::LEG_COUNT] = {}; // the angles last handed over
  int legsOn = 0;                                          // the release count last handed over
  void realApply(const body::BodyState &b, const joint_calibration::Table &, int released) override
  {
    for (int leg = 0; leg < kinematics::LEG_COUNT; leg++)
      if (b.legUpdated[leg] && leg < released)
        out[leg] = b.angles[leg];
    on = !inhibited && b.outputsEnabled;
    legsOn = released;
    applies++;
    events.push_back("apply");
  }
  bool realOn() override { return on; }
  uint16_t pulses[joint_calibration::JOINT_COUNT] = {};
  const uint16_t *realPulses() override { return pulses; }
  void showLeds(const led_pattern::State &s) override
  {
    leds = s;
    events.push_back("leds");
  }
  bool sendFrame(Link link, const uint8_t *frame, int n) override
  {
    if (refuse[(int)link])
      return false;
    protocol::Decoder &d = decoders[(int)link];
    for (int i = 0; i < n; i++)
    {
      d.push(frame[i]);
      protocol::Frame f;
      while (d.next(f))
        frames[(int)link].push_back({tickNo, f});
    }
    const char *kind = frame[2] == (uint8_t)protocol::FrameType::Telemetry     ? "telemetry"
                       : frame[2] == (uint8_t)protocol::FrameType::Pose        ? "pose"
                       : frame[2] == (uint8_t)protocol::FrameType::Diagnostics ? "diagnostics"
                                                                               : "report";
    events.push_back(std::string(link == Link::Usb ? "usb " : "bridge ") + kind);
    return true;
  }
  void log(const char *line) override
  {
    logs.push_back(line);
    events.push_back(std::string("log ") + line);
  }
};

// A front-end on one link: sends its desired state every tick while active.
struct Frontend
{
  bool active = false;
  bool connected = false;
  bool estop = false;
  RequestedMode mode = RequestedMode::Sleep;
  int8_t translateY = 0;
  int8_t rotate = 0;
  uint8_t height = 0;
  uint8_t speed = 44;
  uint8_t gait = 0;
  uint8_t clearCounter = 0;
  uint8_t modeCounter = 0;
  uint8_t gesture = 0;
  uint8_t gestureCounter = 0;
  uint8_t seq = 0;
  uint8_t version = protocol::VERSION; // another version: a peer not yet reflashed
  std::vector<uint8_t> extra;          // further frames for the next tick
};

static RobotState state;
static FakeBoard board;
static Frontend fe[LINK_COUNT];
static uint32_t now;
static protection::Reading supply;
static uint32_t tickUs;                              // the previous tick's working time each tick reports
static bool usbHost;                                 // a host has the USB console open
static robot_tick::BenchInputs bench;                // this tick's bench simulation input (event: once)
static std::vector<protection::Reading> powerByTick; // the reading each tick was given, by tick number
static protection::BatteryReading battery;           // the battery reading each tick is given

static bool bodyRunning()
{
  return state.supervisor.runState == protection::RunState::Running;
}

void setUp()
{
  state = RobotState();
  board = FakeBoard();
  for (Frontend &f : fe)
    f = Frontend();
  now = 1000;
  supply = {0.5f, 6.0f};
  tickUs = 0;
  usbHost = false;
  bench = {};
  powerByTick.assign(1, protection::Reading{});
  battery = {};
  init(state, InputMode::Links, LIMITS, protection::NO_BATTERY_LIMITS, now);
}
void tearDown() {}

static Frontend &usb()
{
  return fe[(int)Link::Usb];
}
static Frontend &bridge()
{
  return fe[(int)Link::Bridge];
}

static void tick()
{
  std::vector<uint8_t> bytes[LINK_COUNT];
  for (int l = 0; l < LINK_COUNT; l++)
  {
    Frontend &f = fe[l];
    if (f.active)
    {
      protocol::Command c = {};
      c.mode = (uint8_t)f.mode;
      c.translateY = f.translateY;
      c.rotate = f.rotate;
      c.height = f.height;
      c.speed = f.speed;
      c.gait = f.gait;
      c.flags = (f.connected ? protocol::FLAG_CONTROLLER_CONNECTED : 0) | (f.estop ? protocol::FLAG_EMERGENCY_STOP : 0);
      c.clearCounter = f.clearCounter;
      c.modeRequestCounter = f.modeCounter;
      c.gesture = f.gesture;
      c.gestureRequestCounter = f.gestureCounter;
      uint8_t frame[protocol::MAX_FRAME_SIZE];
      int n = protocol::encodeCommand(c, f.seq++, frame);
      if (f.version != protocol::VERSION)
      {
        // The same layout under another version, with a valid CRC.
        frame[1] = f.version;
        uint16_t crc = protocol::crc16(frame + 1, n - 3);
        frame[n - 2] = (uint8_t)(crc & 0xFF);
        frame[n - 1] = (uint8_t)(crc >> 8);
      }
      bytes[l].insert(bytes[l].end(), frame, frame + n);
    }
    bytes[l].insert(bytes[l].end(), f.extra.begin(), f.extra.end());
    f.extra.clear();
  }
  Inputs in = {};
  for (int l = 0; l < LINK_COUNT; l++)
  {
    in.bytes[l] = bytes[l].data();
    in.byteCount[l] = (int)bytes[l].size();
  }
  // In simulation the firmware feeds the model's reading.
  in.power = bench.simulated ? bench_model::Supply().read(board.model()) : supply;
  in.battery = battery;
  in.previousTickUs = tickUs;
  in.usbConnected = usbHost;
  in.bench = bench;
  bench.event = BenchEvent::None;
  board.events.clear();
  board.tickNo++;
  powerByTick.push_back(in.power);
  now += LOOP_PERIOD_MS;
  robot_tick::tick(state, in, now, board);
}

static void ticks(int n)
{
  for (int i = 0; i < n; i++)
    tick();
}

static void request(Frontend &f, RequestedMode m)
{
  f.mode = m;
  f.modeCounter++;
}

static bool has(const std::vector<std::string> &v, const std::string &prefix)
{
  for (const std::string &s : v)
    if (s.compare(0, prefix.size(), prefix) == 0)
      return true;
  return false;
}

static int indexOf(const std::vector<std::string> &v, const std::string &prefix)
{
  for (size_t i = 0; i < v.size(); i++)
    if (v[i].compare(0, prefix.size(), prefix) == 0)
      return (int)i;
  return -1;
}

static const protocol::Frame *lastOf(Link link, protocol::FrameType type)
{
  const std::vector<SentFrame> &v = board.frames[(int)link];
  for (size_t i = v.size(); i-- > 0;)
    if (v[i].frame.type == type)
      return &v[i].frame;
  return nullptr;
}

static int countOf(Link link, protocol::FrameType type)
{
  int n = 0;
  for (const SentFrame &s : board.frames[(int)link])
    n += s.frame.type == type;
  return n;
}

// USB takes control and requests Stand; the supply settles; the body boots.
static void standOnUsb()
{
  usb().active = true;
  usb().connected = true;
  tick(); // the first frame after a gap only sets the counter baselines
  request(usb(), RequestedMode::Stand);
  ticks(100); // 2 s: settle, Initialise, Stand
  TEST_ASSERT_TRUE(bodyRunning());
  TEST_ASSERT_TRUE(board.on);
}

static void calibrateOnUsb()
{
  standOnUsb();
  request(usb(), RequestedMode::Calibrate);
  ticks(10);
  TEST_ASSERT_EQUAL((int)body::Mode::Calibrate, (int)state.body.mode);
}

static void queueSet(Frontend &f, uint8_t id, uint8_t joint, int16_t offsetCentideg)
{
  const joint_calibration::Joint &d = joint_calibration::DEFAULTS[joint];
  protocol::CalibrationSet c = {};
  c.requestId = id;
  c.joint = joint;
  c.offsetCentideg = offsetCentideg;
  c.pulse0Us = (uint16_t)d.pulse0Us;
  c.pulse180Us = (uint16_t)d.pulse180Us;
  c.flags = d.reversed ? protocol::CALIBRATION_REVERSED : 0;
  uint8_t frame[protocol::MAX_FRAME_SIZE];
  int n = protocol::encodeCalibrationSet(c, f.seq++, frame);
  f.extra.insert(f.extra.end(), frame, frame + n);
}

// --- start and stale ---------------------------------------------------------------

void test_first_tick_names_the_servo_profile()
{
  tick();
  TEST_ASSERT_TRUE(board.logs.size() >= 2);
  TEST_ASSERT_EQUAL_STRING("servo profile MG996R: joint speed budget 257 deg/s\n", board.logs[1].c_str());
  size_t first = board.logs.size();
  ticks(10);
  for (size_t i = first; i < board.logs.size(); i++)
    TEST_ASSERT_TRUE(board.logs[i].find("servo profile") == std::string::npos);
}

// --- build banner ------------------------------------------------------------------

static int banners()
{
  int n = 0;
  for (const std::string &l : board.logs)
    n += l.compare(0, 21, "spooder robot: build ") == 0;
  return n;
}

void test_first_tick_logs_the_banner_then_the_profile()
{
  state = RobotState();
  init(state, InputMode::Links, LIMITS, protection::NO_BATTERY_LIMITS, now, "v1-3-gabcdef012345-dirty");
  tick();
  TEST_ASSERT_TRUE(board.logs.size() >= 2);
  TEST_ASSERT_EQUAL_STRING("spooder robot: build v1-3-gabcdef012345-dirty\n", board.logs[0].c_str());
  TEST_ASSERT_EQUAL(0, board.logs[1].compare(0, 14, "servo profile "));
  TEST_ASSERT_EQUAL(1, banners());
}

void test_banner_names_unknown_by_default_and_follows_its_rules()
{
  tick(); // setUp's init: no identity given
  TEST_ASSERT_EQUAL_STRING("spooder robot: build unknown\n", board.logs[0].c_str());
  state = RobotState();
  board = FakeBoard();
  init(state, InputMode::Links, LIMITS, protection::NO_BATTERY_LIMITS, now,
       "a\xA5"
       "b\n0123456789012345678901234567890123456789");
  tick();
  TEST_ASSERT_EQUAL_STRING("spooder robot: build a?b?012345678901234567890123456789012345\n", board.logs[0].c_str());
}

void test_one_banner_when_connected_from_the_first_tick()
{
  usbHost = true;
  tick();
  TEST_ASSERT_EQUAL(1, banners());
  TEST_ASSERT_EQUAL(0, board.logs[0].compare(0, 21, "spooder robot: build "));
  ticks(100);
  TEST_ASSERT_EQUAL(1, banners()); // none while it stays connected
}

void test_banner_again_on_each_connect()
{
  tick();
  ticks(10);
  TEST_ASSERT_EQUAL(1, banners()); // the first tick's only
  usbHost = true;
  tick();
  TEST_ASSERT_EQUAL(2, banners());
  ticks(100);
  TEST_ASSERT_EQUAL(2, banners());
  usbHost = false;
  tick();
  TEST_ASSERT_EQUAL(2, banners()); // not on disconnect
  usbHost = true;
  tick();
  TEST_ASSERT_EQUAL(3, banners());
}

void test_banner_is_the_first_line_of_its_tick()
{
  ticks(49);
  supply = {0.5f, 7.5f}; // latches overvoltage this tick
  usbHost = true;
  tick();
  int banner = indexOf(board.events, "log spooder robot: build ");
  int fault = indexOf(board.events, "log fault latched: overvoltage");
  TEST_ASSERT_TRUE(fault >= 0);
  TEST_ASSERT_EQUAL(0, banner); // before any other call of the tick
}

void test_banner_due_matches_the_banner()
{
  TEST_ASSERT_TRUE(bannerDue(state, false)); // the first tick
  tick();
  TEST_ASSERT_FALSE(bannerDue(state, false));
  TEST_ASSERT_TRUE(bannerDue(state, true)); // a host connecting
  usbHost = true;
  tick();
  TEST_ASSERT_EQUAL(2, banners());
  TEST_ASSERT_FALSE(bannerDue(state, true)); // still connected
  TEST_ASSERT_FALSE(bannerDue(state, false));
}

// --- Output rate backstop ----------------------------------------------------

// Shifts a joint's calibration offset at once (both tables, so the applied
// table does not ramp to it): its commanded angle jumps.
static void jumpOffset(int joint, float deg)
{
  state.requested.joints[joint].offsetDeg += deg;
  state.applied.joints[joint].offsetDeg += deg;
}

void test_backstop_holds_a_fast_command_back()
{
  standOnUsb();
  state.backstopDegPerS = 325; // 6.5 deg per 20 ms tick
  ticks(5);
  TEST_ASSERT_EQUAL_UINT32(0, state.backstopTicks);
  const int femur = kinematics::servoOutputIndex(0, 1);
  jumpOffset(femur, 25);
  float before = board.out[0].femur;
  tick();
  float target = state.body.angles[0].femur;
  TEST_ASSERT_TRUE(fabsf(target - before) > 20);                             // the command jumped
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 6.5f, fabsf(board.out[0].femur - before)); // 325 deg/s x 20 ms
  TEST_ASSERT_EQUAL_UINT32(1, state.backstopTicks);
  for (int i = 0; i < 4; i++)
  {
    float last = board.out[0].femur;
    tick();
    TEST_ASSERT_TRUE(fabsf(board.out[0].femur - last) <= 6.5f + 0.01f);
  }
  TEST_ASSERT_FLOAT_WITHIN(0.01f, state.body.angles[0].femur, board.out[0].femur); // caught up
  uint32_t held = state.backstopTicks;
  ticks(5);
  TEST_ASSERT_EQUAL_UINT32(held, state.backstopTicks);
}

void test_backstop_is_reported_on_its_own_console_line()
{
  standOnUsb();
  state.backstopDegPerS = 325; // 6.5 deg per 20 ms tick
  ticks(5);
  jumpOffset(kinematics::servoOutputIndex(2, 2), 25);
  board.logs.clear();
  ticks(STATUS_PERIOD_MS / LOOP_PERIOD_MS + 1);
  std::string line;
  int statusLines = 0;
  for (const std::string &l : board.logs)
  {
    if (l.find("output rate backstop:") == 0)
      line = l;
    if (l.find("supply ") == 0)
      statusLines++;
  }
  TEST_ASSERT_EQUAL_STRING("output rate backstop: 3 ticks held back; most: leg 2 tibia, 18.5 deg behind\n",
                           line.c_str());
  TEST_ASSERT_TRUE(statusLines >= 1);
  for (char ch : line)
    TEST_ASSERT_TRUE(ch == '\n' || (ch >= 0x20 && ch < 0x7F));
  // Not repeated while nothing more is held back.
  board.logs.clear();
  ticks(STATUS_PERIOD_MS / LOOP_PERIOD_MS + 1);
  TEST_ASSERT_FALSE(has(board.logs, "output rate backstop:"));
}

void test_first_pulse_after_output_switches_on_is_not_limited()
{
  standOnUsb();
  state.backstopDegPerS = 325; // 6.5 deg per 20 ms tick
  request(usb(), RequestedMode::Sleep);
  for (int i = 0; i < 200 && board.on; i++)
    tick();
  TEST_ASSERT_FALSE(board.on);
  // While the servos are off they may be anywhere: the first pulses go
  // straight to the command, however far it is from the last ones.
  jumpOffset(kinematics::servoOutputIndex(1, 1), 25);
  request(usb(), RequestedMode::Stand);
  uint32_t held = state.backstopTicks;
  for (int i = 0; i < 50 && !board.on; i++)
    tick();
  TEST_ASSERT_TRUE(board.on);
  ticks(2); // the last legs switch on two ticks later
  TEST_ASSERT_EQUAL_INT(kinematics::LEG_COUNT, board.legsOn);
  for (int leg = 0; leg < kinematics::LEG_COUNT; leg++)
    TEST_ASSERT_FLOAT_WITHIN(0.001f, state.body.angles[leg].femur, board.out[leg].femur);
  TEST_ASSERT_EQUAL_UINT32(held, state.backstopTicks);
}

void test_output_switches_on_two_legs_per_tick()
{
  for (int round = 0; round < 2; round++)
  {
    if (round == 0)
    {
      // From boot: the supply settles, then the body starts.
      usb().active = true;
      usb().connected = true;
      tick(); // the first frame after a gap only sets the counter baselines
      request(usb(), RequestedMode::Stand);
    }
    else
    {
      // And again after output has switched off.
      request(usb(), RequestedMode::Sleep);
      for (int i = 0; i < 200 && board.on; i++)
        tick();
      TEST_ASSERT_FALSE(board.on);
      request(usb(), RequestedMode::Stand);
    }
    for (int i = 0; i < 200 && !board.on; i++)
      tick();
    TEST_ASSERT_TRUE(board.on);
    TEST_ASSERT_EQUAL_INT(2, board.legsOn);
    tick();
    TEST_ASSERT_EQUAL_INT(4, board.legsOn);
    tick();
    TEST_ASSERT_EQUAL_INT(6, board.legsOn);
    tick();
    TEST_ASSERT_EQUAL_INT(6, board.legsOn);
  }
}

void test_walking_up_to_the_default_dial_never_engages_the_backstop()
{
  const uint8_t heights[] = {0, 50, 100};
  const uint8_t speeds[] = {0, 44};
  for (int g = 0; g < gait::GAIT_COUNT; g++)
    for (uint8_t height : heights)
      for (uint8_t speed : speeds)
      {
        setUp();
        usb().height = height;
        usb().gait = (uint8_t)g;
        usb().speed = speed;
        standOnUsb();
        ticks(75); // settle the height
        usb().translateY = 100;
        usb().rotate = 50;
        request(usb(), RequestedMode::Walk);
        ticks(150);
        usb().translateY = 0;
        usb().rotate = 0;
        request(usb(), RequestedMode::Stand);
        ticks(100);
        request(usb(), RequestedMode::Sleep);
        ticks(100);
        char msg[48];
        snprintf(msg, sizeof msg, "gait %d height %d speed %d", g, height, speed);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, state.backstopTicks, msg);
      }
}

// --- diagnostics -----------------------------------------------------------------

// Spec "Diagnostics frame on both links": once per telemetry period on each
// link, right after telemetry on the same tick, with the same values on both.
void test_diagnostics_on_both_links_after_telemetry()
{
  standOnUsb();
  bridge().active = true;
  for (std::vector<SentFrame> &v : board.frames)
    v.clear();
  ticks(50);
  for (int l = 0; l < LINK_COUNT; l++)
  {
    int diagnostics = 0;
    const std::vector<SentFrame> &v = board.frames[l];
    for (size_t i = 0; i < v.size(); i++)
    {
      if (v[i].frame.type != protocol::FrameType::Diagnostics)
        continue;
      diagnostics++;
      TEST_ASSERT_TRUE(i > 0);
      TEST_ASSERT_TRUE(v[i - 1].frame.type == protocol::FrameType::Telemetry);
      TEST_ASSERT_EQUAL(v[i - 1].tick, v[i].tick);
    }
    TEST_ASSERT_EQUAL(25, diagnostics);
  }
  std::vector<const SentFrame *> on[LINK_COUNT];
  for (int l = 0; l < LINK_COUNT; l++)
    for (const SentFrame &f : board.frames[l])
      if (f.frame.type == protocol::FrameType::Diagnostics)
        on[l].push_back(&f);
  for (size_t i = 0; i < on[0].size(); i++)
  {
    const protocol::Diagnostics &b = on[(int)Link::Bridge][i]->frame.diagnostics;
    const protocol::Diagnostics &u = on[(int)Link::Usb][i]->frame.diagnostics;
    TEST_ASSERT_EQUAL(on[(int)Link::Bridge][i]->tick, on[(int)Link::Usb][i]->tick);
    TEST_ASSERT_EQUAL_MEMORY(&b, &u, sizeof b);
  }
  TEST_ASSERT_EQUAL(0, (int)board.decoders[(int)Link::Bridge].discardedFrames());
}

// Ticks until the tick that has just run sent the diagnostics on USB: the
// next window starts with the next tick.
static void untilDiagnostics()
{
  while (board.frames[(int)Link::Usb].empty() ||
         board.frames[(int)Link::Usb].back().frame.type != protocol::FrameType::Diagnostics ||
         board.frames[(int)Link::Usb].back().tick != board.tickNo)
    tick();
}

// Both links' frames of one window carry its two ticks: the window is read
// and restarted once, not once per link.
void test_diagnostics_window_is_the_same_on_both_links()
{
  standOnUsb();
  untilDiagnostics();
  const uint32_t times[2] = {1000, 3000};
  for (uint32_t us : times)
  {
    tickUs = us;
    tick();
  }
  tickUs = 9000;
  tick();
  for (int l = 0; l < LINK_COUNT; l++)
  {
    const protocol::Frame *f = lastOf((Link)l, protocol::FrameType::Diagnostics);
    TEST_ASSERT_NOT_NULL(f);
    TEST_ASSERT_EQUAL(3000, f->diagnostics.tickMaxUs);
    TEST_ASSERT_EQUAL(2000, f->diagnostics.tickMeanUs);
  }
}

// Spec "Host not reading" and "Bridge link full": a refusal on one link does
// not stop the pose or the diagnostics on the other.
void test_refusal_on_one_link_does_not_stop_the_other()
{
  standOnUsb();
  for (int refused = 0; refused < LINK_COUNT; refused++)
  {
    int other = 1 - refused;
    board.refuse[refused] = true;
    board.refuse[other] = false;
    int pose = countOf((Link)other, protocol::FrameType::Pose);
    int diagnostics = countOf((Link)other, protocol::FrameType::Diagnostics);
    ticks(50);
    TEST_ASSERT_EQUAL(25, countOf((Link)other, protocol::FrameType::Pose) - pose);
    TEST_ASSERT_EQUAL(25, countOf((Link)other, protocol::FrameType::Diagnostics) - diagnostics);
  }
}

// Spec "Both links refusing, then recovering": the first frame after the
// recovery reports only the two ticks before it.
void test_diagnostics_after_both_links_refused_report_one_window()
{
  standOnUsb();
  untilDiagnostics();
  board.refuse[0] = board.refuse[1] = true;
  tickUs = 9000; // only in the refused windows
  ticks(6);      // three diagnostics frames refused on both links
  board.refuse[0] = board.refuse[1] = false;
  const uint32_t times[2] = {1000, 3000};
  for (uint32_t us : times)
  {
    tickUs = us;
    tick();
  }
  tickUs = 9000;
  tick();
  for (int l = 0; l < LINK_COUNT; l++)
  {
    int n = 0;
    for (const SentFrame &f : board.frames[l])
      n += f.frame.type == protocol::FrameType::Diagnostics && f.tick > board.tickNo - 3;
    TEST_ASSERT_EQUAL(1, n);
    const protocol::Frame *f = lastOf((Link)l, protocol::FrameType::Diagnostics);
    TEST_ASSERT_EQUAL(3000, f->diagnostics.tickMaxUs);
    TEST_ASSERT_EQUAL(2000, f->diagnostics.tickMeanUs);
  }
}

// Spec "Diagnostics frame contents": the window's tick times, the motion
// share, the averaged current and the configured limits.
void test_diagnostics_contents()
{
  standOnUsb();
  untilDiagnostics();
  tickUs = 1500;
  ticks(1);
  tickUs = 3000;
  ticks(1);
  const protocol::Frame *f = lastOf(Link::Usb, protocol::FrameType::Diagnostics);
  TEST_ASSERT_NOT_NULL(f);
  TEST_ASSERT_EQUAL(board.tickNo, board.frames[(int)Link::Usb].back().tick);
  const protocol::Diagnostics &d = f->diagnostics;
  TEST_ASSERT_EQUAL(3000, d.tickMaxUs);
  TEST_ASSERT_EQUAL(2250, d.tickMeanUs);          // one of 1500 and one of 3000
  TEST_ASSERT_EQUAL(1000, d.motionSharePermille); // standing: not slowed
  TEST_ASSERT_EQUAL(9000, d.tripCurrentMa);
  TEST_ASSERT_EQUAL(6000, d.sustainedCurrentMa);
  TEST_ASSERT_EQUAL(5200, d.minMv);
  TEST_ASSERT_EQUAL(6800, d.maxMv);
  TEST_ASSERT_EQUAL(4800, d.brownoutMv);
  TEST_ASSERT_EQUAL(257, d.budgetDegPerS);
  TEST_ASSERT_EQUAL(429, d.ratedDegPerS);
  TEST_ASSERT_EQUAL(500, d.averageCurrentMa); // the 0.5 A supply reading, once the window filled
}

// A window holds the working times of the two ticks before the one that
// sends it (each is known one tick late), the same ticks as its motion
// shares.
void test_diagnostics_window_holds_the_two_previous_ticks()
{
  standOnUsb();
  untilDiagnostics(); // the window starts with the tick after a diagnostics frame
  const uint32_t times[2] = {1000, 3000};
  for (uint32_t us : times)
  {
    tickUs = us; // reported by the next tick
    tick();
  }
  tickUs = 9000; // the sending tick's own time belongs to the next window
  tick();
  const protocol::Frame *f = lastOf(Link::Usb, protocol::FrameType::Diagnostics);
  TEST_ASSERT_NOT_NULL(f);
  TEST_ASSERT_EQUAL(3000, f->diagnostics.tickMaxUs);
  TEST_ASSERT_EQUAL(2000, f->diagnostics.tickMeanUs);
  tick(); // the next window: the 9000 us tick, and this one's 9000 us
  f = lastOf(Link::Usb, protocol::FrameType::Diagnostics);
  TEST_ASSERT_EQUAL(9000, f->diagnostics.tickMaxUs);
  TEST_ASSERT_EQUAL(9000, f->diagnostics.tickMeanUs);
}

// Spec "Governed walking": walking fast reports a motion share below full.
void test_diagnostics_report_the_budget_slowing_walking()
{
  usb().speed = 100;
  standOnUsb();
  usb().translateY = 100;
  request(usb(), RequestedMode::Walk);
  uint16_t smallest = 1000;
  for (int i = 0; i < 100; i++)
  {
    tick();
    const protocol::Frame *f = lastOf(Link::Usb, protocol::FrameType::Diagnostics);
    if (f && f->diagnostics.motionSharePermille < smallest)
      smallest = f->diagnostics.motionSharePermille;
  }
  TEST_ASSERT_TRUE(smallest < 1000);
}

void test_boots_into_stand_on_a_fresh_request()
{
  standOnUsb();
  TEST_ASSERT_TRUE(has(board.logs, "operator source: USB"));
  TEST_ASSERT_TRUE(has(board.logs, "output allowed: starting movement"));
  TEST_ASSERT_EQUAL((int)body::Mode::Stand, (int)state.body.mode);
}

void test_stale_command_never_starts_the_body()
{
  // A Stand request arrives while the supply is absent, then the link goes
  // silent. When the supply settles, the command is stale: nothing moves.
  supply = {0, 0};
  usb().active = true;
  usb().connected = true;
  tick();
  request(usb(), RequestedMode::Stand);
  tick();
  usb().active = false;
  ticks(60); // 1.2 s: the command is now older than COMMAND_TIMEOUT_MS
  supply = {0.5f, 6.0f};
  ticks(100);
  TEST_ASSERT_FALSE(bodyRunning());
  TEST_ASSERT_EQUAL(0, board.applies);
  TEST_ASSERT_FALSE(has(board.logs, "output allowed"));
}

void test_command_going_stale_puts_the_body_to_sleep()
{
  standOnUsb();
  usb().active = false;
  ticks(60);
  TEST_ASSERT_EQUAL((int)body::Mode::Sleep, (int)state.body.mode);
}

// --- e-stop ------------------------------------------------------------------------

void test_emergency_stop_acts_in_the_tick_its_frame_arrives()
{
  standOnUsb();
  // The bridge, without a gamepad (not in control), signals the e-stop.
  bridge().active = true;
  bridge().estop = true;
  tick();
  // Input is read before protection: the same tick inhibits and stops.
  int inhibit = indexOf(board.events, "inhibit");
  int stop = indexOf(board.events, "stop");
  TEST_ASSERT_TRUE(inhibit >= 0);
  TEST_ASSERT_TRUE(stop > inhibit);
  TEST_ASSERT_EQUAL(-1, indexOf(board.events, "apply"));
  TEST_ASSERT_TRUE(has(board.logs, "fault latched: emergency stop"));
  TEST_ASSERT_TRUE(has(board.logs, "movement stopped"));
  TEST_ASSERT_FALSE(board.on);
  ticks(5);
  const protocol::Frame *t = lastOf(Link::Usb, protocol::FrameType::Telemetry);
  TEST_ASSERT_NOT_NULL(t);
  TEST_ASSERT_EQUAL_HEX16(protection::EMERGENCY_STOP, t->telemetry.faults & protection::EMERGENCY_STOP);
  TEST_ASSERT_FALSE(t->telemetry.outputsOn);
}

void test_clear_does_nothing_while_the_stop_is_signalled_and_restart_needs_a_request()
{
  standOnUsb();
  usb().estop = true;
  tick();
  TEST_ASSERT_TRUE(state.protection.faults & protection::EMERGENCY_STOP);
  usb().clearCounter++;
  ticks(5);
  TEST_ASSERT_TRUE(state.protection.faults & protection::EMERGENCY_STOP);
  usb().estop = false;
  usb().clearCounter++;
  ticks(30);
  TEST_ASSERT_EQUAL_HEX16(0, state.protection.faults);
  TEST_ASSERT_FALSE(bodyRunning()); // the same Stand request again is not a new one
  request(usb(), RequestedMode::Stand);
  ticks(2);
  TEST_ASSERT_TRUE(bodyRunning());
}

// --- body run state (body-stopped-telemetry) --------------------------------------

static bool bodyStopped(const protocol::Frame &f)
{
  return (f.telemetry.flags & protocol::TELEMETRY_BODY_STOPPED) != 0;
}

// The status lines logged since the last clear of the logs.
static std::vector<std::string> statusLines()
{
  std::vector<std::string> v;
  for (const std::string &l : board.logs)
    if (l.compare(0, 7, "supply ") == 0)
      v.push_back(l);
  return v;
}

// Ticks until the next telemetry frame has gone out on both links.
static void untilTelemetry()
{
  int before = countOf(Link::Bridge, protocol::FrameType::Telemetry);
  for (int i = 0; i < TELEMETRY_EVERY_TICKS && countOf(Link::Bridge, protocol::FrameType::Telemetry) == before; i++)
    tick();
  TEST_ASSERT_EQUAL(before + 1, countOf(Link::Bridge, protocol::FrameType::Telemetry));
}

void test_body_stopped_before_the_first_start()
{
  ticks(STATUS_PERIOD_MS / LOOP_PERIOD_MS + 1); // the supply settles; no request
  TEST_ASSERT_TRUE(state.supervisor.runState == protection::RunState::NotStarted);
  for (int l = 0; l < LINK_COUNT; l++)
  {
    TEST_ASSERT_TRUE(countOf((Link)l, protocol::FrameType::Telemetry) > 0);
    for (const SentFrame &f : board.frames[l])
      if (f.frame.type == protocol::FrameType::Telemetry)
        TEST_ASSERT_TRUE(bodyStopped(f.frame));
  }
  TEST_ASSERT_FALSE(board.leds.bodyRunning);
  std::vector<std::string> lines = statusLines();
  TEST_ASSERT_TRUE(lines.size() >= 1);
  for (const std::string &l : lines)
    TEST_ASSERT_TRUE(l.find("; body not started, mode ") != std::string::npos);
}

void test_emergency_stop_while_walking_sets_body_stopped_until_the_restart()
{
  standOnUsb();
  usb().translateY = 100;
  usb().gait = (uint8_t)gait::Gait::Ripple;
  request(usb(), RequestedMode::Walk);
  ticks(100);
  TEST_ASSERT_TRUE(state.body.mode == body::Mode::Walk);
  TEST_ASSERT_TRUE(state.body.currentGait == gait::Gait::Ripple);
  for (int l = 0; l < LINK_COUNT; l++)
    TEST_ASSERT_FALSE(bodyStopped(*lastOf((Link)l, protocol::FrameType::Telemetry)));
  TEST_ASSERT_TRUE(board.leds.bodyRunning);
  board.logs.clear();
  ticks(STATUS_PERIOD_MS / LOOP_PERIOD_MS + 1);
  TEST_ASSERT_TRUE(statusLines().back().find("; body running, mode ") != std::string::npos);

  usb().estop = true;
  untilTelemetry();
  TEST_ASSERT_TRUE(state.supervisor.runState == protection::RunState::Stopped);
  for (int l = 0; l < LINK_COUNT; l++)
  {
    const protocol::Frame *t = lastOf((Link)l, protocol::FrameType::Telemetry);
    TEST_ASSERT_TRUE(bodyStopped(*t));
    TEST_ASSERT_EQUAL(0, t->telemetry.gesture);
    TEST_ASSERT_EQUAL((int)body::Mode::Walk, t->telemetry.bodyMode);
    TEST_ASSERT_EQUAL((int)gait::Gait::Ripple, t->telemetry.gait);
  }
  TEST_ASSERT_FALSE(board.leds.bodyRunning);
  board.logs.clear();
  ticks(STATUS_PERIOD_MS / LOOP_PERIOD_MS + 1);
  TEST_ASSERT_TRUE(statusLines().back().find("; body stopped, mode ") != std::string::npos);

  // Cleared, without a new mode request: still stopped on every frame.
  usb().estop = false;
  usb().clearCounter++;
  ticks(30);
  TEST_ASSERT_EQUAL_HEX16(0, state.protection.faults);
  size_t from[LINK_COUNT];
  for (int l = 0; l < LINK_COUNT; l++)
    from[l] = board.frames[l].size();
  ticks(50);
  for (int l = 0; l < LINK_COUNT; l++)
    for (size_t i = from[l]; i < board.frames[l].size(); i++)
      if (board.frames[l][i].frame.type == protocol::FrameType::Telemetry)
      {
        TEST_ASSERT_TRUE(bodyStopped(board.frames[l][i].frame));
        TEST_ASSERT_EQUAL_HEX16(0, board.frames[l][i].frame.telemetry.faults);
      }
  TEST_ASSERT_FALSE(board.leds.bodyRunning);

  // The restart: the first telemetry frame from the restart tick on is clear.
  for (int l = 0; l < LINK_COUNT; l++)
    from[l] = board.frames[l].size();
  board.logs.clear();
  request(usb(), RequestedMode::Walk);
  int restartTick = -1;
  for (int i = 0; i < 10 && restartTick < 0; i++)
  {
    tick();
    if (has(board.logs, "output allowed: starting movement"))
      restartTick = board.tickNo;
  }
  TEST_ASSERT_TRUE(restartTick > 0);
  untilTelemetry();
  for (int l = 0; l < LINK_COUNT; l++)
  {
    const protocol::Frame *first = nullptr;
    for (size_t i = from[l]; i < board.frames[l].size() && !first; i++)
      if (board.frames[l][i].frame.type == protocol::FrameType::Telemetry && board.frames[l][i].tick >= restartTick)
        first = &board.frames[l][i].frame;
    TEST_ASSERT_NOT_NULL(first);
    TEST_ASSERT_FALSE(bodyStopped(*first));
  }
  TEST_ASSERT_TRUE(board.leds.bodyRunning);
}

void test_sleep_only_fault_keeps_body_stopped_clear()
{
  standOnUsb();
  usb().translateY = 100;
  request(usb(), RequestedMode::Walk);
  ticks(50);
  TEST_ASSERT_TRUE(state.body.mode == body::Mode::Walk);
  size_t from[LINK_COUNT];
  for (int l = 0; l < LINK_COUNT; l++)
    from[l] = board.frames[l].size();
  supply = {0.5f, 5.0f}; // below minV, above the brown-out voltage
  ticks(150);
  TEST_ASSERT_TRUE(state.protection.faults & protection::UNDERVOLTAGE);
  TEST_ASSERT_TRUE(bodyRunning());
  bool sawSleep = false;
  for (int l = 0; l < LINK_COUNT; l++)
    for (size_t i = from[l]; i < board.frames[l].size(); i++)
      if (board.frames[l][i].frame.type == protocol::FrameType::Telemetry)
      {
        TEST_ASSERT_FALSE(bodyStopped(board.frames[l][i].frame));
        sawSleep |= board.frames[l][i].frame.telemetry.bodyMode == (uint8_t)body::Mode::Sleep;
      }
  TEST_ASSERT_TRUE(sawSleep);
  TEST_ASSERT_TRUE(state.body.mode == body::Mode::Sleep);
}

// --- arbitration -------------------------------------------------------------------

void test_conflict_between_links_sleeps_and_is_reported()
{
  standOnUsb();
  bridge().active = true;
  bridge().connected = true;
  bridge().mode = RequestedMode::Walk;
  tick();
  TEST_ASSERT_TRUE(has(board.logs, "operator source: conflict (bridge and USB): sleeping"));
  TEST_ASSERT_TRUE(board.leds.input == led_pattern::Input::SourceConflict);
  ticks(50);
  TEST_ASSERT_EQUAL((int)body::Mode::Sleep, (int)state.body.mode);
  const protocol::Frame *t = lastOf(Link::Bridge, protocol::FrameType::Telemetry);
  TEST_ASSERT_NOT_NULL(t);
  // The source bits (the bridge link bits are set too: it is up, with a gamepad).
  TEST_ASSERT_EQUAL_HEX8(protocol::TELEMETRY_SOURCE_CONFLICT, t->telemetry.flags & 0x07);
}

// --- calibration -------------------------------------------------------------------

void test_calibration_set_rejected_outside_calibrate()
{
  standOnUsb();
  joint_calibration::Table before = state.requested;
  queueSet(usb(), 7, 4, (int16_t)(joint_calibration::DEFAULTS[4].offsetDeg * 100 + 300));
  tick();
  TEST_ASSERT_EQUAL_FLOAT(before.joints[4].offsetDeg, state.requested.joints[4].offsetDeg);
  // A report follows on both links, carrying the rejection on the sender's.
  ticks(1);
  const protocol::Frame *r = lastOf(Link::Usb, protocol::FrameType::CalibrationReport);
  TEST_ASSERT_NOT_NULL(r);
  TEST_ASSERT_EQUAL(7, r->calibrationReport.lastRequestId);
  TEST_ASSERT_EQUAL((int)protocol::CalibrationResult::Rejected, r->calibrationReport.result);
  const protocol::Frame *b = lastOf(Link::Bridge, protocol::FrameType::CalibrationReport);
  TEST_ASSERT_NOT_NULL(b);
  TEST_ASSERT_EQUAL((int)protocol::CalibrationResult::NoneYet, b->calibrationReport.result);
}

void test_calibration_set_accepted_in_calibrate_and_applied_at_the_rate_limit()
{
  calibrateOnUsb();
  const float start = state.applied.joints[4].offsetDeg;
  const float target = start + 3.0f;
  queueSet(usb(), 9, 4, (int16_t)(target * 100));
  tick();
  TEST_ASSERT_FLOAT_WITHIN(0.01f, target, state.requested.joints[4].offsetDeg);
  // 60°/s: at most 1.2° per 20 ms tick.
  float last = state.applied.joints[4].offsetDeg;
  TEST_ASSERT_TRUE(last - start <= 1.2f + 1e-3f);
  for (int i = 0; i < 10; i++)
  {
    tick();
    float v = state.applied.joints[4].offsetDeg;
    TEST_ASSERT_TRUE(v - last <= 1.2f + 1e-3f);
    last = v;
  }
  TEST_ASSERT_FLOAT_WITHIN(0.01f, target, last);
  const protocol::Frame *r = lastOf(Link::Usb, protocol::FrameType::CalibrationReport);
  TEST_ASSERT_NOT_NULL(r);
  TEST_ASSERT_EQUAL(9, r->calibrationReport.lastRequestId);
  TEST_ASSERT_EQUAL((int)protocol::CalibrationResult::Accepted, r->calibrationReport.result);
  TEST_ASSERT_EQUAL((int16_t)(target * 100), r->calibrationReport.joints[4].offsetCentideg);
}

// --- frames and their rates --------------------------------------------------------

// With no servo supply the body never starts (body::init does not run), and
// telemetry still reports the starting gait, the one every controller starts
// in, not Tri (wave-default-gait D2).
void test_telemetry_reports_the_start_gait_before_the_body_starts()
{
  supply = {0, 0.05f};
  ticks(50);
  const protocol::Frame *t = lastOf(Link::Usb, protocol::FrameType::Telemetry);
  TEST_ASSERT_NOT_NULL(t);
  TEST_ASSERT_EQUAL((int)body::Mode::Initialise, t->telemetry.bodyMode);
  TEST_ASSERT_EQUAL((int)gait::START_GAIT, t->telemetry.gait);
}

void test_telemetry_every_second_tick_on_both_links()
{
  ticks(50);
  TEST_ASSERT_EQUAL(25, countOf(Link::Usb, protocol::FrameType::Telemetry));
  TEST_ASSERT_EQUAL(25, countOf(Link::Bridge, protocol::FrameType::Telemetry));
  for (int l = 0; l < LINK_COUNT; l++)
  {
    int i = 0;
    for (const SentFrame &f : board.frames[l])
      if (f.frame.type == protocol::FrameType::Telemetry)
        TEST_ASSERT_EQUAL(2 * ++i, f.tick);
  }
}

// Design D1: over ten ticks each link gets five rounds; telemetry and then
// the diagnostics share one tick, and the pose has the other to itself.
void test_ten_ticks_carry_five_rounds_on_each_link()
{
  bridge().active = true;
  usb().active = true;
  ticks(10);
  for (int l = 0; l < LINK_COUNT; l++)
  {
    TEST_ASSERT_EQUAL(5, countOf((Link)l, protocol::FrameType::Telemetry));
    TEST_ASSERT_EQUAL(5, countOf((Link)l, protocol::FrameType::Diagnostics));
    TEST_ASSERT_EQUAL(5, countOf((Link)l, protocol::FrameType::Pose));
    const std::vector<SentFrame> &v = board.frames[l];
    TEST_ASSERT_EQUAL(15, (int)v.size());
    for (size_t i = 0; i < v.size(); i++)
    {
      if (v[i].frame.type == protocol::FrameType::Pose)
      {
        for (const SentFrame &g : v)
          if (g.tick == v[i].tick && g.frame.type != protocol::FrameType::Pose)
            TEST_FAIL_MESSAGE("pose shares a tick with another frame");
      }
      else if (v[i].frame.type == protocol::FrameType::Diagnostics)
      {
        TEST_ASSERT_TRUE(i > 0);
        TEST_ASSERT_TRUE(v[i - 1].frame.type == protocol::FrameType::Telemetry);
        TEST_ASSERT_EQUAL(v[i - 1].tick, v[i].tick);
      }
    }
  }
}

// Spec "Pose frame on both links": on each link at the telemetry rate, on the
// tick after telemetry, never on a telemetry or diagnostics tick.
void test_pose_on_both_links_the_tick_after_telemetry()
{
  standOnUsb();
  bridge().active = true;
  board.pulses[0] = 1500;
  int before[LINK_COUNT];
  for (int l = 0; l < LINK_COUNT; l++)
    before[l] = countOf((Link)l, protocol::FrameType::Pose);
  ticks(50);
  for (int l = 0; l < LINK_COUNT; l++)
  {
    TEST_ASSERT_EQUAL(25, countOf((Link)l, protocol::FrameType::Pose) - before[l]);
    int lastTelemetry = -1;
    for (const SentFrame &f : board.frames[l])
    {
      if (f.frame.type == protocol::FrameType::Telemetry)
        lastTelemetry = f.tick;
      else if (f.frame.type == protocol::FrameType::Pose && lastTelemetry >= 0)
        TEST_ASSERT_EQUAL(lastTelemetry + 1, f.tick);
    }
    for (const SentFrame &f : board.frames[l])
      if (f.frame.type == protocol::FrameType::Pose)
        for (const SentFrame &g : board.frames[l])
          if (g.tick == f.tick && g.frame.type != protocol::FrameType::Pose)
            TEST_FAIL_MESSAGE("pose shares a tick with another frame");
    const protocol::Frame *p = lastOf((Link)l, protocol::FrameType::Pose);
    TEST_ASSERT_EQUAL(1500, p->pose.joints[0].pulseUs);
    TEST_ASSERT_EQUAL_HEX8(protocol::POSE_OUTPUTS_ON, p->pose.flags & protocol::POSE_OUTPUTS_ON);
  }
  TEST_ASSERT_EQUAL(0, (int)board.decoders[(int)Link::Bridge].discardedFrames());
}

void test_telemetry_reports_each_links_own_frame_counts()
{
  usb().active = true;
  ticks(6);
  const protocol::Frame *u = lastOf(Link::Usb, protocol::FrameType::Telemetry);
  const protocol::Frame *b = lastOf(Link::Bridge, protocol::FrameType::Telemetry);
  TEST_ASSERT_EQUAL(6, u->telemetry.validFrames);
  TEST_ASSERT_EQUAL(0, b->telemetry.validFrames);
  TEST_ASSERT_EQUAL(6000, u->telemetry.voltageMv);
  TEST_ASSERT_EQUAL(500, u->telemetry.currentMa);
}

void test_reports_in_calibrate_at_one_hertz_and_none_otherwise()
{
  standOnUsb();
  TEST_ASSERT_EQUAL(0, countOf(Link::Usb, protocol::FrameType::CalibrationReport));
  request(usb(), RequestedMode::Calibrate);
  ticks(1);
  int first = countOf(Link::Usb, protocol::FrameType::CalibrationReport);
  ticks(149); // 3 s in Calibrate
  int n = countOf(Link::Usb, protocol::FrameType::CalibrationReport);
  TEST_ASSERT_TRUE(n - first >= 2 && n - first <= 3);
  TEST_ASSERT_EQUAL(n, countOf(Link::Bridge, protocol::FrameType::CalibrationReport));
}

void test_reports_after_sets_no_more_than_five_per_second()
{
  calibrateOnUsb();
  int before = countOf(Link::Usb, protocol::FrameType::CalibrationReport);
  for (int i = 0; i < 50; i++) // a set every tick for 1 s
  {
    queueSet(usb(), (uint8_t)(20 + i), 4, (int16_t)(joint_calibration::DEFAULTS[4].offsetDeg * 100 + (i % 2) * 50));
    tick();
  }
  int n = countOf(Link::Usb, protocol::FrameType::CalibrationReport) - before;
  TEST_ASSERT_TRUE(n >= 4 && n <= 6);
}

void test_sequence_numbers_advance_only_for_sent_frames()
{
  board.refuse[(int)Link::Usb] = true;
  ticks(10); // five telemetry, five diagnostics and five pose frames refused
  board.refuse[(int)Link::Usb] = false;
  ticks(2); // a pose (tick 11), then telemetry and diagnostics (tick 12)
  TEST_ASSERT_EQUAL(3, (int)board.frames[(int)Link::Usb].size());
  TEST_ASSERT_EQUAL(0, board.frames[(int)Link::Usb][0].frame.seq);
  const protocol::Frame *t = lastOf(Link::Usb, protocol::FrameType::Telemetry);
  TEST_ASSERT_NOT_NULL(t);
  TEST_ASSERT_EQUAL(1, t->seq);
  TEST_ASSERT_EQUAL(2, lastOf(Link::Usb, protocol::FrameType::Diagnostics)->seq);
  // The bridge sent all 18: six poses, six telemetry and six diagnostics.
  TEST_ASSERT_EQUAL(18, (int)board.frames[(int)Link::Bridge].size());
  TEST_ASSERT_EQUAL(16, lastOf(Link::Bridge, protocol::FrameType::Telemetry)->seq);
}

void test_refused_report_is_retried()
{
  calibrateOnUsb();
  board.refuse[(int)Link::Usb] = true;
  queueSet(usb(), 5, 4, (int16_t)(joint_calibration::DEFAULTS[4].offsetDeg * 100 + 100));
  ticks(3);
  board.refuse[(int)Link::Usb] = false;
  tick();
  const protocol::Frame *r = lastOf(Link::Usb, protocol::FrameType::CalibrationReport);
  TEST_ASSERT_NOT_NULL(r);
  TEST_ASSERT_EQUAL(5, r->calibrationReport.lastRequestId);
  TEST_ASSERT_EQUAL(board.tickNo, board.frames[(int)Link::Usb].back().tick);
}

// --- supply window -----------------------------------------------------------------

// Ticks until the tick that has just run sent telemetry on the bridge link (or
// would have, when refused): the next window starts with the next tick.
static void untilTelemetryTick()
{
  while (state.telemetryTick != 0)
    tick();
}

// Design D4: a peak on the tick before a telemetry tick reaches the frame on
// both links, beside the telemetry tick's own point values.
void test_supply_window_carries_the_peak_before_the_telemetry_tick()
{
  bridge().active = true;
  usb().active = true;
  ticks(3);
  untilTelemetryTick();
  supply = {9.89f, 5.57f};
  tick(); // the pose tick
  supply = {2.10f, 6.05f};
  tick(); // the telemetry tick
  for (int l = 0; l < LINK_COUNT; l++)
  {
    TEST_ASSERT_EQUAL(board.tickNo, board.frames[l][board.frames[l].size() - 2].tick);
    const protocol::Frame *t = lastOf((Link)l, protocol::FrameType::Telemetry);
    TEST_ASSERT_NOT_NULL(t);
    TEST_ASSERT_EQUAL_UINT16(6050, t->telemetry.voltageMv);
    TEST_ASSERT_EQUAL_UINT16(2100, t->telemetry.currentMa);
    TEST_ASSERT_EQUAL_UINT16(5570, t->telemetry.windowMinVoltageMv);
    TEST_ASSERT_EQUAL_UINT16(9890, t->telemetry.windowMaxCurrentMa);
  }
  // The next window restarts: only its own two ticks.
  supply = {0.5f, 6.0f};
  ticks(2);
  for (int l = 0; l < LINK_COUNT; l++)
  {
    const protocol::Frame *t = lastOf((Link)l, protocol::FrameType::Telemetry);
    TEST_ASSERT_EQUAL(board.tickNo, board.frames[l][board.frames[l].size() - 2].tick);
    TEST_ASSERT_EQUAL_UINT16(6000, t->telemetry.windowMinVoltageMv);
    TEST_ASSERT_EQUAL_UINT16(500, t->telemetry.windowMaxCurrentMa);
  }
}

// The telemetry tick's own reading is in the window, so the extremes bracket
// the point values even when it is the extreme.
void test_supply_window_includes_the_telemetry_tick()
{
  ticks(3);
  untilTelemetryTick();
  supply = {0.5f, 6.0f};
  tick();
  supply = {3.0f, 5.5f};
  tick();
  const protocol::Frame *t = lastOf(Link::Usb, protocol::FrameType::Telemetry);
  TEST_ASSERT_EQUAL_UINT16(5500, t->telemetry.windowMinVoltageMv);
  TEST_ASSERT_EQUAL_UINT16(3000, t->telemetry.windowMaxCurrentMa);
}

// A window whose frame both links refused is not carried into the next frame.
void test_supply_window_refused_on_both_links_is_not_carried_on()
{
  ticks(3);
  untilTelemetryTick();
  board.refuse[0] = board.refuse[1] = true;
  supply = {9.89f, 5.57f};
  ticks(2); // the peak, then its telemetry tick, refused
  board.refuse[0] = board.refuse[1] = false;
  supply = {0.5f, 6.0f};
  ticks(2);
  for (int l = 0; l < LINK_COUNT; l++)
  {
    const protocol::Frame *t = lastOf((Link)l, protocol::FrameType::Telemetry);
    TEST_ASSERT_NOT_NULL(t);
    TEST_ASSERT_EQUAL(board.tickNo, board.frames[l][board.frames[l].size() - 2].tick);
    TEST_ASSERT_EQUAL_UINT16(6000, t->telemetry.windowMinVoltageMv);
    TEST_ASSERT_EQUAL_UINT16(500, t->telemetry.windowMaxCurrentMa);
  }
}

// Large readings clamp to the 16-bit fields, as the point values do.
void test_supply_window_clamps_to_16_bits()
{
  ticks(3);
  untilTelemetryTick();
  supply = {70.0f, -1.0f};
  tick();
  supply = {0.5f, 6.0f};
  tick();
  const protocol::Frame *t = lastOf(Link::Usb, protocol::FrameType::Telemetry);
  TEST_ASSERT_EQUAL_UINT16(0, t->telemetry.windowMinVoltageMv);
  TEST_ASSERT_EQUAL_UINT16(65535, t->telemetry.windowMaxCurrentMa);
}

// --- battery voltage ---------------------------------------------------------------

// Design D5, and controller-link "Battery voltage sensing", scenario "No
// divider configured": without a divider the bit and the field stay zero.
void test_absent_battery_leaves_the_bit_clear_and_the_field_zero()
{
  ticks(3);
  untilTelemetryTick();
  for (int l = 0; l < LINK_COUNT; l++)
  {
    const protocol::Frame *t = lastOf((Link)l, protocol::FrameType::Telemetry);
    TEST_ASSERT_NOT_NULL(t);
    TEST_ASSERT_EQUAL_UINT8(0, t->telemetry.sensorsAvailable & protocol::SENSOR_BATTERY);
    TEST_ASSERT_EQUAL_UINT16(0, t->telemetry.batteryMv);
  }
  // A voltage beside an absent reading is still not sent.
  battery = {false, 7.4f};
  ticks(2);
  const protocol::Frame *t = lastOf(Link::Usb, protocol::FrameType::Telemetry);
  TEST_ASSERT_EQUAL(board.tickNo, board.frames[(int)Link::Usb][board.frames[(int)Link::Usb].size() - 2].tick);
  TEST_ASSERT_EQUAL_UINT8(0, t->telemetry.sensorsAvailable);
  TEST_ASSERT_EQUAL_UINT16(0, t->telemetry.batteryMv);
}

// A present 7.40 V battery sets the bit and gives 7400 mV, on both links.
void test_present_battery_sets_the_bit_and_the_voltage()
{
  battery = {true, 7.40f};
  ticks(3);
  untilTelemetryTick();
  for (int l = 0; l < LINK_COUNT; l++)
  {
    const protocol::Frame *t = lastOf((Link)l, protocol::FrameType::Telemetry);
    TEST_ASSERT_NOT_NULL(t);
    TEST_ASSERT_EQUAL_UINT8(protocol::SENSOR_BATTERY, t->telemetry.sensorsAvailable);
    TEST_ASSERT_EQUAL_UINT16(7400, t->telemetry.batteryMv);
  }
}

// A present battery reading 0 V (on USB power, no pack) is still a reading:
// the bit is set and the field is 0 mV.
void test_present_battery_at_zero_volts_sets_the_bit()
{
  battery = {true, 0.0f};
  ticks(3);
  untilTelemetryTick();
  const protocol::Frame *t = lastOf(Link::Usb, protocol::FrameType::Telemetry);
  TEST_ASSERT_NOT_NULL(t);
  TEST_ASSERT_EQUAL_UINT8(protocol::SENSOR_BATTERY, t->telemetry.sensorsAvailable);
  TEST_ASSERT_EQUAL_UINT16(0, t->telemetry.batteryMv);
}

// The reported value is the telemetry tick's own reading.
void test_battery_is_the_telemetry_ticks_reading()
{
  ticks(3);
  untilTelemetryTick();
  battery = {true, 6.0f};
  tick();
  battery = {true, 7.25f};
  tick();
  const protocol::Frame *t = lastOf(Link::Bridge, protocol::FrameType::Telemetry);
  TEST_ASSERT_EQUAL(board.tickNo, board.frames[(int)Link::Bridge][board.frames[(int)Link::Bridge].size() - 2].tick);
  TEST_ASSERT_EQUAL_UINT16(7250, t->telemetry.batteryMv);
}

// --- mismatched versions -----------------------------------------------------------

// The bridge, with a gamepad, takes control; Stand, then Walk.
static void walkOnBridge()
{
  bridge().active = true;
  bridge().connected = true;
  bridge().translateY = 60;
  tick(); // the first frame after a gap only sets the counter baselines
  request(bridge(), RequestedMode::Stand);
  ticks(100);
  TEST_ASSERT_TRUE(bodyRunning());
  request(bridge(), RequestedMode::Walk);
  ticks(10);
  TEST_ASSERT_EQUAL((int)body::Mode::Walk, (int)state.body.mode);
}

// Spec controller-link "Mismatched versions": a version 4 bridge's frames are
// discarded, so its last version 5 command goes stale and the body sleeps
// after 1 s, as on a lost link.
void test_version_4_commands_go_stale_and_the_body_sleeps()
{
  walkOnBridge();
  const protocol::Decoder &d = state.links[(int)Link::Bridge].decoder;
  const uint32_t valid = d.validFrames();
  const uint32_t discarded = d.discardedFrames();
  bridge().version = 4;
  request(bridge(), RequestedMode::Walk); // a fresh request, in a version 4 frame
  // The last version 5 command was taken one tick before; it is fresh for
  // body::COMMAND_TIMEOUT_MS after that.
  ticks((int)(body::COMMAND_TIMEOUT_MS / LOOP_PERIOD_MS) - 1);
  TEST_ASSERT_EQUAL((int)body::Mode::Walk, (int)state.body.mode);
  TEST_ASSERT_TRUE(bodyRunning());
  ticks(2); // past 1 s: stale
  TEST_ASSERT_TRUE(state.body.mode != body::Mode::Walk);
  ticks(50);
  TEST_ASSERT_EQUAL((int)body::Mode::Sleep, (int)state.body.mode);
  TEST_ASSERT_EQUAL_UINT32(valid, d.validFrames());
  TEST_ASSERT_TRUE(d.discardedFrames() >= discarded + 50);
  const protocol::Frame *t = lastOf(Link::Bridge, protocol::FrameType::Telemetry);
  TEST_ASSERT_EQUAL((int)body::Mode::Sleep, t->telemetry.bodyMode);
}

// Spec controller-link "Older calibrator on USB": a version 4 calibrator's
// commands, with the controller flag and a mode request, never take control
// from the bridge.
void test_version_4_calibrator_on_usb_cannot_take_control()
{
  walkOnBridge();
  const protocol::Decoder &d = state.links[(int)Link::Usb].decoder;
  const uint32_t discarded = d.discardedFrames();
  usb().version = 4;
  usb().active = true;
  usb().connected = true;
  board.logs.clear();
  for (int i = 0; i < 50; i++)
  {
    if (i % 10 == 0)
      request(usb(), (i / 10) % 2 ? RequestedMode::Stand : RequestedMode::Sleep);
    tick();
    TEST_ASSERT_TRUE(state.lastSource == link_receiver::Source::Bridge);
  }
  TEST_ASSERT_EQUAL((int)body::Mode::Walk, (int)state.body.mode);
  // The robot keeps following the bridge.
  request(bridge(), RequestedMode::Stand);
  ticks(50);
  TEST_ASSERT_EQUAL((int)body::Mode::Stand, (int)state.body.mode);
  TEST_ASSERT_TRUE(state.lastSource == link_receiver::Source::Bridge);
  TEST_ASSERT_FALSE(has(board.logs, "operator source:"));
  TEST_ASSERT_EQUAL_UINT32(0, d.validFrames());
  TEST_ASSERT_TRUE(d.discardedFrames() >= discarded + 100);
}

// --- text --------------------------------------------------------------------------

void test_status_line_once_a_second()
{
  ticks(150);
  int n = 0;
  for (const std::string &s : board.logs)
    n += s.compare(0, 7, "supply ") == 0;
  TEST_ASSERT_EQUAL(3, n);
  TEST_ASSERT_TRUE(has(board.logs, "supply 0.50 A (avg "));
  TEST_ASSERT_TRUE(has(board.logs, "operator source") == false); // still none
}

void test_text_and_frames_in_loop_order()
{
  // Within one tick: fault text, then the LEDs, then frames, then the status line.
  ticks(49);
  supply = {0.5f, 7.5f};
  state.lastStatusMs = now + LOOP_PERIOD_MS - STATUS_PERIOD_MS; // the status line is due too
  tick();
  int fault = indexOf(board.events, "log fault latched: overvoltage");
  int leds = indexOf(board.events, "leds");
  int telemetry = indexOf(board.events, "usb telemetry");
  int status = indexOf(board.events, "log supply ");
  TEST_ASSERT_TRUE(fault >= 0 && leds > fault && telemetry > leds && status > telemetry);
  TEST_ASSERT_TRUE(indexOf(board.events, "bridge telemetry") < telemetry);
}

void test_serial_input_mode()
{
  state = RobotState();
  init(state, InputMode::Serial, LIMITS, protection::NO_BATTERY_LIMITS, now);
  Inputs in = {};
  in.power = supply;
  in.serial.command.mode = RequestedMode::Stand;
  for (int i = 0; i < 100; i++)
  {
    now += LOOP_PERIOD_MS;
    in.serial.command.issuedAtMs = now;
    in.serial.requestSeq = 1;
    in.serial.printReadings = i == 10;
    robot_tick::tick(state, in, now, board);
  }
  TEST_ASSERT_TRUE(bodyRunning());
  TEST_ASSERT_TRUE(board.leds.input == led_pattern::Input::Serial);
  TEST_ASSERT_EQUAL(0, (int)board.frames[0].size() + (int)board.frames[1].size());
  int n = 0;
  for (const std::string &s : board.logs)
    n += s.compare(0, 7, "supply ") == 0;
  TEST_ASSERT_EQUAL(3, n); // at 1 s, 2 s and on request
}

// --- Gestures ---

static void requestGesture(Frontend &f, uint8_t g)
{
  f.gesture = g;
  f.gestureCounter++;
}

void test_gesture_plays_over_usb_and_telemetry_reports_it()
{
  standOnUsb();
  requestGesture(usb(), protocol::GESTURE_WIGGLE);
  ticks(10);
  TEST_ASSERT_TRUE(state.body.mode == body::Mode::Perform);
  const protocol::Frame *t = lastOf(Link::Usb, protocol::FrameType::Telemetry);
  TEST_ASSERT_NOT_NULL(t);
  TEST_ASSERT_EQUAL(protocol::GESTURE_WIGGLE, t->telemetry.gesture);
  TEST_ASSERT_EQUAL((uint8_t)body::Mode::Perform, t->telemetry.bodyMode);
  ticks(250); // 5 s: the whole wiggle
  TEST_ASSERT_TRUE(state.body.mode == body::Mode::Stand);
  t = lastOf(Link::Usb, protocol::FrameType::Telemetry);
  TEST_ASSERT_EQUAL(0, t->telemetry.gesture);
}

void test_explicit_stand_request_ends_a_gesture()
{
  standOnUsb();
  requestGesture(usb(), protocol::GESTURE_SAY_HI);
  ticks(10);
  TEST_ASSERT_TRUE(state.body.mode == body::Mode::Perform);
  request(usb(), RequestedMode::Stand); // Stand again: a new explicit request
  ticks(60);                            // the first keyframe ends by 600 ms, the return takes 400 ms more
  TEST_ASSERT_TRUE(state.body.mode == body::Mode::Stand);
}

void test_fault_mid_gesture_stops_reporting_the_gesture()
{
  standOnUsb();
  requestGesture(usb(), protocol::GESTURE_SAY_HI);
  ticks(10);
  TEST_ASSERT_TRUE(state.body.mode == body::Mode::Perform);
  bridge().active = true;
  bridge().estop = true; // the e-stop stops the body mid-gesture
  ticks(10);
  TEST_ASSERT_FALSE(bodyRunning());
  const protocol::Frame *t = lastOf(Link::Usb, protocol::FrameType::Telemetry);
  TEST_ASSERT_NOT_NULL(t);
  TEST_ASSERT_EQUAL(0, t->telemetry.gesture);
}

void test_emergency_stop_preempts_held_ball_in_the_arrival_tick()
{
  standOnUsb();
  requestGesture(usb(), protocol::GESTURE_BALL);
  ticks(400);
  TEST_ASSERT_TRUE(state.body.mode == body::Mode::Perform);
  TEST_ASSERT_TRUE(state.body.perform.stage == gesture::Stage::Holding);
  bridge().active = true;
  bridge().estop = true;
  tick();
  TEST_ASSERT_FALSE(bodyRunning());
  TEST_ASSERT_TRUE(board.inhibited);
  TEST_ASSERT_FALSE(board.on);
  TEST_ASSERT_TRUE(state.body.perform.stage == gesture::Stage::Holding);
}

void test_gesture_from_the_idle_bridge_is_ignored()
{
  standOnUsb();
  bridge().active = true; // no gamepad: not in control
  tick();
  requestGesture(bridge(), protocol::GESTURE_WIGGLE);
  ticks(10);
  TEST_ASSERT_TRUE(state.body.mode == body::Mode::Stand);
}

// --- Bridge link state in telemetry ---

void test_usb_telemetry_reports_the_bridge_link()
{
  standOnUsb();
  // Not yet running: down, no counts.
  const protocol::Frame *t = lastOf(Link::Usb, protocol::FrameType::Telemetry);
  TEST_ASSERT_NOT_NULL(t);
  TEST_ASSERT_EQUAL_HEX8(0, t->telemetry.flags &
                                (protocol::TELEMETRY_BRIDGE_LINK_UP | protocol::TELEMETRY_BRIDGE_GAMEPAD));
  // A bridge without a gamepad: up, no gamepad, rising counts.
  bridge().active = true;
  ticks(10);
  t = lastOf(Link::Usb, protocol::FrameType::Telemetry);
  TEST_ASSERT_TRUE(t->telemetry.flags & protocol::TELEMETRY_BRIDGE_LINK_UP);
  TEST_ASSERT_FALSE(t->telemetry.flags & protocol::TELEMETRY_BRIDGE_GAMEPAD);
  uint16_t before = t->telemetry.bridgeValidFrames;
  TEST_ASSERT_TRUE(before >= 5);
  ticks(10);
  t = lastOf(Link::Usb, protocol::FrameType::Telemetry);
  TEST_ASSERT_TRUE(t->telemetry.bridgeValidFrames > before);
  // The same counts reach the bridge as its own.
  const protocol::Frame *b = lastOf(Link::Bridge, protocol::FrameType::Telemetry);
  TEST_ASSERT_NOT_NULL(b);
  TEST_ASSERT_EQUAL_UINT16(b->telemetry.validFrames, b->telemetry.bridgeValidFrames);
  // A gamepad on the bridge (a conflict with USB, but the state is reported).
  bridge().connected = true;
  ticks(5);
  t = lastOf(Link::Usb, protocol::FrameType::Telemetry);
  TEST_ASSERT_TRUE(t->telemetry.flags & protocol::TELEMETRY_BRIDGE_GAMEPAD);
  // Unplugged: down within the link-gap time.
  bridge().active = false;
  ticks((link_receiver::LINK_GAP_MS / LOOP_PERIOD_MS) + 6);
  t = lastOf(Link::Usb, protocol::FrameType::Telemetry);
  TEST_ASSERT_EQUAL_HEX8(0, t->telemetry.flags &
                                (protocol::TELEMETRY_BRIDGE_LINK_UP | protocol::TELEMETRY_BRIDGE_GAMEPAD));
}

// --- bench simulation ----------------------------------------------------------------

static const protection::Reading USB_ONLY = {0, 0.05f};

// Enters simulation as the firmware does: the board first, then the tick sees
// the entry (reported once) and the modelled supply from then on.
static void enterSimulation()
{
  board.enterSimulation();
  bench.simulated = true;
  bench.indication = led_pattern::Bench::Simulating;
  bench.event = BenchEvent::Entered;
}

static bool printable(const std::string &line)
{
  for (size_t i = 0; i < line.size(); i++)
  {
    unsigned char c = (unsigned char)line[i];
    if (!((c >= 0x20 && c < 0x7f) || c == '\t' || c == '\r' || c == '\n'))
      return false;
  }
  return true;
}

// USB holds Stand on a robot with no servo supply; then simulation is entered.
static void simulateWithStandHeld()
{
  supply = USB_ONLY;
  usb().active = true;
  usb().connected = true;
  tick();
  request(usb(), RequestedMode::Stand);
  ticks(20);
  TEST_ASSERT_FALSE(bodyRunning());
  enterSimulation();
}

static void standInSimulation()
{
  simulateWithStandHeld();
  ticks(30);
  request(usb(), RequestedMode::Stand);
  ticks(100);
  TEST_ASSERT_TRUE(bodyRunning());
  TEST_ASSERT_EQUAL((int)body::Mode::Stand, (int)state.body.mode);
}

void test_simulation_flag_clear_with_bench_zero_and_set_in_simulation()
{
  supply = USB_ONLY;
  usb().active = true;
  ticks(10);
  const protocol::Frame *t = lastOf(Link::Usb, protocol::FrameType::Telemetry);
  TEST_ASSERT_NOT_NULL(t);
  TEST_ASSERT_EQUAL_HEX8(0, t->telemetry.flags & protocol::TELEMETRY_SIMULATED);
  enterSimulation();
  board.frames[(int)Link::Usb].clear();
  board.frames[(int)Link::Bridge].clear();
  ticks(20);
  for (int l = 0; l < LINK_COUNT; l++)
  {
    int telemetry = 0;
    for (const SentFrame &f : board.frames[l])
      if (f.frame.type == protocol::FrameType::Telemetry)
      {
        telemetry++;
        TEST_ASSERT_EQUAL_HEX8(protocol::TELEMETRY_SIMULATED, f.frame.telemetry.flags & protocol::TELEMETRY_SIMULATED);
      }
    TEST_ASSERT_EQUAL(10, telemetry);
  }
}

void test_simulation_accepts_the_modelled_supply_after_500_ms_and_waits_for_a_request()
{
  simulateWithStandHeld();
  tick(); // the entry tick: the modelled 6 V from here
  for (uint32_t waited = LOOP_PERIOD_MS; waited < protection::SUPPLY_SETTLE_MS; waited += LOOP_PERIOD_MS)
  {
    tick();
    TEST_ASSERT_FALSE(board.leds.supplyAccepted);
  }
  tick(); // 500 ms after entry
  TEST_ASSERT_TRUE(board.leds.supplyAccepted);
  // The Stand held from before the entry starts nothing.
  ticks(20);
  TEST_ASSERT_FALSE(bodyRunning());
  request(usb(), RequestedMode::Stand);
  tick();
  TEST_ASSERT_TRUE(bodyRunning());
  TEST_ASSERT_TRUE(has(board.logs, "output allowed: starting movement"));
  ticks(100);
  TEST_ASSERT_EQUAL((int)body::Mode::Stand, (int)state.body.mode);
  TEST_ASSERT_FALSE(board.on); // the real port never switched on
  TEST_ASSERT_EQUAL(1, board.forceOffs);
}

void test_simulation_telemetry_reports_the_modelled_reading_and_output_on()
{
  standInSimulation();
  ticks(5);
  const protocol::Frame *t = lastOf(Link::Usb, protocol::FrameType::Telemetry);
  TEST_ASSERT_NOT_NULL(t);
  TEST_ASSERT_TRUE(t->telemetry.outputsOn);
  TEST_ASSERT_EQUAL_UINT16(6000, t->telemetry.voltageMv);
  // Standing still: the idle draw of 18 powered servos.
  TEST_ASSERT_UINT16_WITHIN(1, (uint16_t)lroundf(18 * bench_model::IDLE_A_PER_SERVO * 1000), t->telemetry.currentMa);
  const protocol::Frame *p = lastOf(Link::Usb, protocol::FrameType::Pose);
  TEST_ASSERT_NOT_NULL(p);
  TEST_ASSERT_TRUE(p->pose.flags & protocol::POSE_OUTPUTS_ON);
  TEST_ASSERT_EQUAL_UINT16(board.model().desiredUs[0], p->pose.joints[0].pulseUs);
  TEST_ASSERT_FALSE(board.on);
}

// Spec controller-link "Battery voltage sensing", scenario "Bench simulation":
// the supply is modelled, but the battery reported is the measured one the
// tick is given.
void test_simulation_reports_the_measured_battery()
{
  battery = {true, 7.62f};
  standInSimulation();
  ticks(2);
  const protocol::Frame *t = lastOf(Link::Usb, protocol::FrameType::Telemetry);
  TEST_ASSERT_NOT_NULL(t);
  TEST_ASSERT_TRUE(t->telemetry.flags & protocol::TELEMETRY_SIMULATED);
  TEST_ASSERT_EQUAL_UINT8(protocol::SENSOR_BATTERY, t->telemetry.sensorsAvailable);
  TEST_ASSERT_EQUAL_UINT16(7620, t->telemetry.batteryMv);
}

// Design D4: in simulation the window takes the modelled readings, and its
// extremes bracket the point values as in live mode.
void test_simulation_supply_window_brackets_the_modelled_readings()
{
  standInSimulation();
  usb().translateY = 100;
  request(usb(), RequestedMode::Walk);
  board.frames[(int)Link::Usb].clear();
  ticks(100);
  int frames = 0;
  for (const SentFrame &f : board.frames[(int)Link::Usb])
  {
    if (f.frame.type != protocol::FrameType::Telemetry)
      continue;
    frames++;
    const protocol::Telemetry &t = f.frame.telemetry;
    TEST_ASSERT_TRUE(t.windowMinVoltageMv <= t.voltageMv);
    TEST_ASSERT_TRUE(t.windowMaxCurrentMa >= t.currentMa);
    // The window is this tick's reading and the one before.
    const protection::Reading &a = powerByTick[f.tick - 1];
    const protection::Reading &b = powerByTick[f.tick];
    TEST_ASSERT_UINT16_WITHIN(1, (uint16_t)lroundf(fminf(a.voltageV, b.voltageV) * 1000), t.windowMinVoltageMv);
    TEST_ASSERT_UINT16_WITHIN(1, (uint16_t)lroundf(fmaxf(a.currentA, b.currentA) * 1000), t.windowMaxCurrentMa);
  }
  TEST_ASSERT_EQUAL(50, frames);
}

// Spec controller-link "Telemetry frames": in simulation the extremes are of
// modelled readings only, even in the first window, which began live.
void test_simulation_entry_restarts_the_supply_window()
{
  supply = USB_ONLY;
  usb().active = true;
  ticks(3);
  while (state.telemetryTick != 1) // the next tick sends telemetry
    tick();
  enterSimulation();
  tick();
  const protocol::Frame *t = lastOf(Link::Usb, protocol::FrameType::Telemetry);
  TEST_ASSERT_NOT_NULL(t);
  TEST_ASSERT_EQUAL(board.tickNo, board.frames[(int)Link::Usb][board.frames[(int)Link::Usb].size() - 2].tick);
  TEST_ASSERT_EQUAL_HEX8(protocol::TELEMETRY_SIMULATED, t->telemetry.flags & protocol::TELEMETRY_SIMULATED);
  TEST_ASSERT_EQUAL_UINT16(6000, t->telemetry.voltageMv);
  TEST_ASSERT_EQUAL_UINT16(t->telemetry.voltageMv, t->telemetry.windowMinVoltageMv);
  TEST_ASSERT_EQUAL_UINT16(t->telemetry.currentMa, t->telemetry.windowMaxCurrentMa);
}

void test_simulation_supply_fault_latches_stops_the_body_and_survives_a_clear()
{
  standInSimulation();
  request(usb(), RequestedMode::Walk);
  usb().translateY = 100;
  ticks(50);
  bench.supplyFault = true; // a real supply measured
  tick();
  TEST_ASSERT_TRUE(state.protection.faults & protection::SIMULATION_SUPPLY);
  TEST_ASSERT_FALSE(bodyRunning());
  TEST_ASSERT_TRUE(has(board.logs, "fault latched: simulation supply"));
  TEST_ASSERT_TRUE(has(board.logs, "movement stopped"));
  TEST_ASSERT_FALSE(board.model().on);
  TEST_ASSERT_EQUAL_HEX16(protection::SIMULATION_SUPPLY, board.leds.faults & protection::SIMULATION_SUPPLY);
  usb().clearCounter++;
  ticks(5);
  request(usb(), RequestedMode::Stand);
  ticks(50);
  TEST_ASSERT_TRUE(state.protection.faults & protection::SIMULATION_SUPPLY);
  TEST_ASSERT_FALSE(bodyRunning());
  const protocol::Frame *t = lastOf(Link::Usb, protocol::FrameType::Telemetry);
  TEST_ASSERT_EQUAL_HEX16(protection::SIMULATION_SUPPLY, t->telemetry.faults & protection::SIMULATION_SUPPLY);
  TEST_ASSERT_FALSE(t->telemetry.outputsOn);
  TEST_ASSERT_FALSE(board.on);
}

void test_simulation_status_line_and_log_lines()
{
  supply = USB_ONLY;
  ticks(STATUS_PERIOD_MS / LOOP_PERIOD_MS + 1);
  for (const std::string &l : board.logs)
    if (l.compare(0, 7, "supply ") == 0)
      TEST_ASSERT_TRUE(l.find("SIMULATION") == std::string::npos);
  enterSimulation();
  board.logs.clear();
  ticks(STATUS_PERIOD_MS / LOOP_PERIOD_MS + 1);
  int entered = 0, status = 0;
  for (const std::string &l : board.logs)
  {
    TEST_ASSERT_TRUE(printable(l));
    entered += l == "bench simulation: entered\n";
    if (l.compare(0, 7, "supply ") == 0)
    {
      status++;
      TEST_ASSERT_TRUE(l.find("; SIMULATION\n") != std::string::npos);
      TEST_ASSERT_TRUE(l.find("6.00 V") != std::string::npos); // the modelled reading
    }
  }
  TEST_ASSERT_EQUAL(1, entered);
  TEST_ASSERT_TRUE(status >= 1);
}

void test_simulation_refusals_are_logged_once()
{
  const BenchEvent events[] = {BenchEvent::RefusedSupply, BenchEvent::RefusedUsb};
  const char *const lines[] = {"bench simulation refused: servo supply present\n",
                               "bench simulation refused: no USB host\n"};
  for (int i = 0; i < 2; i++)
  {
    board.logs.clear();
    bench.event = events[i];
    bench.indication = i == 0 ? led_pattern::Bench::RefusedSupply : led_pattern::Bench::RefusedUsb;
    tick();
    TEST_ASSERT_EQUAL((int)bench.indication, (int)board.leds.bench);
    ticks(10);
    int n = 0;
    for (const std::string &l : board.logs)
    {
      TEST_ASSERT_TRUE(printable(l));
      n += l == lines[i];
    }
    TEST_ASSERT_EQUAL(1, n);
  }
  TEST_ASSERT_FALSE(board.simulated());
}

// --- battery protection (low-battery-shutdown) ---------------------------------------

// The default 2S battery limits (design D6).
static const protection::BatteryLimits PACK = {true, 2, 3.60f, 3.50f, 3.80f, 5000};
// The first tick's battery reading carries no time; the 51st completes the
// 1 s window (50 readings of 20 ms).
static const int WINDOW_TICK = 51;
static const int DEBOUNCE_TICKS = 5000 / (int)LOOP_PERIOD_MS;

// Restarts the robot with battery protection on and a pack at @p volts.
static void initWithPack(float volts)
{
  state = RobotState();
  init(state, InputMode::Links, LIMITS, PACK, now);
  battery = {true, volts};
}

static bool lowBattery()
{
  return (state.protection.faults & protection::LOW_BATTERY) != 0;
}

static bool batteryLow(const protocol::Frame &f)
{
  return (f.telemetry.flags & protocol::TELEMETRY_BATTERY_LOW) != 0;
}

static protection::BatteryStatus packStatus()
{
  return protection::status(state.battery, lowBattery());
}

static int countLogs(const std::string &prefix)
{
  int n = 0;
  for (const std::string &l : board.logs)
    n += l.compare(0, prefix.size(), prefix) == 0;
  return n;
}

static bool anyLogContains(const std::string &needle)
{
  for (const std::string &l : board.logs)
    if (l.find(needle) != std::string::npos)
      return true;
  return false;
}

// USB holds Walk from the first tick: one mode request, repeated with the
// same sequence number.
static void holdWalkFromTheFirstTick()
{
  usb().active = true;
  usb().connected = true;
  usb().translateY = 100;
  request(usb(), RequestedMode::Walk);
}

// Walk with the pack at @p volts until the body walks.
static void walkWithPack(float volts)
{
  initWithPack(volts);
  holdWalkFromTheFirstTick();
  ticks(WINDOW_TICK);
  TEST_ASSERT_TRUE(bodyRunning());
  ticks(100);
  TEST_ASSERT_EQUAL((int)body::Mode::Walk, (int)state.body.mode);
  TEST_ASSERT_TRUE(board.on);
}

void test_battery_start_up_line_names_the_limits()
{
  initWithPack(8.2f);
  tick();
  TEST_ASSERT_EQUAL(1, countLogs("battery protection: 2 cells; warning 7.20 V, shutdown 7.00 V, restore 7.60 V\n"));
}

void test_battery_off_without_a_measurement()
{
  ticks(STATUS_PERIOD_MS / LOOP_PERIOD_MS + 1);
  TEST_ASSERT_EQUAL(1, countLogs("battery protection off"));
  std::vector<std::string> lines = statusLines();
  TEST_ASSERT_TRUE(lines.size() >= 1);
  for (const std::string &l : lines)
  {
    TEST_ASSERT_TRUE(l.find("; battery off") != std::string::npos);
    TEST_ASSERT_TRUE(l.size() < (size_t)MAX_LOG_LINE - 1); // not truncated
  }
}

// Spec power-protection "Shutdown under load", "Low-battery indication" and
// controller-link "Shutdown in telemetry".
void test_battery_flat_while_walking_sleeps_folds_and_switches_output_off()
{
  walkWithPack(8.2f);
  battery = {true, 6.9f};
  int latchedAt = -1;
  for (int i = 0; i < 300 && latchedAt < 0; i++)
  {
    tick();
    if (lowBattery())
      latchedAt = i;
  }
  TEST_ASSERT_TRUE(latchedAt >= 0);              // within 6 s
  TEST_ASSERT_TRUE(latchedAt >= DEBOUNCE_TICKS); // not before the debounce
  TEST_ASSERT_EQUAL(1, countLogs("fault latched: low battery ("));
  for (const std::string &l : board.logs)
    if (l.compare(0, 27, "fault latched: low battery ") == 0)
    {
      TEST_ASSERT_TRUE(l.find(" V, ") != std::string::npos);
      TEST_ASSERT_TRUE(l.find(" V/cell): unplug the battery\n") != std::string::npos);
    }
  TEST_ASSERT_EQUAL((int)body::Mode::Sleep, (int)state.body.mode);
  for (int i = 0; i < 200 && board.on; i++)
    tick();
  TEST_ASSERT_FALSE(board.on); // folded, then output off
  TEST_ASSERT_TRUE(state.supervisor.runState == protection::RunState::Running);
  untilTelemetry();
  for (int l = 0; l < LINK_COUNT; l++)
  {
    const protocol::Frame *t = lastOf((Link)l, protocol::FrameType::Telemetry);
    TEST_ASSERT_EQUAL_HEX16(protection::LOW_BATTERY, t->telemetry.faults & protection::LOW_BATTERY);
    TEST_ASSERT_TRUE(batteryLow(*t));
    TEST_ASSERT_FALSE(bodyStopped(*t));
    TEST_ASSERT_EQUAL_UINT16(6900, t->telemetry.batteryMv);
  }
  TEST_ASSERT_EQUAL_HEX16(protection::LOW_BATTERY, board.leds.faults & protection::LOW_BATTERY);

  // Spec "Rested flat pack": recovered above the warning, below the restore.
  battery = {true, 7.5f};
  ticks(60);
  usb().clearCounter++;
  ticks(5);
  TEST_ASSERT_TRUE(lowBattery());
  TEST_ASSERT_TRUE(packStatus().warning);
  // Spec "Charged pack while the robot stays powered".
  battery = {true, 7.7f};
  ticks(60);
  TEST_ASSERT_TRUE(packStatus().warning); // until the clear
  usb().clearCounter++;
  tick();
  TEST_ASSERT_FALSE(lowBattery());
  TEST_ASSERT_FALSE(packStatus().warning);
  ticks(60);
  TEST_ASSERT_EQUAL((int)body::Mode::Sleep, (int)state.body.mode); // the held Walk is no new request
  TEST_ASSERT_FALSE(board.on);
  request(usb(), RequestedMode::Walk);
  ticks(100);
  TEST_ASSERT_TRUE(board.on);
  TEST_ASSERT_TRUE(state.body.mode != body::Mode::Sleep);
}

// Spec "Pack unplugged while USB keeps the robot powered".
void test_battery_fault_survives_a_clear_with_no_pack()
{
  walkWithPack(8.2f);
  battery = {true, 6.9f};
  ticks(300);
  TEST_ASSERT_TRUE(lowBattery());
  battery = {true, 0.02f}; // below 2.0 V per cell: no battery
  ticks(60);
  usb().clearCounter++;
  ticks(5);
  TEST_ASSERT_TRUE(lowBattery());
  untilTelemetry();
  const protocol::Frame *t = lastOf(Link::Usb, protocol::FrameType::Telemetry);
  TEST_ASSERT_TRUE(batteryLow(*t));
  TEST_ASSERT_EQUAL_HEX16(protection::LOW_BATTERY, t->telemetry.faults & protection::LOW_BATTERY);
}

// Runs @p n ticks with Walk held and checks the body never starts.
static void tickHeldWithoutStart(int n, int firstTick, int *latchedTick, int *warnFrameTick)
{
  for (int i = 0; i < n; i++)
  {
    size_t framesBefore[LINK_COUNT];
    for (int l = 0; l < LINK_COUNT; l++)
      framesBefore[l] = board.frames[l].size();
    tick();
    int tickNo = firstTick + i;
    TEST_ASSERT_TRUE(state.supervisor.runState == protection::RunState::NotStarted);
    TEST_ASSERT_EQUAL(0, board.applies);
    TEST_ASSERT_FALSE(board.on);
    for (int l = 0; l < LINK_COUNT; l++)
      for (size_t k = framesBefore[l]; k < board.frames[l].size(); k++)
      {
        const protocol::Frame &f = board.frames[l][k].frame;
        if (f.type != protocol::FrameType::Telemetry)
          continue;
        TEST_ASSERT_TRUE(bodyStopped(f));
        // The flag from the first frame after the window fills, not before.
        TEST_ASSERT_EQUAL(tickNo > WINDOW_TICK, batteryLow(f));
        if (batteryLow(f) && *warnFrameTick < 0)
          *warnFrameTick = tickNo;
      }
    if (lowBattery() && *latchedTick < 0)
      *latchedTick = tickNo;
  }
}

// Spec "Flat battery at power-up".
void test_battery_flat_at_power_up_never_starts_and_latches_after_the_debounce()
{
  initWithPack(6.9f);
  holdWalkFromTheFirstTick();
  int latched = -1, warnFrame = -1;
  tickHeldWithoutStart(400, 1, &latched, &warnFrame);
  TEST_ASSERT_EQUAL(WINDOW_TICK + DEBOUNCE_TICKS, latched);
  TEST_ASSERT_EQUAL(WINDOW_TICK + 1, warnFrame);
  TEST_ASSERT_TRUE(board.leds.supplyAccepted); // output allowed
}

// Spec "Low pack refused at power-up" and "Refused start needs a new request".
void test_battery_low_pack_refused_at_power_up_needs_a_new_request()
{
  initWithPack(7.1f);
  holdWalkFromTheFirstTick();
  int latched = -1, warnFrame = -1;
  int refusedAt = -1;
  for (int i = 1; i <= 400; i++)
  {
    size_t before = board.logs.size();
    tickHeldWithoutStart(1, i, &latched, &warnFrame);
    for (size_t k = before; k < board.logs.size(); k++)
      if (board.logs[k].compare(0, 14, "start refused:") == 0)
      {
        TEST_ASSERT_EQUAL(-1, refusedAt); // reported once
        refusedAt = i;
        TEST_ASSERT_TRUE(board.logs[k].find("7.10 V (3.55 V/cell)") != std::string::npos);
        TEST_ASSERT_TRUE(board.logs[k].find("charge the battery") != std::string::npos);
      }
  }
  TEST_ASSERT_EQUAL(-1, latched); // between the shutdown and the warning
  TEST_ASSERT_EQUAL(WINDOW_TICK, refusedAt);
  TEST_ASSERT_EQUAL(WINDOW_TICK + 1, warnFrame);
  TEST_ASSERT_EQUAL(1, countLogs("battery low: 7.10 V (3.55 V/cell): charge the battery\n"));

  // A charged pack with the same request held: no start.
  battery = {true, 8.2f};
  ticks(100);
  TEST_ASSERT_FALSE(packStatus().warning);
  TEST_ASSERT_EQUAL(1, countLogs("battery restored: "));
  TEST_ASSERT_TRUE(state.supervisor.runState == protection::RunState::NotStarted);
  TEST_ASSERT_EQUAL(0, board.applies);
  request(usb(), RequestedMode::Walk);
  tick();
  TEST_ASSERT_TRUE(bodyRunning());
}

// Spec "Low-battery indication": new attempts faster than once a second are
// reported once a second.
void test_battery_refusals_are_reported_at_most_once_a_second()
{
  initWithPack(7.1f);
  holdWalkFromTheFirstTick();
  std::vector<uint32_t> reportedAt;
  for (int i = 0; i < 400; i++)
  {
    request(usb(), RequestedMode::Walk); // a new request every tick
    size_t before = board.logs.size();
    tick();
    TEST_ASSERT_FALSE(bodyRunning());
    for (size_t k = before; k < board.logs.size(); k++)
      if (board.logs[k].compare(0, 14, "start refused:") == 0)
        reportedAt.push_back(now);
  }
  TEST_ASSERT_EQUAL(0, board.applies);
  // From the window (tick 51) to tick 400: 7 seconds' worth, one a second.
  TEST_ASSERT_EQUAL(7, (int)reportedAt.size());
  for (size_t k = 1; k < reportedAt.size(); k++)
    TEST_ASSERT_EQUAL_UINT32(BATTERY_REFUSAL_REPORT_MS, reportedAt[k] - reportedAt[k - 1]);
}

// Spec "Usable pack allowed".
void test_battery_usable_pack_starts_once_the_window_fills()
{
  initWithPack(7.4f);
  holdWalkFromTheFirstTick();
  for (int i = 1; i < WINDOW_TICK; i++)
  {
    tick();
    TEST_ASSERT_FALSE(bodyRunning());
  }
  tick();
  TEST_ASSERT_TRUE(bodyRunning());
  ticks(100);
  TEST_ASSERT_EQUAL((int)body::Mode::Walk, (int)state.body.mode);
  TEST_ASSERT_FALSE(anyLogContains("charge"));
}

// A flat pack at rest, then a charged one: one frame carrying the clear and a
// new request starts the body on that tick.
void test_battery_flat_at_rest_then_charged_starts_on_the_clear_and_request()
{
  initWithPack(6.9f);
  holdWalkFromTheFirstTick();
  ticks(WINDOW_TICK + DEBOUNCE_TICKS);
  TEST_ASSERT_TRUE(lowBattery());
  TEST_ASSERT_TRUE(state.supervisor.runState == protection::RunState::NotStarted);
  TEST_ASSERT_TRUE(board.leds.supplyAccepted); // output allowed
  battery = {true, 8.2f};
  ticks(60);
  TEST_ASSERT_TRUE(lowBattery());
  board.logs.clear();
  usb().clearCounter++;
  request(usb(), RequestedMode::Walk);
  tick();
  TEST_ASSERT_FALSE(lowBattery());
  TEST_ASSERT_TRUE(bodyRunning());
  ticks(50);
  TEST_ASSERT_FALSE(anyLogContains("charge"));
}

// Spec "Stop under load does not raise the warning", the rested half: an
// emergency stop at a rested 7.45 V, cleared with a new request within
// 0.5 s; the body starts on the tick the window has refilled.
void test_battery_restart_after_a_stop_waits_for_the_window_to_refill()
{
  walkWithPack(7.45f);
  usb().estop = true;
  tick();
  TEST_ASSERT_FALSE(bodyRunning());
  int stopTick = board.tickNo;
  ticks(5);
  usb().estop = false;
  usb().clearCounter++;
  request(usb(), RequestedMode::Walk);
  int startTick = -1;
  for (int i = 0; i < 200 && startTick < 0; i++)
  {
    tick();
    if (bodyRunning())
      startTick = board.tickNo;
  }
  // The guard sees the stop on the next tick, which restarts the window;
  // 50 readings then refill it.
  TEST_ASSERT_EQUAL(stopTick + 1 + 50, startTick);
  TEST_ASSERT_FALSE(packStatus().warning);
  TEST_ASSERT_FALSE(lowBattery());
}

// Spec "No start loop after a warning".
void test_battery_no_start_loop_after_a_warning()
{
  walkWithPack(7.25f);
  battery = {true, 7.1f};
  int belowAt = -1, warnAt = -1;
  for (int i = 0; i < 300; i++)
  {
    tick();
    protection::BatteryStatus b = packStatus();
    if (belowAt < 0 && b.averageValid && b.averageV < 7.2f)
      belowAt = board.tickNo;
    if (warnAt < 0 && b.warning)
      warnAt = board.tickNo;
    TEST_ASSERT_TRUE(bodyRunning());
  }
  TEST_ASSERT_TRUE(belowAt > 0);
  TEST_ASSERT_EQUAL(belowAt + DEBOUNCE_TICKS, warnAt); // about 5.33 s after the step
  TEST_ASSERT_EQUAL((int)body::Mode::Walk, (int)state.body.mode);
  untilTelemetry();
  TEST_ASSERT_TRUE(batteryLow(*lastOf(Link::Bridge, protocol::FrameType::Telemetry)));
  // An emergency stop, cleared; the pack rests at 7.3 V.
  usb().estop = true;
  tick();
  usb().estop = false;
  usb().clearCounter++;
  battery = {true, 7.3f};
  ticks(5);
  TEST_ASSERT_EQUAL_HEX16(0, state.protection.faults);
  request(usb(), RequestedMode::Walk);
  for (int i = 0; i < 400; i++)
  {
    tick();
    TEST_ASSERT_TRUE(state.supervisor.runState == protection::RunState::Stopped);
  }
  battery = {true, 7.7f};
  ticks(60);
  TEST_ASSERT_FALSE(packStatus().warning);
  TEST_ASSERT_EQUAL(1, countLogs("battery restored: "));
  TEST_ASSERT_FALSE(bodyRunning());
  request(usb(), RequestedMode::Walk);
  tick();
  TEST_ASSERT_TRUE(bodyRunning());
}

// Spec "Warning does not stop a running body".
void test_battery_warning_leaves_a_running_body_free_to_sleep_and_stand()
{
  walkWithPack(7.25f);
  battery = {true, 7.1f};
  ticks(300);
  TEST_ASSERT_TRUE(packStatus().warning);
  TEST_ASSERT_EQUAL(1, countLogs("battery low: "));
  TEST_ASSERT_EQUAL((int)body::Mode::Walk, (int)state.body.mode);
  request(usb(), RequestedMode::Sleep);
  for (int i = 0; i < 200 && board.on; i++)
    tick();
  TEST_ASSERT_FALSE(board.on);
  TEST_ASSERT_EQUAL((int)body::Mode::Sleep, (int)state.body.mode);
  request(usb(), RequestedMode::Stand);
  ticks(100);
  TEST_ASSERT_TRUE(board.on);
  TEST_ASSERT_EQUAL((int)body::Mode::Stand, (int)state.body.mode);
  TEST_ASSERT_FALSE(lowBattery());
}

// Spec "USB power only": the status line reports no battery.
void test_battery_status_line_reports_voltage_and_state()
{
  initWithPack(0.02f);
  ticks(STATUS_PERIOD_MS / LOOP_PERIOD_MS + 1);
  TEST_ASSERT_TRUE(statusLines().back().find("; battery 0.02 V, no battery") != std::string::npos);
  battery = {true, 8.2f};
  board.logs.clear();
  ticks(STATUS_PERIOD_MS / LOOP_PERIOD_MS + 1);
  std::string line = statusLines().back();
  TEST_ASSERT_TRUE(line.find("; battery 8.20 V (avg 8.20 V), ok") != std::string::npos);
  TEST_ASSERT_TRUE(line.size() < (size_t)MAX_LOG_LINE - 1);
  TEST_ASSERT_FALSE(packStatus().warning);
}

// Spec bench-simulation "Simulation on USB alone".
void test_battery_simulation_with_no_pack_is_idle()
{
  initWithPack(0.02f);
  standInSimulation();
  ticks(400);
  TEST_ASSERT_FALSE(lowBattery());
  TEST_ASSERT_FALSE(packStatus().warning);
  TEST_ASSERT_TRUE(statusLines().back().find("battery 0.02 V, no battery; SIMULATION") != std::string::npos);
}

// Spec bench-simulation "Flat pack during simulation".
void test_battery_flat_pack_in_simulation_sleeps_the_modelled_body()
{
  initWithPack(8.2f);
  standInSimulation();
  battery = {true, 6.9f};
  ticks(300);
  TEST_ASSERT_TRUE(lowBattery());
  for (int i = 0; i < 200 && board.model().on; i++)
    tick();
  TEST_ASSERT_FALSE(board.model().on);
  TEST_ASSERT_EQUAL((int)body::Mode::Sleep, (int)state.body.mode);
  TEST_ASSERT_TRUE(board.simulated());
  TEST_ASSERT_FALSE(board.on); // no real servo output
  untilTelemetry();
  const protocol::Frame *t = lastOf(Link::Usb, protocol::FrameType::Telemetry);
  TEST_ASSERT_TRUE(t->telemetry.flags & protocol::TELEMETRY_SIMULATED);
  TEST_ASSERT_EQUAL_HEX16(protection::LOW_BATTERY, t->telemetry.faults & protection::LOW_BATTERY);
}

int main()
{
  UNITY_BEGIN();
  RUN_TEST(test_first_tick_names_the_servo_profile);
  RUN_TEST(test_first_tick_logs_the_banner_then_the_profile);
  RUN_TEST(test_banner_names_unknown_by_default_and_follows_its_rules);
  RUN_TEST(test_one_banner_when_connected_from_the_first_tick);
  RUN_TEST(test_banner_again_on_each_connect);
  RUN_TEST(test_banner_is_the_first_line_of_its_tick);
  RUN_TEST(test_banner_due_matches_the_banner);
  RUN_TEST(test_diagnostics_on_both_links_after_telemetry);
  RUN_TEST(test_diagnostics_window_is_the_same_on_both_links);
  RUN_TEST(test_refusal_on_one_link_does_not_stop_the_other);
  RUN_TEST(test_diagnostics_after_both_links_refused_report_one_window);
  RUN_TEST(test_diagnostics_contents);
  RUN_TEST(test_diagnostics_window_holds_the_two_previous_ticks);
  RUN_TEST(test_diagnostics_report_the_budget_slowing_walking);
  RUN_TEST(test_backstop_holds_a_fast_command_back);
  RUN_TEST(test_backstop_is_reported_on_its_own_console_line);
  RUN_TEST(test_first_pulse_after_output_switches_on_is_not_limited);
  RUN_TEST(test_output_switches_on_two_legs_per_tick);
  RUN_TEST(test_walking_up_to_the_default_dial_never_engages_the_backstop);
  RUN_TEST(test_boots_into_stand_on_a_fresh_request);
  RUN_TEST(test_stale_command_never_starts_the_body);
  RUN_TEST(test_command_going_stale_puts_the_body_to_sleep);
  RUN_TEST(test_emergency_stop_acts_in_the_tick_its_frame_arrives);
  RUN_TEST(test_clear_does_nothing_while_the_stop_is_signalled_and_restart_needs_a_request);
  RUN_TEST(test_body_stopped_before_the_first_start);
  RUN_TEST(test_emergency_stop_while_walking_sets_body_stopped_until_the_restart);
  RUN_TEST(test_sleep_only_fault_keeps_body_stopped_clear);
  RUN_TEST(test_conflict_between_links_sleeps_and_is_reported);
  RUN_TEST(test_calibration_set_rejected_outside_calibrate);
  RUN_TEST(test_calibration_set_accepted_in_calibrate_and_applied_at_the_rate_limit);
  RUN_TEST(test_telemetry_reports_the_start_gait_before_the_body_starts);
  RUN_TEST(test_telemetry_every_second_tick_on_both_links);
  RUN_TEST(test_ten_ticks_carry_five_rounds_on_each_link);
  RUN_TEST(test_pose_on_both_links_the_tick_after_telemetry);
  RUN_TEST(test_telemetry_reports_each_links_own_frame_counts);
  RUN_TEST(test_supply_window_carries_the_peak_before_the_telemetry_tick);
  RUN_TEST(test_supply_window_includes_the_telemetry_tick);
  RUN_TEST(test_supply_window_refused_on_both_links_is_not_carried_on);
  RUN_TEST(test_supply_window_clamps_to_16_bits);
  RUN_TEST(test_absent_battery_leaves_the_bit_clear_and_the_field_zero);
  RUN_TEST(test_present_battery_sets_the_bit_and_the_voltage);
  RUN_TEST(test_present_battery_at_zero_volts_sets_the_bit);
  RUN_TEST(test_battery_is_the_telemetry_ticks_reading);
  RUN_TEST(test_version_4_commands_go_stale_and_the_body_sleeps);
  RUN_TEST(test_version_4_calibrator_on_usb_cannot_take_control);
  RUN_TEST(test_reports_in_calibrate_at_one_hertz_and_none_otherwise);
  RUN_TEST(test_reports_after_sets_no_more_than_five_per_second);
  RUN_TEST(test_sequence_numbers_advance_only_for_sent_frames);
  RUN_TEST(test_refused_report_is_retried);
  RUN_TEST(test_status_line_once_a_second);
  RUN_TEST(test_text_and_frames_in_loop_order);
  RUN_TEST(test_serial_input_mode);
  RUN_TEST(test_gesture_plays_over_usb_and_telemetry_reports_it);
  RUN_TEST(test_explicit_stand_request_ends_a_gesture);
  RUN_TEST(test_fault_mid_gesture_stops_reporting_the_gesture);
  RUN_TEST(test_emergency_stop_preempts_held_ball_in_the_arrival_tick);
  RUN_TEST(test_gesture_from_the_idle_bridge_is_ignored);
  RUN_TEST(test_usb_telemetry_reports_the_bridge_link);
  RUN_TEST(test_simulation_flag_clear_with_bench_zero_and_set_in_simulation);
  RUN_TEST(test_simulation_accepts_the_modelled_supply_after_500_ms_and_waits_for_a_request);
  RUN_TEST(test_simulation_telemetry_reports_the_modelled_reading_and_output_on);
  RUN_TEST(test_simulation_reports_the_measured_battery);
  RUN_TEST(test_simulation_supply_window_brackets_the_modelled_readings);
  RUN_TEST(test_simulation_entry_restarts_the_supply_window);
  RUN_TEST(test_simulation_supply_fault_latches_stops_the_body_and_survives_a_clear);
  RUN_TEST(test_simulation_status_line_and_log_lines);
  RUN_TEST(test_simulation_refusals_are_logged_once);
  RUN_TEST(test_battery_start_up_line_names_the_limits);
  RUN_TEST(test_battery_off_without_a_measurement);
  RUN_TEST(test_battery_flat_while_walking_sleeps_folds_and_switches_output_off);
  RUN_TEST(test_battery_fault_survives_a_clear_with_no_pack);
  RUN_TEST(test_battery_flat_at_power_up_never_starts_and_latches_after_the_debounce);
  RUN_TEST(test_battery_low_pack_refused_at_power_up_needs_a_new_request);
  RUN_TEST(test_battery_refusals_are_reported_at_most_once_a_second);
  RUN_TEST(test_battery_usable_pack_starts_once_the_window_fills);
  RUN_TEST(test_battery_flat_at_rest_then_charged_starts_on_the_clear_and_request);
  RUN_TEST(test_battery_restart_after_a_stop_waits_for_the_window_to_refill);
  RUN_TEST(test_battery_no_start_loop_after_a_warning);
  RUN_TEST(test_battery_warning_leaves_a_running_body_free_to_sleep_and_stand);
  RUN_TEST(test_battery_status_line_reports_voltage_and_state);
  RUN_TEST(test_battery_simulation_with_no_pack_is_idle);
  RUN_TEST(test_battery_flat_pack_in_simulation_sleeps_the_modelled_body);
  return UNITY_END();
}
