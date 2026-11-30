#include <unity.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "protocol/protocol.h"
#include "../golden_frames.h"

using namespace protocol;

static Decoder dec;

void setUp()
{
  dec = Decoder();
}
void tearDown() {}

static Command sampleCommand()
{
  Command c = {};
  c.mode = 1;
  c.translateX = -100;
  c.translateY = 73;
  c.rotate = -5;
  c.height = 40;
  c.speed = 100;
  c.gait = 5;
  c.stride = 1;
  c.flags = FLAG_CONTROLLER_CONNECTED | FLAG_EMERGENCY_STOP;
  c.clearCounter = 200;
  c.modeRequestCounter = 255;
  c.gesture = GESTURE_BALL;
  c.gestureRequestCounter = 77;
  return c;
}

static Telemetry sampleTelemetry()
{
  Telemetry t = {};
  t.bodyMode = 2;
  t.gait = 3;
  t.outputsOn = true;
  t.faults = 0x8011;
  t.voltageMv = 6020;
  t.currentMa = 65535;
  t.validFrames = 1234;
  t.discardedFrames = 7;
  t.sensorsAvailable = SENSOR_TOF | SENSOR_ATTITUDE | SENSOR_BATTERY;
  t.tofMm = 150;
  t.tofStatus = 11;
  t.pitchCentideg = -1000;
  t.rollCentideg = 32767;
  t.flags = TELEMETRY_SOURCE_CONFLICT | TELEMETRY_BRIDGE_IN_CONTROL;
  t.gesture = GESTURE_DANCE;
  t.bridgeValidFrames = 64000;
  t.bridgeDiscardedFrames = 9;
  t.windowMinVoltageMv = 5570;
  t.windowMaxCurrentMa = 65535;
  t.batteryMv = 7400;
  return t;
}

static CalibrationSet sampleSet()
{
  CalibrationSet c = {};
  c.requestId = 201;
  c.joint = 17;
  c.offsetCentideg = -2450;
  c.pulse0Us = 2600;
  c.pulse180Us = 400;
  c.flags = CALIBRATION_REVERSED;
  return c;
}

static CalibrationReport sampleReport()
{
  CalibrationReport r = {};
  r.lastRequestId = 255;
  r.result = (uint8_t)CalibrationResult::Clamped;
  for (int i = 0; i < CALIBRATION_JOINTS; i++)
  {
    r.joints[i].offsetCentideg = (int16_t)(i * 1000 - 9000);
    r.joints[i].pulse0Us = (uint16_t)(400 + i);
    r.joints[i].pulse180Us = (uint16_t)(2600 - i);
    r.joints[i].flags = i % 2 ? CALIBRATION_REVERSED : 0;
  }
  return r;
}

static Pose samplePose()
{
  Pose p = {};
  p.flags = POSE_OUTPUTS_ON;
  for (int i = 0; i < CALIBRATION_JOINTS; i++)
  {
    p.joints[i].commandedCentideg = (int16_t)(i * 1500 - 12000); // negative and positive
    p.joints[i].servoCentideg = (int16_t)(i * 1100 - 900);
    p.joints[i].pulseUs = (uint16_t)(500 + 100 * i);
  }
  return p;
}

static void feed(const uint8_t *bytes, int n)
{
  for (int i = 0; i < n; i++)
    dec.push(bytes[i]);
}

// Feeds bytes and counts the frames decoded, keeping the last one.
static int feedAndCount(const uint8_t *bytes, int n, Frame &last)
{
  int frames = 0;
  for (int i = 0; i < n; i++)
  {
    dec.push(bytes[i]);
    Frame f;
    while (dec.next(f))
    {
      last = f;
      frames++;
    }
  }
  return frames;
}

void test_crc_check_value()
{
  const uint8_t check[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  TEST_ASSERT_EQUAL_HEX16(0x29B1, crc16(check, 9));
}

void test_frame_sizes()
{
  uint8_t buf[MAX_FRAME_SIZE];
  TEST_ASSERT_EQUAL(21, encodeCommand(sampleCommand(), 0, buf));
  TEST_ASSERT_EQUAL(47, encodeTelemetry(sampleTelemetry(), 0, buf));
  TEST_ASSERT_EQUAL(16, encodeCalibrationSet(sampleSet(), 0, buf));
  TEST_ASSERT_EQUAL(135, encodeCalibrationReport(sampleReport(), 0, buf));
  TEST_ASSERT_EQUAL(117, encodePose(samplePose(), 0, buf));
  TEST_ASSERT_EQUAL(128, CALIBRATION_REPORT_PAYLOAD_SIZE);
  TEST_ASSERT_EQUAL(110, POSE_PAYLOAD_SIZE);
  TEST_ASSERT_EQUAL(135, MAX_FRAME_SIZE);
}

void test_command_round_trip()
{
  uint8_t buf[MAX_FRAME_SIZE];
  Command c = sampleCommand();
  int n = encodeCommand(c, 42, buf);
  Frame f;
  TEST_ASSERT_EQUAL(1, feedAndCount(buf, n, f));
  TEST_ASSERT_TRUE(f.type == FrameType::Command);
  TEST_ASSERT_EQUAL(42, f.seq);
  TEST_ASSERT_EQUAL(c.mode, f.command.mode);
  TEST_ASSERT_EQUAL(c.translateX, f.command.translateX);
  TEST_ASSERT_EQUAL(c.translateY, f.command.translateY);
  TEST_ASSERT_EQUAL(c.rotate, f.command.rotate);
  TEST_ASSERT_EQUAL(c.height, f.command.height);
  TEST_ASSERT_EQUAL(c.speed, f.command.speed);
  TEST_ASSERT_EQUAL(c.gait, f.command.gait);
  TEST_ASSERT_EQUAL(c.stride, f.command.stride);
  TEST_ASSERT_EQUAL(c.flags, f.command.flags);
  TEST_ASSERT_EQUAL(c.clearCounter, f.command.clearCounter);
  TEST_ASSERT_EQUAL(c.modeRequestCounter, f.command.modeRequestCounter);
  TEST_ASSERT_EQUAL(c.gesture, f.command.gesture);
  TEST_ASSERT_EQUAL(c.gestureRequestCounter, f.command.gestureRequestCounter);
  TEST_ASSERT_EQUAL(1, dec.validFrames());
  TEST_ASSERT_EQUAL(0, dec.discardedFrames());
}

void test_telemetry_round_trip()
{
  uint8_t buf[MAX_FRAME_SIZE];
  memset(buf, 0xA5, sizeof(buf)); // so the reserved bytes are zero only if the encoder writes them
  Telemetry t = sampleTelemetry();
  int n = encodeTelemetry(t, 9, buf);
  Frame f;
  TEST_ASSERT_EQUAL(1, feedAndCount(buf, n, f));
  TEST_ASSERT_TRUE(f.type == FrameType::Telemetry);
  TEST_ASSERT_EQUAL(9, f.seq);
  TEST_ASSERT_EQUAL(t.bodyMode, f.telemetry.bodyMode);
  TEST_ASSERT_EQUAL(t.gait, f.telemetry.gait);
  TEST_ASSERT_TRUE(f.telemetry.outputsOn);
  TEST_ASSERT_EQUAL_HEX16(t.faults, f.telemetry.faults);
  TEST_ASSERT_EQUAL(t.voltageMv, f.telemetry.voltageMv);
  TEST_ASSERT_EQUAL(t.currentMa, f.telemetry.currentMa);
  TEST_ASSERT_EQUAL(t.validFrames, f.telemetry.validFrames);
  TEST_ASSERT_EQUAL(t.discardedFrames, f.telemetry.discardedFrames);
  TEST_ASSERT_EQUAL(t.sensorsAvailable, f.telemetry.sensorsAvailable);
  TEST_ASSERT_EQUAL(t.tofMm, f.telemetry.tofMm);
  TEST_ASSERT_EQUAL(t.tofStatus, f.telemetry.tofStatus);
  TEST_ASSERT_EQUAL(t.pitchCentideg, f.telemetry.pitchCentideg);
  TEST_ASSERT_EQUAL(t.rollCentideg, f.telemetry.rollCentideg);
  TEST_ASSERT_EQUAL_HEX8(t.flags, f.telemetry.flags);
  TEST_ASSERT_EQUAL(t.gesture, f.telemetry.gesture);
  TEST_ASSERT_EQUAL_UINT16(t.bridgeValidFrames, f.telemetry.bridgeValidFrames);
  TEST_ASSERT_EQUAL_UINT16(t.bridgeDiscardedFrames, f.telemetry.bridgeDiscardedFrames);
  TEST_ASSERT_EQUAL_UINT16(t.windowMinVoltageMv, f.telemetry.windowMinVoltageMv);
  TEST_ASSERT_EQUAL_UINT16(t.windowMaxCurrentMa, f.telemetry.windowMaxCurrentMa);
  TEST_ASSERT_EQUAL_UINT16(t.batteryMv, f.telemetry.batteryMv);
  // The flags are byte 21 of the payload.
  TEST_ASSERT_EQUAL_HEX8(t.flags, buf[HEADER_SIZE + 21]);
  // Version 5: the payload is 40 bytes; the window extremes and the battery
  // at bytes 27, 29 and 31, little-endian; bytes 33-39 reserved and zero.
  TEST_ASSERT_EQUAL(40, TELEMETRY_PAYLOAD_SIZE);
  TEST_ASSERT_EQUAL(HEADER_SIZE + 40 + CRC_SIZE, n);
  TEST_ASSERT_EQUAL_HEX8(SENSOR_BATTERY, 1u << 2);
  TEST_ASSERT_EQUAL_HEX8(5570 & 0xFF, buf[HEADER_SIZE + 27]);
  TEST_ASSERT_EQUAL_HEX8(5570 >> 8, buf[HEADER_SIZE + 28]);
  TEST_ASSERT_EQUAL_HEX8(0xFF, buf[HEADER_SIZE + 29]);
  TEST_ASSERT_EQUAL_HEX8(0xFF, buf[HEADER_SIZE + 30]);
  TEST_ASSERT_EQUAL_HEX8(7400 & 0xFF, buf[HEADER_SIZE + 31]);
  TEST_ASSERT_EQUAL_HEX8(7400 >> 8, buf[HEADER_SIZE + 32]);
  for (int i = 33; i < TELEMETRY_PAYLOAD_SIZE; i++)
    TEST_ASSERT_EQUAL_HEX8_MESSAGE(0, buf[HEADER_SIZE + i], "reserved byte");
}

void test_calibration_set_round_trip()
{
  uint8_t buf[MAX_FRAME_SIZE];
  CalibrationSet c = sampleSet();
  int n = encodeCalibrationSet(c, 250, buf);
  Frame f;
  TEST_ASSERT_EQUAL(1, feedAndCount(buf, n, f));
  TEST_ASSERT_TRUE(f.type == FrameType::CalibrationSet);
  TEST_ASSERT_EQUAL(250, f.seq);
  TEST_ASSERT_EQUAL(c.requestId, f.calibrationSet.requestId);
  TEST_ASSERT_EQUAL(c.joint, f.calibrationSet.joint);
  TEST_ASSERT_EQUAL(c.offsetCentideg, f.calibrationSet.offsetCentideg);
  TEST_ASSERT_EQUAL(c.pulse0Us, f.calibrationSet.pulse0Us);
  TEST_ASSERT_EQUAL(c.pulse180Us, f.calibrationSet.pulse180Us);
  TEST_ASSERT_EQUAL(c.flags, f.calibrationSet.flags);
}

void test_calibration_report_round_trip()
{
  uint8_t buf[MAX_FRAME_SIZE];
  CalibrationReport r = sampleReport();
  int n = encodeCalibrationReport(r, 3, buf);
  Frame f;
  TEST_ASSERT_EQUAL(1, feedAndCount(buf, n, f));
  TEST_ASSERT_TRUE(f.type == FrameType::CalibrationReport);
  TEST_ASSERT_EQUAL(3, f.seq);
  TEST_ASSERT_EQUAL(r.lastRequestId, f.calibrationReport.lastRequestId);
  TEST_ASSERT_EQUAL(r.result, f.calibrationReport.result);
  for (int i = 0; i < CALIBRATION_JOINTS; i++)
  {
    TEST_ASSERT_EQUAL(r.joints[i].offsetCentideg, f.calibrationReport.joints[i].offsetCentideg);
    TEST_ASSERT_EQUAL(r.joints[i].pulse0Us, f.calibrationReport.joints[i].pulse0Us);
    TEST_ASSERT_EQUAL(r.joints[i].pulse180Us, f.calibrationReport.joints[i].pulse180Us);
    TEST_ASSERT_EQUAL(r.joints[i].flags, f.calibrationReport.joints[i].flags);
  }
}

void test_pose_round_trip()
{
  uint8_t buf[MAX_FRAME_SIZE];
  Pose p = samplePose();
  int n = encodePose(p, 77, buf);
  Frame f;
  TEST_ASSERT_EQUAL(1, feedAndCount(buf, n, f));
  TEST_ASSERT_TRUE(f.type == FrameType::Pose);
  TEST_ASSERT_EQUAL(77, f.seq);
  TEST_ASSERT_EQUAL_HEX8(p.flags, f.pose.flags);
  for (int i = 0; i < CALIBRATION_JOINTS; i++)
  {
    TEST_ASSERT_EQUAL(p.joints[i].commandedCentideg, f.pose.joints[i].commandedCentideg);
    TEST_ASSERT_EQUAL(p.joints[i].servoCentideg, f.pose.joints[i].servoCentideg);
    TEST_ASSERT_EQUAL(p.joints[i].pulseUs, f.pose.joints[i].pulseUs);
  }
  // Layout: flags, a reserved zero, then six bytes per joint.
  TEST_ASSERT_EQUAL_HEX8(5, buf[2]);
  TEST_ASSERT_EQUAL_HEX8(110, buf[4]);
  TEST_ASSERT_EQUAL_HEX8(p.flags, buf[HEADER_SIZE]);
  TEST_ASSERT_EQUAL_HEX8(0, buf[HEADER_SIZE + 1]);
  const uint8_t *j17 = buf + HEADER_SIZE + 2 + 17 * POSE_JOINT_SIZE;
  TEST_ASSERT_EQUAL_HEX16((uint16_t)p.joints[17].commandedCentideg, (uint16_t)(j17[0] | j17[1] << 8));
  TEST_ASSERT_EQUAL_HEX16((uint16_t)p.joints[17].servoCentideg, (uint16_t)(j17[2] | j17[3] << 8));
  TEST_ASSERT_EQUAL_HEX16(p.joints[17].pulseUs, (uint16_t)(j17[4] | j17[5] << 8));
}

void test_diagnostics_round_trip()
{
  uint8_t buf[MAX_FRAME_SIZE];
  Diagnostics d = {412, 65535, 6480, 5210, 2380, 9000, 6000, 5200, 6800, 4800, 257, 429};
  int n = encodeDiagnostics(d, 12, buf);
  TEST_ASSERT_EQUAL(DIAGNOSTICS_FRAME_SIZE, n);
  TEST_ASSERT_EQUAL(31, n);
  Frame f;
  TEST_ASSERT_EQUAL(1, feedAndCount(buf, n, f));
  TEST_ASSERT_TRUE(f.type == FrameType::Diagnostics);
  TEST_ASSERT_EQUAL(12, f.seq);
  TEST_ASSERT_EQUAL(0, memcmp(&d, &f.diagnostics, sizeof d));
  // Layout: twelve little-endian 16-bit fields in declaration order.
  TEST_ASSERT_EQUAL_HEX8(6, buf[2]);
  TEST_ASSERT_EQUAL_HEX8(24, buf[4]);
  TEST_ASSERT_EQUAL_HEX16(412, (uint16_t)(buf[HEADER_SIZE] | buf[HEADER_SIZE + 1] << 8));
  TEST_ASSERT_EQUAL_HEX16(429, (uint16_t)(buf[HEADER_SIZE + 22] | buf[HEADER_SIZE + 23] << 8));
}

void test_pose_between_telemetry_frames()
{
  uint8_t buf[3 * MAX_FRAME_SIZE];
  int n = encodeTelemetry(sampleTelemetry(), 1, buf);
  n += encodePose(samplePose(), 2, buf + n);
  n += encodeTelemetry(sampleTelemetry(), 3, buf + n);
  Frame f;
  TEST_ASSERT_EQUAL(3, feedAndCount(buf, n, f));
  TEST_ASSERT_TRUE(f.type == FrameType::Telemetry);
  TEST_ASSERT_EQUAL(0, dec.discardedFrames());
}

void test_report_and_commands_back_to_back()
{
  uint8_t buf[3 * MAX_FRAME_SIZE];
  int n = encodeCommand(sampleCommand(), 1, buf);
  n += encodeCalibrationReport(sampleReport(), 2, buf + n);
  n += encodeCalibrationSet(sampleSet(), 3, buf + n);
  Frame f;
  TEST_ASSERT_EQUAL(3, feedAndCount(buf, n, f));
  TEST_ASSERT_TRUE(f.type == FrameType::CalibrationSet);
  TEST_ASSERT_EQUAL(0, dec.discardedFrames());
}

void test_every_single_byte_corruption_is_rejected()
{
  uint8_t good[MAX_FRAME_SIZE];
  int n = encodeCommand(sampleCommand(), 1, good);
  for (int i = 0; i < n; i++)
  {
    for (int bit = 0; bit < 8; bit++)
    {
      setUp();
      uint8_t bad[MAX_FRAME_SIZE];
      for (int k = 0; k < n; k++)
        bad[k] = good[k];
      bad[i] ^= (uint8_t)(1u << bit);
      Frame f;
      TEST_ASSERT_EQUAL_MESSAGE(0, feedAndCount(bad, n, f), "corrupted frame accepted");
      // The next valid frame is still accepted.
      TEST_ASSERT_EQUAL(1, feedAndCount(good, n, f));
      TEST_ASSERT_EQUAL(1, f.seq);
    }
  }
}

void test_corrupted_frame_is_counted()
{
  uint8_t buf[MAX_FRAME_SIZE];
  int n = encodeCommand(sampleCommand(), 1, buf);
  buf[8] ^= 0x10;
  Frame f;
  feedAndCount(buf, n, f);
  TEST_ASSERT_EQUAL(0, dec.validFrames());
  TEST_ASSERT_TRUE(dec.discardedFrames() >= 1);
}

void test_resynchronises_over_garbage()
{
  uint8_t a[MAX_FRAME_SIZE], b[MAX_FRAME_SIZE];
  int na = encodeCommand(sampleCommand(), 10, a);
  int nb = encodeTelemetry(sampleTelemetry(), 11, b);
  // Garbage including start markers and plausible headers.
  const uint8_t garbage[] = {0x00, 0xA5, 0xA5, 0x01, 0x02, 0xA5, 0x01, 0x01, 0x07, 0x0C, 0x13, 0xFF, 0xA5};

  Frame f;
  int frames = feedAndCount(a, na, f);
  frames += feedAndCount(garbage, sizeof(garbage), f);
  frames += feedAndCount(b, nb, f);
  TEST_ASSERT_EQUAL(2, frames);
  TEST_ASSERT_EQUAL(11, f.seq);
  TEST_ASSERT_TRUE(f.type == FrameType::Telemetry);
}

void test_frame_hidden_in_a_rejected_candidate_is_found()
{
  // A false telemetry header swallows the start of a real command frame; the
  // command must still be decoded once the false candidate fails its CRC.
  uint8_t cmd[MAX_FRAME_SIZE];
  int n = encodeCommand(sampleCommand(), 77, cmd);
  const uint8_t falseHeader[] = {START, VERSION, (uint8_t)FrameType::Telemetry, 0x00, TELEMETRY_PAYLOAD_SIZE};
  Frame f;
  int frames = feedAndCount(falseHeader, sizeof(falseHeader), f);
  frames += feedAndCount(cmd, n, f);
  // Pad with bytes so the false candidate completes and is rejected.
  const uint8_t pad[TELEMETRY_FRAME_SIZE] = {};
  frames += feedAndCount(pad, sizeof(pad), f);
  TEST_ASSERT_EQUAL(1, frames);
  TEST_ASSERT_EQUAL(77, f.seq);
}

void test_frame_behind_incomplete_false_start_is_returned_when_idle()
{
  // A false telemetry header followed by a complete command, then silence:
  // the command comes out once the line is idle.
  uint8_t cmd[MAX_FRAME_SIZE];
  int n = encodeCommand(sampleCommand(), 78, cmd);
  const uint8_t falseHeader[] = {START, VERSION, (uint8_t)FrameType::Telemetry, 0x00, TELEMETRY_PAYLOAD_SIZE};
  Frame f;
  int frames = feedAndCount(falseHeader, sizeof(falseHeader), f);
  frames += feedAndCount(cmd, n, f);
  TEST_ASSERT_EQUAL(0, frames);
  dec.idle();
  TEST_ASSERT_TRUE(dec.next(f));
  TEST_ASSERT_EQUAL(78, f.seq);
  TEST_ASSERT_EQUAL(1, dec.discardedFrames());
  TEST_ASSERT_FALSE(dec.next(f));
}

void test_command_shaped_bytes_inside_telemetry_do_not_split_it()
{
  // A telemetry payload containing a complete, CRC-valid command frame must
  // still decode as one telemetry frame.
  uint8_t inner[MAX_FRAME_SIZE];
  Command c = {};
  c.mode = 1;
  c.speed = 44;
  c.flags = FLAG_CONTROLLER_CONNECTED;
  int n = encodeCommand(c, 130, inner);
  TEST_ASSERT_EQUAL(COMMAND_FRAME_SIZE, n);

  // Build a telemetry frame by hand whose payload bytes 5..23 are that command.
  uint8_t outer[MAX_FRAME_SIZE] = {START, VERSION, (uint8_t)FrameType::Telemetry, 9, TELEMETRY_PAYLOAD_SIZE};
  for (int i = 0; i < n; i++)
    outer[HEADER_SIZE + 5 + i] = inner[i];
  uint16_t crc = crc16(outer + 1, HEADER_SIZE - 1 + TELEMETRY_PAYLOAD_SIZE);
  outer[TELEMETRY_FRAME_SIZE - 2] = (uint8_t)(crc & 0xFF);
  outer[TELEMETRY_FRAME_SIZE - 1] = (uint8_t)(crc >> 8);

  Frame f;
  TEST_ASSERT_EQUAL(1, feedAndCount(outer, TELEMETRY_FRAME_SIZE, f));
  TEST_ASSERT_TRUE(f.type == FrameType::Telemetry);
  TEST_ASSERT_EQUAL(9, f.seq);
  TEST_ASSERT_EQUAL(0, dec.discardedFrames());
}

void test_idle_keeps_a_complete_buffer_untouched()
{
  uint8_t buf[MAX_FRAME_SIZE];
  int n = encodeCommand(sampleCommand(), 3, buf);
  Frame f;
  feedAndCount(buf, n, f);
  dec.idle();
  TEST_ASSERT_EQUAL(0, dec.discardedFrames());
}

// Re-encodes a command frame as another version, with a valid CRC.
static int commandWithVersion(uint8_t version, uint8_t *buf)
{
  int n = encodeCommand(sampleCommand(), 1, buf);
  buf[1] = version;
  uint16_t crc = crc16(buf + 1, HEADER_SIZE - 1 + COMMAND_PAYLOAD_SIZE);
  buf[n - 2] = (uint8_t)(crc & 0xFF);
  buf[n - 1] = (uint8_t)(crc >> 8);
  return n;
}

void test_version_1_frame_is_rejected()
{
  uint8_t buf[MAX_FRAME_SIZE];
  Frame previous;
  int n = commandWithVersion(VERSION - 1, buf); // the previous version, 4, is rejected too
  TEST_ASSERT_EQUAL(4, VERSION - 1);
  TEST_ASSERT_EQUAL(0, feedAndCount(buf, n, previous));
  n = commandWithVersion(3, buf);
  TEST_ASSERT_EQUAL(0, feedAndCount(buf, n, previous));
  n = commandWithVersion(2, buf);
  TEST_ASSERT_EQUAL(0, feedAndCount(buf, n, previous));
  n = commandWithVersion(1, buf);
  Frame f;
  TEST_ASSERT_EQUAL(0, feedAndCount(buf, n, f));
  TEST_ASSERT_EQUAL(4, dec.discardedFrames());
}

// The mismatched-versions scenario on the telemetry side: a stopped-body
// telemetry frame of the previous version, or of the next, with a valid CRC,
// is discarded, so a bridge and a robot of different versions see no
// telemetry and the bridge shows the link as lost.
void test_other_version_telemetry_is_rejected()
{
  uint8_t buf[MAX_FRAME_SIZE];
  Telemetry t = sampleTelemetry();
  t.flags = TELEMETRY_BODY_STOPPED;
  // The previous version, 4, with its own 32-byte payload; the next with this one's.
  const int V4_TELEMETRY_PAYLOAD_SIZE = 32;
  const uint8_t versions[] = {(uint8_t)(VERSION - 1), (uint8_t)(VERSION + 1)};
  for (uint8_t version : versions)
  {
    int n = encodeTelemetry(t, 1, buf);
    int payload = TELEMETRY_PAYLOAD_SIZE;
    if (version == VERSION - 1)
    {
      payload = V4_TELEMETRY_PAYLOAD_SIZE;
      buf[4] = (uint8_t)payload;
      n = HEADER_SIZE + payload + CRC_SIZE;
    }
    buf[1] = version;
    uint16_t crc = crc16(buf + 1, HEADER_SIZE - 1 + payload);
    buf[n - 2] = (uint8_t)(crc & 0xFF);
    buf[n - 1] = (uint8_t)(crc >> 8);
    Frame f;
    TEST_ASSERT_EQUAL(0, feedAndCount(buf, n, f));
  }
  TEST_ASSERT_EQUAL(2, dec.discardedFrames());
}

void test_unknown_version_is_rejected()
{
  uint8_t buf[MAX_FRAME_SIZE];
  int n = commandWithVersion(VERSION + 1, buf);
  Frame f;
  TEST_ASSERT_EQUAL(0, feedAndCount(buf, n, f));
  TEST_ASSERT_EQUAL(1, dec.discardedFrames());
}

void test_unknown_type_is_rejected()
{
  uint8_t buf[MAX_FRAME_SIZE];
  int n = encodeCommand(sampleCommand(), 1, buf);
  buf[2] = 6; // the first type after Pose
  uint16_t crc = crc16(buf + 1, HEADER_SIZE - 1 + COMMAND_PAYLOAD_SIZE);
  buf[n - 2] = (uint8_t)(crc & 0xFF);
  buf[n - 1] = (uint8_t)(crc >> 8);
  Frame f;
  TEST_ASSERT_EQUAL(0, feedAndCount(buf, n, f));
  TEST_ASSERT_EQUAL(1, dec.discardedFrames());
}

void test_inconsistent_length_is_rejected()
{
  uint8_t buf[MAX_FRAME_SIZE];
  int n = encodeCommand(sampleCommand(), 1, buf);
  buf[4] = COMMAND_PAYLOAD_SIZE - 1;
  Frame f;
  TEST_ASSERT_EQUAL(0, feedAndCount(buf, n, f));
  TEST_ASSERT_EQUAL(1, dec.discardedFrames());
}

void test_sequence_wraps()
{
  uint8_t buf[MAX_FRAME_SIZE];
  Frame f;
  int n = encodeCommand(sampleCommand(), 255, buf);
  TEST_ASSERT_EQUAL(1, feedAndCount(buf, n, f));
  TEST_ASSERT_EQUAL(255, f.seq);
  n = encodeCommand(sampleCommand(), (uint8_t)(255 + 1), buf);
  TEST_ASSERT_EQUAL(1, feedAndCount(buf, n, f));
  TEST_ASSERT_EQUAL(0, f.seq);
}

void test_frame_split_across_pushes_without_next()
{
  // Bytes pushed without calling next() in between still decode.
  uint8_t buf[MAX_FRAME_SIZE];
  int n = encodeCommand(sampleCommand(), 5, buf);
  feed(buf, n);
  Frame f;
  TEST_ASSERT_TRUE(dec.next(f));
  TEST_ASSERT_EQUAL(5, f.seq);
  TEST_ASSERT_FALSE(dec.next(f));
}

void test_telemetry_and_report_in_one_burst()
{
  // 174 bytes in one burst, more than the decoder holds: decoding after each
  // byte keeps both frames.
  uint8_t buf[TELEMETRY_FRAME_SIZE + CALIBRATION_REPORT_FRAME_SIZE];
  int n = encodeTelemetry(sampleTelemetry(), 1, buf);
  n += encodeCalibrationReport(sampleReport(), 2, buf + n);
  TEST_ASSERT_TRUE(n > MAX_FRAME_SIZE);
  Frame first = {}, f;
  int frames = 0;
  for (int i = 0; i < n; i++)
  {
    dec.push(buf[i]);
    while (dec.next(f))
    {
      if (frames == 0)
        first = f;
      frames++;
    }
  }
  TEST_ASSERT_EQUAL(2, frames);
  TEST_ASSERT_TRUE(first.type == FrameType::Telemetry);
  TEST_ASSERT_TRUE(f.type == FrameType::CalibrationReport);
  TEST_ASSERT_EQUAL(0, dec.discardedFrames());
}

void test_back_to_back_frames()
{
  uint8_t buf[2 * MAX_FRAME_SIZE];
  int n = encodeCommand(sampleCommand(), 1, buf);
  n += encodeCommand(sampleCommand(), 2, buf + n);
  Frame f;
  TEST_ASSERT_EQUAL(2, feedAndCount(buf, n, f));
  TEST_ASSERT_EQUAL(2, f.seq);
  TEST_ASSERT_EQUAL(0, dec.discardedFrames());
}

// The raw bytes of the frame next() just returned: each golden frame's bytes,
// on its own, after garbage, and back to back with another frame.
void test_raw_bytes_of_every_golden_frame()
{
  static golden_frames::Set golden;
  TEST_ASSERT_TRUE_MESSAGE(golden_frames::load(__FILE__, golden), "cannot read test/golden/protocol_v5.txt");
  TEST_ASSERT_EQUAL_INT(0, dec.frameLength());
  const uint8_t garbage[] = {0x00, START, 0x7F, START, VERSION, 0xEE, 0x13};
  for (int i = 0; i < golden.count; i++)
  {
    const golden_frames::Frame &g = golden.frames[i];
    for (int prefix = 0; prefix < 2; prefix++)
    {
      dec = Decoder();
      Frame f;
      int frames = 0;
      if (prefix)
        frames += feedAndCount(garbage, sizeof(garbage), f);
      frames += feedAndCount(g.bytes, g.length, f);
      TEST_ASSERT_EQUAL_INT_MESSAGE(1, frames, g.name);
      TEST_ASSERT_EQUAL_UINT32_MESSAGE(prefix ? 2 : 0, dec.discardedFrames(), g.name);
      TEST_ASSERT_EQUAL_INT_MESSAGE(g.length, dec.frameLength(), g.name);
      TEST_ASSERT_EQUAL_UINT8_ARRAY_MESSAGE(g.bytes, dec.frameBytes(), g.length, g.name);
    }
  }
}

// The bench simulation vector (simulation flag, fault bit 6): the decoder
// does not interpret the flags or fault bits, so a receiver that does not
// know them reads every other field as before.
void test_bench_simulation_vector_decodes_every_other_field()
{
  static golden_frames::Set golden;
  TEST_ASSERT_TRUE_MESSAGE(golden_frames::load(__FILE__, golden), "cannot read test/golden/protocol_v5.txt");
  const golden_frames::Frame *g = nullptr;
  for (int i = 0; i < golden.count; i++)
    if (strcmp(golden.frames[i].name, "telemetry_bench_simulation") == 0)
      g = &golden.frames[i];
  TEST_ASSERT_NOT_NULL_MESSAGE(g, "no telemetry_bench_simulation vector");
  dec = Decoder();
  Frame f;
  TEST_ASSERT_EQUAL_INT(1, feedAndCount(g->bytes, g->length, f));
  TEST_ASSERT_EQUAL_UINT32(0, dec.discardedFrames());
  TEST_ASSERT_EQUAL(FrameType::Telemetry, f.type);
  TEST_ASSERT_EQUAL_UINT8(40, f.seq);
  const Telemetry &t = f.telemetry;
  TEST_ASSERT_EQUAL_UINT8(2, t.bodyMode);
  TEST_ASSERT_EQUAL_UINT8(1, t.gait);
  TEST_ASSERT_TRUE(t.outputsOn);
  TEST_ASSERT_EQUAL_UINT16(6000, t.voltageMv);
  TEST_ASSERT_EQUAL_UINT16(2160, t.currentMa);
  TEST_ASSERT_EQUAL_UINT16(812, t.validFrames);
  TEST_ASSERT_EQUAL_UINT16(3, t.discardedFrames);
  TEST_ASSERT_EQUAL_UINT8(0, t.sensorsAvailable);
  TEST_ASSERT_EQUAL_UINT16(0, t.tofMm);
  TEST_ASSERT_EQUAL_UINT8(0, t.tofStatus);
  TEST_ASSERT_EQUAL_INT16(0, t.pitchCentideg);
  TEST_ASSERT_EQUAL_INT16(0, t.rollCentideg);
  TEST_ASSERT_EQUAL_UINT8(0, t.gesture);
  TEST_ASSERT_EQUAL_UINT16(1207, t.bridgeValidFrames);
  TEST_ASSERT_EQUAL_UINT16(1, t.bridgeDiscardedFrames);
  // The bits themselves, copied unchanged.
  TEST_ASSERT_EQUAL_UINT8(TELEMETRY_SIMULATED, t.flags);
  TEST_ASSERT_EQUAL_UINT16(0x0040, t.faults);
}

// The body-stopped vector: flag bit 6 with the last mode and gait (Walk,
// Ripple), output off, the emergency stop latched and no gesture.
void test_body_stopped_vector_carries_the_flag_and_the_last_mode()
{
  static golden_frames::Set golden;
  TEST_ASSERT_TRUE_MESSAGE(golden_frames::load(__FILE__, golden), "cannot read test/golden/protocol_v5.txt");
  const golden_frames::Frame *g = nullptr;
  for (int i = 0; i < golden.count; i++)
    if (strcmp(golden.frames[i].name, "telemetry_body_stopped_walk") == 0)
      g = &golden.frames[i];
  TEST_ASSERT_NOT_NULL_MESSAGE(g, "no telemetry_body_stopped_walk vector");
  dec = Decoder();
  Frame f;
  TEST_ASSERT_EQUAL_INT(1, feedAndCount(g->bytes, g->length, f));
  TEST_ASSERT_EQUAL(FrameType::Telemetry, f.type);
  const Telemetry &t = f.telemetry;
  TEST_ASSERT_EQUAL_UINT8(0x40, TELEMETRY_BODY_STOPPED);
  TEST_ASSERT_EQUAL_UINT8(TELEMETRY_BRIDGE_IN_CONTROL | TELEMETRY_BRIDGE_LINK_UP | TELEMETRY_BRIDGE_GAMEPAD |
                              TELEMETRY_BODY_STOPPED,
                          t.flags);
  TEST_ASSERT_EQUAL_UINT8(2, t.bodyMode);
  TEST_ASSERT_EQUAL_UINT8(2, t.gait);
  TEST_ASSERT_FALSE(t.outputsOn);
  TEST_ASSERT_EQUAL_UINT16(0x0020, t.faults);
  TEST_ASSERT_EQUAL_UINT8(0, t.gesture);
}

void test_raw_bytes_follow_each_returned_frame()
{
  // Two frames in one burst: after each next(), the bytes are that frame's.
  uint8_t buf[TELEMETRY_FRAME_SIZE + COMMAND_FRAME_SIZE];
  int a = encodeTelemetry(sampleTelemetry(), 3, buf);
  int b = encodeCommand(sampleCommand(), 4, buf + a);
  feed(buf, a + b);
  Frame f;
  TEST_ASSERT_TRUE(dec.next(f));
  TEST_ASSERT_EQUAL_INT(a, dec.frameLength());
  TEST_ASSERT_EQUAL_UINT8_ARRAY(buf, dec.frameBytes(), a);
  TEST_ASSERT_TRUE(dec.next(f));
  TEST_ASSERT_EQUAL_INT(b, dec.frameLength());
  TEST_ASSERT_EQUAL_UINT8_ARRAY(buf + a, dec.frameBytes(), b);
  // A rejected candidate leaves the last frame's bytes in place.
  uint8_t bad[COMMAND_FRAME_SIZE];
  int n = encodeCommand(sampleCommand(), 5, bad);
  bad[n - 1] ^= 0xFF;
  feed(bad, n);
  TEST_ASSERT_FALSE(dec.next(f));
  TEST_ASSERT_EQUAL_INT(b, dec.frameLength());
  TEST_ASSERT_EQUAL_UINT8_ARRAY(buf + a, dec.frameBytes(), b);
}

// --- the receive idle gap (RxGap) -------------------------------------------------

static const uint32_t GAP_MS = 10;

// The gap sequence from @p t0: bytes at t0, a 9 ms poll, idle at 10 ms, then
// quiet polls with no further idle.
static void assertGapFrom(uint32_t t0)
{
  RxGap g;
  TEST_ASSERT_FALSE(update(g, false, t0 - 1, GAP_MS)); // no idle before any byte
  TEST_ASSERT_FALSE(update(g, true, t0, GAP_MS));
  TEST_ASSERT_TRUE(g.state == RxGap::State::Receiving);
  TEST_ASSERT_FALSE(update(g, false, t0 + 9, GAP_MS));
  TEST_ASSERT_TRUE(update(g, false, t0 + 10, GAP_MS));
  TEST_ASSERT_TRUE(g.state == RxGap::State::Quiet);
  TEST_ASSERT_FALSE(update(g, false, t0 + 11, GAP_MS));
  TEST_ASSERT_FALSE(update(g, false, t0 + 1000, GAP_MS));
}

void test_rx_gap_no_idle_before_any_byte()
{
  RxGap g;
  TEST_ASSERT_TRUE(g.state == RxGap::State::Quiet);
  TEST_ASSERT_FALSE(update(g, false, 0, GAP_MS));
  TEST_ASSERT_FALSE(update(g, false, 100000, GAP_MS));
}

void test_rx_gap_idle_once_10_ms_after_the_last_byte()
{
  assertGapFrom(1000);
}

void test_rx_gap_bytes_restart_the_interval()
{
  RxGap g;
  TEST_ASSERT_FALSE(update(g, true, 0, GAP_MS));
  TEST_ASSERT_FALSE(update(g, true, 5, GAP_MS));
  TEST_ASSERT_FALSE(update(g, false, 10, GAP_MS));
  TEST_ASSERT_FALSE(update(g, false, 14, GAP_MS));
  TEST_ASSERT_TRUE(update(g, false, 15, GAP_MS));
  TEST_ASSERT_FALSE(update(g, false, 16, GAP_MS));
}

void test_rx_gap_across_the_millis_wrap()
{
  assertGapFrom(UINT32_MAX - 3); // the last byte 4 ms before the wrap
}

int main()
{
  UNITY_BEGIN();
  RUN_TEST(test_crc_check_value);
  RUN_TEST(test_frame_sizes);
  RUN_TEST(test_command_round_trip);
  RUN_TEST(test_telemetry_round_trip);
  RUN_TEST(test_calibration_set_round_trip);
  RUN_TEST(test_calibration_report_round_trip);
  RUN_TEST(test_pose_round_trip);
  RUN_TEST(test_diagnostics_round_trip);
  RUN_TEST(test_pose_between_telemetry_frames);
  RUN_TEST(test_report_and_commands_back_to_back);
  RUN_TEST(test_every_single_byte_corruption_is_rejected);
  RUN_TEST(test_corrupted_frame_is_counted);
  RUN_TEST(test_resynchronises_over_garbage);
  RUN_TEST(test_frame_hidden_in_a_rejected_candidate_is_found);
  RUN_TEST(test_frame_behind_incomplete_false_start_is_returned_when_idle);
  RUN_TEST(test_command_shaped_bytes_inside_telemetry_do_not_split_it);
  RUN_TEST(test_idle_keeps_a_complete_buffer_untouched);
  RUN_TEST(test_version_1_frame_is_rejected);
  RUN_TEST(test_unknown_version_is_rejected);
  RUN_TEST(test_other_version_telemetry_is_rejected);
  RUN_TEST(test_unknown_type_is_rejected);
  RUN_TEST(test_inconsistent_length_is_rejected);
  RUN_TEST(test_sequence_wraps);
  RUN_TEST(test_frame_split_across_pushes_without_next);
  RUN_TEST(test_telemetry_and_report_in_one_burst);
  RUN_TEST(test_back_to_back_frames);
  RUN_TEST(test_raw_bytes_of_every_golden_frame);
  RUN_TEST(test_bench_simulation_vector_decodes_every_other_field);
  RUN_TEST(test_body_stopped_vector_carries_the_flag_and_the_last_mode);
  RUN_TEST(test_raw_bytes_follow_each_returned_frame);
  RUN_TEST(test_rx_gap_no_idle_before_any_byte);
  RUN_TEST(test_rx_gap_idle_once_10_ms_after_the_last_byte);
  RUN_TEST(test_rx_gap_bytes_restart_the_interval);
  RUN_TEST(test_rx_gap_across_the_millis_wrap);
  return UNITY_END();
}
