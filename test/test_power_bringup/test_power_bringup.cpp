// The bridge board's bring-up (core/board/power_bringup) against a fake
// register bus: order, values, read-modify-write of each field, read-backs,
// and every step running whatever the earlier ones did.
#include <unity.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "board/power_bringup.h"

using namespace power_bringup;

void setUp() {}
void tearDown() {}

constexpr int ESP_ERR_TIMEOUT_CODE = 0x107;
constexpr int ESP_FAIL_CODE = -1;

// One bus call, in the order made.
struct Op
{
  char kind; // R read, W write, C expander configure, O expander output, D delay
  uint32_t a;
  uint32_t b;
};

struct FakeBus
{
  uint8_t regs[256];
  Op ops[64];
  int count = 0;
  int failAll = OK;      // every call fails with this
  int failReadReg = -1;  // the first read of this register fails
  int failWriteReg = -1; // every write to this register fails
  int stuckReg = -1;     // writes to this register store stuckValue instead
  uint8_t stuckValue = 0;
  int failOutputCall = -1; // this expander output call (0-based) fails
  int outputCalls = 0;
  bool readFailed = false;

  FakeBus() { memset(regs, 0, sizeof(regs)); }

  void log(char kind, uint32_t a, uint32_t b)
  {
    TEST_ASSERT_TRUE_MESSAGE(count < 64, "too many bus calls");
    ops[count++] = {kind, a, b};
  }
};

static int fakeRead(void *ctx, uint8_t reg, uint8_t *value)
{
  FakeBus *f = static_cast<FakeBus *>(ctx);
  f->log('R', reg, f->regs[reg]);
  if (f->failAll != OK)
    return f->failAll;
  if (reg == f->failReadReg && !f->readFailed)
  {
    f->readFailed = true;
    return ESP_FAIL_CODE;
  }
  *value = f->regs[reg];
  return OK;
}

static int fakeWrite(void *ctx, uint8_t reg, uint8_t value)
{
  FakeBus *f = static_cast<FakeBus *>(ctx);
  f->log('W', reg, value);
  if (f->failAll != OK)
    return f->failAll;
  if (reg == f->failWriteReg)
    return ESP_ERR_TIMEOUT_CODE;
  f->regs[reg] = reg == f->stuckReg ? f->stuckValue : value;
  return OK;
}

static int fakeConfigure(void *ctx, uint8_t outputMask)
{
  FakeBus *f = static_cast<FakeBus *>(ctx);
  f->log('C', outputMask, 0);
  return f->failAll;
}

static int fakeOutputs(void *ctx, uint8_t mask, uint8_t levels)
{
  FakeBus *f = static_cast<FakeBus *>(ctx);
  f->log('O', mask, levels);
  int call = f->outputCalls++;
  if (f->failAll != OK)
    return f->failAll;
  return call == f->failOutputCall ? 1 : OK;
}

static void fakeDelay(void *ctx, uint32_t ms)
{
  static_cast<FakeBus *>(ctx)->log('D', ms, 0);
}

static Bus busFor(FakeBus &f)
{
  return Bus{&f, fakeRead, fakeWrite, fakeConfigure, fakeOutputs, fakeDelay};
}

static void runOn(FakeBus &f, Report &r)
{
  Bus bus = busFor(f);
  run(bus, r);
}

static void expectOp(const FakeBus &f, int i, char kind, uint32_t a, uint32_t b)
{
  char msg[48];
  snprintf(msg, sizeof(msg), "op %d", i);
  TEST_ASSERT_TRUE_MESSAGE(i < f.count, msg);
  TEST_ASSERT_EQUAL_CHAR_MESSAGE(kind, f.ops[i].kind, msg);
  TEST_ASSERT_EQUAL_UINT32_MESSAGE(a, f.ops[i].a, msg);
  if (kind != 'R') // a read logs the register's content before the call
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(b, f.ops[i].b, msg);
}

static int writesTo(const FakeBus &f, uint8_t reg)
{
  int n = 0;
  for (int i = 0; i < f.count; i++)
    if (f.ops[i].kind == 'W' && f.ops[i].a == reg)
      n++;
  return n;
}

static int lastWriteTo(const FakeBus &f, uint8_t reg)
{
  int v = -1;
  for (int i = 0; i < f.count; i++)
    if (f.ops[i].kind == 'W' && f.ops[i].a == reg)
      v = (int)f.ops[i].b;
  return v;
}

// --- a working bus -----------------------------------------------------------

void test_working_bus_order_and_values()
{
  FakeBus f;
  // Power-up contents, with bits outside each field set.
  f.regs[0x82] = 0xE0; // DCDC1 field 0 (1.5 V), reserved bits set
  f.regs[0x15] = 0x5F; // VINDPM 5.08 V, upper bits set
  f.regs[0x16] = 0x33; // 1000 mA, upper bits set
  f.regs[0x90] = 0xFF; // every LDO on
  Report r;
  runOn(f, r);

  int i = 0;
  // DCDC1: read, write 3.3 V (0x12) keeping bits 7-5, read back.
  expectOp(f, i++, 'R', 0x82, 0);
  expectOp(f, i++, 'W', 0x82, 0xF2);
  expectOp(f, i++, 'R', 0x82, 0);
  // VBUS voltage floor 4.36 V (6) in bits 3-0.
  expectOp(f, i++, 'R', 0x15, 0);
  expectOp(f, i++, 'W', 0x15, 0x56);
  expectOp(f, i++, 'R', 0x15, 0);
  // VBUS current limit 1500 mA (4) in bits 2-0.
  expectOp(f, i++, 'R', 0x16, 0);
  expectOp(f, i++, 'W', 0x16, 0x34);
  expectOp(f, i++, 'R', 0x16, 0);
  // Camera rails off: bits 0, 1, 4 and 5 of 0x90.
  expectOp(f, i++, 'R', 0x90, 0);
  expectOp(f, i++, 'W', 0x90, 0xCC);
  expectOp(f, i++, 'R', 0x90, 0);
  // EXIO1 an output, then the reset pulse through the masked output write.
  expectOp(f, i++, 'C', 0x02, 0);
  expectOp(f, i++, 'O', 0x02, 0x02);
  expectOp(f, i++, 'D', 10, 0);
  expectOp(f, i++, 'O', 0x02, 0x00);
  expectOp(f, i++, 'D', 10, 0);
  expectOp(f, i++, 'O', 0x02, 0x02);
  expectOp(f, i++, 'D', 200, 0);
  TEST_ASSERT_EQUAL_INT(i, f.count);

  TEST_ASSERT_TRUE(allOk(r));
  for (int s = 0; s < STEP_COUNT; s++)
    TEST_ASSERT_EQUAL_INT((int)Result::Ok, (int)r.steps[s].result);
}

void test_dcdc_onoff_register_is_never_written()
{
  FakeBus f;
  memset(f.regs, 0xFF, sizeof(f.regs));
  Report r;
  runOn(f, r);
  TEST_ASSERT_EQUAL_INT(0, writesTo(f, REG_DCDC_ONOFF));
  for (int i = 0; i < f.count; i++)
    TEST_ASSERT_FALSE(f.ops[i].kind == 'R' && f.ops[i].a == REG_DCDC_ONOFF);
}

// --- each field alone ---------------------------------------------------------

struct Field
{
  uint8_t reg;
  uint8_t mask;
  uint8_t setting;
};

static const Field FIELDS[] = {
    {0x82, 0x1F, 0x12}, // DCDC1 3.3 V
    {0x15, 0x0F, 0x06}, // VBUS 4.36 V
    {0x16, 0x07, 0x04}, // VBUS 1500 mA
    {0x90, 0x33, 0x00}, // camera rails off
};

void test_written_values_keep_the_bits_outside_each_field()
{
  static const uint8_t OUTSIDE[] = {0xFF, 0x00};
  for (uint8_t outside : OUTSIDE)
  {
    FakeBus f;
    for (const Field &fd : FIELDS)
      f.regs[fd.reg] = (uint8_t)(outside & ~fd.mask);
    Report r;
    runOn(f, r);
    TEST_ASSERT_TRUE(allOk(r));
    for (const Field &fd : FIELDS)
    {
      uint8_t expected = (uint8_t)((outside & ~fd.mask) | fd.setting);
      TEST_ASSERT_EQUAL_INT_MESSAGE(1, writesTo(f, fd.reg), "one write per register");
      TEST_ASSERT_EQUAL_HEX8(expected, (uint8_t)lastWriteTo(f, fd.reg));
    }
  }
}

void test_shared_ldo_register_keeps_the_rails_it_does_not_own()
{
  FakeBus f;
  f.regs[0x90] = 0xFF; // all eight rails on
  Report r;
  runOn(f, r);
  TEST_ASSERT_EQUAL_HEX8(0xCC, (uint8_t)lastWriteTo(f, 0x90)); // ALDO3, ALDO4, CPUSLDO, DLDO1 stay on

  FakeBus g;
  g.regs[0x90] = 0x33; // only the camera rails on
  runOn(g, r);
  TEST_ASSERT_EQUAL_HEX8(0x00, (uint8_t)lastWriteTo(g, 0x90));
}

// --- failures -----------------------------------------------------------------

void test_failed_read_of_ldo_register_leaves_it_unwritten()
{
  FakeBus f;
  f.regs[0x90] = 0xFF;
  f.failReadReg = 0x90;
  Report r;
  runOn(f, r);
  TEST_ASSERT_EQUAL_INT(0, writesTo(f, 0x90));
  const Outcome &o = outcome(r, Step::CameraRails);
  TEST_ASSERT_EQUAL_INT((int)Result::TransferError, (int)o.result);
  TEST_ASSERT_EQUAL_HEX8(0x90, o.reg);
  TEST_ASSERT_EQUAL_INT(ESP_FAIL_CODE, o.error);
  // The later steps still ran.
  TEST_ASSERT_EQUAL_INT((int)Result::Ok, (int)outcome(r, Step::ExpanderPins).result);
  TEST_ASSERT_EQUAL_INT((int)Result::Ok, (int)outcome(r, Step::PanelReset).result);
  TEST_ASSERT_EQUAL_INT(3, f.outputCalls);
}

static void checkOneVbusReadFails(uint8_t failing, uint8_t other, uint8_t otherValue)
{
  FakeBus f;
  f.failReadReg = failing;
  Report r;
  runOn(f, r);
  TEST_ASSERT_EQUAL_INT(0, writesTo(f, failing));
  TEST_ASSERT_EQUAL_INT(1, writesTo(f, other));
  TEST_ASSERT_EQUAL_HEX8(otherValue, (uint8_t)lastWriteTo(f, other));
  // The other register was read back after its write.
  int reads = 0;
  for (int i = 0; i < f.count; i++)
    if (f.ops[i].kind == 'R' && f.ops[i].a == other)
      reads++;
  TEST_ASSERT_EQUAL_INT(2, reads);
  const Outcome &o = outcome(r, Step::VbusLimits);
  TEST_ASSERT_EQUAL_INT((int)Result::TransferError, (int)o.result);
  TEST_ASSERT_EQUAL_HEX8(failing, o.reg);
  TEST_ASSERT_EQUAL_INT((int)Result::Ok, (int)outcome(r, Step::CameraRails).result);
}

void test_failed_read_of_one_vbus_register_still_sets_the_other()
{
  checkOneVbusReadFails(0x15, 0x16, 0x04);
  checkOneVbusReadFails(0x16, 0x15, 0x06);
}

void test_failed_write_is_reported_and_later_steps_run()
{
  FakeBus f;
  f.failWriteReg = 0x82;
  Report r;
  runOn(f, r);
  const Outcome &o = outcome(r, Step::Dcdc1Voltage);
  TEST_ASSERT_EQUAL_INT((int)Result::TransferError, (int)o.result);
  TEST_ASSERT_EQUAL_INT(ESP_ERR_TIMEOUT_CODE, o.error);
  TEST_ASSERT_EQUAL_HEX8(0x82, o.reg);
  TEST_ASSERT_EQUAL_INT((int)Result::Ok, (int)outcome(r, Step::VbusLimits).result);
  TEST_ASSERT_EQUAL_INT((int)Result::Ok, (int)outcome(r, Step::CameraRails).result);
  TEST_ASSERT_EQUAL_INT((int)Result::Ok, (int)outcome(r, Step::ExpanderPins).result);
  TEST_ASSERT_EQUAL_INT((int)Result::Ok, (int)outcome(r, Step::PanelReset).result);
  // The later steps ran, not merely went unreported.
  TEST_ASSERT_EQUAL_INT(1, writesTo(f, 0x15));
  TEST_ASSERT_EQUAL_INT(1, writesTo(f, 0x16));
  TEST_ASSERT_EQUAL_INT(1, writesTo(f, 0x90));
  TEST_ASSERT_EQUAL_INT(3, f.outputCalls);
  TEST_ASSERT_FALSE(allOk(r));
}

void test_mismatched_read_back_is_reported_with_its_values()
{
  FakeBus f;
  f.regs[0x16] = 0x00;
  f.stuckReg = 0x16;
  f.stuckValue = 0x01;
  Report r;
  runOn(f, r);
  const Outcome &o = outcome(r, Step::VbusLimits);
  TEST_ASSERT_EQUAL_INT((int)Result::Mismatch, (int)o.result);
  TEST_ASSERT_EQUAL_HEX8(0x16, o.reg);
  TEST_ASSERT_EQUAL_HEX8(0x04, o.written);
  TEST_ASSERT_EQUAL_HEX8(0x01, o.read);
  TEST_ASSERT_EQUAL_INT((int)Result::Ok, (int)outcome(r, Step::CameraRails).result);
}

void test_failed_reset_level_is_reported_and_the_pulse_ends_high()
{
  FakeBus f;
  f.failOutputCall = 1; // the low level
  Report r;
  runOn(f, r);
  const Outcome &o = outcome(r, Step::PanelReset);
  TEST_ASSERT_EQUAL_INT((int)Result::TransferError, (int)o.result);
  TEST_ASSERT_EQUAL_INT(1, o.error);
  TEST_ASSERT_EQUAL_INT(3, f.outputCalls);
  expectOp(f, f.count - 2, 'O', 0x02, 0x02);
}

void test_all_timeout_bus_reports_every_step()
{
  FakeBus f;
  f.failAll = ESP_ERR_TIMEOUT_CODE;
  Report r;
  runOn(f, r);
  for (int s = 0; s < STEP_COUNT; s++)
  {
    TEST_ASSERT_EQUAL_INT((int)Result::TransferError, (int)r.steps[s].result);
    TEST_ASSERT_EQUAL_INT(ESP_ERR_TIMEOUT_CODE, r.steps[s].error);
  }
  // No register was written after its read failed.
  for (int i = 0; i < f.count; i++)
    TEST_ASSERT_NOT_EQUAL('W', f.ops[i].kind);
  TEST_ASSERT_EQUAL_INT(3, f.outputCalls);
}

void test_step_names()
{
  for (int s = 0; s < STEP_COUNT; s++)
  {
    const char *name = stepName((Step)s);
    TEST_ASSERT_TRUE(strlen(name) > 0 && strlen(name) <= 14);
  }
}

// The console and start-up log lines name the failed step with its register,
// the value written and the value read (bridge-board: a failed power-manager
// write, a read-back that differs).
void test_log_and_console_lines_name_the_failure()
{
  char line[LOG_LINE_CHARS + 1];
  char console[128];

  Outcome transfer;
  transfer.result = Result::TransferError;
  transfer.error = ESP_ERR_TIMEOUT_CODE;
  transfer.reg = REG_DCDC1_VOLTAGE;
  logLine(Step::Dcdc1Voltage, transfer, line, sizeof(line));
  TEST_ASSERT_EQUAL_STRING("DCDC1 3.3 V: 82 err 263", line);
  TEST_ASSERT_TRUE(consoleLine(Step::Dcdc1Voltage, transfer, "ESP_ERR_TIMEOUT", console, sizeof(console)));
  TEST_ASSERT_EQUAL_STRING("board: DCDC1 3.3 V failed: register 0x82, ESP_ERR_TIMEOUT", console);

  Outcome expander;
  expander.result = Result::TransferError;
  expander.error = ESP_FAIL_CODE;
  logLine(Step::PanelReset, expander, line, sizeof(line));
  TEST_ASSERT_EQUAL_STRING("panel reset: err -1", line);
  TEST_ASSERT_TRUE(consoleLine(Step::PanelReset, expander, "ESP_FAIL", console, sizeof(console)));
  TEST_ASSERT_EQUAL_STRING("board: panel reset failed: ESP_FAIL", console);

  Outcome mismatch;
  mismatch.result = Result::Mismatch;
  mismatch.reg = REG_LDO_ONOFF;
  mismatch.written = 0x8C;
  mismatch.read = 0xBF;
  logLine(Step::CameraRails, mismatch, line, sizeof(line));
  TEST_ASSERT_EQUAL_STRING("camera rails: 90 w8C rBF", line);
  TEST_ASSERT_TRUE(consoleLine(Step::CameraRails, mismatch, "ESP_OK", console, sizeof(console)));
  TEST_ASSERT_EQUAL_STRING("board: camera rails failed: register 0x90 wrote 0x8C, read back 0xBF", console);

  Outcome ok;
  TEST_ASSERT_FALSE(consoleLine(Step::VbusLimits, ok, "ESP_OK", console, sizeof(console)));
  TEST_ASSERT_EQUAL_STRING("", console);
  logLine(Step::VbusLimits, ok, line, sizeof(line));
  TEST_ASSERT_EQUAL_STRING("VBUS limits ok", line);
}

// Every step's longest line fits the start-up log uncut, so the step name and
// the values are never truncated.
void test_log_lines_fit_the_startup_log()
{
  Outcome worst[3];
  worst[0].result = Result::TransferError;
  worst[0].error = INT32_MIN;
  worst[0].reg = 0xFF;
  worst[1].result = Result::TransferError;
  worst[1].error = INT32_MIN;
  worst[2].result = Result::Mismatch;
  worst[2].reg = 0xFF;
  worst[2].written = 0xFF;
  worst[2].read = 0xFF;
  for (int i = 0; i < STEP_COUNT; i++)
    for (const Outcome &o : worst)
    {
      char line[128];
      logLine((Step)i, o, line, sizeof(line));
      TEST_ASSERT_LESS_OR_EQUAL_MESSAGE(LOG_LINE_CHARS, (int)strlen(line), line);
      TEST_ASSERT_EQUAL_INT_MESSAGE(0, strncmp(line, stepName((Step)i), strlen(stepName((Step)i))), line);
    }
}

int main()
{
  UNITY_BEGIN();
  RUN_TEST(test_working_bus_order_and_values);
  RUN_TEST(test_dcdc_onoff_register_is_never_written);
  RUN_TEST(test_written_values_keep_the_bits_outside_each_field);
  RUN_TEST(test_shared_ldo_register_keeps_the_rails_it_does_not_own);
  RUN_TEST(test_failed_read_of_ldo_register_leaves_it_unwritten);
  RUN_TEST(test_failed_read_of_one_vbus_register_still_sets_the_other);
  RUN_TEST(test_failed_write_is_reported_and_later_steps_run);
  RUN_TEST(test_mismatched_read_back_is_reported_with_its_values);
  RUN_TEST(test_failed_reset_level_is_reported_and_the_pulse_ends_high);
  RUN_TEST(test_all_timeout_bus_reports_every_step);
  RUN_TEST(test_step_names);
  RUN_TEST(test_log_and_console_lines_name_the_failure);
  RUN_TEST(test_log_lines_fit_the_startup_log);
  return UNITY_END();
}
