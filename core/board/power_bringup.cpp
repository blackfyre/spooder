#include "power_bringup.h"

#include <stdio.h>

namespace power_bringup
{

namespace
{

// Keeps the step's first failure.
void fail(Outcome &o, Result result, int error, uint8_t reg, uint8_t written, uint8_t read)
{
  if (o.result != Result::Ok)
    return;
  o.result = result;
  o.error = error;
  o.reg = reg;
  o.written = written;
  o.read = read;
}

// Read, change only @p mask's bits to @p setting's, write, read back. A
// failed read leaves the register unwritten; a failed write is not read back.
void setField(const Bus &bus, Outcome &o, uint8_t reg, uint8_t mask, uint8_t setting)
{
  uint8_t was = 0;
  int status = bus.pmuRead(bus.ctx, reg, &was);
  if (status != OK)
  {
    fail(o, Result::TransferError, status, reg, 0, 0);
    return;
  }
  uint8_t value = (uint8_t)((was & (uint8_t)~mask) | (setting & mask));
  status = bus.pmuWrite(bus.ctx, reg, value);
  if (status != OK)
  {
    fail(o, Result::TransferError, status, reg, 0, 0);
    return;
  }
  uint8_t back = 0;
  status = bus.pmuRead(bus.ctx, reg, &back);
  if (status != OK)
  {
    fail(o, Result::TransferError, status, reg, 0, 0);
    return;
  }
  if (back != value)
    fail(o, Result::Mismatch, OK, reg, value, back);
}

void pulseLevel(const Bus &bus, Outcome &o, uint8_t levels, uint32_t holdMs)
{
  int status = bus.expanderWriteOutputs(bus.ctx, PANEL_RESET_PIN, levels);
  if (status != OK)
    fail(o, Result::TransferError, status, 0, 0, 0);
  bus.delayMs(bus.ctx, holdMs);
}

} // namespace

void run(const Bus &bus, Report &out)
{
  out = Report{};
  setField(bus, out.steps[(int)Step::Dcdc1Voltage], REG_DCDC1_VOLTAGE, DCDC1_VOLTAGE_MASK, DCDC1_VOLTAGE_3V3);

  Outcome &vbus = out.steps[(int)Step::VbusLimits];
  setField(bus, vbus, REG_VBUS_VOLTAGE_LIMIT, VBUS_VOLTAGE_LIMIT_MASK, VBUS_VOLTAGE_LIMIT_4V36);
  setField(bus, vbus, REG_VBUS_CURRENT_LIMIT, VBUS_CURRENT_LIMIT_MASK, VBUS_CURRENT_LIMIT_1500MA);

  setField(bus, out.steps[(int)Step::CameraRails], REG_LDO_ONOFF, CAMERA_RAILS_MASK, CAMERA_RAILS_OFF);

  int status = bus.expanderConfigure(bus.ctx, PANEL_RESET_PIN);
  if (status != OK)
    fail(out.steps[(int)Step::ExpanderPins], Result::TransferError, status, 0, 0, 0);

  // Every level is written even after a failure, so a pulse that failed
  // half-way still tries to end high (out of reset).
  Outcome &reset = out.steps[(int)Step::PanelReset];
  pulseLevel(bus, reset, PANEL_RESET_PIN, RESET_HIGH_MS);
  pulseLevel(bus, reset, 0, RESET_LOW_MS);
  pulseLevel(bus, reset, PANEL_RESET_PIN, RESET_SETTLE_MS);
}

const Outcome &outcome(const Report &report, Step step)
{
  return report.steps[(int)step];
}

bool allOk(const Report &report)
{
  for (const Outcome &o : report.steps)
    if (o.result != Result::Ok)
      return false;
  return true;
}

const char *stepName(Step step)
{
  switch (step)
  {
  case Step::Dcdc1Voltage:
    return "DCDC1 3.3 V";
  case Step::VbusLimits:
    return "VBUS limits";
  case Step::CameraRails:
    return "camera rails";
  case Step::ExpanderPins:
    return "TCA9554 pins";
  case Step::PanelReset:
    return "panel reset";
  }
  return "?"; // unreachable: every step is named above
}

void logLine(Step step, const Outcome &o, char *line, size_t size)
{
  if (size == 0)
    return;
  const char *name = stepName(step);
  switch (o.result)
  {
  case Result::Ok:
    snprintf(line, size, "%s ok", name);
    return;
  case Result::TransferError:
    if (o.reg != 0)
      snprintf(line, size, "%s: %02X err %d", name, o.reg, o.error);
    else
      snprintf(line, size, "%s: err %d", name, o.error);
    return;
  case Result::Mismatch:
    snprintf(line, size, "%s: %02X w%02X r%02X", name, o.reg, o.written, o.read);
    return;
  }
  line[0] = '\0'; // unreachable: every result is handled above
}

bool consoleLine(Step step, const Outcome &o, const char *errorName, char *line, size_t size)
{
  if (size == 0)
    return o.result != Result::Ok;
  const char *name = stepName(step);
  switch (o.result)
  {
  case Result::Ok:
    line[0] = '\0';
    return false;
  case Result::TransferError:
    if (o.reg != 0)
      snprintf(line, size, "board: %s failed: register 0x%02X, %s", name, o.reg, errorName);
    else
      snprintf(line, size, "board: %s failed: %s", name, errorName);
    return true;
  case Result::Mismatch:
    snprintf(line, size, "board: %s failed: register 0x%02X wrote 0x%02X, read back 0x%02X", name, o.reg, o.written,
             o.read);
    return true;
  }
  line[0] = '\0'; // unreachable: every result is handled above
  return false;
}

} // namespace power_bringup
