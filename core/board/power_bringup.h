#ifndef BOARD_POWER_BRINGUP_H
#define BOARD_POWER_BRINGUP_H

// The bridge board's bring-up at start-up (spec bridge-board: board bring-up
// at start-up): the AXP2101 power manager's settings, each read back, then
// the panel and touch reset through the TCA9554 expander. Every step runs
// whatever the steps before it did, and each step's outcome is returned for
// the console and the start-up log; the boot path carries on either way.
//
// Every power-manager write is a read-modify-write of its setting's own
// field: the register is read, only the field's bits change, the result is
// written and read back. Bits outside the field keep the value read, since
// several registers are shared (0x90 switches eight rails). A failed read
// leaves that register unwritten. DCDC1 is on from power-up and the DCDC
// on/off register (0x80, shared with DCDC2-5) is never written.
//
// Hardware-free: the bridge's board_power adapter binds the bus to its I2C
// adapter (board_i2c) and vTaskDelay; host tests pass a fake bus.
#include <stddef.h>
#include <stdint.h>
#include "board/expander_output.h"

namespace power_bringup
{

// The bus's success status (on the bridge, ESP_OK). Any other value is a
// failure, kept in the step's outcome as it is.
constexpr int OK = 0;

// AXP2101 registers, fields and settings. Sources: the AXP2101 datasheet's
// register map, as XPowersLib (AXP2101Constants.h, XPowersAXP2101.tpp)
// encodes it, and Waveshare's ESP32-S3-Touch-LCD-3.5 example
// 02_axp2101_example (VBUS limits 4.36 V and 1500 mA, DCDC1 3.3 V).
constexpr uint8_t AXP2101_ADDRESS = 0x34;
// Input voltage limit (VINDPM): bits 3-0, 3.88 V + 80 mV per step.
constexpr uint8_t REG_VBUS_VOLTAGE_LIMIT = 0x15;
constexpr uint8_t VBUS_VOLTAGE_LIMIT_MASK = 0x0F;
constexpr uint8_t VBUS_VOLTAGE_LIMIT_4V36 = 6;
// Input current limit: bits 2-0, 0 = 100 mA, 1 = 500, 2 = 900, 3 = 1000,
// 4 = 1500, 5 = 2000 mA.
constexpr uint8_t REG_VBUS_CURRENT_LIMIT = 0x16;
constexpr uint8_t VBUS_CURRENT_LIMIT_MASK = 0x07;
constexpr uint8_t VBUS_CURRENT_LIMIT_1500MA = 4;
// DCDC on/off (shared with DCDC2-5): never written; named so tests can say so.
constexpr uint8_t REG_DCDC_ONOFF = 0x80;
// DCDC1 voltage: bits 4-0, 1.5 V + 100 mV per step.
constexpr uint8_t REG_DCDC1_VOLTAGE = 0x82;
constexpr uint8_t DCDC1_VOLTAGE_MASK = 0x1F;
constexpr uint8_t DCDC1_VOLTAGE_3V3 = (3300 - 1500) / 100;
// LDO on/off 0: bit 0 ALDO1, 1 ALDO2, 2 ALDO3, 3 ALDO4, 4 BLDO1, 5 BLDO2,
// 6 CPUSLDO, 7 DLDO1. The camera rails are ALDO1, ALDO2, BLDO1 and BLDO2.
constexpr uint8_t REG_LDO_ONOFF = 0x90;
constexpr uint8_t CAMERA_RAILS_MASK = (1u << 0) | (1u << 1) | (1u << 4) | (1u << 5);
constexpr uint8_t CAMERA_RAILS_OFF = 0;

// The panel and touch reset on the TCA9554 (Waveshare's examples: high
// 10 ms, low 10 ms, high, then 200 ms to settle).
constexpr uint8_t PANEL_RESET_PIN = expander_output::EXIO_LCD_RESET;
constexpr uint32_t RESET_HIGH_MS = 10;
constexpr uint32_t RESET_LOW_MS = 10;
constexpr uint32_t RESET_SETTLE_MS = 200;

// The register bus. Every function returns OK or a failure status.
struct Bus
{
  void *ctx;
  int (*pmuRead)(void *ctx, uint8_t reg, uint8_t *value);
  int (*pmuWrite)(void *ctx, uint8_t reg, uint8_t value);
  // Makes the pins in outputMask outputs and every other pin an input.
  int (*expanderConfigure)(void *ctx, uint8_t outputMask);
  // The expander's masked output write (board_i2c::expanderWriteOutputs).
  int (*expanderWriteOutputs)(void *ctx, uint8_t mask, uint8_t levels);
  void (*delayMs)(void *ctx, uint32_t ms);
};

// The steps, in the order they run.
enum class Step : uint8_t
{
  Dcdc1Voltage, // DCDC1 kept at 3.3 V
  VbusLimits,   // the VBUS voltage floor, then the current limit
  CameraRails,  // ALDO1, ALDO2, BLDO1 and BLDO2 off
  ExpanderPins, // EXIO1 an output, every other pin an input
  PanelReset,   // the reset pulse on EXIO1
};
constexpr int STEP_COUNT = 5;

enum class Result : uint8_t
{
  Ok,
  TransferError, // a read, write or expander transfer failed: error holds its status
  Mismatch,      // a register read back other than written: reg, written, read
};

struct Outcome
{
  Result result = Result::Ok;
  int error = OK;      // TransferError: the bus's status
  uint8_t reg = 0;     // TransferError on a register, Mismatch: the register
  uint8_t written = 0; // Mismatch: the value written
  uint8_t read = 0;    // Mismatch: the value read back
};

// Each step's outcome, by Step. A step with several transfers keeps its first
// failure; its later transfers still run.
struct Report
{
  Outcome steps[STEP_COUNT];
};

/**
 * @brief Runs every step on @p bus, whatever the earlier ones did.
 */
void run(const Bus &bus, Report &out);

/**
 * @brief The outcome of @p step in @p report.
 */
const Outcome &outcome(const Report &report, Step step);

/**
 * @brief True when every step succeeded.
 */
bool allOk(const Report &report);

/**
 * @brief A short name for @p step, for the console and the start-up log
 * (printable ASCII, at most 14 characters).
 */
const char *stepName(Step step);

// The longest start-up log line logLine() writes, without the terminator
// (the bridge's status_screen::LINE_CHARS).
constexpr int LOG_LINE_CHARS = 38;

/**
 * @brief The start-up log line for @p step's outcome @p o: `<name> ok`,
 * `<name>: <reg> err <status>` (`<name>: err <status>` for an expander
 * transfer) or `<name>: <reg> w<written> r<read>`, registers and values in
 * hex. At most LOG_LINE_CHARS characters, cut to @p size.
 */
void logLine(Step step, const Outcome &o, char *line, size_t size);

/**
 * @brief The console line for @p step's outcome @p o, without a newline:
 * `board: <name> failed: register 0x<reg>, <errorName>` (no register for an
 * expander transfer) or `board: <name> failed: register 0x<reg> wrote
 * 0x<written>, read back 0x<read>`. @p errorName names o.error (on the
 * bridge, esp_err_to_name). Returns false, writing an empty line, when the
 * step succeeded.
 */
bool consoleLine(Step step, const Outcome &o, const char *errorName, char *line, size_t size);

} // namespace power_bringup

#endif // BOARD_POWER_BRINGUP_H
