#include "board_power.h"

#include <esp_err.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "board/power_bringup.h"
#include "board_i2c.h"
#include "display.h"
#include "status/status_screen.h"

static_assert(power_bringup::OK == ESP_OK, "power_bringup::OK must equal ESP_OK");
static_assert(power_bringup::PANEL_RESET_PIN == board_i2c::EXIO_LCD_RESET, "the panel reset is EXIO1");
static_assert(power_bringup::LOG_LINE_CHARS == status_screen::LINE_CHARS, "a bring-up line fits the start-up log");

namespace board_power
{

// How long a bring-up call waits for the I2C adapter's lock. Nothing else
// uses the bus during start-up, so this only bounds a fault.
constexpr uint32_t LOCK_TIMEOUT_MS = 100;

static esp_err_t startError = ESP_OK;
static power_bringup::Report report;

namespace
{

int pmuRead(void *, uint8_t reg, uint8_t *value)
{
  return board_i2c::pmuRead(reg, *value, LOCK_TIMEOUT_MS);
}

int pmuWrite(void *, uint8_t reg, uint8_t value)
{
  return board_i2c::pmuWrite(reg, value, LOCK_TIMEOUT_MS);
}

int expanderConfigure(void *, uint8_t outputMask)
{
  return board_i2c::expanderConfigure(outputMask, LOCK_TIMEOUT_MS);
}

int expanderWriteOutputs(void *, uint8_t mask, uint8_t levels)
{
  return board_i2c::expanderWriteOutputs(mask, levels, LOCK_TIMEOUT_MS);
}

void delayMs(void *, uint32_t ms)
{
  // At least one tick, so a delay never becomes a yield.
  TickType_t ticks = pdMS_TO_TICKS(ms);
  vTaskDelay(ticks > 0 ? ticks : 1);
}

} // namespace

void start()
{
  startError = board_i2c::start();
  if (startError != ESP_OK)
    printf("board: I2C start failed (%s); bring-up continues\n", esp_err_to_name(startError));

  // Run whatever start() returned: on a bus that never came up every step
  // fails and is named, as on a stuck bus.
  const power_bringup::Bus bus = {nullptr, pmuRead, pmuWrite, expanderConfigure, expanderWriteOutputs, delayMs};
  power_bringup::run(bus, report);

  for (int i = 0; i < power_bringup::STEP_COUNT; i++)
  {
    const power_bringup::Outcome &o = report.steps[i];
    char line[96];
    if (power_bringup::consoleLine((power_bringup::Step)i, o, esp_err_to_name(o.error), line, sizeof(line)))
      printf("%s\n", line);
  }
  if (power_bringup::allOk(report))
    printf("board: AXP2101 set (DCDC1 3.3 V, VBUS 4.36 V / 1500 mA, camera rails off), panel reset\n");
}

bool ok()
{
  return startError == ESP_OK && power_bringup::allOk(report);
}

void showInStartupLog()
{
  char line[status_screen::LINE_CHARS + 1];
  if (startError != ESP_OK)
  {
    snprintf(line, sizeof(line), "Board I2C: err %d", startError);
    display::bootMessage(line, false);
  }
  if (power_bringup::allOk(report))
  {
    display::bootMessage("Board: power, panel ok");
    return;
  }
  for (int i = 0; i < power_bringup::STEP_COUNT; i++)
  {
    const power_bringup::Outcome &o = report.steps[i];
    if (o.result == power_bringup::Result::Ok)
      continue;
    power_bringup::logLine((power_bringup::Step)i, o, line, sizeof(line));
    display::bootMessage(line, false);
  }
}

} // namespace board_power
