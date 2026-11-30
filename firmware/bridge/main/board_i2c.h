#ifndef BRIDGE_BOARD_I2C_H
#define BRIDGE_BOARD_I2C_H

// The board's one I2C bus (I2C_NUM_0, SCL GPIO7, SDA GPIO8, 100 kHz) and its
// one owner: the AXP2101 power manager (0x34) and the TCA9554 expander
// (0x20), on ESP-IDF's I2C master driver. Nothing else in the bridge touches
// the bus (no Arduino Wire: both would claim the same controller).
//
// One FreeRTOS mutex is held for every transaction this adapter issues (each
// register access, and the whole read-modify-write of the expander's output
// register) and for nothing else. Every function takes timeoutMs for the
// mutex and returns ESP_ERR_TIMEOUT rather than wait longer; each transfer
// has a 50 ms driver timeout. The robot link task never calls this adapter,
// so I2C never delays a command frame. None of the functions may be called
// before start() (they return ESP_ERR_INVALID_STATE).
//
// The expander's output register is shared by the owners of its output pins:
// expanderWriteOutputs changes only the caller's pins, through
// expander_output::State (core/board), which commits a value only once the
// expander accepted it.
//
// Published for bridge-sd-log, which reads the TF card-detect input
// (EXIO_SD_DETECT; on V2 boards only, EXIO3 is SD_CS on V1, see
// expander_output.h) with expanderReadInputs; a change to this interface is
// made in both changes together.
#include <stdint.h>
#include <esp_err.h>
#include "board/expander_output.h"

namespace board_i2c
{

// The expander's pins by owner (core/board/expander_output, where a
// static_assert fails the build if a pin is given to two owners).
using expander_output::EXIO_LCD_RESET; // output: board_power, the panel reset
using expander_output::EXIO_SD_DETECT; // input: bridge-sd-log

/**
 * @brief Creates the bus, the two devices and the mutex, then reads the
 * expander's output register and seeds the shared output value with it. A
 * second call after success does nothing and returns ESP_OK. When only the
 * seed read failed, the bus stays usable and the seed is retried by the next
 * start() or the first expanderWriteOutputs.
 */
esp_err_t start();

/**
 * @brief One AXP2101 register read, under the lock (board_power only).
 */
esp_err_t pmuRead(uint8_t reg, uint8_t &value, uint32_t timeoutMs);

/**
 * @brief One AXP2101 register write, under the lock (board_power only).
 */
esp_err_t pmuWrite(uint8_t reg, uint8_t value, uint32_t timeoutMs);

/**
 * @brief Makes the expander pins in @p outputMask outputs and every other
 * pin an input (configuration register). Only the bring-up sets directions.
 */
esp_err_t expanderConfigure(uint8_t outputMask, uint32_t timeoutMs);

/**
 * @brief Sets the expander output pins in @p mask to @p levels, keeping every
 * other pin's level: one read-modify-write of the shared value under the
 * lock, committed only when the expander accepted it.
 * @return the transfer's status, unchanged
 */
esp_err_t expanderWriteOutputs(uint8_t mask, uint8_t levels, uint32_t timeoutMs);

/**
 * @brief Reads the expander's input port register, under the lock.
 */
esp_err_t expanderReadInputs(uint8_t &levels, uint32_t timeoutMs);

} // namespace board_i2c

#endif // BRIDGE_BOARD_I2C_H
