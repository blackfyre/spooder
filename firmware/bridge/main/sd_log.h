#ifndef BRIDGE_SD_LOG_H
#define BRIDGE_SD_LOG_H

// The bridge's SD card log (openspec bridge-sd-log, design D1, D3, D5, D6):
// every frame the robot link sends or accepts, and the decoder's counts, as
// splog records on the board's TF card (Spooder/logs/bridge-NNNNNN.splog).
//
// Two sides, joined by a FreeRTOS message buffer (32 KiB, internal RAM):
// - the robot link task offers frames and counts (offerSent, offerReceived,
//   offerCounts); core/session_log's producer encodes them and sends each
//   to the buffer with a zero timeout, so the link task never waits, and
//   nothing is encoded while no file is open;
// - the writer task (priority 1, on the core away from the link task)
//   drains the buffer through core/session_log's writer into a 4 KiB
//   DMA-capable staging block and onto the card: SDMMC in 1-bit mode on the
//   TF slot (CLK GPIO11, CMD GPIO10, D0 GPIO9), FAT through FatFS, never
//   formatted.
// The screen reads view(), a briefly locked copy the writer task refreshes.
//
// Card detect (the slot's CD contact on TCA9554 EXIO3, V2 boards only) is a
// build setting, SD_CARD_DETECT, off by default (design D3): until a board
// confirms the revision and the polarity, the writer probes the card instead.
#include <stdint.h>
#include "session_log/writer.h"
#include "wifi_drive/drive_mode.h"

// Build setting: 1 reads the card detect input every 250 ms through
// board_i2c (V2 boards with R60 on SD_CD only, design D3).
#ifndef SD_CARD_DETECT
#define SD_CARD_DETECT 0
#endif

// Test-only build setting (design D2b): the writer task sleeps this many
// milliseconds before the first card write after each whole minute of
// recording (0: off).
#ifndef SD_LOG_STALL_MS
#define SD_LOG_STALL_MS 0
#endif

namespace sd_log
{

/**
 * @brief Creates the message buffer, the staging block and the writer task,
 * once, for boot mode @p mode (event 128). Called by every boot path after
 * the board bring-up; offers made before it are ignored (no file is open).
 */
void start(drive_mode::Mode mode);

// --- the robot link task's side (only that task calls these) ----------------

/**
 * @brief A frame the link sent (command frame or calibration set), the same
 * bytes passed to the UART, at @p nowMs.
 */
void offerSent(const uint8_t *frame, int length, uint32_t nowMs);

/**
 * @brief A frame the decoder accepted (Decoder::frameBytes()), with the
 * poll's time.
 */
void offerReceived(const uint8_t *frame, int length, uint32_t nowMs);

/**
 * @brief The decoder's accepted and rejected counts, at every poll.
 */
void offerCounts(uint32_t accepted, uint32_t rejected, uint32_t nowMs);

// --- the screen's side -------------------------------------------------------

/**
 * @brief The log's state, session number, file size and drops since the
 * file started (NoCard before start()).
 */
session_log::View view();

// --- the restarts' side ---------------------------------------------------------

/**
 * @brief Before a deliberate restart (leaving setup mode, BOOT held through
 * the logo): the writer task takes what is queued, ends the open file in
 * order (log end, sync, close, unmount) and stops. Waits at most
 * STOP_TIMEOUT_MS, so a stalled card cannot hold the restart; returns at
 * once before start(). Not for the link task.
 */
void stop();

} // namespace sd_log

#endif // BRIDGE_SD_LOG_H
