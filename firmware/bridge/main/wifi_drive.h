#ifndef BRIDGE_WIFI_DRIVE_H
#define BRIDGE_WIFI_DRIVE_H

// The bridge's boot-mode choice and its WiFi drive boot path: a WPA2 access
// point through which one handheld drives the robot with link-protocol
// command frames over UDP, the robot's frames relayed back to it. WiFi drive
// is the only drive mode and starts at every power-up without the setup
// request; like setup mode, it is a boot path of its own, chosen once in
// app_main (core/wifi_drive/drive_mode). The build has no Bluetooth.
//
// Tasks in WiFi drive:
// - robot_link, priority 5, core 1: a command frame every 20 ms, from the
//   handheld controller judged every period; the robot's frames are queued
//   for the relay.
// - udp, priority 2, core 1: reads the handheld's datagrams (at most a
//   window's budget per 20 ms window), stamping each on receipt, and sends
//   the relayed frames.
// - wifi-drive, priority 1, core 1: the screen and the button.
// - WiFi and lwIP: core 0.
#include <stdbool.h>

#ifdef __cplusplus
extern "C"
{
#endif

// The C mirror of drive_mode::Mode (core/wifi_drive/drive_mode.h), for
// app_main: one value per boot mode, equal to it, pinned by static_assert
// in wifi_drive.cpp.
enum bridge_boot_mode
{
  BRIDGE_BOOT_WIFI,
  BRIDGE_BOOT_SETUP,
};

/**
 * @brief Called in app_main before WiFi starts: the boot mode for
 * @p setupRequested (drive_mode::select).
 */
enum bridge_boot_mode bridge_boot_mode_select(bool setupRequested);

/**
 * @brief Starts Arduino, the display, the robot link, the access point, the
 * UDP task and the WiFi drive task. Returns once they run.
 */
void wifi_drive_start(void);

#ifdef __cplusplus
}
#endif

#endif // BRIDGE_WIFI_DRIVE_H
