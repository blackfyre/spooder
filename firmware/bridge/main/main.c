// SPDX-License-Identifier: Apache-2.0
// Copyright 2019 Ricardo Quesada
// http://retro.moe/unijoysticle2

#include "sdkconfig.h"

#include <stdlib.h>

// Spooder: the bridge's two boot paths (setup_mode.cpp, wifi_drive.cpp).
#include "setup_mode.h"
#include "wifi_drive.h"

#if CONFIG_AUTOSTART_ARDUINO
#error "app_main chooses the boot path: CONFIG_AUTOSTART_ARDUINO must be off"
#endif

void app_main(void)
{
  // The boot mode is decided once, before WiFi starts; the bridge leaves it
  // only by restarting. With no default case, a new boot mode fails the build
  // (-Wswitch) until it has a path here; a value no case names (memory
  // corruption) aborts, so the bridge restarts instead of guessing a path.
  enum bridge_boot_mode boot = bridge_boot_mode_select(setup_mode_requested());
  switch (boot)
  {
  case BRIDGE_BOOT_SETUP:
    setup_mode_start();
    return;
  case BRIDGE_BOOT_WIFI:
    wifi_drive_start();
    return;
  }
  abort();
}
