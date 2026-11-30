#ifndef DRIVE_MODE_H
#define DRIVE_MODE_H

// The bridge's boot mode: decided once at boot from the setup request, then
// kept until the bridge restarts. WiFi drive is the only drive mode; setup
// mode replaces it when the setup request is carried across the restart.
// Hardware-free: the bridge reads the setup request; host tests drive it
// directly.
#include <stdint.h>

namespace drive_mode
{

// WiFi first, so a zero-initialised value is WiFi drive.
enum class Mode : uint8_t
{
  Wifi,  // every boot without the setup request
  Setup, // the setup request (setup_entry)
};

/**
 * @brief The boot decision: setup mode when @p setupRequested, otherwise
 * WiFi drive.
 */
Mode select(bool setupRequested);

} // namespace drive_mode

#endif // DRIVE_MODE_H
