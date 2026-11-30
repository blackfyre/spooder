#include "drive_mode.h"

namespace drive_mode
{

Mode select(bool setupRequested)
{
  return setupRequested ? Mode::Setup : Mode::Wifi;
}

} // namespace drive_mode
