#ifndef POWER_MONITOR_H
#define POWER_MONITOR_H

// Servo supply current and voltage via the Servo 2040's analog multiplexer,
// and the battery voltage on A2 when the build configures its divider.
#include "protection/protection.h"

namespace power_monitor
{

struct Readings
{
  protection::Reading supply;
  protection::BatteryReading battery; // absent without a configured divider
};

void setup();

/**
 * @brief Averages several samples of the supply current (A) and voltage (V),
 * then of the battery voltage (V) when it is measured. Core 0 only: each read
 * selects its own ADC channel. Takes roughly 0.1 ms.
 */
Readings read();

} // namespace power_monitor

#endif // POWER_MONITOR_H
