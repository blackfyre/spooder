#include "power_monitor.h"

#include "config.h"

#include "servo2040.hpp"
#include "analogmux.hpp"
#include "analog.hpp"

using namespace pimoroni;
using namespace servo;

namespace power_monitor
{

constexpr int SAMPLES = 8;

// Both quantities are read through the shared ADC behind the multiplexer.
static AnalogMux mux(servo2040::ADC_ADDR_0, servo2040::ADC_ADDR_1, servo2040::ADC_ADDR_2, PIN_UNUSED,
                     servo2040::SHARED_ADC);
static Analog currentAdc(servo2040::SHARED_ADC, servo2040::CURRENT_GAIN, servo2040::SHUNT_RESISTOR,
                         servo2040::CURRENT_OFFSET);
static Analog voltageAdc(servo2040::SHARED_ADC, servo2040::VOLTAGE_GAIN);

#ifdef SPOODER_BATTERY_ADC_PIN
// The battery divider on A2, read directly (not through the mux), with the
// divider ratio as the gain so a read gives the pack voltage. The constructor
// runs adc_gpio_init: digital input off and no pulls, which would load the
// divider. Every Analog read selects its own channel; read() moves the ADC
// back to channel 3 after the battery, so the next tick's current read starts
// as in a build without the divider.
static Analog batteryAdc(config::BATTERY_ADC_PIN, config::BATTERY_DIVIDER_RATIO);
#endif

void setup()
{
  // Analog constructors initialise the ADC; select a known channel to start.
  mux.select(servo2040::VOLTAGE_SENSE_ADDR);
}

Readings read()
{
  Readings r = {};

  mux.select(servo2040::CURRENT_SENSE_ADDR); // includes a 10 us settle
  for (int i = 0; i < SAMPLES; i++)
    r.supply.currentA += currentAdc.read_current();
  r.supply.currentA /= SAMPLES;

  mux.select(servo2040::VOLTAGE_SENSE_ADDR);
  for (int i = 0; i < SAMPLES; i++)
    r.supply.voltageV += voltageAdc.read_voltage();
  r.supply.voltageV /= SAMPLES;

#ifdef SPOODER_BATTERY_ADC_PIN
  // The mux stays at the voltage address. The first conversion after the
  // channel change is discarded: it absorbs the ADC's own settling.
  (void)batteryAdc.read_raw();
  for (int i = 0; i < SAMPLES; i++)
    r.battery.voltageV += batteryAdc.read_voltage();
  r.battery.voltageV /= SAMPLES;
  r.battery.present = true;
  // Back to channel 3 with one discarded conversion (the mux still at the
  // voltage address), as a build without the divider leaves the ADC: the
  // next tick's first current sample then never follows a channel change.
  (void)voltageAdc.read_raw();
#endif

  return r;
}

} // namespace power_monitor
