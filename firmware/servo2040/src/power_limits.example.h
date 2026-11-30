// Power-protection limits: starting point for a regulated 6.0 V servo supply.
//
// Copy to power_limits.h (next to this file) and adjust for the servos and
// supply actually fitted, or point SPOODER_POWER_LIMITS at your own file.
// The firmware does not build without a limits file.
//
// Board limits: screw terminals 10 A continuous; the current sense reads up
// to about 15.9 A; the voltage sense reads up to about 11.8 V.
#pragma once

#define SPOODER_TRIP_CURRENT_A 9.0f       // above this for the persistence time: output off
#define SPOODER_TRIP_PERSIST_MS 60u       // rides out the surge of all servos starting; at most 200 ms
#define SPOODER_CEILING_CURRENT_A 13.0f   // instant: output off; above the trip current, at most 15 A
#define SPOODER_SUSTAINED_CURRENT_A 6.0f  // average over the window: Sleep
#define SPOODER_SUSTAINED_WINDOW_MS 2000u // multiple of 50 ms, at most 10 s
#define SPOODER_MIN_V 5.2f                // below this for the debounce time: Sleep
#define SPOODER_UNDERVOLT_DEBOUNCE_MS 200u
#define SPOODER_BROWNOUT_V 4.8f // instant: output off
#define SPOODER_MAX_V 6.8f      // instant: output off; keep within the servos' rating

// Battery (pack) protection, judged only when the divider below is configured:
// the robot warns, then sits down and switches servo output off, on the pack's
// 1 s average under load. Defined in every build (the virtual robot simulates
// a pack with them); per cell, shutdown < warning < restore, 3.0 to 4.2 V.
#define SPOODER_BATTERY_CELLS 2               // 1 to 4, and 4.2 V per cell within the divider's full scale
#define SPOODER_BATTERY_WARN_CELL_V 3.60f     // 1 s average below this for the debounce: warning
#define SPOODER_BATTERY_SHUTDOWN_CELL_V 3.50f // likewise: low-battery fault, Sleep
#define SPOODER_BATTERY_RESTORE_CELL_V 3.80f  // the warning ends and the fault may clear only at or above this
#define SPOODER_BATTERY_DEBOUNCE_MS 5000u     // 1 s to 30 s

// Battery (pack) voltage, optional: define both or neither. Without them the
// battery is not measured, telemetry reports it unavailable and battery
// protection is off. v1 hardware has no divider.
//
// The divider: 107 kOhm (top, 0.1 %) from the pack to J6 pin 8 (A2, GPIO28),
// 33.2 kOhm (bottom, 0.1 %) and 100 nF from pin 8 to J6 pin 16 (GND). Ratio
// 33.2 / (107 + 33.2) = 0.2368, full scale about 13.9 V at 3.3 V. The pin must
// be 28 (GPIO26/27 are I2C1, GPIO29 is the mux output); if a multimeter at the
// pack disagrees by more than 2 %, set the measured ratio here.
// #define SPOODER_BATTERY_ADC_PIN 28
// #define SPOODER_BATTERY_DIVIDER_RATIO 0.2368f
