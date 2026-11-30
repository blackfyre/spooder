#ifndef CONFIG_H
#define CONFIG_H

// Build-time configuration for the Servo 2040 firmware.
#include "protection/battery_guard.h"
#include "protection/protection.h"

// Power limits must be chosen for the servos and supply fitted
// (see power_limits.example.h). CMake passes the chosen file in.
#ifdef SPOODER_POWER_LIMITS_HEADER
#include SPOODER_POWER_LIMITS_HEADER
#endif

#if !defined(SPOODER_TRIP_CURRENT_A) || !defined(SPOODER_TRIP_PERSIST_MS) || !defined(SPOODER_CEILING_CURRENT_A) ||    \
    !defined(SPOODER_SUSTAINED_CURRENT_A) || !defined(SPOODER_SUSTAINED_WINDOW_MS) || !defined(SPOODER_MIN_V) ||       \
    !defined(SPOODER_UNDERVOLT_DEBOUNCE_MS) || !defined(SPOODER_BROWNOUT_V) || !defined(SPOODER_MAX_V)
#error "configure power limits for your servos and supply: copy src/power_limits.example.h to src/power_limits.h"
#endif

// The battery divider is optional: both macros or neither (see
// power_limits.example.h). Without them the battery is not measured.
#if defined(SPOODER_BATTERY_ADC_PIN) != defined(SPOODER_BATTERY_DIVIDER_RATIO)
#error "configure the battery divider with both SPOODER_BATTERY_ADC_PIN and SPOODER_BATTERY_DIVIDER_RATIO, or neither"
#endif

// The battery limits (see power_limits.example.h): all five, defined in every
// limits file. A build with the divider needs them; the virtual robot, which
// simulates a pack, uses them in any case.
#if defined(SPOODER_BATTERY_CELLS) && defined(SPOODER_BATTERY_WARN_CELL_V) &&                                          \
    defined(SPOODER_BATTERY_SHUTDOWN_CELL_V) && defined(SPOODER_BATTERY_RESTORE_CELL_V) &&                             \
    defined(SPOODER_BATTERY_DEBOUNCE_MS)
#define SPOODER_HAS_BATTERY_LIMITS 1
#elif defined(SPOODER_BATTERY_CELLS) || defined(SPOODER_BATTERY_WARN_CELL_V) ||                                        \
    defined(SPOODER_BATTERY_SHUTDOWN_CELL_V) || defined(SPOODER_BATTERY_RESTORE_CELL_V) ||                             \
    defined(SPOODER_BATTERY_DEBOUNCE_MS) || defined(SPOODER_BATTERY_ADC_PIN)
#error                                                                                                                 \
    "configure the battery limits: SPOODER_BATTERY_CELLS, SPOODER_BATTERY_WARN_CELL_V, SPOODER_BATTERY_SHUTDOWN_CELL_V, SPOODER_BATTERY_RESTORE_CELL_V and SPOODER_BATTERY_DEBOUNCE_MS (see power_limits.example.h)"
#endif

namespace config
{

// One limit per line, in protection::Limits order: kept out of clang-format.
// clang-format off
constexpr protection::Limits POWER_LIMITS = {
    SPOODER_TRIP_CURRENT_A,
    SPOODER_TRIP_PERSIST_MS,
    SPOODER_CEILING_CURRENT_A,
    SPOODER_SUSTAINED_CURRENT_A,
    SPOODER_SUSTAINED_WINDOW_MS,
    SPOODER_MIN_V,
    SPOODER_UNDERVOLT_DEBOUNCE_MS,
    SPOODER_BROWNOUT_V,
    SPOODER_MAX_V,
};
// clang-format on

static_assert(SPOODER_SUSTAINED_CURRENT_A < SPOODER_TRIP_CURRENT_A, "sustained limit must be below the trip current");
static_assert(SPOODER_TRIP_CURRENT_A < SPOODER_CEILING_CURRENT_A, "trip current must be below the ceiling current");
static_assert(SPOODER_CEILING_CURRENT_A <= 15.0f, "ceiling current beyond the measurable range");
static_assert(SPOODER_TRIP_PERSIST_MS <= 200u, "trip persistence must be at most 200 ms");
static_assert(SPOODER_BROWNOUT_V < SPOODER_MIN_V && SPOODER_MIN_V < SPOODER_MAX_V, "voltage limits out of order");
static_assert(SPOODER_MAX_V <= 11.0f, "the board supports servo supplies up to 11 V");
static_assert(SPOODER_SUSTAINED_WINDOW_MS % protection::BUCKET_MS == 0 &&
                  SPOODER_SUSTAINED_WINDOW_MS / protection::BUCKET_MS <= (unsigned)protection::MAX_BUCKETS,
              "sustained window must be a multiple of 50 ms, at most 10 s");

#ifdef SPOODER_BATTERY_ADC_PIN
// The battery divider's output on J6 pin 8 (A2, GPIO28, ADC channel 2).
constexpr unsigned BATTERY_ADC_PIN = SPOODER_BATTERY_ADC_PIN;
// bottom / (top + bottom): the share of the pack voltage that reaches A2.
constexpr float BATTERY_DIVIDER_RATIO = SPOODER_BATTERY_DIVIDER_RATIO;
// Checked on the macro itself, so a non-integer pin cannot truncate to 28.
static_assert((SPOODER_BATTERY_ADC_PIN) == 28,
              "the battery divider must be on GPIO28 (A2): GPIO26/27 are I2C1 and GPIO29 is the "
              "analogue mux output");
static_assert(BATTERY_DIVIDER_RATIO > 0.0f && BATTERY_DIVIDER_RATIO < 1.0f,
              "the battery divider ratio (bottom / (top + bottom)) must be between 0 and 1");
#endif

#ifdef SPOODER_HAS_BATTERY_LIMITS
// The battery limits as written, whether or not the divider measures the pack.
// clang-format off
constexpr protection::BatteryLimits BATTERY_PACK_LIMITS = {
    true,
    SPOODER_BATTERY_CELLS,
    SPOODER_BATTERY_WARN_CELL_V,
    SPOODER_BATTERY_SHUTDOWN_CELL_V,
    SPOODER_BATTERY_RESTORE_CELL_V,
    SPOODER_BATTERY_DEBOUNCE_MS,
};
// clang-format on
// A fully charged LiPo cell.
constexpr float LIPO_FULL_CELL_V = 4.2f;
static_assert((SPOODER_BATTERY_CELLS) >= 1 && (SPOODER_BATTERY_CELLS) <= 4, "the battery must have 1 to 4 cells");
static_assert(SPOODER_BATTERY_SHUTDOWN_CELL_V >= 3.0f, "the battery shutdown voltage must be at least 3.0 V per cell");
static_assert(SPOODER_BATTERY_SHUTDOWN_CELL_V < SPOODER_BATTERY_WARN_CELL_V &&
                  SPOODER_BATTERY_WARN_CELL_V < SPOODER_BATTERY_RESTORE_CELL_V,
              "battery limits out of order: shutdown < warning < restore (per cell)");
static_assert(SPOODER_BATTERY_RESTORE_CELL_V <= LIPO_FULL_CELL_V,
              "the battery restore voltage must be at most 4.2 V per cell");
static_assert(SPOODER_BATTERY_DEBOUNCE_MS >= 1000u && SPOODER_BATTERY_DEBOUNCE_MS <= 30000u,
              "the battery debounce must be 1 s to 30 s");
#endif

#ifdef SPOODER_BATTERY_ADC_PIN
// The RP2040 ADC's reference: the divider's full scale is this over its ratio.
constexpr float ADC_REFERENCE_V = 3.3f;
static_assert((float)(SPOODER_BATTERY_CELLS)*LIPO_FULL_CELL_V <= ADC_REFERENCE_V / BATTERY_DIVIDER_RATIO,
              "a fully charged battery (4.2 V per cell) exceeds the battery divider's full scale");
// Battery protection judges the measured pack.
constexpr protection::BatteryLimits BATTERY_LIMITS = BATTERY_PACK_LIMITS;
#else
// No divider: no measurement, battery protection off.
constexpr protection::BatteryLimits BATTERY_LIMITS = protection::NO_BATTERY_LIMITS;
#endif

} // namespace config

#endif // CONFIG_H
