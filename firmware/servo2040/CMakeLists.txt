cmake_minimum_required(VERSION 3.13)

# Pinned SDKs live in external/ (git submodules); mise sets PICO_SDK_PATH,
# PIMORONI_PICO_PATH and PICO_BOARD=pimoroni_servo2040.
include(pico_sdk_import.cmake)
include(pimoroni_pico_import.cmake)

project(spooder C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

include(libraries/servo2040/servo2040)
include(drivers/analog/analog)
include(drivers/analogmux/analogmux)

# Hardware-free code shared with the host tests (core/).
set(SPOODER_CORE ${CMAKE_CURRENT_LIST_DIR}/../../core)
add_library(spooder_core STATIC
  ${SPOODER_CORE}/movement/body.cpp
  ${SPOODER_CORE}/movement/calibration_defaults.cpp
  ${SPOODER_CORE}/movement/gait.cpp
  ${SPOODER_CORE}/movement/gesture.cpp
  ${SPOODER_CORE}/movement/joint_calibration.cpp
  ${SPOODER_CORE}/movement/kinematics.cpp
  ${SPOODER_CORE}/protocol/link_receiver.cpp
  ${SPOODER_CORE}/protocol/protocol.cpp
  ${SPOODER_CORE}/protection/battery_guard.cpp
  ${SPOODER_CORE}/protection/protection.cpp
  ${SPOODER_CORE}/protection/resume_gate.cpp
  ${SPOODER_CORE}/protection/supervisor.cpp
  ${SPOODER_CORE}/robot/bench_model.cpp
  ${SPOODER_CORE}/robot/bench_sim.cpp
  ${SPOODER_CORE}/robot/robot_tick.cpp
  ${SPOODER_CORE}/identity/build_identity.cpp
  ${SPOODER_CORE}/status/led_pattern.cpp
)
target_include_directories(spooder_core PUBLIC ${SPOODER_CORE})
target_compile_options(spooder_core PRIVATE -Wall -Wextra -Werror)

# Servo profile: the servo model fitted, which sets the joint speed budget
# (core/movement/servo_profile.h lists the known names).
set(SPOODER_SERVO_PROFILE "MG996R" CACHE STRING "Servo model fitted (see core/movement/servo_profile.h)")
target_compile_definitions(spooder_core PUBLIC SPOODER_SERVO_PROFILE="${SPOODER_SERVO_PROFILE}")

# Power-protection limits: required, chosen for the servos and supply fitted.
set(SPOODER_POWER_LIMITS "${CMAKE_CURRENT_LIST_DIR}/src/power_limits.h" CACHE FILEPATH
    "Header defining the SPOODER_* power limits (see src/power_limits.example.h)")
if(NOT EXISTS "${SPOODER_POWER_LIMITS}")
  message(FATAL_ERROR
    "No power limits file at ${SPOODER_POWER_LIMITS}.\n"
    "Copy src/power_limits.example.h to src/power_limits.h and set the limits for your "
    "servos and supply, or pass -DSPOODER_POWER_LIMITS=<file> / set SPOODER_POWER_LIMITS.")
endif()

# Command source: the gamepad bridge and USB links (default), or the USB serial
# console keys for bring-up and as a rollback.
option(SPOODER_SERIAL_COMMANDS "Take commands from the USB serial console keys instead of the links" OFF)

# Build identity: `git describe` of the checkout, regenerated on every build
# (cmake/build_identity.cmake) but rewritten only when it changes, so an
# unchanged checkout compiles nothing and a new commit or a dirty tree
# compiles only this source. Not in spooder_core: the host tests share that.
set(SPOODER_ROOT ${CMAKE_CURRENT_LIST_DIR}/../..)
set(SPOODER_BUILD_IDENTITY_SOURCE ${CMAKE_CURRENT_BINARY_DIR}/build_identity_id.cpp)
add_custom_target(spooder_build_identity
  COMMAND ${CMAKE_COMMAND} -DREPO_ROOT=${SPOODER_ROOT} -DOUTPUT=${SPOODER_BUILD_IDENTITY_SOURCE}
          -P ${SPOODER_ROOT}/cmake/build_identity.cmake
  BYPRODUCTS ${SPOODER_BUILD_IDENTITY_SOURCE}
  COMMENT "Build identity"
  VERBATIM)

add_executable(spooder
  src/main.cpp
  ${SPOODER_BUILD_IDENTITY_SOURCE}
  src/power_monitor.cpp
  src/servo_output.cpp
  src/status_leds.cpp
)
if(SPOODER_SERIAL_COMMANDS)
  target_sources(spooder PRIVATE src/serial_commands.cpp)
  target_compile_definitions(spooder PRIVATE SPOODER_SERIAL_COMMANDS)
else()
  # The bridge link on UART1, and the same frames over USB alongside the
  # debug text. The USB transmit buffer must hold a whole calibration report.
  target_sources(spooder PRIVATE src/link.cpp src/usb_link.cpp)
  target_compile_definitions(spooder PRIVATE CFG_TUD_CDC_TX_BUFSIZE=256)
endif()

add_dependencies(spooder spooder_build_identity)

target_compile_options(spooder PRIVATE -Wall)
# -Wextra and -Werror only for our sources: the SDK's interface libraries
# compile into this target too, and their warnings must not fail the build.
get_target_property(SPOODER_SOURCES spooder SOURCES)
set_source_files_properties(${SPOODER_SOURCES} PROPERTIES COMPILE_OPTIONS "-Wextra;-Werror")
target_compile_definitions(spooder PRIVATE
  SPOODER_POWER_LIMITS_HEADER="${SPOODER_POWER_LIMITS}"
  # A connected host that is not reading must not stall the control loop:
  # drop debug output after 1 ms instead of the default 500 ms wait.
  PICO_STDIO_USB_STDOUT_TIMEOUT_US=1000
)
target_link_libraries(spooder
  pico_stdlib
  hardware_uart
  servo2040
  analogmux
  analog
  spooder_core
)

# USB console only: the default UART pins (GPIO0/1) are servo outputs 1 and 2.
pico_enable_stdio_usb(spooder 1)
pico_enable_stdio_uart(spooder 0)

pico_add_extra_outputs(spooder)
