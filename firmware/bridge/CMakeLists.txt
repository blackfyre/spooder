# ESP-IDF project for the bridge. Extra components: the Arduino core
# (external/arduino-esp32, a component of its own) and LovyanGFX. The build has
# no Bluetooth (sdkconfig.defaults).
cmake_minimum_required(VERSION 3.16)

set(SPOODER_ROOT ${CMAKE_CURRENT_LIST_DIR}/../..)

set(EXTRA_COMPONENT_DIRS
  ${SPOODER_ROOT}/external/arduino-esp32
  ${SPOODER_ROOT}/external/LovyanGFX
)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)

project(spooder_bridge)
