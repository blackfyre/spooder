# ESP-IDF project for the bridge. Components: the Arduino core from the pinned
# Bluepad32 template (its components/arduino only: ESP-IDF builds every
# component it finds, so Bluepad32 and BTstack stay off the path) and
# LovyanGFX. The build has no Bluetooth (sdkconfig.defaults).
cmake_minimum_required(VERSION 3.16)

set(SPOODER_ROOT ${CMAKE_CURRENT_LIST_DIR}/../..)
set(BP32_TEMPLATE ${SPOODER_ROOT}/external/bluepad32-template)

set(EXTRA_COMPONENT_DIRS
  ${BP32_TEMPLATE}/components/arduino
  ${SPOODER_ROOT}/external/LovyanGFX
)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)

project(spooder_bridge)
