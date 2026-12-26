# Beam ESP32 (ESP32-WROOM-32E-N4): A2DP sink + AVRCP -> I2S master to the RP2350, setup web page,
# OTA for itself and relay for the RP2350 / Luckfox. ESP-IDF >= 5.2.
#   . $IDF_PATH/export.sh && idf.py set-target esp32 && idf.py build
cmake_minimum_required(VERSION 3.16)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(beam_esp32)
