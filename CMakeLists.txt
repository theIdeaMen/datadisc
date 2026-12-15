#
# Copyright (c) 2020-2026 Griffin Adams
#
# SPDX-License-Identifier: Apache-2.0
#
# Build with sysbuild (the default for west build in NCS), which also builds
# MCUboot, the network core bootloader and the Bluetooth controller. The
# signing key is chosen in sysbuild/CMakeLists.txt.

cmake_minimum_required(VERSION 3.20.0)

set(ZEPHYR_EXTRA_MODULES ${CMAKE_CURRENT_LIST_DIR}/drivers/kx134 ${CMAKE_CURRENT_LIST_DIR}/drivers/bm1422)
list(APPEND EXTRA_CONF_FILE ${CMAKE_CURRENT_LIST_DIR}/kx134.conf)
list(APPEND EXTRA_CONF_FILE ${CMAKE_CURRENT_LIST_DIR}/bm1422.conf)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(datadisc)

FILE(GLOB app_sources src/*.c)
target_sources(app PRIVATE ${app_sources})
