#
# Copyright (c) 2020-2022 Griffin Adams
#
# SPDX-License-Identifier: Apache-2.0
#

cmake_minimum_required(VERSION 3.20.4)

set(ZEPHYR_EXTRA_MODULES ${CMAKE_CURRENT_LIST_DIR}/drivers/kx134 ${CMAKE_CURRENT_LIST_DIR}/drivers/bm1422)
set(CONF_FILE ${CMAKE_CURRENT_LIST_DIR}/prj.conf)
list(APPEND CONF_FILE ${CMAKE_CURRENT_LIST_DIR}/kx134.conf)
list(APPEND CONF_FILE ${CMAKE_CURRENT_LIST_DIR}/bm1422.conf)
#set(DTC_OVERLAY_FILE ${CMAKE_CURRENT_LIST_DIR}/boards/datadisc_nrf5340_cpuapp.overlay)

# Firmware signing key: an ECDSA P-256 private key in PEM format. MCUboot
# only installs app and network core updates signed with it, and the network
# core bootloader (b0n) checks network core images with it too. It must never
# be committed: keys/ is git-ignored. See "Firmware signing key" in README.md.
if(DEFINED ENV{DATADISC_SIGNING_KEY})
  set(DATADISC_SIGNING_KEY $ENV{DATADISC_SIGNING_KEY})
elseif(NOT DEFINED DATADISC_SIGNING_KEY)
  set(DATADISC_SIGNING_KEY ${CMAKE_CURRENT_LIST_DIR}/keys/datadisc-signing.pem)
endif()

if(EXISTS ${DATADISC_SIGNING_KEY})
  message(STATUS "DataDisc signing key: ${DATADISC_SIGNING_KEY}")
  # Kconfig options for the bootloader child images. The SDK copies each
  # <image>_CONFIG_* value into a quoted CMake string, so string values need
  # escaped quotes.
  set(mcuboot_CONFIG_BOOT_SIGNATURE_TYPE_ECDSA_P256 y)
  set(mcuboot_CONFIG_BOOT_SIGNATURE_KEY_FILE "\\\"${DATADISC_SIGNING_KEY}\\\"")
  set(hci_rpmsg_CONFIG_SB_SIGNING_KEY_FILE "\\\"${DATADISC_SIGNING_KEY}\\\"")
else()
  message(WARNING "
    No DataDisc signing key found at ${DATADISC_SIGNING_KEY}.
    Using the SDK's public default MCUboot key and a per-build network core
    key: fine for development, but not for devices you hand out.
    See \"Firmware signing key\" in README.md.
")
endif()

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(datadisc)

# Point to DataDisc root directory.
set(DATADISC_DIR ${CMAKE_CURRENT_LIST_DIR} CACHE PATH "DataDisc root directory")

FILE(GLOB app_sources src/*.c)
target_sources(app PRIVATE ${app_sources})

zephyr_library_include_directories(include)