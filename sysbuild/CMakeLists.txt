#
# Copyright (c) 2022-2026 Griffin Adams
#
# SPDX-License-Identifier: Apache-2.0
#
# Sysbuild entry point for DataDisc: picks the firmware signing key, then
# builds the images the usual way (see the template in
# zephyr/share/sysbuild/template/CMakeLists.txt).

cmake_minimum_required(VERSION 3.20.0)

# Firmware signing key: an ECDSA P-256 private key in PEM format. MCUboot
# only installs app and network core updates signed with it, and the network
# core bootloader (b0n) checks network core images with it too. It must never
# be committed: keys/ is git-ignored. See "Firmware signing key" in README.md.
#
# Order: the DATADISC_SIGNING_KEY environment variable, then
# -DDATADISC_SIGNING_KEY=<file>, then keys/datadisc-signing.pem.
get_filename_component(DATADISC_APP_DIR ${CMAKE_CURRENT_LIST_DIR}/.. ABSOLUTE)

if(DEFINED ENV{DATADISC_SIGNING_KEY})
  set(DATADISC_SIGNING_KEY $ENV{DATADISC_SIGNING_KEY})
elseif(NOT DEFINED DATADISC_SIGNING_KEY)
  set(DATADISC_SIGNING_KEY ${DATADISC_APP_DIR}/keys/datadisc-signing.pem)
endif()
get_filename_component(DATADISC_SIGNING_KEY ${DATADISC_SIGNING_KEY} ABSOLUTE
                       BASE_DIR ${DATADISC_APP_DIR})

if(EXISTS ${DATADISC_SIGNING_KEY})
  message(STATUS "DataDisc signing key: ${DATADISC_SIGNING_KEY}")
  # Sysbuild Kconfig values, given the same way as -DSB_CONFIG_...=\"...\"
  # on the command line. String values need the quotes.
  set(SB_CONFIG_BOOT_SIGNATURE_KEY_FILE "\"${DATADISC_SIGNING_KEY}\""
      CACHE STRING "MCUboot signing key (from DATADISC_SIGNING_KEY)" FORCE)
  set(SB_CONFIG_SECURE_BOOT_SIGNING_KEY_FILE "\"${DATADISC_SIGNING_KEY}\""
      CACHE STRING "Network core bootloader signing key (from DATADISC_SIGNING_KEY)" FORCE)
else()
  message(WARNING "
    No DataDisc signing key found at ${DATADISC_SIGNING_KEY}.
    Using the SDK's public default MCUboot key and a per-build network core
    key: fine for development, but not for devices you hand out.
    See \"Firmware signing key\" in README.md.
")
  # A key used by an earlier configure of this build directory must not stick
  unset(CLI_SB_CONFIG_BOOT_SIGNATURE_KEY_FILE CACHE)
  unset(CLI_SB_CONFIG_SECURE_BOOT_SIGNING_KEY_FILE CACHE)
endif()

# MCUboot image hooks (sysbuild/mcuboot_hooks): refuse to start a network core
# image that was sent to the app slot. Only the MCUboot build gets them.
set(mcuboot_EXTRA_ZEPHYR_MODULES ${CMAKE_CURRENT_LIST_DIR}/mcuboot_hooks
    CACHE INTERNAL "DataDisc MCUboot hooks")

find_package(Sysbuild REQUIRED HINTS $ENV{ZEPHYR_BASE})

project(sysbuild LANGUAGES)
