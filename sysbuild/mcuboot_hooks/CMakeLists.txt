#
# Copyright (c) 2026 Griffin Adams
#
# SPDX-License-Identifier: Apache-2.0
#
# MCUboot image hooks for DataDisc. sysbuild/CMakeLists.txt adds this folder to
# the MCUboot build only; sysbuild/mcuboot.conf turns the hooks on.

if(CONFIG_MCUBOOT AND CONFIG_BOOT_IMAGE_ACCESS_HOOKS)
  zephyr_library()
  zephyr_library_sources(datadisc_mcuboot_hooks.c)
  zephyr_library_link_libraries(MCUBOOT_BOOTUTIL)
endif()
