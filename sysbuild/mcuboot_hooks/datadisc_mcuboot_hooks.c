/*
 * Copyright (c) 2026 Griffin Adams
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * MCUboot image hooks for DataDisc.
 *
 * MCUboot's USB updater (CONFIG_BOOT_USB_DFU_WAIT) writes the received file
 * straight into the app slot (slot 0): Zephyr's flash_img helper writes to
 * slot 1 only when the running program is in slot 0, and inside MCUboot it is
 * not. MCUboot then checks only the signature of what is in slot 0, and the
 * network core update file (signed_by_mcuboot_and_b0_ipc_radio.bin) is signed
 * with the same key, so it would be started as the app and the app core would
 * crash. MCUboot's own load address check (CONFIG_MCUBOOT_CHECK_HEADER_LOAD_ADDRESS)
 * only looks at slot 1.
 *
 * The check below refuses any image in either slot whose header load address
 * is not the start of the app slot. With CONFIG_BOOT_USB_DFU_NO_APPLICATION,
 * MCUboot then stays in the USB updater until a correct app is sent.
 *
 * All the other hooks keep MCUboot's normal behaviour.
 */

#include <zephyr/devicetree.h>
#include <zephyr/storage/flash_map.h>

#include "bootutil/image.h"
#include "bootutil/bootutil.h"
#include "bootutil/bootutil_log.h"
#include "bootutil/boot_hooks.h"
#include "bootutil/fault_injection_hardening.h"
#include "flash_map_backend/flash_map_backend.h"

BOOT_LOG_MODULE_DECLARE(mcuboot);

/* The app slot's address. The nRF5340 app core flash starts at 0x0, so the
 * partition offset is also the address the app is built for.
 */
#define APP_SLOT_ADDRESS DT_REG_ADDR(DT_NODELABEL(slot0_partition))

fih_ret boot_image_check_hook(int img_index, int slot)
{
	const struct flash_area *fa;
	struct image_header hdr;
	int rc;

	rc = flash_area_open(flash_area_id_from_multi_image_slot(img_index, slot), &fa);
	if (rc != 0) {
		FIH_RET(FIH_BOOT_HOOK_REGULAR);
	}

	rc = flash_area_read(fa, 0, &hdr, sizeof(hdr));
	flash_area_close(fa);

	/* Leave empty slots and unreadable headers to MCUboot */
	if (rc != 0 || hdr.ih_magic != IMAGE_MAGIC) {
		FIH_RET(FIH_BOOT_HOOK_REGULAR);
	}

	if (hdr.ih_load_addr != APP_SLOT_ADDRESS) {
		BOOT_LOG_ERR("Image in slot %d is built for 0x%x, not the app slot (0x%x): "
			     "not starting it",
			     slot, hdr.ih_load_addr, APP_SLOT_ADDRESS);
		FIH_RET(FIH_FAILURE);
	}

	FIH_RET(FIH_BOOT_HOOK_REGULAR);
}

int boot_read_image_header_hook(int img_index, int slot, struct image_header *img_head)
{
	return BOOT_HOOK_REGULAR;
}

int boot_perform_update_hook(int img_index, struct image_header *img_head,
			     const struct flash_area *area)
{
	return BOOT_HOOK_REGULAR;
}

int boot_read_swap_state_primary_slot_hook(int image_index, struct boot_swap_state *state)
{
	return BOOT_HOOK_REGULAR;
}

int boot_copy_region_post_hook(int img_index, const struct flash_area *area, size_t size)
{
	return 0;
}

int boot_serial_uploaded_hook(int img_index, const struct flash_area *area, size_t size)
{
	return 0;
}

int boot_img_install_stat_hook(int image_index, int slot, int *img_install_stat)
{
	return BOOT_HOOK_REGULAR;
}

int boot_reset_request_hook(bool force)
{
	return 0;
}
