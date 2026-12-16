/*
 * Copyright (c) 2026 Griffin Adams
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef DATADISC_LOG_DOWNLOAD_H_
#define DATADISC_LOG_DOWNLOAD_H_

#include <stdbool.h>

/*
 * Log download over Bluetooth (mcumgr file system group, read-only).
 *
 * main() calls log_download_set_busy(true) before the firmware starts
 * changing the log files (a log starts, or the storage is erased), and
 * log_download_set_busy(false) once they are closed again. While busy,
 * Bluetooth file requests, firmware updates and resets get rc 10 (busy).
 */
void log_download_init(void);
void log_download_set_busy(bool busy);

#endif /* DATADISC_LOG_DOWNLOAD_H_ */
