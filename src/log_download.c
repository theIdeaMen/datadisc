/*
 * Copyright (c) 2026 Griffin Adams
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Log download over Bluetooth: rules for the mcumgr file system group, and
 * no firmware updates or resets over Bluetooth while logging.
 *
 * mcumgr's fs_mgmt group (CONFIG_MCUMGR_GRP_FS) serves files over the SMP
 * Bluetooth service, which already needs an authenticated, bonded link
 * (CONFIG_MCUMGR_TRANSPORT_BT_PERM_RW_AUTHEN). Two mcumgr hooks limit it:
 *
 * - Every file system request (MGMT_EVT_OP_CMD_RECV):
 *   - writes (upload, close) get rc 11 (access denied): Bluetooth can't
 *     change the file system;
 *   - while a log is being written or the storage is being erased, requests
 *     get rc 10 (busy).
 * - The start of each file access (MGMT_EVT_OP_FS_MGMT_FILE_ACCESS): only
 *   the two log files, <mount point>/latest.ddl and <mount point>/oldest.ddl,
 *   can be read. Anything else gets rc 11.
 *
 * fs_mgmt keeps the file it is serving open between requests and closes it
 * CONFIG_MCUMGR_GRP_FS_FILE_AUTOMATIC_IDLE_CLOSE_TIME after the last one. If
 * a log starts in the middle of a download, that handle points at a file the
 * log writer then renames, deletes and overwrites. So after the busy period,
 * requests keep getting rc 10 until that handle is certainly closed. A
 * download cut short by a log must start again at offset 0.
 *
 * The same request hook also refuses firmware updates while the log files
 * are busy (a log running, the writer finishing it, or an erase): image
 * uploads (every chunk), image state writes (test, confirm), image erases and
 * OS resets get rc 10. Their flash erases and writes would compete with the
 * log writer and the sensor threads, and a reset would cut the log short.
 * Image list, echo and the other reads still answer. Logging always wins: a
 * log starts even mid-upload, and the next chunk gets rc 10. img_mgmt's
 * upload state is left alone, so a client can carry on at the offset it
 * stopped at, and a client starting again at offset 0 restarts the upload.
 */

#include <string.h>
#include <strings.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/mgmt/mcumgr/mgmt/callbacks.h>
#include <zephyr/mgmt/mcumgr/mgmt/mgmt_defines.h>
#include <zephyr/mgmt/mcumgr/grp/fs_mgmt/fs_mgmt_callbacks.h>
#include <zephyr/mgmt/mcumgr/grp/os_mgmt/os_mgmt.h>

#include "log_download.h"

LOG_MODULE_REGISTER(log_download, LOG_LEVEL_INF);

/* fs_mgmt's idle close, plus a margin for its work item to run */
#define FS_HANDLE_CLOSED_MS (CONFIG_MCUMGR_GRP_FS_FILE_AUTOMATIC_IDLE_CLOSE_TIME + 500)

/* Set by main(): the firmware is changing the log files */
static atomic_t files_busy;
/* Counts busy periods. While it differs from settled_busy_count, a busy
 * period started after the last served request, so fs_mgmt may still hold a
 * stale file handle until FS_HANDLE_CLOSED_MS after that request.
 */
static atomic_t busy_count;
static atomic_val_t settled_busy_count; /* SMP thread only */
/* Uptime of the last file system request let through, and whether the
 * request being handled was let through (SMP thread only)
 */
static int64_t last_fs_request_ms;
static bool request_let_through;

void log_download_set_busy(bool busy) {
  if (busy) {
    atomic_inc(&busy_count);
  }
  atomic_set(&files_busy, busy ? 1 : 0);
}

static enum mgmt_cb_return deny(int32_t *rc, int32_t err) {
  *rc = err;
  return MGMT_CB_ERROR_RC;
}

/* Firmware update commands, refused while the log files are busy */
static bool is_update_command(const struct mgmt_evt_op_cmd_arg *cmd) {
  switch (cmd->group) {
  case MGMT_GROUP_ID_IMAGE:
    // Every image write: upload, state (test, confirm) and erase
    return cmd->op == MGMT_OP_WRITE;
  case MGMT_GROUP_ID_OS:
    return cmd->op == MGMT_OP_WRITE && cmd->id == OS_MGMT_ID_RESET;
  default:
    return false;
  }
}

/* Runs in the SMP thread for every request, before and after its handler */
static enum mgmt_cb_return smp_cmd_hook(uint32_t event, enum mgmt_cb_return prev_status,
                                        int32_t *rc, uint16_t *group, bool *abort_more,
                                        void *data, size_t data_size) {
  const struct mgmt_evt_op_cmd_arg *cmd = data;
  int64_t now = k_uptime_get();

  ARG_UNUSED(prev_status);
  ARG_UNUSED(group);
  ARG_UNUSED(abort_more);
  ARG_UNUSED(data_size);

  if (event == MGMT_EVT_OP_CMD_RECV && is_update_command(cmd) && atomic_get(&files_busy)) {
    LOG_WRN("Refused update command %u/%u while logging", cmd->group, cmd->id);
    return deny(rc, MGMT_ERR_EBUSY);
  }

  if (cmd->group != MGMT_GROUP_ID_FS) {
    return MGMT_CB_OK;
  }

  if (event == MGMT_EVT_OP_CMD_DONE) {
    // fs_mgmt restarts its idle-close timer while handling a request.
    // Refused requests don't reach fs_mgmt, so they don't count.
    if (request_let_through) {
      last_fs_request_ms = now;
      request_let_through = false;
    }
    return MGMT_CB_OK;
  }

  request_let_through = false;

  if (cmd->op == MGMT_OP_WRITE) {
    LOG_WRN("Refused file system write (command %u)", cmd->id);
    return deny(rc, MGMT_ERR_EACCESSDENIED);
  }

  // Checked before files_busy: a busy period that starts in between
  // changes busy_count again, so it can't be missed
  atomic_val_t count = atomic_get(&busy_count);

  if (count != settled_busy_count) {
    if (now - last_fs_request_ms < FS_HANDLE_CLOSED_MS) {
      return deny(rc, MGMT_ERR_EBUSY);
    }
    settled_busy_count = count;
  }

  if (atomic_get(&files_busy)) {
    return deny(rc, MGMT_ERR_EBUSY);
  }

  last_fs_request_ms = now;
  request_let_through = true;
  return MGMT_CB_OK;
}

/* "<mount point>/latest.ddl" or "<mount point>/oldest.ddl" (any case) */
static bool is_log_file(const char *path) {
  const char *name = strrchr(path, '/');

  // Mount points ("/NAND:") are a single path element
  if (path[0] != '/' || name == NULL || name == path || strchr(path + 1, '/') != name) {
    return false;
  }
  name++;
  return strcasecmp(name, "latest.ddl") == 0 || strcasecmp(name, "oldest.ddl") == 0;
}

/* Runs when fs_mgmt starts on a file (not for each download chunk) */
static enum mgmt_cb_return fs_access_hook(uint32_t event, enum mgmt_cb_return prev_status,
                                          int32_t *rc, uint16_t *group, bool *abort_more,
                                          void *data, size_t data_size) {
  const struct fs_mgmt_file_access *access = data;

  ARG_UNUSED(event);
  ARG_UNUSED(prev_status);
  ARG_UNUSED(group);
  ARG_UNUSED(abort_more);
  ARG_UNUSED(data_size);

  if (access->access == FS_MGMT_FILE_ACCESS_WRITE) {
    return deny(rc, MGMT_ERR_EACCESSDENIED);
  }

  if (!is_log_file(access->filename)) {
    LOG_WRN("Refused Bluetooth access to %s", access->filename);
    return deny(rc, MGMT_ERR_EACCESSDENIED);
  }

  return MGMT_CB_OK;
}

static struct mgmt_callback smp_cmd_cb = {
  .callback = smp_cmd_hook,
  .event_id = MGMT_EVT_OP_CMD_RECV | MGMT_EVT_OP_CMD_DONE,
};

static struct mgmt_callback fs_access_cb = {
  .callback = fs_access_hook,
  .event_id = MGMT_EVT_OP_FS_MGMT_FILE_ACCESS,
};

void log_download_init(void) {
  mgmt_callback_register(&smp_cmd_cb);
  mgmt_callback_register(&fs_access_cb);
}
