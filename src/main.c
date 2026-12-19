/*
 * Copyright (c) 2022 Griffin Adams
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <ctype.h>

#include <zephyr/kernel.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <errno.h>
#include <zephyr/version.h>

#include <SEGGER_RTT.h>
#include <zephyr/logging/log.h>
#include <zephyr/logging/log_ctrl.h>
#include <zephyr/sys/util.h>
#include <string.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/shell/shell.h>

#include <ff.h>
#include <zephyr/fs/fs.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/usb/usbd.h>
#include <zephyr/usb/class/usbd_msc.h>
#include <hal/nrf_usbreg.h>
#include <zephyr/dfu/mcuboot.h>

#include <zephyr/drivers/flash.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/drivers/uart.h>

#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/bluetooth/services/bas.h>
#include <zephyr/bluetooth/crypto.h>
#include <zephyr/settings/settings.h>

#include "battery.h"
#include "kx134.h"
#include "bm1422.h"
#include "log_download.h"
#if CONFIG_DATADISC_CH201_LOG
#include "ch201_dev.h"
#endif

LOG_MODULE_REGISTER(main, CONFIG_LOG_DEFAULT_LEVEL);


/***************************************************************
*   Global Variables
*
****************************************************************/
typedef enum {
  IDLE,
  INIT,
  LOG,
  ERASE,
  DUMP,
  SLEEP
} Machine_State;

/*
 * State machine
 *
 * Only the main thread changes datadisc_state (see main()). Other threads
 * read it with get_state() and ask for a change with post_event(). main()
 * handles events one at a time and decides which transitions are allowed,
 * so threads cannot overwrite each other's changes.
 */
static atomic_t datadisc_state = ATOMIC_INIT(INIT);

static inline Machine_State get_state(void) {
  return (Machine_State)atomic_get(&datadisc_state);
}

typedef enum {
  EVT_START_LOG,   /* double tap, or shell "setstate log" */
  EVT_STOP_LOG,    /* idle detected, log time limit, or shell "setstate idle" */
  EVT_LOG_CLOSED,  /* log writer has closed its file */
  EVT_ERASE,       /* shell "setstate erase" */
  EVT_SET_STATE,   /* shell: IDLE, or states with no special handling */
  EVT_USB_POWER,   /* USB power appeared or went away */
} State_Event_Type;

typedef struct {
  uint8_t type;   /* State_Event_Type */
  uint8_t state;  /* Machine_State, for EVT_SET_STATE */
} __attribute__((aligned(4))) state_event_t;

K_MSGQ_DEFINE(state_evt_msgq, sizeof(state_event_t), 16, 4);

static void post_event(State_Event_Type type, Machine_State state) {
  state_event_t evt = { .type = type, .state = state };

  if (k_msgq_put(&state_evt_msgq, &evt, K_NO_WAIT) != 0) {
    LOG_WRN("State event queue full, dropped event %d", type);
  }
}

/* Given by main() to start a log; the log writer waits on it. */
K_SEM_DEFINE(log_start_sem, 0, 1);

/* Given by set_state() so the LED thread updates its pattern at once. */
K_SEM_DEFINE(led_wake_sem, 0, 1);

static const char *const state_strings[] = {
    [IDLE]  = "IDLE",
    [INIT]  = "INIT",
    [LOG]   = "LOG",
    [ERASE] = "ERASE",
    [DUMP]  = "DUMP",
    [SLEEP] = "SLEEP"
};

/* file system things */
#define MAX_PATH_LEN 150

#if CONFIG_FILE_SYSTEM_LITTLEFS
#include <zephyr/fs/littlefs.h>
//FS_LITTLEFS_DECLARE_DEFAULT_CONFIG(storage);
FS_LITTLEFS_DECLARE_CUSTOM_CONFIG(storage, 32, 32, 64, 16);
#endif

static struct fs_mount_t fs_mnt;


/********************************************
 * MSGQ buffers
 ********************************************/
typedef struct {
  uint32_t timestamp;
  float data_x;
  float data_y;
  float data_z;
  uint8_t id;
  uint8_t length;
}__attribute__((aligned(4))) datalog_msgq_item_t;

K_MSGQ_DEFINE(accel_msgq, sizeof(datalog_msgq_item_t), 500, 4);
K_MSGQ_DEFINE(datalog_msgq, sizeof(datalog_msgq_item_t), 5000, 4);

/*
 * Samples dropped during the current log because the queues were full,
 * per sensor. Reset when a log starts, reported when it closes.
 */
enum { SRC_ACCEL_ALPHA, SRC_ACCEL_BETA, SRC_MAGN, SRC_RANGE, SRC_COUNT };
static const char *const src_names[SRC_COUNT] = {"accel alpha", "accel beta", "magn", "range"};
static atomic_t dropped_samples[SRC_COUNT];

/*
 * Queue one sample for logging. Sensor threads must never block, so if the
 * queue is full the new sample is dropped and counted; samples already
 * queued are kept.
 */
static void queue_sample(const datalog_msgq_item_t *item, int source) {
  if (k_msgq_put(&accel_msgq, item, K_NO_WAIT) != 0) {
    atomic_inc(&dropped_samples[source]);
  }
}

struct Comp_Data {
  float prev_magn;
  float now_magn;
  uint64_t prev_time;
  uint64_t now_time;
};


/** A discharge curve specific to the power source. */
// TODO measure DataDisc battery curve
static const struct battery_level_point levels[] = {
#if DT_NODE_HAS_PROP(DT_INST(0, voltage_divider), io_channels)
    /* "Curve" here eyeballed from captured data for the [Adafruit
	 * 3.7v 2000 mAh](https://www.adafruit.com/product/2011) LIPO
	 * under full load that started with a charge of 3.96 V and
	 * dropped about linearly to 3.58 V over 15 hours.  It then
	 * dropped rapidly to 3.10 V over one hour, at which point it
	 * stopped transmitting.
	 *
	 * Based on eyeball comparisons we'll say that 15/16 of life
	 * goes between 3.95 and 3.55 V, and 1/16 goes between 3.55 V
	 * and 3.1 V.
	 */

    {10000, 3950},
    {625, 3550},
    {0, 3100},
#else
    /* Linear from maximum voltage to minimum voltage. */
    {10000, 3600},
    {0, 1700},
#endif
};


/* Thread things */
/* size of stack area used by most threads */
#define STACKSIZE 2048

/* scheduling priority used by each thread */
#define PRIORITY 7

/* delay for each thread to allow inits */
#define TDELAY 100



/***************************************************************
*   Bluetooth Functions
*
****************************************************************/
#define DEVICE_NAME CONFIG_BT_DEVICE_NAME
#define DEVICE_NAME_LEN (sizeof(DEVICE_NAME) - 1)

// Set Advertisement data.
static const struct bt_data ad[] = {
    BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
    BT_DATA_BYTES(BT_DATA_UUID16_ALL,
		      BT_UUID_16_ENCODE(BT_UUID_BAS_VAL)),
    BT_DATA(BT_DATA_NAME_COMPLETE, DEVICE_NAME, DEVICE_NAME_LEN),
};

// Set Scan Response data
static const struct bt_data sd[] = {
    BT_DATA_BYTES(BT_DATA_UUID128_ALL,
		      0x84, 0xaa, 0x60, 0x74, 0x52, 0x8a, 0x8b, 0x86,
		      0xd3, 0x4c, 0xb7, 0x1d, 0x1d, 0xdc, 0x53, 0x8d),
    BT_DATA(BT_DATA_NAME_COMPLETE, DEVICE_NAME, DEVICE_NAME_LEN),
};

/*
 * Connectable advertising, 100-150 ms. The stack stops advertising when a
 * central connects, so it is started again straight after each connection
 * while a connection object is free (CONFIG_BT_MAX_CONN=2), and by
 * recycled() once a disconnect frees one. Without the restart after
 * connecting, a bonded PC or phone that reconnects in the background
 * (Windows does, right after boot, for the battery service) hides the
 * DataDisc from everyone else, including firmware update tools on the same
 * PC. A failed start also frees a connection object, so recycled() restarts
 * only after a real disconnect: otherwise a failure would retry in a loop.
 */
static void advertising_start(void) {
  int err = bt_le_adv_start(BT_LE_ADV_CONN_FAST_2, ad, ARRAY_SIZE(ad), sd, ARRAY_SIZE(sd));

  if (err == -EALREADY) {
    return;
  }
  if (err == -ENOMEM) {
    // All connection objects in use: recycled() restarts it when one is freed
    LOG_INF("Both connections in use; advertising resumes after a disconnect");
    return;
  }
  if (err) {
    LOG_ERR("Advertising failed to start (err %d)\n", err);
    return;
  }

  LOG_INF("Advertising successfully started\n");
}

static void adv_work_handler(struct k_work *work) {
  advertising_start();
}

static K_WORK_DEFINE(adv_work, adv_work_handler);
static atomic_t adv_after_recycle;

static void connected(struct bt_conn *conn, uint8_t err) {
  if (err) {
    LOG_ERR("Connection failed (err %u)\n", err);
    k_work_submit(&adv_work);
    return;
  }

  LOG_INF("Connected\n");
  // Not from inside the connection callback: the stack is still setting up this link
  k_work_submit(&adv_work);
}

static void disconnected(struct bt_conn *conn, uint8_t reason) {
  LOG_INF("Disconnected (reason %u)\n", reason);
  atomic_set(&adv_after_recycle, 1);
}

static void recycled(void) {
  if (atomic_cas(&adv_after_recycle, 1, 0)) {
    k_work_submit(&adv_work);
  }
}

BT_CONN_CB_DEFINE(conn_callbacks) = {
    .connected = connected,
    .disconnected = disconnected,
    .recycled = recycled,
};


/*
 * Pairing
 *
 * The firmware update (SMP) service needs an authenticated, bonded link
 * (CONFIG_MCUMGR_TRANSPORT_BT_PERM_RW_AUTHEN). DataDisc has no display or
 * buttons, so it pairs as a "display" device with a fixed 6-digit passkey,
 * given to the stack by auth_app_passkey() (CONFIG_BT_APP_PASSKEY): generated at
 * random once per device, kept in settings, and written to PAIRING.TXT on
 * the USB drive. Only someone with the device and a USB cable can read it.
 */
#define PAIRING_FILE_NAME "PAIRING.TXT"
#define PASSKEY_MAX 999999U

#define PASSKEY_NONE UINT32_MAX

static uint32_t pairing_passkey = PASSKEY_NONE;

static int datadisc_settings_set(const char *name, size_t len,
                                 settings_read_cb read_cb, void *cb_arg) {
  uint32_t value;

  if (settings_name_steq(name, "passkey", NULL)) {
    if (len != sizeof(value) || read_cb(cb_arg, &value, sizeof(value)) != sizeof(value)) {
      return -EINVAL;
    }
    if (value <= PASSKEY_MAX) {
      pairing_passkey = value;
    }
    return 0;
  }

  return -ENOENT;
}

SETTINGS_STATIC_HANDLER_DEFINE(datadisc, "datadisc", NULL,
                               datadisc_settings_set, NULL, NULL);

/* Use the stored passkey, or make and store one on first boot. */
static int pairing_passkey_init(void) {
  int err;

  if (pairing_passkey > PASSKEY_MAX) {
    uint32_t random;

    err = bt_rand(&random, sizeof(random));
    if (err) {
      return err;
    }
    pairing_passkey = random % (PASSKEY_MAX + 1);

    err = settings_save_one("datadisc/passkey", &pairing_passkey, sizeof(pairing_passkey));
    if (err) {
      LOG_ERR("Failed to save pairing passkey (err %d)", err);
    }
    LOG_INF("Generated a new pairing passkey");
  }

  return 0;
}

/* Write the passkey to the USB drive. Call with the file system mounted. */
static void write_pairing_file(void) {
  struct fs_file_t file;
  char path[MAX_PATH_LEN];
  char text[200];
  int len;
  int rc;

  if (fs_mnt.mnt_point == NULL || pairing_passkey > PASSKEY_MAX) {
    LOG_WRN("Can't write " PAIRING_FILE_NAME);
    return;
  }

  snprintf(path, sizeof(path), "%s/" PAIRING_FILE_NAME, fs_mnt.mnt_point);
  len = snprintf(text, sizeof(text),
                 "DataDisc Bluetooth pairing passkey: %06u\r\n"
                 "\r\n"
                 "Enter it when your phone asks for a PIN or passkey\r\n"
                 "to pair with \"" CONFIG_BT_DEVICE_NAME "\".\r\n",
                 pairing_passkey);

  fs_file_t_init(&file);
  rc = fs_open(&file, path, FS_O_CREATE | FS_O_RDWR);
  if (rc < 0) {
    LOG_ERR("FAIL: open %s: %d", path, rc);
    return;
  }

  rc = fs_truncate(&file, 0);
  if (rc == 0) {
    rc = fs_write(&file, text, len);
  }
  if (rc < 0) {
    LOG_ERR("FAIL: write %s: %d", path, rc);
  }

  fs_close(&file);
}

static void auth_passkey_display(struct bt_conn *conn, unsigned int passkey) {
  ARG_UNUSED(conn);
  ARG_UNUSED(passkey);

  // Not logged: the passkey is only given out through the USB drive
  LOG_INF("Pairing: enter the passkey from " PAIRING_FILE_NAME " on the phone");
}

/* The passkey the phone must enter; always the one in PAIRING.TXT. */
static uint32_t auth_app_passkey(struct bt_conn *conn) {
  ARG_UNUSED(conn);

  // Without a stored passkey, let the stack pick a random one: pairing
  // then fails, as no one can know it
  return pairing_passkey <= PASSKEY_MAX ? pairing_passkey : BT_PASSKEY_RAND;
}

static void auth_cancel(struct bt_conn *conn) {
  ARG_UNUSED(conn);

  LOG_INF("Pairing cancelled");
}

static const struct bt_conn_auth_cb auth_cb = {
  .passkey_display = auth_passkey_display,
  .cancel = auth_cancel,
  .app_passkey = auth_app_passkey,
};

static void pairing_complete(struct bt_conn *conn, bool bonded) {
  ARG_UNUSED(conn);

  LOG_INF("Pairing complete (bonded: %d)", bonded);
}

static void pairing_failed(struct bt_conn *conn, enum bt_security_err reason) {
  ARG_UNUSED(conn);

  LOG_WRN("Pairing failed (reason %d)", reason);
}

static struct bt_conn_auth_info_cb auth_info_cb = {
  .pairing_complete = pairing_complete,
  .pairing_failed = pairing_failed,
};

static void datadisc_bt_init() {
  int err;

  LOG_INF("build time: " __DATE__ " " __TIME__ "\n");

  // The mcumgr command groups and the SMP Bluetooth service register
  // themselves (CONFIG_MCUMGR_GRP_*, CONFIG_MCUMGR_TRANSPORT_BT). Only the
  // rules for log downloads need setting up.
  log_download_init();

  err = bt_enable(NULL);
  if (err) {
    LOG_ERR("Bluetooth init failed (err %d)\n", err);
    return;
  }

  LOG_INF("Bluetooth initialized\n");

  // Load bonds, the identity address and the pairing passkey
  err = settings_load();
  if (err) {
    LOG_ERR("Failed to load settings (err %d)", err);
  }

  err = pairing_passkey_init();
  if (err) {
    LOG_ERR("Pairing passkey setup failed (err %d)", err);
  }

  err = bt_conn_auth_cb_register(&auth_cb);
  if (err) {
    LOG_ERR("Failed to register auth callbacks (err %d)", err);
  }

  err = bt_conn_auth_info_cb_register(&auth_info_cb);
  if (err) {
    LOG_ERR("Failed to register auth info callbacks (err %d)", err);
  }

  advertising_start();
}


/***************************************************************
*   Utility Functions
*
****************************************************************/
static inline float magnitude(const datalog_msgq_item_t *item) {
  return sqrtf(item->data_x*item->data_x + item->data_y*item->data_y + item->data_z*item->data_z);
}

float running_jerk(struct Comp_Data *data) {
  float jerk;
  jerk = fabsf(data->now_magn - data->prev_magn) / ((float)(data->now_time - data->prev_time)/1000000.0f);
  data->prev_magn = data->now_magn;
  data->prev_time = data->now_time;
  return jerk;
}

uint32_t uptime_get_us(void) {
  return (uint32_t)(k_uptime_ticks() * 1000000 / CONFIG_SYS_CLOCK_TICKS_PER_SEC);
}

static inline int32_t sensor_value_to_32(const struct sensor_value *val) {
  return val->val1 * 1000000 + val->val2;
}

static const char *now_str(void) {
  static char buf[16]; /* ...HH:MM:SS.MMM */
  uint32_t now = k_uptime_get();
  unsigned int ms = now % MSEC_PER_SEC;
  unsigned int s;
  unsigned int min;
  unsigned int h;

  now /= MSEC_PER_SEC;
  s = now % 60U;
  now /= 60U;
  min = now % 60U;
  now /= 60U;
  h = now;

  snprintf(buf, sizeof(buf), "%u:%02u:%02u.%03u", h, min, s, ms);
  return buf;
}

static int setup_flash(struct fs_mount_t *mnt, bool erase)
{

  int rc = 0;
#if CONFIG_DISK_DRIVER_FLASH
  unsigned int id;
  const struct flash_area *pfa;

  mnt->storage_dev = (void *)PARTITION_ID(fat_partition);
  id = (uintptr_t)mnt->storage_dev;

  rc = flash_area_open(id, &pfa);
  if (rc < 0)
  {
    return rc;
  }

  /*
   * Only erase when asked to (ERASE state, or CONFIG_APP_WIPE_STORAGE at
   * boot). Erasing the whole external flash takes a long time and would
   * otherwise wipe every log on every boot.
   */
  if (erase)
  {
    LOG_INF("Erasing flash area ...");
    rc = flash_area_erase(pfa, 0, pfa->fa_size);
    LOG_INF("Erase done: %d", rc);
  }

  flash_area_close(pfa);
#endif
  return rc;
}

static int mount_app_fs(struct fs_mount_t *mnt) {
  int rc;

#if CONFIG_FAT_FILESYSTEM_ELM
  static FATFS fat_fs;

  mnt->type = FS_FATFS;
  mnt->fs_data = &fat_fs;
  if (IS_ENABLED(CONFIG_DISK_DRIVER_RAM)) {
    mnt->mnt_point = "/RAM:";
  } else if (IS_ENABLED(CONFIG_DISK_DRIVER_SDMMC)) {
    mnt->mnt_point = "/SD:";
  } else {
    mnt->mnt_point = "/NAND:";
  }

#elif CONFIG_FILE_SYSTEM_LITTLEFS
  mnt->type = FS_LITTLEFS;
  mnt->mnt_point = "/lfs";
  mnt->fs_data = &storage;
#endif
  rc = fs_mount(mnt);

  return rc;
}

static void setup_disk(bool erase)
{
	struct fs_mount_t *mp = &fs_mnt;
	struct fs_dir_t dir;
	struct fs_statvfs sbuf;
	int rc;

	fs_dir_t_init(&dir);

	if (IS_ENABLED(CONFIG_DISK_DRIVER_FLASH)) {
		rc = setup_flash(mp, erase);
		if (rc < 0) {
			LOG_ERR("Failed to setup flash area");
			return;
		}
	}

	if (!IS_ENABLED(CONFIG_FILE_SYSTEM_LITTLEFS) &&
	    !IS_ENABLED(CONFIG_FAT_FILESYSTEM_ELM)) {
		LOG_INF("No file system selected");
		return;
	}

	rc = mount_app_fs(mp);
	if (rc < 0) {
		LOG_ERR("Failed to mount filesystem");
		return;
	}

	/* Allow log messages to flush to avoid interleaved output */
	k_sleep(K_MSEC(50));

	printk("Mount %s: %d\n", fs_mnt.mnt_point, rc);

	rc = fs_statvfs(mp->mnt_point, &sbuf);
	if (rc < 0) {
		printk("FAIL: statvfs: %d\n", rc);
		return;
	}

	printk("%s: bsize = %lu ; frsize = %lu ;"
	       " blocks = %lu ; bfree = %lu\n",
	       mp->mnt_point,
	       sbuf.f_bsize, sbuf.f_frsize,
	       sbuf.f_blocks, sbuf.f_bfree);

	rc = fs_opendir(&dir, mp->mnt_point);
	printk("%s opendir: %d\n", mp->mnt_point, rc);

	if (rc < 0) {
		LOG_ERR("Failed to open directory");
	}

	while (rc >= 0) {
		struct fs_dirent ent = { 0 };

		rc = fs_readdir(&dir, &ent);
		if (rc < 0) {
			LOG_ERR("Failed to read directory entries");
			break;
		}
		if (ent.name[0] == 0) {
			printk("End of files\n");
			break;
		}
		printk("  %c %u %s\n",
		       (ent.type == FS_DIR_ENTRY_FILE) ? 'F' : 'D',
		       ent.size,
		       ent.name);
	}

	(void)fs_closedir(&dir);

	return;
}


/***************************************************************
*   Threads
*
****************************************************************/
/* Condition variable for main initialize done */
K_MUTEX_DEFINE(init_mut);
K_CONDVAR_DEFINE(init_cond);

/* Block until main() has finished initializing and left INIT. */
static void wait_for_init(void) {
  k_mutex_lock(&init_mut, K_FOREVER);

  while (get_state() == INIT) {
    k_condvar_wait(&init_cond, &init_mut, K_FOREVER);
  }

  k_mutex_unlock(&init_mut);
}


/********************************************
 * Battery check
 ********************************************/
void batt_check_thread(void *p1, void *p2, void *p3) {

  int off_time; // turn off divider to save power (ms)
  unsigned int soc_percent = 0; // State of charge percentage
  unsigned int prev_soc_percent = 0;
  unsigned int batt_pptt;
  int batt_mV;

  while (1) {
    switch (get_state()) {
    case LOG:
      off_time = 1700;
      break;

    case IDLE:
      off_time = 4700;
      break;

    default: // TODO: decide on times for other states
      off_time = 9700;
      break;
    }

    battery_measure_enable(true);

    k_msleep(300); // Wait for measurment to settle
    batt_mV = battery_sample();

    battery_measure_enable(false);

    if (batt_mV < 0) {
      LOG_ERR("Failed to read battery voltage: %d\n", batt_mV);
    }

    batt_pptt = battery_level_pptt(batt_mV, levels);

    LOG_DBG("[%s]: %d mV; %u pptt\n", (now_str()), batt_mV, batt_pptt);

    soc_percent = batt_pptt / 100;

    if (soc_percent != prev_soc_percent) {
      /* Send battery level over BLE */
      bt_bas_set_battery_level(soc_percent);
      prev_soc_percent = soc_percent;
    }

    k_msleep(off_time);
  }
}

K_THREAD_DEFINE(batt_check_id, STACKSIZE, batt_check_thread,
    NULL, NULL, NULL, PRIORITY, 0, TDELAY);


/********************************************
 * LED Control
 ********************************************/
/*
 * To save power the LED thread only wakes when the LED level has to change,
 * or when set_state() gives led_wake_sem. Blink patterns are tables of
 * (level, duration) steps, and breathing uses a brightness table computed
 * once at startup, so there is no floating-point math while running.
 */
static const struct pwm_dt_spec pwm_led0 = PWM_DT_SPEC_GET(DT_ALIAS(pwm_led0));

#define MAX_BRIGHTNESS 75  /* percent */

#define MIN_PERIOD_USEC (USEC_PER_SEC / 64U)

struct led_step {
  uint8_t level;  /* percent */
  uint16_t ms;
};

/*
 * Set once the disc has been held steady for CONFIG_DATADISC_START_STILL_MS
 * in the current log (see still_update()). Until then the LED is solid, so
 * the thrower can see the log has the still start that reconstructing the
 * flight needs; after it, the LED shows the normal logging pattern.
 */
static atomic_t start_still_done;

/* IDLE: one dim, slow pulse every 5 s */
static const struct led_step idle_pattern[] = {
  {MAX_BRIGHTNESS / 3, 300}, {0, 4700},
};

/* LOG: three fast pulses every 600 ms */
static const struct led_step log_pattern[] = {
  {0, 200}, {MAX_BRIGHTNESS, 20}, {0, 80}, {MAX_BRIGHTNESS, 20},
  {0, 80}, {MAX_BRIGHTNESS, 20}, {0, 180},
};

/* Breathing periods: one cycle of exp(sin(w*t)) with w = 10 and 3 rad/s */
#define INIT_BREATHE_MS   628   /* fast breathe */
#define ERASE_BREATHE_MS  2094  /* slow breathe */
#define BREATHE_STEPS     64
#define BREATHE_MIN_STEP_MS 20

static uint8_t breathe_table[BREATHE_STEPS];

static void breathe_table_init(void) {
  const float e = 2.718281828f;

  for (int i = 0; i < BREATHE_STEPS; i++) {
    float x = 2.0f * 3.14159265f * i / BREATHE_STEPS;

    breathe_table[i] = (uint8_t)((expf(sinf(x)) - 1.0f / e) *
                                 MAX_BRIGHTNESS / (e - 1.0f / e));
  }
}

/* Level of a repeating pattern at time now, and ms until it next changes. */
static uint8_t pattern_level(const struct led_step *steps, size_t count,
                             int64_t now, int32_t *wait_ms) {
  uint32_t period = 0;
  uint32_t pos;

  for (size_t i = 0; i < count; i++) {
    period += steps[i].ms;
  }

  pos = (uint32_t)(now % period);
  for (size_t i = 0; i < count; i++) {
    if (pos < steps[i].ms) {
      *wait_ms = steps[i].ms - pos;
      return steps[i].level;
    }
    pos -= steps[i].ms;
  }

  *wait_ms = period;
  return 0;
}

static uint8_t breathe_level(uint32_t period_ms, int64_t now, int32_t *wait_ms) {
  uint32_t index = (uint32_t)(now % period_ms) * BREATHE_STEPS / period_ms;

  *wait_ms = MAX(BREATHE_MIN_STEP_MS, period_ms / BREATHE_STEPS);
  return breathe_table[index];
}

void led_control_thread(void *p1, void *p2, void *p3) {

  int err;
  uint8_t level;
  int last_level = -1;
  int32_t wait_ms;  /* < 0: wait for the next state change */

  if (!device_is_ready(pwm_led0.dev))
  {
    printk("Error: PWM device %s is not ready\n",
           pwm_led0.dev->name);
    return;
  }

  breathe_table_init();

  while (1) {
    int64_t now = k_uptime_get();

    switch (get_state()) {
    case INIT:
      level = breathe_level(INIT_BREATHE_MS, now, &wait_ms);
      break;

    case IDLE:
      level = pattern_level(idle_pattern, ARRAY_SIZE(idle_pattern), now, &wait_ms);
      break;

    case LOG:
      if (!atomic_get(&start_still_done)) {
        level = MAX_BRIGHTNESS;  /* solid until the still start is logged */
        wait_ms = -1;
      } else {
        level = pattern_level(log_pattern, ARRAY_SIZE(log_pattern), now, &wait_ms);
      }
      break;

    case ERASE:
      level = breathe_level(ERASE_BREATHE_MS, now, &wait_ms);
      break;

    case SLEEP:
      level = 0;
      wait_ms = -1;
      break;

    default: // TODO: decide on patterns for other states
      level = MAX_BRIGHTNESS;
      wait_ms = -1;
      break;
    }

    // Only touch the PWM when the level changes. At 0 the driver stops the
    // PWM peripheral.
    if (level != last_level) {
      err = pwm_set_dt(&pwm_led0, MIN_PERIOD_USEC, (MIN_PERIOD_USEC * level) / 100U);
      if (err < 0) {
        LOG_ERR("err=%d", err);
        return;
      }
      last_level = level;
    }

    // Sleep until the level next changes, or until the state changes
    k_sem_take(&led_wake_sem, wait_ms < 0 ? K_FOREVER : K_MSEC(wait_ms));
  }
}

K_THREAD_DEFINE(led_control_id, STACKSIZE, led_control_thread,
    NULL, NULL, NULL, PRIORITY, 0, 0);


/********************************************
 * Accelerometers
 ********************************************/
#define ACCEL_ALPHA_NODE DT_NODELABEL(kx134alpha)
#define ACCEL_BETA_NODE  DT_NODELABEL(kx134beta)

/* Unique IDs to carry into CSV */
#define ACCEL_ALPHA_ID  0x1A;
#define ACCEL_BETA_ID   0x2B;

K_SEM_DEFINE(sem_accel_alpha_drdy, 0, 1);
K_SEM_DEFINE(sem_accel_alpha_tap, 0, 1);
K_SEM_DEFINE(sem_accel_beta_drdy, 0, 1);
K_SEM_DEFINE(sem_accel_beta_idle, 0, 1);

/*
 * Idle detection: a log ends once both accelerometers have been still for
 * CONFIG_DATADISC_IDLE_TIMEOUT_MS. Each accelerometer thread feeds every
 * sample it reads (before the calm-period thinning) into its own detector.
 * Samples are summed over STILL_WINDOW_US windows; a window is still when
 * the noise on every axis is small and its mean hardly differs from the last
 * window's. Lying on a table or the ground is still; a disc held in the hand
 * trembles too much to stay still for long, and a spinning disc never is.
 *
 * The same windows also mark the still start of a log: once both have been
 * steady for CONFIG_DATADISC_START_STILL_MS, start_still_done is set and the
 * LED switches from solid to the logging pattern. Steady is looser than
 * still, because the disc is in the thrower's hand: tremor is allowed, but
 * the mean (the direction of gravity) must stay put.
 *
 * The KX134's own back-to-sleep detector (accel_beta_idle_thread) stays on
 * as a backup with a longer delay: on its own it restarts its count at
 * random on a disc lying still, so its delay varies from log to log.
 */
#define STILL_WINDOW_US 500000u
#define STILL_MIN_SAMPLES 10
#define STILL_STD_MAX 0.35f /* m/s^2 per axis; lying still 0.15-0.25, hand-held 0.3-1.1 */
#define STILL_STEP_MAX 0.3f /* m/s^2 between window means */
#define STILL_GAP_US 100000u /* a longer gap between samples means a new log */
#define STEADY_STD_MAX 1.2f  /* m/s^2 per axis; hand tremor is up to ~1.1 */
#define STEADY_STEP_MAX 0.4f /* m/s^2 between window means, about 2 degrees */

struct still_detector {
  uint32_t window_start;
  uint32_t last_time;
  uint32_t still_us;
  uint32_t steady_us;
  uint16_t n;
  bool have_prev;
  float origin[3]; /* first sample of the window, subtracted for precision */
  float sum[3];
  float sum_sq[3];
  float prev_mean[3];
};

/* Still and steady time of each accelerometer in the current log, ms */
static atomic_t still_ms[2];
static atomic_t steady_ms[2];
static atomic_t idle_stop_posted;

/* Called by main() as a log starts */
static void still_detection_reset(void) {
  atomic_set(&still_ms[0], 0);
  atomic_set(&still_ms[1], 0);
  atomic_set(&steady_ms[0], 0);
  atomic_set(&steady_ms[1], 0);
  atomic_set(&idle_stop_posted, 0);
  atomic_set(&start_still_done, 0);
}

static void still_window_begin(struct still_detector *d, uint32_t t, const float v[3]) {
  d->window_start = t;
  d->n = 0;
  for (int i = 0; i < 3; i++) {
    d->origin[i] = v[i];
    d->sum[i] = 0.0f;
    d->sum_sq[i] = 0.0f;
  }
}

static void still_update(struct still_detector *d, int which, const datalog_msgq_item_t *item) {
  const float v[3] = {item->data_x, item->data_y, item->data_z};
  uint32_t t = item->timestamp;

  if (d->n == 0 || t - d->last_time > STILL_GAP_US) {
    /* First sample of a log */
    d->still_us = 0;
    d->steady_us = 0;
    d->have_prev = false;
    still_window_begin(d, t, v);
  } else if (t - d->window_start >= STILL_WINDOW_US) {
    if (d->n >= STILL_MIN_SAMPLES) {
      float mean[3];
      float std_max = 0.0f;
      float step_sq = 0.0f;

      for (int i = 0; i < 3; i++) {
        float m = d->sum[i] / d->n;
        float var = d->sum_sq[i] / d->n - m * m;
        float sd = var > 0.0f ? sqrtf(var) : 0.0f;

        std_max = MAX(std_max, sd);
        mean[i] = d->origin[i] + m;
        step_sq += (mean[i] - d->prev_mean[i]) * (mean[i] - d->prev_mean[i]);
      }

      bool still = std_max <= STILL_STD_MAX &&
                   (!d->have_prev || step_sq <= STILL_STEP_MAX * STILL_STEP_MAX);

      bool steady = std_max <= STEADY_STD_MAX &&
                    (!d->have_prev || step_sq <= STEADY_STEP_MAX * STEADY_STEP_MAX);

      d->still_us = still ? d->still_us + (t - d->window_start) : 0;
      d->steady_us = steady ? d->steady_us + (t - d->window_start) : 0;
      memcpy(d->prev_mean, mean, sizeof(mean));
      d->have_prev = true;
      atomic_set(&still_ms[which], d->still_us / 1000);
      atomic_set(&steady_ms[which], d->steady_us / 1000);

      long steady_both = MIN((long)(d->steady_us / 1000), (long)atomic_get(&steady_ms[!which]));

      if (steady_both >= CONFIG_DATADISC_START_STILL_MS && atomic_cas(&start_still_done, 0, 1)) {
        LOG_INF("Still start logged (%ld ms steady)", steady_both);
        k_sem_give(&led_wake_sem);
      }

      long other = atomic_get(&still_ms[!which]);
      long both = MIN((long)(d->still_us / 1000), other);

      if (both >= CONFIG_DATADISC_IDLE_TIMEOUT_MS && atomic_cas(&idle_stop_posted, 0, 1)) {
        LOG_INF("Still for %ld ms, ending the log", both);
        post_event(EVT_STOP_LOG, IDLE);
      }
    }
    still_window_begin(d, t, v);
  }

  d->last_time = t;
  d->n++;
  for (int i = 0; i < 3; i++) {
    float x = v[i] - d->origin[i];
    d->sum[i] += x;
    d->sum_sq[i] += x * x;
  }
}

void accel_alpha_drdy_trigger_handler(const struct device *dev, const struct sensor_trigger *trigger) {

  ARG_UNUSED(trigger);

  if (sensor_sample_fetch(dev)) {
    LOG_ERR("sensor_sample_fetch failed");
    return;
  }

  k_sem_give(&sem_accel_alpha_drdy);
}

void accel_alpha_drdy_thread(void *p1, void *p2, void *p3) {

  wait_for_init();

  const struct device *dev = DEVICE_DT_GET(ACCEL_ALPHA_NODE);
  datalog_msgq_item_t msgq_item;
  struct sensor_value acc_xyz[3];
  
  uint16_t sample_counter = 0;
  uint8_t sample_mod = 1;
    
  float any_jerk = 0;

  struct Comp_Data jerk_help;
  jerk_help.prev_magn = 0;
  jerk_help.prev_time = 0;

  uint32_t prev_time = 0;

  static struct still_detector still;

  if (!device_is_ready(dev)) {
    LOG_ERR("Device %s is not ready", (dev->name));
    return;
  }

  /* Data-ready is turned on only while logging: see sensors_drdy_enable() */

  msgq_item.id = ACCEL_ALPHA_ID;
  msgq_item.length = 18; // Number of bytes saved to log

  while (1) {

    k_sem_take(&sem_accel_alpha_drdy, K_FOREVER);

    if (get_state() == LOG) {

      sample_counter += 1;

      msgq_item.timestamp = uptime_get_us();

      sensor_channel_get(dev, SENSOR_CHAN_ACCEL_XYZ, acc_xyz);
      msgq_item.data_x = sensor_value_to_float(&acc_xyz[0]);
      msgq_item.data_y = sensor_value_to_float(&acc_xyz[1]);
      msgq_item.data_z = sensor_value_to_float(&acc_xyz[2]);

      jerk_help.now_magn = magnitude(&msgq_item);
      jerk_help.now_time = msgq_item.timestamp;
      any_jerk = running_jerk(&jerk_help);

      if (any_jerk > 500) {
        // reset speed-up timer
        prev_time = msgq_item.timestamp;
        sample_mod = 1;
      }

      if (msgq_item.timestamp - prev_time > 10000) {
        // Only save every 10th sample now
        sample_mod = 10;
      }

      still_update(&still, 0, &msgq_item);

      /* send data to consumers */
      if (sample_counter % sample_mod == 0) {
        queue_sample(&msgq_item, SRC_ACCEL_ALPHA);
      }
    }
  }
}

K_THREAD_DEFINE(accel_alpha_drdy_id, STACKSIZE, accel_alpha_drdy_thread,
    NULL, NULL, NULL, PRIORITY, 0, TDELAY);


void accel_alpha_tap_trigger_handler(const struct device *dev, const struct sensor_trigger *trigger) {

  ARG_UNUSED(dev);

  if (trigger->type == SENSOR_TRIG_DOUBLE_TAP) {
    k_sem_give(&sem_accel_alpha_tap);
    return;
  }

  LOG_ERR("Unrecognized trigger");
}

void accel_alpha_tap_thread(void *p1, void *p2, void *p3) {

  wait_for_init();

  const struct device *dev = DEVICE_DT_GET(ACCEL_ALPHA_NODE);

  if (!device_is_ready(dev)) {
    LOG_ERR("Device %s is not ready", (dev->name));
    return;
  }

  struct sensor_trigger trig = {
      .type = SENSOR_TRIG_DOUBLE_TAP,
      .chan = KX134_SENSOR_CHAN_INT_SOURCE,
  };

  if (sensor_trigger_set(dev, &trig, accel_alpha_tap_trigger_handler)) {
    LOG_ERR("Could not set trigger");
    return;
  }

  struct kx134_data *drv_data = dev->data;
  LOG_INF("dev: %p, cb: %p", dev, drv_data->dbtp_handler);

  while (1) {
    k_sem_take(&sem_accel_alpha_tap, K_FOREVER);

    LOG_INF("Double Tap!\n");

    post_event(EVT_START_LOG, LOG);
    k_msleep(250);
  }
}

K_THREAD_DEFINE(accel_alpha_tap_id, STACKSIZE, accel_alpha_tap_thread,
    NULL, NULL, NULL, PRIORITY+1, 0, TDELAY);


void accel_beta_drdy_trigger_handler(const struct device *dev, const struct sensor_trigger *trigger) {

  ARG_UNUSED(trigger);

  if (sensor_sample_fetch(dev)) {
    LOG_ERR("sensor_sample_fetch failed");
    return;
  }

  k_sem_give(&sem_accel_beta_drdy);
}

void accel_beta_drdy_thread(void *p1, void *p2, void *p3) {

  wait_for_init();

  const struct device *dev = DEVICE_DT_GET(ACCEL_BETA_NODE);
  datalog_msgq_item_t msgq_item;
  struct sensor_value acc_xyz[3];

  uint16_t sample_counter = 0;
  uint8_t sample_mod = 1;
    
  float any_jerk = 0;

  struct Comp_Data jerk_help;
  jerk_help.prev_magn = 0;
  jerk_help.prev_time = 0;

  uint32_t prev_time = 0;

  static struct still_detector still;

  if (!device_is_ready(dev)) {
    LOG_ERR("Device %s is not ready", (dev->name));
    return;
  }

  /* Data-ready is turned on only while logging: see sensors_drdy_enable() */

  msgq_item.id = ACCEL_BETA_ID;
  msgq_item.length = 18; // Number of bytes saved to log

  while (1) {

    k_sem_take(&sem_accel_beta_drdy, K_FOREVER);

    if (get_state() == LOG) {

      sample_counter += 1;

      msgq_item.timestamp = uptime_get_us();

      sensor_channel_get(dev, SENSOR_CHAN_ACCEL_XYZ, acc_xyz);
      msgq_item.data_x = sensor_value_to_float(&acc_xyz[0]);
      msgq_item.data_y = sensor_value_to_float(&acc_xyz[1]);
      msgq_item.data_z = sensor_value_to_float(&acc_xyz[2]);

      jerk_help.now_magn = magnitude(&msgq_item);
      jerk_help.now_time = msgq_item.timestamp;
      any_jerk = running_jerk(&jerk_help);

      if (any_jerk > 500) {
        // reset speed-up timer
        prev_time = msgq_item.timestamp;
        sample_mod = 1;
      }

      if (msgq_item.timestamp - prev_time > 10000) {
        // Only save every 10th sample now
        sample_mod = 10;
      }

      still_update(&still, 1, &msgq_item);

      /* send data to consumers */
      if (sample_counter % sample_mod == 0) {
        queue_sample(&msgq_item, SRC_ACCEL_BETA);
      }
    }
  }
}

K_THREAD_DEFINE(accel_beta_drdy_id, STACKSIZE, accel_beta_drdy_thread,
    NULL, NULL, NULL, PRIORITY, 0, TDELAY);


void accel_beta_idle_trigger_handler(const struct device *dev, const struct sensor_trigger *trigger) {

  ARG_UNUSED(dev);

  if ((int)trigger->type == KX134_SENSOR_TRIG_IDLE) {
    k_sem_give(&sem_accel_beta_idle);
    return;
  }

  LOG_ERR("Unrecognized trigger");
}

void accel_beta_idle_thread(void *p1, void *p2, void *p3) {

  wait_for_init();

  const struct device *dev = DEVICE_DT_GET(ACCEL_BETA_NODE);

  if (!device_is_ready(dev)) {
    LOG_ERR("Device %s is not ready", (dev->name));
    return;
  }

  struct sensor_trigger trig = {
      .type = KX134_SENSOR_TRIG_IDLE,
      .chan = KX134_SENSOR_CHAN_INT_SOURCE,
  };

  if (sensor_trigger_set(dev, &trig, accel_beta_idle_trigger_handler)) {
    LOG_ERR("Could not set trigger");
    return;
  }

  struct kx134_data *drv_data = dev->data;
  LOG_INF("dev: %p, cb: %p", dev, drv_data->idle_handler);

  while (1) {
    k_sem_take(&sem_accel_beta_idle, K_FOREVER);

    LOG_INF("Idle detected!\n");

    post_event(EVT_STOP_LOG, IDLE);
    k_msleep(250);
  }
}

K_THREAD_DEFINE(accel_beta_idle_id, STACKSIZE, accel_beta_idle_thread,
    NULL, NULL, NULL, PRIORITY+1, 0, TDELAY);


/********************************************
 * Magnetometer
 ********************************************/
#define MAGN_NODE DT_NODELABEL(bm1422)

/* Unique IDs to carry into log */
#define MAGN_ID  0x3C;

K_SEM_DEFINE(magn_sem, 0, 1);

void magn_trigger_handler(const struct device *dev, const struct sensor_trigger *trigger) {

  if (sensor_sample_fetch(dev)) {
    LOG_ERR("sensor_sample_fetch failed");
    return;
  }

  k_sem_give(&magn_sem);
}

void magn_thread(void *p1, void *p2, void *p3) {

  wait_for_init();

  const struct device *dev = DEVICE_DT_GET(MAGN_NODE);
  datalog_msgq_item_t msgq_item;
  struct sensor_value magn_xyz[3];

  if (!device_is_ready(dev)) {
    LOG_ERR("Device %s is not ready", (dev->name));
    return;
  }

  /* Data-ready is turned on only while logging: see sensors_drdy_enable() */

  msgq_item.id = MAGN_ID;
  msgq_item.length = 18; // Number of bytes saved to log

  while (1) {

    k_sem_take(&magn_sem, K_FOREVER);

    if (get_state() == LOG) {
      
      msgq_item.timestamp = uptime_get_us();

      sensor_channel_get(dev, SENSOR_CHAN_MAGN_XYZ, magn_xyz);
      msgq_item.data_x = sensor_value_to_float(&magn_xyz[0]);
      msgq_item.data_y = sensor_value_to_float(&magn_xyz[1]);
      msgq_item.data_z = sensor_value_to_float(&magn_xyz[2]);

      /* send data to consumers */
      queue_sample(&msgq_item, SRC_MAGN);
    }
  }
}

K_THREAD_DEFINE(magn_id, STACKSIZE, magn_thread,
    NULL, NULL, NULL, PRIORITY, 0, TDELAY);


/********************************************
 * Rangefinder (CH201, facing down)
 ********************************************/
/*
 * The CH201 measures by itself in free-run mode, every
 * CONFIG_DATADISC_CH201_INTERVAL_MS, and pulses INT when a measurement is
 * done. The interrupt only takes the time and wakes this thread, which reads
 * the result over the CH201's own I2C bus (i2c3: nothing else is on it). The
 * thread runs below the accelerometer and magnetometer threads, so it can't
 * delay their samples, and its records go through the same queue: if the
 * writer falls behind, ranges are dropped and counted like other samples.
 *
 * Each record: x = range in mm (SonicLib's conversion, uncorrected; NaN for
 * no target), y = echo amplitude, z = raw time of flight. The timestamp is
 * when INT fired, at the end of the chip's listening window.
 *
 * The chip is programmed once at boot and is idle outside a log.
 */
#if CONFIG_DATADISC_CH201_LOG

#define RANGE_ID 0x4D
/* INT faster than this is a fault (e.g. a stuck or noisy line), not a measurement */
#define RANGE_INT_MIN_US 5000
#define RANGE_INT_FAST_MAX 20

K_SEM_DEFINE(range_sem, 0, 1);
static atomic_t range_want_on;
static atomic_t range_int_pending;
static atomic_t range_int_us;
static atomic_t range_int_fault;
static struct gpio_callback range_int_cb;

static void range_int_isr(const struct device *port, struct gpio_callback *cb, uint32_t pins) {
  static uint32_t prev_us;
  static uint8_t fast;
  uint32_t now = uptime_get_us();

  // Never let a misbehaving line take CPU time from the other sensors
  if (now - prev_us < RANGE_INT_MIN_US) {
    if (++fast > RANGE_INT_FAST_MAX) {
      gpio_pin_interrupt_configure_dt(ch201_dev_int_pin(), GPIO_INT_DISABLE);
      atomic_set(&range_int_fault, 1);
    }
  } else {
    fast = 0;
  }
  prev_us = now;

  atomic_set(&range_int_us, now);
  atomic_set(&range_int_pending, 1);
  k_sem_give(&range_sem);
}

/* Called by set_state(): measure only while logging */
static void range_logging(bool on) {
  atomic_set(&range_want_on, on);
  k_sem_give(&range_sem);
}

void range_thread(void *p1, void *p2, void *p3) {

  wait_for_init();

  const struct gpio_dt_spec *int_pin = ch201_dev_int_pin();
  datalog_msgq_item_t msgq_item;
  bool on = false;

  if (ch201_dev_init()) {
    LOG_ERR("CH201 start-up failed: ranges won't be logged");
    return;
  }

  gpio_init_callback(&range_int_cb, range_int_isr, BIT(int_pin->pin));
  gpio_add_callback(int_pin->port, &range_int_cb);
  gpio_pin_interrupt_configure_dt(int_pin, GPIO_INT_EDGE_TO_ACTIVE);

  msgq_item.id = RANGE_ID;
  msgq_item.length = 18; // Number of bytes saved to log

  while (1) {

    k_sem_take(&range_sem, K_FOREVER);

    bool want = atomic_get(&range_want_on);

    if (want != on) {
      if (ch201_dev_freerun(want) == 0) {
        on = want;
      } else {
        LOG_WRN("Could not %s the CH201", want ? "start" : "stop");
      }
      if (on && atomic_clear(&range_int_fault)) {
        LOG_WRN("CH201 INT was too fast and had been turned off");
        gpio_pin_interrupt_configure_dt(int_pin, GPIO_INT_EDGE_TO_ACTIVE);
      }
    }

    if (atomic_clear(&range_int_pending) && on && get_state() == LOG) {
      uint16_t tof, amplitude;

      if (ch201_dev_read(&tof, &amplitude) == 0) {
        msgq_item.timestamp = (uint32_t)atomic_get(&range_int_us);
        msgq_item.data_x = ch201_dev_range_mm(tof);
        msgq_item.data_y = amplitude;
        msgq_item.data_z = tof;
        queue_sample(&msgq_item, SRC_RANGE);
      }
    }
  }
}

// Below the sensor threads (PRIORITY), above the flash writer (PRIORITY+2)
K_THREAD_DEFINE(range_id, STACKSIZE, range_thread,
    NULL, NULL, NULL, PRIORITY+1, 0, TDELAY);

#else
static void range_logging(bool on) {
  ARG_UNUSED(on);
}
#endif /* CONFIG_DATADISC_CH201_LOG */


/********************************************
 * Thread for crunching data during runtime
 ********************************************/
void runtime_compute_thread(void *p1, void *p2, void *p3) {

  wait_for_init();

  datalog_msgq_item_t msgq_item;
  datalog_msgq_item_t data_item;

  // TODO: Accel averaging, spin rate, etc.
  while (1) {

    k_msgq_get(&accel_msgq, &msgq_item, K_FOREVER);

    memcpy(&data_item, &msgq_item, sizeof(datalog_msgq_item_t));

    switch (msgq_item.id) {
    case 0x00:
      break;

    case 0x1A:
    case 0x2B:
    case 0x3C:
    case 0x4D:
      break;

    case 0xFF:
    default:
      data_item.length = 10;
      data_item.data_x = 9;
      break;
    }

    /*
     * Send to the FLASH write thread. If it has fallen behind, wait for room
     * instead of discarding logged data: accel_msgq then fills and the
     * sensor threads drop (and count) new samples. The writer purges this
     * queue when a log ends, which releases this wait.
     */
    k_msgq_put(&datalog_msgq, &data_item, K_FOREVER);
  }
}

K_THREAD_DEFINE(runtime_compute_id, STACKSIZE, runtime_compute_thread,
    NULL, NULL, NULL, PRIORITY+1, 0, TDELAY);



/********************************************
 * Q-SPI FLASH
 ********************************************/
/*
 * The log is written in whole 4 KB blocks and synced about once a second.
 * The USB drive's flash layer caches one 4 KB erase page, so every sync
 * rewrites the data page, a FAT page and the directory page (an erase and a
 * program each). Syncing every 4 KB, as before, cost about 130 ms per 4 KB:
 * after hard motion the writer fell behind and the queues filled, so all
 * sensors lost samples in bursts. Whole, block-aligned writes also go
 * straight to the disk instead of through FatFs's sector buffer.
 *
 * If power is lost during a log, up to about a second of data (plus the
 * block not yet written) is lost; the rest of the file stays readable.
 */
#define LOG_BLOCK_SIZE 4096
#define LOG_SYNC_INTERVAL_MS 1000

static uint8_t log_block[LOG_BLOCK_SIZE];
static size_t log_block_len;

/* Write the buffered bytes. -ENOSPC if the volume is full. */
static int log_block_write(struct fs_file_t *file) {
  ssize_t rc;

  if (log_block_len == 0) {
    return 0;
  }
  rc = fs_write(file, log_block, log_block_len);
  if (rc < 0) {
    return rc;
  }
  if ((size_t)rc < log_block_len) {
    // FAT returns a short write, not an error, when the volume is full
    return -ENOSPC;
  }
  log_block_len = 0;
  return 0;
}

/* Add bytes to the log, writing each block as it fills. */
static int log_append(struct fs_file_t *file, const void *data, size_t len, bool *written) {
  const uint8_t *src = data;

  while (len > 0) {
    size_t n = MIN(len, LOG_BLOCK_SIZE - log_block_len);

    memcpy(&log_block[log_block_len], src, n);
    log_block_len += n;
    src += n;
    len -= n;

    if (log_block_len == LOG_BLOCK_SIZE) {
      int rc = log_block_write(file);

      if (rc < 0) {
        return rc;
      }
      *written = true;
    }
  }
  return 0;
}

/*
 * Log writer. Waits for main() to give log_start_sem, writes one log, then
 * posts EVT_LOG_CLOSED and waits for the next start. It never changes the
 * state itself: to end a log early it posts EVT_STOP_LOG.
 */
void spi_flash_thread(void *p1, void *p2, void *p3) {

  struct fs_mount_t *mp = &fs_mnt;
  struct fs_file_t file;
  bool file_open;
  bool stop_requested;
  int rc;
  bool unsynced;
  int64_t log_start_ms;
  int64_t last_sync_ms;
  uint8_t buffer[20];
  uint8_t latest_fname[20];
  uint8_t oldest_fname[20];
  datalog_msgq_item_t data_item;

  while (1) {

    k_sem_take(&log_start_sem, K_FOREVER);

    log_start_ms = k_uptime_get();
    file_open = false;
    stop_requested = false;
    unsynced = false;
    log_block_len = 0;
    for (int i = 0; i < SRC_COUNT; i++) {
      atomic_clear(&dropped_samples[i]);
    }

    if (!mp->mnt_point) {
      LOG_ERR("FAIL: no file system mounted");
      goto out;
    }
    LOG_INF("%s mount\n", (mp->mnt_point));

    snprintf(latest_fname, sizeof(latest_fname), "%s/latest.ddl", mp->mnt_point);
    snprintf(oldest_fname, sizeof(oldest_fname), "%s/oldest.ddl", mp->mnt_point);

    // *.ddl = DataDiscLog file, binary list of numbers
    // delete oldest log
    rc = fs_unlink(oldest_fname);
    if (rc < 0) {
      LOG_INF("'oldest.ddl' not found or read-only: %d\n", rc);
    }

    // rename old log to oldest log
    rc = fs_rename(latest_fname, oldest_fname);
    if (rc < 0) {
      LOG_INF("'latest.ddl' not found or read-only: %d\n", rc);
    }

    // create new log
    fs_file_t_init(&file);
    rc = fs_open(&file, latest_fname, FS_O_CREATE | FS_O_RDWR);
    if (rc < 0) {
      LOG_ERR("FAIL: open %s: %d\n", (latest_fname), rc);
      goto out;
    }
    file_open = true;

    // The header goes through the block buffer too, so that every block
    // written starts at a multiple of 4 KB in the file
    rc = log_append(&file, "DDL\n", 4, &unsynced);
    if (rc < 0) {
      LOG_ERR("FAIL: write header: %d\n", rc);
      goto out;
    }
    last_sync_ms = k_uptime_get();

    while (1) {

      // Wait with a timeout so the stop checks below still run when no
      // samples arrive (e.g. the state left LOG while the queue was empty).
      if (k_msgq_get(&datalog_msgq, &data_item, K_MSEC(100)) == 0) {
        memcpy(buffer, &data_item.length, 1);
        memcpy(buffer+1, &data_item.id, 1);
        memcpy(buffer+2, &data_item.timestamp, sizeof(data_item.timestamp));
        memcpy(buffer+2+sizeof(data_item.timestamp), &data_item.data_x, data_item.length - 6);

        rc = log_append(&file, buffer, data_item.length, &unsynced);
        if (rc == -ENOSPC) {
          LOG_WRN("Storage full, stopping log");
          goto out;
        }
        if (rc < 0) {
          LOG_ERR("FAIL: write %s: %d\n", (latest_fname), rc);
          goto out;
        }
      }

      if (unsynced && k_uptime_get() - last_sync_ms >= LOG_SYNC_INTERVAL_MS) {
        rc = fs_sync(&file);
        if (rc < 0) {
          LOG_ERR("FAIL: sync %s: %d\n", (latest_fname), rc);
          goto out;
        }
        unsynced = false;
        last_sync_ms = k_uptime_get();
      }

      // Once main() has left LOG, no new samples are queued: finish when
      // what is already queued in both queues has been written.
      if (get_state() != LOG && k_msgq_num_used_get(&accel_msgq) == 0 &&
          k_msgq_num_used_get(&datalog_msgq) == 0) {
        goto out;
      }

      // Safety cutoff in case the idle interrupt never ends the log.
      if (!stop_requested && CONFIG_APP_LOG_MAX_DURATION_SEC > 0 &&
          k_uptime_get() - log_start_ms >=
              (int64_t)CONFIG_APP_LOG_MAX_DURATION_SEC * MSEC_PER_SEC) {
        LOG_WRN("Log reached %d s limit, stopping", CONFIG_APP_LOG_MAX_DURATION_SEC);
        post_event(EVT_STOP_LOG, IDLE);
        stop_requested = true;
      }
    }

  out:
    if (file_open) {
      // Nothing more fits if the volume is full; the file is still closed
      rc = log_append(&file, "EOF\n", 4, &unsynced);
      if (rc == 0) {
        rc = log_block_write(&file);
      }
      if (rc < 0) {
        LOG_WRN("Could not finish %s: %d", (latest_fname), rc);
      }

      rc = fs_close(&file);
      LOG_INF("%s close: %d\n", (latest_fname), rc);
    }

    k_msgq_purge(&accel_msgq);
    k_msgq_purge(&datalog_msgq);

    for (int i = 0; i < SRC_COUNT; i++) {
      atomic_val_t dropped = atomic_get(&dropped_samples[i]);

      if (dropped > 0) {
        LOG_WRN("Dropped %ld %s samples (queue full)", (long)dropped, src_names[i]);
      }
    }

    post_event(EVT_LOG_CLOSED, IDLE);
  }
}

K_THREAD_DEFINE(spi_flash_id, STACKSIZE, spi_flash_thread,
    NULL, NULL, NULL, PRIORITY+2, 0, 0);


/********************************************
 * UART Control
 ********************************************/
#if DT_NODE_HAS_COMPAT(DT_CHOSEN(zephyr_shell_uart), zephyr_cdc_acm_uart)

extern void uart_ctl_thread(void) {

  wait_for_init();

  const struct device *dev;
  uint32_t dtr = 0;

  dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_shell_uart));
  // USB itself is enabled by main()
  if (!device_is_ready(dev)) {
    return;
  }

  LOG_INF("Virtual COM port setup complete.\n");

  while (!dtr) {
    uart_line_ctrl_get(dev, UART_LINE_CTRL_DTR, &dtr);
    k_sleep(K_MSEC(100));
  }
}

K_THREAD_DEFINE(uart_ctl_id, STACKSIZE, uart_ctl_thread,
    NULL, NULL, NULL, PRIORITY, 0, TDELAY);

/***************************************************************
 *   Shell Commands
 *
 ****************************************************************/
/* DataDisc Shell Commands */
static int setstate_cmd_handler(const struct shell *shell,
    size_t argc, char **argv, void *data) {

  Machine_State requested = (Machine_State)(uintptr_t)data;

  switch (requested) {
  case LOG:
    post_event(EVT_START_LOG, LOG);
    break;
  case IDLE:
    post_event(EVT_SET_STATE, IDLE);
    break;
  case ERASE:
    post_event(EVT_ERASE, ERASE);
    break;
  default:
    post_event(EVT_SET_STATE, requested);
    break;
  }

  shell_print(shell, "Current State  : %s\n"
                     "Requested State: %s\n",
              state_strings[get_state()],
              state_strings[requested]);

  return 0;
}

SHELL_SUBCMD_DICT_SET_CREATE(sub_setstate, setstate_cmd_handler,
    (idle, 0), (init, 1), (log, 2), (erase, 3), (dump, 4), (sleep, 5));

SHELL_CMD_REGISTER(setstate, &sub_setstate, "Set DataDisc State", NULL);

/* Utility Shell Commands */
static int cmd_demo_ping(const struct shell *shell, size_t argc, char **argv) {
  ARG_UNUSED(argc);
  ARG_UNUSED(argv);

  shell_print(shell, "pong");

  return 0;
}

static int cmd_version(const struct shell *shell, size_t argc, char **argv) {
  ARG_UNUSED(argc);
  ARG_UNUSED(argv);

  shell_print(shell, "Zephyr version %s", KERNEL_VERSION_STRING);

  return 0;
}

static int cmd_reboot(const struct shell *shell, size_t argc, char **argv) {
  ARG_UNUSED(argc);
  ARG_UNUSED(argv);

  shell_print(shell, "Rebooting...");
  sys_reboot(SYS_REBOOT_COLD);

  return 0;
}

SHELL_CMD_REGISTER(ping, NULL, "Demo commands", cmd_demo_ping);

SHELL_CMD_ARG_REGISTER(version, NULL, "Show kernel version", cmd_version, 1, 0);

SHELL_CMD_REGISTER(reboot, NULL, "Reboot device", cmd_reboot);

#endif


/***************************************************************
*   Main
*
****************************************************************/
/*
 * Turn the data-ready interrupts of both accelerometers and the magnetometer
 * on or off. They are only needed while logging: at 1600 Hz the two
 * accelerometers alone kept the CPU busy all the time, which stopped it from
 * sleeping and starved Bluetooth (the sensor driver threads are cooperative).
 * Double tap and idle detection use the sensors' other interrupt pin and keep
 * working either way.
 */
static void sensors_drdy_enable(bool on) {
  static const struct sensor_trigger accel_trig = {
      .type = SENSOR_TRIG_DATA_READY,
      .chan = SENSOR_CHAN_ACCEL_XYZ,
  };
  static const struct sensor_trigger magn_trig = {
      .type = SENSOR_TRIG_DATA_READY,
      .chan = SENSOR_CHAN_MAGN_XYZ,
  };
  const struct {
    const struct device *dev;
    const struct sensor_trigger *trig;
    sensor_trigger_handler_t handler;
  } drdy[] = {
      {DEVICE_DT_GET(ACCEL_ALPHA_NODE), &accel_trig, accel_alpha_drdy_trigger_handler},
      {DEVICE_DT_GET(ACCEL_BETA_NODE), &accel_trig, accel_beta_drdy_trigger_handler},
      {DEVICE_DT_GET(MAGN_NODE), &magn_trig, magn_trigger_handler},
  };

  for (size_t i = 0; i < ARRAY_SIZE(drdy); i++) {
    if (!device_is_ready(drdy[i].dev)) {
      continue;
    }
    if (sensor_trigger_set(drdy[i].dev, drdy[i].trig, on ? drdy[i].handler : NULL)) {
      LOG_ERR("Could not turn %s data-ready %s", drdy[i].dev->name, on ? "on" : "off");
    }
  }
}

/* Only called from main(): the one place datadisc_state changes. */
static void set_state(Machine_State new_state) {
  Machine_State old_state = get_state();

  if (new_state == old_state) {
    return;
  }

  // Sample only while logging
  if (new_state == LOG) {
    sensors_drdy_enable(true);
    range_logging(true);
  } else if (old_state == LOG) {
    sensors_drdy_enable(false);
    range_logging(false);
  }

  atomic_set(&datadisc_state, new_state);
  k_sem_give(&led_wake_sem);
  LOG_INF("State changed from %s to %s.\n",
          state_strings[old_state], state_strings[new_state]);
}

/*
 * USB drive (mass storage) with the USB device stack "next". Same USB IDs
 * and names as the earlier firmware, so hosts see the same device.
 */
#define DATADISC_USB_VID 0x2FE3
#define DATADISC_USB_PID 0x0100
#define DATADISC_USB_MAX_POWER 50  /* in 2 mA units: 100 mA */

USBD_DEVICE_DEFINE(datadisc_usbd, DEVICE_DT_GET(DT_NODELABEL(zephyr_udc0)),
                   DATADISC_USB_VID, DATADISC_USB_PID);

USBD_DESC_LANG_DEFINE(datadisc_lang);
USBD_DESC_MANUFACTURER_DEFINE(datadisc_mfr, "ZEPHYR");
USBD_DESC_PRODUCT_DEFINE(datadisc_product, "DataDisc");
USBD_DESC_CONFIG_DEFINE(datadisc_fs_cfg_desc, "FS Configuration");
USBD_CONFIGURATION_DEFINE(datadisc_fs_config, USB_SCD_SELF_POWERED,
                          DATADISC_USB_MAX_POWER, &datadisc_fs_cfg_desc);

/* The FAT drive: disk "NAND" is the msc_disk0 node in the board devicetree */
USBD_DEFINE_MSC_LUN(nand, "NAND", "ZEPHYR", "ZEPHYR USB DISK", "0.01");

static bool usb_ready;  /* usbd_init() succeeded */

/* True when USB power (VBUS) is present, whether or not USB is enabled. */
static bool usb_vbus_present(void) {
  return nrf_usbreg_status_get(NRF_USBREGULATOR) & NRF_USBREG_STATUS_VBUSDETECT_MASK;
}

static void usb_msg_cb(struct usbd_context *const ctx, const struct usbd_msg *msg) {
  ARG_UNUSED(ctx);

  if (msg->type == USBD_MSG_VBUS_READY || msg->type == USBD_MSG_VBUS_REMOVED) {
    // main() enables or disables USB and checks the actual VBUS state
    post_event(EVT_USB_POWER, IDLE);
  }
}

static int usb_setup(void) {
  int err;

  err = usbd_add_descriptor(&datadisc_usbd, &datadisc_lang);
  if (!err) {
    err = usbd_add_descriptor(&datadisc_usbd, &datadisc_mfr);
  }
  if (!err) {
    err = usbd_add_descriptor(&datadisc_usbd, &datadisc_product);
  }
  if (!err) {
    err = usbd_add_configuration(&datadisc_usbd, USBD_SPEED_FS, &datadisc_fs_config);
  }
  if (!err) {
    err = usbd_register_all_classes(&datadisc_usbd, USBD_SPEED_FS, 1, NULL);
  }
  if (!err) {
    usbd_device_set_code_triple(&datadisc_usbd, USBD_SPEED_FS, 0, 0, 0);
    usbd_self_powered(&datadisc_usbd, true);
    err = usbd_msg_register_cb(&datadisc_usbd, usb_msg_cb);
  }
  if (!err) {
    err = usbd_init(&datadisc_usbd);
  }

  usb_ready = (err == 0);
  return err;
}

/* Show the USB drive to the host (connect) or take it away (disconnect). */
static void usb_drive_set(bool on) {
  int err;

  if (!usb_ready) {
    return;
  }

  err = on ? usbd_enable(&datadisc_usbd) : usbd_disable(&datadisc_usbd);
  if (err && err != -EALREADY) {
    LOG_ERR("Failed to %s USB: %d", on ? "enable" : "disable", err);
  }
}

static void erase_storage(void) {
  int err;

  log_download_set_busy(true);
  set_state(ERASE);

  // Make sure the host is not using the drive while it is erased
  usb_drive_set(false);
  k_msleep(500);

  // Unmount before erasing so the file system is recreated cleanly
  err = fs_unmount(&fs_mnt);
  if (err < 0) {
    LOG_WRN("Unmount before erase failed: %d", err);
  }
  setup_disk(true);
  write_pairing_file();

  usb_drive_set(usb_vbus_present());

  // Ignore anything requested while erasing, such as taps from handling
  k_msgq_purge(&state_evt_msgq);

  log_download_set_busy(false);
  set_state(IDLE);
}

int main(void) {

  int err;
  state_event_t evt;
  bool writer_busy = false;   // log writer has an open log
  bool start_pending = false; // start a new log once the writer is done
  bool vbus_present;          // USB power, as last seen by main()

  k_mutex_lock(&init_mut, K_FOREVER);

  LOG_INF("Starting DataDisc v2\n");

  // Initialize the Bluetooth Subsystem
  datadisc_bt_init();

  // Initialize USB and mass storage
  setup_disk(IS_ENABLED(CONFIG_APP_WIPE_STORAGE));
  write_pairing_file();

  k_msleep(2);

  // Already plugged in at boot (e.g. just came from MCUboot's USB update
  // window): that is not a new plug-in, so don't reboot for it
  vbus_present = usb_vbus_present();

  err = usb_setup();
  if (err != 0) {
    // Keep running: logging works without USB
    LOG_ERR("Failed to set up USB: %d", err);
  } else {
    LOG_INF("USB mass storage setup complete.\n");
  }
  // The drive is only connected while USB power is present
  usb_drive_set(vbus_present || !usbd_can_detect_vbus(&datadisc_usbd));

  // Leave INIT and wake every thread waiting in wait_for_init()
  set_state(IDLE);
  k_condvar_broadcast(&init_cond);
  k_mutex_unlock(&init_mut);

  // Images installed over USB or Bluetooth start as a test, and MCUboot
  // rolls them back at the next reset unless confirmed. This one started,
  // so keep it.
  if (!boot_is_img_confirmed()) {
    err = boot_write_img_confirmed();
    if (err) {
      LOG_ERR("Failed to confirm firmware image: %d", err);
    } else {
      LOG_INF("Confirmed new firmware image");
    }
  }

  // Main loop: handle state change requests one at a time
  while (1) {

    k_msgq_get(&state_evt_msgq, &evt, K_FOREVER);

    switch (evt.type) {
    case EVT_START_LOG:
      if (get_state() == LOG) {
        break;
      }
      if (get_state() != IDLE) {
        LOG_WRN("Can't start a log in state %s", state_strings[get_state()]);
        break;
      }
      if (writer_busy) {
        // Previous log is still being written out
        start_pending = true;
        break;
      }
      writer_busy = true;
      log_download_set_busy(true);
      still_detection_reset();
      set_state(LOG);
      k_sem_give(&log_start_sem);
      break;

    case EVT_STOP_LOG:
      start_pending = false;
      if (get_state() == LOG) {
        // The writer drains its queue, closes the file and posts EVT_LOG_CLOSED
        set_state(IDLE);
      }
      break;

    case EVT_LOG_CLOSED:
      writer_busy = false;
      log_download_set_busy(false);
      // The writer may stop on its own (storage full, write error)
      if (get_state() == LOG) {
        set_state(IDLE);
      }
      if (start_pending) {
        start_pending = false;
        post_event(EVT_START_LOG, LOG);
      }
      break;

    case EVT_ERASE:
      if (get_state() != IDLE || writer_busy) {
        LOG_WRN("Can't erase while logging");
        break;
      }
      erase_storage();
      break;

    case EVT_SET_STATE:
      if (evt.state == IDLE) {
        // Back to IDLE from anywhere main() is not busy in; ends a log
        start_pending = false;
        set_state(IDLE);
        break;
      }
      // States with no special handling yet (DUMP, SLEEP), only from IDLE
      if (get_state() != IDLE || writer_busy ||
          (evt.state != DUMP && evt.state != SLEEP)) {
        LOG_WRN("Can't change to %s from %s", state_strings[evt.state],
                state_strings[get_state()]);
        break;
      }
      set_state((Machine_State)evt.state);
      break;

    case EVT_USB_POWER: {
      bool vbus_now = usb_vbus_present();
      bool plugged_in = vbus_now && !vbus_present;

      vbus_present = vbus_now;
      if (!plugged_in) {
        if (!vbus_now) {
          usb_drive_set(false);
        }
        break;
      }
      if (get_state() != IDLE || writer_busy) {
        LOG_INF("USB connected while busy: not rebooting for USB update");
        usb_drive_set(true);
        break;
      }
      // MCUboot offers a USB firmware update for a few seconds after
      // every reset, then starts this app again
      LOG_INF("USB connected: rebooting so MCUboot can offer a USB update");
      k_msleep(100);  // let the log message out
      sys_reboot(SYS_REBOOT_COLD);
      break;
    }

    default:
      LOG_WRN("Unknown state event %d", evt.type);
      break;
    }
  }
}
