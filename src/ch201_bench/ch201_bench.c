/*
 * Copyright (c) 2026 Griffin Adams
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * CH201 bench check (CONFIG_DATADISC_CH201_BENCH).
 *
 * Programs TDK's GPR-STR firmware into the downward-facing CH201, runs it in
 * free-run mode and prints ranges over RTT, to find out whether the chip
 * works and gives sensible distances before a real driver is written. It
 * doesn't touch logging, storage or Bluetooth.
 *
 * The start-up follows TDK SonicLib's sequence for CH101/CH201:
 *   1. PROG high: the chip answers on its programming interface (0x45).
 *   2. Reset and halt its CPU, read the ping register.
 *   3. Write the RAM init block, the firmware text (from 0xF800) and the
 *      interrupt vectors (top 32 bytes of program memory); read them back.
 *   4. Reset and halt again, set its application I2C address, pulse the
 *      charge pumps, start the CPU, PROG low.
 *   5. Wait for the frequency lock, then calibrate its clock: hold INT high
 *      for about 100 ms and read how many ticks it counted.
 *   6. Set the maximum range and the measurement interval, start free-run.
 *
 * Every step logs what it read, so a failure shows where it stopped. The
 * range conversion is SonicLib's; the raw time of flight, scale factor and
 * calibration count are printed too, so the scale can be checked against a
 * tape measure.
 */

#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "ch201_gprstr.h"

LOG_MODULE_REGISTER(ch201_bench, LOG_LEVEL_INF);

#define PROG_NODE DT_CHILD(DT_NODELABEL(i2c3), ch201_prog_45)
#define APP_NODE  DT_CHILD(DT_NODELABEL(i2c3), ch201_app_29)

#define PROG_ADDR DT_REG_ADDR(PROG_NODE)
#define APP_ADDR  DT_REG_ADDR(APP_NODE)

/* Programming interface registers (SonicLib ch_driver.h) */
#define PROG_REG_PING 0x00
#define PROG_REG_ADDR 0x05
#define PROG_REG_DATA 0x06
#define PROG_REG_CNT  0x07
#define PROG_REG_CPU  0x42
#define PROG_REG_CTL  0x44
#define PROG_REG_IS_8BIT(reg) (((reg) & 0x40) != 0)

#define PROG_CPU_RESET    0x40
#define PROG_CPU_HALT     0x11 /* halt, watchdog off */
#define PROG_CPU_RUN      0x02 /* leave programming mode and run */
#define PROG_CTL_WRITE    0x03 /* single 16-bit write; | 0x08 for one byte */
#define PROG_CTL_BYTE     0x08
#define PROG_BURST_WRITE  0x0B
#define PROG_BURST_READ   0x09
#define PROG_XFER_MAX     256

/* Device memory addresses (SonicLib) */
#define MEM_PROG_START    0xF800 /* CH201 program memory, 2048 bytes */
#define MEM_PROG_SIZE     2048
#define MEM_I2C_ADDR      0x01C5
#define MEM_PMUT_CNTRL4   0x01A6
#define PMUT_HVVSS_FON    0x0200
#define PMUT_HVVDD_FON    0x0400

#define READY_FREQ_LOCKED 0x02
#define MODE_FREERUN      0x02
#define TOF_NO_TARGET     0xFFFF
#define SPEED_OF_SOUND_MPS 343
#define CAL_PULSE_MS      100
#define LOCK_TIMEOUT_MS   100
#define CAL_SETTLE_MS     10
#define INT_COUNT_MAX     1000
/* CH201 counts samples in pairs: MAX_RANGE holds half of CH201_GPRSTR_MAX_SAMPLES */
#define MAX_RANGE_REG_MAX (CH201_GPRSTR_MAX_SAMPLES / 2)

extern const unsigned char ch201_gprstr_fw_text[];
extern const unsigned char ch201_gprstr_fw_vec[];

static const struct device *const i2c = DEVICE_DT_GET(DT_NODELABEL(i2c3));
static const struct gpio_dt_spec prog_pin = GPIO_DT_SPEC_GET(PROG_NODE, wakeup_gpios);
static const struct gpio_dt_spec int_pin = GPIO_DT_SPEC_GET(APP_NODE, irq_gpios);

static uint8_t verify_buf[PROG_XFER_MAX];
static uint8_t write_buf[PROG_XFER_MAX];
static struct gpio_callback int_cb;
static atomic_t int_count;

static void int_isr(const struct device *port, struct gpio_callback *cb, uint32_t pins) {
  /* A runaway rate would starve the bench thread: stop counting */
  if (atomic_inc(&int_count) >= INT_COUNT_MAX) {
    gpio_pin_interrupt_configure_dt(&int_pin, GPIO_INT_DISABLE);
  }
}

/* ---- Programming interface (PROG high, address 0x45) ---- */

static int prog_write(uint8_t reg, uint16_t val) {
  uint8_t buf[3] = {0x80 | reg, val & 0xFF, val >> 8};

  return i2c_write(i2c, buf, PROG_REG_IS_8BIT(reg) ? 2 : 3, PROG_ADDR);
}

static int prog_read(uint8_t reg, uint16_t *val) {
  uint8_t addr = reg & 0x7F;
  uint8_t buf[2] = {0};
  size_t len = PROG_REG_IS_8BIT(reg) ? 1 : 2;
  int err = i2c_write(i2c, &addr, 1, PROG_ADDR);

  if (!err) {
    err = i2c_read(i2c, buf, len, PROG_ADDR);
  }
  *val = buf[0] | (len == 2 ? buf[1] << 8 : 0);
  return err;
}

static int prog_mem_write(uint16_t addr, const uint8_t *data, size_t len) {
  int err = prog_write(PROG_REG_ADDR, addr);

  if (err) {
    return err;
  }
  if (len == 1 || (len == 2 && !(addr & 1))) {
    err = prog_write(PROG_REG_DATA, data[0] | (len == 2 ? data[1] << 8 : 0));
    if (!err) {
      err = prog_write(PROG_REG_CTL, PROG_CTL_WRITE | (len == 1 ? PROG_CTL_BYTE : 0));
    }
    return err;
  }

  const uint8_t burst[2] = {0x80 | PROG_REG_CTL, PROG_BURST_WRITE};

  err = prog_write(PROG_REG_CNT, len - 1);
  if (!err) {
    err = i2c_write(i2c, burst, sizeof(burst), PROG_ADDR);
  }
  if (!err) {
    /* TWIM DMA can't read flash, and the firmware arrays are const: send from RAM */
    memcpy(write_buf, data, len);
    err = i2c_write(i2c, write_buf, len, PROG_ADDR);
  }
  return err;
}

static int prog_mem_read(uint16_t addr, uint8_t *data, size_t len) {
  const uint8_t burst[2] = {0x80 | PROG_REG_CTL, PROG_BURST_READ};
  int err = prog_write(PROG_REG_ADDR, addr);

  if (!err) {
    err = prog_write(PROG_REG_CNT, len - 1);
  }
  if (!err) {
    err = i2c_write(i2c, burst, sizeof(burst), PROG_ADDR);
  }
  if (!err) {
    err = i2c_read(i2c, data, len, PROG_ADDR);
  }
  return err;
}

static int prog_mem_write16(uint16_t addr, uint16_t val) {
  uint8_t buf[2] = {val & 0xFF, val >> 8};

  return prog_mem_write(addr, buf, 2);
}

static int reset_and_halt(void) {
  int err = prog_write(PROG_REG_CPU, PROG_CPU_RESET);

  return err ? err : prog_write(PROG_REG_CPU, PROG_CPU_HALT);
}

/* Writes a block in transfers of at most PROG_XFER_MAX, then reads it back */
static int load_block(const char *what, uint16_t addr, const uint8_t *data, size_t len) {
  size_t mismatches = 0;
  int err;

  for (size_t off = 0; off < len; off += PROG_XFER_MAX) {
    size_t n = MIN(PROG_XFER_MAX, len - off);

    err = prog_mem_write(addr + off, data + off, n);
    if (err) {
      LOG_ERR("%s: write at 0x%04x failed (%d)", what, addr + off, err);
      return err;
    }
  }

  for (size_t off = 0; off < len; off += PROG_XFER_MAX) {
    size_t n = MIN(PROG_XFER_MAX, len - off);

    err = prog_mem_read(addr + off, verify_buf, n);
    if (err) {
      LOG_WRN("%s: read-back at 0x%04x failed (%d)", what, addr + off, err);
      return 0;
    }
    for (size_t i = 0; i < n; i++) {
      if (verify_buf[i] != data[off + i] && mismatches++ == 0) {
        LOG_WRN("%s: first mismatch at 0x%04x: wrote 0x%02x, read 0x%02x", what,
                addr + off + i, data[off + i], verify_buf[i]);
      }
    }
  }
  LOG_INF("%s: %u bytes at 0x%04x, %u differ on read-back", what, len, addr, mismatches);
  return 0;
}

static int program_chip(void) {
  uint16_t ping = 0;
  uint8_t app_addr = APP_ADDR;
  uint8_t probe;
  int err;

  // Before programming, nothing should answer on the application address
  err = i2c_read(i2c, &probe, 1, APP_ADDR);
  LOG_INF("Application address 0x%02x before programming: %s", APP_ADDR,
          err ? "no answer (expected)" : "answers");

  gpio_pin_set_dt(&prog_pin, 1);
  k_msleep(1);

  err = reset_and_halt();
  if (err) {
    LOG_ERR("No answer on the programming address 0x%02x (%d): chip missing, "
            "unpowered or PROG not reaching it", PROG_ADDR, err);
    goto out;
  }
  err = prog_read(PROG_REG_PING, &ping);
  LOG_INF("Programming interface answers; ping register 0x%04x (err %d)", ping, err);

  err = load_block("RAM init", get_ch201_gprstr_fw_ram_init_addr(),
                   get_ram_ch201_gprstr_init_ptr(), get_ch201_gprstr_fw_ram_init_size());
  if (!err) {
    err = load_block("Firmware", MEM_PROG_START, ch201_gprstr_fw_text,
                     ch201_gprstr_text_size);
  }
  if (!err) {
    err = load_block("Vectors", MEM_PROG_START + MEM_PROG_SIZE - ch201_gprstr_vec_size,
                     ch201_gprstr_fw_vec, ch201_gprstr_vec_size);
  }
  if (!err) {
    err = reset_and_halt();
  }
  if (!err) {
    err = prog_mem_write(MEM_I2C_ADDR, &app_addr, 1);
  }
  if (!err) {
    // Charge pumps, as SonicLib does before the first run
    err = prog_mem_write16(MEM_PMUT_CNTRL4, PMUT_HVVSS_FON);
    k_msleep(5);
    err |= prog_mem_write16(MEM_PMUT_CNTRL4, PMUT_HVVSS_FON | PMUT_HVVDD_FON);
    k_msleep(5);
    err |= prog_mem_write16(MEM_PMUT_CNTRL4, 0);
  }
  if (!err) {
    err = prog_write(PROG_REG_CPU, PROG_CPU_RUN);
  }
  if (err) {
    LOG_ERR("Programming failed (%d)", err);
  } else {
    LOG_INF("Firmware %s loaded and started", ch201_gprstr_version);
  }

out:
  gpio_pin_set_dt(&prog_pin, 0);
  return err;
}

/* ---- Application interface (firmware running) ---- */

static int app_read(uint8_t reg, uint8_t *buf, size_t len) {
  return i2c_write_read(i2c, APP_ADDR, &reg, 1, buf, len);
}

static int app_read8(uint8_t reg, uint8_t *val) {
  return app_read(reg, val, 1);
}

static int app_read16(uint8_t reg, uint16_t *val) {
  uint8_t buf[2] = {0};
  int err = app_read(reg, buf, 2);

  *val = buf[0] | buf[1] << 8;
  return err;
}

/* Reads a write back and warns if it didn't land */
static void check_write(uint8_t reg, uint16_t val, size_t len, int err) {
  uint8_t buf[2] = {0};
  int rerr = app_read(reg, buf, len);
  uint16_t got = buf[0] | (len == 2 ? buf[1] << 8 : 0);

  if (err || rerr || got != val) {
    LOG_WRN("Write 0x%02x = %u: err %d, read back %u (err %d)", reg, val, err, got, rerr);
  }
}

/*
 * Application-mode writes carry a byte count before the data (as SonicLib's chdrv_write_byte
 * does). Without it the chip takes the value as the count and the write doesn't land.
 */
static int app_write8(uint8_t reg, uint8_t val) {
  uint8_t buf[3] = {reg, 1, val};
  int err = i2c_write(i2c, buf, sizeof(buf), APP_ADDR);

  check_write(reg, val, 1, err);
  return err;
}

static int app_write16(uint8_t reg, uint16_t val) {
  uint8_t buf[4] = {reg, 2, val & 0xFF, val >> 8};
  int err = i2c_write(i2c, buf, sizeof(buf), APP_ADDR);

  check_write(reg, val, 2, err);
  return err;
}

static bool wait_for_lock(void) {
  uint8_t ready = 0;

  for (int ms = 0; ms <= LOCK_TIMEOUT_MS; ms += 10) {
    if (app_read8(CH201_GPRSTR_REG_READY, &ready) == 0 && (ready & READY_FREQ_LOCKED)) {
      LOG_INF("Frequency locked after about %d ms (ready 0x%02x)", ms, ready);
      return true;
    }
    k_msleep(10);
  }
  LOG_WRN("No frequency lock within %d ms (ready 0x%02x); carrying on", LOCK_TIMEOUT_MS, ready);
  return false;
}

/* Holds INT high for about CAL_PULSE_MS; returns the measured length in us */
static uint32_t calibrate_clock(uint16_t *cal_result) {
  uint32_t start, cycles;
  int level;

  /* Input buffer kept connected so the line can be checked at the end of the pulse */
  gpio_pin_configure_dt(&int_pin, GPIO_OUTPUT_INACTIVE | GPIO_INPUT);
  app_write8(CH201_GPRSTR_REG_CAL_TRIG, 0);
  k_msleep(10);

  start = k_cycle_get_32();
  gpio_pin_set_dt(&int_pin, 1);
  k_msleep(CAL_PULSE_MS);
  level = gpio_pin_get_raw(int_pin.port, int_pin.pin);
  gpio_pin_set_dt(&int_pin, 0);
  cycles = k_cycle_get_32() - start;
  if (level != 1) {
    LOG_WRN("INT read %d at the end of the calibration pulse: something holds it low", level);
  }

  k_busy_wait(100);
  gpio_pin_configure_dt(&int_pin, GPIO_INPUT);

  k_msleep(CAL_SETTLE_MS);
  app_read16(CH201_GPRSTR_REG_CAL_RESULT, cal_result);
  return k_cyc_to_us_near32(cycles);
}

static uint32_t div_ceil(uint64_t num, uint64_t den) {
  return (num + den - 1) / den;
}

/* One-way range in 1/32 mm (SonicLib's conversion), or 0 for no target */
static uint32_t tof_to_range_x32(uint16_t tof, uint16_t tof_sf, uint16_t cal, uint32_t pulse_us) {
  uint64_t den = ((uint64_t)cal * tof_sf) >> 11;

  if (tof == TOF_NO_TARGET || den == 0) {
    return 0;
  }
  // Round trip, doubled for the CH201's paired samples, then halved for one way
  return (uint64_t)SPEED_OF_SOUND_MPS * pulse_us * tof * 2 / 1000 / den / 2;
}

static void bench_main(void *p1, void *p2, void *p3) {
  uint16_t cal = 0, tof_sf = 0;
  uint8_t rxlen = 0, str_range = 0, max_range;
  uint32_t pulse_us;

  ARG_UNUSED(p1);
  ARG_UNUSED(p2);
  ARG_UNUSED(p3);

  if (!device_is_ready(i2c) || !gpio_is_ready_dt(&prog_pin) || !gpio_is_ready_dt(&int_pin)) {
    LOG_ERR("I2C bus or GPIOs not ready");
    return;
  }
  gpio_pin_configure_dt(&prog_pin, GPIO_OUTPUT_INACTIVE);
  gpio_pin_configure_dt(&int_pin, GPIO_INPUT);

  LOG_INF("CH201 bench check: PROG P%d.%02d, INT P%d.%02d, addresses 0x%02x/0x%02x",
          prog_pin.port == DEVICE_DT_GET(DT_NODELABEL(gpio1)), prog_pin.pin,
          int_pin.port == DEVICE_DT_GET(DT_NODELABEL(gpio1)), int_pin.pin,
          PROG_ADDR, APP_ADDR);

  if (program_chip()) {
    return;
  }
  k_msleep(1);

  uint8_t probe;

  if (app_read8(CH201_GPRSTR_REG_READY, &probe)) {
    LOG_ERR("Firmware doesn't answer on 0x%02x after programming", APP_ADDR);
    return;
  }

  wait_for_lock();

  pulse_us = calibrate_clock(&cal);
  app_read16(CH201_GPRSTR_REG_TOF_SF, &tof_sf);
  LOG_INF("Clock calibration: %u ticks in %u us; TOF scale factor %u", cal, pulse_us, tof_sf);
  if (cal == 0 || tof_sf == 0) {
    LOG_ERR("Calibration or scale factor is 0: ranges can't be converted");
  }

  // Maximum range: SonicLib's mm-to-samples conversion for the CH201
  uint32_t n = div_ceil((uint64_t)cal * tof_sf, 0x4000);
  uint32_t samples = div_ceil((uint64_t)n * CONFIG_DATADISC_CH201_BENCH_MAX_RANGE_MM * 1000,
                              (uint64_t)pulse_us * SPEED_OF_SOUND_MPS);

  app_read8(CH201_GPRSTR_REG_LOW_GAIN_RXLEN, &rxlen);
  max_range = CLAMP(samples, rxlen + 1, MAX_RANGE_REG_MAX);
  app_write8(CH201_GPRSTR_REG_MAX_RANGE, max_range);

  // Static target rejection would hide the floor at a fixed height
  app_read8(CH201_GPRSTR_REG_STAT_RANGE, &str_range);
  // The register holds half the sample count, as in SonicLib's set_static_range
  uint8_t str_reg = MAX(CONFIG_DATADISC_CH201_BENCH_STR_SAMPLES, CH201_GPRSTR_MIN_STR_SAMPLES) / 2;
  app_write8(CH201_GPRSTR_REG_STAT_RANGE, str_reg);
  app_write8(CH201_GPRSTR_REG_STAT_COEFF, CH201_GPRSTR_STAT_COEFF_DEFAULT);
  LOG_INF("Max range %d mm -> register %u (low-gain rx %u); static rejection register %u -> %u "
          "(%u samples, about %u mm)",
          CONFIG_DATADISC_CH201_BENCH_MAX_RANGE_MM, max_range, rxlen, str_range,
          str_reg, str_reg * 2,
          str_reg * CONFIG_DATADISC_CH201_BENCH_MAX_RANGE_MM / max_range);

  uint16_t th0 = 0, th1 = 0;
  app_read16(CH201_GPRSTR_REG_THRESH_0, &th0);
  app_read16(CH201_GPRSTR_REG_THRESH_1, &th1);
  if (CONFIG_DATADISC_CH201_BENCH_THRESHOLD > 0) {
    app_write16(CH201_GPRSTR_REG_THRESH_0, CONFIG_DATADISC_CH201_BENCH_THRESHOLD);
    app_write16(CH201_GPRSTR_REG_THRESH_1, CONFIG_DATADISC_CH201_BENCH_THRESHOLD);
    LOG_INF("Thresholds %u/%u -> %d", th0, th1, CONFIG_DATADISC_CH201_BENCH_THRESHOLD);
  } else {
    LOG_INF("Thresholds %u/%u (firmware defaults)", th0, th1);
  }

  // Free-run interval in RTC ticks, split into PERIOD x TICK_INTERVAL
  uint32_t ticks = (uint64_t)cal * CONFIG_DATADISC_CH201_BENCH_INTERVAL_MS * 1000 / pulse_us;
  uint32_t period = ticks / 2048 + 1;
  uint32_t tick_interval = ticks / period;

  app_write8(CH201_GPRSTR_REG_PERIOD, period);
  app_write16(CH201_GPRSTR_REG_TICK_INTERVAL, tick_interval);
  app_write8(CH201_GPRSTR_REG_OPMODE, MODE_FREERUN);
  LOG_INF("Free-run every %d ms (period %u x %u ticks). Ranges follow:",
          CONFIG_DATADISC_CH201_BENCH_INTERVAL_MS, period, tick_interval);

  uint8_t regs[0x20];

  if (!app_read(0x00, regs, sizeof(regs))) {
    LOG_HEXDUMP_INF(regs, sizeof(regs), "Registers 0x00-0x1f");
  }

  /* The firmware raises INT at the end of each measurement: count them */
  gpio_init_callback(&int_cb, int_isr, BIT(int_pin.pin));
  gpio_add_callback(int_pin.port, &int_cb);
  gpio_pin_interrupt_configure_dt(&int_pin, GPIO_INT_EDGE_TO_ACTIVE);

  while (true) {
    uint16_t tof = 0, amp = 0;
    atomic_val_t meas = atomic_clear(&int_count);
    int err = app_read16(CH201_GPRSTR_REG_TOF, &tof);

    err |= app_read16(CH201_GPRSTR_REG_AMPLITUDE, &amp);
    if (meas >= INT_COUNT_MAX) {
      LOG_WRN("INT fired %ld+ times in %d ms: counting stopped", (long)meas,
              CONFIG_DATADISC_CH201_BENCH_PRINT_MS);
    }
    if (err) {
      LOG_WRN("Read failed (%d)", err);
    } else {
      uint32_t r32 = tof_to_range_x32(tof, tof_sf, cal, pulse_us);

      if (r32 == 0) {
        LOG_INF("no target (tof 0x%04x, amplitude %u, %ld INT)", tof, amp, (long)meas);
      } else {
        LOG_INF("range %u.%u mm (tof %u, amplitude %u, %ld INT)", r32 / 32, (r32 % 32) * 10 / 32,
                tof, amp, (long)meas);
      }
    }
    k_msleep(CONFIG_DATADISC_CH201_BENCH_PRINT_MS);
  }
}

K_THREAD_DEFINE(ch201_bench, 2048, bench_main, NULL, NULL, NULL, 10, 0, 3000);
