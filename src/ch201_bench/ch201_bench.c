/*
 * Copyright (c) 2026 Griffin Adams
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * CH201 bench check (CONFIG_DATADISC_CH201_BENCH).
 *
 * Starts the downward-facing CH201 (src/ch201/ch201_dev.c) in free-run mode
 * and prints ranges over RTT instead of logging them, to check the chip and
 * its settings against a tape measure. Logging of ranges is off in this
 * build (CONFIG_DATADISC_CH201_LOG depends on the bench being off).
 *
 * The raw time of flight and amplitude are printed with each range, and the
 * number of INT pulses since the last line shows the measurement rate.
 */

#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "ch201_dev.h"

LOG_MODULE_REGISTER(ch201_bench, LOG_LEVEL_INF);

#define INT_COUNT_MAX 1000

static struct gpio_callback int_cb;
static atomic_t int_count;

static void int_isr(const struct device *port, struct gpio_callback *cb, uint32_t pins) {
  /* A runaway rate would starve the bench thread: stop counting */
  if (atomic_inc(&int_count) >= INT_COUNT_MAX) {
    gpio_pin_interrupt_configure_dt(ch201_dev_int_pin(), GPIO_INT_DISABLE);
  }
}

static void bench_main(void *p1, void *p2, void *p3) {
  const struct gpio_dt_spec *int_pin = ch201_dev_int_pin();
  uint8_t regs[0x20];

  ARG_UNUSED(p1);
  ARG_UNUSED(p2);
  ARG_UNUSED(p3);

  LOG_INF("CH201 bench check");
  if (ch201_dev_init() || ch201_dev_freerun(true)) {
    LOG_ERR("CH201 start-up failed");
    return;
  }
  if (!ch201_dev_read_regs(0x00, regs, sizeof(regs))) {
    LOG_HEXDUMP_INF(regs, sizeof(regs), "Registers 0x00-0x1f");
  }

  /* The firmware raises INT at the end of each measurement: count them */
  gpio_init_callback(&int_cb, int_isr, BIT(int_pin->pin));
  gpio_add_callback(int_pin->port, &int_cb);
  gpio_pin_interrupt_configure_dt(int_pin, GPIO_INT_EDGE_TO_ACTIVE);

  while (true) {
    uint16_t tof = 0, amp = 0;
    atomic_val_t meas = atomic_clear(&int_count);
    int err = ch201_dev_read(&tof, &amp);

    if (meas >= INT_COUNT_MAX) {
      LOG_WRN("INT fired %ld+ times in %d ms: counting stopped", (long)meas,
              CONFIG_DATADISC_CH201_BENCH_PRINT_MS);
    }
    if (err) {
      LOG_WRN("Read failed (%d)", err);
    } else if (tof == CH201_TOF_NO_TARGET) {
      LOG_INF("no target (amplitude %u, %ld INT)", amp, (long)meas);
    } else {
      int32_t r10 = (int32_t)(ch201_dev_range_mm(tof) * 10.0f);

      LOG_INF("range %d.%d mm (tof %u, amplitude %u, %ld INT)", r10 / 10, r10 % 10, tof, amp,
              (long)meas);
    }
    k_msleep(CONFIG_DATADISC_CH201_BENCH_PRINT_MS);
  }
}

K_THREAD_DEFINE(ch201_bench, 2048, bench_main, NULL, NULL, NULL, 10, 0, 3000);
