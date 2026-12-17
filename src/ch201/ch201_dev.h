/*
 * Copyright (c) 2026 Griffin Adams
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * The downward-facing CH201 ultrasonic rangefinder, running TDK's GPR-STR
 * firmware. Used by the logger (main.c) and the bench check.
 */

#ifndef DATADISC_CH201_DEV_H_
#define DATADISC_CH201_DEV_H_

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/drivers/gpio.h>

/* TOF register value when nothing crossed the threshold */
#define CH201_TOF_NO_TARGET 0xFFFF

/*
 * Program the firmware, wait for the frequency lock, calibrate the clock and
 * write the Kconfig settings (CONFIG_DATADISC_CH201_*). Leaves the chip idle.
 * Takes about 0.7 s; only uses the CH201's own I2C bus and GPIOs.
 */
int ch201_dev_init(void);

/* Start (true) or stop measuring in free-run mode. INT pulses after each one. */
int ch201_dev_freerun(bool on);

/* Read the last measurement */
int ch201_dev_read(uint16_t *tof, uint16_t *amplitude);

/* One-way range in mm (SonicLib's conversion, uncorrected); NAN for no target */
float ch201_dev_range_mm(uint16_t tof);

/* Read raw registers of the running firmware */
int ch201_dev_read_regs(uint8_t reg, uint8_t *buf, size_t len);

/* The INT line: the firmware pulses it high at the end of each measurement */
const struct gpio_dt_spec *ch201_dev_int_pin(void);

#endif /* DATADISC_CH201_DEV_H_ */
