/*
 * SPDX-FileCopyrightText: 2026 esp_cam_sensor_imx contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * DW9807 register map.
 *
 * Unlike the DW9714 - which takes a bare 16-bit word with the DAC code packed
 * into it - the DW9807 is a conventional 8-bit-address / 8-bit-value device.
 * The DAC is written as a single 3-byte transfer starting at the MSB register,
 * relying on the chip's address auto-increment, so that the 10-bit code lands
 * atomically. Writing MSB and LSB as two transfers would step the lens through
 * a bogus intermediate position on every move that crosses a 256-code boundary.
 */
#pragma once

#include <stdint.h>

#define BU64754_REG_ACTIVE     0x07
#define BU64754_ACTIVE_MODE	   0x8080
#define BU64754_POWER_DOWN     0x00

#define BU64754_REG_SERVE	  0xd9
#define BU64754_SERVE_ON	  0x0404

/* DAC code*/
#define BU64754_REG_POSITION   0x45


/* Time for the regulator to come up after CTL goes active, milliseconds. */
#define DW9807_POWER_UP_TIME_MS 2

/* How long to wait between busy-status polls, and how many polls to give up after. */
#define DW9807_BUSY_POLL_US     1000
#define DW9807_BUSY_POLL_MAX    10
