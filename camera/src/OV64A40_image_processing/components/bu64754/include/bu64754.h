/*
 * SPDX-FileCopyrightText: 2026 esp_cam_sensor_imx contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * BU64754 voice-coil-motor (VCM) autofocus actuator.
 *
 */
#pragma once

#include "esp_cam_motor.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 7-bit SCCB address. */
#define BU64754_SCCB_ADDR        0x76

/*
 * 10-bit DAC, so the electrical range is 0..1023. Only part of that range moves
 * the lens through real focus distances - see CONFIG_CAM_MOTOR_BU64754_*_POS
 * and the note in dw9807.c about calibrating it.
 */
#define BU64754_MAX_DAC_CODE     1023

/**
 * @brief Detect and initialise a DW9807 on the given SCCB bus.
 *
 * Normally you do not call this: with CONFIG_CAM_MOTOR_BU64754_AUTO_DETECT set,
 * esp_video probes for it during esp_video_init() when the init config carries
 * a `cam_motor` entry and ESP_VIDEO_INIT_FLAGS_MOTOR.
 *
 * @param config Motor configuration; only `sccb_handle` is required, the pin
 *               fields may all be -1 (they are on the Pi 15-pin CSI connector).
 *
 * @return Motor device handle on success, NULL if no DW9807 answered.
 */
esp_cam_motor_device_t *bu64754_detect(esp_cam_motor_config_t *config);

#ifdef __cplusplus
}
#endif
