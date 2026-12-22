/*
 * SPDX-FileCopyrightText: 2026 esp_cam_sensor_imx contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Dongwoon DW9807 VCM autofocus actuator - the lens driver on the Raspberry Pi
 * Camera Module 3 (IMX708), at I2C 0x76.
 *
 * Structured against the esp_cam_sensor "motor" contract, which esp_video wires
 * up like this:
 *
 *   esp_ipa AF unit  --focus_pos-->  esp_video ISP pipeline
 *        ^                                    |
 *        |                            V4L2_CID_FOCUS_ABSOLUTE
 *   ISP AF statistics                         v
 *   (definition per window)  <---  this driver  --->  BU64754 DAC
 *
 * The AF algorithm is closed-loop contrast detection: it moves the lens, reads
 * back the ISP's "definition" (edge energy) statistic for the AF windows, and
 * hill-climbs. The windows, scan range and restart thresholds are configured in
 * the sensor's IPA JSON under "af"; everything below is just the actuator.
 *
 * PDAF is not involved - the IMX708's phase-detect pixels are not exposed
 * through this path.
 */
#include <string.h>
#include <inttypes.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "esp_sccb_intf.h"
#include "esp_cam_motor.h"
#include "esp_cam_motor_detect.h"
#include "bu64754_settings.h"
#include "bu64754.h"

static const char *TAG = "bu64754";

#define BU64754_MIN_POS          0
#define BU64754_MAX_POS          BU64754_MAX_DAC_CODE

#define BU64754_INIT_POS         CONFIG_CAM_MOTOR_BU64754_INIT_POS
#define BU64754_PERIOD_IN_US     CONFIG_CAM_MOTOR_BU64754_PERIOD_US

static esp_err_t bu64754_write_reg(esp_sccb_io_handle_t sccb_handle, uint8_t reg, uint16_t val)
{
    return esp_sccb_transmit_reg_a8v16(sccb_handle, reg, val);
}

static esp_err_t bu64754_read_reg(esp_sccb_io_handle_t sccb_handle, uint8_t reg, uint16_t *val)
{
    return esp_sccb_transmit_receive_reg_a8v16(sccb_handle, reg, val);
}

/* Move the lens. pos is a raw DAC code, clamped to the electrical range. */
static esp_err_t bu64754_set_pos_code(esp_cam_motor_device_t *dev, uint16_t pos)
{
    esp_err_t ret;

    pos &= BU64754_MAX_DAC_CODE;
    ret = esp_sccb_transmit_reg_a8v16(dev->sccb_handle, BU64754_REG_POSITION, pos);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "failed to write DAC code %d", pos);
        return ESP_CAM_MOTOR_ERR_FAILED_SET_POS;
    }

    /*
     * The write has been accepted, but the lens has not arrived yet. Record when
     * the move started; the ISP pipeline reads this back through
     * V4L2_CID_MOTOR_START_TIME and combines it with the format's step period to
     * decide when the AF statistics for the new position are trustworthy.
     * Reading definition from a frame captured mid-flight is what makes a
     * contrast-AF search wander.
     */
    dev->current_position = pos;
    dev->moving_start_time = esp_timer_get_time();

    return ESP_OK;
}

static esp_err_t bu64754_active(esp_cam_motor_device_t *dev)
{
    esp_err_t ret = bu64754_write_reg(dev->sccb_handle, BU64754_REG_ACTIVE, BU64754_ACTIVE_MODE);
    ESP_RETURN_ON_ERROR(ret, TAG, "Failed to set active mode");

    ret = bu64754_write_reg(dev->sccb_handle, BU64754_REG_SERVE, BU64754_SERVE_ON);
    ESP_RETURN_ON_ERROR(ret, TAG, "Failed to enable serve");

    vTaskDelay(pdMS_TO_TICKS(DW9807_POWER_UP_TIME_MS));

    /* Coming out of power-down the DAC is zeroed, so restore where we were. */
    return bu64754_set_pos_code(dev, dev->current_position);
}

static esp_err_t bu64754_standby(esp_cam_motor_device_t *dev)
{
    esp_err_t ret = bu64754_write_reg(dev->sccb_handle, BU64754_REG_ACTIVE, BU64754_POWER_DOWN);
    ESP_RETURN_ON_ERROR(ret, TAG, "Failed to enter standby mode");
    return ret;
}

/*
 * A single working format.
 *
 * The DW9807 can also run its SAC (smooth actuator control) ring compensation
 * via the MODE and RESONANCE registers, which trades settling time against
 * overshoot - but the right resonance value is a property of this particular
 * lens assembly and is not published for the Camera Module 3. Linux's
 * dw9807-vcm driver leaves both registers at their reset defaults, so the
 * direct-drive path below is the configuration with known-good behaviour.
 * regs is empty for that reason, not by omission.
 */
static const esp_cam_motor_format_t bu64754_format_info[] = {
    {
        .name = "DIRECT_mode",
        .mode = ESP_CAM_MOTOR_DIRECT_MODE,
        .step_period = {
            /*
             * Time the AF algorithm should allow per DAC code of travel. The
             * DW9807 applies the code immediately; what actually takes time is
             * the lens settling on its spring, which is closer to constant than
             * proportional - so this is a linear approximation of a non-linear
             * thing. The default sizes it so a coarse scan step settles within
             * about one frame; raise it if the AF result comes out inconsistent
             * between runs on the same scene.
             */
            .period_in_us = BU64754_PERIOD_IN_US,
            .codes_per_step = 1,
        },
        .init_position = BU64754_INIT_POS,
        .regs = NULL,
        .regs_size = 0,
        .reserved = NULL,
    },
};

static esp_err_t bu64754_query_para_desc(esp_cam_motor_device_t *dev, esp_cam_motor_param_desc_t *qdesc)
{
    esp_err_t ret = ESP_OK;

    switch (qdesc->id) {
    case ESP_CAM_MOTOR_POSITION_CODE:
        qdesc->type = ESP_CAM_SENSOR_PARAM_TYPE_NUMBER;
        qdesc->number.minimum = BU64754_MIN_POS;
        qdesc->number.maximum = BU64754_MAX_POS;
        qdesc->number.step = 1;
        qdesc->default_value = BU64754_INIT_POS;
        break;
    case ESP_CAM_MOTOR_MOVING_START_TIME:
        qdesc->type = ESP_CAM_SENSOR_PARAM_TYPE_U8;
        qdesc->u8.size = sizeof(int64_t);
        break;
    default:
        ESP_LOGD(TAG, "id=%" PRIx32 " is not supported", qdesc->id);
        ret = ESP_ERR_INVALID_ARG;
        break;
    }

    return ret;
}

static esp_err_t bu64754_get_para_value(esp_cam_motor_device_t *dev, uint32_t id, void *arg, size_t size)
{
    esp_err_t ret = ESP_OK;

    switch (id) {
    case ESP_CAM_MOTOR_POSITION_CODE:
        /*
         * esp_video hands us &v4l2_ext_control.value - an int32_t - for every
         * NUMBER-typed control. Write the whole width: filling only 16 bits
         * leaves the top half of the caller's int holding whatever was there.
         */
        ESP_RETURN_ON_FALSE(arg && size >= sizeof(int32_t), ESP_ERR_INVALID_ARG, TAG, "para size err");
        *(int32_t *)arg = dev->current_position;
        break;
    case ESP_CAM_MOTOR_MOVING_START_TIME:
        ESP_RETURN_ON_FALSE(arg && size == sizeof(int64_t), ESP_ERR_INVALID_ARG, TAG, "para size err");
        *(int64_t *)arg = dev->moving_start_time;
        break;
    default:
        ret = ESP_ERR_NOT_SUPPORTED;
        break;
    }

    return ret;
}

static esp_err_t bu64754_set_para_value(esp_cam_motor_device_t *dev, uint32_t id, const void *arg, size_t size)
{
    esp_err_t ret = ESP_OK;

    switch (id) {
    case ESP_CAM_MOTOR_POSITION_CODE:
        ESP_RETURN_ON_FALSE(arg && size >= sizeof(int32_t), ESP_ERR_INVALID_ARG, TAG, "para size err");
        ret = bu64754_set_pos_code(dev, *(const int32_t *)arg);
        break;
    default:
        ESP_LOGE(TAG, "set id=%" PRIx32 " is not supported", id);
        ret = ESP_ERR_INVALID_ARG;
        break;
    }

    return ret;
}

static esp_err_t bu64754_query_support_formats(esp_cam_motor_device_t *dev, esp_cam_motor_fmt_array_t *formats)
{
    ESP_CAM_SENSOR_NULL_POINTER_CHECK(TAG, dev);
    ESP_CAM_SENSOR_NULL_POINTER_CHECK(TAG, formats);

    formats->count = ARRAY_SIZE(bu64754_format_info);
    formats->fmt_array = &bu64754_format_info[0];

    return ESP_OK;
}

static esp_err_t bu64754_set_format(esp_cam_motor_device_t *dev, const esp_cam_motor_format_t *format)
{
    ESP_CAM_SENSOR_NULL_POINTER_CHECK(TAG, dev);

    if (format == NULL) {
        format = &bu64754_format_info[0];
    }

    dev->cur_format = format;

    if (bu64754_set_pos_code(dev, format->init_position) != ESP_OK) {
        ESP_LOGE(TAG, "failed to move to init position %d", format->init_position);
        return ESP_CAM_MOTOR_ERR_FAILED_SET_FORMAT;
    }

    return ESP_OK;
}

static esp_err_t bu64754_get_format(esp_cam_motor_device_t *dev, esp_cam_motor_format_t *format)
{
    ESP_CAM_SENSOR_NULL_POINTER_CHECK(TAG, dev);
    ESP_CAM_SENSOR_NULL_POINTER_CHECK(TAG, format);

    if (dev->cur_format == NULL) {
        return ESP_FAIL;
    }
    memcpy(format, dev->cur_format, sizeof(esp_cam_motor_format_t));

    return ESP_OK;
}

static esp_err_t dw9807_hw_power_on(esp_cam_motor_device_t *dev, bool en)
{
    /*
     * The Pi 15-pin CSI connector routes no power-down line to the host, so on
     * this board pwdn_pin is -1 and the VCM is simply always powered. Kept for
     * boards that do wire it.
     */
    if (dev->pwdn_pin >= 0) {
        gpio_config_t conf = {
            .pin_bit_mask = 1ULL << dev->pwdn_pin,
            .mode = GPIO_MODE_OUTPUT,
        };
        gpio_config(&conf);
        gpio_set_level(dev->pwdn_pin, en ? 1 : 0);
        vTaskDelay(pdMS_TO_TICKS(DW9807_POWER_UP_TIME_MS));
    }

    return ESP_OK;
}

static esp_err_t bu64754_priv_ioctl(esp_cam_motor_device_t *dev, uint32_t cmd, void *arg)
{
    ESP_CAM_SENSOR_NULL_POINTER_CHECK(TAG, dev);
    ESP_CAM_SENSOR_NULL_POINTER_CHECK(TAG, arg);

    switch (cmd) {
    case ESP_CAM_MOTOR_IOC_HW_POWER_ON:
        return dw9807_hw_power_on(dev, *(int *)arg);
    case ESP_CAM_MOTOR_IOC_SW_STANDBY:
        return *(int *)arg ? bu64754_standby(dev) : bu64754_active(dev);
    case ESP_CAM_MOTOR_IOC_S_REG: {
        esp_cam_motor_reg_val_t *rv = (esp_cam_motor_reg_val_t *)arg;
        return bu64754_write_reg(dev->sccb_handle, (uint8_t)rv->regaddr, (uint16_t)rv->value);
    }
    case ESP_CAM_MOTOR_IOC_G_REG: {
        esp_cam_motor_reg_val_t *rv = (esp_cam_motor_reg_val_t *)arg;
        uint16_t val = 0;
        esp_err_t ret = bu64754_read_reg(dev->sccb_handle, (uint8_t)rv->regaddr, &val);
        rv->value = val;
        return ret;
    }
    default:
        return ESP_ERR_INVALID_ARG;
    }
}

static esp_err_t bu64754_delete(esp_cam_motor_device_t *dev)
{
    ESP_LOGD(TAG, "del bu64754 (%p)", dev);
    if (dev) {
        /*
         * Free only - do NOT touch the bus here. It is tempting to retract the
         * lens on the way out, but esp_video's deinit path deletes the motor's
         * SCCB io *before* calling this (esp_video_init.c: esp_sccb_del_i2c_io
         * then esp_cam_motor_del_dev), so dev->sccb_handle is already freed by
         * the time we are called. Anything that transfers here is a
         * use-after-free on every esp_video_deinit().
         *
         * To park the lens gracefully, move it while the device is still alive:
         * either V4L2_CID_FOCUS_ABSOLUTE from the app, or
         * ESP_CAM_MOTOR_IOC_SW_STANDBY, which ramps it down and powers the coil
         * off. GPIO power-down is likewise left to that ioctl, since it pairs
         * with the standby write.
         */
        free(dev);
    }

    return ESP_OK;
}

static const esp_cam_motor_ops_t dw9807_ops = {
    .query_para_desc = bu64754_query_para_desc,
    .get_para_value = bu64754_get_para_value,
    .set_para_value = bu64754_set_para_value,
    .query_support_formats = bu64754_query_support_formats,
    .set_format = bu64754_set_format,
    .get_format = bu64754_get_format,
    .priv_ioctl = bu64754_priv_ioctl,
    .del = bu64754_delete,
};

esp_cam_motor_device_t *bu64754_detect(esp_cam_motor_config_t *config)
{
    esp_cam_motor_device_t *dev;

    if (config == NULL) {
        return NULL;
    }

    dev = calloc(1, sizeof(esp_cam_motor_device_t));
    if (dev == NULL) {
        ESP_LOGE(TAG, "no memory for motor");
        return NULL;
    }

    dev->name = (char *)TAG;
    dev->sccb_handle = config->sccb_handle;
    dev->reset_pin = config->reset_pin;
    dev->pwdn_pin = config->pwdn_pin;
    dev->signal_pin = config->signal_pin;
    dev->ops = &dw9807_ops;

    if (dw9807_hw_power_on(dev, true) != ESP_OK) {
        ESP_LOGE(TAG, "motor power on failed");
        goto err;
    }

    if (bu64754_active(dev) != ESP_OK) {
        ESP_LOGD(TAG, "no device answered at 0x%02x", BU64754_SCCB_ADDR);
        goto err;
    }

    vTaskDelay(pdMS_TO_TICKS(DW9807_POWER_UP_TIME_MS));

    if (bu64754_set_format(dev, NULL) != ESP_OK) {
        ESP_LOGE(TAG, "failed to set default format");
        goto err;
    }

    ESP_LOGI(TAG, "detected BU64754 VCM at 0x%02x, lens parked at code %d (range %d..%d)",
             BU64754_SCCB_ADDR, dev->current_position, BU64754_MIN_POS, BU64754_MAX_POS);

    return dev;

err:
    dw9807_hw_power_on(dev, false);
    free(dev);

    return NULL;
}

#if CONFIG_CAM_MOTOR_BU64754_AUTO_DETECT
ESP_CAM_MOTOR_DETECT_FN(bu64754_detect, NULL, BU64754_SCCB_ADDR)
{
    return bu64754_detect(config);
}
#endif
