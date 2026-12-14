/*
 * SPDX-FileCopyrightText: 2015-2021 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief ina260 driver
 */

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include "driver/i2c_master.h"

// INA260 I2C address
#define INA260_I2C_ADDR          ((uint8_t)0x40) // I2C address of INA260 sensor


// INA260 register addresses
typedef enum ina260_register_t {
    INA260_CONFIG       = 0x00,
    INA260_CURRENT      = 0x01,
    INA260_BUS_VOLTAGE  = 0x02,
    INA260_POWER        = 0x03,
    INA260_MANUFACTURER = 0xFE,
    INA260_DIE_ID       = 0xFF
};

/**
 * @brief Creates a handle for the INA260 device on the specified I2C bus.
 *
 * This function initializes and returns a handle for the INA260 sensor device
 * connected to the given I2C bus. The device address and communication speed
 * must be specified.
 *
 * @param bus_handle Handle to the I2C bus where the INA260 device is connected.
 * @param dev_addr I2C address of the INA260 device.
 * @param dev_speed Communication speed for the I2C device.
 * @return Handle to the SHTC3 device, or NULL if creation failed.
 */
i2c_master_dev_handle_t ina260_device_create(
    i2c_master_bus_handle_t bus_handle,
    uint16_t dev_addr,
    uint32_t dev_speed);
/**
 * @brief Deletes the SHTC3 device instance.
 *
 * This function releases any resources associated with the SHTC3 device
 * instance identified by the provided I2C master device handle.
 *
 * @param dev_handle The handle to the I2C master device associated with the SHTC3 device.
 * 
 * @return
 *     - ESP_OK: Success
 *     - ESP_ERR_INVALID_ARG: Invalid argument
 *     - ESP_FAIL: Failed to delete the device
 */
 esp_err_t ina260_read_register(
    i2c_master_dev_handle_t dev_handle,
    ina260_register_t reg,
    uint16_t *data);


esp_err_t ina260_device_delete(
    i2c_master_dev_handle_t dev_handle);
/**
 * @brief Retrieve temperature and humidity readings from the SHTC3 sensor.
 *
 * This function communicates with the SHTC3 sensor over I2C to obtain the current
 * temperature and humidity measurements.
 *
 * @param[in] dev_handle Handle to the I2C master device.
 * @param[in] reg Register to read from.
 * @param[out] data1 Pointer to a float where the temperature reading will be stored.
 * @param[out] data2 Pointer to a float where the humidity reading will be stored.
 *
 * @return
 *     - ESP_OK: Success
 *     - ESP_ERR_INVALID_ARG: Invalid arguments
 *     - ESP_FAIL: Communication with the sensor failed
 */
// Lecture des mesures
esp_err_t ina260_get_current(
    i2c_master_dev_handle_t dev_handle,
    float *current);

esp_err_t ina260_get_bus_voltage(
    i2c_master_dev_handle_t dev_handle,
    float *voltage);

esp_err_t ina260_get_power(
    i2c_master_dev_handle_t dev_handle,
    float *power);

/**
 * @brief Retrieve the ID from the SHTC3 sensor.
 *
 * This function communicates with the SHTC3 sensor over I2C to obtain its unique identifier.
 *
 * @param dev_handle Handle to the I2C master device.
 * @param id Pointer to a buffer where the ID will be stored.
 * 
 * @return 
 *     - ESP_OK: Success
 *     - ESP_ERR_INVALID_ARG: Invalid argument
 *     - ESP_FAIL: Communication with the sensor failed
 */
esp_err_t ina260_get_id(
    i2c_master_dev_handle_t dev_handle,
    uint16_t *manufacturer_id,
    uint16_t *die_id);
#ifdef __cplusplus
}
#endif
