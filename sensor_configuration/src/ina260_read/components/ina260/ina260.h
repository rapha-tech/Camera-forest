
/*
 * SPDX-FileCopyrightText: 2015-2021 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief INA260 driver
 */

#pragma once

#include <stdint.h>
#include "esp_err.h"
#include "driver/i2c_master.h"

#ifdef __cplusplus
extern "C" {
#endif

// Adresse I2C par défaut de l'INA260
#define INA260_I2C_ADDR  ((uint8_t)0x40)

// Registres INA260
typedef enum ina260_register_t {
    INA260_CONFIG       = 0x00,
    INA260_CURRENT      = 0x01,
    INA260_BUS_VOLTAGE  = 0x02,
    INA260_POWER        = 0x03,
    INA260_MANUFACTURER = 0xFE,
    INA260_DIE_ID       = 0xFF
} ina260_register_t;

/**
 * @brief Creates an INA260 device handle on an existing I2C bus.
 */
i2c_master_dev_handle_t ina260_device_create(
    i2c_master_bus_handle_t bus_handle,
    uint16_t dev_addr,
    uint32_t dev_speed
);

/**
 * @brief Removes the INA260 device from the I2C bus.
 */
esp_err_t ina260_device_delete(
    i2c_master_dev_handle_t dev_handle
);

/**
 * @brief Reads a 16-bit INA260 register.
 */
esp_err_t ina260_read_register(
    i2c_master_dev_handle_t dev_handle,
    ina260_register_t reg,
    uint16_t *data
);

/**
 * @brief Reads the current in amperes.
 */
esp_err_t ina260_get_current(
    i2c_master_dev_handle_t dev_handle,
    float *current
);

/**
 * @brief Reads the bus voltage in volts.
 */
esp_err_t ina260_get_bus_voltage(
    i2c_master_dev_handle_t dev_handle,
    float *voltage
);

/**
 * @brief Reads the power in watts.
 */
esp_err_t ina260_get_power(
    i2c_master_dev_handle_t dev_handle,
    float *power
);

/**
 * @brief Reads the manufacturer ID and die ID.
 */
esp_err_t ina260_get_id(
    i2c_master_dev_handle_t dev_handle,
    uint16_t *manufacturer_id,
    uint16_t *die_id
);

#ifdef __cplusplus
}
#endif
