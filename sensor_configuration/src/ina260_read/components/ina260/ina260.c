/*
 * SPDX-FileCopyrightText: 2015-2021 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdint.h>
#include <stdio.h>
#include "esp_log.h"
#include "esp_err.h"
#include "esp_check.h"
#include "ina260.h"

static const char *TAG = "INA260";

i2c_master_dev_handle_t shtc3_device_create(i2c_master_bus_handle_t bus_handle, const uint16_t dev_addr, const uint32_t dev_speed)
{
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = dev_addr,
        .scl_speed_hz = dev_speed,
        .scl_wait_us = 20000,
    };

    i2c_master_dev_handle_t dev_handle = NULL;

    // Add device to the I2C bus
    esp_err_t ret = i2c_master_bus_add_device(bus_handle, &dev_cfg, &dev_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to add SHTC3 device to I2C bus: %s", esp_err_to_name(ret));
        return NULL;
    }

    return dev_handle;
}

esp_err_t shtc3_device_delete(i2c_master_dev_handle_t dev_handle)
{
    return i2c_master_bus_rm_device(dev_handle);
}

static esp_err_t shtc3_wake(i2c_master_dev_handle_t dev_handle)
{
    esp_err_t ret;
    shtc3_register_w_t reg_addr = SHTC3_REG_WAKE;
    uint8_t read_reg[2] = { reg_addr >> 8, reg_addr & 0xff };
    
    ret = i2c_master_transmit(dev_handle, read_reg, 2, -1);
    ESP_RETURN_ON_ERROR(ret, TAG, "Failed to wake up SHTC3 sensor");
    esp_rom_delay_us(SHTC3_WARMUP_US); //We need some time for sensor warm-up after wake
    
    return ret;
}

static esp_err_t shtc3_sleep(i2c_master_dev_handle_t dev_handle)
{
    esp_err_t ret;
    shtc3_register_w_t reg_addr = SHTC3_REG_SLEEP;
    uint8_t read_reg[2] = { reg_addr >> 8, reg_addr & 0xff };

    ret = i2c_master_transmit(dev_handle, read_reg, 2, -1);
    ESP_RETURN_ON_ERROR(ret, TAG, "Failed to put SHTC3 sensor to sleep");
    
    return ret;
}

esp_err_t shtc3_get_id(i2c_master_dev_handle_t dev_handle, uint8_t *id)
{
    esp_err_t ret;
    shtc3_register_w_t reg_addr = SHTC3_REG_READ_ID;
    uint8_t read_reg[2] = { reg_addr >> 8, reg_addr & 0xff };
    uint8_t b_read[2] = {0};

    ESP_RETURN_ON_FALSE(id, ESP_ERR_INVALID_ARG, TAG, "Invalid pointer: id cannot be NULL");

    shtc3_wake(dev_handle);
    ret = i2c_master_transmit_receive(dev_handle, read_reg, 2, b_read, 2, 200);
    ESP_RETURN_ON_ERROR(ret, TAG, "Failed to read SHTC3 ID");

    // Copy the read ID to the provided id pointer
    id[0] = b_read[0];
    id[1] = b_read[1];

    shtc3_sleep(dev_handle);
    return ret;
}


esp_err_t ina260_read_register(
    i2c_master_dev_handle_t dev_handle,
    ina260_register_t reg,
    uint16_t *data)
{
    // Vérification des paramètres
    if (dev_handle == nullptr || data == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }

    // Adresse du registre à lire
    uint8_t reg_addr = (uint8_t)reg;

    // Buffer de réception
    uint8_t buffer[2];

    // Communication I2C
    esp_err_t ret = i2c_master_transmit_receive(
        dev_handle,
        &reg_addr,
        sizeof(reg_addr),
        buffer,
        sizeof(buffer),
        1000
    );

    // Gestion des erreurs
    if (ret != ESP_OK) {
        return ret;
    }

    // Reconstruction de la valeur sur 16 bits
    *data = ((uint16_t)buffer[0] << 8) | buffer[1];

    return ESP_OK;
}


esp_err_t ina260_get_current(
    i2c_master_dev_handle_t dev_handle,
    float *current)
{
    uint16_t raw_data;

    // Vérification des paramètres
    if (dev_handle == nullptr || current == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }

    // Lecture du registre CURRENT
    esp_err_t ret = ina260_read_register(
        dev_handle,
        INA260_CURRENT,
        &raw_data
    );

    // Gestion des erreurs
    if (ret != ESP_OK) {
        return ret;
    }

    // Conversion en entier signé
    int16_t raw_current = (int16_t)raw_data;

    // Conversion en ampères
    *current = raw_current * 0.00125f;

    return ESP_OK;
}

esp_err_t ina260_get_power(
    i2c_master_dev_handle_t dev_handle,
    float *power)
{
    uint16_t raw_data;

    // Vérification des paramètres
    if (dev_handle == nullptr || power == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }

    // Lecture du registre POWER
    esp_err_t ret = ina260_read_register(
        dev_handle,
        INA260_POWER,
        &raw_data
    );

    // Gestion des erreurs
    if (ret != ESP_OK) {
        return ret;
    }

    // Conversion en watts
    *power = raw_data * 0.01f;

    return ESP_OK;
}


esp_err_t ina260_get_bus_voltage(
    i2c_master_dev_handle_t dev_handle,
    float *voltage)
{
    uint16_t raw_data;

    // Vérification des paramètres
    if (dev_handle == nullptr || voltage == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }

    // Lecture du registre BUS_VOLTAGE
    esp_err_t ret = ina260_read_register(
        dev_handle,
        INA260_BUS_VOLTAGE,
        &raw_data
    );

    // Gestion des erreurs
    if (ret != ESP_OK) {
        return ret;
    }

    // Conversion en volts
    *voltage = raw_data * 0.00125f;

    return ESP_OK;
}