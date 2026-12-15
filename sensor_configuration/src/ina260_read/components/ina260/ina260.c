/*
 * SPDX-FileCopyrightText: 2015-2021 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdint.h>
#include "esp_log.h"
#include "esp_err.h"
#include "ina260.h"

static const char *TAG = "INA260";

// focntion config à faire 
/*esp_err_t ina260_set_config(
    i2c_master_dev_handle_t dev_handle,
    uint16_t config
);*/

i2c_master_dev_handle_t ina260_device_create(
    i2c_master_bus_handle_t bus_handle,
    uint16_t dev_addr,
    uint32_t dev_speed
)
{
    // Vérification du bus I2C
    if (bus_handle == nullptr || dev_addr > 0x7F || dev_speed == 0) {
    return nullptr;
}

    // Déclaration du handle
    i2c_master_dev_handle_t dev_handle = nullptr;

    // Configuration du périphérique
    i2c_device_config_t dev_cfg = {};

    dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dev_cfg.device_address = dev_addr;
    dev_cfg.scl_speed_hz = dev_speed;

    // Enregistrement du périphérique
    esp_err_t ret = i2c_master_bus_add_device(
        bus_handle,
        &dev_cfg,
        &dev_handle
    );

    // Gestion des erreurs
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to add INA260 device: %s",
                 esp_err_to_name(ret));
        return nullptr;
    }

    return dev_handle;
}

esp_err_t ina260_device_delete(
    i2c_master_dev_handle_t dev_handle
)
{
    // Vérification du handle
    if (dev_handle == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }

    // Suppression du périphérique
    esp_err_t ret = i2c_master_bus_rm_device(dev_handle);

    // Gestion des erreurs
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to remove INA260 device: %s",
                 esp_err_to_name(ret));
        return ret;
    }

    return ESP_OK;
}


esp_err_t ina260_get_id(
    i2c_master_dev_handle_t dev_handle,
    uint16_t *manufacturer_id,
    uint16_t *die_id
)
{
    // Vérification des paramètres
    if (dev_handle == nullptr || manufacturer_id == nullptr || die_id == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }

    // Lecture du Manufacturer ID
    esp_err_t ret = ina260_read_register(
        dev_handle,
        INA260_MANUFACTURER,
        manufacturer_id
    );

    if (ret != ESP_OK) {
        return ret;
    }

    // Lecture du Die ID
    ret = ina260_read_register(
        dev_handle,
        INA260_DIE_ID,
        die_id
    );

    if (ret != ESP_OK) {
        return ret;
    }

    return ESP_OK;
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