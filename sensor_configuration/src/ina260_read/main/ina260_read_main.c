#include <stdio.h>
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_types.h"
#include "esp_log.h"
#include "esp_system.h"
#include "sdkconfig.h"
#include "ina260.h"


#define INA260_SDA_GPIO  GPIO_NUM_7
#define INA260_SCL_GPIO  GPIO_NUM_8

#define INA260_I2C_FREQ  100000

static const char *TAG = "INA260";

// Task to read the sensor data
void ina260_read_task(void *pvParameters)
{
    float current = 0.0f;
    float voltage = 0.0f;
    float power = 0.0f;

    esp_err_t err = ESP_OK;
    i2c_master_dev_handle_t dev_handle =(i2c_master_dev_handle_t)pvParameters;

    while (1) {
        err = ina260_get_current(dev_handle, &current);
        if(err != ESP_OK) {
            ESP_LOGE(TAG, "Failed to read data from i2c sensor");
        } else {
            ESP_LOGI(TAG, "Current: %.2f A",current);
        }

        err = ina260_get_power(dev_handle, &power);
        if(err != ESP_OK) {
            ESP_LOGE(TAG, "Failed to read data from i2c sensor");
        } else {
            ESP_LOGI(TAG, "power: %.2f W",power);
        }

        err = ina260_get_bus_voltage(dev_handle, &voltage);
        if(err != ESP_OK) {
            ESP_LOGE(TAG, "Failed to read data from i2c sensor");
        } else {
            ESP_LOGI(TAG, "voltage: %.2f V",voltage);
        }

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

i2c_master_bus_handle_t i2c_bus_init(gpio_num_t sda_io, gpio_num_t scl_io)
{
    ESP_LOGI(TAG, "Initializing I2C bus with SDA GPIO %d, SCL GPIO %d", sda_io, scl_io);
    
    i2c_master_bus_config_t i2c_bus_config = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = sda_io,
        .scl_io_num = scl_io,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    i2c_master_bus_handle_t bus_handle = NULL;
    esp_err_t ret = i2c_new_master_bus(&i2c_bus_config, &bus_handle);
    
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create I2C master bus: %s", esp_err_to_name(ret));
        return NULL;
    }
    
    ESP_LOGI(TAG, "I2C master bus created successfully");
    return bus_handle;
}

void app_main(void)
{
    // 1. Initialize I2C bus
    i2c_master_bus_handle_t bus_handle =
        i2c_bus_init(INA260_SDA_GPIO, INA260_SCL_GPIO);

    if (bus_handle == NULL) {
        ESP_LOGE(TAG, "Failed to initialize I2C bus");
        return;
    }

    // 2. Probe INA260
    esp_err_t ret = i2c_master_probe(
        bus_handle,
        INA260_I2C_ADDR,
        -1);

    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "INA260 not detected: %s",
                 esp_err_to_name(ret));
        return;
    }

    ESP_LOGI(TAG, "INA260 detected on I2C bus");

    // 3. Create INA260 device
    i2c_master_dev_handle_t ina260_handle =
        ina260_device_create(
            bus_handle,
            INA260_I2C_ADDR,
            INA260_I2C_FREQ);

    if (ina260_handle == NULL) {
        ESP_LOGE(TAG, "Failed to create INA260 device");
        return;
    }

    ESP_LOGI(TAG, "INA260 device created successfully");

    // 4. Read sensor ID
    uint16_t manufacturer_id = 0;
    uint16_t die_id = 0;

    ret = ina260_get_id(
        ina260_handle,
        &manufacturer_id,
        &die_id
    );

    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read INA260 ID: %s",
                 esp_err_to_name(ret));
        return;
    }

    // 5. Display sensor ID
    ESP_LOGI(TAG, "Manufacturer ID: 0x%04X", manufacturer_id);
    ESP_LOGI(TAG, "Die ID: 0x%04X", die_id);

    if (manufacturer_id == 0x5449 && die_id == 0x2270) {
        ESP_LOGI(TAG, "INA260 identification successful!");
    } else {
        ESP_LOGE(TAG, "Unexpected sensor identification!");
        return;
    }

       BaseType_t task_status = xTaskCreate(
    ina260_read_task,
    "ina260_read_task",
    4096,
    (void *)ina260_handle,
    5,
    NULL);

    if (task_status != pdPASS) {
        ESP_LOGE(TAG, "Failed to create INA260 reading task");
        return;
    }

    ESP_LOGI(TAG, "INA260 reading task started successfully");
}
