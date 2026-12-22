set(srcs "ina260_read_main.c")

idf_component_register(
    SRCS ${srcs}
    PRIV_REQUIRES esp_driver_i2c esp_driver_gpio ina260
    INCLUDE_DIRS "."
)