idf_component_register(SRCS "main.c"
                    INCLUDE_DIRS "."
                    REQUIRES nvs_flash wifi_provisioning esp_driver_uart esp_driver_gpio
                    PRIV_REQUIRES esp_timer)
