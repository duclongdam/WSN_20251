idf_component_register(SRCS "main.c"
                    INCLUDE_DIRS "."
                    REQUIRES sht31 sx1278 soil_moisture
                    PRIV_REQUIRES nvs_flash esp_timer driver)
