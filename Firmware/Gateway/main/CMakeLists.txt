idf_component_register(SRCS "main.c"
                    INCLUDE_DIRS "."
                    REQUIRES sht31 sx1278
                    PRIV_REQUIRES soil_moisture nvs_flash esp_wifi esp_event esp_netif esp_eth mqtt json esp_timer)
