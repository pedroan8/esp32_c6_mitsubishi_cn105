idf_component_register(SRCS "main.c"
                       INCLUDE_DIRS "."
                       REQUIRES espressif__esp-zigbee-lib esp_timer nvs_flash driver freertos esp_system app_update)
