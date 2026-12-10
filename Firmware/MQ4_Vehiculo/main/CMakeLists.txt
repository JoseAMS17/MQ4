idf_component_register(SRCS "main.cpp"
                       INCLUDE_DIRS "."
                       REQUIRES esp_driver_gpio esp_driver_ledc esp_driver_rmt esp_timer
                                esp_wifi esp_netif esp_event nvs_flash mq4_protocolo)
