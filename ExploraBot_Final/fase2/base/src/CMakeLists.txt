idf_component_register(SRCS "base.c" "pantalla.c" INCLUDE_DIRS "." REQUIRES esp_lcd esp_driver_spi esp_wifi esp_event esp_netif nvs_flash esp_driver_uart esp_driver_gpio esp_timer)
