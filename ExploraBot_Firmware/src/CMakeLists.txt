idf_component_register(SRC_DIRS "." "bosch" "pololu" INCLUDE_DIRS "." "bosch" "pololu"
    EMBED_TXTFILES "panel.html"
    REQUIRES esp_http_server esp_driver_gpio esp_driver_ledc esp_driver_uart esp_driver_i2c esp_timer esp_wifi esp_event esp_netif nvs_flash)
