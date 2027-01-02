idf_component_register(
  SRCS "main.c" "network.c" "../../film_spi_display/main/display.c"
  INCLUDE_DIRS "../../film_spi_display/main"
  REQUIRES elv1 esp_lcd esp_driver_spi esp_driver_gpio esp_wifi esp_netif esp_event esp_http_client nvs_flash)
