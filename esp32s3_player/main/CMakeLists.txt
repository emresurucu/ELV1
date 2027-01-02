idf_component_register(
  SRCS "main.cpp" "board.cpp" "screen.cpp" "interface.cpp" "ui.cpp"
  INCLUDE_DIRS "."
  LDFRAGMENTS linker.lf
  REQUIRES elv1 esp_lcd esp_driver_i2c esp_driver_sdspi esp_driver_spi esp_driver_gpio esp_driver_tsens fatfs sdmmc
           esp_timer heap)

target_compile_options(${COMPONENT_LIB} PRIVATE -O3 -Wno-missing-field-initializers)
