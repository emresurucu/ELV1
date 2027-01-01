idf_component_register(
  SRCS "main.cpp" "board.cpp" "source.cpp" "reader.cpp" "decoder_tasks.cpp" "audio.cpp" "screen.cpp" "interface.cpp" "decode.cpp" "ui.cpp" "yuv_rgb565.S" "../../decoder/elv_pie.S"
  INCLUDE_DIRS "." "../../decoder"
  LDFRAGMENTS linker.lf
  REQUIRES elv_audio esp_lcd esp_driver_i2c esp_driver_sdspi esp_driver_spi esp_driver_gpio esp_driver_tsens fatfs sdmmc
           esp_partition esp_timer esp_mm heap spi_flash)

target_compile_options(${COMPONENT_LIB} PRIVATE
  -O3 -fno-schedule-insns -fwrapv -Wno-misleading-indentation -Wno-missing-field-initializers)

# ELV_ROW_WORKER: filtering and PSRAM writes run on the other core (row_task)
target_compile_definitions(${COMPONENT_LIB} PRIVATE ELV_PIE ELV_ROW_WORKER ELV_MAXW=800)
