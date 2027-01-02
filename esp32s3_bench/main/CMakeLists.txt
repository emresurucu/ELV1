idf_component_register(
  SRCS "main.cpp" "../../esp32s3_player/main/decode.cpp" "../../decoder/elv_pie.S"
  INCLUDE_DIRS "." "../../decoder"
  LDFRAGMENTS linker.lf
  REQUIRES elv_audio esp_partition esp_hw_support esp_mm heap spi_flash)

target_compile_options(${COMPONENT_LIB} PRIVATE
  -O3 -fno-schedule-insns -fwrapv -Wno-misleading-indentation)

target_compile_definitions(${COMPONENT_LIB} PRIVATE ELV_PIE ELV_MAXW=800)
