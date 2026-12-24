idf_component_register(
  SRCS "main.cpp" "../../decoder/elv_pie.S"
  INCLUDE_DIRS "." "../../decoder"
  REQUIRES elv_audio esp_partition esp_hw_support esp_mm heap spi_flash)

target_compile_options(${COMPONENT_LIB} PRIVATE
  -O3 -fno-schedule-insns -fwrapv -Wno-misleading-indentation)

# ELV_PIE: SIMD, ELV_ROW_WORKER: filtering and writes on the other core (delete either of the two lines to compare)
target_compile_definitions(${COMPONENT_LIB} PRIVATE ELV_PIE ELV_MAXW=800)
target_compile_definitions(${COMPONENT_LIB} PRIVATE ELV_ROW_WORKER)
