# The library's name depends on how the component was added to the project, so the linker fragment is generated.
set(fragment "${CMAKE_CURRENT_BINARY_DIR}/linker.lf")
if(NOT CMAKE_BUILD_EARLY_EXPANSION)
  configure_file(linker.lf.in "${fragment}" @ONLY)
endif()

file(GLOB opus "audio/src/*.c")
idf_component_register(
  SRCS "src/elv1.cpp" "src/source.cpp" "src/reader.cpp" "src/decoder.cpp" "src/sound.cpp" "src/rgb565.cpp" "src/yuv_rgb565.S"
       "decoder/elv_decode.cpp" "decoder/elv_pie.S" ${opus}
  INCLUDE_DIRS "include" "decoder" "audio/include"
  PRIV_INCLUDE_DIRS "src" "audio/src"
  LDFRAGMENTS "${fragment}"
  REQUIRES sdmmc
  PRIV_REQUIRES esp_hw_support esp_mm esp_partition esp_timer heap)

if(CMAKE_BUILD_EARLY_EXPANSION)
  return()
endif()

target_compile_definitions(${COMPONENT_LIB} PUBLIC ELV_PIE ELV_MAXW=${CONFIG_ELV1_MAX_WIDTH} PRIVATE HAVE_CONFIG_H)
target_compile_options(${COMPONENT_LIB} PRIVATE -O3 -fno-schedule-insns -fwrapv -Wno-misleading-indentation
                                                -Wno-missing-field-initializers)
set_source_files_properties(${opus} PROPERTIES COMPILE_OPTIONS "-w")
