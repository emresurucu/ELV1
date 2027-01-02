idf_component_register(
  SRCS "main.cpp"
  INCLUDE_DIRS "."
  REQUIRES elv1 esp_partition esp_mm heap)

target_compile_options(${COMPONENT_LIB} PRIVATE -O3)
