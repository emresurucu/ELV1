file(GLOB S "src/*.c")
idf_component_register(SRCS ${S} INCLUDE_DIRS "include" PRIV_INCLUDE_DIRS "src")
target_compile_definitions(${COMPONENT_LIB} PRIVATE HAVE_CONFIG_H)
target_compile_options(${COMPONENT_LIB} PRIVATE -O3 -fno-schedule-insns -w)
