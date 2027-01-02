cmake_minimum_required(VERSION 3.16)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(film)

# The film is flashed together with the program. Another one: idf.py -D FILM=/path/FILM.ELV flash
set(FILM "${CMAKE_CURRENT_LIST_DIR}/../../sample/tears_of_steel_60s_320x176.elv" CACHE FILEPATH "film")
partition_table_get_partition_info(film_offset "--partition-name film" "offset")
esptool_py_flash_target_image(flash film "${film_offset}" "${FILM}")
