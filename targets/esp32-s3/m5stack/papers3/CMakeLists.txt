cmake_minimum_required(VERSION 3.16)

# Kept on one line: the shared-framework discovery check in
# targets/esp32/test/esp32-app-native-sources.test.mjs matches
# /EXTRA_COMPONENT_DIRS.*esp32\/components/, and `.` does not cross newlines.
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../../../esp32/components" "${CMAKE_CURRENT_LIST_DIR}/components")
include("${CMAKE_CURRENT_LIST_DIR}/../../../esp32/app_project.cmake")
set(GEA_EMBEDDED_APP "e-reader" CACHE STRING "Example app to build (must match a package.json gea.id)")
set(PROJECT_VER "${GEA_EMBEDDED_APP}" CACHE STRING "Firmware app id" FORCE)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
idf_build_set_property(MINIMAL_BUILD ON)
gea_solve_dependencies_in_build_dir()
project(gea_embedded)
