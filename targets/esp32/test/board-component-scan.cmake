# Runs one board's main/CMakeLists.txt the way ESP-IDF's requirement scan does
# (tools/cmake/scripts/component_get_requirements.cmake): in script mode, with
# CMAKE_BUILD_EARLY_EXPANSION set and idf_component_register stubbed to record
# the call and return(). Every include the board and its shared component make
# must resolve, so a wrong GEA_EMBEDDED_ROOT stops here with the same "include
# could not find requested file" the first real configure hits.
#
#   cmake -DGEA_TEST_BOARD_MAIN=<board>/main -P board-component-scan.cmake
#
# Script mode makes the working directory CMAKE_BINARY_DIR, where the component
# writes its generated app files: run it from a scratch directory.
if(NOT GEA_TEST_BOARD_MAIN)
    message(FATAL_ERROR "pass -DGEA_TEST_BOARD_MAIN=<board main dir>")
endif()

set(CMAKE_BUILD_EARLY_EXPANSION 1)
set(_gea_test_registered 0)
macro(idf_component_register)
    set(_gea_test_registered 1)
    return()
endmacro()

include("${GEA_TEST_BOARD_MAIN}/CMakeLists.txt")

if(NOT _gea_test_registered)
    message(FATAL_ERROR "${GEA_TEST_BOARD_MAIN}: idf_component_register was never reached")
endif()
if(DEFINED GEA_EMBEDDED_ROOT AND NOT EXISTS "${GEA_EMBEDDED_ROOT}/targets/esp32/gea_framework.cmake")
    message(FATAL_ERROR "${GEA_TEST_BOARD_MAIN}: GEA_EMBEDDED_ROOT=${GEA_EMBEDDED_ROOT} is not the package root")
endif()
message(STATUS "registered; GEA_EMBEDDED_ROOT=${GEA_EMBEDDED_ROOT}")
