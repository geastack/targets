cmake_minimum_required(VERSION 3.16)

# Resolve exactly what main/idf_component.yml pins, without the component
# manager's "is there a newer version" pass over releases this base never uses.
set(ENV{IDF_COMPONENT_CHECK_NEW_VERSION} 0)

set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../../esp32/components")
include("${CMAKE_CURRENT_LIST_DIR}/../../esp32/app_project.cmake")
set(GEA_EMBEDDED_APP "tic-tac-toe" CACHE STRING "Example app to build (must match a package.json gea.id)")
set(PROJECT_VER "${GEA_EMBEDDED_APP}" CACHE STRING "Firmware app id" FORCE)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
idf_build_set_property(MINIMAL_BUILD ON)
gea_solve_dependencies_in_build_dir()
# Only boards with a camera extension need to supply components before IDF
# solves dependencies.
if(GEA_EMBEDDED_CAPABILITY_CAMERA AND EXISTS "${GEA_CUSTOM_TARGET_DIR}/target.cmake")
    include("${GEA_CUSTOM_TARGET_DIR}/target.cmake")
    if(GEA_CUSTOM_TARGET_EXTENSION_DIR)
        include("${GEA_CUSTOM_TARGET_EXTENSION_DIR}/camera.cmake" OPTIONAL)
    endif()
endif()
project(gea_embedded)
