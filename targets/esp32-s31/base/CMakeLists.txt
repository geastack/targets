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
# A component that patches its sources with `git apply --no-index` against
# PROJECT_DIR (a board's camera module) is skipped silently inside a consumer's
# Git checkout: Git finds the enclosing repository and ignores the
# project-relative paths. Stop discovery at this layer while components configure.
set(GEA_PREVIOUS_GIT_CEILING "$ENV{GIT_CEILING_DIRECTORIES}")
get_filename_component(GEA_GIT_CEILING "${CMAKE_CURRENT_LIST_DIR}/../.." REALPATH)
set(ENV{GIT_CEILING_DIRECTORIES} "${GEA_GIT_CEILING}")
project(gea_embedded)
set(ENV{GIT_CEILING_DIRECTORIES} "${GEA_PREVIOUS_GIT_CEILING}")
