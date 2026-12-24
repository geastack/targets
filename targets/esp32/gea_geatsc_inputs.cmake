# What every ESP32 target's geatsc step depends on, and the linker-script cache.
# Included by each target after gea_find_sources.cmake, once GEA_CORE,
# GEA_PLUGIN and GEA_EMBEDDED_ROOT are set.
#
# Sets _GEA_COMPILER_DEP_SRCS: the inputs of the geatsc step that are a fixed
# list -- the codegen scripts, and @geatsc/plugin-gea as it runs (its dist/
# build). The plugin's and the compiler's TypeScript sources are not inputs: an
# edit there changes nothing until dist/ is rebuilt. The compiler's C++ runtime
# is one, though it lies among them: the step copies its headers from src/, so
# the depfile command below lists them. These are DEPENDS of the
# geatsc step only, never CMAKE_CONFIGURE_DEPENDS: an edit reruns geatsc, not a
# reconfigure of the app and the bootloader (~27 s).
#
# The framework's own sources are not on that list. gea_geatsc_depfile_command
# below adds a command to the step that finds them after every run and writes
# them to the step's depfile (targets/cmake/geatsc-input-set.mjs), so a file
# added to or deleted from the framework is seen without a reconfigure; a fixed
# list missed new files and made ninja refuse to build once a listed file was
# deleted.
if(CMAKE_SCRIPT_MODE_FILE)
    file(GLOB_RECURSE _GEATSC_GEA_PLUGIN_DIST_SRCS
        "${GEA_PLUGIN}/dist/*.js"
        "${GEA_PLUGIN}/dist/*.json"
    )
else()
    file(GLOB_RECURSE _GEATSC_GEA_PLUGIN_DIST_SRCS CONFIGURE_DEPENDS
        "${GEA_PLUGIN}/dist/*.js"
        "${GEA_PLUGIN}/dist/*.json"
    )
endif()
set(_GEA_COMPILER_DEP_SRCS
    "${GEA_CORE}/scripts/build-gea-vite-geatsc.mjs"
    "${GEA_CORE}/scripts/gea-embedded-compat-transform.mjs"
    "${GEA_CORE}/scripts/gea-vite-lottie-plugin.mjs"
    "${GEA_CORE}/scripts/lottie-compile.mjs"
    "${GEA_CORE}/scripts/generate-gea-embedded-fonts.mjs"
    ${_GEATSC_GEA_PLUGIN_DIST_SRCS}
)
list(REMOVE_DUPLICATES _GEA_COMPILER_DEP_SRCS)
set(_GEATSC_INPUT_SET_SCRIPT "${GEA_EMBEDDED_ROOT}/targets/cmake/geatsc-input-set.mjs")
list(APPEND _GEA_COMPILER_DEP_SRCS "${_GEATSC_INPUT_SET_SCRIPT}")

# Sets OUT_VAR to a "COMMAND ..." to splice into the geatsc add_custom_command
# (before it touches STAMP), which writes DEPFILE; the same command then names
# DEPFILE with its DEPFILE keyword.
#
# Sources the app imports from outside its own folder are not in
# _ACTIVE_APP_SRCS; the geatsc step lists their directories in
# gea-source-dirs.txt beside DEPFILE (its --out-dir), and the same command scans
# them, so editing a benchmark's shared scene reruns geatsc.
function(gea_geatsc_depfile_command OUT_VAR STAMP DEPFILE)
    get_filename_component(_plugin_real "${GEA_PLUGIN}" REALPATH)
    get_filename_component(_depfile_dir "${DEPFILE}" DIRECTORY)
    list(JOIN _GEA_FIND_DEFAULT_PRUNES "," _prunes)
    set(${OUT_VAR}
        COMMAND node "${_GEATSC_INPUT_SET_SCRIPT}"
                --depfile "${DEPFILE}"
                --target "${STAMP}"
                --query "${GEA_CORE}/.." "${_prunes}" ".tsx,.ts,.jsx,.js,.css,.html"
                        "package.json,tsconfig.json,vite.config.ts" "${_plugin_real}/src/,${_plugin_real}/test/"
                --query "${GEA_COMPILER}/src/targets/cpp/runtime" "-" ".h,.hpp,.cpp" "-" "-"
                --query-dirs-file "${_depfile_dir}/gea-source-dirs.txt" "${_prunes}"
                        ".tsx,.ts,.jsx,.js,.mjs,.css,.html,.png,.jpg,.jpeg,.gif,.json" "-"
        PARENT_SCOPE)
endfunction()

# ESP-IDF's linker-script generator reruns on every link and spends ~4 s
# redoing work on unchanged inputs; targets/esp32/ldgen-cache.mjs (see its
# header) runs it only when the script can change. IDF builds the ldgen command
# from its PYTHON build property, read after every component is processed, so
# the property is pointed at a one-line launcher that starts ldgen-cache.mjs
# with the real interpreter; the script sends ldgen through the cache and runs
# every other Python step unchanged, the same on every OS. IDF quotes the
# property as one executable path, so the launcher is a file: a .cmd on
# Windows, which cannot execute a shell script, and a shell script elsewhere.
if(NOT CMAKE_SCRIPT_MODE_FILE)
    idf_build_get_property(_gea_idf_python PYTHON)
    if(CMAKE_HOST_WIN32)
        set(_gea_ldgen_shim_ext "cmd")
    else()
        set(_gea_ldgen_shim_ext "sh")
    endif()
    set(_gea_ldgen_shim "${CMAKE_BINARY_DIR}/gea-python-ldgen-shim.${_gea_ldgen_shim_ext}")
    if(NOT _gea_idf_python STREQUAL _gea_ldgen_shim)
        set(GEA_LDGEN_REAL_PYTHON "${_gea_idf_python}")
        set(GEA_LDGEN_CACHE_SCRIPT "${GEA_EMBEDDED_ROOT}/targets/esp32/ldgen-cache.mjs")
        configure_file("${GEA_EMBEDDED_ROOT}/targets/esp32/python-ldgen-shim.${_gea_ldgen_shim_ext}.in" "${_gea_ldgen_shim}"
            @ONLY FILE_PERMISSIONS OWNER_READ OWNER_WRITE OWNER_EXECUTE GROUP_READ GROUP_EXECUTE WORLD_READ WORLD_EXECUTE)
        idf_build_set_property(PYTHON "${_gea_ldgen_shim}")
    endif()
endif()
