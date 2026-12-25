include("${CMAKE_CURRENT_LIST_DIR}/../cmake/gea_build_config.cmake")
# Shared geastack framework resolution for every esp32 board target.
#
# Requires GEA_EMBEDDED_ROOT to be set by the includer (the board's main
# CMakeLists, = the targets repo root). Resolves the gea framework through
# npm: `targets` is a native npm package whose deps (@geastack/core,
# @geastack/compiler, @geastack/geatsc-plugin-gea) are installed there. The always-linked framework C/C++ source set + include
# roots come from the shared manifest in `@geastack/core` (single source of
# truth, shared with the web build), resolved relative to @geastack/core.
#
# Exports for the board CMakeLists:
#   GEA_CORE / GEA_COMPILER / GEA_PLUGIN / GEA_CHIPS / GEA_ENGINE / GEA_HOST
#                            — package dirs
#   GEA_APP_ENTRY_SRC        — gea_app_entry.cpp (glob-resolved; survives folds)
#   GEA_FW_CXX_SOURCES / GEA_FW_C_SOURCES / GEA_FW_INCLUDE_DIRS — framework set

# ESP-IDF's component-requirements pass does not reliably preserve command-line
# cache values from an app-specific build directory. The CLI exports the same
# values so every configure phase selects the current project app.
if(DEFINED ENV{GEA_EMBEDDED_APP} AND NOT "$ENV{GEA_EMBEDDED_APP}" STREQUAL "")
    set(GEA_EMBEDDED_APP "$ENV{GEA_EMBEDDED_APP}" CACHE STRING "Gea app id" FORCE)
endif()
if(DEFINED ENV{GEA_EMBEDDED_APP_META} AND NOT "$ENV{GEA_EMBEDDED_APP_META}" STREQUAL "")
    set(GEA_EMBEDDED_APP_META "$ENV{GEA_EMBEDDED_APP_META}" CACHE STRING "Gea app metadata: root;entry;runtime;nativeSources..." FORCE)
endif()
# An app may also contribute preprocessor defines and ESP-IDF linker fragments.
# They travel in their own variables because the meta line above is positional
# and already ends in a variable-length native-source list. The CLI exports
# each one, empty included, and an empty one clears the cache: an app that
# drops its last compiler plugin or define must not keep building with it
# (a removed plugin's path then failed every configure below).
foreach(_GEA_APP_VAR GEA_EMBEDDED_APP_DEFINES GEA_EMBEDDED_APP_LDFRAGMENTS GEA_EMBEDDED_APP_LINK_OPTIONS
                     GEA_EMBEDDED_APP_EMBED_FILES GEA_EMBEDDED_APP_PARTITION_DATA
                     GEA_EMBEDDED_APP_COMPONENT_REQUIRES GEA_EMBEDDED_APP_GEATSC_PLUGINS)
    if(DEFINED ENV{${_GEA_APP_VAR}})
        set(${_GEA_APP_VAR} "$ENV{${_GEA_APP_VAR}}" CACHE STRING "Gea app native build input" FORCE)
    endif()
endforeach()
# gea.compilerPlugins, as the repeated flag the geatsc driver takes.
set(GEA_EMBEDDED_APP_GEATSC_PLUGIN_ARGS "")
foreach(_GEA_APP_GEATSC_PLUGIN IN LISTS GEA_EMBEDDED_APP_GEATSC_PLUGINS)
    if(NOT EXISTS "${_GEA_APP_GEATSC_PLUGIN}")
        message(FATAL_ERROR "gea.compilerPlugins entry does not exist: ${_GEA_APP_GEATSC_PLUGIN}")
    endif()
    list(APPEND GEA_EMBEDDED_APP_GEATSC_PLUGIN_ARGS --extra-geatsc-plugin "${_GEA_APP_GEATSC_PLUGIN}")
endforeach()
# The CLI inspects the app's package.json once (gea apps inspect --format cmake)
# and passes the result here; CMake never spawns node to read manifests.
if(GEA_EMBEDDED_APP)
    if(NOT GEA_EMBEDDED_APP_META)
        message(FATAL_ERROR "GEA_EMBEDDED_APP_META is unset for app '${GEA_EMBEDDED_APP}'. Run this target through the gea CLI: gea build --board <alias> --app ${GEA_EMBEDDED_APP}")
    endif()
    set(GEA_EMBEDDED_APP_META_LIST "${GEA_EMBEDDED_APP_META}")
    list(LENGTH GEA_EMBEDDED_APP_META_LIST GEA_EMBEDDED_APP_META_LENGTH)
    if(GEA_EMBEDDED_APP_META_LENGTH LESS 3)
        message(FATAL_ERROR "GEA_EMBEDDED_APP_META must be root;entry;runtime[;native sources...] (got '${GEA_EMBEDDED_APP_META}')")
    endif()
    # Element 0 is the app's absolute directory.
    list(GET GEA_EMBEDDED_APP_META_LIST 0 GEA_EMBEDDED_APP_DIR)
    list(GET GEA_EMBEDDED_APP_META_LIST 1 GEA_EMBEDDED_APP_ENTRY)
    list(GET GEA_EMBEDDED_APP_META_LIST 2 GEA_EMBEDDED_APP_RUNTIME)
    set(GEA_EMBEDDED_APP_NATIVE_SOURCE_RELS "")
    if(GEA_EMBEDDED_APP_META_LENGTH GREATER 3)
        list(SUBLIST GEA_EMBEDDED_APP_META_LIST 3 -1 GEA_EMBEDDED_APP_NATIVE_SOURCE_RELS)
        # Objective-C sources are an app's Apple side; no ESP32 toolchain compiles them.
        list(FILTER GEA_EMBEDDED_APP_NATIVE_SOURCE_RELS EXCLUDE REGEX "\\.mm?$")
    endif()
    if(NOT IS_ABSOLUTE "${GEA_EMBEDDED_APP_DIR}")
        message(FATAL_ERROR "GEA_EMBEDDED_APP_META must start with the app's absolute directory (got '${GEA_EMBEDDED_APP_DIR}')")
    endif()
endif()

# A program host is firmware that loads programs at run time (a launcher
# with installed apps): the CLI sets GEA_EMBEDDED_GEAPP_HOST=1 for an app
# declaring gea.targets.esp32.geapp.host, and only that build compiles the
# program loader below. What the host does with it -- which programs, from
# where -- is the app's own code, not this file's.
set(GEA_EMBEDDED_GEAPP_HOST_BUILD NO)
if(";${GEA_EMBEDDED_APP_DEFINES};" MATCHES ";GEA_EMBEDDED_GEAPP_HOST=1;")
    set(GEA_EMBEDDED_GEAPP_HOST_BUILD YES)
endif()
set(_GEA_REQUIRED_ENVS GEA_CORE_DIR GEA_COMPILER_DIR GEA_PLUGIN_DIR GEA_ENGINE_DIR GEA_HOST_DIR GEA_CHIPS_DIR GEA_ELEMENTS_DIR)
foreach(_GEA_REQUIRED_ENV IN LISTS _GEA_REQUIRED_ENVS)
    if(NOT DEFINED ENV{${_GEA_REQUIRED_ENV}} OR "$ENV{${_GEA_REQUIRED_ENV}}" STREQUAL "")
        message(FATAL_ERROR "${_GEA_REQUIRED_ENV} is unset. Run this target through the gea CLI so npm packages are resolved first.")
    endif()
endforeach()
get_filename_component(GEA_CORE "$ENV{GEA_CORE_DIR}" REALPATH)
get_filename_component(GEA_COMPILER "$ENV{GEA_COMPILER_DIR}" REALPATH)
get_filename_component(GEA_PLUGIN "$ENV{GEA_PLUGIN_DIR}" REALPATH)
get_filename_component(GEA_ENGINE "$ENV{GEA_ENGINE_DIR}" REALPATH)
get_filename_component(GEA_HOST "$ENV{GEA_HOST_DIR}" REALPATH)
get_filename_component(GEA_CHIPS "$ENV{GEA_CHIPS_DIR}" REALPATH)
get_filename_component(GEA_ELEMENTS "$ENV{GEA_ELEMENTS_DIR}" REALPATH)
# gea_app_entry.cpp is an app-mode source exported by @geastack/core.
set(GEA_APP_ENTRY_SRC "${GEA_CORE}/gea_app_entry.cpp")
if(NOT EXISTS "${GEA_APP_ENTRY_SRC}")
    message(FATAL_ERROR "@geastack/core does not contain gea_app_entry.cpp")
endif()
# Pull the framework source/include lists from the shared manifest once at configure.
# The manifest is handed the REAL package paths, the same spelling
# `GEA_FW_APP_SENSITIVE_SOURCES` below is written in. A project that links
# `@geastack/host` into node_modules (a workspace symlink) otherwise names
# every framework source under `node_modules/@geastack/host/...` while
# `${GEA_HOST}` says `core/packages/host/...`; `list(REMOVE_ITEM)` compares
# strings, misses, and fetch.cpp/websocket.cpp are compiled a second time in
# the framework component, where the network requirements main carries for
# them do not exist (`esp_http_client.h: No such file`).
# The manifest is read with node rather than bash: Windows has no bash, so
# `bash -c "source gea_sources.sh; ..."` failed outright there and no ESP32
# target could configure. Node is already required by everything that reaches
# this file, and gea_sources.sh is now a thin wrapper over the same manifest.
set(_GEA_FW_ENV
    "GEA_CORE=${GEA_CORE}" "GEA_ENGINE_DIR=${GEA_ENGINE}" "GEA_HOST_DIR=${GEA_HOST}"
    "GEA_ELEMENTS_DIR=${GEA_ELEMENTS}")
set(_GEA_FW_MANIFEST "${GEA_CORE}/gea_sources.mjs")
execute_process(COMMAND ${CMAKE_COMMAND} -E env ${_GEA_FW_ENV} node "${_GEA_FW_MANIFEST}" cxx-sources
    OUTPUT_VARIABLE _GEA_FW_CXX OUTPUT_STRIP_TRAILING_WHITESPACE RESULT_VARIABLE _GEA_FW_RC1)
execute_process(COMMAND ${CMAKE_COMMAND} -E env ${_GEA_FW_ENV} node "${_GEA_FW_MANIFEST}" c-sources
    OUTPUT_VARIABLE _GEA_FW_C OUTPUT_STRIP_TRAILING_WHITESPACE RESULT_VARIABLE _GEA_FW_RC2)
execute_process(COMMAND ${CMAKE_COMMAND} -E env ${_GEA_FW_ENV} node "${_GEA_FW_MANIFEST}" include-flags
    OUTPUT_VARIABLE _GEA_FW_INC OUTPUT_STRIP_TRAILING_WHITESPACE RESULT_VARIABLE _GEA_FW_RC3)
if(_GEA_FW_RC1 OR _GEA_FW_RC2 OR _GEA_FW_RC3)
    message(FATAL_ERROR "gea_sources.mjs framework manifest failed (rc ${_GEA_FW_RC1}/${_GEA_FW_RC2}/${_GEA_FW_RC3})")
endif()
# -mtext-section-literals is XTENSA-ONLY (esp32, esp32-s3). The decomposed
# framework TUs each instantiate large gea_cpp_value COMDATs whose literal pools
# overflow the xtensa l32r range at link without it. RISC-V targets (esp32-p4,
# riscv32) reject the flag and don't have the limit — so it's empty there.
# Boards splice ${GEA_XTENSA_LITERALS} into their component compile options.
# App-declared defines go on the WHOLE native build, not only the app's own
# sources. These macros size framework types -- a cache-slot count changes a
# struct's layout -- so the app and the framework must be compiled with the same
# value or they disagree about that struct at link. Setting them as a build
# property reaches every component without each board target repeating them.
# IDF's component-requirements pass runs this file through `cmake -P`, where the
# build-property commands do not exist yet. That pass only collects REQUIRES, so
# skipping the defines there costs nothing.
if(COMMAND idf_build_set_property)
    foreach(_GEA_APP_DEFINE IN LISTS GEA_EMBEDDED_APP_DEFINES)
        if(_GEA_APP_DEFINE)
            idf_build_set_property(COMPILE_DEFINITIONS "${_GEA_APP_DEFINE}" APPEND)
        endif()
    endforeach()
    # The runtime sizes its allocation pools for a board when GEA_EMBEDDED_CPP_BOARD is defined
    # (gea_runtime.h: 16 KiB chunks instead of the desktop's 2 MiB). geatsc v1 defined it from
    # a board option the current compiler no longer has, so every ESP32 build lost
    # it and pooled freed memory in 2 MiB chunks that are never returned. Every build through this
    # file is a board, and the runtime only tests that the macro is defined, so it is set here for
    # the whole build: the app, main and the framework must agree on the pool layout.
    idf_build_set_property(COMPILE_DEFINITIONS "GEA_EMBEDDED_CPP_BOARD" APPEND)
    # App native code (Diagnostics' device info) reads the board's target id
    # from this string. Defining it here gives every board the same name the
    # CLI selected instead of "unknown" on boards that never set it.
    if(GEA_EMBEDDED_CPP_BOARD)
        idf_build_set_property(COMPILE_DEFINITIONS
            "GEA_EMBEDDED_BOARD_ID=\"${GEA_EMBEDDED_CPP_BOARD}\"" APPEND)
    endif()
    # Startup and the frame loop are one serialized JS mutator, even when boot
    # runs on main_task and hands the heap to an external-stack runtime task.
    # Per-OS-thread pools/collector lists would strand startup candidates with
    # their buffered bits set; the loop then mistakes those bits for graph IDs.
    # Native workers enqueue events; application callbacks run on the loop.
    idf_build_set_property(COMPILE_DEFINITIONS "GEA_RUNTIME_SINGLE_THREADED=1" APPEND)
endif()

# Linker fragments are absolute paths from the CLI. ldgen merges every
# fragment in the build into one script and each mapping names the archive it
# applies to, so which component registers them does not matter -- the shared
# gea_framework component carries them for every board.
set(GEA_EMBEDDED_APP_LDFRAGMENT_FILES "")
foreach(_GEA_APP_LDFRAGMENT IN LISTS GEA_EMBEDDED_APP_LDFRAGMENTS)
    if(NOT _GEA_APP_LDFRAGMENT)
        continue()
    endif()
    if(NOT EXISTS "${_GEA_APP_LDFRAGMENT}")
        message(FATAL_ERROR "gea.ldFragments file does not exist: ${_GEA_APP_LDFRAGMENT}")
    endif()
    list(APPEND GEA_EMBEDDED_APP_LDFRAGMENT_FILES "${_GEA_APP_LDFRAGMENT}")
endforeach()

# GEA_EMBEDDED_UI_STATE_EXTERNAL=1 in gea.defines moves the engine's task-only
# state into external RAM. That is two changes which only work together, so one
# define drives both: the engine initializes that state at runtime so it is
# .bss rather than .data (GEA_EMBEDDED_UI_STATE_DYNAMIC_INIT), and the shipped
# linker fragment sweeps that .bss to external RAM.
set(_GEA_UI_STATE_EXTERNAL OFF)
foreach(_GEA_APP_DEFINE IN LISTS GEA_EMBEDDED_APP_DEFINES)
    if(_GEA_APP_DEFINE MATCHES "^GEA_EMBEDDED_UI_STATE_EXTERNAL(=[1-9][0-9]*)?$")
        set(_GEA_UI_STATE_EXTERNAL ON)
    endif()
endforeach()
if(_GEA_UI_STATE_EXTERNAL)
    if(DEFINED CONFIG_SPIRAM_ALLOW_BSS_SEG_EXTERNAL_MEMORY AND NOT CONFIG_SPIRAM_ALLOW_BSS_SEG_EXTERNAL_MEMORY)
        message(FATAL_ERROR "GEA_EMBEDDED_UI_STATE_EXTERNAL needs CONFIG_SPIRAM_ALLOW_BSS_SEG_EXTERNAL_MEMORY=y in the app's sdkconfig")
    endif()
    if(COMMAND idf_build_set_property)
        idf_build_set_property(COMPILE_DEFINITIONS "GEA_EMBEDDED_UI_STATE_DYNAMIC_INIT=1" APPEND)
    endif()
    list(APPEND GEA_EMBEDDED_APP_LDFRAGMENT_FILES "${GEA_EMBEDDED_ROOT}/targets/esp32/ldfragments/gea_ui_state_external.lf")
endif()

set(GEA_XTENSA_LITERALS "")
if(CMAKE_CXX_COMPILER MATCHES "xtensa")
    set(GEA_XTENSA_LITERALS "-mtext-section-literals")
endif()

string(REPLACE "\n" ";" GEA_FW_CXX_SOURCES "${_GEA_FW_CXX}")
string(REPLACE "\n" ";" GEA_FW_C_SOURCES "${_GEA_FW_C}")
string(REPLACE "\n" ";" _GEA_FW_INC_FLAGS "${_GEA_FW_INC}")
set(GEA_FW_INCLUDE_DIRS "")
foreach(_f ${_GEA_FW_INC_FLAGS})
    string(REGEX REPLACE "^-I" "" _d "${_f}")
    if(_d)
        list(APPEND GEA_FW_INCLUDE_DIRS "${_d}")
    endif()
endforeach()

# Keep sources whose dependencies or compile-time behavior vary with the active
# app in main. The remaining framework sources form a stable IDF component:
# changing generated app code, network capability, or render-tuning flags no
# longer recompiles the whole framework.
set(GEA_FW_APP_SENSITIVE_SOURCES
    "${GEA_HOST}/host/audio_buffer_runtime.cpp"
    "${GEA_ENGINE}/ui/tree_render.cpp"
    "${GEA_ENGINE}/ui/tree_style.cpp"
    "${GEA_HOST}/host/fetch.cpp"
    "${GEA_HOST}/host/websocket.cpp"
    "${GEA_HOST}/host/http.cpp"
    "${GEA_HOST}/host/image.cpp"
    "${GEA_HOST}/host/rtc.cpp"
    "${GEA_HOST}/host/mjpeg.cpp"
    "${GEA_HOST}/host/tile_loader.cpp"
    "${GEA_HOST}/services/bluetooth_service.cpp"
    "${GEA_HOST}/services/network_services.cpp"
    "${GEA_CORE}/runtime.cpp"
)
list(REMOVE_ITEM GEA_FW_CXX_SOURCES ${GEA_FW_APP_SENSITIVE_SOURCES})

# A receive-only peer still releases media tracks without opening a device.
# Pair the runtime stub with the no-device driver's attach/detach hooks.
set(GEA_FW_AUDIO_STUB_SOURCES
    "${GEA_EMBEDDED_ROOT}/targets/esp32/services/audio_runtime_stub.cpp"
    "${GEA_EMBEDDED_ROOT}/targets/esp32/audio_absent.cpp"
)

# The CLI selects esp_peer and its codecs only for networked apps that
# construct an RTCPeerConnection. Keep the native peer and its component
# requirements together here so every board uses that same selection.
set(GEA_EMBEDDED_FRAMEWORK_RTC_REQUIRES "")
if(GEA_EMBEDDED_CAPABILITY_NETWORK AND GEA_EMBEDDED_CAPABILITY_RTC)
    list(APPEND GEA_FW_APP_SENSITIVE_SOURCES "${GEA_HOST}/host/rtc_esp.cpp")
    set(GEA_EMBEDDED_FRAMEWORK_RTC_REQUIRES gea_webrtc)
endif()

# Cryptography's random source, AES-GCM and P-256 through mbedTLS.
# host/crypto.cpp has no ESP-IDF versions of its own. They are linked only for
# an app that uses Cryptography.
list(APPEND GEA_FW_CXX_SOURCES "${GEA_HOST}/host/crypto_esp.cpp")

# The plugin's node analysis proved the app creates no <video> element: the
# frame loop skips video presentation, so link neither the video host nor the
# MJPEG reader only it uses. Older or opaque analyses keep both.
if(";${GEA_EMBEDDED_APP_DEFINES};" MATCHES ";GEA_UI_VIDEO_NODES=0;")
    list(REMOVE_ITEM GEA_FW_CXX_SOURCES "${GEA_HOST}/host/video.cpp")
    list(REMOVE_ITEM GEA_FW_APP_SENSITIVE_SOURCES "${GEA_HOST}/host/mjpeg.cpp")
endif()

# The direct-canvas profiling apps intentionally use a small framework slice.
# Reproduce that slice in the stable component instead of compiling the normal
# framework and relying on the linker to discard it.
if(GEA_APP_CANVAS_ONLY)
    set(GEA_FW_CXX_SOURCES
        "${GEA_ENGINE}/ui/canvas_element.cpp"
        "${GEA_ENGINE}/canvas.cpp"
        # The canvas present path retains and releases the images it draws.
        "${GEA_ENGINE}/image_store.cpp"
        "${GEA_ENGINE}/bitmap_font.cpp"
        "${GEA_ENGINE}/rasterized_font.cpp"
        "${GEA_CORE}/app_frame_perf.cpp"
        "${GEA_CORE}/runtime.cpp"
        # gea_app_entry drains a loaded program and runs worker callbacks.
        "${GEA_CORE}/program.cpp"
        "${GEA_HOST}/host/worker.cpp"
        "${GEA_CORE}/events.cpp"
        "${GEA_HOST}/host/timers.cpp"
        "${GEA_HOST}/host/display.cpp"
    )
    set(GEA_FW_C_SOURCES "${GEA_ENGINE}/vendor/AnimatedGIF/AnimatedGIF.c")
    set(GEA_FW_APP_SENSITIVE_SOURCES "")
endif()

# Digital pins and the WS2812 strand most modules carry as their "onboard LED",
# appended AFTER the direct-canvas slice above so that profile keeps them too.
# Every ESP32 board gets them, and deliberately so: on a board with no display
# these pins are the only output an app can reach, and a capability gate would
# mean a headless board's one way to say anything depends on a flag nobody sets.
list(APPEND GEA_FW_CXX_SOURCES
    "${GEA_HOST}/host/gpio.cpp"
    "${GEA_EMBEDDED_ROOT}/targets/esp32/gpio.cpp"
    "${GEA_EMBEDDED_ROOT}/targets/esp32/uart.cpp"
    "${GEA_EMBEDDED_ROOT}/targets/esp32/esp_now.cpp"
)

# The app-facing I2C bus and deep sleep (host/device_io.h). When the CLI's
# analysis proved the app uses neither I2C nor Power, the answers-unavailable
# stand-in replaces it, so the I2C master driver and the bus stay out. Without
# the define (an older CLI) the real one stays linked.
if(NOT DEFINED GEA_EMBEDDED_CAPABILITY_DEVICE_IO OR GEA_EMBEDDED_CAPABILITY_DEVICE_IO)
    list(APPEND GEA_FW_CXX_SOURCES "${GEA_EMBEDDED_ROOT}/targets/esp32/device_io.cpp")
else()
    list(APPEND GEA_FW_CXX_SOURCES "${GEA_EMBEDDED_ROOT}/targets/esp32/device_io_absent.cpp")
endif()

# A program host's loader (geapp/geapp_loader.h), its export table and the
# flash volume programs run from in place.
if(GEA_EMBEDDED_GEAPP_HOST_BUILD)
    list(APPEND GEA_FW_CXX_SOURCES
        "${GEA_EMBEDDED_ROOT}/targets/esp32/geapp/geapp_loader.cpp"
        "${GEA_EMBEDDED_ROOT}/targets/esp32/geapp/geapp_exports.cpp"
    )
    list(APPEND GEA_FW_C_SOURCES "${GEA_EMBEDDED_ROOT}/targets/esp32/geapp/geapp_flash_vfs.c")
    list(APPEND GEA_FW_INCLUDE_DIRS "${GEA_EMBEDDED_ROOT}/targets/esp32/geapp")
endif()

# The one wrapper of ESP-IDF's panic handler; boards and Home hook into it
# (services/panic_hook.cpp) rather than wrapping it themselves.
list(APPEND GEA_FW_CXX_SOURCES "${GEA_EMBEDDED_ROOT}/targets/esp32/services/panic_hook.cpp")

# The ESP32-S3's ROM memmove copies byte by byte (services/memmove.cpp).
if(CONFIG_IDF_TARGET_ESP32S3)
    list(APPEND GEA_FW_CXX_SOURCES "${GEA_EMBEDDED_ROOT}/targets/esp32/services/memmove.cpp")
endif()

# Runs a busy app's code from PSRAM on the ESP32-S3; empty elsewhere.
list(APPEND GEA_FW_CXX_SOURCES "${GEA_EMBEDDED_ROOT}/targets/esp32/services/hot_code.cpp")

function(gea_framework_compile_definitions)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE ${ARGN})
    if(TARGET idf::gea_framework)
        idf_component_get_property(_gea_framework_lib gea_framework COMPONENT_LIB)
        target_compile_definitions(${_gea_framework_lib} PRIVATE ${ARGN})
    endif()
endfunction()

function(gea_framework_compile_options)
    target_compile_options(${COMPONENT_LIB} PRIVATE ${ARGN})
    if(TARGET idf::gea_framework)
        idf_component_get_property(_gea_framework_lib gea_framework COMPONENT_LIB)
        target_compile_options(${_gea_framework_lib} PRIVATE ${ARGN})
    endif()
endfunction()

function(gea_framework_inherit_build_settings)
    if(NOT TARGET idf::gea_framework)
        return()
    endif()

    idf_component_get_property(_gea_framework_lib gea_framework COMPONENT_LIB)
    get_target_property(_gea_framework_definitions ${COMPONENT_LIB} COMPILE_DEFINITIONS)
    if(_gea_framework_definitions)
        # These definitions only affect sources deliberately retained in main.
        # Filtering them keeps active-app capability/tuning changes from
        # invalidating the stable framework component.
        list(FILTER _gea_framework_definitions EXCLUDE REGEX
            "^(GEA_EMBEDDED_APP_USES_BLE|GEA_EMBEDDED_APP_USES_AUDIO|GEA_EMBEDDED_APP_USES_FLASH_IO|GEA_EMBEDDED_BLE_DISABLED|GEA_EMBEDDED_AUDIO_UNUSED|GEA_EMBEDDED_ENABLE_HTTPS|GEA_EMBEDDED_WIFI_DISABLED|GEA_EMBEDDED_DISPLAY_FUSE_REPLAY_FLUSH|GEA_EMBEDDED_SUBTREE_REVEAL_CHECK|GEA_EMBEDDED_SKIP_POSITION_INLINE_RECORD)(=.*)?$")
        target_compile_definitions(${_gea_framework_lib} PRIVATE ${_gea_framework_definitions})
    endif()

    get_target_property(_gea_framework_options ${COMPONENT_LIB} COMPILE_OPTIONS)
    if(_gea_framework_options)
        set(_gea_framework_stable_options "")
        set(_gea_skip_iquote_path FALSE)
        foreach(_gea_option IN LISTS _gea_framework_options)
            if(_gea_skip_iquote_path)
                set(_gea_skip_iquote_path FALSE)
            elseif(_gea_option STREQUAL "-iquote")
                # Generated app headers are private to main. Inheriting their
                # app-specific path changes every framework compile command and
                # defeats component/cache reuse even though framework sources
                # do not include those headers.
                set(_gea_skip_iquote_path TRUE)
            else()
                list(APPEND _gea_framework_stable_options "${_gea_option}")
            endif()
        endforeach()
        target_compile_options(${_gea_framework_lib} PRIVATE ${_gea_framework_stable_options})
    endif()

    # Generated app code can first pull a host bridge from the framework and a
    # platform driver from main after IDF has already visited that driver's SDK
    # libraries. This cycle applies to every runtime (e.g. the Mosaico DVP/JPEG
    # camera), not only the small canvas graph. Rescan the generated app and the
    # complete selected IDF component set together. Only referenced members are
    # extracted; this does not force unused SDK objects into the firmware.
    # main is a static archive, so publish the group through its link interface
    # for the final ELF link rather than setting archive-private link options.
    idf_build_get_property(_gea_components BUILD_COMPONENTS)
    set(_gea_rescan "${GEATSC_ARCHIVE}")
    foreach(_gea_component IN LISTS _gea_components)
        idf_component_get_property(_gea_lib ${_gea_component} COMPONENT_LIB)
        if(TARGET ${_gea_lib})
            get_target_property(_gea_lib_type ${_gea_lib} TYPE)
            if(_gea_lib_type STREQUAL "STATIC_LIBRARY")
                list(APPEND _gea_rescan "$<TARGET_FILE:${_gea_lib}>")
            endif()
        endif()
    endforeach()
    list(JOIN _gea_rescan "$<COMMA>" _gea_rescan_args)
    target_link_libraries(${COMPONENT_LIB} INTERFACE
        "-Wl$<COMMA>--start-group$<COMMA>${_gea_rescan_args}$<COMMA>--end-group")

endfunction()

# Applied from the shared gea_framework component, which every board requires.
# Link options published through its INTERFACE reach the final executable link,
# and binary data compiled into libgea_framework.a resolves for main the same
# way it would have there -- so an app gets both without any board target
# repeating them.
function(gea_apply_app_native_build)
    # Runtime::run() calls gea_app_native_boot() if an app defines one, through a
    # weak declaration. A weak undefined reference does NOT pull an object out of
    # a static archive, and every app native source is archived into libmain.a --
    # so without this the hook would silently link as null. `-u` enters the name
    # as a real undefined symbol, which does pull the member.
    #
    # Only when the app actually spells the hook. `-u` makes the reference
    # STRONG, so ld must resolve it -- name it for an app that never defines one
    # and the link fails outright with "undefined reference to
    # gea_app_native_boot". The flag is what pulls a hook that exists; where none
    # exists the weak reference is meant to stay null, and naming the symbol is
    # what stops it from doing so.
    #
    # "Has native sources" is NOT the same question: an app may bring native code
    # that is pure library surface reached from TS (e-reader's epub_archive.cpp)
    # and define no boot hook at all -- that spelling failed the link for every
    # such app. Ask the real question instead, by reading the app's own native
    # sources at configure time. CMake re-runs when any of them changes, so a hook
    # added or removed later re-decides this on the next build.
    set(_GEA_APP_DEFINES_NATIVE_BOOT NO)
    foreach(_GEA_EMBEDDED_APP_NATIVE_SOURCE_REL IN LISTS GEA_EMBEDDED_APP_NATIVE_SOURCE_RELS)
        set(_GEA_APP_NATIVE_SOURCE "${GEA_EMBEDDED_APP_DIR}/${_GEA_EMBEDDED_APP_NATIVE_SOURCE_REL}")
        if(EXISTS "${_GEA_APP_NATIVE_SOURCE}")
            set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${_GEA_APP_NATIVE_SOURCE}")
            file(STRINGS "${_GEA_APP_NATIVE_SOURCE}" _GEA_APP_BOOT_HIT REGEX "gea_app_native_boot[ \t]*\\(")
            if(_GEA_APP_BOOT_HIT)
                set(_GEA_APP_DEFINES_NATIVE_BOOT YES)
            endif()
        endif()
    endforeach()
    if(_GEA_APP_DEFINES_NATIVE_BOOT)
        target_link_options(${COMPONENT_LIB} INTERFACE "-Wl,-u,gea_app_native_boot")
    endif()

    # The same archive trap holds the app's embedded assets. host/image.cpp looks
    # assets up through a weak gea_embedded_asset_lookup, and the generated table
    # that defines it (gea_embedded_assets_generated.cpp) is archived into
    # libmain.a. Only a strong reference pulls that member: an app whose
    # <img src> names an asset symbol pulled it by accident, while an app that
    # loads its assets by path alone (loadAssetImage, bubble-grid's icons) linked
    # the lookup as null and every image came back empty. Every ESP32 board
    # compiles the table, and both the generator and the boards' configure-time
    # stub define the symbol, so naming it always resolves.
    target_link_options(${COMPONENT_LIB} INTERFACE "-Wl,-u,gea_embedded_asset_lookup")

    # services/panic_hook.cpp: the shared panic handler wrapper.
    target_link_options(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=esp_panic_handler" "-Wl,-u,__wrap_esp_panic_handler")

    # services/memmove.cpp: word copies in place of the ESP32-S3 ROM's.
    if(CONFIG_IDF_TARGET_ESP32S3)
        target_link_options(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=memmove" "-Wl,-u,__wrap_memmove")
    endif()

    # Home exports its own symbols to the programs it loads. The table is a
    # reserved array filled from the linked ELF's symbol table after the link
    # and before elf2image (geapp/home-exports.mjs), so every address in it is
    # the final one. Home's public API -- every public definition in the
    # framework, Home's services, libc, libm, libstdc++ and libgcc -- survives
    # --gc-sections through a linker script of EXTERN() entries that
    # geapp/home-keep.mjs writes from those archives before every link, so a
    # program can call what Home itself never does.
    if(GEA_EMBEDDED_GEAPP_HOST_BUILD)
        target_link_options(${COMPONENT_LIB} INTERFACE "-Wl,-u,gea_home_exports")
        set(_gea_keep_script "${CMAKE_BINARY_DIR}/geapp-keep.ld")
        if(NOT EXISTS "${_gea_keep_script}")
            file(WRITE "${_gea_keep_script}" "/* written by home-keep.mjs before every link */\n")
        endif()
        target_link_options(${COMPONENT_LIB} INTERFACE "${_gea_keep_script}")
        # The table sizes the build derives from Home's last link
        # (home-exports.mjs sizeHomeTables). Written with the defaults on the
        # first configure, so the compiler's dependency file always names it
        # and a resize recompiles geapp_exports.cpp.
        set(_gea_table_dir "${CMAKE_BINARY_DIR}/geapp-generated")
        if(NOT EXISTS "${_gea_table_dir}/geapp_table_capacity.h")
            file(WRITE "${_gea_table_dir}/geapp_table_capacity.h" "// Written by the build from what the last link needed (home-exports.mjs).\n")
        endif()
        target_include_directories(${COMPONENT_LIB} PRIVATE "${_gea_table_dir}")
        # A deferred call's arguments are expanded when it runs, in the project
        # directory's scope, so these travel as global properties.
        set_property(GLOBAL PROPERTY GEA_GEAPP_SCRIPT_DIR "${GEA_EMBEDDED_ROOT}/targets/esp32/geapp")
        set_property(GLOBAL PROPERTY GEA_GEAPP_FRAMEWORK_LIB "${COMPONENT_LIB}")
        set_property(GLOBAL PROPERTY GEA_GEAPP_KEEP_LD "${_gea_keep_script}")
        cmake_language(DEFER DIRECTORY "${CMAKE_SOURCE_DIR}" CALL gea_geapp_fill_exports)
    endif()

    foreach(_GEA_APP_LINK_OPTION IN LISTS GEA_EMBEDDED_APP_LINK_OPTIONS)
        if(_GEA_APP_LINK_OPTION)
            target_link_options(${COMPONENT_LIB} INTERFACE "${_GEA_APP_LINK_OPTION}")
        endif()
    endforeach()

    # `symbol=file`: the name the firmware refers to the bytes by, and where
    # they come from. Split on the FIRST '=' so a path may contain one.
    foreach(_GEA_APP_EMBED IN LISTS GEA_EMBEDDED_APP_EMBED_FILES)
        if(NOT _GEA_APP_EMBED)
            continue()
        endif()
        string(FIND "${_GEA_APP_EMBED}" "=" _GEA_APP_EMBED_SPLIT)
        if(_GEA_APP_EMBED_SPLIT LESS 1)
            message(FATAL_ERROR "gea.targets.esp32.embedFiles entry is not symbol=file: ${_GEA_APP_EMBED}")
        endif()
        string(SUBSTRING "${_GEA_APP_EMBED}" 0 ${_GEA_APP_EMBED_SPLIT} _GEA_APP_EMBED_SYMBOL)
        math(EXPR _GEA_APP_EMBED_REST "${_GEA_APP_EMBED_SPLIT} + 1")
        string(SUBSTRING "${_GEA_APP_EMBED}" ${_GEA_APP_EMBED_REST} -1 _GEA_APP_EMBED_FILE)
        if(NOT EXISTS "${_GEA_APP_EMBED_FILE}")
            message(FATAL_ERROR "gea.targets.esp32.embedFiles file does not exist: ${_GEA_APP_EMBED_FILE}")
        endif()
        target_add_binary_data(${COMPONENT_LIB} "${_GEA_APP_EMBED_FILE}" BINARY
                               RENAME_TO ${_GEA_APP_EMBED_SYMBOL} DEPENDS "${_GEA_APP_EMBED_FILE}")
    endforeach()

    # `partition=file`: written to that named data partition at flash time,
    # which is a different thing from the embedded copy above. An app may want
    # both -- the pedal repairs a stale factory partition from the embedded one.
    foreach(_GEA_APP_PAYLOAD IN LISTS GEA_EMBEDDED_APP_PARTITION_DATA)
        if(NOT _GEA_APP_PAYLOAD)
            continue()
        endif()
        string(FIND "${_GEA_APP_PAYLOAD}" "=" _GEA_APP_PAYLOAD_SPLIT)
        if(_GEA_APP_PAYLOAD_SPLIT LESS 1)
            message(FATAL_ERROR "partition payload is not partition=file: ${_GEA_APP_PAYLOAD}")
        endif()
        string(SUBSTRING "${_GEA_APP_PAYLOAD}" 0 ${_GEA_APP_PAYLOAD_SPLIT} _GEA_APP_PAYLOAD_NAME)
        math(EXPR _GEA_APP_PAYLOAD_REST "${_GEA_APP_PAYLOAD_SPLIT} + 1")
        string(SUBSTRING "${_GEA_APP_PAYLOAD}" ${_GEA_APP_PAYLOAD_REST} -1 _GEA_APP_PAYLOAD_FILE)
        esptool_py_flash_to_partition(flash "${_GEA_APP_PAYLOAD_NAME}" "${_GEA_APP_PAYLOAD_FILE}")
    endforeach()
endfunction()

# Deferred to the project directory, where the executable target exists.
function(gea_geapp_fill_exports)
    get_property(script_dir GLOBAL PROPERTY GEA_GEAPP_SCRIPT_DIR)
    get_property(framework_lib GLOBAL PROPERTY GEA_GEAPP_FRAMEWORK_LIB)
    get_property(keep_ld GLOBAL PROPERTY GEA_GEAPP_KEEP_LD)
    set(exports_script "${script_dir}/home-exports.mjs")
    idf_build_get_property(_gea_executable EXECUTABLE)
    if(NOT _gea_executable OR NOT TARGET ${_gea_executable})
        set(_gea_executable "${CMAKE_PROJECT_NAME}.elf")
    endif()
    get_filename_component(_gea_toolchain_dir "${CMAKE_CXX_COMPILER}" DIRECTORY)
    get_filename_component(_gea_compiler_name "${CMAKE_CXX_COMPILER}" NAME)
    string(REPLACE "g++" "readelf" _gea_readelf_name "${_gea_compiler_name}")
    # The archives programs build against: the framework and Home's own
    # services (the toolchain's libraries home-keep.mjs finds by asking the
    # compiler with the build's flags).
    set(_gea_keep_archives "$<TARGET_FILE:${framework_lib}>")
    idf_component_get_property(_gea_main_lib main COMPONENT_LIB)
    if(_gea_main_lib AND TARGET ${_gea_main_lib})
        list(APPEND _gea_keep_archives "$<TARGET_FILE:${_gea_main_lib}>")
    endif()
    separate_arguments(_gea_cxx_flags NATIVE_COMMAND "${CMAKE_CXX_FLAGS}")
    add_custom_command(TARGET ${_gea_executable} PRE_LINK
        COMMAND node "${script_dir}/home-keep.mjs" "${keep_ld}" "${CMAKE_NM}" "${CMAKE_CXX_COMPILER}" "${CMAKE_BINARY_DIR}"
                --flags ${_gea_cxx_flags} -- ${_gea_keep_archives}
        COMMENT "Keeping Home's public API for the programs it loads"
        VERBATIM)
    add_custom_command(TARGET ${_gea_executable} POST_BUILD
        COMMAND node "${exports_script}"
                "$<TARGET_FILE:${_gea_executable}>" "${_gea_toolchain_dir}/${_gea_readelf_name}"
                --list "$<TARGET_FILE:${_gea_executable}>.exports"
        COMMENT "Filling the Home export table"
        VERBATIM)
endfunction()
