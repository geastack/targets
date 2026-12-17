include("${CMAKE_CURRENT_LIST_DIR}/../../../cmake/gea_build_config.cmake")
cmake_minimum_required(VERSION 3.13)

set(PICO_BOARD_HEADER_DIRS "${CMAKE_CURRENT_LIST_DIR}/boards" CACHE STRING "Pico board header search dirs")
set(PICO_BOARD waveshare_rp2350_touch_amoled_2_41 CACHE STRING "Pico SDK board")
set(PICO_PLATFORM rp2350 CACHE STRING "Pico SDK platform")
# geatsc lowers JS throw/try to C++ exceptions; the SDK defaults to -fno-exceptions.
set(PICO_CXX_ENABLE_EXCEPTIONS 1)

if(DEFINED ENV{PICO_SDK_PATH})
    include("$ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake")
elseif(DEFINED PICO_SDK_PATH)
    include("${PICO_SDK_PATH}/external/pico_sdk_import.cmake")
else()
    message(FATAL_ERROR "PICO_SDK_PATH is required to build the RP2350 target.")
endif()

project(gea_rp2350_touch_amoled_241 C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 20)

pico_sdk_init()

get_filename_component(GEA_TARGETS_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../../.." ABSOLUTE)
foreach(_GEA_REQUIRED_ENV GEA_CORE_DIR GEA_COMPILER_DIR GEA_CHIPS_DIR GEA_ENGINE_DIR GEA_HOST_DIR GEA_ELEMENTS_DIR)
    if(NOT DEFINED ENV{${_GEA_REQUIRED_ENV}} OR "$ENV{${_GEA_REQUIRED_ENV}}" STREQUAL "")
        message(FATAL_ERROR "${_GEA_REQUIRED_ENV} is unset. Run this target through the gea CLI so npm packages are resolved first.")
    endif()
endforeach()
get_filename_component(GEA_CORE "$ENV{GEA_CORE_DIR}" REALPATH)
get_filename_component(GEA_COMPILER "$ENV{GEA_COMPILER_DIR}" REALPATH)
# The compiler is the one GEA_COMPILER_DIR names, passed to the codegen script
# explicitly as every ESP32 target does: left out, the script falls back to the
# installed @geastack/compiler and an override silently builds with the release.
# Its dist and the runtime headers it copies into each app are codegen inputs,
# so switching compiler, or editing a header, regenerates the app's C++.
set(GEA_GEATSC_BIN "${GEA_COMPILER}/dist/cli.js")
file(GLOB_RECURSE GEA_GEATSC_DEPS CONFIGURE_DEPENDS
    "${GEA_COMPILER}/dist/*.js"
    "${GEA_COMPILER}/src/targets/cpp/runtime/*.h"
    "${GEA_COMPILER}/src/targets/cpp/runtime/*.cpp"
)
get_filename_component(GEA_CHIPS "$ENV{GEA_CHIPS_DIR}" REALPATH)
get_filename_component(GEA_ENGINE "$ENV{GEA_ENGINE_DIR}" REALPATH)
get_filename_component(GEA_HOST "$ENV{GEA_HOST_DIR}" REALPATH)
get_filename_component(GEA_ELEMENTS "$ENV{GEA_ELEMENTS_DIR}" REALPATH)
include("${GEA_TARGETS_ROOT}/targets/cmake/geatsc_generated_archive.cmake")
set(GEA_RP2350_LAYER "${GEA_TARGETS_ROOT}/targets/rp2350/shared")
set(GEA_EMBEDDED_CSS_DEVICE_PIXEL_RATIO "1.5" CACHE STRING "Logical CSS px to physical pixel scale for this board")
# RM690B0 hardware scan direction. Fonts, layout, scanout and the touch
# transform must agree on the viewport from the first frame.
if("GEA_RP2350_RM690B0_LANDSCAPE=1" IN_LIST GEA_EMBEDDED_APP_DEFINES)
    set(GEA_EMBEDDED_DISPLAY_WIDTH 600)
    set(GEA_EMBEDDED_DISPLAY_HEIGHT 450)
else()
    set(GEA_EMBEDDED_DISPLAY_WIDTH 450)
    set(GEA_EMBEDDED_DISPLAY_HEIGHT 600)
endif()
set(GEA_EMBEDDED_CPP_BOARD "waveshare-rp2350-amoled-2.41" CACHE STRING "Board profile passed to geatsc for C++ target selection")
set(GEA_EMBEDDED_TTF_RUNTIME_FONTS OFF CACHE BOOL "Use runtime TTF rasterization instead of baked embedded font atlases")
set(GEA_RP2350_STARTUP_TRACE OFF CACHE BOOL "Log app startup milestones over USB stdio")
set(GEA_EMBEDDED_TTF_RUNTIME_TRACE OFF CACHE BOOL "Log runtime TTF font cache milestones over USB stdio")

add_executable(gea_rp2350_touch_amoled_241_bringup
    main/bringup.cpp
    "${GEA_CHIPS}/displays/rm690b0/rm690b0.cpp"
    "${GEA_CHIPS}/imu/qmi8658/qmi8658.cpp"
    "${GEA_CHIPS}/power/eta6098/eta6098.cpp"
    "${GEA_CHIPS}/rtc/pcf85063/pcf85063.cpp"
    "${GEA_CHIPS}/touch/ft6336/ft6336.cpp"
)

target_include_directories(gea_rp2350_touch_amoled_241_bringup PRIVATE
    main/include
    "${GEA_CHIPS}"
)

target_compile_definitions(gea_rp2350_touch_amoled_241_bringup PRIVATE
    GEA_EMBEDDED_DISPLAY_WIDTH=${GEA_EMBEDDED_DISPLAY_WIDTH}
    GEA_EMBEDDED_DISPLAY_HEIGHT=${GEA_EMBEDDED_DISPLAY_HEIGHT}
    GEA_EMBEDDED_DISPLAY_NATIVE_WIDTH=${GEA_EMBEDDED_DISPLAY_WIDTH}
    GEA_EMBEDDED_DISPLAY_NATIVE_HEIGHT=${GEA_EMBEDDED_DISPLAY_HEIGHT}
)

target_link_libraries(gea_rp2350_touch_amoled_241_bringup
    pico_stdlib
    hardware_adc
    hardware_gpio
    hardware_i2c
)

pico_enable_stdio_usb(gea_rp2350_touch_amoled_241_bringup 1)
pico_enable_stdio_uart(gea_rp2350_touch_amoled_241_bringup 0)
pico_add_extra_outputs(gea_rp2350_touch_amoled_241_bringup)

set(GEA_EMBEDDED_APP "" CACHE STRING "Gea app id to compile into the RP2350 firmware")

if(GEA_EMBEDDED_APP)
    find_program(NODE_EXECUTABLE NAMES node)
    if(NOT NODE_EXECUTABLE)
        message(FATAL_ERROR "Node.js is required to build Gea apps for RP2350.")
    endif()

    # App metadata (root;entry;runtime;native sources...) is resolved once by
    # the gea CLI and passed as -DGEA_EMBEDDED_APP_META (and in the environment).
    if(NOT GEA_EMBEDDED_APP_META AND DEFINED ENV{GEA_EMBEDDED_APP_META})
        set(GEA_EMBEDDED_APP_META "$ENV{GEA_EMBEDDED_APP_META}")
    endif()
    if(NOT GEA_EMBEDDED_APP_META)
        message(FATAL_ERROR "GEA_EMBEDDED_APP_META is unset for app '${GEA_EMBEDDED_APP}'. Run this target through the gea CLI: gea build --board <alias> --app ${GEA_EMBEDDED_APP}")
    endif()
    set(GEA_APP_META_LIST "${GEA_EMBEDDED_APP_META}")
    # Element 0 is the app's absolute directory (see gea_framework.cmake).
    list(GET GEA_APP_META_LIST 0 GEA_APP_DIR)
    list(GET GEA_APP_META_LIST 1 GEA_APP_ENTRY)
    set(GEA_APP_NATIVE_SOURCE_RELS "")
    list(LENGTH GEA_APP_META_LIST GEA_APP_META_LENGTH)
    if(GEA_APP_META_LENGTH GREATER 3)
        list(SUBLIST GEA_APP_META_LIST 3 -1 GEA_APP_NATIVE_SOURCE_RELS)
    endif()

    if(NOT IS_ABSOLUTE "${GEA_APP_DIR}")
        message(FATAL_ERROR "GEA_EMBEDDED_APP_META must start with the app's absolute directory (got '${GEA_APP_DIR}')")
    endif()
    if(NOT EXISTS "${GEA_APP_DIR}/package.json")
        message(FATAL_ERROR "Gea app '${GEA_EMBEDDED_APP}' not found at ${GEA_APP_DIR}.")
    endif()

    set(GEA_APP_BUILD_DIR "${CMAKE_BINARY_DIR}/apps/${GEA_EMBEDDED_APP}")
    set_property(SOURCE "${GEA_RP2350_LAYER}/app.cpp" APPEND PROPERTY
        COMPILE_DEFINITIONS "GEA_RP2350_APP_ID=\"${GEA_EMBEDDED_APP}\"")
    set(GEA_APP_PLUGIN_ARGS "")
    foreach(plugin IN LISTS GEA_EMBEDDED_APP_GEATSC_PLUGINS)
        list(APPEND GEA_APP_PLUGIN_ARGS --extra-geatsc-plugin "${plugin}")
    endforeach()
    set(GEA_APP_STAMP "${GEA_APP_BUILD_DIR}/.geatsc.stamp")
    set(GEA_APP_SOURCE_LIST "${GEA_APP_BUILD_DIR}/geatsc-sources.txt")
    set(GEA_APP_GEATSC_ARCHIVE "${GEA_APP_BUILD_DIR}/libgea_app_geatsc.a")
    set(GEA_APP_NATIVE_HEADERS_H "${GEA_APP_BUILD_DIR}/gea_app_native_headers.h")
    set(GEA_APP_FONT_CPP "${GEA_APP_BUILD_DIR}/gea_embedded_font_generated.cpp")
    set(GEA_APP_ASSET_CPP "${GEA_APP_BUILD_DIR}/gea_embedded_assets_generated.cpp")
    set(GEA_APP_NATIVE_SOURCES "")
    set(GEA_APP_PIO_SOURCES "")
    set(GEA_APP_NATIVE_INCLUDE_DIRS "")
    set(GEA_APP_NATIVE_HEADER_INCLUDES "")
    foreach(GEA_APP_NATIVE_SOURCE_REL IN LISTS GEA_APP_NATIVE_SOURCE_RELS)
        set(GEA_APP_NATIVE_SOURCE "${GEA_APP_DIR}/${GEA_APP_NATIVE_SOURCE_REL}")
        if(NOT EXISTS "${GEA_APP_NATIVE_SOURCE}")
            message(FATAL_ERROR "App native source not found: ${GEA_APP_NATIVE_SOURCE}")
        endif()
        if(GEA_APP_NATIVE_SOURCE MATCHES "[.]pio$")
            list(APPEND GEA_APP_PIO_SOURCES "${GEA_APP_NATIVE_SOURCE}")
            continue()
        endif()
        if(GEA_APP_NATIVE_SOURCE MATCHES "[.]ram[.]cpp$")
            set_source_files_properties("${GEA_APP_NATIVE_SOURCE}" PROPERTIES COMPILE_OPTIONS "-O3;-ffast-math;-fno-exceptions")
        endif()
        list(APPEND GEA_APP_NATIVE_SOURCES "${GEA_APP_NATIVE_SOURCE}")
        get_filename_component(GEA_APP_NATIVE_SOURCE_DIR "${GEA_APP_NATIVE_SOURCE}" DIRECTORY)
        list(APPEND GEA_APP_NATIVE_INCLUDE_DIRS "${GEA_APP_NATIVE_SOURCE_DIR}")
        get_filename_component(GEA_APP_NATIVE_SOURCE_EXT "${GEA_APP_NATIVE_SOURCE}" EXT)
        if(GEA_APP_NATIVE_SOURCE_EXT MATCHES "^\\.(cc|cpp|cxx)$")
            get_filename_component(GEA_APP_NATIVE_SOURCE_BASE "${GEA_APP_NATIVE_SOURCE}" NAME_WE)
            foreach(GEA_APP_NATIVE_HEADER_EXT h hh hpp hxx)
                set(GEA_APP_NATIVE_HEADER "${GEA_APP_NATIVE_SOURCE_DIR}/${GEA_APP_NATIVE_SOURCE_BASE}.${GEA_APP_NATIVE_HEADER_EXT}")
                if(EXISTS "${GEA_APP_NATIVE_HEADER}")
                    list(APPEND GEA_APP_NATIVE_HEADER_INCLUDES "${GEA_APP_NATIVE_HEADER}")
                    break()
                endif()
            endforeach()
        elseif(GEA_APP_NATIVE_SOURCE_EXT MATCHES "^\\.(h|hh|hpp|hxx)$")
            list(APPEND GEA_APP_NATIVE_HEADER_INCLUDES "${GEA_APP_NATIVE_SOURCE}")
        endif()
    endforeach()
    list(REMOVE_DUPLICATES GEA_APP_NATIVE_INCLUDE_DIRS)
    list(REMOVE_DUPLICATES GEA_APP_NATIVE_HEADER_INCLUDES)

    set(GEA_NATIVE_INCLUDES "#pragma once\n")
    foreach(GEA_APP_NATIVE_HEADER IN LISTS GEA_APP_NATIVE_HEADER_INCLUDES)
        string(APPEND GEA_NATIVE_INCLUDES "#include \"${GEA_APP_NATIVE_HEADER}\"\n")
    endforeach()

    file(CONFIGURE OUTPUT "${GEA_APP_NATIVE_HEADERS_H}" CONTENT "${GEA_NATIVE_INCLUDES}" @ONLY)

    file(GLOB_RECURSE GEA_APP_INPUTS CONFIGURE_DEPENDS
        "${GEA_APP_DIR}/*.css"
        "${GEA_APP_DIR}/*.ts"
        "${GEA_APP_DIR}/*.tsx"
        "${GEA_APP_DIR}/*.ttf"
        "${GEA_APP_DIR}/*.otf"
        "${GEA_APP_DIR}/package.json"
        "${GEA_APP_DIR}/vite.config.*"
    )

    set(GEA_EMBEDDED_FONT_ARGS "")
    if(GEA_EMBEDDED_TTF_RUNTIME_FONTS)
        list(APPEND GEA_EMBEDDED_FONT_ARGS --runtime-ttf-fonts)
    endif()

    # --cpp-prelude-symbol: emit the CSS/prelude registration as a function
    # instead of a file-scope global. At static-init time only the small SRAM
    # newlib heap exists (PSRAM comes up in main's memoryInit), and a large app
    # stylesheet OOM-panics the boot; main() calls the symbol after memoryInit
    # so the registration allocates from PSRAM.
    add_custom_command(
        OUTPUT "${GEA_APP_STAMP}"
        BYPRODUCTS
            "${GEA_APP_SOURCE_LIST}"
            "${GEA_APP_BUILD_DIR}/entry.cpp"
            "${GEA_APP_BUILD_DIR}/generated_support.hpp"
            "${GEA_APP_FONT_CPP}"
            "${GEA_APP_ASSET_CPP}"
            "${GEA_APP_BUILD_DIR}/gea_embedded_font_generated.h"
            "${GEA_APP_BUILD_DIR}/runtime_pch.h"
            "${GEA_APP_BUILD_DIR}/runtime.cpp"
        COMMAND "${CMAKE_COMMAND}" -E make_directory "${GEA_APP_BUILD_DIR}"
        COMMAND "${NODE_EXECUTABLE}"
            "${GEA_CORE}/scripts/build-gea-vite-geatsc.mjs"
            --build-config "${GEA_BUILD_CONFIG_JSON}"
            --app-dir "${GEA_APP_DIR}"
            --entry "${GEA_APP_ENTRY}"
            --out-dir "${GEA_APP_BUILD_DIR}"
            --geatsc-bin "${GEA_GEATSC_BIN}"
            --gea-ir-backend
            --cooperative-workers
            --cpp-prelude-symbol gea_plugin_cpp_register_prelude
            --pixel-panel-endian 1
            --font-viewport-width ${GEA_EMBEDDED_DISPLAY_WIDTH}
            --font-viewport-height ${GEA_EMBEDDED_DISPLAY_HEIGHT}
            --font-device-pixel-ratio ${GEA_EMBEDDED_CSS_DEVICE_PIXEL_RATIO}
            --allow-any
            ${GEA_APP_PLUGIN_ARGS}
            ${GEA_EMBEDDED_FONT_ARGS}
        COMMAND "${CMAKE_COMMAND}" -E touch "${GEA_APP_STAMP}"
        DEPENDS
            "${GEA_BUILD_CONFIG_JSON}"
            "${GEA_CORE}/scripts/gea-worker-modules.mjs"
            "${GEA_CORE}/scripts/build-gea-vite-geatsc.mjs"
            "${GEA_CORE}/scripts/generate-gea-embedded-fonts.mjs"
            ${GEA_APP_INPUTS}
            ${GEA_EMBEDDED_APP_GEATSC_PLUGINS}
            "${CMAKE_CURRENT_LIST_FILE}"
            "${GEA_GEATSC_BIN}"
            ${GEA_GEATSC_DEPS}
        VERBATIM
    )
    add_custom_target(gea_rp2350_touch_amoled_241_codegen DEPENDS "${GEA_APP_STAMP}")

    set_source_files_properties(
        "${GEA_APP_FONT_CPP}"
        "${GEA_APP_ASSET_CPP}"
        PROPERTIES GENERATED TRUE
    )

    file(GLOB GEA_ENGINE_UI_SOURCES CONFIGURE_DEPENDS
        "${GEA_ENGINE}/ui/*.cpp"
    )

    set(GEA_ENGINE_SOURCES
        "${GEA_ENGINE}/vendor/AnimatedGIF/AnimatedGIF.c"
        "${GEA_ENGINE}/bitmap_font.cpp"
        "${GEA_ENGINE}/canvas.cpp"
        "${GEA_ENGINE}/image_store.cpp"
        # Animation sampling for ui/lottie_element.cpp, included by the glob above.
        "${GEA_ENGINE}/lottie_player.cpp"
        "${GEA_ENGINE}/rasterized_font.cpp"
        "${GEA_ENGINE}/touch_runtime.cpp"
        "${GEA_CORE}/app_frame_perf.cpp"
        "${GEA_CORE}/events.cpp"
        "${GEA_CORE}/gea_app_entry.cpp"
        "${GEA_CORE}/program.cpp"
        "${GEA_ELEMENTS}/ui/camera_element.cpp"
        "${GEA_ELEMENTS}/ui/virtual_list.cpp"
        "${GEA_HOST}/host/gpio.cpp"
        "${GEA_HOST}/input.cpp"
        "${GEA_HOST}/host/image.cpp"
        "${GEA_HOST}/host/timers.cpp"
        "${GEA_HOST}/host/worker.cpp"
        ${GEA_ENGINE_UI_SOURCES}
    )

    # Even in PSRAM, four distinct 117 px
    # labels can retain 180 KiB before the next growth needs a contiguous
    # replacement. Keep only the current label in each active render bank.
    set_property(SOURCE "${GEA_ENGINE}/canvas.cpp" APPEND PROPERTY
        COMPILE_DEFINITIONS GEA_EMBEDDED_TEXT_SPRITE_SLOTS=1)

    # Keep Pico's checked, mutex-protected newlib wrappers for early SRAM
    # allocations. The app supplies the public wrappers once PSRAM is ready.
    set_property(SOURCE "${PICO_SDK_PATH}/src/rp2_common/pico_malloc/malloc.c"
        APPEND PROPERTY COMPILE_DEFINITIONS
        __wrap_malloc=gea_sram_malloc __wrap_calloc=gea_sram_calloc
        __wrap_realloc=gea_sram_realloc __wrap_free=gea_sram_free)
    set_property(SOURCE "${GEA_RP2350_LAYER}/rp2350_gea_platform.cpp"
        APPEND PROPERTY COMPILE_DEFINITIONS GEA_RP2350_LIBC_PSRAM=1)

    add_executable(gea_rp2350_touch_amoled_241_app
        ${GEA_RP2350_LAYER}/app.cpp
        ${GEA_RP2350_LAYER}/rp2350_gea_platform.cpp
        ${GEA_RP2350_LAYER}/rp2350_gpio.cpp
        ${GEA_RP2350_LAYER}/rp2350_host_fetch_stub.cpp
        ${GEA_RP2350_LAYER}/gea_cooperative_threads.cpp
        ${GEA_RP2350_LAYER}/gea_std_mutex.cpp
        ${GEA_RP2350_LAYER}/gea_tls.c
        main/rp2350_panel.cpp
        ${GEA_RP2350_LAYER}/vendor/waveshare_psram/rp_pico_alloc.c
        ${GEA_RP2350_LAYER}/vendor/waveshare_psram/tlsf/tlsf.c
        "${GEA_CHIPS}/touch/ft6336/ft6336.cpp"
        "${GEA_APP_FONT_CPP}"
        "${GEA_APP_ASSET_CPP}"
        ${GEA_APP_NATIVE_SOURCES}
        ${GEA_ENGINE_SOURCES}
    )
    foreach(GEA_APP_PIO IN LISTS GEA_APP_PIO_SOURCES)
        pico_generate_pio_header(gea_rp2350_touch_amoled_241_app "${GEA_APP_PIO}")
    endforeach()
    set(gea_map "${GEA_RP2350_LAYER}/memmap_gea.ld")
    if("GEA_RP2350_COMPACT_SRAM=1" IN_LIST GEA_EMBEDDED_APP_DEFINES)
        # Leave core 1 and the internal banks available to real-time native
        # code. The last 256 KiB of PSRAM holds UI statics and the main stack.
        target_compile_definitions(gea_rp2350_touch_amoled_241_app PRIVATE
            GEA_RP2350_DEFAULT_DISPLAY_COMMAND_BUFFER_COMMANDS=0
            GEA_EMBEDDED_DISPLAY_NODE_SCRATCH_IN_SRAM=0
            GEA_EMBEDDED_DISPLAY_REPLAY_CLIP_STACK_IN_SRAM=0
            GEA_EMBEDDED_DISPLAY_RECORD_CHILDREN_IN_SRAM=0
            GEA_EMBEDDED_RENDER_HOT_SRAM=0
            GEA_EMBEDDED_DISPLAY_FUSE_REPLAY_FLUSH=0
            GEA_EMBEDDED_DISPLAY_FUSE_INTERLEAVED_REPLAY_FLUSH=0
            GEA_RP2350_RENDER_CORE1=0
            GEA_RP2350_PSRAM_SIZE_BYTES=8126464
            PICO_CORE1_STACK_SIZE=4096 PICO_STACK_SIZE=4096)
        # ld matches input sections from an INSERT script before the normal
        # map. Supply its MEMORY declaration first, keeping the shared SDK
        # region sizes (including the board's flash definition) authoritative.
        set(compact_map "${CMAKE_CURRENT_LIST_DIR}/main/compact.ld")
        set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${gea_map}" "${compact_map}")
        file(READ "${gea_map}" sdk_layout)
        file(READ "${compact_map}" compact_layout)
        string(FIND "${sdk_layout}" "ENTRY(_entry_point)" layout_start)
        if(layout_start LESS 1)
            message(FATAL_ERROR "RP2350 linker map is missing the SDK entry point")
        endif()
        string(SUBSTRING "${sdk_layout}" 0 ${layout_start} memory_regions)
        string(SUBSTRING "${sdk_layout}" ${layout_start} -1 sdk_sections)
        set(gea_map "${CMAKE_CURRENT_BINARY_DIR}/gea_sections.ld")
        set(gea_insert "${CMAKE_CURRENT_BINARY_DIR}/gea_compact.ld")
        file(GENERATE OUTPUT "${gea_insert}" CONTENT "${memory_regions}${compact_layout}")
        file(GENERATE OUTPUT "${gea_map}" CONTENT "${sdk_sections}")
        target_link_options(gea_rp2350_touch_amoled_241_app PRIVATE "-T${gea_insert}")
        set_property(TARGET gea_rp2350_touch_amoled_241_app APPEND PROPERTY LINK_DEPENDS "${gea_insert}")
    else()
        target_compile_definitions(gea_rp2350_touch_amoled_241_app PRIVATE
            GEA_RP2350_PSRAM_SIZE_BYTES=8388608
            GEA_RP2350_DEFAULT_DISPLAY_COMMAND_BUFFER_COMMANDS=192
            GEA_EMBEDDED_DISPLAY_NODE_SCRATCH_IN_SRAM=1
            GEA_EMBEDDED_DISPLAY_REPLAY_CLIP_STACK_IN_SRAM=1
            GEA_EMBEDDED_DISPLAY_RECORD_CHILDREN_IN_SRAM=1
            GEA_EMBEDDED_RENDER_HOT_SRAM=1
            GEA_EMBEDDED_DISPLAY_FUSE_REPLAY_FLUSH=1
            GEA_EMBEDDED_DISPLAY_FUSE_INTERLEAVED_REPLAY_FLUSH=1
            GEA_RP2350_RENDER_CORE1=1
        )
    endif()
    add_dependencies(gea_rp2350_touch_amoled_241_app gea_rp2350_touch_amoled_241_codegen)

    target_include_directories(gea_rp2350_touch_amoled_241_app PRIVATE
        main
        main/include
        ${GEA_RP2350_LAYER}
        ${GEA_RP2350_LAYER}/vendor/waveshare_psram
        "${GEA_APP_BUILD_DIR}"
        ${GEA_APP_NATIVE_INCLUDE_DIRS}
        "${GEA_CHIPS}"
        "${GEA_CORE}/include"
        "${GEA_ENGINE}"
        "${GEA_ENGINE}/ui"
        "${GEA_ELEMENTS}"
        "${GEA_ELEMENTS}/ui"
        "${GEA_ENGINE}/vendor/AnimatedGIF"
        "${GEA_ENGINE}/vendor/stb"
        "${GEA_HOST}/include"
    )

    target_compile_definitions(gea_rp2350_touch_amoled_241_app PRIVATE
        ${GEA_EMBEDDED_APP_DEFINES}
        # The program and its workers share core 0 and switch only where they
        # wait, so the runtime needs no atomic counts or per-thread pools.
        # Core 1 renders pixels and never touches a runtime object.
        GEA_RUNTIME_SINGLE_THREADED=1
        # Board buttons (board.h): PWR, polled each frame.
        GEA_RP2350_HAS_BUTTONS=1
        # Dedicated workers run as cooperative threads on core 0
        # (gea_cooperative_threads.cpp): a thread switches only where it waits.
        GEA_HOST_COOPERATIVE_THREADS=1
        # No radio: the frame loop skips the network callback pumps.
        GEA_EMBEDDED_NETWORK_SERVICES_DISABLED=1
        # No video host is linked.
        GEA_UI_VIDEO_NODES=0
        GEA_EMBEDDED_PIXEL_PANEL_ENDIAN=1
        GEA_EMBEDDED_DISPLAY_WIDTH=${GEA_EMBEDDED_DISPLAY_WIDTH}
        GEA_EMBEDDED_DISPLAY_HEIGHT=${GEA_EMBEDDED_DISPLAY_HEIGHT}
        GEA_EMBEDDED_DISPLAY_NATIVE_WIDTH=${GEA_EMBEDDED_DISPLAY_WIDTH}
        GEA_EMBEDDED_DISPLAY_NATIVE_HEIGHT=${GEA_EMBEDDED_DISPLAY_HEIGHT}
        GEA_EMBEDDED_CSS_DEVICE_PIXEL_RATIO=${GEA_EMBEDDED_CSS_DEVICE_PIXEL_RATIO}
        GEA_EMBEDDED_HAS_GENERATED_FONTS=1
        GEA_EMBEDDED_DEFAULT_FRAME_INTERVAL_US=8333
        GEA_EMBEDDED_DISPLAY_FUSE_REPLAY_CLEAR_RGB565=-1
        GEA_EMBEDDED_FLUSH_ANCHOR_LEFT_PARTIAL_RECTS=1
        GEA_EMBEDDED_DIRTY_COALESCE_GAP_SHIFT=3
        GEA_EMBEDDED_GRADIENT_LUT_SLOTS=6
        GEA_EMBEDDED_PERF=0
        GEA_EMBEDDED_RAF_PERF=0
        GEA_EMBEDDED_SINGLE_THREAD_IMAGE_STORE=1
        GEA_PICO_SDK=1
        PICO_PANIC_FUNCTION=gea_panic
        # Small, repeatedly scanned replay data stays in SRAM. The engine
        # grows the command list into PSRAM whenever this buffer fills.
        GEA_RP2350_RENDER_CORE1_STACK_BYTES=12288
        GEA_RP2350_RENDER_CORE1_WAIT_TIMEOUT_US=100000
        GEA_RP2350_FRAME_PHASE_PERF=0
        GEA_RP2350_REFRESH_DETAIL_PERF=0
        PICO_CXX_DISABLE_ALLOCATION_OVERRIDES=1
    )

    if(GEA_EMBEDDED_TTF_RUNTIME_FONTS)
        target_compile_definitions(gea_rp2350_touch_amoled_241_app PRIVATE
            GEA_EMBEDDED_TTF_RUNTIME_FONTS=1
        )
    endif()

    if(GEA_RP2350_STARTUP_TRACE)
        target_compile_definitions(gea_rp2350_touch_amoled_241_app PRIVATE
            GEA_RP2350_STARTUP_TRACE=1
        )
    endif()

    if(GEA_EMBEDDED_TTF_RUNTIME_TRACE)
        target_compile_definitions(gea_rp2350_touch_amoled_241_app PRIVATE
            GEA_EMBEDDED_TTF_RUNTIME_TRACE=1
        )
    endif()

    target_compile_options(gea_rp2350_touch_amoled_241_app PRIVATE
        "$<$<COMPILE_LANGUAGE:CXX>:--include=${GEA_RP2350_LAYER}/gea_std_mutex.h>"
        "$<$<COMPILE_LANGUAGE:ASM>:-Wa,-I${GEA_APP_DIR}>"
        -Wno-deprecated
        -Wno-unused-value
        -Wno-parentheses-equality
        -Wno-volatile
    )
    gea_geatsc_add_generated_archive(
        TARGET gea_rp2350_touch_amoled_241_app
        NAME gea_rp2350_touch_amoled_241_geatsc_archive
        SOURCE_LIST "${GEA_APP_SOURCE_LIST}"
        OUTPUT "${GEA_APP_GEATSC_ARCHIVE}"
        DEPENDS "${GEA_APP_STAMP}"
        COMPILE_OPTIONS
            -include
            "${GEA_APP_NATIVE_HEADERS_H}"
            -Wno-unused-variable
            -Wno-return-type
            -Wno-format-truncation
            -O2
    )

    # Keep the stamp dependency for incremental builds, and order the two
    # targets so parallel Make cannot start two writers for the same app.
    add_dependencies(gea_rp2350_touch_amoled_241_geatsc_archive gea_rp2350_touch_amoled_241_codegen)

    # SDK memmap plus the TLS thread pointer gea_tls.c returns.
    pico_set_linker_script(gea_rp2350_touch_amoled_241_app "${gea_map}")
    # SDK 2.3 provides its own thread pointer by default. Gea switches the
    # pointer itself when a cooperative thread yields (see gea_tls.c).
    if(COMMAND pico_set_thread_local_implementation)
        pico_set_thread_local_implementation(gea_rp2350_touch_amoled_241_app none)
    endif()
    # Supply the directory of our custom map. With an empty override path
    # CMake 3.x can pass the SDK's next LINKER:-L option literally to ld.
    if(COMMAND pico_add_linker_script_override_path)
        pico_add_linker_script_override_path(gea_rp2350_touch_amoled_241_app "${GEA_RP2350_LAYER}")
    endif()
    target_link_libraries(gea_rp2350_touch_amoled_241_app PRIVATE
        pico_stdlib
        hardware_adc
        hardware_clocks
        hardware_dma
        hardware_flash
        hardware_gpio
        hardware_i2c
        hardware_pio
        hardware_spi
        hardware_sync
        hardware_vreg
        hardware_xip_cache
        pico_multicore
        pico_rand
        m
    )

    pico_enable_stdio_usb(gea_rp2350_touch_amoled_241_app 1)
    pico_enable_stdio_uart(gea_rp2350_touch_amoled_241_app 0)
    pico_add_extra_outputs(gea_rp2350_touch_amoled_241_app)
endif()
