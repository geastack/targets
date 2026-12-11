set(GEA_EMBEDDED_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../../../..")
cmake_path(ABSOLUTE_PATH GEA_EMBEDDED_ROOT NORMALIZE)

# geastack split: resolve the gea framework via npm + the shared manifest.
# Exports GEA_CORE/GEA_COMPILER/GEA_PLUGIN/GEA_CHIPS/GEA_HOST,
# GEA_APP_ENTRY_SRC, and GEA_FW_CXX_SOURCES/GEA_FW_C_SOURCES/GEA_FW_INCLUDE_DIRS.
include("${GEA_EMBEDDED_ROOT}/targets/esp32/gea_framework.cmake")
include("${GEA_EMBEDDED_ROOT}/targets/cmake/geatsc_generated_archive.cmake")

# GEA_EMBEDDED_APP must be set explicitly in the real configure pass — no
# default. The build script `scripts/board` passes
# `-DGEA_EMBEDDED_APP=<id>` for every command, so this is invisible in
# normal use. Without an explicit value the previous default `tic-tac-toe`
# silently picked an arbitrary app whose features didn't match the user's
# actual selection, producing a REQUIRES list mismatched against the real
# pass.
#
# Script-mode (`cmake -P`, used by IDF's component_get_requirements.cmake)
# is a special case: it runs before the user's -D args reach the cache, so
# a hard error there would break component-requirement extraction
# entirely. We fall through to `tilt-breakout` in that pass because it is a
# gea app with a broad native binding surface.
set(GEA_EMBEDDED_APP "" CACHE STRING "Example app to build (must match a package.json gea.id) — required, no default")
if(CMAKE_SCRIPT_MODE_FILE AND "${GEA_EMBEDDED_APP}" STREQUAL "")
    set(GEA_EMBEDDED_APP "tilt-breakout")
elseif(NOT CMAKE_SCRIPT_MODE_FILE AND "${GEA_EMBEDDED_APP}" STREQUAL "")
    message(FATAL_ERROR "GEA_EMBEDDED_APP is required. Pass -DGEA_EMBEDDED_APP=<id> or use scripts/board which sets it for you (see package.json gea.id values for valid ids).")
endif()

set(GEA_EMBEDDED_HTTPS_SUPPORT "auto" CACHE STRING "Enable HTTPS fetch support: auto, on, or off")
set(GEA_EMBEDDED_CPP_BOARD "esp32-s3-touch-amoled-2.06" CACHE STRING "Board profile passed to geatsc for C++ target selection")
set(GEA_EMBEDDED_CSS_DEVICE_PIXEL_RATIO "1.5" CACHE STRING "Logical CSS px to physical pixel scale for this board")
# The AMOLED stores byte-swapped RGB565 at 410x502.
set(GEA_EMBEDDED_TARGET_PIXEL_PANEL_ENDIAN 1)
set(GEA_EMBEDDED_DISPLAY_WIDTH 410)
set(GEA_EMBEDDED_DISPLAY_HEIGHT 502)
set(GEA_EMBEDDED_DEFAULT_DISPLAY_DEFINES "")
foreach(_GEA_AXIS WIDTH HEIGHT)
    set(_GEA_DISPLAY_DEFINE "GEA_EMBEDDED_DISPLAY_${_GEA_AXIS}")
    set(_GEA_DISPLAY_OVERRIDDEN OFF)
    foreach(_GEA_APP_DEFINE IN LISTS GEA_EMBEDDED_APP_DEFINES)
        if(_GEA_APP_DEFINE MATCHES "^${_GEA_DISPLAY_DEFINE}=(.*)$")
            set(${_GEA_DISPLAY_DEFINE} "${CMAKE_MATCH_1}")
            set(_GEA_DISPLAY_OVERRIDDEN ON)
        endif()
    endforeach()
    if(NOT _GEA_DISPLAY_OVERRIDDEN)
        list(APPEND GEA_EMBEDDED_DEFAULT_DISPLAY_DEFINES "${_GEA_DISPLAY_DEFINE}=${${_GEA_DISPLAY_DEFINE}}")
    endif()
endforeach()
set(GEA_EMBEDDED_FONT_VIEWPORT_ARGS "")
if(GEA_EMBEDDED_DISPLAY_WIDTH AND GEA_EMBEDDED_DISPLAY_HEIGHT)
    set(GEA_EMBEDDED_FONT_VIEWPORT_ARGS
        --font-viewport-width ${GEA_EMBEDDED_DISPLAY_WIDTH}
        --font-viewport-height ${GEA_EMBEDDED_DISPLAY_HEIGHT})
endif()

# Write a file only when its content would change. Preserves mtime when content matches,
# so downstream make/ninja rules don't see spurious changes on every reconfigure.
function(_gea_write_if_different FILE_PATH CONTENT)
    set(_should_write 1)
    if(EXISTS "${FILE_PATH}")
        file(READ "${FILE_PATH}" _existing)
        if("${_existing}" STREQUAL "${CONTENT}")
            set(_should_write 0)
        endif()
    endif()
    if(_should_write)
        file(WRITE "${FILE_PATH}" "${CONTENT}")
    endif()
endfunction()

include("${GEA_EMBEDDED_ROOT}/targets/esp32/gea_find_sources.cmake")

# Source files that affect Gea compiler -> geatsc output. Keep this scoped to
# the embedded framework, upstream Gea compiler, and @geatsc/plugin-gea.
_gea_find_sources(_GEA_COMPILER_DEP_SRCS "${GEA_CORE}/..")
_gea_find_sources(_GEA_UPSTREAM_GEA_SRCS "${GEA_COMPILER}" PRUNE_VENDOR)
_gea_find_sources(_GEATSC_GEA_PLUGIN_SRCS "${GEA_PLUGIN}")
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
list(APPEND _GEA_COMPILER_DEP_SRCS
    "${GEA_CORE}/scripts/build-gea-vite-geatsc.mjs"
    "${GEA_CORE}/scripts/gea-embedded-compat-transform.mjs"
    "${GEA_CORE}/scripts/gea-vite-lottie-plugin.mjs"
    "${GEA_CORE}/scripts/lottie-compile.mjs"
    "${GEA_CORE}/scripts/generate-gea-embedded-fonts.mjs"
    ${_GEA_UPSTREAM_GEA_SRCS}
    ${_GEATSC_GEA_PLUGIN_SRCS}
    ${_GEATSC_GEA_PLUGIN_DIST_SRCS}
)
list(REMOVE_DUPLICATES _GEA_COMPILER_DEP_SRCS)
get_property(_GEA_CONFIGURE_DEPS_REGISTERED GLOBAL PROPERTY GEA_CONFIGURE_DEPS_REGISTERED)
if(NOT CMAKE_SCRIPT_MODE_FILE AND _GEA_COMPILER_DEP_SRCS AND NOT _GEA_CONFIGURE_DEPS_REGISTERED)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${_GEA_COMPILER_DEP_SRCS})
    set_property(GLOBAL PROPERTY GEA_CONFIGURE_DEPS_REGISTERED TRUE)
endif()

# Platform-universal ESP32 host facades (single source of truth).
include("${GEA_EMBEDDED_ROOT}/targets/esp32/host_sources.cmake")

file(GLOB _GEA_FONT_ASSETS
    "${GEA_EMBEDDED_ROOT}/assets/fonts/*.ttf"
    "${GEA_EMBEDDED_ROOT}/assets/fonts/*.otf"
    "${GEA_EMBEDDED_ROOT}/assets/fonts/*.woff"
    "${GEA_EMBEDDED_ROOT}/assets/fonts/*.woff2"
)

# App metadata (root;entry;runtime;native sources...) is resolved once by the
# gea CLI and handed to gea_framework.cmake as GEA_EMBEDDED_APP_META; the
# GEA_EMBEDDED_APP_DIR/ENTRY/RUNTIME/NATIVE_SOURCE_RELS variables come from there.

set(GEA_EMBEDDED_APP_NATIVE_SOURCES "")
# Expose each app-owned native source's dir (plus the app's `native/` dir) on the
# include path so the generated program's host-binding includes — e.g.
# "native_bench.h" emitted for `gea::host::native_bench` — resolve.
set(GEA_EMBEDDED_APP_NATIVE_INCLUDE_DIRS "")
foreach(_GEA_EMBEDDED_APP_NATIVE_SOURCE_REL IN LISTS GEA_EMBEDDED_APP_NATIVE_SOURCE_RELS)
    list(APPEND GEA_EMBEDDED_APP_NATIVE_SOURCES "${GEA_EMBEDDED_APP_DIR}/${_GEA_EMBEDDED_APP_NATIVE_SOURCE_REL}")
    get_filename_component(_GEA_EMBEDDED_APP_NATIVE_SOURCE_DIR "${GEA_EMBEDDED_APP_DIR}/${_GEA_EMBEDDED_APP_NATIVE_SOURCE_REL}" DIRECTORY)
    list(APPEND GEA_EMBEDDED_APP_NATIVE_INCLUDE_DIRS "${_GEA_EMBEDDED_APP_NATIVE_SOURCE_DIR}")
endforeach()
if(GEA_EMBEDDED_APP_NATIVE_SOURCES)
    # Apps may keep native sources anywhere (e.g. vendored under src/); only
    # add the conventional native/ dir when it actually exists — ESP-IDF
    # rejects nonexistent include dirs.
    if(IS_DIRECTORY "${GEA_EMBEDDED_APP_DIR}/native")
        list(APPEND GEA_EMBEDDED_APP_NATIVE_INCLUDE_DIRS "${GEA_EMBEDDED_APP_DIR}/native")
    endif()
    list(REMOVE_DUPLICATES GEA_EMBEDDED_APP_NATIVE_INCLUDE_DIRS)
endif()

set(JS_APP_SRC "${GEA_EMBEDDED_APP_DIR}/${GEA_EMBEDDED_APP_ENTRY}")

# Each application's generated output gets its own build directory.
set(GENERATED_APP_DIR "${CMAKE_BINARY_DIR}/apps/${GEA_EMBEDDED_APP}")
file(MAKE_DIRECTORY "${GENERATED_APP_DIR}")
set(JS_APP "${GENERATED_APP_DIR}/dist/index.js")
# geatsc emits one C++ translation unit per source module and records the
# compile set in geatsc-sources.txt. A generated archive consumes that list at
# build time so CMake configure does not need to know module filenames up front.
set(GEATSC_SOURCE_LIST "${GENERATED_APP_DIR}/geatsc-sources.txt")
set(GEATSC_ARCHIVE "${GENERATED_APP_DIR}/libgea_active_geatsc.a")
set(GENERATED_FONT_CPP "${GENERATED_APP_DIR}/gea_embedded_font_generated.cpp")
set(GENERATED_FONT_H "${GENERATED_APP_DIR}/gea_embedded_font_generated.h")
set(GENERATED_ASSETS_CPP "${GENERATED_APP_DIR}/gea_embedded_assets_generated.cpp")
set(GENERATED_CONFIG_H "${GENERATED_APP_DIR}/gea_embedded_app_config.h")

# The app source owns app-level defaults. On a fresh configure, create only a minimal
# placeholder; the unified geatsc path can overwrite it with app-derived config
# later if a native define surface lands here.
if(NOT EXISTS "${GENERATED_CONFIG_H}")
    # Stub config header kept around because app_main.cpp still includes it.
    _gea_write_if_different("${GENERATED_CONFIG_H}" "#pragma once\n")
endif()
if(NOT EXISTS "${GENERATED_FONT_H}")
    _gea_write_if_different("${GENERATED_FONT_H}" [[
#pragma once
#define GEA_EMBEDDED_HAS_GENERATED_FONTS 1
#include "graphics/font.h"
#define GEA_EMBEDDED_FONT_COUNT 0
#define GEA_EMBEDDED_FONT_FAMILY_COUNT 0
]])
endif()
if(NOT EXISTS "${GENERATED_FONT_CPP}")
    _gea_write_if_different("${GENERATED_FONT_CPP}" [[
#include "gea_embedded_font_generated.h"
namespace gea::framework::graphics::generated {
void ensureLinked() {}
const RasterizedFontData *lookupFont(int fontId)
{
    (void)fontId;
    return nullptr;
}
const RasterizedFontData *lookupFontForFamily(int familyId, int sizePx)
{
    (void)familyId;
    (void)sizePx;
    return nullptr;
}
int lookupFontFamily(const char *family)
{
    (void)family;
    return -1;
}
}  // namespace gea::framework::graphics::generated
]])
endif()
# Stub asset TU on the SRCS list before geatsc_build overwrites it with the
# real (or empty) generated registry. Mirrors the font stub above.
if(NOT EXISTS "${GENERATED_ASSETS_CPP}")
    _gea_write_if_different("${GENERATED_ASSETS_CPP}" [[
// No embedded assets (stub overwritten by generate-gea-embedded-assets.mjs).
extern "C" __attribute__((weak)) bool gea_embedded_asset_lookup(const char *, const unsigned char **, unsigned long *) { return false; }
]])
endif()

# geatsc mode: generated app/user code is compiled from geatsc-sources.txt
# into a separate archive, then linked with the firmware-side Gea adapter and host bindings.
# Without app metadata (a configure driven by hand, or IDF's script-mode
# requirements pass before the CLI's -D values land) JS_APP_SRC is a bare
# directory; analyzing it would crash node with EISDIR and abort the
# configure with a misleading "has geatsc been built?" error. The normal
# pass refuses with the real reason; script mode carries on with an empty
# binding set, since that pass only extracts component requirements.
if(NOT EXISTS "${JS_APP_SRC}" OR IS_DIRECTORY "${JS_APP_SRC}")
    if(NOT CMAKE_SCRIPT_MODE_FILE)
        message(FATAL_ERROR "No app entry to build for '${GEA_EMBEDDED_APP}' (JS_APP_SRC='${JS_APP_SRC}'). Run this target through the gea CLI with an app: gea build --board <alias> --app <id>")
    endif()
    set(_GEA_EMBEDDED_ANALYZE_RAW "bindings=\nfeatures=")
    set(_GEA_EMBEDDED_ANALYZE_STATUS 0)
else()
execute_process(
    COMMAND node
        "${GEA_COMPILER}/dist/cli.js"
        analyze
        "${JS_APP_SRC}"
        --plugin
        "${GEA_PLUGIN}/dist/index.js"
    OUTPUT_VARIABLE _GEA_EMBEDDED_ANALYZE_RAW
    OUTPUT_STRIP_TRAILING_WHITESPACE
    RESULT_VARIABLE _GEA_EMBEDDED_ANALYZE_STATUS
)
endif()
if(NOT _GEA_EMBEDDED_ANALYZE_STATUS EQUAL 0)
    message(FATAL_ERROR "geatsc analyze failed for app '${GEA_EMBEDDED_APP}' — has packages/geatsc been built? (run `npm --prefix packages/geatsc run build`)")
endif()
# `geatsc analyze` outputs two lines: `bindings=<ids>` and `features=<ids>`.
string(REGEX MATCH "bindings=([^\n]*)" _ "${_GEA_EMBEDDED_ANALYZE_RAW}")
set(_GEA_EMBEDDED_HOST_BINDINGS "${CMAKE_MATCH_1}")
list(REMOVE_DUPLICATES _GEA_EMBEDDED_HOST_BINDINGS)
if("${_GEA_EMBEDDED_HOST_BINDINGS}" MATCHES "(^|;)screen($|;)")
    message(FATAL_ERROR "The gea screen host binding was removed; generated apps must target the embedded UI/canvas framework")
endif()
string(REGEX MATCH "features=([^\n]*)" _ "${_GEA_EMBEDDED_ANALYZE_RAW}")
set(_GEA_EMBEDDED_HOST_FEATURES "${CMAKE_MATCH_1}")

# NOTE: ${GENERATED_ASSETS_CPP} is deliberately NOT in this list (i.e. not a main
# component source). Its symbols are `extern "C" __attribute__((weak))` const arrays,
# and the app code that references them now lives in the separate libgea_active_geatsc.a
# archive. A weak-only definition inside an archive member never triggers extraction to
# satisfy a cross-archive reference, so the assets would link out and leave undefined
# references (gea_asset_*_png). Instead it is built into its own static lib that is linked
# with --whole-archive below, forcing the arrays in regardless of the weak attribute
# (which is still needed to deduplicate shared assets).
set(APP_GENERATED_SOURCES
    ${GEA_EMBEDDED_APP_NATIVE_SOURCES}
    "${GEA_APP_ENTRY_SRC}"
    ${GENERATED_FONT_CPP}
)
set(GEATSC_COMPILE_OPTIONS
    -Wno-unused-variable
    -Wno-return-type
    -Wno-format-truncation
    # Generated destructuring emits an empty shared_ptr fallback branch that is
    # dead for required fields. Only this board compiles geatsc at -O2, and the
    # extra inlining lets gcc 15 trace that branch into a member push_back and
    # report a bogus "subscript 0 is outside array bounds" on the null object.
    -Wno-array-bounds
    # Chained property readers lower to nested decltype(auto) helpers where an
    # inner reader's missing-value branch returns a fresh temporary while its
    # present-value branch returns a reference into the (persistent) store data.
    # gcc 13+ -Wdangling-reference then flags the outer `auto&&` binding as
    # possibly dangling. It only dangles on the missing-value path, which the
    # weather store never takes (the fetched payload always carries the field),
    # and the warning is a well-known false-positive generator for exactly this
    # decltype(auto)-chain shape. Suppress here like -Wno-array-bounds above.
    -Wno-dangling-reference
    # Same reader chain, GCC's other dangling diagnostic: inlining .size() on the
    # `auto&&` binding of a reader whose missing-value branch returns a temporary
    # std::vector makes gcc 15 read it as a dangling pointer into that temporary's
    # storage. Same never-taken branch, same false positive.
    -Wno-dangling-pointer
    # And its third face: gcc 15 computes .size() (_M_finish - _M_start) on that
    # same missing-branch temporary vector and calls the members uninitialized.
    # Scoped to the generated GEATSC archive only (this block never applies to
    # framework or app source), so hand-written uninitialized bugs still error.
    -Wno-uninitialized
    -${GEA_BUILD_COMPILER_GENERATED_CODE_OPTIMIZATION}
    -mtext-section-literals
)
set(GEATSC_COMPILE_DEFINITIONS "")
if(NOT CMAKE_SCRIPT_MODE_FILE)
    set_source_files_properties(
        "${GEA_HOST}/host/rtc_esp.cpp"
        # Includes the per-pixel I420 conversion and codec wrappers. Match the
        # decoder/benchmark speed optimization instead of overriding it for size.
        PROPERTIES COMPILE_OPTIONS "-Wno-unused-variable;-O2"
    )

endif()
set(GEA_EMBEDDED_HTTPS_REQUIRES "")
set(GEA_EMBEDDED_HTTPS_COMPILE_DEFINITIONS "")
set(GEA_EMBEDDED_BLE_COMPILE_DEFINITIONS "")
set(GEA_EMBEDDED_CAPABILITY_COMPILE_DEFINITIONS "")

# IDF evaluates this component once in script mode with the broad placeholder
# app and again for the real configure. A normal variable from the requirements
# pass can therefore say BLE is enabled even when the selected app does not use
# it. Only an explicit -D cache value is an override; otherwise resolve the
# capability again from the real app analysis before choosing sources/REQUIRES.
if(DEFINED ENV{GEA_EMBEDDED_BLE_OTA} AND "$ENV{GEA_EMBEDDED_BLE_OTA}" STREQUAL "1")
    set(GEA_EMBEDDED_CAPABILITY_BLE 1)
elseif(DEFINED GEA_EMBEDDED_CAPABILITY_BLE
        AND NOT "${GEA_EMBEDDED_CAPABILITY_BLE}" STREQUAL "")
    set(GEA_EMBEDDED_CAPABILITY_BLE "${GEA_EMBEDDED_CAPABILITY_BLE}")
elseif(DEFINED CACHE{GEA_EMBEDDED_CAPABILITY_BLE}
        AND NOT "$CACHE{GEA_EMBEDDED_CAPABILITY_BLE}" STREQUAL "")
    set(GEA_EMBEDDED_CAPABILITY_BLE "$CACHE{GEA_EMBEDDED_CAPABILITY_BLE}")
else()
    set(GEA_EMBEDDED_CAPABILITY_BLE 0)
    if("${_GEA_EMBEDDED_HOST_BINDINGS}" MATCHES "(^|;)ble($|;)")
        set(GEA_EMBEDDED_CAPABILITY_BLE 1)
    endif()
endif()

# Network and audio resolve the same way as BLE above: an explicit value from
# the CLI (env, then the -D cache entry) wins, and a direct `idf.py` build falls
# back to what `geatsc analyze` saw the app import. A board target that linked
# the whole Wi-Fi/HTTP/TLS stack and the codec path into an app that asks for
# neither is not a smaller price for being invisible -- it is flash, RAM,
# link-time literal pressure, and managed components nobody asked for.
if(DEFINED GEA_EMBEDDED_CAPABILITY_NETWORK
        AND NOT "${GEA_EMBEDDED_CAPABILITY_NETWORK}" STREQUAL "")
    set(GEA_EMBEDDED_CAPABILITY_NETWORK "${GEA_EMBEDDED_CAPABILITY_NETWORK}")
elseif(DEFINED CACHE{GEA_EMBEDDED_CAPABILITY_NETWORK}
        AND NOT "$CACHE{GEA_EMBEDDED_CAPABILITY_NETWORK}" STREQUAL "")
    set(GEA_EMBEDDED_CAPABILITY_NETWORK "$CACHE{GEA_EMBEDDED_CAPABILITY_NETWORK}")
else()
    set(GEA_EMBEDDED_CAPABILITY_NETWORK 0)
    if("${_GEA_EMBEDDED_HOST_BINDINGS}" MATCHES "(^|;)(wifi|fetch|http|websocket|rtc)($|;)"
            OR "${_GEA_EMBEDDED_HOST_FEATURES}" MATCHES "(^|;)https($|;)")
        set(GEA_EMBEDDED_CAPABILITY_NETWORK 1)
    endif()
endif()
if(DEFINED GEA_EMBEDDED_CAPABILITY_AUDIO
        AND NOT "${GEA_EMBEDDED_CAPABILITY_AUDIO}" STREQUAL "")
    set(GEA_EMBEDDED_CAPABILITY_AUDIO "${GEA_EMBEDDED_CAPABILITY_AUDIO}")
elseif(DEFINED CACHE{GEA_EMBEDDED_CAPABILITY_AUDIO}
        AND NOT "$CACHE{GEA_EMBEDDED_CAPABILITY_AUDIO}" STREQUAL "")
    set(GEA_EMBEDDED_CAPABILITY_AUDIO "$CACHE{GEA_EMBEDDED_CAPABILITY_AUDIO}")
else()
    set(GEA_EMBEDDED_CAPABILITY_AUDIO 0)
    if("${_GEA_EMBEDDED_HOST_BINDINGS}" MATCHES "(^|;)audio($|;)")
        set(GEA_EMBEDDED_CAPABILITY_AUDIO 1)
    endif()
endif()
message(STATUS "Gea app capabilities: network=${GEA_EMBEDDED_CAPABILITY_NETWORK} ble=${GEA_EMBEDDED_CAPABILITY_BLE} audio=${GEA_EMBEDDED_CAPABILITY_AUDIO}")

if(GEA_EMBEDDED_CAPABILITY_BLE)
    list(APPEND GEA_EMBEDDED_BLE_COMPILE_DEFINITIONS GEA_EMBEDDED_APP_USES_BLE=1)
endif()
# Flash I/O (Files, cache files, localStorage, image files, recordings) and the
# Wi-Fi access-point path run on the internal-stack worker when the app task
# stack is in PSRAM. app_main reserves that worker at boot, before display DMA
# claims the remaining internal RAM, but only for apps that can reach it.
if("${_GEA_EMBEDDED_HOST_BINDINGS}" MATCHES "(^|;)(storage|image|wifi|http|fetch|websocket|rtc)($|;)"
        OR "${_GEA_EMBEDDED_HOST_FEATURES}" MATCHES "(^|;)(https|audio-capture)($|;)")
    list(APPEND GEA_EMBEDDED_CAPABILITY_COMPILE_DEFINITIONS GEA_EMBEDDED_APP_USES_FLASH_IO=1)
endif()
# One name for "this build compiles the BLE OTA path", so the source lists below
# gate on the same condition that defines the macro ble_hid.cpp compiles under.
set(GEA_EMBEDDED_BLE_OTA_ENABLED 0)
if(DEFINED ENV{GEA_EMBEDDED_BLE_OTA} AND "$ENV{GEA_EMBEDDED_BLE_OTA}" STREQUAL "1")
    set(GEA_EMBEDDED_BLE_OTA_ENABLED 1)
    list(APPEND GEA_EMBEDDED_BLE_COMPILE_DEFINITIONS GEA_EMBEDDED_BLE_OTA=1)
endif()
# Note: BLE driver registration + BLE controller preinit are forced from
# `app_main.cpp` and `bluetooth_service.cpp` regardless of the macro above,
# because `geatsc analyze` misses BLE usage routed through the internal
# `runtime-surface` re-export (as `gea-embedded`'s Settings panel does).
# The macro is kept narrow because `app_runner.cpp` uses it to decide
# whether `gea_init` is allocated in SPIRAM (when undefined) or internal
# DRAM (when defined). With 64 KB gea_init stack, forcing internal DRAM
# fails — only 32 KB largest contiguous block remains after wifi/diag init.
# `_GEA_EMBEDDED_HOST_FEATURES` is populated by `geatsc analyze` for the
# application.
#
# The user-facing `GEA_EMBEDDED_HTTPS_SUPPORT` cache option lets the build
# override auto-detection: `on` forces HTTPS linkage even when no
# `https://` URL appears in source, `off` skips it even when one does.
# `auto` (default) trusts analyze's verdict.
string(TOLOWER "${GEA_EMBEDDED_HTTPS_SUPPORT}" _GEA_EMBEDDED_HTTPS_SUPPORT_MODE)
set(_GEA_EMBEDDED_ENABLE_HTTPS 0)
if(_GEA_EMBEDDED_HTTPS_SUPPORT_MODE STREQUAL "auto")
    if("${_GEA_EMBEDDED_HOST_FEATURES}" MATCHES "(^|;)https($|;)")
        set(_GEA_EMBEDDED_ENABLE_HTTPS 1)
    endif()
elseif(_GEA_EMBEDDED_HTTPS_SUPPORT_MODE STREQUAL "on"
        OR _GEA_EMBEDDED_HTTPS_SUPPORT_MODE STREQUAL "true"
        OR _GEA_EMBEDDED_HTTPS_SUPPORT_MODE STREQUAL "yes"
        OR _GEA_EMBEDDED_HTTPS_SUPPORT_MODE STREQUAL "1")
    set(_GEA_EMBEDDED_ENABLE_HTTPS 1)
elseif(_GEA_EMBEDDED_HTTPS_SUPPORT_MODE STREQUAL "off"
        OR _GEA_EMBEDDED_HTTPS_SUPPORT_MODE STREQUAL "false"
        OR _GEA_EMBEDDED_HTTPS_SUPPORT_MODE STREQUAL "no"
        OR _GEA_EMBEDDED_HTTPS_SUPPORT_MODE STREQUAL "0")
    set(_GEA_EMBEDDED_ENABLE_HTTPS 0)
else()
    message(FATAL_ERROR "GEA_EMBEDDED_HTTPS_SUPPORT must be auto, on, or off")
endif()

if(_GEA_EMBEDDED_ENABLE_HTTPS AND GEA_EMBEDDED_CAPABILITY_NETWORK)
    list(APPEND GEA_EMBEDDED_HTTPS_COMPILE_DEFINITIONS GEA_EMBEDDED_ENABLE_HTTPS=1)
    # `mbedtls` lands in REQUIRES iff the active app actually needs HTTPS.
    # The historical reason for unconditionally listing it (script-mode
    # discrepancy with `GEA_EMBEDDED_APP=tic-tac-toe`) is gone now that
    # script-mode falls through to a feature-rich gea placeholder. The
    # condition here is the actual signal: an app with no https:// in source
    # genuinely doesn't need mbedtls, and `--gc-sections` would strip it
    # anyway.
    list(APPEND GEA_EMBEDDED_HTTPS_REQUIRES mbedtls)
endif()

# All app choices are declared in package.json and resolved by the CLI.
set(GEA_FW_CXX_SOURCES_FOR_APP ${GEA_FW_CXX_SOURCES})
set(GEA_FW_C_SOURCES_FOR_APP ${GEA_FW_C_SOURCES})
set(GEA_EMBEDDED_DIRECT_CANVAS_COMPILE_DEFINITIONS "")

set(GEA_EMBEDDED_BOARD_SOURCES "app_main.cpp")
list(APPEND GEA_EMBEDDED_BOARD_SOURCES
    "${GEA_EMBEDDED_ROOT}/targets/esp32/display.cpp"
    "${GEA_CHIPS}/displays/co5300/co5300.cpp"
    "${GEA_EMBEDDED_ROOT}/targets/esp32/chip_bindings/displays/co5300.cpp"
)
set(GEA_EMBEDDED_TARGET_SERVICE_SOURCES
    "${GEA_EMBEDDED_ROOT}/targets/esp32/services/app_state.cpp"
    "${GEA_EMBEDDED_ROOT}/targets/esp32/services/frame_scheduler.cpp"
    "${GEA_EMBEDDED_ROOT}/targets/esp32/services/heap.cpp"
    "${GEA_EMBEDDED_ROOT}/targets/esp32/services/memory.cpp"
)
set(GEA_EMBEDDED_TARGET_HOST_SOURCES "")
set(GEA_EMBEDDED_TARGET_REQUIRES
    esp_system
    esp_timer
    freertos
    esp_lcd
    driver
    esp_mm
)

if(GEA_APP_CANVAS_ONLY)
    set(GEA_FW_CXX_SOURCES_FOR_APP
        "${GEA_ENGINE}/ui/canvas_element.cpp"
        "${GEA_ENGINE}/canvas.cpp"
        "${GEA_ENGINE}/bitmap_font.cpp"
        "${GEA_ENGINE}/rasterized_font.cpp"
        "${GEA_CORE}/app_frame_perf.cpp"
        "${GEA_CORE}/runtime.cpp"
        "${GEA_CORE}/events.cpp"
        "${GEA_HOST}/host/timers.cpp"
        "${GEA_HOST}/host/display.cpp"
    )
    set(GEA_FW_C_SOURCES_FOR_APP "")
endif()

# The BOOT button reports to a system shell when one is installed (host/system.h).
set(GEA_BOARD_LAUNCHER_BUTTON_SOURCES "launcher_button.cpp")

if(NOT GEA_APP_CANVAS_ONLY)
    # i2c.cpp, launcher_button.cpp and sdcard_mount.cpp are already NC-tolerant:
    # each checks GPIO_NUM_NC and declines to bring its peripheral up, so a board
    # that has none of them compiles and boots without special-casing. touch.cpp
    # is not — it binds the FT3168 controller directly — so a board with no
    # `chips.touch` takes the no-op Touchscreen instead.
    list(APPEND GEA_EMBEDDED_BOARD_SOURCES
        "${GEA_EMBEDDED_ROOT}/targets/esp32/board/i2c.cpp"
        ${GEA_BOARD_LAUNCHER_BUTTON_SOURCES}
        "sdcard_mount.cpp"
    )
    # touch.cpp routes Touchscreen to the FT3168 controller. A board with no
    # `chips.touch` gets touch_absent.cpp through the peripheral sources instead,
    # so this only has to stop compiling the FT3168-bound file.
    # touch.cpp is FT3168 glue specifically. A composed board with another
    # controller (gt911) links a binding that answers Touchscreen itself; an
    # older generated target.cmake names no driver and means FT3168.
    list(APPEND GEA_EMBEDDED_BOARD_SOURCES "touch.cpp")
    if(GEA_EMBEDDED_CAPABILITY_NETWORK)
        list(APPEND GEA_EMBEDDED_BOARD_SOURCES
            "${GEA_EMBEDDED_ROOT}/targets/esp32/connectivity/diagnostics_transport.cpp"
            "${GEA_EMBEDDED_ROOT}/targets/esp32/connectivity/wifi.cpp"
        )
    else()
        # No Wi-Fi station is registered, so the diagnostics log has nowhere to
        # go over TCP; the offline transport keeps the console path alive. The
        # host facades (fetch/http/websocket) and app_main's driver
        # registration all compile out on GEA_EMBEDDED_WIFI_DISABLED.
        list(APPEND GEA_EMBEDDED_BOARD_SOURCES
            "${GEA_EMBEDDED_ROOT}/targets/esp32/connectivity/diagnostics_transport_offline.cpp"
        )
        list(APPEND GEA_EMBEDDED_CAPABILITY_COMPILE_DEFINITIONS
            GEA_EMBEDDED_WIFI_DISABLED=1
            GEA_EMBEDDED_NETWORK_SERVICES_DISABLED=1
            GEA_EMBEDDED_OTA_DISABLED=1)
    endif()
    list(APPEND GEA_EMBEDDED_BOARD_SOURCES
        "${GEA_CHIPS}/power/axp2101/axp2101.cpp"
        "${GEA_CHIPS}/imu/qmi8658/qmi8658.cpp"
        "${GEA_CHIPS}/touch/ft3168/ft3168.cpp"
        "${GEA_EMBEDDED_ROOT}/targets/esp32/chip_bindings/power/axp2101.cpp"
        "${GEA_EMBEDDED_ROOT}/targets/esp32/chip_bindings/touch/ft3168.cpp"
        "${GEA_EMBEDDED_ROOT}/targets/esp32/chip_bindings/imu/qmi8658.cpp"
        # Haptics: this board's motor on GPIO18 (composed boards have none).
        "${CMAKE_CURRENT_LIST_DIR}/vibration_motor.cpp"
    )
    list(APPEND GEA_EMBEDDED_TARGET_SERVICE_SOURCES
        "${GEA_EMBEDDED_ROOT}/targets/esp32/services/app_runner.cpp"
        "${GEA_EMBEDDED_ROOT}/targets/esp32/services/battery_service.cpp"
        "${GEA_EMBEDDED_ROOT}/targets/esp32/services/buttons.cpp"
        "${GEA_EMBEDDED_ROOT}/targets/esp32/services/device_control.cpp"
        "${GEA_EMBEDDED_ROOT}/targets/esp32/services/storage_service.cpp"
    )
    # Staging an OTA image is transport-agnostic, so it follows OTA itself rather
    # than the network: BLE OTA streams the bytes over GATT and needs no network
    # stack. The HTTP server in ota.cpp does, and stays network-gated.
    if(GEA_EMBEDDED_CAPABILITY_NETWORK OR GEA_EMBEDDED_BLE_OTA_ENABLED)
        list(APPEND GEA_EMBEDDED_TARGET_SERVICE_SOURCES
            "${GEA_EMBEDDED_ROOT}/targets/esp32/services/ota_image.cpp")
    endif()
    if(GEA_EMBEDDED_CAPABILITY_NETWORK)
        list(APPEND GEA_EMBEDDED_TARGET_SERVICE_SOURCES
            "${GEA_EMBEDDED_ROOT}/targets/esp32/services/ota.cpp")
    endif()
    # ble_hid.cpp reports Wi-Fi state beside OTA state, so a BLE-OTA build with no
    # network still needs those two symbols answered.
    if(GEA_EMBEDDED_BLE_OTA_ENABLED AND NOT GEA_EMBEDDED_CAPABILITY_NETWORK)
        list(APPEND GEA_EMBEDDED_TARGET_SERVICE_SOURCES
            "${GEA_EMBEDDED_ROOT}/targets/esp32/connectivity/wifi_debug_offline.cpp")
        # esp_ota_ops.h lives in app_update, which the network branch below
        # already requires. Writing an image needs it whatever carried the bytes.
        list(APPEND GEA_EMBEDDED_TARGET_REQUIRES app_update)
    endif()
    if(GEA_EMBEDDED_CAPABILITY_NETWORK)
        # host/rtc_esp.cpp is the WebRTC peer -- it includes esp_peer.h and drags
        # the whole libpeer/libsrtp stack in with it. Only an app that reaches a
        # network at all can have a peer to talk to.
        list(APPEND GEA_EMBEDDED_TARGET_HOST_SOURCES
            "${GEA_HOST}/host/rtc_esp.cpp"
        )
    endif()
    # The board's speaker path -- the ES8311 codec binding, the audio runtime,
    # and the I2S/codec components they need -- costs an app that never asks for
    # sound nothing at all. Framework surfaces (HTMLAudioElement, the sound
    # attributes, device control) still reference the AudioSystem backend, so the
    # no-audio build answers them with the shared no-op stub.
    if(GEA_EMBEDDED_CAPABILITY_AUDIO)
        list(APPEND GEA_EMBEDDED_TARGET_HOST_SOURCES
            "${GEA_EMBEDDED_ROOT}/targets/esp32/chip_bindings/audio/es8311.cpp"
            "${GEA_HOST}/audio_runtime.cpp"
        )
        list(APPEND GEA_EMBEDDED_TARGET_REQUIRES esp_driver_i2s esp_codec_dev)
        if("${GEA_EMBEDDED_CAPABILITY_AEC}" STREQUAL "1")
            list(APPEND GEA_EMBEDDED_TARGET_HOST_SOURCES
                "${GEA_EMBEDDED_ROOT}/targets/esp32/chip_bindings/audio/echo_cancellation.cpp")
            list(APPEND GEA_EMBEDDED_TARGET_REQUIRES esp-sr)
        endif()
        list(APPEND GEA_EMBEDDED_CAPABILITY_COMPILE_DEFINITIONS GEA_EMBEDDED_APP_USES_AUDIO=1 GEA_BOARD_HAS_SPEAKER=1)
    else()
        list(APPEND GEA_EMBEDDED_TARGET_HOST_SOURCES
            "${GEA_EMBEDDED_ROOT}/targets/esp32/services/audio_runtime_stub.cpp"
        )
        list(APPEND GEA_EMBEDDED_CAPABILITY_COMPILE_DEFINITIONS GEA_EMBEDDED_AUDIO_UNUSED=1)
    endif()
    if(GEA_EMBEDDED_CAPABILITY_BLE)
        list(APPEND GEA_EMBEDDED_TARGET_HOST_SOURCES
            "${GEA_EMBEDDED_ROOT}/targets/esp32/connectivity/ble_hid.cpp"
            # PhoneLink (ANCS + Relay service); inert until PhoneLink.start().
            "${GEA_EMBEDDED_ROOT}/targets/esp32/connectivity/phone_link.cpp"
        )
        list(APPEND GEA_EMBEDDED_TARGET_REQUIRES bt)
    endif()
    if(GEA_EMBEDDED_CAPABILITY_NETWORK)
        list(APPEND GEA_EMBEDDED_TARGET_REQUIRES
            esp_new_jpeg
            lwip
            esp_wifi
            esp_http_server
            esp_http_client
            # host/fetch.cpp calls esp_tls directly (multipart upload over a raw TLS socket).
            esp-tls
            ${GEA_EMBEDDED_HTTPS_REQUIRES}
            app_update
            esp_netif)
    endif()
    list(APPEND GEA_EMBEDDED_TARGET_REQUIRES
        # esp_app_format: app_manager reads the running image descriptor
        # whether or not OTA is linked.
        esp_app_format
        # esp_flash_read_id: the OTA status endpoint reports the flash JEDEC id,
        # which decides whether CONFIG_SPI_FLASH_AUTO_SUSPEND is safe on a board.
        spi_flash
        esp_event
        nvs_flash
        spiffs
        joltwallet__littlefs
        esp_driver_i2c
        esp_driver_usb_serial_jtag
        esp_driver_sdmmc
        esp_driver_sdspi
        esp_driver_spi
        sdmmc
        fatfs
    )
endif()

set(GEA_EMBEDDED_FRAMEBUFFER_STREAM_VALUE 1)
if(GEA_CUSTOM_QSPI_TRANSFER_MODE STREQUAL "bitmap")
    set(GEA_EMBEDDED_FRAMEBUFFER_STREAM_VALUE 0)
endif()

if(NOT GEA_CUSTOM_QSPI_PCLK_HZ)
    set(GEA_CUSTOM_QSPI_PCLK_HZ 80000000)
endif()

idf_component_register(
    SRCS
        ${GEA_EMBEDDED_BOARD_SOURCES}
        # @geastack framework C/C++ sources — single source of truth: @geastack/core/gea_sources.sh
        # (resolved via node_modules, shared with the web build). Covers engine/host/
        # reactive/runtime/elements + AnimatedGIF. App/target-specific sources stay below.
        ${GEA_FW_APP_SENSITIVE_SOURCES}
        ${GEA_EMBEDDED_TARGET_SERVICE_SOURCES}
        ${GEA_EMBEDDED_TARGET_HOST_SOURCES}
        ${APP_GENERATED_SOURCES}
    INCLUDE_DIRS
        "include"
        "${GEA_EMBEDDED_ROOT}/targets/esp32"
        ${GEA_FW_INCLUDE_DIRS}
        "${GEA_CHIPS}"
        ${GEA_EMBEDDED_APP_NATIVE_INCLUDE_DIRS}
        ${CMAKE_BINARY_DIR}
    REQUIRES
        gea_framework
        ${GEA_EMBEDDED_TARGET_REQUIRES}
    LDFRAGMENTS
)

# The generated geatsc runtime contains headers named string.h/number.h. Keep
# the app output on the quoted-include path so generated `"..."` imports resolve
# without letting libstdc++ system includes such as <cstring> accidentally pick
# up the generated string.h through a normal -I search directory.
target_compile_options(${COMPONENT_LIB} PRIVATE -iquote "${GENERATED_APP_DIR}")

# Persist the app-facing localStorage blob (config profiles, learned mappings)
# to the `storage` LittleFS partition on the 32MB flash instead of the tiny, full
# NVS blob. See targets/esp32/services/storage_service.cpp and partitions.csv.
target_compile_definitions(${COMPONENT_LIB} PRIVATE GEA_STORAGE_SPIFFS=1)
# The canvas-only runtime links no button service.
if(NOT GEA_APP_CANVAS_ONLY)
    include("${GEA_EMBEDDED_ROOT}/targets/esp32/gea_board_buttons.cmake")
    gea_board_buttons(${COMPONENT_LIB})
endif()

set(GEA_EMBEDDED_HEAP_DIAGNOSTICS_LOG_VALUE 0)
if(DEFINED ENV{GEA_EMBEDDED_HEAP_DIAGNOSTICS_LOG})
    set(GEA_EMBEDDED_HEAP_DIAGNOSTICS_LOG_VALUE "$ENV{GEA_EMBEDDED_HEAP_DIAGNOSTICS_LOG}")
endif()

# The QSPI panel stores byte-swapped RGB565 (panel endian).
set(GEA_EMBEDDED_PIXEL_PANEL_ENDIAN_DEFINE GEA_EMBEDDED_PIXEL_PANEL_ENDIAN=1)

target_compile_definitions(${COMPONENT_LIB} PRIVATE
    ${GEA_EMBEDDED_DEFAULT_DISPLAY_DEFINES}
    # App native code reads the board name from this string.
    GEA_EMBEDDED_BOARD_ID="${GEA_EMBEDDED_CPP_BOARD}"
    # Run the runtime on a PSRAM-stacked task and let app_main return, which
    # hands the 32 KB internal main stack back to the heap: with WiFi and BLE
    # up, the audio task's 8 KB internal stack does not fit otherwise.
    GEA_EMBEDDED_RUNTIME_TASK_STACK_BYTES=32768
    GEA_EMBEDDED_RUNTIME_TASK_STACK_EXTERNAL=1
    ${GEA_EMBEDDED_PIXEL_PANEL_ENDIAN_DEFINE}
    GEA_CPP_ENABLE_REGEX=0
    GEA_CPP_USE_TO_CHARS_DOUBLE=0
    GEA_EMBEDDED_HEAP_DIAGNOSTICS_LOG=${GEA_EMBEDDED_HEAP_DIAGNOSTICS_LOG_VALUE}
    GEA_EMBEDDED_CSS_DEVICE_PIXEL_RATIO=${GEA_EMBEDDED_CSS_DEVICE_PIXEL_RATIO}
    GEA_EMBEDDED_HAS_GENERATED_FONTS=1
    # Pin the frame ticker to core 0, where app_main/main_task also runs the
    # runtime/render event loop. That keeps render submission on the same core as
    # the display mutex + SPI/DMA-completion path and avoids the old per-boot
    # cross-core flush wait lottery.
    GEA_EMBEDDED_APP_FRAME_TASK_CORE=0
    # Unite the coalesced dirty windows into one full-screen bbox when they're dense.
    # MEASURED optimal for scattered 64-ball scenes: disabling it flushed HALF the
    # pixels (199K->92K) but was SLOWER (47->35fps, inflush 13.3->20.5ms) because the
    # tight windows fragment into 39 chunks and the CO5300 per-window/per-chunk setup
    # penalty dominates. Fewer, bigger windows beat fewer pixels on this panel.
    # Opt this FPU-less ESP32-S3 board into single-precision `number` storage:
    # geatsc's `gea_number` typedef (runtime/gea_number.h) becomes `float` instead
    # of soft-float `double`, so per-frame reactive/animation math runs on the
    # hardware FPU. Default (undefined) stays `double` for test262/host correctness.
    # ONE master switch strips ALL per-frame perf instrumentation on this board —
    # the app "gea.perf:" line, the scheduler "perf:"/"perf-lite:" harvest, per-op
    # refresh & canvas timing, the requestAnimationFrame queue timing, and heap
    # diagnostics. With it 0, every perf subsystem flag (defined in
    # lib/gea-embedded/include/gea_perf_config.h) is forced off: no esp_timer reads,
    # no counter increments, no stat resets, no log output — zero machinery. Set it
    # to 1 (or override an individual sub-flag) to profile. See gea_perf_config.h.
    # Production build: ALL perf instrumentation stripped (this is how the user's
    # 60fps reference was measured). The ungated PRODFPS probe in frame_scheduler.cpp
    # reports the true frame rate independently.
    GEA_EMBEDDED_FRAME_SCHEDULER_PERF_LOG=0
    GEA_EMBEDDED_TEXT_SPRITE_DIAG=0
    # css-3d-cube reads transform+gradient every frame on every node; embed the rare
    # fields inline in ComputedStyle (direct load, spine's access pattern) instead of the
    # rstyle() pool indirection. (Eventually geatsc sets this per-app from static usage.)
    GEA_EMBEDDED_RARE_STYLE_INLINE=1
    # Per-app: skip b300e2d's O(N^2) subtreeRevealsUnrecordedContent reveal-check for apps
    # whose content never pans off-clip (bouncing-balls-jsx). See the value block above.
    # DIAG 2026-07-08: uniting dirty into one full-screen bbox saves ~1.2ms of
    # dirty-tracking but forces the RENDER to re-rasterize every node in the bbox
    # each frame — including the static 26vmin FPS badge, measured at t:2136us/frame
    # (bigger than all 64 balls' fill). Keeping the sparse per-ball rects lets the
    # replay re-raster the badge only where a ball actually overlaps it ("only
    # re-render the changing parts"); the flush still coalesces via ADAPTIVE_COALESCE.
    GEA_EMBEDDED_DISPLAY_CO5300_FRAMEBUFFER_STREAM_FLUSH=${GEA_EMBEDDED_FRAMEBUFFER_STREAM_VALUE}
    # Per-app: pipeline the fused framebuffer flush like the present path (see value
    # block above). Takes priority over FRAMEBUFFER_STREAM_FLUSH's draining txColor
    # in display.cpp (streamFlush only runs when csHeldStream is false).
    # CS-held data-only present stream (window+RAMWR once per region, chunks stream as
    # continuations under one held CS). The per-chunk drawBitmap path drains ALL in-flight
    # DMA before every command, serializing raster against the wire (~18MB/s effective,
    # measured [chunk.probe] overlap=0). CS-held keeps the queue command-free mid-stream so
    # a chunk's raster overlaps the previous chunk's DMA → flush approaches the 40MB/s wire
    # floor (~10.3ms). Runtime-gated in display.cpp to any full-region present.
    # NOTE (2026-07-07): overlapping the flush with the app's next-frame compute by moving
    # the flush to a separate present task was tested in 4 configs, all WORSE than the
    # inline 50fps: core-1 task DEADLOCKS (CO5300 held-CS SPI wedge); same-core (low-prio,
    # high-prio single-buffer, high-prio double-buffer) all ~28fps — the flush slows to
    # ~18ms on the present task and the app still serializes against it. So the flush
    # stays inline on the app frame task; compute+flush can't overlap here. Full-screen-
    # dirty canvas apps are capped at ~50fps by the CO5300 SPI serialization + 40MB/s QSPI.
    # Single-buffer: the flush is synchronous on the app frame task (the CO5300 holds CS
    # across the chunked DMA, so a background present task deadlocks), so a second
    # framebuffer buys no app/flush overlap here — measured no change (still 47fps).
    GEA_EMBEDDED_DISPLAY_DOUBLE_BUFFER=0
    # NOTE (profiled 2026-06-23): flushing scattered balls as precise per-rect windows
    # instead of the coalesced bounding box was measured WORSE (43 vs 50fps): this
    # board's narrow QSPI flush runs ~4.5 px/us vs ~45 px/us wide, and 54 small chunks
    # multiply the per-chunk fused-raster cost. The bounding-box / adaptive-coalesce
    # flush is the correct design here; the 51->60 gap is retained COMPUTE, not flush.
    # (kept DIRTY_REGION_MAX_RECTS at its 32 default; raising it only helped precision,
    # which the flush then undoes for good reason.)
    # This board's flush cost is per-pixel (PSRAM->staging copy) with ~0 per-window setup,
    # so coalescing scattered dirty rects into gap-filled bands is pure waste — it spiked the
    # copy to ~10ms on wide-dirty (spread-balls) frames and missed the TE. Tighten the dirty
    # gap-merge to near-touching rects only so the flush copies the balls, not the gaps.
    GEA_EMBEDDED_DIRTY_COALESCE_GAP_SHIFT=3
    # Old-spine comparison mode: persistent framebuffer path, no replay-fused
    # flush. This keeps canvas-3d on the path used by the 70-90fps historical
    # measurements while we compare the newer runtime/binary size separately.
    # Golden (e6614f6a, 62fps) used no partial-flush edge pad and showed no smudge.
    # The 2px all-sides pad inflates every per-rect ball flush window (~24/frame:
    # 15k -> 24k px). Drop it; if the CO5300 left-edge smudge reappears it's a
    # separate regression to fix at its source, not by padding every flush.
    GEA_EMBEDDED_DISPLAY_PARTIAL_FLUSH_EDGE_PAD_PX=0
    # QSPI display SPI clock. 80 MHz is the panel's proven rate and the source
    # default (display.cpp). Pinned explicitly here because the build had drifted
    # to an effective 60 MHz (no CMake/cache/source basis — a stale configure
    # artifact). A full-screen flush is 410x502x2B = 411 KB, bandwidth-bound over
    # the 4 QSPI lanes, so the clock sets flush time linearly: 80 MHz (~40 MB/s,
    # ~10.3 ms) vs 60 MHz (~30 MB/s, ~13.7 ms). Dominates full-screen canvas apps.
    GEA_EMBEDDED_DISPLAY_QSPI_PCLK_HZ=${GEA_CUSTOM_QSPI_PCLK_HZ}
    # Direct PSRAM->SPI framebuffer flush: DISABLED — we use the
    # PSRAM->internal-staging->SPI path instead. Exhaustively tested (PSRAM at
    # 80/60/40/20 MHz, GDMA burst 32/64B, and PSRAM overclocked to 120 MHz): the
    # GDMA can't keep the 64-byte SPI TX FIFO fed straight from octal PSRAM for a
    # full-frame stream, so it underflows, and the underflow recovery hangs the
    # frame task. Staging is the correct, stable 60 fps path on this board.
    # STATIC_BACKDROP: ON. Worth ~18 fps here; two wrong turns are recorded so
    # neither is repeated.
    #
    # Wrong turn 1 -- blamed for a rendering artifact. On 2026-09-15 this flag was
    # switched off to chase byte-swapped magenta/orange pixels along css-3d-cube's
    # face seams, on the theory that the per-frame blit window stranded stale colours
    # at a CO5300 dropped column. The flag was innocent. Those pixels came from
    # scalarPx in drawTransformedLinearGradient pairing a toRgb565 read (panel ->
    # normal) with a toNative write. toNative is the FORMAT converter and is the
    # identity on RGB565, so it applies NO panel-endian swap -- every pixel that path
    # wrote landed byte-swapped. It showed only at span heads/tails (the cube
    # silhouette) and on geometry too thin to reach the aligned PIE path (the 2px
    # horizon), which is what made it look like a seam artifact. Fixed in core
    # (render.cpp); with that fix the corruption is gone AND the backdrop is on.
    #
    # Wrong turn 2 -- reading the absence of [bdrop] lines as "never engages".
    # It means the opposite. The cache bakes ONCE at settle and a kQuiet frame KEEPS
    # it (tree_render.cpp), so a healthy steady state logs nothing at all; a log line
    # appears only on a bake or a drop. Nor does recprobe fullrebuilds:90/90 mean the
    # path is idle -- that counts display-list RECORDS, which is a different question
    # from whether the backdrop pixels are blitted. The counter that does answer it is
    # `tree(count:N direct:N)`, and it is a PER-FRAME average (treeRefreshCalls /
    # frameCount, treeDirectReplayCalls / frameCount -- frame_scheduler.cpp), so
    # direct:1 is "direct replay on every refreshing frame", not "1 frame in 90".
    #
    # Measured, css-3d-cube translucent, 55s windows: ON 50-56 fps (mean 52),
    # OFF 31-44 fps (mean 34). Turning it off also switches off the transform
    # reproject, which is gated on staticBackdropActive().
    GEA_EMBEDDED_DISPLAY_STATIC_BACKDROP=1
    GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_FLUSH=0
    # No mid-stream pacing on full-frame flushes. PACE_CHUNKS>0 forces a full
    # waitForFlushComplete() drain every N RAMWRC chunks. Measured: dropping
    # from 4 to 0 only saved ~0.8 ms of the ~6 ms per-flush wait — most of that
    # wait is 2-slot flush-semaphore backpressure (16-row pool, internal-RAM
    # starved), not the pace drain. Still keep 0: the semaphore already
    # backpressures the queue so the pace is redundant, and it's the source
    # default. (Was =4 to reproduce an old canvas-3d spine baseline.)
    GEA_EMBEDDED_DISPLAY_CO5300_STREAM_PACE_CHUNKS=0
    GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_STREAM_PACE_CHUNKS=0
    GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_RAMWRC_CONTINUE=1
    GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_CS_HELD_STREAM=1
    GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_MAX_TRANSFER_BYTES=32256
    GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_STATIC_TX_PROBE=0
    GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_STATIC_TX_PROBE_IDLE_FLUSH=0
    GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_EDGE_GUARD_BYTES=0
    GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_STAGED_PREFIX_ROWS=0
    GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_ALIGN_TRANSFERS=1
    # Real direct-PSRAM: packed stride (410 px, 820 B/row) keeps the framebuffer
    # contiguous so flushFramebufferRectDirect takes the directBytes branch and
    # GDMA reads PSRAM with no internal-RAM staging. CS_HELD_STREAM=1 above keeps
    # the SPI tx open across the whole frame so the touch task can't yield
    # between segments and starve the FIFO. REQUIRE_LENGTH_ALIGNMENT=0 lets the
    # final 6-row tail also flow direct from PSRAM (vs being staged through an
    # internal-RAM buffer). The GDMA hardware accepts non-64-aligned descriptor
    # tails; the matching esp_cache_msync uses ESP_CACHE_MSYNC_FLAG_UNALIGNED.
    GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_REQUIRE_LENGTH_ALIGNMENT=0
    GEA_EMBEDDED_DISPLAY_SOFTWARE_SCROLL_PADDED_STRIDE=0
    GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_PADDED_ROW_STREAM=0
    # Only relevant when DIRECT_PSRAM_FLUSH=1 (disabled above). Left at 0.
    GEA_EMBEDDED_CO5300_SPI_MANUAL_DMA_ALIGN_FLAG=0
    # Was =1 from an old display-pacing experiment (f06ad9724) that disabled the
    # then-broken queueFrameEvent catch-up. =0 re-enables catch-up, now driven by
    # the work-based, event-loop graceful-overrun path (frame_scheduler/runtime).
    GEA_EMBEDDED_FRAME_SCHEDULER_DROP_CATCHUP_FRAMES=0
    GEA_EMBEDDED_APP_FRAME_TASK_PRIORITY=23
    # (perf-lite and all other perf sub-flags are governed by GEA_EMBEDDED_PERF=0 above.)
    # 2-core replay split: defaults (96 rows / 64k px) only engage at the largest
    # dirty phases of an animated-transform scene; lower so mid-size regions split
    # too. Measured on css-3d-cube (glassy): median 52.3 -> 59.2 fps, min 44 -> 49.
    GEA_EMBEDDED_RENDER_PARALLEL_MIN_ROWS=48
    GEA_EMBEDDED_RENDER_PARALLEL_MIN_PIXELS=24000
    ${GEA_EMBEDDED_DIRECT_CANVAS_COMPILE_DEFINITIONS}
    ${GEA_EMBEDDED_BLE_COMPILE_DEFINITIONS}
    ${GEA_EMBEDDED_HTTPS_COMPILE_DEFINITIONS}
    ${GEA_EMBEDDED_CAPABILITY_COMPILE_DEFINITIONS}
    # Serve device logs over TCP 8081 (`scripts/board ota-monitor` already speaks
    # the framing). This board has the internal DRAM for the ~6 KiB task since
    # the IPC task stacks were cut from 16 KiB to 4 KiB, and without it a board
    # whose USB console has dropped has no way to show a log at all.
    GEA_EMBEDDED_DIAGNOSTICS_ENABLED=1
)

# Panel power (Display.sleep()/wake()): this board's CO5300 binding implements
# Sleep In/Out, so display.cpp provides the strong gea_display_set_powered /
# gea_display_powered hooks.
target_compile_definitions(${COMPONENT_LIB} PRIVATE GEA_EMBEDDED_DISPLAY_PANEL_POWER=1)
# The panel's corners are rounded; what draws near the edges (Home's status
# bar) keeps clear of a 70px radius.
target_compile_definitions(${COMPONENT_LIB} PRIVATE GEA_EMBEDDED_DISPLAY_CORNER_RADIUS=70)

# Production lockdown: gated by CONFIG_GEA_EMBEDDED_PRODUCTION_LOCKDOWN (sdkconfig.defaults).
# When enabled, adds defines that compile out perf/heap logs and disable diagnostics server.
if(CONFIG_GEA_EMBEDDED_PRODUCTION_LOCKDOWN)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE
        GEA_EMBEDDED_FRAME_SCHEDULER_PERF_LOG=1
        GEA_EMBEDDED_HEAP_DIAGNOSTICS_LOG=0
        GEA_FRAME_PERF_LOG=0
        GEA_EMBEDDED_DIAGNOSTICS_DISABLED=1
    )
endif()

target_compile_options(${COMPONENT_LIB} PRIVATE
    -Wno-unused-parameter
    -Wno-sign-compare
    -Wno-missing-field-initializers
    -Wno-implicit-fallthrough
    $<$<COMPILE_LANGUAGE:C>:-Wno-old-style-declaration>
    -Wno-misleading-indentation
    -Wno-type-limits
    -Wno-maybe-uninitialized
    -Wno-calloc-transposed-args
    -Wno-unused-function
    -Wno-clobbered
    # Interleave literal pools with code for every gea framework/runtime TU (not
    # just the generated app archive): the decomposed framework sources each instantiate the
    # shared gea_cpp_value COMDATs (record_get, callable helpers), whose large
    # functions otherwise overflow the xtensa l32r literal range at link
    # ("dangerous relocation: l32r: literal target out of range"). xtensa-only —
    # empty on riscv (esp32-p4), where the flag is rejected. See gea_framework.cmake.
    ${GEA_XTENSA_LITERALS}
)

# --- App compilation: vite-plugin-gea -> geatsc ---

_gea_collect_app_sources(_ACTIVE_APP_SRCS "${GEA_EMBEDDED_APP_DIR}")
_gea_collect_app_assets(_ACTIVE_APP_ASSETS "${GEA_EMBEDDED_APP_DIR}")
# The Gea compiler emits JS and IR, then geatsc emits C++. We use a stamp file as
# the canonical OUTPUT because geatsc now writes a source manifest plus multiple
# translation units. The generated archive consumes geatsc-sources.txt after this
# command has completed.
set(_GEATSC_BIN "${GEA_COMPILER}/dist/cli.js")
set(_GEATSC_BUILD_STAMP "${GENERATED_APP_DIR}/geatsc_build.stamp")
set(_GEA_VITE_GEATSC_SCRIPT "${GEA_CORE}/scripts/build-gea-vite-geatsc.mjs")
file(GLOB_RECURSE _GEATSC_DIST_SRCS CONFIGURE_DEPENDS
    "${GEA_COMPILER}/dist/*.js"
    "${GEA_COMPILER}/dist/targets/cpp/runtime/*.cpp"
    "${GEA_PLUGIN}/dist/*.js"
)
add_custom_command(
    OUTPUT ${_GEATSC_BUILD_STAMP}
    COMMAND node ${_GEA_VITE_GEATSC_SCRIPT}
            --build-config "${GEA_BUILD_CONFIG_JSON}"
            --app-dir ${GEA_EMBEDDED_APP_DIR}
            --entry ${GEA_EMBEDDED_APP_ENTRY}
            --out-dir ${GENERATED_APP_DIR}
            --geatsc-bin ${_GEATSC_BIN}
            --font-device-pixel-ratio ${GEA_EMBEDDED_CSS_DEVICE_PIXEL_RATIO}
            --pixel-panel-endian ${GEA_EMBEDDED_TARGET_PIXEL_PANEL_ENDIAN}
            ${GEA_EMBEDDED_FONT_VIEWPORT_ARGS}
            --gea-ir-backend
            # Stylesheet registration as a function app_main calls at boot and the
            # runtime calls again when an installed app exits back to Home; as a
            # static constructor it ran once, and Home came back unstyled.
            --cpp-prelude-symbol gea_plugin_cpp_register_prelude
            # gea.compilerPlugins: an app's own geatsc plugins, e.g. the one that
            # declares its native host-function boundary. Empty for most apps.
            ${GEA_EMBEDDED_APP_GEATSC_PLUGIN_ARGS}
    COMMAND ${CMAKE_COMMAND} -E touch ${_GEATSC_BUILD_STAMP}
    DEPENDS
        "${GEA_BUILD_CONFIG_JSON}"
        ${GEA_EMBEDDED_APP_GEATSC_PLUGINS}
        ${_ACTIVE_APP_SRCS}
        ${_ACTIVE_APP_ASSETS}
        ${_GEATSC_BIN}
        ${_GEATSC_DIST_SRCS}
        ${_GEA_COMPILER_DEP_SRCS}
        ${_GEA_FONT_ASSETS}
    BYPRODUCTS
        "${GEATSC_SOURCE_LIST}"
        "${GENERATED_APP_DIR}/entry.cpp"
        "${GENERATED_APP_DIR}/generated_support.hpp"
        "${GENERATED_APP_DIR}/runtime.cpp"
        "${GENERATED_APP_DIR}/runtime_pch.h"
        ${GENERATED_CONFIG_H}
        ${GENERATED_FONT_CPP}
        ${GENERATED_FONT_H}
        ${GENERATED_ASSETS_CPP}
        "${GENERATED_APP_DIR}/gea-vite-bundle.js"
    COMMENT "Compiling ${GEA_EMBEDDED_APP}: TSX -> JS via vite-plugin-gea -> C++ via geatsc"
    VERBATIM
)
add_custom_target(geatsc_build ALL DEPENDS ${_GEATSC_BUILD_STAMP})
gea_geatsc_add_generated_archive(
    TARGET ${COMPONENT_LIB}
    NAME geatsc_active_archive
    SOURCE_LIST "${GEATSC_SOURCE_LIST}"
    OUTPUT "${GEATSC_ARCHIVE}"
    DEPENDS ${_GEATSC_BUILD_STAMP}
    COMPILE_OPTIONS ${GEATSC_COMPILE_OPTIONS}
    COMPILE_DEFINITIONS ${GEATSC_COMPILE_DEFINITIONS}
)
# The Unix Makefiles generator emits the geatsc_build.stamp rule in a
# separate sub-make from the archive target. On a cold build both reach the
# stamp independently and run the TSX->C++ compile twice in parallel, racing
# on the shared apps/<app>/module-graph dir (ENOTEMPTY). Order the archive
# after geatsc_build so the stamp is already fresh and the compile runs once.
add_dependencies(geatsc_active_archive geatsc_build)

# Embedded image assets (gea_asset_*): the generated TU defines weak const
# arrays referenced from libgea_active_geatsc.a. Weak-only archive members are
# never extracted to resolve a cross-archive reference, so force the dedicated
# asset archive in. Keep the archive and both linker-state switches in one
# argument: otherwise CMake can separate the switches across IDF's repeated
# dependency groups. --gc-sections still drops unused asset sections.
add_library(gea_active_app_assets STATIC "${GENERATED_ASSETS_CPP}")
target_include_directories(gea_active_app_assets PRIVATE ${GEA_FW_INCLUDE_DIRS})
add_dependencies(gea_active_app_assets geatsc_build)
target_link_libraries(${COMPONENT_LIB} PRIVATE
    "-Wl$<COMMA>--whole-archive$<COMMA>$<TARGET_FILE:gea_active_app_assets>$<COMMA>--no-whole-archive")
# A $<TARGET_FILE> inside a link flag orders nothing: without this the link can
# run before the archive exists ("cannot find libgea_active_app_assets.a").
add_dependencies(${COMPONENT_LIB} gea_active_app_assets)

gea_framework_inherit_build_settings()
