set(GEA_EMBEDDED_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../../..")
cmake_path(ABSOLUTE_PATH GEA_EMBEDDED_ROOT NORMALIZE)

# geastack split: resolve the gea framework via npm + the shared manifest.
# Exports GEA_CORE/GEA_COMPILER/GEA_PLUGIN/GEA_CHIPS/GEA_HOST,
# GEA_APP_ENTRY_SRC, and GEA_FW_CXX_SOURCES/GEA_FW_C_SOURCES/GEA_FW_INCLUDE_DIRS.
include("${GEA_EMBEDDED_ROOT}/targets/esp32/gea_framework.cmake")
include("${GEA_EMBEDDED_ROOT}/targets/cmake/geatsc_generated_archive.cmake")

# The esp32-s31 base for composed boards (targets/<id>.json, `extends: esp32-s31`).
# It is no board of its own and builds only through one. The JSON
# definition names the chips and pins; the gea CLI generates board.h and
# target.cmake from it into the build directory before configure, and passes the
# definition both as -DGEA_BOARD_DEFINITION and in the environment: IDF's
# requirement-extraction pass (cmake -P) runs before the -D arguments reach the
# cache, and a composed chip's own REQUIRES have to be visible in that pass.
if(NOT GEA_BOARD_DEFINITION AND DEFINED ENV{GEA_BOARD_DEFINITION})
    set(GEA_BOARD_DEFINITION "$ENV{GEA_BOARD_DEFINITION}")
endif()
if(NOT GEA_BOARD_DEFINITION AND NOT CMAKE_SCRIPT_MODE_FILE)
    message(FATAL_ERROR "esp32-s31 is the base for composed boards; build one through the gea CLI (gea build --board <alias>).")
endif()
if(GEA_BOARD_DEFINITION)
    if(NOT GEA_CUSTOM_TARGET_DIR AND DEFINED ENV{GEA_CUSTOM_TARGET_DIR})
        set(GEA_CUSTOM_TARGET_DIR "$ENV{GEA_CUSTOM_TARGET_DIR}")
    endif()
    if(NOT GEA_CUSTOM_TARGET_DIR)
        set(GEA_CUSTOM_TARGET_DIR "${CMAKE_BINARY_DIR}/gea-custom-target")
    endif()
    if(NOT EXISTS "${GEA_CUSTOM_TARGET_DIR}/target.cmake")
        message(FATAL_ERROR "Custom board files were not generated at ${GEA_CUSTOM_TARGET_DIR}. Run this target through the gea CLI (gea build --board <alias>).")
    endif()
    include("${GEA_CUSTOM_TARGET_DIR}/target.cmake")
    message(STATUS "Custom board: ${GEA_BOARD_DEFINITION}")
endif()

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
# geatsc gets the composed board's own name, panel pixel order and font viewport.
set(GEA_EMBEDDED_CPP_BOARD "${GEA_CUSTOM_TARGET_BOARD_ID}")
set(GEA_EMBEDDED_TARGET_PIXEL_PANEL_ENDIAN ${GEA_CUSTOM_TARGET_PIXEL_PANEL_ENDIAN})
set(GEA_EMBEDDED_FONT_VIEWPORT_ARGS "")
if(GEA_CUSTOM_TARGET_VIEWPORT_WIDTH AND GEA_CUSTOM_TARGET_VIEWPORT_HEIGHT)
    set(GEA_EMBEDDED_FONT_VIEWPORT_ARGS
        --font-viewport-width ${GEA_CUSTOM_TARGET_VIEWPORT_WIDTH}
        --font-viewport-height ${GEA_CUSTOM_TARGET_VIEWPORT_HEIGHT})
endif()
# The board's own ratio (chips.display.devicePixelRatio), unless the app names one.
set(_GEA_S31_CSS_DEVICE_PIXEL_RATIO "1.0")
if(GEA_CUSTOM_TARGET_CSS_DEVICE_PIXEL_RATIO)
    set(_GEA_S31_CSS_DEVICE_PIXEL_RATIO "${GEA_CUSTOM_TARGET_CSS_DEVICE_PIXEL_RATIO}")
endif()
set(GEA_EMBEDDED_CSS_DEVICE_PIXEL_RATIO "${_GEA_S31_CSS_DEVICE_PIXEL_RATIO}" CACHE STRING "Logical CSS px to physical pixel scale for this board")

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

# The geatsc step's inputs and the linker-script cache: see the helper.
include("${GEA_EMBEDDED_ROOT}/targets/esp32/gea_geatsc_inputs.cmake")

# host/camera.cpp (and the rest of the generic host layer) now comes from the
# shared manifest gea_sources.sh — it compiles on every board and is a runtime
# no-op where there's no camera, so no board-specific gating is needed here.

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
set(GEA_EMBEDDED_APP_NATIVE_INCLUDE_DIRS "")
foreach(_GEA_EMBEDDED_APP_NATIVE_SOURCE_REL IN LISTS GEA_EMBEDDED_APP_NATIVE_SOURCE_RELS)
    list(APPEND GEA_EMBEDDED_APP_NATIVE_SOURCES "${GEA_EMBEDDED_APP_DIR}/${_GEA_EMBEDDED_APP_NATIVE_SOURCE_REL}")
    get_filename_component(_GEA_APP_NATIVE_DIR "${GEA_EMBEDDED_APP_DIR}/${_GEA_EMBEDDED_APP_NATIVE_SOURCE_REL}" DIRECTORY)
    list(APPEND GEA_EMBEDDED_APP_NATIVE_INCLUDE_DIRS "${_GEA_APP_NATIVE_DIR}")
endforeach()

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

set(APP_GENERATED_SOURCES
    ${GEA_EMBEDDED_APP_NATIVE_SOURCES}
    "${GEA_APP_ENTRY_SRC}"
    ${GENERATED_FONT_CPP}
    ${GENERATED_ASSETS_CPP}
)
if(NOT GEA_BUILD_COMPILER_GENERATED_CODE_OPTIMIZATION)
    set(GEA_BUILD_COMPILER_GENERATED_CODE_OPTIMIZATION "O2")
endif()
set(GEATSC_COMPILE_OPTIONS
    -Wno-unused-variable
    -Wno-return-type
    -${GEA_BUILD_COMPILER_GENERATED_CODE_OPTIMIZATION}
)
set(GEATSC_COMPILE_DEFINITIONS "")
if(NOT CMAKE_SCRIPT_MODE_FILE)
    set_source_files_properties(
        "${GEA_HOST}/host/rtc_esp.cpp"
        PROPERTIES COMPILE_OPTIONS "-Wno-unused-variable;-O2"
    )
endif()
set(GEA_EMBEDDED_HTTPS_REQUIRES "")
set(GEA_EMBEDDED_HTTPS_COMPILE_DEFINITIONS "")
set(GEA_EMBEDDED_BLE_COMPILE_DEFINITIONS "")
# One name for "this build compiles the BLE OTA path", so the source lists below
# gate on the same condition that defines the macro ble_hid.cpp compiles under.
set(GEA_EMBEDDED_BLE_OTA_ENABLED 0)
if(DEFINED ENV{GEA_EMBEDDED_BLE_OTA} AND "$ENV{GEA_EMBEDDED_BLE_OTA}" STREQUAL "1")
    set(GEA_EMBEDDED_BLE_OTA_ENABLED 1)
    list(APPEND GEA_EMBEDDED_BLE_COMPILE_DEFINITIONS GEA_EMBEDDED_BLE_OTA=1)
endif()
if("${_GEA_EMBEDDED_HOST_BINDINGS}" MATCHES "(^|;)ble($|;)")
    list(APPEND GEA_EMBEDDED_BLE_COMPILE_DEFINITIONS GEA_EMBEDDED_APP_USES_BLE=1)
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

if(_GEA_EMBEDDED_ENABLE_HTTPS)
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

# The composed board's chips, as its definition names them (the rgb_panel binding
# IS the Display; touch, power, IMU, expander and RTC or their *_absent backends;
# the speaker's binding).
set(GEA_S31_BOARD_SOURCES ${GEA_CUSTOM_TARGET_DISPLAY_SOURCES} ${GEA_CUSTOM_TARGET_PERIPHERAL_SOURCES})
set(GEA_S31_BOARD_REQUIRES ${GEA_CUSTOM_TARGET_REQUIRES})
set(GEA_S31_BOARD_DEFINITIONS ${GEA_CUSTOM_TARGET_COMPILE_DEFINITIONS} GEA_CUSTOM_TARGET_ACTIVE=1)

# A QSPI panel is a chip binding behind the shared display layer. The S31 uploads
# to it straight from the PSRAM framebuffer: the settings are the ones the
# ESP-Mosaico runs its panel with.
if(GEA_CUSTOM_TARGET_DISPLAY_INTERFACE STREQUAL "qspi")
    list(APPEND GEA_S31_BOARD_SOURCES "${GEA_EMBEDDED_ROOT}/targets/esp32/display.cpp")
    # display.cpp: the PPA scales full-frame images (ppa_scaled_blit.h).
    list(APPEND GEA_S31_BOARD_REQUIRES esp_driver_spi esp_driver_ppa)
    if(NOT GEA_CUSTOM_QSPI_PCLK_HZ)
        set(GEA_CUSTOM_QSPI_PCLK_HZ 40000000)
    endif()
    list(APPEND GEA_S31_BOARD_DEFINITIONS
        GEA_EMBEDDED_PIXEL_PANEL_ENDIAN=1
        GEA_EMBEDDED_DISPLAY_QSPI_PCLK_HZ=${GEA_CUSTOM_QSPI_PCLK_HZ}
        GEA_EMBEDDED_DISPLAY_CO5300_FRAMEBUFFER_STREAM_FLUSH=0
        GEA_EMBEDDED_DISPLAY_PARTIAL_FLUSH_EDGE_PAD_X_PX=0
        GEA_EMBEDDED_DISPLAY_PARTIAL_FLUSH_EDGE_PAD_Y_PX=0
        GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_FLUSH=1
        GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_STREAM_PACE_CHUNKS=0
        GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_RAMWRC_CONTINUE=1
        GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_CS_HELD_STREAM=1
        GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_MAX_TRANSFER_BYTES=32256
        GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_STATIC_TX_PROBE=0
        GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_STATIC_TX_PROBE_IDLE_FLUSH=0
        GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_EDGE_GUARD_BYTES=0
        GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_STAGED_PREFIX_ROWS=0
        GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_ALIGN_TRANSFERS=1
        GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_REQUIRE_LENGTH_ALIGNMENT=0
        GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_PADDED_ROW_STREAM=0
        GEA_EMBEDDED_DISPLAY_SOFTWARE_SCROLL_PADDED_STRIDE=0)
endif()

# A codec's binding comes with the peripherals; an app with no sound leaves it
# out, together with esp_codec_dev (gea-dependencies.json).
set(GEA_S31_CODEC_AUDIO 0)
if(GEA_CUSTOM_TARGET_AUDIO_DRIVER STREQUAL "es8311")
    if(GEA_EMBEDDED_CAPABILITY_AUDIO)
        set(GEA_S31_CODEC_AUDIO 1)
    else()
        list(FILTER GEA_S31_BOARD_SOURCES EXCLUDE REGEX "/chip_bindings/audio/")
    endif()
endif()
if(GEA_S31_CODEC_AUDIO)
    list(APPEND GEA_S31_BOARD_SOURCES "${GEA_HOST}/audio_runtime.cpp")
    list(APPEND GEA_S31_BOARD_REQUIRES esp_codec_dev)
    if(GEA_EMBEDDED_CAPABILITY_AEC)
        list(APPEND GEA_S31_BOARD_SOURCES
            "${GEA_EMBEDDED_ROOT}/targets/esp32/chip_bindings/audio/echo_cancellation.cpp")
        list(APPEND GEA_S31_BOARD_REQUIRES esp-sr)
    endif()
    list(APPEND GEA_S31_BOARD_DEFINITIONS GEA_EMBEDDED_APP_USES_AUDIO=1 GEA_BOARD_HAS_SPEAKER=1)
elseif(GEA_CUSTOM_TARGET_AUDIO_SOURCES)
    list(APPEND GEA_S31_BOARD_SOURCES ${GEA_CUSTOM_TARGET_AUDIO_SOURCES} "${GEA_HOST}/audio_runtime.cpp")
    list(APPEND GEA_S31_BOARD_DEFINITIONS GEA_EMBEDDED_APP_USES_AUDIO=1 GEA_BOARD_HAS_SPEAKER=1)
else()
    list(APPEND GEA_S31_BOARD_SOURCES "${GEA_EMBEDDED_ROOT}/targets/esp32/services/audio_runtime_stub.cpp")
    # media.cpp calls the track hooks whether or not an app plays sound; with
    # no speaker binding to define them, audio_absent.cpp does. Home's keep
    # list drops any member with an unresolved Gea reference, and media.cpp
    # took most of the framework down with it.
    list(APPEND GEA_S31_BOARD_SOURCES "${GEA_EMBEDDED_ROOT}/targets/esp32/audio_absent.cpp")
    list(APPEND GEA_S31_BOARD_DEFINITIONS GEA_EMBEDDED_AUDIO_UNUSED=1)
endif()

# The network follows the app's analysed capability (GEA_EMBEDDED_CAPABILITY_NETWORK
# from the CLI): an app with no network use links no Wi-Fi station, HTTP OTA
# server or RTC, and the host facades (fetch/http/websocket) compile their
# ESP-IDF network side out under GEA_EMBEDDED_WIFI_DISABLED.
if(GEA_EMBEDDED_CAPABILITY_NETWORK)
    set(GEA_S31_CONNECTIVITY_SOURCES
        "${GEA_EMBEDDED_ROOT}/targets/esp32/connectivity/diagnostics_transport.cpp"
        # WiFi station driver (registerDriver / WifiStation) on the S31's own radio.
        "${GEA_EMBEDDED_ROOT}/targets/esp32/connectivity/wifi.cpp")
    set(GEA_S31_OTA_SOURCES
        "${GEA_EMBEDDED_ROOT}/targets/esp32/services/ota.cpp"
        # ota.cpp stages the image through ota_image.cpp (and its debug hooks).
        "${GEA_EMBEDDED_ROOT}/targets/esp32/services/ota_image.cpp")
    set(GEA_S31_NETWORK_REQUIRES esp-tls esp_http_server esp_http_client)
else()
    set(GEA_S31_CONNECTIVITY_SOURCES
        "${GEA_EMBEDDED_ROOT}/targets/esp32/connectivity/diagnostics_transport_offline.cpp"
        "${GEA_EMBEDDED_ROOT}/targets/esp32/connectivity/wifi_debug_offline.cpp")
    set(GEA_S31_OTA_SOURCES "")
    set(GEA_S31_NETWORK_REQUIRES "")
    list(APPEND GEA_S31_BOARD_DEFINITIONS
        GEA_EMBEDDED_WIFI_DISABLED=1
        GEA_EMBEDDED_NETWORK_SERVICES_DISABLED=1)
    if(GEA_EMBEDDED_BLE_OTA_ENABLED)
        # Staging an image follows OTA, not the network: BLE OTA streams the
        # bytes over GATT into the same writer.
        set(GEA_S31_OTA_SOURCES "${GEA_EMBEDDED_ROOT}/targets/esp32/services/ota_image.cpp")
    else()
        list(APPEND GEA_S31_BOARD_DEFINITIONS GEA_EMBEDDED_OTA_DISABLED=1)
    endif()
endif()
# Bluetooth follows the app's analysed capability, as the network does: ESP-IDF
# has no `bt` component (nor its headers) while CONFIG_BT_ENABLED is off, and the
# CLI turns that on from the same capability.
if(GEA_EMBEDDED_CAPABILITY_BLE OR GEA_EMBEDDED_BLE_OTA_ENABLED)
    list(APPEND GEA_S31_CONNECTIVITY_SOURCES "${GEA_EMBEDDED_ROOT}/targets/esp32/connectivity/ble_hid.cpp")
    list(APPEND GEA_S31_NETWORK_REQUIRES bt)
else()
    list(APPEND GEA_S31_BOARD_DEFINITIONS GEA_EMBEDDED_BLE_DISABLED=1)
endif()
# The Bluetooth speaker is Classic Bluetooth, on the other host stack: the CLI
# never selects it together with the LE host above.
if(GEA_EMBEDDED_CAPABILITY_BLUETOOTH_SPEAKER)
    list(APPEND GEA_S31_CONNECTIVITY_SOURCES "${GEA_EMBEDDED_ROOT}/targets/esp32/connectivity/bluetooth_speaker.cpp")
    list(APPEND GEA_S31_NETWORK_REQUIRES bt)
endif()
if(GEA_EMBEDDED_CAPABILITY_IEEE802154)
    list(APPEND GEA_S31_CONNECTIVITY_SOURCES "${GEA_EMBEDDED_ROOT}/targets/esp32/connectivity/ieee802154.cpp")
    list(APPEND GEA_S31_NETWORK_REQUIRES ieee802154 esp_coex)
endif()
if(GEA_EMBEDDED_CAPABILITY_USB_DRIVE)
    list(APPEND GEA_S31_BOARD_SOURCES "${GEA_EMBEDDED_ROOT}/targets/esp32/usb_drive.cpp")
    list(APPEND GEA_S31_BOARD_REQUIRES esp_tinyusb)
endif()
# No camera on a composed S31 board: host/camera.cpp links against the absent backend.
set(GEA_S31_CAMERA_SOURCES "camera_absent.cpp")

# The BOOT button reports to a system shell when one is installed (host/system.h).
set(GEA_BOARD_LAUNCHER_BUTTON_SOURCES "launcher_button.cpp")
# The entry point, and the memory card as the file cache it installs.
set(GEA_S31_APP_MAIN_SOURCES "app_main.cpp")
set(GEA_S31_STORAGE_SOURCES "sdcard_mount.cpp")
set(GEA_S31_BOARD_INCLUDE_DIRS "")

# How the base runs a frame. A list, like the sources above, for the reason below.
set(GEA_S31_BASE_DEFINITIONS
    # WiFi re-enabled for network apps (e.g. maps OSM tiles). Was =1 to isolate
    # whether WiFi PSRAM/cache-bus contention starves the direct-PSRAM SPI flush
    # FIFO; the WPA2-auth stack overflow is already mitigated by the osi_funcs
    # task-stack bump in wifi.cpp. Re-add `GEA_EMBEDDED_WIFI_DISABLED=1` here if
    # WiFi DMA/ISR traffic regresses the display flush. (#ifdef/#ifndef key on
    # defined-ness, so this must be ABSENT — not =0 — to enable WiFi.)
    GEA_EMBEDDED_AUDIO_DISABLED=0
    GEA_EMBEDDED_DEFAULT_FRAME_INTERVAL_US=16000
    GEA_EMBEDDED_FRAME_SCHEDULER_USE_ESP_TIMER=1
    GEA_EMBEDDED_FRAME_SCHEDULER_IDLE_YIELD_TICKS=0
    GEA_EMBEDDED_FRAME_SCHEDULER_MAX_CATCHUP_FRAMES_BEFORE_YIELD=60
    GEA_EMBEDDED_DIRTY_REGION_MAX_RECTS=64
    GEA_EMBEDDED_FLUSH_ANCHOR_LEFT_PARTIAL_RECTS=0
    GEA_EMBEDDED_RENDER_PARALLEL_MIN_ROWS=48
    GEA_EMBEDDED_RENDER_PARALLEL_MIN_PIXELS=24576
    # Fallback FreeRTOS frame ticker affinity when the esp_timer scheduler is disabled.
    GEA_EMBEDDED_APP_FRAME_TASK_CORE=0
    # Was =1 from an old display-pacing experiment (f06ad9724) that disabled the
    # then-broken queueFrameEvent catch-up. =0 re-enables catch-up, now driven by
    # the work-based, event-loop graceful-overrun path (frame_scheduler/runtime).
    GEA_EMBEDDED_FRAME_SCHEDULER_DROP_CATCHUP_FRAMES=0
    GEA_EMBEDDED_APP_FRAME_TASK_PRIORITY=23
)

# A board with code of its own names a folder beside its definition
# (`extension`). Everything the main component is built from is in a list by
# now, so the board's board.cmake adds to the lists, takes entries out or
# replaces them: its power rail, its storage, its camera, its own entry point.
# IDF's requirement-extraction pass (cmake -P) reads it too, so target_*
# commands belong in gea_board_extension_finish(<component library>), which it
# may define and which runs once the component is registered.
#   GEA_S31_APP_MAIN_SOURCES, GEA_BOARD_LAUNCHER_BUTTON_SOURCES,
#   GEA_S31_STORAGE_SOURCES, GEA_S31_CAMERA_SOURCES, GEA_S31_BOARD_SOURCES,
#   GEA_S31_CONNECTIVITY_SOURCES, GEA_S31_OTA_SOURCES   sources
#   GEA_S31_BOARD_REQUIRES, GEA_S31_NETWORK_REQUIRES     components
#   GEA_S31_BOARD_DEFINITIONS, GEA_S31_BASE_DEFINITIONS  compile definitions
#   GEA_S31_BOARD_INCLUDE_DIRS                           include directories
#   GEATSC_COMPILE_OPTIONS                               the generated code's
if(GEA_CUSTOM_TARGET_EXTENSION_DIR)
    if(IS_DIRECTORY "${GEA_CUSTOM_TARGET_EXTENSION_DIR}/include")
        list(APPEND GEA_S31_BOARD_INCLUDE_DIRS "${GEA_CUSTOM_TARGET_EXTENSION_DIR}/include")
    endif()
    if(EXISTS "${GEA_CUSTOM_TARGET_EXTENSION_DIR}/board.cmake")
        include("${GEA_CUSTOM_TARGET_EXTENSION_DIR}/board.cmake")
    endif()
endif()

idf_component_register(
    SRCS
        ${GEA_S31_APP_MAIN_SOURCES}
        "${GEA_EMBEDDED_ROOT}/targets/esp32/board/i2c.cpp"
        ${GEA_BOARD_LAUNCHER_BUTTON_SOURCES}
        ${GEA_S31_STORAGE_SOURCES}
        ${GEA_S31_CAMERA_SOURCES}
        ${GEA_S31_BOARD_SOURCES}
        ${GEA_S31_CONNECTIVITY_SOURCES}
        # @geastack framework C/C++ sources — single source of truth: @geastack/core/gea_sources.sh
        # (resolved via node_modules, shared with the web build).
        ${GEA_FW_APP_SENSITIVE_SOURCES}
        # esp32-specific host shims (generic host + services come from the manifest):
        "${GEA_EMBEDDED_ROOT}/targets/esp32/services/app_runner.cpp"
        "${GEA_EMBEDDED_ROOT}/targets/esp32/services/app_state.cpp"
        "${GEA_EMBEDDED_ROOT}/targets/esp32/services/battery_service.cpp"
        "${GEA_EMBEDDED_ROOT}/targets/esp32/services/buttons.cpp"
        "${GEA_EMBEDDED_ROOT}/targets/esp32/services/device_control.cpp"
        "${GEA_EMBEDDED_ROOT}/targets/esp32/services/frame_scheduler.cpp"
        "${GEA_EMBEDDED_ROOT}/targets/esp32/services/memory.cpp"
        ${GEA_S31_OTA_SOURCES}
        "${GEA_EMBEDDED_ROOT}/targets/esp32/services/storage_service.cpp"
        "${GEA_EMBEDDED_ROOT}/targets/esp32/services/heap.cpp"
        ${APP_GENERATED_SOURCES}
    INCLUDE_DIRS
        # The composed board's generated board.h, and its own headers.
        ${GEA_CUSTOM_TARGET_INCLUDE_DIR}
        ${GEA_S31_BOARD_INCLUDE_DIRS}
        "include"
        "${GEA_EMBEDDED_ROOT}/targets/esp32"
        ${GEA_FW_INCLUDE_DIRS}
        ${GEA_EMBEDDED_APP_NATIVE_INCLUDE_DIRS}
        "${GEA_CHIPS}"
        ${GENERATED_APP_DIR}
        ${CMAKE_BINARY_DIR}
    REQUIRES
        gea_framework
        esp_system
        esp_timer
        freertos
        lwip
        ${GEA_S31_NETWORK_REQUIRES}
        ${GEA_EMBEDDED_HTTPS_REQUIRES}
        app_update
        # esp32/services/ota.cpp reads the flash through esp_flash.h.
        spi_flash
        esp_mm
        esp_netif
        esp_event
        esp_wifi
        nvs_flash
        esp_lcd
        driver
        esp_driver_i2c
        esp_driver_usb_serial_jtag
        esp_driver_i2s
        esp_driver_ledc
        esp_driver_sdmmc
        sdmmc
        fatfs
        # services/storage_service.cpp mounts a `storage` SPIFFS partition at
        # /storage when the partition table has one.
        spiffs
        ${GEA_S31_BOARD_REQUIRES}
    LDFRAGMENTS
)

set(GEA_EMBEDDED_HEAP_DIAGNOSTICS_LOG_VALUE 0)
if(DEFINED ENV{GEA_EMBEDDED_HEAP_DIAGNOSTICS_LOG})
    set(GEA_EMBEDDED_HEAP_DIAGNOSTICS_LOG_VALUE "$ENV{GEA_EMBEDDED_HEAP_DIAGNOSTICS_LOG}")
endif()

target_compile_definitions(${COMPONENT_LIB} PRIVATE
    ${GEA_S31_BOARD_DEFINITIONS}
    GEA_STORAGE_SPIFFS=1
    GEA_EMBEDDED_BOARD_ID="${GEA_EMBEDDED_CPP_BOARD}"
    GEA_CPP_ENABLE_REGEX=0
    GEA_CPP_USE_TO_CHARS_DOUBLE=0
    GEA_EMBEDDED_HEAP_DIAGNOSTICS_LOG=${GEA_EMBEDDED_HEAP_DIAGNOSTICS_LOG_VALUE}
    GEA_EMBEDDED_CSS_DEVICE_PIXEL_RATIO=${GEA_EMBEDDED_CSS_DEVICE_PIXEL_RATIO}
    GEA_EMBEDDED_HAS_GENERATED_FONTS=1
    ${GEA_S31_BASE_DEFINITIONS}
    ${GEA_EMBEDDED_BLE_COMPILE_DEFINITIONS}
    ${GEA_EMBEDDED_HTTPS_COMPILE_DEFINITIONS}
)

# The app reaches these drivers through weak references, which take nothing out
# of an archive: name one symbol of each so its object is linked.
if(GEA_EMBEDDED_CAPABILITY_IEEE802154)
    target_link_options(${COMPONENT_LIB} INTERFACE "-Wl,-u,gea_ieee802154_open")
endif()
if(GEA_EMBEDDED_CAPABILITY_BLUETOOTH_SPEAKER)
    target_link_options(${COMPONENT_LIB} INTERFACE "-Wl,-u,gea_bluetooth_speaker_start")
endif()
if(GEA_EMBEDDED_CAPABILITY_USB_DRIVE)
    # usb_drive.cpp also keeps the USB transceiver awake after IDF sets it up,
    # and writes to the card itself.
    target_link_options(${COMPONENT_LIB} INTERFACE "-Wl,-u,gea_usb_drive_start" "-Wl,--wrap=_usb_utmi_hal_init"
        "-Wl,--wrap=tud_msc_write10_cb" "-Wl,--wrap=tud_msc_read10_cb")
endif()

include("${GEA_EMBEDDED_ROOT}/targets/esp32/gea_board_buttons.cmake")
gea_board_buttons(${COMPONENT_LIB})

# Production lockdown: gated by CONFIG_GEA_EMBEDDED_PRODUCTION_LOCKDOWN (sdkconfig.defaults).
# When enabled, adds defines that compile out perf/heap logs and disable diagnostics server.
if(CONFIG_GEA_EMBEDDED_PRODUCTION_LOCKDOWN)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE
        GEA_EMBEDDED_FRAME_SCHEDULER_PERF_LOG=0
        GEA_EMBEDDED_HEAP_DIAGNOSTICS_LOG=0
        GEA_FRAME_PERF_LOG=0
        GEA_EMBEDDED_DIAGNOSTICS_DISABLED=1
    )
endif()

target_compile_options(${COMPONENT_LIB} PRIVATE
    ${GEA_XTENSA_LITERALS}  # -mtext-section-literals on xtensa, empty on riscv (see gea_framework.cmake)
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
set(_GEATSC_DEPFILE "${GENERATED_APP_DIR}/geatsc_build.d")
gea_geatsc_depfile_command(_GEATSC_DEPFILE_COMMAND "${_GEATSC_BUILD_STAMP}" "${_GEATSC_DEPFILE}")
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
    ${_GEATSC_DEPFILE_COMMAND}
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
        # Only files geatsc writes. A byproduct it no longer writes (entry.cpp,
        # runtime.cpp and runtime_pch.h belonged to the previous compiler) is
        # always "missing" to ninja, which reran geatsc on every build.
        "${GENERATED_APP_DIR}/generated_support.hpp"
        ${GENERATED_CONFIG_H}
        ${GENERATED_FONT_CPP}
        ${GENERATED_FONT_H}
        ${GENERATED_ASSETS_CPP}
        "${GENERATED_APP_DIR}/gea-vite-bundle.js"
    DEPFILE "${_GEATSC_DEPFILE}"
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
add_dependencies(geatsc_active_archive geatsc_build)

gea_framework_inherit_build_settings()

if(COMMAND gea_board_extension_finish)
    gea_board_extension_finish(${COMPONENT_LIB})
endif()
