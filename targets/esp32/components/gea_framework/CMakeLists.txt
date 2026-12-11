set(GEA_EMBEDDED_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../../..")
cmake_path(ABSOLUTE_PATH GEA_EMBEDDED_ROOT NORMALIZE)

include("${GEA_EMBEDDED_ROOT}/targets/esp32/gea_framework.cmake")

# None of the framework's own stable sources include an HTTP or OTA header:
# host/http.cpp, fetch.cpp, websocket.cpp and app_manager.cpp are app-sensitive
# and compile into `main`. These entries are here only so REQUIRES' transitivity
# reaches them without every board target repeating the list -- which means they
# must follow the app's network capability too, or an app that asks for no
# network still drags the HTTP server and the OTA writer into its image. The
# capability comes from the gea CLI (env, then the -D cache entry); a direct
# `idf.py` build leaves it unset and keeps the components, since the board is
# then the only thing that knows what the app needs.
set(GEA_EMBEDDED_FRAMEWORK_NETWORK_REQUIRES app_update esp_http_server esp-tls)
set(GEA_EMBEDDED_FRAMEWORK_RTC_REQUIRES gea_vpx gea_vp8_peer esp_libsrtp)
if(DEFINED GEA_EMBEDDED_CAPABILITY_NETWORK
        AND "${GEA_EMBEDDED_CAPABILITY_NETWORK}" STREQUAL "0")
    set(GEA_EMBEDDED_FRAMEWORK_NETWORK_REQUIRES "")
elseif(DEFINED CACHE{GEA_EMBEDDED_CAPABILITY_NETWORK}
        AND "$CACHE{GEA_EMBEDDED_CAPABILITY_NETWORK}" STREQUAL "0")
    set(GEA_EMBEDDED_FRAMEWORK_NETWORK_REQUIRES "")
endif()

# HTTP/Wi-Fi alone does not require a WebRTC transport or its codecs. The gea
# CLI passes whether the app constructs an RTCPeerConnection; a direct
# `idf.py` build, which has no analysis, keeps RTC.
set(_GEA_FRAMEWORK_RTC_ENABLED 1)
if(DEFINED GEA_EMBEDDED_CAPABILITY_RTC
        AND NOT "${GEA_EMBEDDED_CAPABILITY_RTC}" STREQUAL "")
    set(_GEA_FRAMEWORK_RTC_ENABLED "${GEA_EMBEDDED_CAPABILITY_RTC}")
elseif(DEFINED CACHE{GEA_EMBEDDED_CAPABILITY_RTC})
    set(_GEA_FRAMEWORK_RTC_ENABLED "$CACHE{GEA_EMBEDDED_CAPABILITY_RTC}")
endif()
if(NOT GEA_EMBEDDED_FRAMEWORK_NETWORK_REQUIRES OR NOT _GEA_FRAMEWORK_RTC_ENABLED)
    set(GEA_EMBEDDED_FRAMEWORK_RTC_REQUIRES "")
endif()

# The .geapp loader syncs the caches over the program images it writes.
if(GEA_EMBEDDED_GEAPP_HOST_BUILD)
    # esp_http_client: Home fetches the revocation list (geapp_http.cpp).
    list(APPEND GEA_EMBEDDED_APP_COMPONENT_REQUIRES esp_mm esp_http_client)
endif()

if(GEA_APP_CAPABILITY_DEPENDENCIES)
    list(APPEND GEA_EMBEDDED_APP_COMPONENT_REQUIRES gea_app_dependencies)
endif()

# engine/canvas_hw.h hands large fills, blends and image scales to the PPA, and
# engine/image_store.cpp decodes JPEGs on the JPEG codec, on the chips that have
# them; both compile out on the rest. esp_mm: canvas_hw.h syncs the cache over
# the PPA's windows itself (esp_cache.h), and the PPA driver keeps esp_mm private.
set(GEA_EMBEDDED_FRAMEWORK_2D_REQUIRES "")
if(IDF_TARGET STREQUAL "esp32p4" OR IDF_TARGET STREQUAL "esp32s31")
    set(GEA_EMBEDDED_FRAMEWORK_2D_REQUIRES esp_driver_ppa esp_driver_jpeg esp_mm)
endif()

idf_component_register(
    SRCS
        ${GEA_FW_CXX_SOURCES}
        ${GEA_FW_C_SOURCES}
    INCLUDE_DIRS
        ${GEA_FW_INCLUDE_DIRS}
    LDFRAGMENTS
        ${GEA_EMBEDDED_APP_LDFRAGMENT_FILES}
    REQUIRES
        esp_system
        espressif__cjson
        esp_timer
        freertos
        ${GEA_EMBEDDED_FRAMEWORK_NETWORK_REQUIRES}
        ${GEA_EMBEDDED_FRAMEWORK_RTC_REQUIRES}
        esp_partition
        esp_app_format
        nvs_flash
        # targets/esp32/gpio.cpp: plain pins through esp_driver_gpio, and WS2812
        # bit timing clocked by an RMT TX channel rather than by the managed
        # `led_strip` component, which would land in the dependency lock of
        # every board that builds this file.
        esp_driver_gpio
        esp_driver_rmt
        esp_driver_uart
        ${GEA_EMBEDDED_FRAMEWORK_2D_REQUIRES}
        # gea.targets.esp32.componentRequires: the components an app's own native
        # sources need headers or PUBLIC definitions from. REQUIRES is transitive,
        # so listing them here reaches the app sources compiled into `main` without
        # every board target having to know about them.
        ${GEA_EMBEDDED_APP_COMPONENT_REQUIRES}
)

# gpio.cpp has no caller inside the framework or `main` — only the app's own
# geatsc archive, which the linker reaches after every ESP-IDF component
# archive. Naming its anchor undefined from the start makes the linker take the
# object while esp_driver_rmt (and the gdma/soc archives behind it) are still
# ahead of the cursor; without it every rmt_* call is undefined at link. The
# flag travels through the link INTERFACE because this component is a static
# archive, so a PRIVATE option would stop at the archive.
target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl$<COMMA>-u$<COMMA>gea_gpio_link_bindings")
target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl$<COMMA>-u$<COMMA>gea_uart_link_bindings")
if(GEA_EMBEDDED_APP)
    target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl$<COMMA>-u$<COMMA>gea_mjpeg_link_bindings")
endif()

# The WebRTC host sources (host/rtc_esp.cpp, rtc.cpp, the Opus benchmark)
# compile out when the app's analysis found no RTCPeerConnection, matching the
# components dropped from REQUIRES above. PUBLIC so `main` sees it too.
if(NOT GEA_EMBEDDED_FRAMEWORK_RTC_REQUIRES)
    target_compile_definitions(${COMPONENT_LIB} PUBLIC GEA_EMBEDDED_RTC_UNUSED=1)
endif()

gea_apply_app_native_build()

include("${GEA_EMBEDDED_ROOT}/targets/esp32/streaming_dependency_patches.cmake")
cmake_language(DEFER DIRECTORY "${CMAKE_SOURCE_DIR}" CALL gea_patch_streaming_dependencies)
