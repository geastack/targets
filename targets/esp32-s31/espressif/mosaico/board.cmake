# Espressif ESP-Mosaico V1.2: the board's own code, built by the ESP32-S31 base
# (../../base/main/CMakeLists.txt includes this file; ../mosaico.json names the
# chips and their pins). No AXP2101 and no ESP-Mosaico BSP: the VCC_3V3 rail and
# the USB console are board_power.cpp's, and it gives display init its
# prepareDisplayPanel().
set(_MOSAICO_DIR "${CMAKE_CURRENT_LIST_DIR}")

# The BQ27220 fuel gauge, through Espressif's driver as the board's BSP does,
# stands where the base put "no battery".
list(FILTER GEA_S31_BOARD_SOURCES EXCLUDE REGEX "/power_absent\\.cpp$")
list(APPEND GEA_S31_BOARD_SOURCES
    "${_MOSAICO_DIR}/board_power.cpp"
    "${_MOSAICO_DIR}/battery.cpp"
    "${_MOSAICO_DIR}/peer_uart.cpp"
    # Two BMM150 magnetometers on the onboard bus.
    "${GEA_EMBEDDED_ROOT}/targets/esp32/chip_bindings/magnetometer/bmm150.cpp"
)
# File storage is the SPI NAND, not a memory card: board_power.cpp installs it.
set(GEA_S31_STORAGE_SOURCES "${_MOSAICO_DIR}/nand_mount.cpp")
# The left-slot camera module, or its absent backend (GEA_MOSAICO_CAMERA_ENABLED).
set(GEA_S31_CAMERA_SOURCES "${_MOSAICO_DIR}/camera.cpp")

list(APPEND GEA_S31_BOARD_REQUIRES
    espressif__bmm150
    # board_power.cpp: the console is a TinyUSB CDC interface.
    espressif__esp_tinyusb
    # nand_mount.cpp: FAT on the SPI NAND.
    espressif__spi_nand_flash
    espressif__spi_nand_flash_fatfs
    # battery.cpp: the BQ27220 fuel gauge.
    espressif__bq27220
    espressif__i2c_bus
)

list(APPEND GEA_S31_BOARD_DEFINITIONS
    GEA_BOARD_PREPARE_DISPLAY_PANEL=1
    GEA_BOARD_USB_CONSOLE=1
    # `gea flash` installs apps through the running app (usbAppUpdate).
    GEA_DEVICE_CONTROL_USB_OTA=1
    # The panel's init sequence, transcribed from the board's BSP.
    GEA_EMBEDDED_CO5300_MOSAICO_INIT=1
    GEA_EMBEDDED_CO5300_PANEL_X_GAP=0
    GEA_EMBEDDED_CO5300_PANEL_Y_GAP=0
    # The BSP's onboard bus port; battery.cpp wraps this bus for the BQ27220
    # driver, and the camera BSP takes the other controller for expansion I2C.
    GEA_BOARD_PRIMARY_I2C_PORT=0
    GEA_BOARD_OWNS_FILE_STORAGE=1
)

# The panel streams whole frames from the PSRAM framebuffer, paced every four
# chunks: the settings this board was measured with.
list(REMOVE_ITEM GEA_S31_BOARD_DEFINITIONS GEA_EMBEDDED_DISPLAY_CO5300_FRAMEBUFFER_STREAM_FLUSH=0)
list(APPEND GEA_S31_BOARD_DEFINITIONS
    GEA_EMBEDDED_DISPLAY_CO5300_FRAMEBUFFER_STREAM_FLUSH=1
    GEA_EMBEDDED_DISPLAY_CO5300_STREAM_PACE_CHUNKS=4
    GEA_EMBEDDED_DISPLAY_NATIVE_WIDTH=480
    GEA_EMBEDDED_DISPLAY_NATIVE_HEIGHT=480
    GEA_EMBEDDED_SH8601_SPI_MANUAL_DMA_ALIGN_FLAG=0
)
# Frame pacing stays the framework's own, as it was when the board's frame rates
# were measured; the base's esp_timer ticker and yield tuning are not applied.
list(REMOVE_ITEM GEA_S31_BASE_DEFINITIONS
    GEA_EMBEDDED_DEFAULT_FRAME_INTERVAL_US=16000
    GEA_EMBEDDED_FRAME_SCHEDULER_USE_ESP_TIMER=1
    GEA_EMBEDDED_FRAME_SCHEDULER_IDLE_YIELD_TICKS=0
    GEA_EMBEDDED_FRAME_SCHEDULER_MAX_CATCHUP_FRAMES_BEFORE_YIELD=60
    GEA_EMBEDDED_DIRTY_REGION_MAX_RECTS=64
    GEA_EMBEDDED_RENDER_PARALLEL_MIN_PIXELS=24576
)
list(APPEND GEA_S31_BASE_DEFINITIONS GEA_EMBEDDED_RENDER_PARALLEL_MIN_PIXELS=24000)

# An app that plays sound renders below the codec workers.
if(GEA_S31_CODEC_AUDIO AND NOT ";${GEA_EMBEDDED_APP_DEFINES};" MATCHES ";GEA_EMBEDDED_RUNTIME_TASK_PRIORITY=")
    list(APPEND GEA_S31_BOARD_DEFINITIONS GEA_EMBEDDED_RUNTIME_TASK_PRIORITY=3)
endif()

# Canvas rotation changes its native storage layout, so it must be enabled
# consistently by the app for both the framework and board compilation.
if(";${GEA_EMBEDDED_APP_DEFINES};$ENV{GEA_EMBEDDED_APP_DEFINES};" MATCHES ";GEA_EMBEDDED_DISPLAY_ROTATE_LANDSCAPE=1;")
    list(APPEND GEA_S31_BOARD_DEFINITIONS
        GEA_EMBEDDED_DISPLAY_SOFTWARE_LANDSCAPE_PRIMARY=1
        GEA_EMBEDDED_DISPLAY_RUNTIME_SOFTWARE_ORIENTATION=1)
endif()

# The CLI exposes the analyzed camera binding to both CMake passes and the
# component manager. Other apps keep the camera backend absent.
if(GEA_EMBEDDED_CAPABILITY_CAMERA OR "${GEA_EMBEDDED_CAPABILITY_CAMERA}" STREQUAL "1")
    list(APPEND GEA_S31_BOARD_REQUIRES mosaico_module_camera esp_driver_jpeg)
    # Home opens the sensor after Wi-Fi and the display. Let the display
    # select shorter DMA strips so DVP and JPEG can allocate descriptors.
    list(APPEND GEA_S31_BOARD_DEFINITIONS
        GEA_MOSAICO_CAMERA_ENABLED=1
        GEA_EMBEDDED_FLUSH_DMA_RESERVE_BYTES=32768)
else()
    list(APPEND GEA_S31_BOARD_DEFINITIONS GEA_MOSAICO_CAMERA_ENABLED=0)
endif()

# binutils' relaxation deletes bytes symbol by symbol, and while any
# `-Wl,--wrap` is active (this board wraps USB and UART calls below) each
# deletion rescans every earlier global of the object: quadratic in an object's
# globals. The generated archive's objects carry up to ~16k globals and 2 MB of
# text, which made the final link take ~27 minutes against 7 seconds without
# relaxation. Not relaxing the generated code costs ~3% of its size.
list(APPEND GEATSC_COMPILE_OPTIONS -Wno-dangling-reference -Wno-dangling-pointer -mno-relax)

function(gea_board_extension_finish COMPONENT_LIB)
    # Match the official Mosaico classifier's compensated int16 readings,
    # preserving overflow sentinels. PUBLIC keeps the ABI identical in the
    # driver, board binding and native application consumers.
    idf_component_get_property(_mosaico_bmm150_lib espressif__bmm150 COMPONENT_LIB)
    target_compile_options(${_mosaico_bmm150_lib} PUBLIC -UBMM150_USE_FLOATING_POINT)
    target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl,-u,gea_magnetometer_open")
    # IDF 6.2 brings GCC 16 + picolibc: picolibc declares fflush() nonnull, so the
    # runtime's fflush(nullptr) trips -Werror=nonnull, and GCC 16 flags generated
    # std::move()s as redundant. Warnings, not errors, on this board's build.
    target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-error=nonnull -Wno-error=redundant-move)
    # Make the optional native side-link capability discoverable through its
    # weak C API without allocating or driving pins until an app opts in.
    target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl,-u,gea_mosaico_peer_uart_open")
    # board_power.cpp keeps a crash's registers and log across the reset (no UART0 here)
    # and makes the USB console wait for the host instead of dropping output.
    # The crash registers come through gea_board_panic_record (the framework
    # owns the esp_panic_handler wrap, targets/esp32/services/panic_hook.cpp).
    target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl,-u,gea_board_panic_record"
                          "-Wl,--wrap=tinyusb_cdcacm_write_queue_char"
                          "-Wl,--wrap=uart_hal_write_txfifo"
                          "-Wl,--wrap=_usb_utmi_hal_init"
                          "-Wl,--wrap=tu_edpt_stream_read"
                          "-Wl,--wrap=tu_fifo_write_n_access_mode")
    # board_power.cpp rewrites an older flash partition table to this one.
    idf_build_get_property(_mosaico_build_dir BUILD_DIR)
    target_add_binary_data(${COMPONENT_LIB} "${_mosaico_build_dir}/partition_table/partition-table.bin" BINARY
                           DEPENDS partition_table_bin)
endfunction()
