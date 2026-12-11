set(GEA_BOARD_COMPONENT_DIR "${CMAKE_CURRENT_LIST_DIR}")
set(GEA_BOARD_TARGET_DIR "${CMAKE_CURRENT_LIST_DIR}/..")
set(GEA_EMBEDDED_CPP_BOARD "esp32-s31-espressif-mosaico")
set(GEA_EMBEDDED_CSS_DEVICE_PIXEL_RATIO "1.5" CACHE STRING "Logical CSS px to physical pixel scale for this board")

# The shared base resolves the npm packages (and with them GEA_CHIPS) only
# after this file has run, so resolve them here too: the source list below
# names chip drivers by that path and would otherwise expand to `/displays/...`.
set(GEA_EMBEDDED_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../../../..")
cmake_path(ABSOLUTE_PATH GEA_EMBEDDED_ROOT NORMALIZE)
include("${GEA_EMBEDDED_ROOT}/targets/esp32/gea_framework.cmake")

# 480x480 square CO5300 AMOLED, no column gap.
set(GEA_BOARD_DISPLAY_WIDTH 480)
set(GEA_BOARD_DISPLAY_HEIGHT 480)

# The board's own BSP drives the panel at 40 MHz. The panel latches at 80 MHz,
# as on the 1.75 and 2.06 CO5300 boards: bouncing-balls went from 36.5 to
# 61.6 fps, the full-width flush from 23 ms to 11.8 ms per frame.
set(GEA_BOARD_QSPI_PCLK_HZ 80000000)
# Espressif's BSP uploads to this panel straight from PSRAM
# (psram_dma_direct): the internal-RAM staging slots shrink to 8 rows once
# Wi-Fi and Bluetooth are up, and copying a full frame through them cost the
# frame as much as drawing it.
set(GEA_BOARD_DIRECT_PSRAM_FLUSH 1)
set(GEA_BOARD_PARTIAL_PAD_X 0)
set(GEA_BOARD_PARTIAL_PAD_Y 0)

# No AXP2101, no ESP-Mosaico BSP: the VCC_3V3 rail and the USB console are
# board_power.cpp's, and it gives display init its prepareDisplayPanel().
set(GEA_BOARD_EXTRA_REQUIRES
    esp_codec_dev
    # display.cpp: the PPA scales full-frame images (ppa_scaled_blit.h).
    esp_driver_ppa
    esp_driver_ledc
    espressif__bmm150
    espressif__esp_tinyusb
    # nand_mount.cpp: FAT on the SPI NAND.
    esp_driver_spi
    fatfs
    espressif__spi_nand_flash
    espressif__spi_nand_flash_fatfs
    # battery.cpp: the BQ27220 fuel gauge.
    espressif__bq27220
    espressif__i2c_bus
)

set(GEA_BOARD_EXTRA_COMPILE_DEFINITIONS
    GEA_BOARD_PREPARE_DISPLAY_PANEL=1
    GEA_BOARD_USB_CONSOLE=1
    # `gea flash` installs apps through the running app (usbAppUpdate).
    GEA_DEVICE_CONTROL_USB_OTA=1
    GEA_EMBEDDED_CO5300_MOSAICO_INIT=1
    GEA_EMBEDDED_CO5300_PANEL_X_GAP=0
    GEA_EMBEDDED_CO5300_PANEL_Y_GAP=0
    # The panel's corners are rounded; what draws near the edges (Home's status
    # bar) keeps clear of a 77px radius.
    GEA_EMBEDDED_DISPLAY_CORNER_RADIUS=77
    GEA_BOARD_BMI270_I2C_ADDRESS=0x69
    GEA_BOARD_ES8311_I2C_ADDRESS=0x19
    # The side "AI" button; GPIO0 is the expansion I2C bus on this board.
    GEA_BOARD_LAUNCHER_BUTTON_GPIO=7
    GEA_BOARD_TOUCH_CST9220=1
    # The BSP's onboard bus port; battery.cpp wraps this bus for the BQ27220
    # driver, and the camera BSP takes the other controller for expansion I2C.
    GEA_BOARD_PRIMARY_I2C_PORT=0
)

# Canvas rotation changes its native storage layout, so it must be enabled
# consistently by the app for both the framework and board compilation.
if(";${GEA_EMBEDDED_APP_DEFINES};$ENV{GEA_EMBEDDED_APP_DEFINES};" MATCHES ";GEA_EMBEDDED_DISPLAY_ROTATE_LANDSCAPE=1;")
    list(APPEND GEA_BOARD_EXTRA_COMPILE_DEFINITIONS
        GEA_EMBEDDED_DISPLAY_SOFTWARE_LANDSCAPE_PRIMARY=1
        GEA_EMBEDDED_DISPLAY_RUNTIME_SOFTWARE_ORIENTATION=1)
endif()

set(GEA_BOARD_PLATFORM_SOURCES
    "${CMAKE_CURRENT_LIST_DIR}/../../../../esp32/board/app_main.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/../../../../esp32/board/i2c.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/../../../../esp32/board/launcher_button.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/../../../../esp32/chip_bindings/touch/cst9217_touchscreen.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/board_power.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/peer_uart.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/nand_mount.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/camera.cpp"
    "${GEA_CHIPS}/displays/co5300/co5300.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/../../../../esp32/display.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/../../../../esp32/chip_bindings/displays/co5300.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/../../../../esp32/chip_bindings/touch/cst9217.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/../../../../esp32/chip_bindings/audio/es8311.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/../../../../esp32/chip_bindings/imu/bmi270.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/../../../../esp32/chip_bindings/magnetometer/bmm150.cpp"
    # The BQ27220 fuel gauge, through Espressif's driver as the BSP does.
    "${CMAKE_CURRENT_LIST_DIR}/battery.cpp"
)

# The CLI exposes the analyzed camera binding to both CMake passes and the
# component manager. Other Mosaico apps keep the camera backend absent.
if(GEA_EMBEDDED_CAPABILITY_CAMERA OR "${GEA_EMBEDDED_CAPABILITY_CAMERA}" STREQUAL "1")
    list(APPEND GEA_BOARD_EXTRA_REQUIRES mosaico_module_camera esp_driver_jpeg)
    list(APPEND GEA_BOARD_EXTRA_COMPILE_DEFINITIONS GEA_MOSAICO_CAMERA_ENABLED=1)
else()
    list(APPEND GEA_BOARD_EXTRA_COMPILE_DEFINITIONS GEA_MOSAICO_CAMERA_ENABLED=0)
endif()

set(GEA_BOARD_FRAMEBUFFER_STREAM_FLUSH 1)
set(GEA_BOARD_FRAME_SCHEDULER_DROP_CATCHUP_FRAMES 0)
set(GEA_BOARD_STREAM_PACE_CHUNKS 4)
include("${CMAKE_CURRENT_LIST_DIR}/../../../../esp32/board/board_component.cmake")

# IDF 6.2 brings GCC 16 + picolibc: picolibc declares fflush() nonnull, so the
# runtime's fflush(nullptr) trips -Werror=nonnull, and GCC 16 flags generated
# std::move()s as redundant. Warnings, not errors, until the compiler runtime
# and emitter are fixed for this toolchain.
if(NOT CMAKE_BUILD_EARLY_EXPANSION)
    # Match the official Mosaico classifier's compensated int16 readings,
    # preserving overflow sentinels. PUBLIC keeps the ABI identical in the
    # driver, board binding and native application consumers.
    idf_component_get_property(_mosaico_bmm150_lib espressif__bmm150 COMPONENT_LIB)
    target_compile_options(${_mosaico_bmm150_lib} PUBLIC -UBMM150_USE_FLOATING_POINT)
    target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl,-u,gea_magnetometer_open")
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
endif()
