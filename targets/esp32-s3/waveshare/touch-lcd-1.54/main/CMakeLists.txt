set(GEA_EMBEDDED_TARGET_MAIN_DIR "${CMAKE_CURRENT_LIST_DIR}")
set(GEA_EMBEDDED_TARGET_CPP_BOARD "esp32-s3-touch-lcd-1.54")
set(GEA_EMBEDDED_TARGET_DISPLAY_WIDTH 240)
set(GEA_EMBEDDED_TARGET_DISPLAY_HEIGHT 240)
set(GEA_EMBEDDED_TARGET_CSS_DEVICE_PIXEL_RATIO "1.5")
set(GEA_EMBEDDED_TARGET_DISPLAY_MONOCHROME 0)
set(GEA_EMBEDDED_TARGET_PIXEL_PANEL_ENDIAN 1)
set(GEA_EMBEDDED_TARGET_IMU_SOURCE "${CMAKE_CURRENT_LIST_DIR}/../../../../esp32/chip_bindings/imu/qmi8658.cpp")
set(GEA_EMBEDDED_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../../../..")
cmake_path(ABSOLUTE_PATH GEA_EMBEDDED_ROOT NORMALIZE)
include("${CMAKE_CURRENT_LIST_DIR}/../../../../esp32/gea_framework.cmake")
set(GEA_EMBEDDED_TARGET_EXTRA_SOURCES
    "${GEA_CHIPS}/imu/qmi8658/qmi8658.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/../../../../esp32/chip_bindings/touch/cst9217.cpp")
set(GEA_EMBEDDED_TARGET_EXTRA_REQUIRES
    bootloader_support esp_driver_ledc esp_adc spi_flash esp_psram esp_lcd_touch_cst816s)
set(GEA_EMBEDDED_TARGET_COMPILE_DEFINITIONS
    GEA_BOARD_TOUCH_CST816=1
    GEA_ST7789_LOG_TAG="lcd154_display"
    GEA_ST7789_PCLK_HZ=40000000 GEA_ST7789_SPI_MODE=3
    GEA_ST7789_GAP_X=0 GEA_ST7789_GAP_Y=0
    GEA_ST7789_MIRROR_GAP_X=0 GEA_ST7789_MIRROR_GAP_Y=80
    GEA_ST7789_M5PM1_POWER=0)
set(GEA_EMBEDDED_TARGET_DISPLAY_SOURCE "${CMAKE_CURRENT_LIST_DIR}/../../../../esp32/chip_bindings/displays/st7789_spi_lcd.cpp")
set(GEA_EMBEDDED_TARGET_I2C_SOURCE "${CMAKE_CURRENT_LIST_DIR}/../../../../esp32/board/i2c.cpp")
set(GEA_EMBEDDED_TARGET_LAUNCHER_BUTTON_SOURCE "${CMAKE_CURRENT_LIST_DIR}/../../../../esp32/board/launcher_button.cpp")
set(GEA_EMBEDDED_TARGET_SDCARD_SOURCE "${CMAKE_CURRENT_LIST_DIR}/../../../../esp32/sdcard_sdmmc_1bit.cpp")
set(GEA_EMBEDDED_TARGET_TOUCH_SOURCE "${CMAKE_CURRENT_LIST_DIR}/../../../../esp32/chip_bindings/touch/cst9217_touchscreen.cpp")
include("${CMAKE_CURRENT_LIST_DIR}/../../../../esp32/gea_spi_panel_component.cmake")
if(NOT CMAKE_SCRIPT_MODE_FILE)
    target_link_libraries(${COMPONENT_LIB} INTERFACE "-u bootloader_random_enable" "-u bootloader_random_disable")
endif()
