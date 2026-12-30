set(GEA_BOARD_COMPONENT_DIR "${CMAKE_CURRENT_LIST_DIR}")
set(GEA_EMBEDDED_CPP_BOARD "esp32-s3-touch-amoled-1.32")
set(GEA_EMBEDDED_CSS_DEVICE_PIXEL_RATIO "1.5" CACHE STRING "Logical CSS pixel scale")
set(GEA_EMBEDDED_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../../../..")
cmake_path(ABSOLUTE_PATH GEA_EMBEDDED_ROOT NORMALIZE)
set(shared "${GEA_EMBEDDED_ROOT}/targets/esp32")
include("${shared}/gea_framework.cmake")

set(GEA_BOARD_DISPLAY_WIDTH 466)
set(GEA_BOARD_DISPLAY_HEIGHT 466)
set(GEA_BOARD_QSPI_PCLK_HZ 40000000)
set(GEA_BOARD_FRAMEBUFFER_STREAM_FLUSH 1)
set(GEA_BOARD_PARTIAL_PAD_X 0)
set(GEA_BOARD_PARTIAL_PAD_Y 0)
set(GEA_BOARD_FRAME_SCHEDULER_DROP_CATCHUP_FRAMES 0)
set(GEA_BOARD_STREAM_PACE_CHUNKS 4)
set(GEA_BOARD_EXTRA_REQUIRES esp_adc esp_codec_dev esp_psram bootloader_support)
set(GEA_BOARD_EXTRA_COMPILE_DEFINITIONS
    GEA_BOARD_EARLY_INIT=initAmoled132
    GEA_BOARD_HAS_SPEAKER=1
    GEA_EMBEDDED_DISPLAY_ROUND=1
    GEA_EMBEDDED_CO5300_WAVESHARE_132_INIT=1
    GEA_EMBEDDED_CO5300_PANEL_X_GAP=6
    GEA_EMBEDDED_RUNTIME_TASK_STACK_BYTES=32768
    GEA_EMBEDDED_RUNTIME_TASK_STACK_EXTERNAL=1)
set(GEA_BOARD_PLATFORM_SOURCES
    "${CMAKE_CURRENT_LIST_DIR}/board.cpp"
    "${shared}/board/app_main.cpp"
    "${shared}/board/i2c.cpp"
    "${shared}/board/launcher_button.cpp"
    "${shared}/imu_absent.cpp"
    "${shared}/display.cpp"
    "${GEA_CHIPS}/displays/co5300/co5300.cpp"
    "${shared}/chip_bindings/displays/co5300.cpp"
    "${shared}/chip_bindings/touch/cst820.cpp"
    "${shared}/chip_bindings/power/s3_adc.cpp"
    "${shared}/chip_bindings/audio/es8311.cpp")
include("${shared}/board/board_component.cmake")
