# The upstream camera BSP is for IDF 6.2 and applies its DVP patch to IDF_PATH.
# Adapt the pinned sources in the app build instead. The SDK and registry cache
# must remain unchanged, including when a camera-free app builds afterwards.
set(bsp_rev a4bfb426afcf2911c01fdd9b6d6f024019f00f8f)
set(bsp_archive "${CMAKE_BINARY_DIR}/esp-mosaico-bsp-${bsp_rev}.tar.gz")
file(DOWNLOAD "https://codeload.github.com/esp-mosaico/esp-mosaico-bsp/tar.gz/${bsp_rev}"
    "${bsp_archive}" EXPECTED_HASH SHA256=8da32b3134ad9564042c0f193c0f8a6d49916519c2661a5031f79f25e3fb73b6)
set(bsp_root "${CMAKE_BINARY_DIR}/esp-mosaico-bsp-${bsp_rev}")
set(bsp_dir "${bsp_root}/components")
set(camera_dir "${bsp_dir}/mosaico_module_camera")
file(ARCHIVE_EXTRACT INPUT "${bsp_archive}" DESTINATION "${CMAKE_BINARY_DIR}"
    PATTERNS "*/components/esp-mosaico-bsp/*" "*/components/mosaico_boot_splash/*"
             "*/components/mosaico_module_mgr/*" "*/components/mosaico_module_camera/*")
foreach(component esp-mosaico-bsp mosaico_boot_splash mosaico_module_camera)
    set(manifest "${bsp_dir}/${component}/idf_component.yml")
    file(READ "${manifest}" contents)
    string(REPLACE "idf: \">=6.2\"" "idf: \">=6.1.1\"" contents "${contents}")
    file(WRITE "${manifest}" "${contents}")
endforeach()
# Retain the component registration, replacing both upstream patch commands.
file(READ "${camera_dir}/CMakeLists.txt" upstream)
string(REGEX MATCH "idf_component_register\\([^)]*\\)" registration "${upstream}")
if(NOT registration)
    message(FATAL_ERROR "Missing Mosaico camera registration")
endif()
file(WRITE "${camera_dir}/CMakeLists.txt" "${registration}\n")

find_package(Git REQUIRED)
function(mosaico_apply_patch patch source marker)
    # git apply would otherwise discover an enclosing checkout and skip files.
    execute_process(COMMAND "${CMAKE_COMMAND}" -E env "GIT_CEILING_DIRECTORIES=${CMAKE_BINARY_DIR}"
        "${GIT_EXECUTABLE}" apply --no-index "${patch}"
        WORKING_DIRECTORY "${bsp_root}" COMMAND_ERROR_IS_FATAL ANY)
    file(READ "${source}" patched)
    if(NOT patched MATCHES "${marker}")
        message(FATAL_ERROR "Mosaico camera patch skipped: ${patch}")
    endif()
endfunction()

# The 6.1 driver uses ALIGN_*_BY for the same DMA alignment operations.
set(driver "${bsp_dir}/esp_driver_cam")
file(COPY "$ENV{IDF_PATH}/components/esp_driver_cam" DESTINATION "${bsp_dir}")
file(READ "${camera_dir}/patches/esp-idf-dvp-frame-capture-stability.patch" dvp)
string(REPLACE "ESP_ALIGN_UP" "ALIGN_UP_BY" dvp "${dvp}")
string(REPLACE "ESP_ALIGN_DOWN" "ALIGN_DOWN_BY" dvp "${dvp}")
file(WRITE "${camera_dir}/dvp.patch" "${dvp}")
mosaico_apply_patch("${camera_dir}/dvp.patch"
    "${driver}/dvp/src/esp_cam_ctlr_dvp_gdma.c" "dma->frame_tail")
list(APPEND EXTRA_COMPONENT_DIRS "${driver}" "${camera_dir}" "${bsp_dir}/mosaico_module_mgr"
    "${bsp_dir}/esp-mosaico-bsp" "${bsp_dir}/mosaico_boot_splash")

function(mosaico_patch_sensor)
    idf_component_get_property(sensor espressif__esp_cam_sensor COMPONENT_LIB)
    get_target_property(sources "${sensor}" SOURCES)
    get_target_property(base "${sensor}" SOURCE_DIR)
    set(file "sensors/sc101iot/sc101iot.c")
    set(selected ${sources})
    list(FILTER selected INCLUDE REGEX "(^|/)sensors/sc101iot/sc101iot[.]c$")
    list(LENGTH selected count)
    if(NOT count EQUAL 1)
        message(FATAL_ERROR "Expected one SC101IOT source, found ${count}")
    endif()
    set(output "${bsp_root}/managed_components/espressif__esp_cam_sensor/${file}")
    configure_file("${base}/${file}" "${output}" COPYONLY)
    mosaico_apply_patch("${camera_dir}/patches/esp-cam-sensor-sc101iot-pclk-delay.patch"
        "${output}" "SC101IOT_PCLK_DELAY_STEP")
    list(REMOVE_ITEM sources ${selected})
    set_property(TARGET "${sensor}" PROPERTY SOURCES ${sources} "${output}")
endfunction()
cmake_language(DEFER CALL mosaico_patch_sensor)
