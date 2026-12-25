idf_component_register(
    SRCS "gea_speaker_embedding.cpp"
    INCLUDE_DIRS "."
    REQUIRES espressif__esp-dl esp_partition spi_flash esp_timer esp_hw_support freertos
)

# Only the app's own archive calls this component, and the linker reaches that
# after esp-dl and its prebuilt libfbs_model.a. The anchor makes it take
# gea_speaker_embedding.cpp first, while those two are still ahead.
# --wrap replaces dl::module::module_forward_dual_core; see the .cpp.
target_link_libraries(${COMPONENT_LIB} INTERFACE
    "-Wl,-u,gea_speaker_embedding_link_anchor"
    "-Wl,--wrap=_ZN2dl6module24module_forward_dual_coreEPNS0_6ModuleEPvS3_"
)

idf_build_get_property(_gea_se_build_components BUILD_COMPONENTS)
set(_gea_se_espdl_dir "")
if("espressif__esp-dl" IN_LIST _gea_se_build_components)
    idf_component_get_property(_gea_se_espdl_dir espressif__esp-dl COMPONENT_DIR)
elseif("esp-dl" IN_LIST _gea_se_build_components)
    idf_component_get_property(_gea_se_espdl_dir esp-dl COMPONENT_DIR)
endif()
if(_gea_se_espdl_dir)
    include("${_gea_se_espdl_dir}/cmake/compile_register.cmake")
    esp_dl_compile_add_yml("${CMAKE_CURRENT_LIST_DIR}/tdnn_s8.compile_req.yml")
endif()
