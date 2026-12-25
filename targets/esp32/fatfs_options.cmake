# FatFs options an app sets in its package.json. gea_framework defers this call
# until the fatfs component exists.
#
# exFAT: gea.targets.esp32.fatfs.exfat, or GEA_EMBEDDED_FATFS_EXFAT=1 in
# gea.defines. SD cards larger than 32 GB come formatted exFAT. FF_FS_EXFAT also
# changes FatFs's types (FATFS, FIL, FSIZE_t), and only the fatfs component is
# compiled with it, so other code has to use files through ESP-IDF's VFS.
function(gea_apply_fatfs_options)
    if(NOT ";${GEA_EMBEDDED_APP_DEFINES};" MATCHES ";GEA_EMBEDDED_FATFS_EXFAT=1;")
        return()
    endif()
    if(NOT TARGET idf::fatfs)
        message(WARNING "gea: the app asks for exFAT but this build has no fatfs component")
        return()
    endif()
    idf_component_get_property(_gea_fatfs_lib fatfs COMPONENT_LIB)
    # Written as one token because CMake removes repeated options, and a second
    # "-include" would be one.
    target_compile_options(${_gea_fatfs_lib} PRIVATE "-include${CMAKE_CURRENT_FUNCTION_LIST_DIR}/fatfs_exfat.h")
    message(STATUS "Gea FatFs: exFAT enabled")
endfunction()
