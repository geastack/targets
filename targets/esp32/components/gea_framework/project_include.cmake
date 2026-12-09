# Windows hosts: picolibc's specs reach its libstdc++ multilib headers through
# `<gcc>/bin/../<triple>/../picolibc/include/../<triple>/include/c++/...`.
# GCC opens that spelling unnormalised, and under a typical user profile the
# deepest header (bits/error_constants.h, pulled in by <cmath> on GCC 16)
# crosses Windows' 260-character MAX_PATH, so the include fails as "No such
# file". --picolibc-prefix makes the specs start from the toolchain root
# instead, which drops the bin/../<triple>/.. detour. Linking reads the same
# specs, and COMPILE_OPTIONS also reach the link line through CMAKE_CXX_FLAGS.
#
# Only for GCC 16 (ESP-IDF 6.2), whose <cmath> reaches that header. GCC 15
# (ESP-IDF 6.0) does not need it, and there the option is rejected outright
# ("unrecognized command-line option") by every compile that is not given
# picolibc's specs, as esp_wifi_remote's are not on the P4.
if(CMAKE_HOST_WIN32 AND NOT IDF_CUSTOM_TOOLCHAIN AND CONFIG_IDF_TOOLCHAIN_GCC AND CONFIG_LIBC_PICOLIBC)
    get_filename_component(_gea_toolchain_bin "${CMAKE_C_COMPILER}" DIRECTORY)
    get_filename_component(_gea_toolchain_root "${_gea_toolchain_bin}/.." ABSOLUTE)
    execute_process(COMMAND "${CMAKE_C_COMPILER}" -dumpversion
        OUTPUT_VARIABLE _gea_toolchain_version OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
    if(_gea_toolchain_version VERSION_GREATER_EQUAL 16 AND EXISTS "${_gea_toolchain_root}/picolibc/include")
        idf_toolchain_add_flags(COMPILE_OPTIONS "--picolibc-prefix=${_gea_toolchain_root}")
    endif()
endif()

# std::shared_ptr's lock policy. Espressif builds libstdc++ without
# _GLIBCXX_HAVE_ATOMIC_LOCK_POLICY, even for cores with atomics, so every
# control block is _S_mutex: its constructor calls pthread_mutex_init, which
# on ESP-IDF creates a FreeRTOS mutex -- 84 bytes of internal RAM for each
# shared_ptr, never touched except by weak_ptr::lock. Every UI node token,
# event listener and worker port paid it (a Settings screen: ~60 of them).
# The atomic policy keeps the count in the control block and takes no mutex
# (cores without atomic instructions get ESP-IDF's __atomic_* routines).
# It must hold for all C++ in the image and in every program loaded into it:
# the policy changes the control block's layout without changing
# std::shared_ptr's mangled name. libstdc++'s own prebuilt objects keep the
# mutex policy as a distinct template argument; the two that use it
# (thread.o's pre-GCC 8 _M_start_thread, future.o's
# set_value_at_thread_exit) take no shared_ptr from compiled code.
idf_build_set_property(CXX_COMPILE_OPTIONS "-D_GLIBCXX_HAVE_ATOMIC_LOCK_POLICY=1" APPEND)
