#pragma once

// Keep the SDK's FatFs revision, types and configuration. ff.h normally
// includes ffconf.h inside its extern "C" block, including the allocator API.
#ifdef __cplusplus
extern "C" {
#endif
#include "ffconf.h"
#ifdef __cplusplus
}
#endif

// IDF exposes no exFAT switch. The library and its callers need the same
// FIL and FATFS layout. Some exFAT code also tests FF_USE_LABEL in C.
#undef FF_FS_EXFAT
#define FF_FS_EXFAT 1
#ifndef CONFIG_FATFS_USE_LABEL
#undef FF_USE_LABEL
#define FF_USE_LABEL 0
#endif
#ifndef CONFIG_FATFS_USE_FASTSEEK
#undef FF_USE_FASTSEEK
#define FF_USE_FASTSEEK 0
#endif
