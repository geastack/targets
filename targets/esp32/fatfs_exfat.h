/* IDF's own ffconf.h with exFAT switched on, which IDF has no Kconfig option
 * for. fatfs_options.cmake force-includes this header into the fatfs component,
 * and ffconf.h's include guard then keeps ff.h from reading ffconf.h again. */
#pragma once

#if __has_include("ffconf.h")
#include "ffconf.h"

#if !FF_USE_LFN
#error "exFAT needs long file names: set CONFIG_FATFS_LFN_HEAP or CONFIG_FATFS_LFN_STACK (the gea CLI sets HEAP when the app chose neither)"
#endif

#undef FF_FS_EXFAT
#define FF_FS_EXFAT 1

/* IDF defines FF_USE_LABEL as CONFIG_FATFS_USE_LABEL, which is undefined when
 * the option is off. ff.c's exFAT code uses FF_USE_LABEL in a C expression,
 * where it has to be a number. */
#undef FF_USE_LABEL
#ifdef CONFIG_FATFS_USE_LABEL
#define FF_USE_LABEL 1
#else
#define FF_USE_LABEL 0
#endif
#endif
