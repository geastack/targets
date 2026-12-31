#pragma once
#if defined(GEA_BOARD_HAS_SPEAKER) && GEA_BOARD_HAS_SPEAKER && __has_include("audio.h")
#define GEA_EMBEDDED_PCM_OUTPUT 1
#else
#define GEA_EMBEDDED_PCM_OUTPUT 0
#endif
