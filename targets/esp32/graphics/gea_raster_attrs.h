#pragma once
#if defined(ESP_PLATFORM)
#include "esp_attr.h"
#define GEA_THREE_RASTER_HOT_SKIN IRAM_ATTR
#if GEA_THREE_SKINNED_IRAM
#define GEA_THREE_RASTER_HOT
#else
#define GEA_THREE_RASTER_HOT IRAM_ATTR
#endif
#endif
