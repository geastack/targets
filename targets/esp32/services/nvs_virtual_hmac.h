#pragma once

#include "sdkconfig.h"

// Lets a build with virtual eFuses encrypt NVS with the HMAC scheme. Call before
// nvs_flash_init().
#if CONFIG_NVS_ENCRYPTION && CONFIG_NVS_SEC_KEY_PROTECT_USING_HMAC && CONFIG_EFUSE_VIRTUAL
bool gea_nvs_register_virtual_hmac_scheme();
#endif
