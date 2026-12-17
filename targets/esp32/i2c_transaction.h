#pragma once
#include "driver/i2c_master.h"
#ifdef __cplusplus
extern "C" {
#endif

int gea_i2c_port(i2c_master_bus_handle_t bus);

// The caller serializes access and must release every successful acquire.
bool gea_i2c_acquire(i2c_master_dev_handle_t dev);
bool gea_i2c_segment(i2c_master_dev_handle_t dev, const uint8_t *tx, size_t n,
                     uint8_t *rx, size_t m, bool stop, int operation);
void gea_i2c_release(i2c_master_dev_handle_t dev, bool aborting);

#ifdef __cplusplus
}
#endif
