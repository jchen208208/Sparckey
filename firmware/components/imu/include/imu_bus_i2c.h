// Connects ST's driver to an LSM6DSOX that sits behind an I2C mux channel.
//
// This is the only sensor code that knows about I2C or the mux. To move to SPI,
// write an imu_bus_spi.c that fills in the same stmdev_ctx_t; imu.c stays as it is.
#pragma once

#include <stdint.h>

#include "driver/i2c_master.h"
#include "esp_err.h"
#include "lsm6dsox_reg.h"
#include "mux.h"

#define IMU_I2C_ADDR_DEFAULT 0x6A
#define IMU_I2C_ADDR_ALTERNATE 0x6B

typedef struct {
    mux_t *mux;
    uint8_t channel;
    i2c_master_dev_handle_t dev;
} imu_bus_i2c_t;

// `bus` must stay valid for as long as `ctx` is in use.
esp_err_t imu_bus_i2c_init(imu_bus_i2c_t *bus, i2c_master_bus_handle_t i2c, mux_t *mux,
                           uint8_t channel, uint32_t scl_hz, stmdev_ctx_t *ctx);
