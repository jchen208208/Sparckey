#pragma once

#include <stdbool.h>

#include "driver/i2c_master.h"
#include "imu.h"
#include "imu_bus_i2c.h"
#include "mux.h"

#define IMU_COUNT 3  // IMU n is plugged into mux channel n

typedef struct {
    i2c_master_bus_handle_t i2c;
    mux_t mux;
    imu_bus_i2c_t imu_bus[IMU_COUNT];
    imu_t imu[IMU_COUNT];
} bench_t;

// Bring-up steps 1-3, plus a check that each IMU sends believable data. Prints one line per
// check, then "SELFTEST PASS" or "SELFTEST FAIL". Leaves every IMU running if it passes.
bool self_test_run(bench_t *bench);
