// One LSM6DSOX motion sensor. Knows nothing about how the sensor is wired up;
// see imu_bus_i2c.h for that.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "imu_fifo.h"
#include "lsm6dsox_reg.h"

#define IMU_WHO_AM_I LSM6DSOX_ID  // 0x6C
#define IMU_RATE_HZ 416

// Widest ranges, so a hard tap can't go off the scale.
#define IMU_ACCEL_G_PER_LSB 0.000488f  // +-16 g
#define IMU_GYRO_DPS_PER_LSB 0.070f    // +-2000 degrees per second

// One read takes at most this many FIFO words. A 10 ms read normally finds 8 or 9;
// the extra room lets it catch up after a delay.
#define IMU_MAX_WORDS_PER_READ 48
#define IMU_MAX_SAMPLES_PER_READ (IMU_MAX_WORDS_PER_READ / 2 + 1)

typedef struct {
    stmdev_ctx_t ctx;
    imu_fifo_parser_t parser;
} imu_t;

typedef struct {
    size_t samples;
    bool overrun;  // the sensor's FIFO filled up and old readings were overwritten
    bool corrupt;  // a reading was damaged or missing
} imu_read_result_t;

void imu_init(imu_t *imu, const stmdev_ctx_t *ctx);

esp_err_t imu_read_id(imu_t *imu, uint8_t *id);

// Resets the sensor and starts both halves at 416 Hz, storing to the FIFO.
esp_err_t imu_start(imu_t *imu);

// Throws away everything in the FIFO and starts filling it again.
esp_err_t imu_flush(imu_t *imu);

// Empties the FIFO into `out`, which needs room for IMU_MAX_SAMPLES_PER_READ.
esp_err_t imu_read(imu_t *imu, imu_sample_t *out, imu_read_result_t *result);
