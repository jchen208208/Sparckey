// Turns raw LSM6DSOX FIFO words into matched accelerometer + gyroscope samples.
// Plain C with no ESP-IDF code, so it can be tested on a laptop (firmware/host_tests).
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define IMU_FIFO_WORD_BYTES 7  // 1 tag byte + 6 data bytes

typedef struct {
    int16_t accel[3];
    int16_t gyro[3];
} imu_sample_t;

typedef struct {
    imu_sample_t pending;  // sample still waiting for its other half
    bool have_accel;
    bool have_gyro;
    uint8_t slot;  // time slot (0-3) of the pending or last finished sample
    bool synced;   // true once the first complete sample has been seen
} imu_fifo_parser_t;

typedef struct {
    size_t samples;  // samples written to `out`
    bool bad_tag;    // a tag failed its parity check or was not a type we use
    bool lost;       // a time slot was skipped or only half of it arrived
} imu_fifo_result_t;

void imu_fifo_parser_reset(imu_fifo_parser_t *parser);

// `out` needs room for `word_count / 2 + 1` samples.
imu_fifo_result_t imu_fifo_parse(imu_fifo_parser_t *parser, const uint8_t *words,
                                 size_t word_count, imu_sample_t *out);
