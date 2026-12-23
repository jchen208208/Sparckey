// Binary packets sent from the ESP32 to the laptop. Plain C, tested in firmware/host_tests.
//
// Layout (all numbers little-endian):
//
//   offset  size  field
//   0       2     sync bytes 0xA5 0x5A
//   2       1     type          (STREAM_SAMPLES or STREAM_END)
//   3       1     imu           (mux channel; 0 in STREAM_END)
//   4       4     seq           ("page number": +1 for every packet, starts at 0)
//   8       4     time_us       (ESP32 clock when the read finished; wraps after 71 minutes)
//   12      2     read_us       (how long this read kept the I2C bus busy)
//   14      1     flags         (STREAM_FLAG_*)
//   15      1     count         (number of samples)
//   16      12*n  samples       (int16 ax ay az gx gy gz, raw sensor units)
//   ...     2     crc           (CRC-16/CCITT-FALSE over everything after the sync bytes)
//
// tools/phase0_bench/phase0_check.py reads this format. Change both together.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "imu_fifo.h"

#define STREAM_SAMPLES 1
#define STREAM_END 2  // last packet of a run, so losing the final data packets is noticed too

#define STREAM_FLAG_OVERRUN 0x01    // the IMU's FIFO overflowed
#define STREAM_FLAG_BUS_ERROR 0x02  // an I2C read failed
#define STREAM_FLAG_CORRUPT 0x04    // a FIFO reading was damaged or missing

#define STREAM_MAX_SAMPLES 32
#define STREAM_PACKET_BYTES(samples) (16 + 12 * (samples) + 2)
#define STREAM_MAX_PACKET_BYTES STREAM_PACKET_BYTES(STREAM_MAX_SAMPLES)

typedef struct {
    uint8_t type;
    uint8_t imu;
    uint32_t seq;
    uint32_t time_us;
    uint16_t read_us;
    uint8_t flags;
    uint8_t count;
} stream_header_t;

// Writes one packet to `out` and returns its length, or 0 if count is too large.
size_t stream_packet_encode(const stream_header_t *header, const imu_sample_t *samples,
                            uint8_t out[STREAM_MAX_PACKET_BYTES]);
