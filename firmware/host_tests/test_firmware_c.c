// Tests for the firmware's plain C code, run on a laptop. No ESP32 needed.
// tools/phase0_bench/test_phase0_check.py compiles and runs this. On success it writes two
// example packets to stdout, which the Python test decodes to prove both sides agree.
#include <stdio.h>
#include <string.h>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

#include "imu_fifo.h"
#include "stream_packet.h"

#define GYRO 0x01
#define ACCEL 0x02

static int failures;

#define CHECK(cond)                                                    \
    do {                                                               \
        if (!(cond)) {                                                 \
            fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #cond);    \
            failures++;                                                \
        }                                                              \
    } while (0)

static uint8_t s_words[16 * IMU_FIFO_WORD_BYTES];
static size_t s_count;

static void add_word(uint8_t type, uint8_t slot, int16_t value)
{
    uint8_t *w = &s_words[s_count++ * IMU_FIFO_WORD_BYTES];
    w[0] = (uint8_t)(type << 3 | (slot & 3) << 1);
    w[0] |= (uint8_t)(__builtin_popcount(w[0]) & 1);  // parity bit makes the count of 1s even
    for (int axis = 0; axis < 3; axis++) {
        const uint16_t v = (uint16_t)(value + axis);
        w[1 + 2 * axis] = (uint8_t)v;
        w[2 + 2 * axis] = (uint8_t)(v >> 8);
    }
}

static imu_fifo_result_t parse(imu_fifo_parser_t *parser, imu_sample_t *out)
{
    const imu_fifo_result_t r = imu_fifo_parse(parser, s_words, s_count, out);
    s_count = 0;
    return r;
}

static void test_fifo(void)
{
    imu_fifo_parser_t p;
    imu_sample_t out[9];
    imu_fifo_result_t r;

    // Pairs up in either order, keeps negative values, and wraps slot 3 -> 0.
    imu_fifo_parser_reset(&p);
    for (uint8_t slot = 0; slot < 6; slot++) {
        add_word(slot % 2 ? ACCEL : GYRO, slot, slot % 2 ? 100 : -100);
        add_word(slot % 2 ? GYRO : ACCEL, slot, slot % 2 ? -100 : 100);
    }
    r = parse(&p, out);
    CHECK(r.samples == 6 && !r.lost && !r.bad_tag);
    CHECK(out[5].accel[0] == 100 && out[5].accel[2] == 102);
    CHECK(out[5].gyro[0] == -100 && out[5].gyro[2] == -98);

    // A sample split across two reads is joined.
    imu_fifo_parser_reset(&p);
    add_word(GYRO, 2, 7);
    r = parse(&p, out);
    CHECK(r.samples == 0 && !r.lost);
    add_word(ACCEL, 2, 8);
    r = parse(&p, out);
    CHECK(r.samples == 1 && !r.lost && out[0].gyro[0] == 7 && out[0].accel[0] == 8);

    // Half samples at start-up are normal; the same thing later means data was lost.
    imu_fifo_parser_reset(&p);
    add_word(ACCEL, 0, 1);
    add_word(ACCEL, 1, 1);
    add_word(ACCEL, 2, 1);
    add_word(GYRO, 2, 1);
    r = parse(&p, out);
    CHECK(r.samples == 1 && !r.lost);
    add_word(ACCEL, 3, 1);
    add_word(ACCEL, 0, 1);
    add_word(GYRO, 0, 1);
    r = parse(&p, out);
    CHECK(r.samples == 1 && r.lost);

    // A skipped time slot is noticed.
    imu_fifo_parser_reset(&p);
    add_word(ACCEL, 0, 1);
    add_word(GYRO, 0, 1);
    add_word(ACCEL, 2, 1);
    add_word(GYRO, 2, 1);
    r = parse(&p, out);
    CHECK(r.samples == 2 && r.lost);

    // One flipped bit in a tag, and an all-zero word (an empty FIFO), are both rejected.
    imu_fifo_parser_reset(&p);
    add_word(ACCEL, 0, 1);
    s_words[0] ^= 0x01;
    r = parse(&p, out);
    CHECK(r.samples == 0 && r.bad_tag);
    memset(s_words, 0, IMU_FIFO_WORD_BYTES);
    s_count = 1;
    r = parse(&p, out);
    CHECK(r.samples == 0 && r.bad_tag);
}

static void test_packets(void)
{
    uint8_t out[STREAM_MAX_PACKET_BYTES];
    const imu_sample_t samples[2] = {
        {.accel = {1, -2, 2048}, .gyro = {-32768, 32767, 0}},
        {.accel = {4, 5, 6}, .gyro = {7, 8, 9}},
    };
    stream_header_t h = {.type = STREAM_SAMPLES, .imu = 2, .seq = 0x01020304, .time_us = 0xFFFFFFF0,
                         .read_us = 1500, .flags = STREAM_FLAG_OVERRUN, .count = 2};

    size_t len = stream_packet_encode(&h, samples, out);
    CHECK(len == STREAM_PACKET_BYTES(2));
    if (!failures) fwrite(out, 1, len, stdout);

    h = (stream_header_t){.type = STREAM_END, .seq = 0x01020305};
    len = stream_packet_encode(&h, NULL, out);
    CHECK(len == STREAM_PACKET_BYTES(0));
    if (!failures) fwrite(out, 1, len, stdout);

    h.count = STREAM_MAX_SAMPLES + 1;
    CHECK(stream_packet_encode(&h, samples, out) == 0);
}

int main(void)
{
#ifdef _WIN32
    _setmode(_fileno(stdout), _O_BINARY);
#endif
    test_fifo();
    test_packets();
    return failures ? 1 : 0;
}
