#include "imu_fifo.h"

#include <string.h>

// Tag byte: sensor type in bits 7-3, time slot in bits 2-1, parity in bit 0.
#define TAG_GYRO 0x01
#define TAG_ACCEL 0x02

static bool has_even_parity(uint8_t x)
{
    x ^= x >> 4;
    x ^= x >> 2;
    x ^= x >> 1;
    return (x & 1) == 0;
}

static void read_axes(const uint8_t *bytes, int16_t axes[3])
{
    for (int i = 0; i < 3; i++) {
        axes[i] = (int16_t)(bytes[2 * i] | (bytes[2 * i + 1] << 8));
    }
}

void imu_fifo_parser_reset(imu_fifo_parser_t *parser)
{
    memset(parser, 0, sizeof(*parser));
}

imu_fifo_result_t imu_fifo_parse(imu_fifo_parser_t *parser, const uint8_t *words,
                                 size_t word_count, imu_sample_t *out)
{
    imu_fifo_result_t result = {0};

    for (size_t i = 0; i < word_count; i++) {
        const uint8_t *word = &words[i * IMU_FIFO_WORD_BYTES];
        const uint8_t type = word[0] >> 3;
        const uint8_t slot = (word[0] >> 1) & 0x03;

        if (!has_even_parity(word[0]) || (type != TAG_GYRO && type != TAG_ACCEL)) {
            result.bad_tag = true;
            continue;
        }

        const bool pending = parser->have_accel || parser->have_gyro;
        const bool repeat = (type == TAG_ACCEL) ? parser->have_accel : parser->have_gyro;

        if (pending && (slot != parser->slot || repeat)) {
            // The other half never came. Normal while the sensor starts up,
            // when only one of the two is running, but a lost reading after that.
            result.lost |= parser->synced;
            parser->have_accel = false;
            parser->have_gyro = false;
        }
        if (!parser->have_accel && !parser->have_gyro) {
            if (parser->synced && slot != ((parser->slot + 1) & 0x03)) {
                result.lost = true;
            }
            parser->slot = slot;
        }

        if (type == TAG_ACCEL) {
            read_axes(&word[1], parser->pending.accel);
            parser->have_accel = true;
        } else {
            read_axes(&word[1], parser->pending.gyro);
            parser->have_gyro = true;
        }

        if (parser->have_accel && parser->have_gyro) {
            out[result.samples++] = parser->pending;
            parser->have_accel = false;
            parser->have_gyro = false;
            parser->synced = true;
        }
    }
    return result;
}
