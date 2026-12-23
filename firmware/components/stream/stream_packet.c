#include "stream_packet.h"

static uint8_t *put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    return p + 2;
}

static uint8_t *put_u32(uint8_t *p, uint32_t v)
{
    return put_u16(put_u16(p, (uint16_t)v), (uint16_t)(v >> 16));
}

static uint16_t crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)(data[i] << 8);
        for (int bit = 0; bit < 8; bit++) {
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

size_t stream_packet_encode(const stream_header_t *header, const imu_sample_t *samples,
                            uint8_t out[STREAM_MAX_PACKET_BYTES])
{
    if (header->count > STREAM_MAX_SAMPLES) {
        return 0;
    }

    uint8_t *p = out;
    *p++ = 0xA5;
    *p++ = 0x5A;
    *p++ = header->type;
    *p++ = header->imu;
    p = put_u32(p, header->seq);
    p = put_u32(p, header->time_us);
    p = put_u16(p, header->read_us);
    *p++ = header->flags;
    *p++ = header->count;

    for (int i = 0; i < header->count; i++) {
        for (int axis = 0; axis < 3; axis++) {
            p = put_u16(p, (uint16_t)samples[i].accel[axis]);
        }
        for (int axis = 0; axis < 3; axis++) {
            p = put_u16(p, (uint16_t)samples[i].gyro[axis]);
        }
    }

    p = put_u16(p, crc16(&out[2], (size_t)(p - out) - 2));
    return (size_t)(p - out);
}
