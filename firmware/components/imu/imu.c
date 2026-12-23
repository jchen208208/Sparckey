#include "imu.h"

#include <string.h>

#define RESET_TIMEOUT_MS 20
#define STARTUP_MS 100  // the gyroscope needs about 35 ms to settle

// ST's functions return 0 on success.
#define TRY(call)                         \
    do {                                  \
        if ((call) != 0) return ESP_FAIL; \
    } while (0)

void imu_init(imu_t *imu, const stmdev_ctx_t *ctx)
{
    imu->ctx = *ctx;
    imu_fifo_parser_reset(&imu->parser);
}

esp_err_t imu_read_id(imu_t *imu, uint8_t *id)
{
    TRY(lsm6dsox_device_id_get(&imu->ctx, id));
    return ESP_OK;
}

static esp_err_t reset_and_wait(const stmdev_ctx_t *ctx)
{
    TRY(lsm6dsox_reset_set(ctx, PROPERTY_ENABLE));
    for (int ms = 0; ms < RESET_TIMEOUT_MS; ms++) {
        uint8_t resetting = 1;
        ctx->mdelay(1);
        TRY(lsm6dsox_reset_get(ctx, &resetting));
        if (!resetting) {
            return ESP_OK;
        }
    }
    return ESP_ERR_TIMEOUT;
}

esp_err_t imu_start(imu_t *imu)
{
    const stmdev_ctx_t *ctx = &imu->ctx;

    esp_err_t err = reset_and_wait(ctx);
    if (err != ESP_OK) {
        return err;
    }
    TRY(lsm6dsox_i3c_disable_set(ctx, LSM6DSOX_I3C_DISABLE));
    TRY(lsm6dsox_block_data_update_set(ctx, PROPERTY_ENABLE));

    TRY(lsm6dsox_xl_full_scale_set(ctx, LSM6DSOX_16g));
    TRY(lsm6dsox_gy_full_scale_set(ctx, LSM6DSOX_2000dps));

    TRY(lsm6dsox_fifo_xl_batch_set(ctx, LSM6DSOX_XL_BATCHED_AT_417Hz));
    TRY(lsm6dsox_fifo_gy_batch_set(ctx, LSM6DSOX_GY_BATCHED_AT_417Hz));

    TRY(lsm6dsox_xl_data_rate_set(ctx, LSM6DSOX_XL_ODR_417Hz));
    TRY(lsm6dsox_gy_data_rate_set(ctx, LSM6DSOX_GY_ODR_417Hz));

    ctx->mdelay(STARTUP_MS);
    return imu_flush(imu);
}

esp_err_t imu_flush(imu_t *imu)
{
    uint8_t status[2];

    // Bypass mode empties the FIFO. Reading the status clears an old overrun flag.
    TRY(lsm6dsox_fifo_mode_set(&imu->ctx, LSM6DSOX_BYPASS_MODE));
    TRY(lsm6dsox_read_reg(&imu->ctx, LSM6DSOX_FIFO_STATUS1, status, sizeof(status)));
    imu_fifo_parser_reset(&imu->parser);
    TRY(lsm6dsox_fifo_mode_set(&imu->ctx, LSM6DSOX_STREAM_MODE));
    return ESP_OK;
}

esp_err_t imu_read(imu_t *imu, imu_sample_t *out, imu_read_result_t *result)
{
    uint8_t words[IMU_MAX_WORDS_PER_READ * IMU_FIFO_WORD_BYTES];
    uint8_t raw[2];
    lsm6dsox_fifo_status2_t status;

    *result = (imu_read_result_t){0};

    // Read the word count and the flags together: reading them clears the overrun flag.
    TRY(lsm6dsox_read_reg(&imu->ctx, LSM6DSOX_FIFO_STATUS1, raw, sizeof(raw)));
    memcpy(&status, &raw[1], sizeof(status));
    result->overrun = status.fifo_ovr_ia || status.over_run_latched;

    size_t count = raw[0] | ((size_t)status.diff_fifo << 8);
    if (count > IMU_MAX_WORDS_PER_READ) {
        count = IMU_MAX_WORDS_PER_READ;
    }
    if (count == 0) {
        return ESP_OK;
    }

    TRY(lsm6dsox_read_reg(&imu->ctx, LSM6DSOX_FIFO_DATA_OUT_TAG, words,
                          (uint16_t)(count * IMU_FIFO_WORD_BYTES)));

    const imu_fifo_result_t parsed = imu_fifo_parse(&imu->parser, words, count, out);
    result->samples = parsed.samples;
    result->corrupt = parsed.bad_tag || parsed.lost;
    return ESP_OK;
}
