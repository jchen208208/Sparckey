#include "mux.h"

#define TIMEOUT_MS 20

static esp_err_t write_mask(mux_t *mux, uint8_t mask, int channel_after)
{
    esp_err_t err = i2c_master_transmit(mux->dev, &mask, 1, TIMEOUT_MS);
    mux->open_channel = (err == ESP_OK) ? channel_after : MUX_UNKNOWN;
    return err;
}

esp_err_t mux_init(mux_t *mux, i2c_master_bus_handle_t bus, uint8_t addr, uint32_t scl_hz)
{
    const i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = scl_hz,
    };
    mux->open_channel = MUX_UNKNOWN;
    return i2c_master_bus_add_device(bus, &cfg, &mux->dev);
}

esp_err_t mux_select(mux_t *mux, uint8_t channel)
{
    if (channel >= MUX_CHANNELS) {
        return ESP_ERR_INVALID_ARG;
    }
    if (mux->open_channel == channel) {
        return ESP_OK;
    }
    return write_mask(mux, (uint8_t)(1u << channel), channel);
}

esp_err_t mux_close_all(mux_t *mux)
{
    return write_mask(mux, 0, MUX_NONE);
}

esp_err_t mux_read_open_mask(mux_t *mux, uint8_t *mask)
{
    return i2c_master_receive(mux->dev, mask, 1, TIMEOUT_MS);
}

void mux_forget(mux_t *mux)
{
    mux->open_channel = MUX_UNKNOWN;
}
