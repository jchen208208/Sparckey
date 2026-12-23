// TCA9548A 8-channel I2C mux.
#pragma once

#include <stdint.h>

#include "driver/i2c_master.h"
#include "esp_err.h"

#define MUX_DEFAULT_ADDR 0x70
#define MUX_CHANNELS 8

typedef struct {
    i2c_master_dev_handle_t dev;
    int open_channel;  // MUX_NONE if every channel is closed, MUX_UNKNOWN after an error
} mux_t;

#define MUX_NONE (-1)
#define MUX_UNKNOWN (-2)

esp_err_t mux_init(mux_t *mux, i2c_master_bus_handle_t bus, uint8_t addr, uint32_t scl_hz);

// Opens one channel and closes the others. Does nothing if it is already open.
esp_err_t mux_select(mux_t *mux, uint8_t channel);

esp_err_t mux_close_all(mux_t *mux);

// Reads back which channels are open, one bit per channel.
esp_err_t mux_read_open_mask(mux_t *mux, uint8_t *mask);

// Call after a bus error, so the next mux_select() always writes to the mux.
void mux_forget(mux_t *mux);
