#include "imu_bus_i2c.h"

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define TIMEOUT_MS 50
#define MAX_WRITE 8

static int32_t finish(imu_bus_i2c_t *bus, esp_err_t err)
{
    if (err != ESP_OK) {
        mux_forget(bus->mux);
        return -1;
    }
    return 0;
}

static int32_t read_reg(void *handle, uint8_t reg, uint8_t *data, uint16_t len)
{
    imu_bus_i2c_t *bus = handle;
    esp_err_t err = mux_select(bus->mux, bus->channel);
    if (err == ESP_OK) {
        // One unbroken transfer: the FIFO address only wraps correctly without a stop in between.
        err = i2c_master_transmit_receive(bus->dev, &reg, 1, data, len, TIMEOUT_MS);
    }
    return finish(bus, err);
}

static int32_t write_reg(void *handle, uint8_t reg, const uint8_t *data, uint16_t len)
{
    imu_bus_i2c_t *bus = handle;
    uint8_t buf[1 + MAX_WRITE];
    if (len > MAX_WRITE) {
        return -1;
    }
    buf[0] = reg;
    memcpy(&buf[1], data, len);

    esp_err_t err = mux_select(bus->mux, bus->channel);
    if (err == ESP_OK) {
        err = i2c_master_transmit(bus->dev, buf, 1 + len, TIMEOUT_MS);
    }
    return finish(bus, err);
}

static void delay_ms(uint32_t ms)
{
    vTaskDelay(pdMS_TO_TICKS(ms));
}

esp_err_t imu_bus_i2c_init(imu_bus_i2c_t *bus, i2c_master_bus_handle_t i2c, mux_t *mux,
                           uint8_t channel, uint32_t scl_hz, stmdev_ctx_t *ctx)
{
    const i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = IMU_I2C_ADDR_DEFAULT,
        .scl_speed_hz = scl_hz,
    };
    bus->mux = mux;
    bus->channel = channel;

    *ctx = (stmdev_ctx_t){
        .write_reg = write_reg,
        .read_reg = read_reg,
        .mdelay = delay_ms,
        .handle = bus,
    };
    return i2c_master_bus_add_device(i2c, &cfg, &bus->dev);
}
