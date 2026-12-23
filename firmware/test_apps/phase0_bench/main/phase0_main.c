// Phase 0 bench test: can the ESP32 read three IMUs through one mux without losing anything?
//
// Type a command and press Enter, or let tools/phase0_bench/phase0_check.py do it:
//   TEST        run the self-test (also runs once at power-up)
//   START       stream all IMUs as binary packets
//   START 02    stream only IMUs 0 and 2
//   STOP        stop streaming

#include <stdio.h>
#include <string.h>

#include "bench.h"
#include "board.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "stream_packet.h"
#include "stream_port.h"

#define READ_PERIOD_MS 10

static const char *TAG = "phase0";

static bench_t s_bench;
static bool s_ready;       // the last self-test passed
static bool s_streaming;
static uint8_t s_active;   // one bit per IMU being streamed
static uint32_t s_seq;
static TickType_t s_wake;

static esp_err_t setup_hardware(void)
{
    const i2c_master_bus_config_t cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = BOARD_I2C0_SDA,
        .scl_io_num = BOARD_I2C0_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_RETURN_ON_ERROR(i2c_new_master_bus(&cfg, &s_bench.i2c), TAG, "I2C bus");
    ESP_RETURN_ON_ERROR(mux_init(&s_bench.mux, s_bench.i2c, MUX_DEFAULT_ADDR, BOARD_I2C_HZ), TAG, "mux");
    for (int n = 0; n < IMU_COUNT; n++) {
        stmdev_ctx_t ctx;
        ESP_RETURN_ON_ERROR(imu_bus_i2c_init(&s_bench.imu_bus[n], s_bench.i2c, &s_bench.mux,
                                             n, BOARD_I2C_HZ, &ctx), TAG, "IMU %d", n);
        imu_init(&s_bench.imu[n], &ctx);
    }
    return ESP_OK;
}

// The number goes up even if the packet can't be sent, so the laptop sees the gap.
static void send_packet(stream_header_t *header, const imu_sample_t *samples)
{
    uint8_t packet[STREAM_MAX_PACKET_BYTES];
    header->seq = s_seq++;
    stream_port_send(packet, stream_packet_encode(header, samples, packet));
}

static void stream_one_imu(int n)
{
    imu_sample_t samples[IMU_MAX_SAMPLES_PER_READ];
    imu_read_result_t read;

    const int64_t start = esp_timer_get_time();
    const esp_err_t err = imu_read(&s_bench.imu[n], samples, &read);
    const int64_t end = esp_timer_get_time();

    stream_header_t header = {
        .type = STREAM_SAMPLES,
        .imu = (uint8_t)n,
        .time_us = (uint32_t)end,
        .read_us = (uint16_t)((end - start > UINT16_MAX) ? UINT16_MAX : end - start),
        .count = (uint8_t)read.samples,
    };
    if (err != ESP_OK) header.flags |= STREAM_FLAG_BUS_ERROR;
    if (read.overrun) header.flags |= STREAM_FLAG_OVERRUN;
    if (read.corrupt) header.flags |= STREAM_FLAG_CORRUPT;
    send_packet(&header, samples);
}

static void start_streaming(const char *imus)
{
    uint8_t active = 0;
    for (const char *c = imus; *c; c++) {
        if (*c >= '0' && *c < '0' + IMU_COUNT) {
            active |= (uint8_t)(1u << (*c - '0'));
        }
    }
    if (active == 0) {
        active = (1u << IMU_COUNT) - 1;
    }
    if (!s_ready) {
        printf("ERROR self-test has not passed, send TEST first\n");
        fflush(stdout);
        return;
    }
    for (int n = 0; n < IMU_COUNT; n++) {
        if ((active & (1u << n)) && imu_flush(&s_bench.imu[n]) != ESP_OK) {
            printf("ERROR IMU %d stopped answering\n", n);
            fflush(stdout);
            return;
        }
    }
    printf("STREAMING\n");
    fflush(stdout);

    esp_log_level_set("*", ESP_LOG_NONE);  // log text would land in the middle of packets
    s_active = active;
    s_seq = 0;
    s_wake = xTaskGetTickCount();
    s_streaming = true;
}

static void stop_streaming(void)
{
    if (s_streaming) {
        stream_header_t end = {.type = STREAM_END, .time_us = (uint32_t)esp_timer_get_time()};
        send_packet(&end, NULL);
        s_streaming = false;
        esp_log_level_set("*", CONFIG_LOG_DEFAULT_LEVEL);
    }
    printf("\nSTOPPED\n");
    fflush(stdout);
}

static void handle_command(const char *line)
{
    if (strcmp(line, "STOP") == 0) {
        stop_streaming();
    } else if (s_streaming) {
        return;  // only STOP is allowed while streaming
    } else if (strcmp(line, "TEST") == 0) {
        s_ready = self_test_run(&s_bench);
    } else if (strncmp(line, "START", 5) == 0) {
        start_streaming(line + 5);
    } else {
        printf("ERROR unknown command. Use TEST, START, START 02 or STOP\n");
        fflush(stdout);
    }
}

static void bench_task(void *arg)
{
    char line[32];

    s_ready = self_test_run(&s_bench);
    while (true) {
        if (stream_port_read_line(line, sizeof(line), s_streaming ? 0 : pdMS_TO_TICKS(100))) {
            handle_command(line);
        }
        if (s_streaming) {
            for (int n = 0; n < IMU_COUNT; n++) {
                if (s_active & (1u << n)) {
                    stream_one_imu(n);
                }
            }
            vTaskDelayUntil(&s_wake, pdMS_TO_TICKS(READ_PERIOD_MS));
        }
    }
}

void app_main(void)
{
    ESP_ERROR_CHECK(stream_port_init());
    ESP_ERROR_CHECK(setup_hardware());
    // Core 1, as in the spec, so USB and system work on core 0 can't delay sensor reads.
    xTaskCreatePinnedToCore(bench_task, "bench", 8192, NULL, 10, NULL, 1);
}
