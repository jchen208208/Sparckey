// The serial link to the laptop: native USB or UART, whichever is set as the console.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "freertos/FreeRTOS.h"

esp_err_t stream_port_init(void);

// Queues a packet without waiting. Returns false, and sends nothing, if the laptop isn't
// keeping up. Waiting here would delay the next sensor read.
bool stream_port_send(const uint8_t *data, size_t len);

// Reads typed text until Enter. Returns true once `line` holds a complete line.
bool stream_port_read_line(char *line, size_t size, TickType_t wait);
