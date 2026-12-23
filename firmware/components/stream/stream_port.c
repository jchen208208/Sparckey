#include "stream_port.h"

#include "sdkconfig.h"

#define TX_BUFFER_BYTES 16384  // about 0.7 s of data from three IMUs
#define RX_BUFFER_BYTES 256

#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG

#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"

esp_err_t stream_port_init(void)
{
    usb_serial_jtag_driver_config_t cfg = {
        .tx_buffer_size = TX_BUFFER_BYTES,
        .rx_buffer_size = RX_BUFFER_BYTES,
    };
    esp_err_t err = usb_serial_jtag_driver_install(&cfg);
    if (err == ESP_OK) {
        usb_serial_jtag_vfs_use_driver();  // send printf through the same buffer
    }
    return err;
}

bool stream_port_send(const uint8_t *data, size_t len)
{
    return usb_serial_jtag_write_bytes(data, len, 0) == (int)len;
}

static int read_byte(char *c, TickType_t wait)
{
    return usb_serial_jtag_read_bytes(c, 1, wait);
}

#elif CONFIG_ESP_CONSOLE_UART

#include "driver/uart.h"
#include "driver/uart_vfs.h"

#define PORT CONFIG_ESP_CONSOLE_UART_NUM

esp_err_t stream_port_init(void)
{
    esp_err_t err = uart_driver_install(PORT, RX_BUFFER_BYTES, TX_BUFFER_BYTES, 0, NULL, 0);
    if (err == ESP_OK) {
        uart_vfs_dev_use_driver(PORT);
    }
    return err;
}

bool stream_port_send(const uint8_t *data, size_t len)
{
    size_t room = 0;
    if (uart_get_tx_buffer_free_size(PORT, &room) != ESP_OK || room < len) {
        return false;
    }
    return uart_write_bytes(PORT, data, len) == (int)len;
}

static int read_byte(char *c, TickType_t wait)
{
    return uart_read_bytes(PORT, c, 1, wait);
}

#else
#error "Set the console to USB Serial/JTAG or UART (see sdkconfig.defaults)."
#endif

bool stream_port_read_line(char *line, size_t size, TickType_t wait)
{
    static size_t used = 0;
    char c;

    while (read_byte(&c, wait) == 1) {
        if (c == '\r' || c == '\n') {
            if (used == 0) {
                continue;  // blank line, or the second half of \r\n
            }
            line[used] = '\0';
            used = 0;
            return true;
        }
        if (used < size - 1) {
            line[used++] = c;
        }
    }
    return false;
}
