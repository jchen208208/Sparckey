idf_component_register(SRCS "stream_packet.c" "stream_port.c"
                       INCLUDE_DIRS "include"
                       REQUIRES imu
                       PRIV_REQUIRES esp_driver_uart esp_driver_usb_serial_jtag vfs)
