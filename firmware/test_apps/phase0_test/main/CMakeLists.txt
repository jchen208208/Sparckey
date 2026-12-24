idf_component_register(SRCS "phase0_main.c" "self_test.c"
                       PRIV_REQUIRES board imu mux stream esp_driver_i2c esp_timer esp_app_format)
