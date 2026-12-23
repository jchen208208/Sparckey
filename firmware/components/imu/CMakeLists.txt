idf_component_register(SRCS "imu.c"
                            "imu_bus_i2c.c"
                            "imu_fifo.c"
                            "lsm6dsox-pid/lsm6dsox_reg.c"
                       INCLUDE_DIRS "include" "lsm6dsox-pid"
                       REQUIRES esp_driver_i2c mux)
