idf_component_register(SRCS "protocol.cpp" "link.cpp" "tracker.cpp" "main.cpp"
                    INCLUDE_DIRS "."
                    PRIV_REQUIRES esp_driver_i2c esp_driver_uart pca9685)
