# pca9685 component — the library built around the chip.
# Two layers in subfolders:
#   controller/  the I2C driver (PCAController: transport, begin, set_pulse_us)
#   servo/       the Servo class (calibration, degrees map, limits)
idf_component_register(SRCS "controller/pca9685-controller.cpp" "servo/servo.cpp"
                    INCLUDE_DIRS "controller/include" "servo/include"
                    PRIV_REQUIRES esp_driver_i2c
                    )
