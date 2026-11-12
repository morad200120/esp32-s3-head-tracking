# Componente pca9685 — la libreria costruita attorno al chip:
#   controller/  driver I2C (PCAController: transport, begin, set_pulse_us)
#   servo/       classe Servo (calibrazione, gradi, limiti)
idf_component_register(SRCS "controller/pca9685-controller.cpp" "servo/servo.cpp"
                    INCLUDE_DIRS "controller/include" "servo/include"
                    PRIV_REQUIRES esp_driver_i2c
                    )
