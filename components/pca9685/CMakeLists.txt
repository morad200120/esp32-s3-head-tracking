# Componente pca9685 — la libreria costruita attorno al chip.
# Due strati in sottocartelle:
#   controller/  il driver I2C (PCAController: transport, begin, set_pulse_us)
#   servo/       la classe Servo (calibrazione, limiti, slew) — nasce in T3
idf_component_register(SRCS "controller/pca9685-controller.cpp"
                    INCLUDE_DIRS "controller/include"
                    PRIV_REQUIRES esp_driver_i2c
                    )
