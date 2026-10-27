#pragma once
// Driver del PCA9685 — il chip che trasforma comandi I2C in PWM per i servi.
//
// Contratto per chi usa la classe (main ora, la classe Servo in T3):
//   1. init(sda, scl) — crea il trasporto I2C: bus del ESP32 + device 0x40 a 100 kHz
//
// Le funzioni restituiscono esp_err_t: ESP_OK se tutto bene, altrimenti
// l'errore del driver I2C (es. ESP_ERR_TIMEOUT se il bus non risponde).

#include "esp_err.h"
#include "driver/i2c_master.h"
#include <cstdint>

class PCAController {
public:
    // Crea il bus I2C su (sda, scl) e aggiunge il device 0x40 a 100 kHz.
    // La config si passa e si getta; gli handle restano nella classe.
    esp_err_t init(gpio_num_t sda, gpio_num_t scl);

private:
    // La connessione si tiene (stato): config = modulo d'ordine, handle = connessione.
    i2c_master_bus_handle_t bus = nullptr;
    i2c_master_dev_handle_t dev = nullptr;
};
