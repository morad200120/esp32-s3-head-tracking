#pragma once
// Driver del PCA9685 — il chip che trasforma comandi I2C in PWM per i servi.
//
// Contratto:
//   1. init(sda, scl) — trasporto I2C: bus + device 0x40 a 100 kHz
//   2. begin()        — configura il chip: SLEEP -> prescaler 121 (50 Hz) -> RESTART
//   3. set_pulse_us(channel, us) — impulso di un canale (1500 us = centro);
//      da lì in poi il chip lo ripete da solo ogni 20 ms
//
// Ogni funzione torna esp_err_t: ESP_OK, o l'errore del driver I2C.

#include "esp_err.h"
#include "driver/i2c_master.h"
#include <cstdint>

class PCAController {
public:
    esp_err_t init(gpio_num_t sda, gpio_num_t scl);

    // Tre scritture da 2 byte: 0x00<-0x10 (SLEEP) · 0xFE<-121 (PRE_SCALE -> 50 Hz)
    // · 0x00<-0x20 (RESTART). Il prescaler si tocca solo a chip addormentato.
    esp_err_t begin();

    // count = us*4096/20000 (moltiplica PRIMA di dividere!), una transazione da 5 byte.
    esp_err_t set_pulse_us(uint8_t channel, uint16_t us);

private:
    // Gli handle sono la connessione e si tengono; le config si passano e si gettano.
    i2c_master_bus_handle_t bus = nullptr;
    i2c_master_dev_handle_t dev = nullptr;
};
