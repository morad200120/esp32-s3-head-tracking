#pragma once
// Driver del PCA9685 — il chip che trasforma comandi I2C in PWM per i servi.
//
// Contratto per chi usa la classe (main ora, la classe Servo in T3):
//   1. init(sda, scl) — crea il trasporto I2C: bus del ESP32 + device 0x40 a 100 kHz
//   2. begin()        — configura il chip: SLEEP -> prescaler 121 (50 Hz) -> RESTART
//   3. set_pulse_us(canale, us) — imposta la durata dell'impulso di un canale
//      (servi: 1000-2000 us, 1500 = centro); da qui il chip lo ripete da solo ogni 20 ms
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

    // Configura il chip in tre scritture I2C da 2 byte l'una:
    //   0x00 <- 0x10  MODE1: SLEEP (obbligatorio prima di toccare il prescaler)
    //   0xFE <- 121   PRE_SCALE: 25 MHz / (4096 * 50 Hz) - 1 = 121 -> PWM a 50 Hz
    //   0x00 <- 0x20  MODE1: RESTART (sveglia il chip e fa partire il PWM)
    esp_err_t begin();

    // Imposta la durata dell'impulso di un canale (canale 0-15, us 1000-2000 finche'
    // non calibri). Una transazione da 5 byte: [0x06+4*canale, ON=0, 0, OFF_L, OFF_H]
    // con count = us*4096/20000 (moltiplica PRIMA di dividere: 4096/20000 intero = 0!).
    esp_err_t set_pulse_us(uint8_t canale, uint16_t us);

private:
    // La connessione si tiene (stato): config = modulo d'ordine, handle = connessione.
    i2c_master_bus_handle_t bus = nullptr;
    i2c_master_dev_handle_t dev = nullptr;
};
