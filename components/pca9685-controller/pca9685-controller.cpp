// PCAController — implementazione del driver.
// Registri usati (datasheet NXP PCA9685):
//   0x00 MODE1 (bit SLEEP=4, RESTART=7) · 0xFE PRE_SCALE · 0x06+ LEDn (gesto 2)

#include "driver/i2c_master.h"
#include "esp_err.h"
#include "hal/i2c_types.h"
#include "soc/clk_tree_defs.h"
#include <cstdint>
#include <sys/types.h>
#include "pca9685-controller.hpp"

// Timeout di ogni transazione I2C: trasforma un bus bloccato (cavo staccato,
// massa mancante) in ESP_ERR_TIMEOUT leggibile, invece di un firmware congelato.
// static a file scope = la costante e' privata di questo file.
static constexpr int kTimeoutMs = 100;

esp_err_t PCAController::init(gpio_num_t sda, gpio_num_t scl)
{
    // Config si passa e si getta: il driver ne fa una copia interna.
    i2c_master_bus_config_t bus_config = {
        .i2c_port = -1,                     // -1 = il driver sceglie un controller libero
        .sda_io_num = sda,
        .scl_io_num = scl,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .intr_priority = 0,                 // 0 = priorita' scelta dal driver
        .trans_queue_depth = 0,             // 0 = solo transfer sincroni (bastano)
        .flags = {
            .enable_internal_pullup = true, // breadboard: pull-up esterne non ancora presenti
            .allow_pd = false,
        },
    };

    esp_err_t err = i2c_new_master_bus(&bus_config, &bus);
    if (err != ESP_OK) {
        return err;
    }

    i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = 0x40,
        .scl_speed_hz = 100'000,            // standard mode; in C++ "100.000" sarebbe 100!
        .scl_wait_us = 0,                   // 0 = usa il valore di registro di default
        .flags = {
            .disable_ack_check = false,     // vogliamo scoprire i NACK, non nasconderli
        },
    };

    return i2c_master_bus_add_device(bus, &dev_config, &dev);
}

esp_err_t PCAController::begin()
{
    // Ogni transazione e' due byte: [registro, valore].
    // L'indirizzo 0x40 NON sta nel buffer: e' gia' dentro l'handle dev.
    uint8_t sleepBuff[2] = {0x00, 0x10};    // MODE1 <- SLEEP
    uint8_t prescaleBuff[2] = {0xFE, 121};  // PRE_SCALE <- 121 (50 Hz)
    uint8_t restartBuff[2] = {0x00, 0x20};  // MODE1 <- RESTART

    // Il prescaler si puo' toccare solo a chip addormentato: l'ordine e' obbligatorio.
    esp_err_t err = i2c_master_transmit(dev, sleepBuff, sizeof(sleepBuff), kTimeoutMs);
    if (err != ESP_OK) {
        return err;
    }

    err = i2c_master_transmit(dev, prescaleBuff, sizeof(prescaleBuff), kTimeoutMs);
    if (err != ESP_OK) {
        return err;
    }

    err = i2c_master_transmit(dev, restartBuff, sizeof(restartBuff), kTimeoutMs);
    if (err != ESP_OK) {
        return err;
    }

    return ESP_OK;
}


esp_err_t PCAController::set_pulse_us(uint8_t canale, uint16_t us)
{
    // Piano: calcola il count (moltiplica PRIMA di dividere) -> riempi i 5 byte
    //        [reg, ON=0,0, OFF_L, OFF_H] -> trasmetti -> restituisci l'esito.
    uint8_t reg_addr = 0x06 + 4 * canale;   // CH0 -> 0x06, CH1 -> 0x0A, CH2 -> 0x0E...

    uint32_t count = us * 4096 / 20000;     // 20 ms = 4096 step -> count = us / 4,88
    uint8_t on_l = 0;                       // acceso da subito, spento al count
    uint8_t on_h = 0;
    uint8_t off_l = count % 256;            // byte basso del count
    uint8_t off_h = count / 256;            // byte alto del count

    uint8_t setPulseBuff[5] = {reg_addr, on_l, on_h, off_l, off_h};

    esp_err_t err = i2c_master_transmit(dev, setPulseBuff, sizeof(setPulseBuff), kTimeoutMs);
    if (err != ESP_OK) {
        return err;
    }

    return ESP_OK;
}