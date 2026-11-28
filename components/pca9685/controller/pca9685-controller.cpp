// Registri usati (datasheet NXP PCA9685):
//   0x00 MODE1 (bit SLEEP=4, RESTART=7) · 0xFE PRE_SCALE · 0x06+4*ch LEDn

#include "driver/i2c_master.h"
#include "esp_err.h"
#include "hal/i2c_types.h"
#include "soc/clk_tree_defs.h"
#include <cstdint>
#include <sys/types.h>
#include "pca9685-controller.hpp"

// Trasforma un bus bloccato (cavo staccato, massa mancante) in un errore leggibile
// invece di un firmware congelato.
static constexpr int kTimeoutMs = 100;

esp_err_t PCAController::init(gpio_num_t sda, gpio_num_t scl)
{
    i2c_master_bus_config_t bus_config = {
        .i2c_port = -1,                     // -1 = il driver sceglie un controller libero
        .sda_io_num = sda,
        .scl_io_num = scl,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .intr_priority = 0,
        .trans_queue_depth = 0,             // 0 = solo transfer sincroni, bastano
        .flags = {
            .enable_internal_pullup = true, // breadboard: pull-up esterne non ancora messe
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
        .scl_speed_hz = 100'000,            // in C++ "100.000" sarebbe 100!
        .scl_wait_us = 0,
        .flags = {
            .disable_ack_check = false,     // i NACK li vogliamo scoprire, non nascondere
        },
    };

    return i2c_master_bus_add_device(bus, &dev_config, &dev);
}

esp_err_t PCAController::begin()
{
    // Due byte per transazione: [registro, valore]; l'indirizzo 0x40 è già nell'handle.
    uint8_t sleepBuff[2] = {0x00, 0x10};
    uint8_t prescaleBuff[2] = {0xFE, 121};
    uint8_t restartBuff[2] = {0x00, 0x20};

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

esp_err_t PCAController::set_pulse_us(uint8_t channel, uint16_t us)
{
    if (dev == nullptr) {
        return ESP_ERR_INVALID_STATE;       // init() failed: never write to a null handle
    }
    if (channel > 15 || us < 500 || us > 2500) {
        return ESP_ERR_INVALID_ARG;         // last line of defence for the servo
    }
    uint8_t reg_addr = 0x06 + 4 * channel;  // CH0 -> 0x06, CH1 -> 0x0A, ...
    uint32_t count = us * 4096 / 20000;     // 20 ms = 4096 step -> count = us / 4,88

    // ON = 0 (acceso subito), OFF = count: [reg, 0, 0, OFF_L, OFF_H].
    uint8_t pulseBuff[5] = {reg_addr, 0, 0, (uint8_t)(count % 256), (uint8_t)(count / 256)};

    esp_err_t err = i2c_master_transmit(dev, pulseBuff, sizeof(pulseBuff), kTimeoutMs);
    if (err != ESP_OK) {
        return err;
    }

    return ESP_OK;
}
