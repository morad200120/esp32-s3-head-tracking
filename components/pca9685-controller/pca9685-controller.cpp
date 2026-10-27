// PCAController — implementazione del driver.
// Registri usati (datasheet NXP PCA9685):
//   0x00 MODE1 (bit SLEEP=4, RESTART=7) · 0xFE PRE_SCALE · 0x06+ LEDn (gesto 2)

#include "driver/i2c_master.h"
#include "esp_err.h"
#include "hal/i2c_types.h"
#include "soc/clk_tree_defs.h"
#include "pca9685-controller.hpp"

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
