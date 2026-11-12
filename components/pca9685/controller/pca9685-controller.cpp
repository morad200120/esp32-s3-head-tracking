// PCAController — driver implementation.
// Registers used (NXP PCA9685 datasheet):
//   0x00 MODE1 (SLEEP bit=4, RESTART bit=7) · 0xFE PRE_SCALE · 0x06+ LEDn

#include "driver/i2c_master.h"
#include "esp_err.h"
#include "hal/i2c_types.h"
#include "soc/clk_tree_defs.h"
#include <cstdint>
#include <sys/types.h>
#include "pca9685-controller.hpp"

// Timeout of every I2C transaction: turns a stuck bus (unplugged cable,
// missing ground) into a readable ESP_ERR_TIMEOUT instead of a frozen firmware.
// static at file scope = the constant is private to this file.
static constexpr int kTimeoutMs = 100;

esp_err_t PCAController::init(gpio_num_t sda, gpio_num_t scl)
{
    // Configs are passed and thrown away: the driver keeps its own copy.
    i2c_master_bus_config_t bus_config = {
        .i2c_port = -1,                     // -1 = the driver picks a free controller
        .sda_io_num = sda,
        .scl_io_num = scl,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .intr_priority = 0,                 // 0 = priority chosen by the driver
        .trans_queue_depth = 0,             // 0 = synchronous transfers only (enough)
        .flags = {
            .enable_internal_pullup = true, // breadboard: no external pull-ups yet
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
        .scl_speed_hz = 100'000,            // standard mode; in C++ "100.000" would be 100!
        .scl_wait_us = 0,                   // 0 = use the default register value
        .flags = {
            .disable_ack_check = false,     // we WANT to discover NACKs, not hide them
        },
    };

    return i2c_master_bus_add_device(bus, &dev_config, &dev);
}

esp_err_t PCAController::begin()
{
    // Every transaction is two bytes: [register, value].
    // The 0x40 address is NOT in the buffer: it is already inside the dev handle.
    uint8_t sleepBuff[2] = {0x00, 0x10};    // MODE1 <- SLEEP
    uint8_t prescaleBuff[2] = {0xFE, 121};  // PRE_SCALE <- 121 (50 Hz)
    uint8_t restartBuff[2] = {0x00, 0x20};  // MODE1 <- RESTART

    // The prescaler can only be touched while the chip sleeps: order is mandatory.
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
    // Plan: compute the count (multiply BEFORE dividing) -> fill the 5 bytes
    //       [reg, ON=0, 0, OFF_L, OFF_H] -> transmit -> report the outcome.
    uint8_t reg_addr = 0x06 + 4 * channel;  // CH0 -> 0x06, CH1 -> 0x0A, CH2 -> 0x0E...

    uint32_t count = us * 4096 / 20000;     // 20 ms = 4096 steps -> count = us / 4.88
    uint8_t on_l = 0;                       // on from the start, off at count
    uint8_t on_h = 0;
    uint8_t off_l = count % 256;            // low byte of count
    uint8_t off_h = count / 256;            // high byte of count

    uint8_t pulseBuff[5] = {reg_addr, on_l, on_h, off_l, off_h};

    esp_err_t err = i2c_master_transmit(dev, pulseBuff, sizeof(pulseBuff), kTimeoutMs);
    if (err != ESP_OK) {
        return err;
    }

    return ESP_OK;
}
