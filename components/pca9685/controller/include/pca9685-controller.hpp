#pragma once
// PCA9685 driver — the chip that turns I2C commands into PWM for servos.
//
// Contract for the users of this class (main today, the Servo class since T3):
//   1. init(sda, scl) — set up the I2C transport: ESP32 bus + device 0x40 at 100 kHz
//   2. begin()        — configure the chip: SLEEP -> prescaler 121 (50 Hz) -> RESTART
//   3. set_pulse_us(channel, us) — set the pulse width of one channel
//      (servos: 1000-2000 us, 1500 = center); from then on the chip repeats
//      that pulse on its own every 20 ms
//
// Every function returns esp_err_t: ESP_OK on success, otherwise the I2C
// driver error (e.g. ESP_ERR_TIMEOUT when the bus does not answer).

#include "esp_err.h"
#include "driver/i2c_master.h"
#include <cstdint>

class PCAController {
public:
    // Create the I2C bus on (sda, scl) and add device 0x40 at 100 kHz.
    // Configs are passed and thrown away; the handles stay in the class.
    esp_err_t init(gpio_num_t sda, gpio_num_t scl);

    // Configure the chip with three 2-byte I2C writes:
    //   0x00 <- 0x10  MODE1: SLEEP (mandatory before touching the prescaler)
    //   0xFE <- 121   PRE_SCALE: 25 MHz / (4096 * 50 Hz) - 1 = 121 -> PWM at 50 Hz
    //   0x00 <- 0x20  MODE1: RESTART (wakes the chip up, PWM starts)
    esp_err_t begin();

    // Set the pulse width of one channel (channel 0-15). One 5-byte transaction:
    // [0x06+4*channel, ON=0, 0, OFF_L, OFF_H] with count = us*4096/20000
    // (multiply BEFORE dividing: integer 4096/20000 would be 0!).
    esp_err_t set_pulse_us(uint8_t channel, uint16_t us);

private:
    // Keep the connection (state): configs are order forms, handles are connections.
    i2c_master_bus_handle_t bus = nullptr;
    i2c_master_dev_handle_t dev = nullptr;
};
