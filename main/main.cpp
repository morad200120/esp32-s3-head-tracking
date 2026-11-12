#include "esp_log.h"
#include "pca9685-controller.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <cstdint>

// T2 status: CLOSED (2026-11-11, breathing verified on the board).
// This program: BOTH servos (pan = CH0, tilt = CH15) swing slowly between
// 1400 and 1600 us. T3 (the Servo class) starts from here.
//
// The terminal calibration tool (REPL) lives in commit 29b4fb0:
// recover it with -> git show 29b4fb0:main/main.cpp (reused in T3).
// Power-on procedure: flash -> 6.0 V / 3 A with output OFF -> switch on.

static const char *TAG = "main";

/*
T3 call-site — how the Servo class will be used (the wish, before the class):
the constructor takes the pca driver for the communication with the module,
the channel the servo is wired to, and the calibration struct with min, max
and center expressed in MICROseconds. Two methods: .write(angle) to move the
servo to a given angle, .center() to move it to the center taken from the
calibration struct.
*/

extern "C" void app_main(void)
{
    PCAController pca;

    // I2C transport: if this fails, the problem is between the ESP32 and the wires.
    esp_err_t err = pca.init(GPIO_NUM_8, GPIO_NUM_9);
    ESP_LOGI(TAG, "pca.init(GPIO8, GPIO9) -> %s", esp_err_to_name(err));

    // Chip configuration: if init is OK but begin fails, the problem is on the
    // way to the PCA9685 (6 V supply, connector, the chip itself).
    err = pca.begin();
    ESP_LOGI(TAG, "pca.begin() -> %s", esp_err_to_name(err));

    // Start from the center, one second to settle.
    pca.set_pulse_us(0, 1500);
    pca.set_pulse_us(15, 1500);
    vTaskDelay(pdMS_TO_TICKS(1000));

    // Breathing: slow triangle 1400 <-> 1600 on both servos.
    // Step 10 us every 30 ms = 20 steps, about 0.6 s per sweep.
    int us = 1500;
    int step = 10;

    while (true) {
        pca.set_pulse_us(0, (uint16_t)us);
        pca.set_pulse_us(15, (uint16_t)us);

        if (us >= 1600) {
            step = -10;         // at the top: turn and go down slowly
        } else if (us <= 1400) {
            step = 10;          // at the bottom: turn and go up slowly
        }
        us += step;

        vTaskDelay(pdMS_TO_TICKS(30));
    }
}
