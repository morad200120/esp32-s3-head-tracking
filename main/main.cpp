#include "esp_log.h"
#include "pca9685-controller.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <cstdint>

// T2 CHIUSA (respiro verificato in scheda, 2026-11-11). T3 in corso:
// prossimo gesto = call-site reale della classe Servo al posto del respiro.
// Tool di calibrazione da terminale: git show 29b4fb0:main/main.cpp.
// Accensione: flash -> 6,0 V / 3 A a uscita spenta -> accendere.

static const char *TAG = "main";

extern "C" void app_main(void)
{
    PCAController pca;

    esp_err_t err = pca.init(GPIO_NUM_8, GPIO_NUM_9);
    ESP_LOGI(TAG, "pca.init -> %s", esp_err_to_name(err));

    err = pca.begin();
    ESP_LOGI(TAG, "pca.begin -> %s", esp_err_to_name(err));

    // Centro e un secondo per assestarsi.
    pca.set_pulse_us(0, 1500);
    pca.set_pulse_us(15, 1500);
    vTaskDelay(pdMS_TO_TICKS(1000));

    // Respiro: triangolo lento 1400 <-> 1600 (10 us ogni 30 ms, ~0,6 s a traversata).
    int us = 1500;
    int step = 10;

    while (true) {
        pca.set_pulse_us(0, (uint16_t)us);
        pca.set_pulse_us(15, (uint16_t)us);

        if (us >= 1600) {
            step = -10;
        } else if (us <= 1400) {
            step = 10;
        }
        us += step;

        vTaskDelay(pdMS_TO_TICKS(30));
    }
}
