#include "esp_log.h"
#include "pca9685-controller.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <cstdint>

// Piano di T2 — CHIUSA (2026-11-11, respiro verificato su scheda).
// Questo programma: ENTRAMBI i servi (pan = CH0, tilt = CH15) oscillano
// piano tra 1400 e 1600 us. Da qui parte T3 (classe Servo).
//
// Lo strumento di calibrazione da terminale (REPL) vive nel commit 29b4fb0:
// per riprenderlo -> git show 29b4fb0:main/main.cpp (riuscato in T3).
// Procedura di accensione: flash -> 6,0 V / 3 A uscita spenta -> accendi.

static const char *TAG = "main";

extern "C" void app_main(void)
{
    PCAController pca;

    // Trasporto I2C: se fallisce qui, il problema e' tra ESP32 e i cavi.
    esp_err_t err = pca.init(GPIO_NUM_8, GPIO_NUM_9);
    ESP_LOGI(TAG, "pca.init(GPIO8, GPIO9) -> %s", esp_err_to_name(err));

    // Configurazione chip: se init e' ok ma begin fallisce, il problema e'
    // verso il PCA9685 (alimentazione 6 V, connettore, chip stesso).
    err = pca.begin();
    ESP_LOGI(TAG, "pca.begin() -> %s", esp_err_to_name(err));

    // Partenza dal centro, un secondo per sistemarsi.
    pca.set_pulse_us(0, 1500);
    pca.set_pulse_us(15, 1500);
    vTaskDelay(pdMS_TO_TICKS(1000));

    // Respiro: triangolo lento 1400 <-> 1600 su entrambi i servi.
    // Passo 10 us ogni 30 ms = 20 passi, circa 0,6 s per traversata.
    int us = 1500;
    int passo = 10;

    while (true) {
        pca.set_pulse_us(0, (uint16_t)us);
        pca.set_pulse_us(15, (uint16_t)us);

        if (us >= 1600) {
            passo = -10;            // in cima: gira e scendi piano
        } else if (us <= 1400) {
            passo = 10;             // in fondo: gira e sali piano
        }
        us += passo;

        vTaskDelay(pdMS_TO_TICKS(30));
    }
}
