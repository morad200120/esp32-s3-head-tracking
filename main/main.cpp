#include "esp_log.h"
#include "pca9685-controller.hpp"
#include "servo.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// T3 — prova classe Servo, CACCIA AL CENTRO meccanico su tutto il campo.
// Clacson raddrizzati a 90 gradi (2026-11-12): ora il centro dovrebbe cadere
// vicino a 90. Discesa 90 -> 0, ritorno, salita 90 -> 180: segna per OGNI
// servo l'angolo in cui il braccio sta al centro della base.
// Accensione: flash -> 6,0 V / 3 A a uscita spenta -> accendere.

static const char *TAG = "main";

static void pausa(int ms)
{
    vTaskDelay(pdMS_TO_TICKS(ms));
}

extern "C" void app_main(void)
{
    PCAController pca;

    esp_err_t err = pca.init(GPIO_NUM_8, GPIO_NUM_9);
    ESP_LOGI(TAG, "pca.init -> %s", esp_err_to_name(err));

    err = pca.begin();
    ESP_LOGI(TAG, "pca.begin -> %s", esp_err_to_name(err));

    // Calibrazione provvisoria: i numeri veri escono da questa prova.
    const Calibration calProvvisoria = {
        .min_us = 1000,
        .center_us = 1500,
        .max_us = 2000,
    };

    Servo pan(pca, 15, calProvvisoria);   // pan = CH15
    Servo tilt(pca, 0, calProvvisoria);   // tilt = CH0

    err = pan.center();
    ESP_LOGI(TAG, "pan.center -> %s", esp_err_to_name(err));
    tilt.center();
    pausa(3000);

    // Movimento sempre progressivo, mai salti; 2,5 s per posizione.
    const int angles[] = {80, 70, 60, 50, 40, 30, 20, 10, 0,
                          90,
                          100, 110, 120, 130, 140, 150, 160, 170, 180,
                          90};
    for (int a : angles) {
        err = pan.write(a);
        ESP_LOGI(TAG, "pan+tilt -> %d gradi (%s)", a, esp_err_to_name(err));
        tilt.write(a);
        pausa(2500);
    }

    pan.center();
    tilt.center();
    ESP_LOGI(TAG, "prova finita — riporta l'angolo che centra la base di ciascun servo");
    while (true) {
        pausa(1000);
    }
}
