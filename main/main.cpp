#include "esp_log.h"
#include "pca9685-controller.hpp"

// Piano di T2 — stato:
// 1. init + begin — FATTO: vivono nel componente pca9685-controller
//    (bus I2C su GPIO8/9, device 0x40 a 100 kHz, chip configurato a 50 Hz)
// 2. set_pulse_us — FATTO (commit 95b7a9a): count = us*4096/20000,
//    5 byte [0x06+4*canale, 0, 0, OFF_L, OFF_H]
// 3. respiro      — DA FARE (prossimo gesto): loop, CH0 oscilla piano piano
//    tra 1400 e 1600 us (serve la pausa: vTaskDelay + pdMS_TO_TICKS)
// Verifica finale: flash -> alimentatore 6,0 V / 3 A con uscita spenta -> accendi -> respiro.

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

    // da qui: gesto 2 (set_pulse_us) e gesto 3 (respiro)
}
