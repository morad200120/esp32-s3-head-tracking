#include "esp_log.h"
#include "driver/i2c_master.h"
#include "hal/i2c_types.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <cstdint>

// SCAN I2C MULTI-PIN (2026-10-30) — dopo il cambio scheda (goouuu ESP32-S3-CAM,
// COM21) il PCA9685 non risponde su 0x40: i pin della nuova board sono diversi
// (molti GPIO sono della camera a bordo). Questo strumento prova in automatico
// una lista di coppie SDA/SCL e per ciascuna scandisce il bus da 1 a 0x7E.
// Leggi nel monitor la coppia che riporta 0x40: sono i pin da mettere in
// pca.init() nel firmware del respiro.
// (E' il ritorno dello scan di T1, versione multi-pin.)

static const char *TAG = "scan";

// Coppie da provare (SDA, SCL), anche invertite: guardiamo i piedini sbagliati
// con la stessa facilita' con cui guardiamo quelli giusti. Esclusi: strapping
// (0,3,45,46), UART console (43,44), USB (19,20), flash/PSRAM (26-37), LED (47,48).
static const gpio_num_t COPPIE[][2] = {
    {GPIO_NUM_1,  GPIO_NUM_2},
    {GPIO_NUM_2,  GPIO_NUM_1},
    {GPIO_NUM_4,  GPIO_NUM_5},
    {GPIO_NUM_5,  GPIO_NUM_4},
    {GPIO_NUM_6,  GPIO_NUM_7},
    {GPIO_NUM_7,  GPIO_NUM_6},
    {GPIO_NUM_8,  GPIO_NUM_9},
    {GPIO_NUM_9,  GPIO_NUM_8},
    {GPIO_NUM_10, GPIO_NUM_11},
    {GPIO_NUM_11, GPIO_NUM_10},
    {GPIO_NUM_12, GPIO_NUM_13},
    {GPIO_NUM_13, GPIO_NUM_12},
    {GPIO_NUM_14, GPIO_NUM_15},
    {GPIO_NUM_15, GPIO_NUM_14},
    {GPIO_NUM_16, GPIO_NUM_17},
    {GPIO_NUM_17, GPIO_NUM_16},
    {GPIO_NUM_16, GPIO_NUM_18},
    {GPIO_NUM_18, GPIO_NUM_16},
    {GPIO_NUM_21, GPIO_NUM_14},
    {GPIO_NUM_14, GPIO_NUM_21},
};
static const int N_COPPIE = sizeof(COPPIE) / sizeof(COPPIE[0]);

// Scandisce il bus appena creato: stampa gli indirizzi che rispondono.
// Ritorna true se ha trovato il PCA9685 (0x40).
static bool scansiona_bus(i2c_master_bus_handle_t bus, gpio_num_t sda, gpio_num_t scl)
{
    bool trovato = false;
    printf("SDA=%d SCL=%d :", (int)sda, (int)scl);

    for (uint8_t addr = 1; addr <= 0x7E; addr++) {
        esp_err_t err = i2c_master_probe(bus, addr, 20 /*ms*/);
        if (err == ESP_OK) {
            printf(" 0x%02X", addr);
            if (addr == 0x40) {
                printf(" <== PCA9685!");
                trovato = true;
            }
        }
    }
    if (!trovato) {
        printf("  (niente)");
    }
    printf("\n");
    return trovato;
}

extern "C" void app_main(void)
{
    ESP_LOGI(TAG, "=== SCAN I2C MULTI-PIN su %d coppie SDA/SCL ===", N_COPPIE);
    ESP_LOGI(TAG, "Prima di leggere i risultati: il PCA9685 ha VCC su 3V3 e GND in comune con l'ESP32?");
    vTaskDelay(pdMS_TO_TICKS(500));

    int trovate = 0;
    for (int i = 0; i < N_COPPIE; i++) {
        gpio_num_t sda = COPPIE[i][0];
        gpio_num_t scl = COPPIE[i][1];

        i2c_master_bus_config_t bus_config = {
            .i2c_port = -1,
            .sda_io_num = sda,
            .scl_io_num = scl,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .intr_priority = 0,
            .trans_queue_depth = 0,
            .flags = {
                .enable_internal_pullup = true,
                .allow_pd = false,
            },
        };

        i2c_master_bus_handle_t bus = nullptr;
        esp_err_t err = i2c_new_master_bus(&bus_config, &bus);
        if (err != ESP_OK) {
            printf("SDA=%d SCL=%d : bus non creato (%s)\n", (int)sda, (int)scl,
                   esp_err_to_name(err));
            continue;
        }

        if (scansiona_bus(bus, sda, scl)) {
            trovate++;
        }

        i2c_del_master_bus(bus);        // libera il controller per la coppia dopo
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    ESP_LOGI(TAG, "=== FINE: PCA9685 trovato su %d coppia/e — usa quei pin in pca.init() ===", trovate);
}
