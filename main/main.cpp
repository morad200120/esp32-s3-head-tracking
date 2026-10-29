#include "esp_log.h"
#include "esp_console.h"
#include "pca9685-controller.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <cstdint>
#include <cstdlib>
#include <cstdio>

// Piano di T2 — stato:
// 1. init + begin — FATTO (componente pca9685-controller)
// 2. set_pulse_us — FATTO (commit 95b7a9a)
// 3. respiro      — DA FARE (dopo la calibrazione)
//
// Programma attuale: COMANDO DA TERMINALE (2026-10-29) — REPL sulla USB.
// Campo esteso a 500-2500 us (ipotesi: MG996R cloni; Arduino usa 544-2400).
// Ogni movimento e' una RAMPA LENTA (10 us / 20 ms): se il servo spinge sul
// finecorsa lo si sente prima di fare danno. Rete di sicurezza: 3 A.
// Comandi: ang / us / center (+ help, frecce per lo storico).

static const char *TAG = "main";
static PCAController pca;              // visibile alle funzioni dei comandi

// Campo comandabile. Il "sicuro conservatore" resta 1000-2000: oltre, si sta
// cercando il finecorsa a orecchio (e' la calibrazione: legittimo, con cura).
static const int US_MIN = 500;
static const int US_MAX = 2500;

static uint16_t ultimo_us[16];         // ultima posizione comandata per canale

// Mappa provvisoria: 0-180 gradi -> 500-2500 us (dopo la calibrazione
// questi numeri diventano i TUOI min/centro/max).
static uint16_t gradi_a_us(int gradi)
{
    if (gradi < 0)   gradi = 0;
    if (gradi > 180) gradi = 180;
    return (uint16_t)(500 + gradi * 2000 / 180);
}

// Movimento lento: rampa di 10 us ogni 20 ms dal punto attuale al target.
// Regola del progetto: mai scatti su meccanica sconosciuta.
static esp_err_t muovi(uint8_t canale, uint16_t target)
{
    uint16_t cur = ultimo_us[canale];
    while (cur != target) {
        int passo = (int)target - (int)cur;
        if (passo > 10)  passo = 10;
        if (passo < -10) passo = -10;
        cur = (uint16_t)((int)cur + passo);

        esp_err_t err = pca.set_pulse_us(canale, cur);
        if (err != ESP_OK) {
            ultimo_us[canale] = cur;
            return err;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    ultimo_us[canale] = target;
    return ESP_OK;
}

// --- comandi -------------------------------------------------------------

static int cmd_ang(int argc, char **argv)      // ang <canale> <gradi>
{
    if (argc != 3) {
        printf("uso: ang <canale 0-15> <gradi 0-180>\n");
        return 1;
    }
    int canale = atoi(argv[1]);
    if (canale < 0 || canale > 15) {
        printf("canale fuori 0-15\n");
        return 1;
    }
    int gradi = atoi(argv[2]);
    uint16_t us = gradi_a_us(gradi);
    esp_err_t err = muovi((uint8_t)canale, us);
    printf("CH%d -> %d gradi = %u us -> %s\n", canale, gradi, (unsigned)us,
           esp_err_to_name(err));
    return 0;
}

static int cmd_us(int argc, char **argv)       // us <canale> <microsec>
{
    if (argc != 3) {
        printf("uso: us <canale 0-15> <microsec %d-%d>\n", US_MIN, US_MAX);
        return 1;
    }
    int canale = atoi(argv[1]);
    if (canale < 0 || canale > 15) {
        printf("canale fuori 0-15\n");
        return 1;
    }
    int us = atoi(argv[2]);
    if (us < US_MIN || us > US_MAX) {
        printf("microsec fuori campo: %d-%d\n", US_MIN, US_MAX);
        return 1;
    }
    if (us < 1000 || us > 2000) {
        printf("attenzione: fuori dal conservatore 1000-2000 — se ronza o gratta, torna verso il centro\n");
    }
    esp_err_t err = muovi((uint8_t)canale, (uint16_t)us);
    printf("CH%d -> %d us -> %s\n", canale, us, esp_err_to_name(err));
    return 0;
}

static int cmd_center(int argc, char **argv)   // center: entrambi al centro
{
    (void)argc;
    (void)argv;
    esp_err_t e0 = muovi(0, 1500);
    esp_err_t e1 = muovi(15, 1500);
    printf("CH0 -> %s · CH15 -> %s (1500 us)\n", esp_err_to_name(e0), esp_err_to_name(e1));
    return 0;
}

// -Werror: tutti e 7 i campi di esp_console_cmd_t vanno inizializzati.
static void registra_comando(const char *nome, const char *aiuto,
                             esp_console_cmd_func_t fn)
{
    const esp_console_cmd_t cmd = {
        .command = nome,
        .help = aiuto,
        .hint = nullptr,
        .func = fn,
        .argtable = nullptr,
        .func_w_context = nullptr,
        .context = nullptr,
    };
    ESP_ERROR_CHECK(esp_console_cmd_register(&cmd));
}

// -------------------------------------------------------------------------

extern "C" void app_main(void)
{
    // Trasporto I2C: se fallisce qui, il problema e' tra ESP32 e i cavi.
    esp_err_t err = pca.init(GPIO_NUM_8, GPIO_NUM_9);
    ESP_LOGI(TAG, "pca.init(GPIO8, GPIO9) -> %s", esp_err_to_name(err));

    // Configurazione chip: se init e' ok ma begin fallisce, il problema e'
    // verso il PCA9685 (alimentazione 6 V, connettore, chip stesso).
    err = pca.begin();
    ESP_LOGI(TAG, "pca.begin() -> %s", esp_err_to_name(err));

    // Punto di partenza noto: park al centro, storico allineato.
    pca.set_pulse_us(0, 1500);
    pca.set_pulse_us(15, 1500);
    for (int i = 0; i < 16; i++) {
        ultimo_us[i] = 1500;
    }

    // REPL sulla USB nativa (console primaria, vedi sdkconfig.defaults).
    esp_console_repl_t *repl = nullptr;
    esp_console_repl_config_t repl_config = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    repl_config.prompt = "servo>";
    repl_config.max_cmdline_length = 64;

    esp_console_dev_usb_serial_jtag_config_t usb_config =
        ESP_CONSOLE_DEV_USB_SERIAL_JTAG_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_console_new_repl_usb_serial_jtag(&usb_config, &repl_config, &repl));

    registra_comando("ang", "ang <canale> <gradi>: muovi in gradi (mappa provvisoria 500-2500)", &cmd_ang);
    registra_comando("us", "us <canale> <microsec>: impulso diretto 500-2500, rampa lenta", &cmd_us);
    registra_comando("center", "center: entrambi i servi al centro", &cmd_center);

    ESP_ERROR_CHECK(esp_console_start_repl(repl));
    // da qui comanda la REPL: help per la lista, frecce per lo storico
}
