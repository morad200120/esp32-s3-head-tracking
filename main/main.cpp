#include "esp_log.h"
#include "pca9685-controller.hpp"
#include "servo.hpp"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <cstdio>

// T5+T6 — firmware completo del head tracking (deadline 2026-11-22).
//
// Protocollo seriale (USB-UART 115200, righe ASCII terminate da '\n'):
//   PC -> ESP:  "D <dx> <dy>"   errore normalizzato [-1,1] dalla faccia
//               "C"             torna al centro
//   ESP -> PC:  "E ..."         eco di conferma (il PC lo stampa: criterio T5)
//               "S <pan> <tilt> <stato>"   stato a 2 Hz, TRK o HOLD
//
// Loop di controllo a 50 Hz: dx,dy freschi -> bersaglio = centro + guadagno*errore,
// clampato alla corsa di sicurezza; tick() smorza il movimento (slew).
// PC muto oltre kSilenceMs -> HOLD: si ferma dov'e', niente isterismi.
//
// Segni: dx > 0 = faccia a destra nell'immagine. Se un asse gira al contrario,
// cambia il segno di kPanSign / kTiltSign (montaggi diversi, un carattere).
// Calibrazioni provvisorie: i centri veri si misurano col probe (b5fe8bf) e
// si scrivono qui. Accensione: flash -> 6,0 V / 3 A a uscita spenta -> accendere.

static const char *TAG = "main";

// --- tarature ---
static const Calibration kCalPan = {.min_us = 1000, .center_us = 1500, .max_us = 2000};
static const Calibration kCalTilt = {.min_us = 1000, .center_us = 1500, .max_us = 2000};

static constexpr uint8_t kPanChannel = 15;   // canali accertati 2026-11-12
static constexpr uint8_t kTiltChannel = 0;

static constexpr int kPanSign = +1;          // -1 se il pan gira al contrario
static constexpr int kTiltSign = +1;
static constexpr int kPanHalfRange = 60;     // corsa usata dall'inseguimento (gradi)
static constexpr int kTiltHalfRange = 30;
static constexpr float kGain = 1.0f;         // 1.0: errore pieno = corsa piena

static constexpr int kSilenceMs = 500;       // oltre: HOLD
static constexpr int kPeriodMs = 20;         // 50 Hz

// Il driver vive a livello file: i due task ci costruiscono sopra.
static PCAController s_driver;
static Servo *s_pan = nullptr;
static Servo *s_tilt = nullptr;

// Stato condiviso tra task seriale e task di controllo: due float e un
// timestamp, scritti interi e letti interi. Racing benigno; se un giorno
// servisse rigorso, si protegge con una mutex o una coda.
static volatile float s_dx = 0.0f;
static volatile float s_dy = 0.0f;
static volatile TickType_t s_lastMsg = 0;
static volatile bool s_centerCmd = false;

// --- task: ricezione righe dal PC ---------------------------------------

static void serial_rx_task(void *)
{
    char line[64];
    int len = 0;
    uint8_t byte = 0;

    while (true) {
        if (uart_read_bytes(UART_NUM_0, &byte, 1, portMAX_DELAY) <= 0) {
            continue;
        }
        if (byte == '\n' || byte == '\r') {
            if (len == 0) {
                continue;
            }
            line[len] = '\0';
            len = 0;

            float dx = 0.0f;
            float dy = 0.0f;
            if (sscanf(line, "D %f %f", &dx, &dy) == 2) {
                s_dx = dx;
                s_dy = dy;
                s_lastMsg = xTaskGetTickCount();
                printf("E %.3f %.3f\n", (double)dx, (double)dy);   // eco (criterio T5)
            } else if (line[0] == 'C') {
                s_centerCmd = true;
                s_lastMsg = xTaskGetTickCount();
                printf("E center\n");
            }
        } else if (len < (int)sizeof(line) - 1) {
            line[len++] = (char)byte;
        }
    }
}

// --- task: il loop di controllo a 50 Hz ----------------------------------

static void control_task(void *)
{
    TickType_t wake = xTaskGetTickCount();
    const TickType_t silence = pdMS_TO_TICKS(kSilenceMs);
    const char *stato = "HOLD";
    const char *prev = "BOOT";           // stampa S solo al cambio di stato:
                                         // niente piu' pioggia di righe nel monitor
    while (true) {
        if (s_centerCmd) {
            s_centerCmd = false;
            s_pan->center();
            s_tilt->center();
        }

        const TickType_t now = xTaskGetTickCount();
        if (s_lastMsg != 0 && (now - s_lastMsg) <= silence) {
            stato = "TRK";
            float dx = s_dx;
            float dy = s_dy;
            if (dx > 1.0f) dx = 1.0f;    // clamp dell'errore: il PC a volte
            if (dx < -1.0f) dx = -1.0f;  // esagera, il firmware non si fida
            if (dy > 1.0f) dy = 1.0f;
            if (dy < -1.0f) dy = -1.0f;

            s_pan->set_target(90 + kPanSign * (int)(dx * kGain * kPanHalfRange));
            s_tilt->set_target(90 + kTiltSign * (int)(dy * kGain * kTiltHalfRange));
        } else {
            stato = "HOLD";              // nessuna novita': resta dov'e'
        }

        s_pan->tick();
        s_tilt->tick();

        if (stato != prev) {
            prev = stato;
            printf("S %d %d %s\n", s_pan->position(), s_tilt->position(), stato);
        }

        vTaskDelayUntil(&wake, pdMS_TO_TICKS(kPeriodMs));
    }
}

// -------------------------------------------------------------------------

extern "C" void app_main(void)
{
    esp_err_t err = s_driver.init(GPIO_NUM_8, GPIO_NUM_9);
    ESP_LOGI(TAG, "pca.init -> %s", esp_err_to_name(err));

    err = s_driver.begin();
    ESP_LOGI(TAG, "pca.begin -> %s", esp_err_to_name(err));

    s_pan = new Servo(s_driver, kPanChannel, kCalPan);
    s_tilt = new Servo(s_driver, kTiltChannel, kCalTilt);
    s_pan->set_slew(1);                  // 1 grado/tick a 50 Hz = 50 gradi/s
    s_tilt->set_slew(1);
    s_pan->center();
    s_tilt->center();

    // Il driver UART sulla porta console: riceve i comandi del PC; i log e le
    // printf continuano a uscire sulla stessa porta.
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0, 1024, 0, 0, nullptr, 0));

    xTaskCreate(serial_rx_task, "serial_rx", 4096, nullptr, 5, nullptr);
    xTaskCreate(control_task, "control", 4096, nullptr, 5, nullptr);

    ESP_LOGI(TAG, "pronto: manda 'D <dx> <dy>' (o 'C') da terminale");
}
