#include "esp_log.h"
#include "pca9685-controller.hpp"
#include "servo.hpp"
#include "tracker.hpp"
#include "console.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <cstdio>
#include <cstring>

// Composition root: costruisce tutto, collega tutto, avvia i task.
// La logica vive altrove — HeadTracker (controllo) e pca9685 (hardware).
//
// Protocollo seriale (USB-UART 115200, righe ASCII):
//   PC -> ESP:  "D <dx> <dy>" errore [-1,1] · "C" centro
//   ESP -> PC:  "E ..." eco · "S <pan> <tilt> TRK|HOLD|SEARCH" al cambio stato
//               "X ..." diagnostica a 1 Hz (stato, posizioni, eta' del dato)
// Accensione: flash -> 6,0 V / 3 A a uscita spenta -> accendere.

static const char *TAG = "main";

// Calibrazioni misurate al banco 2026-11-17 (probe): ronzio a 500/2500 su
// entrambi, centri a 1500. Pan libero con margine; tilt piu' stretto.
static const Calibration kCalPan = {.min_us = 550, .center_us = 1500, .max_us = 2450};
static const Calibration kCalTilt = {.min_us = 1000, .center_us = 1500, .max_us = 2000};

static constexpr uint8_t kPanChannel = 0;    // CH0 = base (rotazione)
static constexpr uint8_t kTiltChannel = 15;  // CH15 = staffa fotocamera

// Gli oggetti sopravvivono ad app_main: vivono qui, costruiti una volta.
static PCAController s_driver;
static Servo *s_pan = nullptr;
static Servo *s_tilt = nullptr;
static HeadTracker *s_tracker = nullptr;

// Il loop di controllo a 50 Hz: un tick del tracker + le stampe di servizio.
static void control_task(void *arg)
{
    auto *tracker = static_cast<HeadTracker *>(arg);
    TickType_t wake = xTaskGetTickCount();
    const char *prev = "BOOT";
    int diag_div = 0;

    while (true) {
        tracker->tick();

        if (strcmp(tracker->state(), prev) != 0) {
            prev = tracker->state();
            printf("S %d %d %s\n", tracker->pan_deg(), tracker->tilt_deg(), prev);
        }
        if (++diag_div >= 50) {   // 50 tick = 1 riga al secondo
            diag_div = 0;
            printf("X %s pan %d tilt %d eta %u ms\n",
                   tracker->state(), tracker->pan_deg(), tracker->tilt_deg(),
                   tracker->msg_age_ms());
        }

        vTaskDelayUntil(&wake, pdMS_TO_TICKS(20));
    }
}

extern "C" void app_main(void)
{
    esp_err_t err = s_driver.init(GPIO_NUM_8, GPIO_NUM_9);
    ESP_LOGI(TAG, "pca.init -> %s", esp_err_to_name(err));

    err = s_driver.begin();
    ESP_LOGI(TAG, "pca.begin -> %s", esp_err_to_name(err));

    s_pan = new Servo(s_driver, kPanChannel, kCalPan);
    s_tilt = new Servo(s_driver, kTiltChannel, kCalTilt);
    // SLEW = la velocità FISICA massima della testa, non la velocità che
    // vorremmo: con 140ms di ritardo visivo, ogni grado/s in più è un grado
    // di sorpasso che la camera non può vedere in tempo.
    // 15 us/tick a 50 Hz = 750 us/s ≈ 68 gradi/s: sorpasso max ≈ 10 gradi,
    // richiamato dalla P in 2-3 tick. Abbastanza veloce per seguire una
    // persona alla scrivania, abbastanza lento per non sfrecciare oltre.
    s_pan->set_slew(15.0f);
    s_tilt->set_slew(12.0f);   // tilt: camera in cima, piu' inerzia, piu' dolce
    s_pan->center();
    s_tilt->center();

    s_tracker = new HeadTracker(*s_pan, *s_tilt);

    console_start(*s_tracker);
    xTaskCreate(control_task, "control", 4096, s_tracker, 5, nullptr);
    ESP_LOGI(TAG, "pronto: D <dx> <dy>, C, S — (help per la lista)");
}
