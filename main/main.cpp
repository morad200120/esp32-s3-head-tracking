#include "esp_log.h"
#include "esp_console.h"
#include "pca9685-controller.hpp"
#include "servo.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>

// Head tracking: il PC misura lo scarto dx,dy del naso nell'immagine e lo manda
// come riga "D <dx> <dy>"; qui un loop a 50 Hz muove i due servi per annullarlo.
// La camera e' montata SULLA TESTA: l'errore e' sempre relativo alla posizione
// attuale, quindi la legge e' incrementale (vedi control_task).
// Protocollo: PC->ESP "D dx dy" (nessuna risposta) | "C" (risponde "E center");
// ESP->PC "S ..." al cambio stato TRK/HOLD, "X ..." diagnostica a 1 Hz.
static const char *TAG = "main";

// Calibrazioni servo MG996R: PROVVISORIE (range tipico 500-2500 us). Centri e
// finecorsa reali da misurare sul banco prima di fidarsi dei 0/180 gradi.
static const Calibration kCalPan = {.min_us = 500, .center_us = 1500, .max_us = 2500};
static const Calibration kCalTilt = {.min_us = 500, .center_us = 1500, .max_us = 2500};

static constexpr uint8_t kPanChannel = 0;
static constexpr uint8_t kTiltChannel = 15;

// Segni: con quello sbagliato il loop diverge (la testa scappa dal naso).
static constexpr int kPanSign = -1;
static constexpr int kTiltSign = -1;
// Gradi per tick (50 Hz) a errore pieno (|d|=1); l'avanzamento e' proporzionale
// all'errore. Es. pan a d=0.5: 1.25 gradi/tick = 62 gradi/s. Il tilt e' 0.75 x il
// pan: dx e' normalizzato sulla meta' larghezza (320 px) e dy sulla meta' altezza
// (240 px), quindi a pari passo il tilt avrebbe un guadagno d'anello 1.33 volte
// piu' alto e i due assi non convergerebbero insieme. Se sfora: abbassare
// ENTRAMBI mantenendo il rapporto; se e' lento: alzarli.
static constexpr float kPanDegPerTick = 2.5f;
static constexpr float kTiltDegPerTick = 1.9f;
// Zona morta MORBIDA: si sottrae dall'errore invece di azzerarlo sotto soglia.
// Con la soglia rigida l'errore saltava da 0 a ~soglia: scatti e "caccia" ai
// bordi. 0.015 ~ 0.6 gradi, circa il doppio del rumore del naso a riposo.
static constexpr float kDeadband = 0.015f;

// Posizione comandata in gradi, float: i passi sotto 1 grado si accumulano
// invece di essere troncati a zero.
static float s_cmd_pan = 90.0f;
static float s_cmd_tilt = 90.0f;
// Un errore piu' vecchio di kFreshMs non si integra piu': se il PC smette di
// inviare (faccia persa) la testa si ferma subito invece di proseguire per
// kSilenceMs nella stessa direzione. HOLD (stato) scatta comunque a kSilenceMs.
static constexpr int kFreshMs = 80;
static constexpr int kSilenceMs = 500;
static constexpr int kPeriodMs = 20;

static PCAController s_driver;
static Servo *s_pan = nullptr;
static Servo *s_tilt = nullptr;

static volatile float s_dx = 0.0f;
static volatile float s_dy = 0.0f;
static volatile TickType_t s_lastMsg = 0;
static volatile bool s_centerCmd = false;

// --- Comandi REPL ---
static int cmd_d(int argc, char **argv)
{
    if (argc != 3) {
        printf("uso: D <dx> <dy>\n");
        return 1;
    }
    float dx = strtof(argv[1], nullptr);
    float dy = strtof(argv[2], nullptr);
    if (dx > 1.0f) dx = 1.0f;
    if (dx < -1.0f) dx = -1.0f;
    if (dy > 1.0f) dy = 1.0f;
    if (dy < -1.0f) dy = -1.0f;

    s_dx = dx;
    s_dy = dy;
    s_lastMsg = xTaskGetTickCount();
    // Nessuna eco: il PC invia a 60 Hz e ogni risposta (~38 byte con il prompt)
    // occupava il 19% della linea a 115200 baud, con printf nel task della REPL.
    // A mano si vede l'effetto con S o con la riga X a 1 Hz.
    return 0;
}

static int cmd_c(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    s_centerCmd = true;
    s_lastMsg = xTaskGetTickCount();
    printf("E center\n");
    return 0;
}

static int cmd_s(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    printf("S %d %d\n", s_pan->position(), s_tilt->position());
    return 0;
}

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

// --- Loop di controllo ---
static void control_task(void *)
{
    TickType_t wake = xTaskGetTickCount();
    const TickType_t silence = pdMS_TO_TICKS(kSilenceMs);
    const TickType_t fresh = pdMS_TO_TICKS(kFreshMs);
    const char *stato = "HOLD";
    const char *prev = "BOOT";
    int diag_div = 0;

    while (true) {
        if (s_centerCmd) {
            s_centerCmd = false;
            s_dx = 0.0f;
            s_dy = 0.0f;
            s_cmd_pan = 90.0f;
            s_cmd_tilt = 90.0f;
            s_pan->set_target(90);
            s_tilt->set_target(90);
        }

        const TickType_t now = xTaskGetTickCount();
        if (s_lastMsg != 0 && (now - s_lastMsg) <= silence) {
            stato = "TRK";

            const bool is_fresh = (now - s_lastMsg) <= fresh;
            float dx = is_fresh ? s_dx : 0.0f;
            float dy = is_fresh ? s_dy : 0.0f;

            // Clamp
            if (dx > 1.0f) dx = 1.0f;
            if (dx < -1.0f) dx = -1.0f;
            if (dy > 1.0f) dy = 1.0f;
            if (dy < -1.0f) dy = -1.0f;

            // Deadband morbida: |e| ridotto di kDeadband, 0 sotto la soglia
            if (fabsf(dx) <= kDeadband) dx = 0.0f; else dx -= copysignf(kDeadband, dx);
            if (fabsf(dy) <= kDeadband) dy = 0.0f; else dy -= copysignf(kDeadband, dy);

            // Legge INCREMENTALE: si avanza di errore*passo a ogni tick finche'
            // l'errore si annulla. Con la legge assoluta (90 + errore*range) la
            // testa si fermava a meta' strada: spostandosi, la camera riduce
            // l'errore e il bersaglio assoluto arretra.
            s_cmd_pan += kPanSign * dx * kPanDegPerTick;
            s_cmd_tilt += kTiltSign * dy * kTiltDegPerTick;
            if (s_cmd_pan < 0.0f) s_cmd_pan = 0.0f;
            if (s_cmd_pan > 180.0f) s_cmd_pan = 180.0f;
            if (s_cmd_tilt < 0.0f) s_cmd_tilt = 0.0f;
            if (s_cmd_tilt > 180.0f) s_cmd_tilt = 180.0f;

            s_pan->set_target(s_cmd_pan);
            s_tilt->set_target(s_cmd_tilt);
        } else {
            stato = "HOLD";
            s_dx = 0.0f;
            s_dy = 0.0f;
        }

        s_pan->tick();
        s_tilt->tick();

        if (strcmp(stato, prev) != 0) {
            prev = stato;
            printf("S %d %d %s\n", s_pan->position(), s_tilt->position(), stato);
        }

        if (++diag_div >= 50) {
            diag_div = 0;
            const TickType_t age_ms =
                (xTaskGetTickCount() - s_lastMsg) * portTICK_PERIOD_MS;
            printf("X %s pan %d tilt %d dx %.2f dy %.2f eta %u ms\n",
                   stato, s_pan->position(), s_tilt->position(),
                   (double)s_dx, (double)s_dy, (unsigned)age_ms);
        }

        vTaskDelayUntil(&wake, pdMS_TO_TICKS(kPeriodMs));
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
    // 40 us/tick a 50 Hz = 2000 us/s ~ 180 gradi/s (11 us per grado). Deve stare
    // sopra la velocita' massima comandata (pan 2.5 gradi/tick = 125 gradi/s): se
    // lo slew e' piu' lento del comando, il bersaglio corre avanti al servo e
    // sfora. Il MG996R dichiara ~350 gradi/s a vuoto, con la torretta non misurato.
    s_pan->set_slew(40.0f);
    s_tilt->set_slew(40.0f);
    s_pan->center();
    s_tilt->center();

    xTaskCreate(control_task, "control", 4096, nullptr, 5, nullptr);

    esp_console_repl_t *repl = nullptr;
    esp_console_repl_config_t repl_config = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    repl_config.prompt = "head>";
    repl_config.max_cmdline_length = 64;

    esp_console_dev_uart_config_t uart_config = ESP_CONSOLE_DEV_UART_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_console_new_repl_uart(&uart_config, &repl_config, &repl));

    registra_comando("D", "D <dx> <dy>: errore [-1,1]", &cmd_d);
    registra_comando("C", "C: centro", &cmd_c);
    registra_comando("S", "S: posizione", &cmd_s);

    ESP_ERROR_CHECK(esp_console_start_repl(repl));
    ESP_LOGI(TAG, "pronto: D, C, S");
}
