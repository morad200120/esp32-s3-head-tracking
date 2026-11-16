#include "esp_log.h"
#include "esp_console.h"
#include "pca9685-controller.hpp"
#include "servo.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>

// T5+T6 — firmware completo del head tracking, con console REPL.
//
// Console: prompt 'head>', eco dei tasti, cronologia (frecce su/giu'), editing
// di riga: si scrive comandi anche mentre i log scorrono, senza collisioni.
// Il PC usa la stessa porta e le stesse righe (la REPL le esegue uguale):
// un solo canale, una riga alla volta, elaborate in ordine d'arrivo — chi
// parla per ultimo aggiorna lo stato (con il PC in streaming, comanda il PC).
//
// Comandi (dall'uomo in monitor o dal Python):
//   D <dx> <dy>   errore normalizzato [-1,1] -> eco "E <dx> <dy>"
//   C             torna al centro           -> eco "E center"
//   S             stato su richiesta        -> "S <pan> <tilt>"
// Dal loop, solo al cambio di stato: "S <pan> <tilt> TRK|HOLD".
//
// Loop a 50 Hz, legge INCREMENTALE (la camera e' montata SULLA TESTA):
// ogni tick il bersaglio avanza dalla posizione attuale di un passo
// proporzionale all'errore nell'immagine, finche' lo scarto si annulla.
// La legge assoluta "90 + errore*range" convergeva a meta' strada tra il
// centro elettrico e la faccia: errore di regime sistematico.
// tick() smorza il moto (slew). PC muto oltre kSilenceMs -> HOLD.
// Se un asse gira al contrario: cambia kPanSign / kTiltSign.
// Accensione: flash -> 6,0 V / 3 A a uscita spenta -> accendere.

static const char *TAG = "main";

// --- tarature ---
static const Calibration kCalPan = {.min_us = 1000, .center_us = 1500, .max_us = 2000};
static const Calibration kCalTilt = {.min_us = 1000, .center_us = 1500, .max_us = 2000};

static constexpr uint8_t kPanChannel = 0;    // CH0 = servo di BASE (rotazione della testa)
static constexpr uint8_t kTiltChannel = 15;  // CH15 = servo della FOTOCAMERA (inclinazione)
                                             // accertati sul banco 2026-11-16

// Segni: il loop deve CONVERGERE (la testa va VERSO la faccia). Segni invertiti
// = loop divergente: la testa scappa e si pianta sull'estremo (visto 2026-11-16).
static constexpr int kPanSign = -1;
static constexpr int kTiltSign = -1;
static constexpr int kPanStep = 70;          // passo massimo per tick (gradi),
static constexpr int kTiltStep = 40;         // proporzionale all'errore: lo slew
                                             // lo limita comunque a ~1,8 gradi
static constexpr float kGain = 1.0f;

static constexpr int kSilenceMs = 500;       // oltre: HOLD
static constexpr int kPeriodMs = 20;         // 50 Hz

// Il driver vive a livello file: REPL e task di controllo ci costruiscono sopra.
static PCAController s_driver;
static Servo *s_pan = nullptr;
static Servo *s_tilt = nullptr;

// Stato condiviso tra i comandi della REPL e il task di controllo: due float
// e un orario, scritti e letti interi. Racing benigno.
static volatile float s_dx = 0.0f;
static volatile float s_dy = 0.0f;
static volatile TickType_t s_lastMsg = 0;
static volatile bool s_centerCmd = false;

// --- comandi della REPL ---------------------------------------------------

static int cmd_d(int argc, char **argv)
{
    if (argc != 3) {
        printf("uso: D <dx> <dy>   (es. D 0.5 -0.3)\n");
        return 1;
    }
    float dx = strtof(argv[1], nullptr);
    float dy = strtof(argv[2], nullptr);
    if (dx > 1.0f) dx = 1.0f;    // il firmware non si fida nemmeno di chi
    if (dx < -1.0f) dx = -1.0f;  // scrive a mano: errore clampato comunque
    if (dy > 1.0f) dy = 1.0f;
    if (dy < -1.0f) dy = -1.0f;

    s_dx = dx;
    s_dy = dy;
    s_lastMsg = xTaskGetTickCount();
    printf("E %.3f %.3f\n", (double)dx, (double)dy);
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

// --- task: il loop di controllo a 50 Hz ------------------------------------

static void control_task(void *)
{
    TickType_t wake = xTaskGetTickCount();
    const TickType_t silence = pdMS_TO_TICKS(kSilenceMs);
    const char *stato = "HOLD";
    const char *prev = "BOOT";           // S solo al cambio di stato: console pulita
    int diag_div = 0;                    // riga diagnostica ~1 volta al secondo

    while (true) {
        if (s_centerCmd) {
            s_centerCmd = false;
            s_dx = 0.0f;                // il centro diventa l'ultimo errore noto:
            s_dy = 0.0f;                // il loop lo riconferma a ogni tick, cosi'
            s_pan->set_target(90);      // non torna indietro alla posizione di prima
            s_tilt->set_target(90);     // e il viaggio verso il centro e' dolce
        }

        const TickType_t now = xTaskGetTickCount();
        if (s_lastMsg != 0 && (now - s_lastMsg) <= silence) {
            stato = "TRK";
            // clamp di difesa in profondita': il confine comando gia' limita,
            // ma lo stato e' condiviso — il loop non si fida di nessuno
            float dx = s_dx;
            float dy = s_dy;
            if (dx > 1.0f) dx = 1.0f;
            if (dx < -1.0f) dx = -1.0f;
            if (dy > 1.0f) dy = 1.0f;
            if (dy < -1.0f) dy = -1.0f;
            // Legge incrementale: il bersaglio parte dalla posizione attuale.
            s_pan->set_target(s_pan->position() + kPanSign * (int)(dx * kGain * kPanStep));
            s_tilt->set_target(s_tilt->position() + kTiltSign * (int)(dy * kGain * kTiltStep));
        } else {
            stato = "HOLD";              // nessuna novita': bersaglio invariato
        }

        s_pan->tick();
        s_tilt->tick();

        if (strcmp(stato, prev) != 0) {  // strcmp: i puntatori a letterali non
            prev = stato;                // si confrontano per contenuto da soli
            printf("S %d %d %s\n", s_pan->position(), s_tilt->position(), stato);
        }

        // Diagnostica 1 Hz: stato, posizioni, ultimo errore ricevuto, eta'.
        // Con questa riga si vede SUBITO se il PC invia, se e' TRK o HOLD,
        // e se la testa e' ferma perche' convergente o perche' sorda.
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

// ---------------------------------------------------------------------------

extern "C" void app_main(void)
{
    esp_err_t err = s_driver.init(GPIO_NUM_8, GPIO_NUM_9);
    ESP_LOGI(TAG, "pca.init -> %s", esp_err_to_name(err));

    err = s_driver.begin();
    ESP_LOGI(TAG, "pca.begin -> %s", esp_err_to_name(err));

    s_pan = new Servo(s_driver, kPanChannel, kCalPan);
    s_tilt = new Servo(s_driver, kTiltChannel, kCalTilt);
    s_pan->set_slew(10.0f);              // 10 µs/tick a 50 Hz = 500 µs/s ≈ 90°/s:
    s_tilt->set_slew(10.0f);             // pasos da 10 us a ogni tick = continui
                                         // (sopra la deadband del servo, senza scatti)
    s_pan->center();
    s_tilt->center();

    xTaskCreate(control_task, "control", 4096, nullptr, 5, nullptr);

    // Console REPL sulla UART del PC: installare il driver lo fa lei.
    esp_console_repl_t *repl = nullptr;
    esp_console_repl_config_t repl_config = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    repl_config.prompt = "head>";
    repl_config.max_cmdline_length = 64;

    esp_console_dev_uart_config_t uart_config = ESP_CONSOLE_DEV_UART_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_console_new_repl_uart(&uart_config, &repl_config, &repl));

    registra_comando("D", "D <dx> <dy>: errore normalizzato [-1,1] (anche dal PC)", &cmd_d);
    registra_comando("C", "C: torna al centro", &cmd_c);
    registra_comando("S", "S: posizione attuale di pan e tilt", &cmd_s);

    ESP_ERROR_CHECK(esp_console_start_repl(repl));
    ESP_LOGI(TAG, "pronto: D <dx> <dy>, C, S — (help per la lista)");
}
