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

// Calibrazioni misurate al banco 2026-11-17: ronzio a 500/2500 su entrambi,
// centri a 1500 confermati dal probe. Pan libero (margine dal ronzio); tilt
// piu' stretto: alla fotocamera non serve di piu' e resta lontano dai limiti.
static const Calibration kCalPan = {.min_us = 550, .center_us = 1500, .max_us = 2450};
static const Calibration kCalTilt = {.min_us = 1000, .center_us = 1500, .max_us = 2000};

static constexpr uint8_t kPanChannel = 0;
static constexpr uint8_t kTiltChannel = 15;

// Segni: con quello sbagliato il loop diverge (la testa scappa dal naso).
static constexpr int kPanSign = -1;
static constexpr int kTiltSign = -1;
// CONTROLLO ADATTIVO: il guadagno scala con l'errore per velocita' massima
// lontano e arrivo morbido vicino. Gradi/tick = base + (errore - threshold) * boost.
// TARATURA 2026-11-17bis: sorpasso ancora alto e faccia persa nei movimenti
// veloci -> (1) l'errore che alimenta il boost si SATURA a kGainErrMax:
// oltre, il guadagno non cresce piu' (comandare 480 gradi/s con 150-200 ms
// di ritardo d'anello = sorpasso garantito); (2) guadagni giu un altro giro.
static constexpr float kPanBase = 3.5f;        // guadagno sotto soglia
static constexpr float kPanBoost = 3.5f;       // guadagno aggiuntivo per unita' di errore oltre soglia
static constexpr float kTiltBase = 2.6f;
static constexpr float kTiltBoost = 2.5f;
static constexpr float kErrorThreshold = 0.15f; // sotto 0.15 (~6 gradi FOV) guadagno base, sopra cresce
static constexpr float kGainErrMax = 0.5f;     // TAPPO: max guadagno pan = 3.5+(0.5-0.15)*3.5 = 4.7 gradi/tick ~ 235 gradi/s
// Zona morta MORBIDA alzata a 0.012 (~0,5 gradi): a 0.008 il tremolio del naso
// a riposo passava e la testa micro-vibrava (jitter segnalato sui calci #1).
static constexpr float kDeadband = 0.012f;

// Posizione comandata in gradi, float: i passi sotto 1 grado si accumulano
// invece di essere troncati a zero.
static float s_cmd_pan = 90.0f;
static float s_cmd_tilt = 90.0f;
// ISTERESI per asse: entrato nella zona morta, l'asse si ferma E CI RESTA
// finche' l'errore non supera il doppio della soglia. Senza isteresi, un errore
// che oscilla sulla soglia faceva strisciare il comando (0,045 gradi/tick,
// invisibili) che nel Servo si accumulava fin sopra i 10 us di passo minimo:
// micro-scatti ripetuti finche' non era centrato perfettamente.
static bool s_fermo_pan = false;
static bool s_fermo_tilt = false;
// Un errore piu' vecchio di kFreshMs non si integra piu': se il PC smette di
// inviare (faccia persa) la testa si ferma subito invece di proseguire per
// kSilenceMs nella stessa direzione. MODALITA' VELOCE: ridotto da 80 a 50 ms.
static constexpr int kFreshMs = 50;
static constexpr int kSilenceMs = 500;
static constexpr int kSearchMs = 4000;    // oltre questo silenzio: SEARCH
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
    float search_pos = 90.0f;            // SEARCH: posizione dello sweep
    int8_t search_dir = 1;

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

            // Deadband morbida + ISTERESI (due soglie, per asse): fermato resta
            // fermo finche' l'errore non esce dal doppio della zona morta.
            if (s_fermo_pan) {
                if (fabsf(dx) > 2.0f * kDeadband) {
                    s_fermo_pan = false;
                    dx -= copysignf(kDeadband, dx);
                } else {
                    dx = 0.0f;
                }
            } else if (fabsf(dx) <= kDeadband) {
                s_fermo_pan = true;
                dx = 0.0f;
            } else {
                dx -= copysignf(kDeadband, dx);
            }
            if (s_fermo_tilt) {
                if (fabsf(dy) > 2.0f * kDeadband) {
                    s_fermo_tilt = false;
                    dy -= copysignf(kDeadband, dy);
                } else {
                    dy = 0.0f;
                }
            } else if (fabsf(dy) <= kDeadband) {
                s_fermo_tilt = true;
                dy = 0.0f;
            } else {
                dy -= copysignf(kDeadband, dy);
            }

            // GUADAGNO ADATTIVO: scala con la distanza per velocita' esplosiva lontano
            // e arrivo morbido vicino. Oltre kErrorThreshold il guadagno cresce linearmente.
            // Es. pan a dx=0.5 (>0.15): gain = 4.5 + (0.5-0.15)*6.0 = 6.6 gradi/tick = 330 gradi/s
            //     pan a dx=0.1 (<0.15): gain = 4.5 gradi/tick = 225 gradi/s (frenata dolce)
            const float abs_dx = fabsf(dx) > kGainErrMax ? kGainErrMax : fabsf(dx);
            const float abs_dy = fabsf(dy) > kGainErrMax ? kGainErrMax : fabsf(dy);
            const float gain_pan = abs_dx > kErrorThreshold
                ? kPanBase + (abs_dx - kErrorThreshold) * kPanBoost
                : kPanBase;
            const float gain_tilt = abs_dy > kErrorThreshold
                ? kTiltBase + (abs_dy - kErrorThreshold) * kTiltBoost
                : kTiltBase;

            // Legge INCREMENTALE: si avanza di errore*guadagno_adattivo a ogni tick finche'
            // l'errore si annulla. Con la legge assoluta (90 + errore*range) la
            // testa si fermava a meta' strada: spostandosi, la camera riduce
            // l'errore e il bersaglio assoluto arretra.
            s_cmd_pan += kPanSign * dx * gain_pan;
            s_cmd_tilt += kTiltSign * dy * gain_tilt;
            if (s_cmd_pan < 0.0f) s_cmd_pan = 0.0f;
            if (s_cmd_pan > 180.0f) s_cmd_pan = 180.0f;
            if (s_cmd_tilt < 0.0f) s_cmd_tilt = 0.0f;
            if (s_cmd_tilt > 180.0f) s_cmd_tilt = 180.0f;

            s_pan->set_target(s_cmd_pan);
            s_tilt->set_target(s_cmd_tilt);
        } else if (s_lastMsg == 0
                   || (now - s_lastMsg) > pdMS_TO_TICKS(kSearchMs)) {
            // SEARCH (T7): nessuna faccia da troppo tempo (o mai vista): la
            // testa cerca — sweep lento del pan tra 50 e 130 gradi, tilt al
            // centro. Appena torna un dato fresco, sopra si rientra in TRK.
            stato = "SEARCH";
            search_pos += 0.4f * search_dir;      // ~20 gradi/s: curioso, non isterico
            if (search_pos >= 130.0f) {
                search_dir = -1;
            } else if (search_pos <= 50.0f) {
                search_dir = 1;
            }
            s_cmd_pan = search_pos;
            s_pan->set_target((int)search_pos);
            s_tilt->set_target(90);
        } else {
            stato = "HOLD";              // pausa breve: resta dov'e'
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
    // SLEW: 60 us/tick a 50 Hz = 3000 us/s ~ 270 gradi/s (11 us/grado), sopra il
    // comando massimo (~235 gradi/s col tappo kGainErrMax) cosi' il servo riesce
    // sempre a stare dietro al bersaglio. Prima era 100 (450 gradi/s): la testa
    // volava oltre e la faccia usciva dall'inquadratura nei movimenti veloci.
    s_pan->set_slew(60.0f);
    s_tilt->set_slew(60.0f);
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
