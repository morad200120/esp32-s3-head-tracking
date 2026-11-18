// console.cpp — REPL esp_console su UART: prompt, eco, cronologia, help.
// Un solo canale, una riga alla volta: uomo e Python usano le stesse righe
// e chi parla per ultimo aggiorna lo stato.

#include "console.hpp"

#include "esp_console.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "tracker.hpp"
#include <cstdio>
#include <cstdlib>

// Le callback della REPL sono funzioni C senza contesto: il tracker vive in
// un puntatore file-scope settato da console_start.
static HeadTracker *s_tracker = nullptr;

static int cmd_d(int argc, char **argv)
{
    if (argc != 3) {
        printf("uso: D <dx> <dy>   (es. D 0.5 -0.3)\n");
        return 1;
    }
    const float dx = strtof(argv[1], nullptr);
    const float dy = strtof(argv[2], nullptr);
    s_tracker->on_error(dx, dy);
    printf("E %.3f %.3f\n", (double)dx, (double)dy);
    return 0;
}

static int cmd_c(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    s_tracker->on_center();
    printf("E center\n");
    return 0;
}

static int cmd_s(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    printf("S %d %d\n", s_tracker->pan_deg(), s_tracker->tilt_deg());
    return 0;
}

static int cmd_a(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    s_tracker->on_arm();
    printf("E %s\n", s_tracker->armed() ? "armed" : "disarmed");
    return 0;
}

static int cmd_h(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    s_tracker->on_halt();
    printf("E halted\n");
    return 0;
}

// -Werror: tutti e 7 i campi di esp_console_cmd_t vanno inizializzati.
static void register_command(const char *name, const char *help,
                             esp_console_cmd_func_t fn)
{
    const esp_console_cmd_t cmd = {
        .command = name,
        .help = help,
        .hint = nullptr,
        .func = fn,
        .argtable = nullptr,
        .func_w_context = nullptr,
        .context = nullptr,
    };
    ESP_ERROR_CHECK(esp_console_cmd_register(&cmd));
}

void console_start(HeadTracker &tracker)
{
    s_tracker = &tracker;

    esp_console_repl_t *repl = nullptr;
    esp_console_repl_config_t repl_config = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    repl_config.prompt = "head>";
    repl_config.max_cmdline_length = 64;

    esp_console_dev_uart_config_t uart_config = ESP_CONSOLE_DEV_UART_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_console_new_repl_uart(&uart_config, &repl_config, &repl));

    register_command("D", "D <dx> <dy>: errore normalizzato [-1,1] (anche dal PC)", &cmd_d);
    register_command("C", "C: torna al centro", &cmd_c);
    register_command("S", "S: posizione attuale di pan e tilt", &cmd_s);
    register_command("A", "A: arm/disarm (il sistema parte disarmato)", &cmd_a);
    register_command("H", "H: halt — disarm + torna al centro", &cmd_h);

    ESP_ERROR_CHECK(esp_console_start_repl(repl));
}
