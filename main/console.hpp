#pragma once
// console.hpp — la REPL su UART: i comandi D / C / S puntati sul tracker.

class HeadTracker;

// Crea la REPL e registra i comandi. Va chiamata DOPO la costruzione del
// tracker, che resta di proprieta' del chiamante.
void console_start(HeadTracker &tracker);
