#pragma once
// tracker.hpp — il cervello del head tracking: la legge di controllo e la
// macchina a stati TRK / HOLD / SEARCH. Non sa niente di REPL, seriale o
// printf: riceve l'errore misurato dal PC e comanda i due Servo.

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "servo.hpp"
#include <cstdint>

class HeadTracker {
public:
    // Tutte le tarature del controllore in un posto (gradi per tick a 50 Hz).
    // I default sono quelli tarati sui calci 2026-11-17.
    struct Tuning {
        int pan_sign = -1;             // -1 se il pan gira al contrario
        int tilt_sign = -1;
        float pan_base = 3.5f;         // guadagno sotto soglia
        float pan_boost = 3.5f;        // guadagno extra oltre la soglia
        float tilt_base = 2.6f;
        float tilt_boost = 2.5f;
        float error_threshold = 0.15f; // sotto (~6 gradi FOV): guadagno base
        float error_saturation = 0.5f; // TAPPO: oltre, il guadagno non cresce
        float deadband = 0.012f;       // zona morta con isteresi (~0,5 gradi)
        int fresh_ms = 50;             // piu' vecchio: non si integra piu'
        int silence_ms = 500;          // oltre: HOLD
        int search_ms = 4000;          // oltre: SEARCH (sweep lento)
        float search_speed = 0.4f;     // gradi per tick (~20 gradi/s)
        int search_min_deg = 50;       // escursione dello sweep
        int search_max_deg = 130;
    };

    HeadTracker(Servo &pan, Servo &tilt, const Tuning &tuning);
    HeadTracker(Servo &pan, Servo &tilt);   // tarature di default (calci 17/11)

    // Dal canale seriale: nuovo errore normalizzato [-1,1] ( gia' clampato).
    void on_error(float dx, float dy);
    // Dal canale seriale: comando "torna al centro" (e resta ci finche'
    // non arriva un nuovo errore).
    void on_center();

    // Un passo del loop a 50 Hz: transizioni di stato + comando ai servi.
    void tick();

    // Diagnostica per chi stampa (task di controllo): stato e posizioni.
    const char *state() const { return state_; }
    int pan_deg() const { return pan_.position(); }
    int tilt_deg() const { return tilt_.position(); }
    unsigned msg_age_ms() const;

private:
    void apply_control(float dx, float dy);
    float gate(float error, bool &locked);

    Servo &pan_;
    Servo &tilt_;
    const Tuning t_;

    float cmd_pan_ = 90.0f;    // posizione comandata, gradi float (micro-passi)
    float cmd_tilt_ = 90.0f;
    float search_pos_ = 90.0f; // posizione dello sweep in SEARCH
    int8_t search_dir_ = 1;
    bool locked_pan_ = false;  // isteresi della zona morta, per asse
    bool locked_tilt_ = false;

    // Scritti da on_error/on_center (seriale), letti da tick (task): float e
    // orari scritti interi, racing benigno.
    volatile float dx_ = 0.0f;
    volatile float dy_ = 0.0f;
    volatile TickType_t last_msg_ = 0;
    volatile bool center_cmd_ = false;

    const char *state_ = "HOLD";
};
