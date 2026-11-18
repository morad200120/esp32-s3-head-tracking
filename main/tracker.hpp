#pragma once
// tracker.hpp — il cervello del head tracking: la legge di controllo e la
// macchina a stati TRK / HOLD / SEARCH.
//
// LEGGE DI CONTROLLO (tarata da Claude, commit cab758a, validata coi calci):
//   P lineare semplice, deadband morbida, slew 40 us/tick.
//   Sorpasso pan 13%, assestamento 0.28s (mediana sui calci 17/11).
//   FUNZIONA: non toccare i guadagni senza ripetere i calci.

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "servo.hpp"
#include <cstdint>

class HeadTracker {
public:
    struct Tuning {
        int pan_sign = -1;
        int tilt_sign = -1;
        // Gradi per tick (50 Hz) a errore pieno (|d|=1). Il tilt e' 0.76x il
        // pan: dy e' normalizzato su meta' ALTEZZA (240 px), quindi a pari
        // passo avrebbe guadagno d'anello 1.33x piu' alto.
        float pan_deg_per_tick = 2.5f;
        float tilt_deg_per_tick = 1.9f;
        // Deadband MORBIDA: sottrae dalla soglia invece di azzerare sotto.
        // 0.015 ≈ 0.6 gradi, circa 2x il rumore del naso a riposo.
        float deadband = 0.015f;
        // Un errore piu' vecchio non si integra: la testa si ferma subito
        // invece di proseguire nella stessa direzione.
        int fresh_ms = 80;
        int silence_ms = 500;
        int search_ms = 4000;
        float search_speed = 0.4f;
        int search_min_deg = 50;
        int search_max_deg = 130;
    };

    HeadTracker(Servo &pan, Servo &tilt, const Tuning &tuning);
    HeadTracker(Servo &pan, Servo &tilt);

    void on_error(float dx, float dy);
    void on_center();
    void tick();

    // Arm/disarm: il sistema parte DISARMATO. Armato = insegue; disarmato
    // = i servi restano dove sono (completano l'ultimo movimento e si fermano).
    void on_arm() { armed_ = !armed_; }
    void on_halt();   // disarm + torna al centro
    bool armed() const { return armed_; }

    const char *state() const { return state_; }
    int pan_deg() const { return pan_.position(); }
    int tilt_deg() const { return tilt_.position(); }
    unsigned msg_age_ms() const;

private:
    void apply_control(float dx, float dy);

    Servo &pan_;
    Servo &tilt_;
    const Tuning t_;

    float cmd_pan_ = 90.0f;
    float cmd_tilt_ = 90.0f;
    float search_pos_ = 90.0f;
    int8_t search_dir_ = 1;

    volatile float dx_ = 0.0f;
    volatile float dy_ = 0.0f;
    volatile TickType_t last_msg_ = 0;
    volatile bool center_cmd_ = false;
    volatile bool armed_ = false;     // parte DISARMATO: si arma con "A"

    const char *state_ = "DISARMED";
};
