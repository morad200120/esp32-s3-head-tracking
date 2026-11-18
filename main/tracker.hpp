#pragma once
// tracker.hpp — il cervello del head tracking: la legge di controllo e la
// macchina a stati TRK / HOLD / SEARCH.
//
// LEZIONE DEL 18/11 (il sorpasso che non voleva andare via): il problema
// non era la legge di controllo ma la VELOCITA' rispetto al RITARDO
// dell'anello visivo (~140ms). A 270 gradi/s la testa percorre 38 gradi
// prima che la camera possa dirle che e' arrivata. La cura: SLEW LIMITATO
// a ~80 gradi/s (11 gradi di sorpasso massimo) + P lineare pulita.

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "servo.hpp"
#include <cstdint>

class HeadTracker {
public:
    // Tarature del controllore. Semplici e comprensibili:
    //   kP       = quanto forte insegue (gradi per tick per unità di errore)
    //   slew_us  = il LimITE FISICO di velocità del servo (µs/tick)
    //   deadband = zona morta con isteresi
    struct Tuning {
        int pan_sign = -1;
        int tilt_sign = -1;
        float kP = 3.0f;               // P lineare: a e=0.5 → 1.5 gradi/tick = 75 gradi/s
        float kP_tilt = 2.2f;          // tilt piu' dolce (peso della camera)
        float deadband = 0.012f;       // zona morta con isteresi (~0,5 gradi)
        int fresh_ms = 50;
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

    float cmd_pan_ = 90.0f;
    float cmd_tilt_ = 90.0f;
    float search_pos_ = 90.0f;
    int8_t search_dir_ = 1;
    bool locked_pan_ = false;
    bool locked_tilt_ = false;

    volatile float dx_ = 0.0f;
    volatile float dy_ = 0.0f;
    volatile TickType_t last_msg_ = 0;
    volatile bool center_cmd_ = false;

    const char *state_ = "HOLD";
};
