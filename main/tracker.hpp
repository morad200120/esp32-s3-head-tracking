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
    //
    // La legge di controllo usa un PROFILO ESPONENZIALE + SMORZAMENTO DERIVATIVO:
    //   gain = max_gain * (1 - exp(-|errore| / tau))     — profilo, mai uno scalo
    //   se l'errore sta CALANDO (testa che arriva): gain *= freno          — damping
    //
    // Il profilo esponenziale sostituisce la vecchia coppia soglia+boost:
    // niente discontinuita' al cambio di regime, decelerazione continua.
    // Lo smorzamento derivativo guarda la VELOCITA' dell'errore: se la testa
    // sta arrivando veloce, frena PRIMA di superare il bersaglio.
    struct Tuning {
        int pan_sign = -1;             // -1 se il pan gira al contrario
        int tilt_sign = -1;
        float max_gain = 5.0f;         // guadagno a errore pieno (gradi/tick)
        float tau = 0.10f;             // costante di tempo del profilo (unita'
                                       // di errore): piu' piccola = piu' aggressiva
        float damping = 0.3f;          // smorzamento derivativo: 0 = nessun freno,
                                       // 0.3 = a 3.3 errori/s il freno e' pieno
        float min_brake = 0.10f;       // il freno non scende sotto questo (10%)
        float deadband = 0.012f;       // zona morta con isteresi (~0,5 gradi)
        int fresh_ms = 50;             // piu' vecchio: non si integra piu'
        int silence_ms = 500;          // oltre: HOLD
        int search_ms = 4000;          // oltre: SEARCH (sweep lento)
        float search_speed = 0.4f;     // gradi per tick (~20 gradi/s)
        int search_min_deg = 50;       // escursione dello sweep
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

    // Per lo smorzamento derivativo: l'errore del tick precedente
    float prev_dx_ = 0.0f;
    float prev_dy_ = 0.0f;

    volatile float dx_ = 0.0f;
    volatile float dy_ = 0.0f;
    volatile TickType_t last_msg_ = 0;
    volatile bool center_cmd_ = false;

    const char *state_ = "HOLD";
};
